"""Controller core (no ROS here, so it can be tested in a closed-loop simulation).

Inputs (all in the robot frame, x forward, y left, meters, radians):
  lane:      offset      lane centre position at the wheel axle, + = lane centre is LEFT of the robot
             heading     lane direction relative to the robot heading, + = lane points LEFT of the robot
             lines       position of every tape line at the axle, left to right
  obstacle:  blocking / distance  (distance ahead of the axle to the nearest object in our path)
  imu:       yaw rate (rad/s)         odom: speed, position, yaw
Output: forward speed v and turn rate w (+ = turn left).

Task 1 ('follow'): keep the lane centre.
Task 2 ('avoid'):  keep the lane centre; when an object blocks the path closer than trigger_dist, change to the
                   other lane with a smooth (cosine) sideways move, tracking the middle tape line, then keep going.
"""
import math
from collections import deque

DEFAULTS = dict(
    mode='avoid',            # 'follow' (Task 1) or 'avoid' (Task 2)
    start_lane='right',
    v_ref=0.40,              # cruising speed (m/s)
    v_change=0.35,           # speed during a lane change (m/s)
    v_max=0.60,              # speed cap (m/s). 250 rpm x 65 mm wheel = 0.85 m/s with no load; about 70 percent is realistic
    wheel_max=0.65,          # largest speed any single wheel may be asked for (m/s); v is reduced in sharp turns to respect it
    track_width=0.168,       # distance between the wheel centres (m)
    accel=0.80,              # speed ramp (m/s^2); the Gazebo drive plugin limits itself to 1.0
    kp_v=0.8, ki_v=0.3,      # speed PI on the odometry speed
    tau_y=0.8,               # time constant of the sideways correction (s): how fast an offset is removed
    k_head=5.0,              # heading loop gain (1/s): turn rate per radian of heading error
    psi_max=0.35,            # largest heading, relative to the lane, we ever ask for while following (rad, about 20 deg)
    psi_max_change=0.50,     # same during a lane change (rad): the camera must keep seeing the tape
    w_max=1.2,               # turn-rate limit (rad/s)
    lane_pitch=0.42,         # distance between neighbouring tape centre lines (m)
    trigger_dist=1.2,        # start a lane change when the blocking object is closer than this (m)
    change_length=1.5,       # distance travelled along the lane during a lane change (m)
    safety_stop=0.20,        # stop if a blocking object is closer than this (m)
    finish_distance=9.8,     # stop after this much travel from the start (m). Full speed until then, then a hard stop
    end_zone=1.5,            # in the last stretch before the finish the tape may end: keep going straight instead of stopping (m)
    cam_latency=0.07,        # approximate delay of the camera measurement (s)
    alpha_cam=0.3,           # how strongly each camera heading corrects the gyro-integrated heading
    stale=0.6,               # stop if lane data is older than this (s)
    div_gate=0.10,           # a measured line position must be this close to the predicted one to be accepted (m)
    alpha_L=0.6,             # how strongly each camera measurement corrects the predicted position relative to the middle line
    lost_timeout=1.5,        # stop if the middle line has not been seen for this long during a lane change (s)
    cooldown=1.5,            # no new lane change for this long after one finishes (s)
)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class Controller:
    def __init__(self, **params):
        self.p = dict(DEFAULTS)
        self.p.update(params)
        self.state = 'WAIT'
        self.lane = self.p['start_lane']
        # lane measurement
        self.t_lane = None
        self.lane_valid = False
        self.e_y = 0.0
        self.psi = 0.0            # robot heading relative to the lane (rad): gyro-integrated, corrected by the camera
        self.have_psi = False
        self.imu = deque()
        self.t_imu = None
        # position of the robot relative to the middle tape line (m, + = robot is left of it); measured by the
        # camera whenever any tape line is seen, and predicted from the gyro and the speed in between
        self.L = None
        self.t_L = None
        # obstacle
        self.blocking = False
        self.obs_dist = float('inf')
        # odometry
        self.v_meas = 0.0
        self.pose = None
        self.pose0 = None
        self.traveled = 0.0
        # speed controller
        self.v_ramp = 0.0
        self.i_v = 0.0
        self.t_prev = None
        # lane change
        self.ch = None
        self.t_cool = -1e9
        self.t_start = 0.0
        self.log = []

    # ---------------------------------------------------------------- inputs
    def update_imu(self, t, wz):
        if self.t_imu is not None:
            dt = t - self.t_imu
            if 0.0 < dt < 0.1:
                self.psi += wz * dt                    # robot turns left -> heading relative to the lane grows
                self.imu.append((t, wz * dt))
        self.t_imu = t
        while self.imu and self.imu[0][0] < t - 1.0:
            self.imu.popleft()

    def update_lane(self, t, valid, offset, heading):
        self.lane_valid = bool(valid)
        if not valid:
            return
        self.t_lane = t
        self.e_y = offset
        # the camera image is a little old: add the rotation measured by the gyro since it was taken
        recent = sum(d for (ts, d) in self.imu if ts > t - self.p['cam_latency'])
        psi_cam = -heading + recent
        if not self.have_psi:
            self.psi, self.have_psi = psi_cam, True
        else:
            self.psi += self.p['alpha_cam'] * (psi_cam - self.psi)

    def update_lines(self, t, ys):
        """ys: position (m, robot frame) of every detected tape line at the wheel axle, left to right.
        Any of them tells us where the middle line is: lines are one lane pitch apart (seen at an angle, pitch / cos)."""
        if not ys:
            return
        cosp = max(0.5, math.cos(self.psi))
        spacing = self.p['lane_pitch'] / cosp
        if self.L is not None and t - self.t_L < 2.0:
            best = None
            for y in ys:
                for k in (-1, 0, 1):                        # this line could be the middle line or one lane to either side
                    L_meas = -(y - k * spacing) * cosp
                    d = abs(L_meas - self.L)
                    if best is None or d < best[0]:
                        best = (d, L_meas)
            if best is not None and best[0] < self.p['div_gate']:
                self.L += self.p['alpha_L'] * (best[1] - self.L)
                self.t_L = t
        elif self.state in ('WAIT', 'FOLLOW'):
            # (re)start from the lane we are in: the middle line is the nearest line on the other side
            if self.lane == 'right':
                pos = [y for y in ys if y > 0.02]
                cand = min(pos) if pos else None
            else:
                neg = [y for y in ys if y < -0.02]
                cand = max(neg) if neg else None
            if cand is not None:
                self.L, self.t_L = -cand * cosp, t

    def update_obstacle(self, t, blocking, distance):
        self.blocking = bool(blocking)
        self.obs_dist = distance

    def update_odom(self, t, v, x, y, yaw):
        self.v_meas = v
        self.pose = (x, y, yaw)
        if self.pose0 is None:
            self.pose0 = (x, y, yaw)
        self.traveled = math.hypot(x - self.pose0[0], y - self.pose0[1])

    # --------------------------------------------------------------- control
    def _k_e(self, v_target):
        """Sideways error (m) -> wanted heading relative to the lane (rad). Slower speed -> bigger gain, same time constant."""
        return 1.0 / (self.p['tau_y'] * max(v_target, 0.10))

    def _start_change(self, t):
        x, y, yaw = self.pose
        L0 = self.L                                     # robot position relative to the middle line (+ = left of it)
        target = 'left' if self.lane == 'right' else 'right'
        Lt = self.p['lane_pitch'] / 2 * (1 if target == 'left' else -1)
        lane_dir = yaw - self.psi                       # direction of the lane in the odom frame
        self.ch = dict(L0=L0, Lt=Lt, target=target, x0=x, y0=y, dir=lane_dir, s=0.0, t0=t)
        self.state = 'CHANGE'
        self.log.append((t, 'lane change to the %s lane, object %.2f m ahead' % (target, self.obs_dist)))

    def step(self, t):
        p = self.p
        dt = 0.02 if self.t_prev is None else clamp(t - self.t_prev, 1e-3, 0.1)
        self.t_prev = t
        if self.L is not None:
            self.L += self.v_meas * math.sin(self.psi) * dt      # sideways drift from the heading and the speed

        if self.state == 'WAIT':
            ready = self.t_lane is not None and self.pose is not None and self.have_psi
            if p['mode'] == 'avoid':
                ready = ready and self.L is not None
            if ready:
                self.state = 'FOLLOW'
                self.t_start = t
                self.log.append((t, 'start'))
            return 0.0, 0.0

        if self.traveled >= p['finish_distance']:
            if self.state != 'FINISHED':
                self.log.append((t, 'finished: %.2f m in %.1f s (average %.2f m/s)' % (
                    self.traveled, t - self.t_start, self.traveled / max(t - self.t_start, 1e-3))))
            self.state = 'FINISHED'
            return 0.0, 0.0

        # ---- decide the target speed and the state
        stale = self.t_lane is None or (t - self.t_lane) > p['stale']
        near_end = self.traveled >= p['finish_distance'] - p['end_zone']
        v_target = p['v_ref']
        if self.state == 'CHANGE':
            v_target = p['v_change']
            if self.L is None or (t - self.t_L) > p['lost_timeout']:
                self.log.append((t, 'lost the middle line during a lane change: stop'))
                self.state = 'STOP'
        elif self.state == 'FOLLOW':
            if stale and not near_end:
                v_target = 0.0                                # lane lost in the middle of the track: stop
            if (p['mode'] == 'avoid' and self.blocking and self.obs_dist <= p['trigger_dist']
                    and t - self.t_cool > p['cooldown'] and self.L is not None and (t - self.t_L) < 1.0):
                self._start_change(t)
                v_target = p['v_change']
        if self.state == 'STOP':
            return 0.0, 0.0
        if self.blocking and self.obs_dist < p['safety_stop']:
            v_target = 0.0                                # something is too close in front of us

        # ---- steering
        k_e = self._k_e(v_target)
        k_h = p['k_head']
        e_psi = -self.psi                                 # lane direction relative to the robot (+ = lane points left)
        if self.state == 'FOLLOW':
            # outer loop: the sideways error gives a wanted heading (limited), inner loop: turn to that heading
            if stale and near_end:
                psi_cmd = 0.0                                 # the tape has ended: hold the heading with the gyro
            else:
                psi_cmd = clamp(k_e * self.e_y, -p['psi_max'], p['psi_max'])
            w = k_h * (psi_cmd + e_psi)
        else:
            c = self.ch
            x, y, yaw = self.pose
            c['s'] = (x - c['x0']) * math.cos(c['dir']) + (y - c['y0']) * math.sin(c['dir'])
            S = p['change_length']
            u = clamp(c['s'] / S, 0.0, 1.0)
            dL = c['Lt'] - c['L0']
            L_ref = c['L0'] + dL * (1 - math.cos(math.pi * u)) / 2
            slope = dL * math.pi / (2 * S) * math.sin(math.pi * u)      # d(L_ref)/ds
            psi_star = math.atan(slope)
            L = self.L
            psi_cmd = clamp(psi_star + k_e * (L_ref - L), -p['psi_max_change'], p['psi_max_change'])
            w = k_h * (psi_cmd + e_psi)
            if c['s'] >= S and abs(c['Lt'] - L) < 0.04:
                self.lane = c['target']
                self.state = 'FOLLOW'
                self.t_cool = t
                self.log.append((t, 'lane change done, now in the %s lane' % self.lane))
            elif c['s'] >= S + 0.4:
                self.lane = c['target']
                self.state = 'FOLLOW'
                self.t_cool = t
                self.log.append((t, 'lane change ended (offset %.3f m)' % (c['Lt'] - L)))
        w = clamp(w, -p['w_max'], p['w_max'])

        # ---- speed: ramp the target, then a PI on the measured speed
        step = p['accel'] * dt
        self.v_ramp += clamp(v_target - self.v_ramp, -2 * step, step)
        err = self.v_ramp - self.v_meas
        self.i_v = clamp(self.i_v + p['ki_v'] * err * dt, -0.05, 0.05)
        v = clamp(self.v_ramp + p['kp_v'] * err + self.i_v, 0.0, p['v_max'])
        if v_target == 0.0 and self.v_ramp < 0.01:
            v = 0.0
        v = min(v, max(0.0, p['wheel_max'] - abs(w) * p['track_width'] / 2))   # no wheel above the motor limit
        return v, w
