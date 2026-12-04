#!/usr/bin/env python3
"""Closed-loop test of the controller WITHOUT ROS or Gazebo.

    python3 tools/closed_loop.py --task 2          # lane change test (default)
    python3 tools/closed_loop.py --task 1          # single lane
    python3 tools/closed_loop.py --task 1 --y0 0.08 --yaw0 0.2   # start off-centre and rotated

What is real here:  the lane detector (amr_perception.lane_core) runs on pictures drawn with the same camera model as the
                    simulated robot, the obstacle detector (obstacle_core) runs on ray-cast LiDAR scans, and the controller
                    is the very same code the ROS node uses.
What is simulated: robot motion (with a little lag), camera delay, sensor rates, IMU, odometry.
Not simulated:     3D look of the boxes (they are painted flat on the floor), Gazebo physics.
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
try:
    from amr_perception import lane_core as lc, obstacle_core as oc
except ImportError:
    sys.path.insert(0, os.path.join(HERE, '..', '..', 'amr_perception'))
    from amr_perception import lane_core as lc, obstacle_core as oc
try:
    from amr_control.controller_core import Controller
except ImportError:
    sys.path.insert(0, os.path.join(HERE, '..'))
    from amr_control.controller_core import Controller

ap = argparse.ArgumentParser()
ap.add_argument('--task', type=int, default=2)
ap.add_argument('--y0', type=float, default=None, help='start sideways position (m); default = lane centre')
ap.add_argument('--yaw0', type=float, default=0.0)
ap.add_argument('--png', default='/tmp/closed_loop.png')
ap.add_argument('--quiet', action='store_true')
ap.add_argument('--latency', type=float, default=0.07, help='camera delay in seconds')
ap.add_argument('--tend', type=float, default=150.0)
ap.add_argument('--vref', type=float, default=None)
ap.add_argument('--vchange', type=float, default=None)
ap.add_argument('--finish', type=float, default=None)
ap.add_argument('--vmax', type=float, default=None)
ap.add_argument('--trace', default=None, help='write the path (30 Hz) to this CSV file')
ap.add_argument('--wheelmax', type=float, default=None)
ap.add_argument('--debug', action='store_true', help='print a line every 0.5 s')
a = ap.parse_args()

TRACK = 10.0
if a.task == 1:
    LINES, BOXES, START_Y, MODE = [-0.21, 0.21], [], 0.0, 'follow'
else:
    LINES, BOXES, START_Y, MODE = [-0.42, 0.0, 0.42], [(4.0, -0.21), (8.0, 0.21)], -0.21, 'avoid'
BOX_H = 0.10                                     # box half size
y0 = START_Y if a.y0 is None else a.y0

cam = lc.Camera()
# robot-frame ground position of every pixel, computed once
uu, vv = np.meshgrid(np.arange(640) + 0.5, np.arange(480) + 0.5)
GX, GY = cam.to_ground(uu, vv)
SKY = ~np.isfinite(GX) | (GX > 60)
GX = np.where(SKY, 0, GX)
GY = np.where(SKY, 0, GY)


def render(x, y, th):
    c, s = math.cos(th), math.sin(th)
    xw = x + GX * c - GY * s
    yw = y + GX * s + GY * c
    img = np.full((480, 480 + 160, 3), 181, np.uint8)
    img[SKY] = 217
    tape = np.zeros(SKY.shape, bool)
    for yl in LINES:
        tape |= (np.abs(yw - yl) < 0.01) & (xw > -1) & (xw < TRACK)
    img[tape & ~SKY] = 33
    for bx, by in BOXES:
        img[(np.abs(xw - bx) < BOX_H) & (np.abs(yw - by) < BOX_H) & ~SKY] = (54, 70, 79)
    return img


# LiDAR ray casting in the world frame
LIDAR_N, LIDAR_INC = 360, 6.28 / 359
RAYS = LIDAR_INC * np.arange(LIDAR_N)


def lidar(x, y, th, rng):
    ox, oy = x + (-0.032) * math.cos(th), y + (-0.032) * math.sin(th)
    d = np.stack([np.cos(RAYS + th), np.sin(RAYS + th)])
    best = np.full(LIDAR_N, np.inf)
    for bx, by in BOXES:
        t0 = np.zeros(LIDAR_N)
        t1 = np.full(LIDAR_N, np.inf)
        for o, dd, lo, hi in ((ox, d[0], bx - BOX_H, bx + BOX_H), (oy, d[1], by - BOX_H, by + BOX_H)):
            with np.errstate(divide='ignore', invalid='ignore'):
                ta, tb = (lo - o) / dd, (hi - o) / dd
            par = np.abs(dd) < 1e-9
            inside = (o >= lo) & (o <= hi)
            ta = np.where(par, np.where(inside, -np.inf, np.inf), ta)
            tb = np.where(par, np.where(inside, np.inf, -np.inf), tb)
            t0 = np.maximum(t0, np.minimum(ta, tb))
            t1 = np.minimum(t1, np.maximum(ta, tb))
        hit = t0 <= t1
        best = np.where(hit, np.minimum(best, t0), best)
    r = np.where((best >= 0.12) & (best <= 3.5), best + rng.normal(0, 0.01, LIDAR_N), np.inf)
    return r


# footprints for clearance and tape-contact checks
BODY = [(x, y) for x in np.linspace(-0.102, 0.038, 8) for y in (-0.09, 0.09)] + \
       [(x, y) for x in (-0.102, 0.038) for y in np.linspace(-0.09, 0.09, 8)]
WHEELS = {s: [(x, s * 0.08 + dy) for x in np.linspace(-0.033, 0.033, 5) for dy in (-0.009, 0.009)] for s in (-1, 1)}


def to_world(pts, x, y, th):
    c, s = math.cos(th), math.sin(th)
    return [(x + px * c - py * s, y + px * s + py * c) for px, py in pts]


def rect_dist(px, py, bx, by):
    dx, dy = max(abs(px - bx) - BOX_H, 0), max(abs(py - by) - BOX_H, 0)
    return math.hypot(dx, dy)


# ---------------------------------------------------------------- simulation
rng = np.random.default_rng(3)
extra = {}
if a.vref is not None: extra['v_ref'] = a.vref
if a.vchange is not None: extra['v_change'] = a.vchange
if a.finish is not None: extra['finish_distance'] = a.finish
if a.vmax is not None: extra['v_max'] = a.vmax
if a.wheelmax is not None: extra['wheel_max'] = a.wheelmax
ctl = Controller(mode=MODE, start_lane='right', cam_latency=a.latency, **extra)
x, y, th = 0.2, y0, a.yaw0
v = w = 0.0
vc = wc = 0.0
DT = 0.005
T_END = a.tend
queue = []                 # (deliver_time, kind, data)
next_cam = next_lidar = next_odom = next_ctl = 0.0
yaw_noise = 0.0
trace = []
full = []
min_clear = {i: 9.0 for i in range(len(BOXES))}
touch = {l: 0.0 for l in LINES}
t_finish = None
t_end = None
rms_acc, rms_n, max_ey = 0.0, 0, 0.0

t = 0.0
while t < T_END:
    # ---- sensors -> delayed messages
    if t >= next_cam:
        next_cam += 1 / 25
        img = render(x, y, th)[:, :640]
        res = lc.detect(img, cam)
        ys = [L['c_common'] for L in res['lines']]
        queue.append((t + a.latency, 'lane', (res['valid'], res['lateral_error'], res['heading_error'], ys)))
    if t >= next_lidar:
        next_lidar += 1 / 5
        obs = oc.detect(lidar(x, y, th, rng), 0.0, LIDAR_INC, 0.12, 3.5, {'x_max': 2.0})
        blockers = [o for o in obs if o['blocking']]
        dist = max(0.0, blockers[0]['x_near']) if blockers else float('inf')
        queue.append((t + 0.03, 'obs', (bool(blockers), dist)))
    if t >= next_odom:
        next_odom += 1 / 30
        queue.append((t, 'odom', (v, x, y, th)))
    queue.append((t, 'imu', w + rng.normal(0, 2e-4)))
    for item in [q for q in queue if q[0] <= t]:
        _, kind, d = item
        if kind == 'lane':
            ctl.update_lane(t, d[0], d[1], d[2])
            ctl.update_lines(t, d[3])
        elif kind == 'obs':
            ctl.update_obstacle(t, *d)
        elif kind == 'odom':
            ctl.update_odom(t, *d)
        elif kind == 'imu':
            ctl.update_imu(t, d)
    queue = [q for q in queue if q[0] > t]

    # ---- controller at 50 Hz
    if t >= next_ctl:
        next_ctl += 0.02
        vc, wc = ctl.step(t)

    # ---- robot: commands are followed with a little lag and an acceleration limit
    a_lim = 1.0 * DT
    vt = vc
    v += max(-a_lim, min(a_lim, (vt - v) * (DT / 0.05)))
    w += (wc - w) * (DT / 0.05)
    x += v * math.cos(th) * DT
    y += v * math.sin(th) * DT
    th += w * DT

    # ---- bookkeeping
    for i, (bx, by) in enumerate(BOXES):
        m = min(rect_dist(px, py, bx, by) for px, py in to_world(BODY, x, y, th))
        min_clear[i] = min(min_clear[i], m)
    for s_, pts in WHEELS.items():
        for px, py in to_world(pts, x, y, th):
            for yl in LINES:
                if abs(py - yl) < 0.01:
                    touch[yl] += DT / len(WHEELS[s_]) / 1.0
    if ctl.state == 'FOLLOW':
        lane_c = min([-0.21, 0.21] if a.task == 2 else [0.0], key=lambda c: abs(y - c))
        err = y - lane_c
        rms_acc += err * err
        rms_n += 1
        max_ey = max(max_ey, abs(err))
    if t_end is None and x + 0.05 * math.cos(th) >= TRACK:
        t_end = t
    if t_finish is None and ctl.state == 'FINISHED':
        t_finish = t
    if int(t / 0.1) != int((t - DT) / 0.1):
        trace.append((t, x, y, th, ctl.state))
    if a.trace and int(t * 30) != int((t - DT) * 30):
        full.append((t, x - 0.2, y - y0, th, v, ctl.state))
    if a.debug and int(t / 0.2) != int((t - DT) / 0.2):
        print('t=%5.1f x=%5.2f y=%+.3f yaw=%+.3f | %-6s e_y=%+.3f psi_est=%+.3f v=%.3f w=%+.3f vc=%.3f wc=%+.3f L=%s s=%s' % (
            t, x, y, th, ctl.state, ctl.e_y, ctl.psi, v, w, vc, wc,
            ('%+.3f' % ctl.L) if ctl.L is not None else None, ('%.2f' % ctl.ch['s']) if ctl.ch else None))
    if ctl.state == 'FINISHED' and v < 0.005:
        break
    t += DT

# ---------------------------------------------------------------- report
if a.trace:
    with open(a.trace, 'w') as fh:
        for row in full:
            fh.write('%.4f,%.5f,%.5f,%.5f,%.4f,%s\n' % row)
print('task %d, start y=%.2f yaw=%.2f' % (a.task, y0, a.yaw0))
if not a.quiet:
    for (tt, msg) in ctl.log:
        print('  t=%6.2f s  %s' % (tt, msg))
print('final state: %s   distance travelled: %.2f m   stopped at x = %.2f m' % (ctl.state, ctl.traveled, x))
print('TIME TO REACH THE END LINE (front of the robot at x = 10 m): %s' % (('%.1f s' % t_end) if t_end else 'not reached'))
for i, (bx, by) in enumerate(BOXES):
    print('closest approach to box %d (body to box surface): %.3f m %s' % (i + 1, min_clear[i], '' if min_clear[i] > 0.02 else '  <-- TOO CLOSE / HIT'))
if rms_n:
    print('lane keeping while following: RMS error %.3f m, max %.3f m' % (math.sqrt(rms_acc / rms_n), max_ey))
print('wheel on tape, seconds per line: ' + ', '.join('y=%+.2f: %.2f' % (l, touch[l]) for l in LINES))

try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    tr = np.array([(p[1], p[2]) for p in trace])
    fig, ax = plt.subplots(figsize=(12, 3))
    for l in LINES:
        ax.plot([0, TRACK], [l, l], 'k-', lw=1.5)
    for bx, by in BOXES:
        ax.add_patch(plt.Rectangle((bx - BOX_H, by - BOX_H), 2 * BOX_H, 2 * BOX_H, color='saddlebrown'))
    ax.plot(tr[:, 0], tr[:, 1], 'g-', lw=2)
    ax.set_aspect('equal')
    ax.set_xlim(0, TRACK)
    ax.set_ylim(-0.6, 0.6)
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    fig.tight_layout()
    fig.savefig(a.png, dpi=110)
    print('plot saved to', a.png)
except Exception as e:  # matplotlib is optional
    print('(no plot:', e, ')')
