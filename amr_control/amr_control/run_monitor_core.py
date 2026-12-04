"""Run scoring (no ROS here, so it can be tested on recorded paths).

It only WATCHES: it is never used for driving. It knows where the tape and the boxes are in the world (that is fine for
scoring, the controller never sees this) and works out, from the robot's odometry:
  - time to reach the end line, and how long the run took
  - wheel-on-tape events (the course counts a wheel touching the tape as a point; 3 points cost 1 mark)
  - closest approach of the robot body to each box
  - how far from the lane centre the robot was while following
World frame: x along the track, y to the left. The robot starts at (x0, y0) with yaw 0, and odometry starts at zero there.
"""
import math

TRACK = 10.0
TAPE_HALF = 0.01          # tape is 2 cm wide
BOX_HALF = 0.10           # boxes are 20 x 20 cm
FRONT = 0.05              # the front of the robot is about this far ahead of the wheel axle


def _lin(a, b, n):
    return [a + (b - a) * i / (n - 1) for i in range(n)]


BODY = [(x, y) for x in _lin(-0.102, 0.038, 8) for y in (-0.09, 0.09)] + \
       [(x, y) for x in (-0.102, 0.038) for y in _lin(-0.09, 0.09, 8)]
WHEEL = {s: [(x, s * 0.084 + dy) for x in _lin(-0.0325, 0.0325, 5) for dy in (-0.009, 0.0, 0.009)] for s in (-1, 1)}


def _world(pts, x, y, th):
    c, s = math.cos(th), math.sin(th)
    return [(x + px * c - py * s, y + px * s + py * c) for px, py in pts]


class Monitor:
    def __init__(self, task=2, x0=0.2, y0=None):
        self.task = task
        self.x0 = x0
        self.y0 = y0 if y0 is not None else (-0.21 if task == 2 else 0.0)
        self.lines = [-0.42, 0.0, 0.42] if task == 2 else [-0.21, 0.21]
        self.divider = 0.0 if task == 2 else None
        self.boxes = [(4.0, -0.21), (8.0, 0.21)] if task == 2 else []
        self.centres = [-0.21, 0.21] if task == 2 else [0.0]
        self.t_move = None
        self.t_end = None
        self.t_stop = None
        self.touching = {}
        self.touches = {l: 0 for l in self.lines}
        self.clear = [9.0] * len(self.boxes)
        self.sum_sq, self.n_follow, self.max_dev = 0.0, 0, 0.0
        self.finished = False

    def update(self, t, xo, yo, th, v, state):
        x, y = self.x0 + xo, self.y0 + yo
        if self.t_move is None and abs(v) > 0.02:
            self.t_move = t
        if self.t_end is None and x + FRONT * math.cos(th) >= TRACK:
            self.t_end = t
        # wheels on tape
        for side, pts in WHEEL.items():
            wp = _world(pts, x, y, th)
            for line in self.lines:
                on = any(abs(py - line) < TAPE_HALF for _, py in wp)
                key = (side, line)
                if on and not self.touching.get(key, False):
                    self.touches[line] += 1
                self.touching[key] = on
        # distance to the boxes
        bp = _world(BODY, x, y, th)
        for i, (bx, by) in enumerate(self.boxes):
            d = min(math.hypot(max(abs(px - bx) - BOX_HALF, 0), max(abs(py - by) - BOX_HALF, 0)) for px, py in bp)
            self.clear[i] = min(self.clear[i], d)
        # lane keeping while the controller is just following the lane
        if state == 'FOLLOW':
            dev = y - min(self.centres, key=lambda c: abs(y - c))
            self.sum_sq += dev * dev
            self.n_follow += 1
            self.max_dev = max(self.max_dev, abs(dev))
        if state == 'FINISHED' and abs(v) < 0.01 and self.t_stop is None:
            self.t_stop = t
            self.finished = True

    def summary(self):
        t0 = self.t_move if self.t_move is not None else 0.0
        outer = sum(n for l, n in self.touches.items() if l != self.divider)
        div = self.touches.get(self.divider, 0) if self.divider is not None else 0
        return dict(
            time_to_end_line=(self.t_end - t0) if self.t_end is not None else None,
            run_time=(self.t_stop - t0) if self.t_stop is not None else None,
            touches_outer=outer, touches_divider=div,
            clearance=list(self.clear),
            rms_follow=math.sqrt(self.sum_sq / self.n_follow) if self.n_follow else 0.0,
            max_follow=self.max_dev)

    def text(self):
        s = self.summary()
        f = lambda v: ('%.1f s' % v) if v is not None else 'not reached'
        lines = ['RUN RESULT (task %d)' % self.task,
                 '  time from first movement to the end line: %s' % f(s['time_to_end_line']),
                 '  time until stopped: %s' % f(s['run_time']),
                 '  wheel touched an OUTER line: %d time(s)  <- each one is a penalty point' % s['touches_outer']]
        if self.divider is not None:
            lines.append('  wheel touched the MIDDLE line: %d time(s)  (2 per lane change: one per wheel)' % s['touches_divider'])
            lines.append('  closest approach to the boxes: ' + ', '.join('%.3f m' % c for c in s['clearance']))
        lines.append('  lane keeping while following: RMS %.3f m, max %.3f m' % (s['rms_follow'], s['max_follow']))
        return '\n'.join(lines)
