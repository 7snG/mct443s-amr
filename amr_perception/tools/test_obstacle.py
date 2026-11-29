#!/usr/bin/env python3
"""Test the obstacle detector on simulated LiDAR scans (no ROS or Gazebo needed).

    python3 tools/test_obstacle.py

A fake LiDAR with the same settings as the simulated one (360 rays, 0.12-3.5 m, 1 cm noise) is
ray-cast against 20 x 20 cm boxes placed at known positions in the robot frame.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from amr_perception import obstacle_core as oc  # noqa: E402

LIDAR_X = -0.032
N, A_MIN, A_MAX = 360, 0.0, 6.28
R_MIN, R_MAX = 0.12, 3.5
INC = (A_MAX - A_MIN) / (N - 1)


def fake_scan(boxes, seed=0, noise=0.01):
    """boxes: list of (cx, cy, size) in the robot frame. Returns the ranges list, like a LaserScan."""
    rng = np.random.default_rng(seed)
    ranges = np.full(N, np.inf)
    for i in range(N):
        a = A_MIN + INC * i
        ox, oy, dx, dy = LIDAR_X, 0.0, math.cos(a), math.sin(a)
        best = np.inf
        for cx, cy, s in boxes:
            lo = np.array([cx - s / 2, cy - s / 2])
            hi = np.array([cx + s / 2, cy + s / 2])
            t0, t1 = 0.0, np.inf
            for o, d, l, h in ((ox, dx, lo[0], hi[0]), (oy, dy, lo[1], hi[1])):
                if abs(d) < 1e-9:
                    if o < l or o > h:
                        t0, t1 = 1, 0
                else:
                    ta, tb = (l - o) / d, (h - o) / d
                    t0, t1 = max(t0, min(ta, tb)), min(t1, max(ta, tb))
            if t0 <= t1:
                best = min(best, t0)
        if R_MIN <= best <= R_MAX:
            ranges[i] = best + rng.normal(0, noise)
        else:
            ranges[i] = np.inf
    return ranges


cases = [
    ('empty road', [], None),
    ('box dead ahead, 1.0 m (Task 2 right lane)', [(1.0, 0.0, 0.2)], (0.90, 0.0, True)),
    ('box 3.0 m ahead (near the LiDAR range limit)', [(3.0, 0.0, 0.2)], None),
    ('box in the other lane, 1.0 m, 0.42 m to the left', [(1.0, 0.42, 0.2)], (0.90, 0.42, False)),
    ('box 0.15 m to the left, 0.6 m ahead (partly in my corridor)', [(0.6, 0.15, 0.2)], (0.50, 0.15, True)),
    ('box beside the robot (x = 0, 0.3 m left): being passed', [(0.0, 0.30, 0.2)], 'beside'),
    ('box behind the robot (x = -0.3, 0.3 m left): passed', [(-0.3, 0.30, 0.2)], 'behind'),
    ('two boxes: right lane at 1.0 m and left lane at 1.4 m', [(1.0, 0.0, 0.2), (1.4, 0.42, 0.2)], 'two'),
]

ok = True
for name, boxes, expect in cases:
    obs = oc.detect(fake_scan(boxes), A_MIN, INC, R_MIN, R_MAX)
    print(name)
    for o in obs:
        print('    x_near=%.3f  y=%+.3f  width=%.3f  points=%d  blocking=%s' % (
            o['x_near'], o['y_mean'], o['width'], o['n'], o['blocking']))
    if not obs:
        print('    (nothing detected)')
    # simple checks
    if expect is None:
        good = len(obs) == 0      # nothing to see: empty road, or a box beyond the 1.5 m look-ahead
    elif expect == 'beside':
        good = len(obs) == 1 and abs(obs[0]['y_mean'] - 0.20) < 0.06 and not obs[0]['blocking']
    elif expect == 'behind':
        good = len(obs) == 1 and obs[0]['x_mean'] < -0.1 and not obs[0]['blocking']
    elif expect == 'two':
        good = len(obs) == 2 and obs[0]['blocking'] and not obs[1]['blocking']
    else:
        xn, ym, bl = expect
        good = len(obs) == 1 and abs(obs[0]['x_near'] - xn) < 0.05 and abs(obs[0]['y_mean'] - ym) < 0.05 and obs[0]['blocking'] == bl
    print('    ->', 'OK' if good else 'CHECK THIS')
    ok &= good
print('ALL OK' if ok else 'SOME CHECKS FAILED')
