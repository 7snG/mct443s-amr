"""Obstacle detection core (no ROS here, so it can be tested without a simulator).

Turns one LiDAR scan into a list of obstacles in the ROBOT frame
(origin = middle of the wheel axle, x forward, y left, meters).
Nothing here knows where the obstacles are in the world: it only looks at what the LiDAR sees.
"""
import math

import numpy as np

DEFAULTS = dict(
    lidar_x=-0.032,       # LiDAR position relative to the wheel axle (m, forward). Burger: 3.2 cm behind it
    x_min=-0.60,          # look from 0.6 m behind the axle (to know when an object has been passed) ...
    x_max=1.50,           # ... to 1.5 m ahead of it (m)
    y_max=0.75,           # and no further than this to the left/right (covers both lanes)
    gap=0.07,             # two neighbouring LiDAR points further apart than this belong to different objects (m)
    min_points=3,         # an object needs at least this many LiDAR points
    min_width=0.04,       # object width limits (m)
    max_width=0.50,
    corridor_half=0.14,   # robot half width (0.09) plus a safety margin (m): objects inside |y| < this are "blocking"
                          # (only objects at least partly ahead of the axle count as blocking)
)


def scan_to_xy(ranges, angle_min, angle_inc, range_min, range_max, lidar_x):
    """LiDAR ranges -> points (x, y) in the robot frame, plus each point's angle wrapped to [-pi, pi)."""
    r = np.asarray(ranges, float)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    r, a = r[ok], a[ok]
    a = (a + math.pi) % (2 * math.pi) - math.pi
    order = np.argsort(a)            # the front of the robot is angle 0, which sits at BOTH ends of a 0..2pi scan
    r, a = r[order], a[order]
    return lidar_x + r * np.cos(a), r * np.sin(a), a


def find_obstacles(x, y, a, angle_inc, p=None):
    p = dict(DEFAULTS, **(p or {}))
    roi = (x > p['x_min']) & (x < p['x_max']) & (np.abs(y) < p['y_max'])
    x, y, a = x[roi], y[roi], a[roi]
    if len(x) == 0:
        return []
    d = np.hypot(np.diff(x), np.diff(y))
    da = np.diff(a)
    breaks = np.where((d > p['gap']) | (da > 2.5 * angle_inc))[0] + 1
    out = []
    for cx, cy in zip(np.split(x, breaks), np.split(y, breaks)):
        if len(cx) < p['min_points']:
            continue
        width = float(cy.max() - cy.min())
        size = max(width, float(cx.max() - cx.min()))     # an object seen from the side is long in x, not in y
        if not (p['min_width'] <= size <= p['max_width']):
            continue
        out.append(dict(x_near=float(cx.min()), x_far=float(cx.max()), x_mean=float(cx.mean()), y_mean=float(cy.mean()),
                        y_min=float(cy.min()), y_max=float(cy.max()), width=width, n=int(len(cx))))
    out.sort(key=lambda o: o['x_near'])
    for o in out:
        o['blocking'] = bool(o['y_min'] < p['corridor_half'] and o['y_max'] > -p['corridor_half'] and o['x_far'] > 0.0)
    return out


def detect(ranges, angle_min, angle_inc, range_min, range_max, params=None):
    p = dict(DEFAULTS, **(params or {}))
    x, y, a = scan_to_xy(ranges, angle_min, angle_inc, range_min, range_max, p['lidar_x'])
    return find_obstacles(x, y, a, angle_inc, p)
