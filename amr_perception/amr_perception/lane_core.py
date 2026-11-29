"""Lane detection core (no ROS here, so it can be tested on saved images).

Idea: find the dark, neutral-coloured tape in the camera image, turn each tape pixel
into a point on the ground plane (robot frame: x forward, y left, meters), fit straight
lines to those points, then work out where the lane centre is relative to the robot.
"""
import math

import cv2
import numpy as np


class Camera:
    """Pinhole camera looking down at the ground. Robot frame origin = middle of the wheel axle."""

    def __init__(self, width=640, height=480, hfov=1.396, cam_x=0.076, cam_z=0.11, pitch=0.5,
                 fx=None, fy=None, cx=None, cy=None):
        self.w, self.h = width, height
        self.fx = fx if fx else (width / 2.0) / math.tan(hfov / 2.0)
        self.fy = fy if fy else self.fx
        self.cx = cx if cx is not None else width / 2.0
        self.cy = cy if cy is not None else height / 2.0
        self.cam_x, self.cam_z, self.pitch = cam_x, cam_z, pitch

    def to_ground(self, u, v):
        """Pixel (continuous coords, u right, v down) -> ground (x forward, y left) in the robot frame.
        Returns arrays; points at or above the horizon come back as NaN."""
        a = (np.asarray(u, float) - self.cx) / self.fx
        b = (np.asarray(v, float) - self.cy) / self.fy
        s, c = math.sin(self.pitch), math.cos(self.pitch)
        denom = s + b * c                      # > 0 only for rays that hit the ground
        with np.errstate(divide='ignore', invalid='ignore'):
            t = np.where(denom > 1e-6, self.cam_z / denom, np.nan)
        x = t * (c - b * s) + self.cam_x
        y = -a * t
        return x, y

    def ground_to_pixel(self, x, y):
        """Inverse of to_ground (used only to draw the fitted lines on the debug image)."""
        s, c = math.sin(self.pitch), math.cos(self.pitch)
        xr = np.asarray(x, float) - self.cam_x
        yr = np.asarray(y, float)
        # camera-frame vector (forward, left, up) of the ground point, before undoing the pitch
        px, pz = xr, -self.cam_z
        fwd = c * px - s * pz
        up = s * px + c * pz
        with np.errstate(divide='ignore', invalid='ignore'):
            u = self.cx - self.fx * yr / fwd
            v = self.cy - self.fy * up / fwd
        return u, v


DEFAULTS = dict(
    dark_max=60,         # tape is darker than this (0-255). Floor is about 180, box shadow about 85
    neutral_max=8,       # tape is grey: max(R,G,B) - min(R,G,B) must be small. Brown boxes are not.
    x_min=0.30,          # use tape between these distances ahead of the wheel axle (m)
    x_max=1.10,
    max_run=90,          # ignore horizontal dark runs wider than this many pixels
    ransac_iters=150,
    inlier_tol=0.012,    # m, a point is on a line if it is this close (tape half-width is 0.01)
    remove_tol=0.03,
    min_points=20,
    min_span=0.20,       # a line must cover at least this much distance (m)
    max_lines=4,
    slope_spread=0.30,   # reject lines whose slope differs from the strongest line by more than this
    x_bracket=0.35,      # distance used to decide which lines are left/right of the robot (m)
    lane_pitch=0.42,     # distance between neighbouring tape centre lines (m), used if one side is hidden
    pitch_tol=0.10,
)


def tape_mask(img_bgr, p):
    mx = img_bgr.max(axis=2).astype(np.int16)
    mn = img_bgr.min(axis=2).astype(np.int16)
    mask = (mx < p['dark_max']) & ((mx - mn) <= p['neutral_max'])
    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((1, 1), np.uint8))
    return mask.astype(bool)


def run_centres(mask, max_run):
    """For every image row, the centre of every horizontal run of tape pixels."""
    h, w = mask.shape
    pad = np.zeros((h, w + 2), np.int8)
    pad[:, 1:-1] = mask
    d = np.diff(pad, axis=1)
    rows_s, cols_s = np.where(d == 1)
    rows_e, cols_e = np.where(d == -1)
    # starts and ends come out in the same order, row by row
    widths = cols_e - cols_s
    keep = widths <= max_run
    u = (cols_s + cols_e) / 2.0           # continuous coordinate of the run centre
    v = rows_s + 0.5
    return u[keep], v[keep]


def _fit(x, y):
    A = np.stack([np.ones_like(x), x], axis=1)
    sol, *_ = np.linalg.lstsq(A, y, rcond=None)
    return sol[0], sol[1]          # c, m  (y = c + m x)


def find_lines(x, y, p, rng):
    pts = np.stack([x, y], axis=1)
    lines = []
    for _ in range(p['max_lines']):
        if len(pts) < p['min_points']:
            break
        best = None
        n = len(pts)
        for _ in range(p['ransac_iters']):
            i, j = rng.integers(0, n, 2)
            if abs(pts[i, 0] - pts[j, 0]) < 0.1:
                continue
            m = (pts[j, 1] - pts[i, 1]) / (pts[j, 0] - pts[i, 0])
            c = pts[i, 1] - m * pts[i, 0]
            inl = np.abs(pts[:, 1] - (c + m * pts[:, 0])) < p['inlier_tol']
            cnt = inl.sum()
            if best is None or cnt > best[0]:
                best = (cnt, inl)
        if best is None or best[0] < p['min_points']:
            break
        inl = best[1]
        c, m = _fit(pts[inl, 0], pts[inl, 1])
        near = np.abs(pts[:, 1] - (c + m * pts[:, 0])) < p['inlier_tol'] * 1.5
        if near.sum() >= p['min_points']:
            c, m = _fit(pts[near, 0], pts[near, 1])
        span = np.ptp(pts[near, 0])
        remove = np.abs(pts[:, 1] - (c + m * pts[:, 0])) < p['remove_tol']
        if span >= p['min_span']:
            lines.append(dict(c=c, m=m, n=int(near.sum()), span=float(span)))
        pts = pts[~remove]
    if lines:
        ref = max(lines, key=lambda L: L['n'])['m']
        lines = [L for L in lines if abs(L['m'] - ref) <= p['slope_spread']]
    return lines


def detect(img_bgr, cam, params=None, ignore=None, seed=1):
    """Return a dict with the lane estimate and the pieces used to compute it."""
    p = dict(DEFAULTS)
    if params:
        p.update(params)
    mask = tape_mask(img_bgr, p)
    if ignore is not None:
        mask &= ~ignore
    u, v = run_centres(mask, p['max_run'])
    x, y = cam.to_ground(u, v)
    ok = np.isfinite(x) & (x > p['x_min']) & (x < p['x_max'])
    x, y, u, v = x[ok], y[ok], u[ok], v[ok]
    rng = np.random.default_rng(seed)
    lines = find_lines(x, y, p, rng)

    out = dict(valid=False, lateral_error=0.0, heading_error=0.0, lines=lines, n_used=0,
               mask=mask, points=(x, y), pix=(u, v), centre=None)
    if not lines:
        return out

    # Lines in the lane are parallel: use one common slope (weighted by how many points each has).
    wsum = sum(L['n'] for L in lines)
    m_common = sum(L['m'] * L['n'] for L in lines) / wsum
    xb = p['x_bracket']
    for L in lines:
        L['y_br'] = L['c'] + L['m'] * xb                  # where the line is at x = x_bracket
        L['c_common'] = L['y_br'] - m_common * xb         # same line, but with the common slope, at x = 0
    lines.sort(key=lambda L: -L['y_br'])         # left to right

    left = [L for L in lines if L['y_br'] > 0]
    right = [L for L in lines if L['y_br'] <= 0]
    Lw = min(left, key=lambda L: L['y_br']) if left else None      # nearest on the left
    Rw = max(right, key=lambda L: L['y_br']) if right else None    # nearest on the right
    pitch = p['lane_pitch']
    if Lw and Rw:
        width = Lw['y_br'] - Rw['y_br']
        c_centre = 0.5 * (Lw['c_common'] + Rw['c_common'])
        n_used = 2
        # if the "lane" between them is far from the known lane width, trust the nearer line only
        if abs(width - pitch) > p['pitch_tol']:
            if abs(Lw['y_br']) < abs(Rw['y_br']):
                c_centre, n_used = Lw['c_common'] - pitch / 2, 1
            else:
                c_centre, n_used = Rw['c_common'] + pitch / 2, 1
    elif Lw:
        c_centre, n_used = Lw['c_common'] - pitch / 2, 1
    elif Rw:
        c_centre, n_used = Rw['c_common'] + pitch / 2, 1
    else:
        return out
    out.update(valid=True, lateral_error=float(c_centre), heading_error=float(math.atan(m_common)),
               n_used=n_used, centre=(c_centre, m_common), m_common=m_common)
    return out


def image_msg_to_bgr(height, width, step, encoding, data):
    """Convert the raw bytes of a sensor_msgs/Image (rgb8 or bgr8) to an OpenCV BGR array."""
    if encoding not in ('rgb8', 'bgr8'):
        raise ValueError('unsupported image encoding: ' + encoding)
    arr = np.frombuffer(data, np.uint8).reshape(height, step)[:, :width * 3].reshape(height, width, 3)
    if encoding == 'rgb8':
        arr = arr[:, :, ::-1]
    return np.ascontiguousarray(arr)


def draw_debug(img_bgr, cam, res, p=None):
    """Overlay: tape pixels in red, fitted lines in green, lane centre in blue, numbers in white."""
    p = dict(DEFAULTS, **(p or {}))
    out = img_bgr.copy()
    out[res['mask']] = (0, 0, 255)
    xs = np.linspace(p['x_min'], p['x_max'], 30)

    def poly(c, m, colour):
        u, v = cam.ground_to_pixel(xs, c + m * xs)
        pts = np.stack([u, v], axis=1)
        pts = pts[np.isfinite(pts).all(axis=1)].astype(np.int32)
        if len(pts) > 1:
            cv2.polylines(out, [pts.reshape(-1, 1, 2)], False, colour, 2)

    for L in res['lines']:
        poly(L['c'], L['m'], (0, 255, 0))
    if res['centre'] is not None:
        poly(res['centre'][0], res['centre'][1], (255, 128, 0))
    txt = 'offset %+.3f m  heading %+.3f rad  lines %d' % (res['lateral_error'], res['heading_error'], len(res['lines']))
    if not res['valid']:
        txt = 'NO LANE'
    cv2.putText(out, txt, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    return out
