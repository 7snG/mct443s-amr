#!/usr/bin/env python3
"""Run the lane detector on saved frames and compare with the true robot pose.

    python3 tools/test_samples.py [folder_with_pngs]

Debug images (red = tape found, green = fitted lines, blue = lane centre) go to /tmp/lane_debug/.
"""
import os
import sys

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from amr_perception import lane_core as lc  # noqa: E402

folder = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser('~/ros2_ws/src/amr_description/samples')
# name: (true lateral error in m, + = lane centre left of robot; true heading error in rad)
truth = {'t1_center': (0.0, 0.0), 't1_left8': (-0.08, 0.0), 't1_right8': (0.08, 0.0),
         't1_yaw10': (0.0, -0.17), 't2_right': (0.0, 0.0), 't2_obstacle': (0.0, 0.0)}
os.makedirs('/tmp/lane_debug', exist_ok=True)
cam = lc.Camera()
for name, (ey, epsi) in truth.items():
    path = os.path.join(folder, name + '.png')
    img = cv2.imread(path)
    if img is None:
        print(name, ': file not found in', folder)
        continue
    res = lc.detect(img, cam)
    cv2.imwrite('/tmp/lane_debug/%s.png' % name, lc.draw_debug(img, cam, res))
    print('%-12s valid=%s lines=%d  offset=%+.3f (true %+.3f)  heading=%+.3f (true %+.3f)' % (
        name, res['valid'], len(res['lines']), res['lateral_error'], ey, res['heading_error'], epsi))
