#!/usr/bin/env python3
"""Save one frame from /camera/image_raw to samples/<name>.png"""
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

name = sys.argv[1]
out_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'samples')
os.makedirs(out_dir, exist_ok=True)

rclpy.init()
node = Node('save_frame')
got = []
node.create_subscription(Image, '/camera/image_raw', got.append, qos_profile_sensor_data)
t0 = time.time()
while not got and time.time() - t0 < 30:
    rclpy.spin_once(node, timeout_sec=0.5)
if not got:
    print('no image received')
    sys.exit(1)

m = got[0]
img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
if m.encoding == 'rgb8':
    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
path = os.path.normpath(os.path.join(out_dir, name + '.png'))
cv2.imwrite(path, img)
print('saved', path, m.width, m.height, m.encoding)
node.destroy_node()
rclpy.shutdown()
