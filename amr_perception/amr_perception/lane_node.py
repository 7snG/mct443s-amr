#!/usr/bin/env python3
"""ROS2 node around lane_core.

Subscribes:  /camera/image_raw, /camera/camera_info
Publishes:   /lane/offset         std_msgs/Float32   lane centre position at the wheel axle (m), + = lane centre is LEFT of the robot
             /lane/heading_error  std_msgs/Float32   lane direction relative to robot heading (rad), + = lane points LEFT of the robot
             /lane/valid          std_msgs/Bool      false when no tape was found
             /lane/lines          std_msgs/Float32MultiArray   position (m) of every detected tape line at the axle, left to right
             /lane/debug_image    sensor_msgs/Image  camera image with the detection drawn on it
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float32, Float32MultiArray

from amr_perception import lane_core as lc

TUNABLE = ('lane_pitch', 'dark_max', 'x_min', 'x_max')


class LaneNode(Node):
    def __init__(self):
        super().__init__('lane_node')
        # Camera mount in the robot frame (origin = middle of the wheel axle). Defaults match the simulated camera.
        self.declare_parameter('cam_x', 0.076)     # m ahead of the axle
        self.declare_parameter('cam_z', 0.11)      # m above the ground
        self.declare_parameter('pitch', 0.5)       # rad, positive = looking down
        self.declare_parameter('hfov', 1.396)      # rad, only used if no camera_info arrives
        self.declare_parameter('lane_pitch', 0.42)  # m between neighbouring tape centre lines
        self.declare_parameter('dark_max', 60)
        self.declare_parameter('x_min', 0.30)
        self.declare_parameter('x_max', 1.10)
        self.declare_parameter('publish_debug', True)

        self.info = None
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.pub_offset = self.create_publisher(Float32, '/lane/offset', 10)
        self.pub_heading = self.create_publisher(Float32, '/lane/heading_error', 10)
        self.pub_valid = self.create_publisher(Bool, '/lane/valid', 10)
        self.pub_lines = self.create_publisher(Float32MultiArray, '/lane/lines', 10)
        self.pub_debug = self.create_publisher(Image, '/lane/debug_image', 1)
        self.get_logger().info('lane_node started, waiting for /camera/image_raw')

    def on_info(self, msg):
        self.info = msg

    def make_camera(self, w, h):
        g = self.get_parameter
        kw = dict(width=w, height=h, hfov=g('hfov').value,
                  cam_x=g('cam_x').value, cam_z=g('cam_z').value, pitch=g('pitch').value)
        if self.info is not None and self.info.width == w and self.info.k[0] > 0:
            k = self.info.k
            kw.update(fx=k[0], fy=k[4], cx=k[2], cy=k[5])
        return lc.Camera(**kw)

    def on_image(self, msg):
        try:
            img = lc.image_msg_to_bgr(msg.height, msg.width, msg.step, msg.encoding, msg.data)
        except ValueError as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)
            return
        cam = self.make_camera(msg.width, msg.height)
        params = {k: self.get_parameter(k).value for k in TUNABLE}
        res = lc.detect(img, cam, params)

        self.pub_valid.publish(Bool(data=bool(res['valid'])))
        if res['valid']:
            self.pub_offset.publish(Float32(data=float(res['lateral_error'])))
            self.pub_heading.publish(Float32(data=float(res['heading_error'])))
        self.pub_lines.publish(Float32MultiArray(data=[float(L['c_common']) for L in res['lines']]))

        if self.get_parameter('publish_debug').value and self.pub_debug.get_subscription_count() > 0:
            out = lc.draw_debug(img, cam, res, params)
            m = Image()
            m.header = msg.header
            m.height, m.width = out.shape[:2]
            m.encoding = 'bgr8'
            m.is_bigendian = 0
            m.step = m.width * 3
            m.data = out.tobytes()
            self.pub_debug.publish(m)


def main():
    rclpy.init()
    node = LaneNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
