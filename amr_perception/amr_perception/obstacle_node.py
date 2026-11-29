#!/usr/bin/env python3
"""ROS2 node around obstacle_core.

Subscribes:  /scan  sensor_msgs/LaserScan
Publishes:   /obstacles           std_msgs/Float32MultiArray  3 numbers per object, nearest first:
                                  [x_near, y_mean, width]  (m, robot frame: x forward, y left, origin = wheel axle).
                                  x_near < 0 means the object is (partly) beside or behind the axle, i.e. being passed
             /obstacle/blocking   std_msgs/Bool     true if an object is inside the robot's own corridor
             /obstacle/distance   std_msgs/Float32  distance ahead of the axle to the nearest blocking object (inf if none)
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, Float32MultiArray

from amr_perception import obstacle_core as oc

TUNABLE = ('lidar_x', 'x_min', 'x_max', 'y_max', 'gap', 'min_points', 'min_width', 'max_width', 'corridor_half')


class ObstacleNode(Node):
    def __init__(self):
        super().__init__('obstacle_node')
        for k in TUNABLE:
            self.declare_parameter(k, oc.DEFAULTS[k])
        self.blocking = False
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.pub_all = self.create_publisher(Float32MultiArray, '/obstacles', 10)
        self.pub_blocking = self.create_publisher(Bool, '/obstacle/blocking', 10)
        self.pub_dist = self.create_publisher(Float32, '/obstacle/distance', 10)
        self.get_logger().info('obstacle_node started, waiting for /scan')

    def on_scan(self, msg):
        params = {k: self.get_parameter(k).value for k in TUNABLE}
        obs = oc.detect(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, params)
        flat = []
        for o in obs:
            flat += [o['x_near'], o['y_mean'], o['width']]
        self.pub_all.publish(Float32MultiArray(data=flat))
        blockers = [o for o in obs if o['blocking']]
        now = bool(blockers)
        self.pub_blocking.publish(Bool(data=now))
        self.pub_dist.publish(Float32(data=max(0.0, float(blockers[0]['x_near'])) if blockers else float('inf')))
        if now != self.blocking:
            self.blocking = now
            if now:
                self.get_logger().info('obstacle ahead at %.2f m' % max(0.0, blockers[0]['x_near']))
            else:
                self.get_logger().info('path clear')


def main():
    rclpy.init()
    node = ObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
