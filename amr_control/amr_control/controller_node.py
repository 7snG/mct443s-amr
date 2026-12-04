#!/usr/bin/env python3
"""ROS2 node around controller_core.

Subscribes:  /lane/offset, /lane/heading_error, /lane/valid, /lane/lines     (from lane_node)
             /obstacle/blocking, /obstacle/distance                           (from obstacle_node)
             /odom, /imu
Publishes:   /cmd_vel (TwistStamped)       what the robot is told to do
             /controller/state (String)    WAIT, FOLLOW, CHANGE, STOP or FINISHED

Run it with  --ros-args -p use_sim_time:=true  in the simulation (the launch files do this).
All numbers in controller_core.DEFAULTS are ROS parameters, so they can be changed while it runs:
    ros2 param set /controller_node v_ref 0.18
"""
import math

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

from amr_control.controller_core import DEFAULTS, Controller


class ControllerNode(Node):
    def __init__(self):
        super().__init__('controller_node')
        for k, v in DEFAULTS.items():
            self.declare_parameter(k, v)
        self.ctl = Controller()
        self._sync_params()

        self.offset = 0.0
        self.heading = 0.0
        self.valid = False
        self.n_log = 0
        self.last_state = None

        self.create_subscription(Float32, '/lane/offset', self.on_offset, 10)
        self.create_subscription(Float32, '/lane/heading_error', self.on_heading, 10)
        self.create_subscription(Bool, '/lane/valid', self.on_valid, 10)
        self.create_subscription(Float32MultiArray, '/lane/lines', self.on_lines, 10)
        self.create_subscription(Bool, '/obstacle/blocking', self.on_blocking, 10)
        self.create_subscription(Float32, '/obstacle/distance', self.on_distance, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, 50)
        self.pub_cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.pub_state = self.create_publisher(String, '/controller/state', 10)
        self.blocking = False
        self.distance = float('inf')
        self.create_timer(0.02, self.on_timer)
        self.get_logger().info('controller_node started in %s mode, waiting for lane, odometry and IMU data'
                               % self.get_parameter('mode').value)

    # -------------------------------------------------------------- helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _sync_params(self):
        for k in DEFAULTS:
            self.ctl.p[k] = self.get_parameter(k).value

    # ------------------------------------------------------------- callbacks
    def on_offset(self, msg):
        self.offset = msg.data

    def on_heading(self, msg):
        # lane_node publishes offset, heading and valid one after the other for each camera frame;
        # the heading message comes second, so it is the moment to hand the pair to the controller
        self.heading = msg.data
        self.ctl.update_lane(self.now(), True, self.offset, self.heading)

    def on_valid(self, msg):
        self.valid = msg.data
        if not msg.data:
            self.ctl.update_lane(self.now(), False, 0.0, 0.0)

    def on_lines(self, msg):
        self.ctl.update_lines(self.now(), list(msg.data))

    def on_blocking(self, msg):
        self.blocking = msg.data
        self.ctl.update_obstacle(self.now(), self.blocking, self.distance)

    def on_distance(self, msg):
        self.distance = msg.data
        self.ctl.update_obstacle(self.now(), self.blocking, self.distance)

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.ctl.update_odom(self.now(), msg.twist.twist.linear.x,
                             msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def on_imu(self, msg):
        self.ctl.update_imu(self.now(), msg.angular_velocity.z)

    def on_timer(self):
        self._sync_params()
        v, w = self.ctl.step(self.now())
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.twist.linear.x = float(v)
        cmd.twist.angular.z = float(w)
        self.pub_cmd.publish(cmd)
        if self.ctl.state != self.last_state:
            self.last_state = self.ctl.state
            self.pub_state.publish(String(data=self.ctl.state))
        while self.n_log < len(self.ctl.log):
            self.get_logger().info(self.ctl.log[self.n_log][1])
            self.n_log += 1


def main():
    rclpy.init()
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    # leave the robot stopped
    try:
        stop = TwistStamped()
        stop.header.stamp = node.get_clock().now().to_msg()
        node.pub_cmd.publish(stop)
    except Exception:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
