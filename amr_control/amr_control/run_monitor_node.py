#!/usr/bin/env python3
"""ROS2 node around run_monitor_core: prints a run result when the robot has finished, and appends it to a CSV file.

Subscribes: /odom, /controller/state.   Passive: it never sends commands.
Parameters: task (1 or 2), x0 (start x, m), y0 (start y, m; -0.21 for task 2, 0.0 for task 1), csv (output file)
"""
import math
import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from amr_control.run_monitor_core import Monitor


class RunMonitor(Node):
    def __init__(self):
        super().__init__('run_monitor')
        self.declare_parameter('task', 2)
        self.declare_parameter('x0', 0.2)
        self.declare_parameter('y0', -0.21)
        self.declare_parameter('csv', os.path.expanduser('~/ros2_ws/run_log.csv'))
        self.mon = Monitor(int(self.get_parameter('task').value), float(self.get_parameter('x0').value),
                           float(self.get_parameter('y0').value))
        self.state = 'WAIT'
        self.done = False
        self.create_subscription(String, '/controller/state', self.on_state, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.get_logger().info('run_monitor started for task %d' % self.mon.task)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, msg):
        self.state = msg.data

    def on_odom(self, msg):
        if self.done:
            return
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.mon.update(self.now(), msg.pose.pose.position.x, msg.pose.pose.position.y, yaw,
                        msg.twist.twist.linear.x, self.state)
        if self.mon.finished:
            self.done = True
            for line in self.mon.text().split('\n'):
                self.get_logger().info(line)
            self.save()

    def save(self):
        s = self.mon.summary()
        path = self.get_parameter('csv').value
        new = not os.path.exists(path)
        try:
            with open(path, 'a') as f:
                if new:
                    f.write('date,task,time_to_end_line_s,run_time_s,outer_touches,middle_touches,clearance_m,rms_follow_m,max_follow_m\n')
                f.write('%s,%d,%s,%s,%d,%d,%s,%.4f,%.4f\n' % (
                    time.strftime('%Y-%m-%d %H:%M:%S'), self.mon.task,
                    '%.2f' % s['time_to_end_line'] if s['time_to_end_line'] is not None else '',
                    '%.2f' % s['run_time'] if s['run_time'] is not None else '',
                    s['touches_outer'], s['touches_divider'], ' '.join('%.3f' % c for c in s['clearance']),
                    s['rms_follow'], s['max_follow']))
            self.get_logger().info('saved to %s' % path)
        except OSError as e:
            self.get_logger().warn('could not write %s: %s' % (path, e))


def main():
    rclpy.init()
    node = RunMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
