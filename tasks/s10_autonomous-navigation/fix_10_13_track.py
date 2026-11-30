#!/usr/bin/env python3
"""10.13: log /amcl_pose and the true pose (/odom_gt + A, as bt_log.py) at 5 Hz.  usage: fix_10_13_track.py out.csv
Columns: t (sim s), gx gy (true), ax ay (AMCL, map frame), err (|AMCL - true|, m). Ctrl-C to stop."""
import math, sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped

A = (-4.5, -3.5)


class Track(Node):
    def __init__(self, path):
        super().__init__('fix_10_13_track', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.f, self.g, self.a, self.last = open(path, 'w'), None, None, -1.0
        self.f.write('t,gx,gy,ax,ay,err\n')
        self.create_subscription(Odometry, '/odom_gt', self.on_gt, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_a, QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_a(self, m):
        self.a = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_gt(self, m):
        t = self.get_clock().now().nanoseconds / 1e9
        if t - self.last < 0.2 or self.a is None:
            return
        self.last = t
        gx, gy = m.pose.pose.position.x + A[0], m.pose.pose.position.y + A[1]
        self.f.write(f'{t:.2f},{gx:.3f},{gy:.3f},{self.a[0]:.3f},{self.a[1]:.3f},{math.hypot(self.a[0]-gx, self.a[1]-gy):.3f}\n'); self.f.flush()


if __name__ == '__main__':
    rclpy.init(); n = Track(sys.argv[1])
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
