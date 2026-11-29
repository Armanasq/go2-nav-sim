#!/usr/bin/env python3
"""Smallest forward command CHAMP turns into walking. Needs Gazebo + robot only (up.sh room with NAV=0).
usage: python3 deadzone.py [vx ...]          default 0.03 0.05 0.07 0.09 0.11 0.13 0.15 0.20 0.25
Each command is held 6 simulated seconds; the true speed is measured over its last 4 s. Prints one line per command."""
import math, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class N(Node):
    def __init__(self):
        super().__init__('s10_deadzone', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.gt = []
        self.create_subscription(Odometry, '/odom_gt', lambda m: self.gt.append(
            (self.now(), m.pose.pose.position.x, m.pose.pose.position.y)), 50)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def hold(self, vx, secs):
        t0 = self.now(); m = Twist(); m.linear.x = vx
        while self.now() - t0 < secs:
            self.pub.publish(m); time.sleep(0.05)
        return t0


def main():
    rclpy.init(); n = N()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    while not n.gt:
        time.sleep(0.1)
    n.hold(0.0, 2.0)
    for vx in [float(v) for v in sys.argv[1:]] or [0.03, 0.05, 0.07, 0.09, 0.11, 0.13, 0.15, 0.20, 0.25]:
        t0 = n.hold(vx, 6.0)
        g = [r for r in n.gt if r[0] >= t0 + 2.0]
        v = math.hypot(g[-1][1] - g[0][1], g[-1][2] - g[0][2]) / (g[-1][0] - g[0][0])
        print(f'cmd {vx:.2f} m/s -> true {v:.3f} m/s', flush=True)
        n.hold(0.0, 2.0)
    n.hold(0.0, 1.0)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
