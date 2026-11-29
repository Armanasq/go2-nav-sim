#!/usr/bin/env python3
"""Experiment only: a pure delay between Nav2 and the safety node, on simulated time.
nav/cmd_vel -> [hold every message `delay` s] -> nav/cmd_vel_delayed. capstone.launch.py starts it when delay:=D > 0
and moves the safety node's input to nav/cmd_vel_delayed (README, Try this 4)."""
import collections

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist


class Delay(Node):
    def __init__(self):
        super().__init__('cmd_delay', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.delay = float(self.declare_parameter('delay', 0.0).value or 0.0)
        self.q = collections.deque()
        self.pub = self.create_publisher(Twist, 'nav/cmd_vel_delayed', 10)
        self.create_subscription(Twist, 'nav/cmd_vel', lambda m: self.q.append((self.now(), m)), 50)
        self.create_timer(0.005, self.tick)        # every /clock step (200 Hz simulated): adds at most 5 ms on top of delay
        self.get_logger().info(f'nav/cmd_vel -> nav/cmd_vel_delayed  delay {self.delay} s')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        t = self.now()
        while self.q and self.q[0][0] + self.delay <= t:
            self.pub.publish(self.q.popleft()[1])


def main():
    rclpy.init()
    node = Delay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
