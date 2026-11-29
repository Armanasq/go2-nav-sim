#!/usr/bin/env python3
"""Turn the robot on the spot until its true heading is YAW, then stop. Sets up a start pose after Nav2; never used by
the servo. Nav2 turns to the goal heading only when it reaches the goal, so a walk that stops short leaves any heading.
usage: python3 projects/p09_see-and-reach/face.py YAW      (world yaw in rad, e.g. 3.1416 for west)"""
import math, sys
import rclpy, rclpy.parameter
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.signals import SignalHandlerOptions

TOL, TIMEOUT = math.radians(3), 30.0             # stop within 3 deg; give up after 30 s of simulated time
A, B, NEAR = (-4.5, -3.5), (4.0, 3.0), 1.5       # make_arena.py; /odom_gt + A = world. Closer to B than NEAR is no trial


def main():
    goal = float(sys.argv[1])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)     # keep the context on Ctrl-C so the zero twist goes out
    n = rclpy.create_node('p09_face', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    pub = n.create_publisher(Twist, '/cmd_vel', 10)
    yaw = {}
    def on_gt(m):
        q = m.pose.pose.orientation
        yaw['v'] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        yaw['b'] = math.hypot(m.pose.pose.position.x + A[0] - B[0], m.pose.pose.position.y + A[1] - B[1])
    n.create_subscription(Odometry, '/odom_gt', on_gt, 10)
    t = Twist()
    try:
        while 'v' not in yaw or n.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(n, timeout_sec=0.1)
        t_end = n.get_clock().now().nanoseconds * 1e-9 + TIMEOUT
        while n.get_clock().now().nanoseconds * 1e-9 < t_end:
            e = math.atan2(math.sin(goal - yaw['v']), math.cos(goal - yaw['v']))
            if abs(e) < TOL:
                break
            t.angular.z = math.copysign(min(0.5, max(0.2, abs(e))), e)    # CHAMP turns at most 0.5 rad/s
            pub.publish(t)
            rclpy.spin_once(n, timeout_sec=0.05)
    finally:
        t.angular.z = 0.0
        for _ in range(10):                                          # CHAMP walks on the last command: send zero
            pub.publish(t); rclpy.spin_once(n, timeout_sec=0.05)
        d = yaw.get('b', math.nan)
        print(f'face: yaw {math.degrees(yaw.get("v", math.nan)):+.1f} deg (asked {math.degrees(goal):+.1f}), {d:.2f} m from B'
              + (f'  WARNING: closer than {NEAR} m, run go_to_goal.py again' if d < NEAR else ''), flush=True)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
