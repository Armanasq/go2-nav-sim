#!/usr/bin/env python3
"""Count RGB and depth images received in 20 s of wall time with a best-effort or a reliable subscription.
usage: python3 projects/p09_see-and-reach/qos_check.py best_effort|reliable"""
import sys, time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image

rclpy.init()
node = rclpy.create_node('qos_check')
qos = qos_profile_sensor_data if sys.argv[1] == 'best_effort' else QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
got = {'rgb': set(), 'depth': set()}
stamp = lambda m: (m.header.stamp.sec, m.header.stamp.nanosec)
node.create_subscription(Image, '/camera/image_raw', lambda m: got['rgb'].add(stamp(m)), qos)
node.create_subscription(Image, '/camera/depth/image_raw', lambda m: got['depth'].add(stamp(m)), qos)
t0 = time.time()
while time.time() - t0 < 20:
    rclpy.spin_once(node, timeout_sec=0.1)
print(f'{sys.argv[1]}: {len(got["rgb"])} RGB, {len(got["depth"])} depth, {len(got["rgb"] & got["depth"])} pairs with the same stamp in 20 s')
