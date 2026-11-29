#!/usr/bin/env python3
"""Save one RGB image, the depth image with the same stamp, the camera intrinsics and the true pose to an .npz file.
usage: python3 projects/p09_see-and-reach/snapshot.py OUT.npz"""
import math, sys
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

A = (-4.5, -3.5)                                   # /odom_gt + A = world


def main():
    rclpy.init()
    node = rclpy.create_node('p09_snapshot')
    q = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
    rgb, depth, got = {}, {}, {}
    stamp = lambda m: (m.header.stamp.sec, m.header.stamp.nanosec)
    node.create_subscription(Image, '/camera/image_raw', lambda m: rgb.__setitem__(stamp(m), m), q)
    node.create_subscription(Image, '/camera/depth/image_raw', lambda m: depth.__setitem__(stamp(m), m), q)
    node.create_subscription(CameraInfo, '/camera/camera_info', lambda m: got.setdefault('info', m), q)
    node.create_subscription(Odometry, '/odom_gt', lambda m: got.__setitem__('gt', m.pose.pose), 10)
    while not (rgb.keys() & depth.keys() and len(got) == 2):      # wait for an RGB and a depth image with the same stamp
        rclpy.spin_once(node, timeout_sec=1.0)
    s = min(rgb.keys() & depth.keys())
    c, d, p = rgb[s], depth[s], got['gt']
    o = p.orientation
    pose = (p.position.x + A[0], p.position.y + A[1], math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y ** 2 + o.z ** 2)))
    np.savez_compressed(sys.argv[1], rgb=np.frombuffer(c.data, np.uint8).reshape(c.height, c.width, 3),
                        depth=np.frombuffer(d.data, np.float32).reshape(d.height, d.width),
                        K=np.array(got['info'].k).reshape(3, 3), pose=np.array(pose))
    print(f'{sys.argv[1]}: {c.width}x{c.height} at t={s[0]}.{s[1] // 10**6:03d}, base at ({pose[0]:.2f}, {pose[1]:.2f}), '
          f'yaw {math.degrees(pose[2]):+.1f} deg')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
