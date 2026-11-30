#!/usr/bin/env python3
"""Record every /scan with slam_toolbox's pose (TF map -> base_footprint at the scan stamp) into an npz, for fix_9_01_map.py.
usage: fix_9_01_rec.py OUT.npz   (stop with SIGTERM; the file is written on exit)"""
import signal, sys
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

out = sys.argv[1]
rclpy.init()
n = Node('rec_scan', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
tf = Buffer(); TransformListener(tf, n)
rows, meta = [], {}


def on_scan(m):
    try:
        T = tf.lookup_transform('map', m.header.frame_id, Time.from_msg(m.header.stamp), timeout=Duration(seconds=0.05)).transform
    except Exception:
        return
    q = T.rotation
    yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    meta.update(angle_min=m.angle_min, inc=m.angle_increment, rmin=m.range_min, rmax=m.range_max)
    rows.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, T.translation.x, T.translation.y, yaw, np.array(m.ranges, np.float32)))


def done(*_):
    if rows:
        np.savez(out, t=[r[0] for r in rows], pose=np.array([r[1:4] for r in rows]), ranges=np.stack([r[4] for r in rows]), **meta)
    print(f'recorded {len(rows)} scans -> {out}', flush=True)
    sys.exit(0)


signal.signal(signal.SIGTERM, done); signal.signal(signal.SIGINT, done)
n.create_subscription(LaserScan, 'scan', on_scan, qos_profile_sensor_data)
rclpy.spin(n)
