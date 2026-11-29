#!/usr/bin/env python3
"""Extract /scan, /odom_gt and /odom from the recorded bags into data/<bag>.npz, so the SLAM code runs without ROS.
Runs under the ROS Python: bash -c 'source /opt/ros/humble/setup.bash && /usr/bin/python3 extract_bags.py w1 w2 w3'.
Stamps are header stamps (sim time, s). Poses are planar (x, y, yaw); yaw from the quaternion. The last /slam/map (slam_toolbox
in passive mode, frame slam_map) is kept as an external reference map: slam_grid (int8, row 0 = lowest y), slam_info
[resolution, origin x, origin y, origin yaw]."""
import math, pathlib, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = pathlib.Path(__file__).resolve().parent
BAGS = HERE.parents[1] / 'bags'


def stamp(h):
    return h.stamp.sec + 1e-9 * h.stamp.nanosec


def pose2(p):
    q = p.orientation
    return [p.position.x, p.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))]


def extract(name):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(BAGS / name), storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=['/scan', '/odom', '/odom_gt', '/slam/map']))
    out = {'/scan': [], '/odom': [], '/odom_gt': []}; ranges = []; meta = None; smap = None
    while r.has_next():
        t, data, _ = r.read_next()
        m = deserialize_message(data, get_message(types[t]))
        if t == '/scan':
            out[t].append(stamp(m.header)); ranges.append(np.asarray(m.ranges, np.float32))
            meta = [m.angle_min, m.angle_increment, m.range_min, m.range_max]
            assert m.header.frame_id == 'base_footprint', m.header.frame_id
        elif t == '/slam/map':
            smap = m
        else:
            out[t].append([stamp(m.header)] + pose2(m.pose.pose))
    np.savez_compressed(HERE / 'data' / f'{name}.npz', scan_t=np.array(out['/scan']), ranges=np.stack(ranges),
                        scan_meta=np.array(meta), gt=np.array(out['/odom_gt']), odom=np.array(out['/odom']),
                        slam_grid=np.array(smap.data, np.int8).reshape(smap.info.height, smap.info.width),
                        slam_info=np.array([smap.info.resolution, smap.info.origin.position.x, smap.info.origin.position.y,
                                            pose2(smap.info.origin)[2]]))
    print(name, len(ranges), 'scans', len(out['/odom_gt']), 'gt', len(out['/odom']), 'odom')


if __name__ == '__main__':
    for n in sys.argv[1:] or ['w1', 'w2', 'w3']:
        extract(n)
