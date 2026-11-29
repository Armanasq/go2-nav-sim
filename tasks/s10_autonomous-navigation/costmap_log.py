#!/usr/bin/env python3
"""Record every /global_costmap/costmap message until Ctrl-C, then save them to one .npz (for failure analysis).
usage: python3 costmap_log.py OUT.npz
OUT.npz: t (sim s), grids (n, H, W) int8 costmap values 0-100 (-1 unknown), origin (x, y), resolution."""
import signal, sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid


def main():
    rclpy.init()
    n = Node('s10_costmap_log', parameter_overrides=[Parameter('use_sim_time', value=True)])
    rows = []
    n.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: rows.append(m),
                          QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    signal.signal(signal.SIGINT, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt))
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    if rows:
        m = rows[-1].info
        np.savez_compressed(sys.argv[1], t=np.array([r.header.stamp.sec + r.header.stamp.nanosec * 1e-9 for r in rows]),
                            grids=np.array([np.array(r.data, np.int8).reshape(r.info.height, r.info.width) for r in rows]),
                            origin=np.array([m.origin.position.x, m.origin.position.y]), resolution=m.resolution)
    print(f'{len(rows)} costmaps -> {sys.argv[1]}')


if __name__ == '__main__':
    main()
