#!/usr/bin/env python3
"""Republish /map for AMCL only, with the origin moved by +res/2 in x and y (nav.launch.py amcl_half_cell:=true).

AMCL looks a point up in cell floor((x - origin_x) / res + 0.5) (MAP_GXWX in nav2_amcl/map/map.hpp): it rounds to the
nearest cell corner, while map_server and the costmaps put cell i's centre at origin_x + (i + 1/2) res. AMCL therefore sees
the whole map half a cell toward -x and -y, and its pose estimate is biased by about -res/2 in both. Moving the origin of
AMCL's copy by +res/2 cancels that; the costmaps keep reading the unshifted /map, so the planner does not move.
Works on any map on /map (map_server or a SLAM map). AMCL ignores the origin's yaw, so the shift is along the map's x, y."""
import copy
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid


def half_cell_shifted(msg):
    """Copy of an OccupancyGrid whose origin is moved by +resolution/2 in x and y; cells and everything else unchanged."""
    out = copy.deepcopy(msg)
    out.info.origin.position.x += 0.5 * msg.info.resolution
    out.info.origin.position.y += 0.5 * msg.info.resolution
    return out


class HalfCellMap(Node):
    def __init__(self):
        super().__init__('half_cell_map')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(OccupancyGrid, 'amcl_map', latched)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)

    def on_map(self, m):
        self.pub.publish(half_cell_shifted(m))
        self.get_logger().info(f'amcl_map: {m.info.width} x {m.info.height} cells of {m.info.resolution} m, origin moved by '
                               f'+{0.5 * m.info.resolution:.5f} m in x and y')


def main():
    rclpy.init(); rclpy.spin(HalfCellMap())


if __name__ == '__main__':
    main()
