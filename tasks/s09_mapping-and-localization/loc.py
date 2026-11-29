#!/usr/bin/env python3
"""ROS side of the stage-9 tests that explore.py does not cover. run.py calls it; it can also be run by hand.
usage: /usr/bin/python3 loc.py grab-map OUT.npz                       latest /map: cells (-1/0..100), resolution, origin
       /usr/bin/python3 loc.py init --miw X Y YAW [--offset DX DY DYAW_DEG]
       /usr/bin/python3 loc.py kidnap --miw X Y YAW --to X Y YAW --out CSV [--spin S]
--miw is the map frame in the world (from the rigid fit of the saved map, analysis.score_map). init reads the true pose once
from /odom_gt, adds the offset (in the map frame) and publishes it on /initialpose: the simulator is used only to choose
an approximate pose. kidnap logs AMCL (TF map -> base_footprint) and the true pose at 10 Hz while it stands for 3 s,
teleports the robot with /gazebo/set_entity_state, turns on the spot for 10 s (AMCL updates only while the robot
moves), calls /reinitialize_global_localization and turns
for S seconds (default 32, two turns at 0.4 rad/s)."""
import argparse, csv, math, sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from gazebo_msgs.srv import SetEntityState
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

A = (-4.5, -3.5)                       # /odom_gt is relative to the spawn point A


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


class Loc(Node):
    def __init__(self):
        super().__init__('s09_loc', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.gt = None
        self.create_subscription(Odometry, 'odom_gt', self.on_gt, 10)
        self.tf = Buffer(); TransformListener(self.tf, self)
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.init = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)

    def on_gt(self, m):
        p = m.pose.pose
        self.gt = (p.position.x + A[0], p.position.y + A[1], yaw_of(p.orientation))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def amcl(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
        except Exception:
            return (math.nan,) * 3
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    def spin_for(self, sec, log=None, phase='', w=None):
        while self.now() == 0.0:                                        # no /clock yet: sim time reads 0
            rclpy.spin_once(self, timeout_sec=0.05)
        t0 = self.now(); nxt = t0
        while self.now() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.02)
            if w is not None:
                tw = Twist(); tw.angular.z = w; self.cmd.publish(tw)
            if log is not None and self.gt and self.now() >= nxt:
                log.writerow([f'{self.now():.2f}', phase, *(f'{v:.4f}' for v in self.amcl() + self.gt)]); nxt += 0.1

    def call(self, srv, req, timeout=20.0):
        if not srv.wait_for_service(timeout_sec=timeout):
            sys.exit(f'service {srv.srv_name} not available')
        f = srv.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=timeout)
        return f.result()


def grab_map(n, out):
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    got = []
    n.create_subscription(OccupancyGrid, 'map', got.append, qos)
    while not got:
        rclpy.spin_once(n, timeout_sec=0.2)
    m = got[-1]
    cells = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
    np.savez(out, cells=cells, res=m.info.resolution, origin=[m.info.origin.position.x, m.info.origin.position.y])
    print(f'map {m.info.width}x{m.info.height} res {m.info.resolution:.3f} origin '
          f'({m.info.origin.position.x:.3f}, {m.info.origin.position.y:.3f}) -> {out}')


def initial_pose(n, miw, off):
    while n.gt is None:
        rclpy.spin_once(n, timeout_sec=0.1)
    true = compose(inverse(miw), n.gt)                                  # true pose in the map frame
    x, y, yaw = true[0] + off[0], true[1] + off[1], true[2] + math.radians(off[2])
    m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'
    m.pose.pose.position.x, m.pose.pose.position.y = x, y
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    m.pose.covariance[0] = m.pose.covariance[7] = 0.5 ** 2           # 0.5 m and 0.3 rad standard deviation
    m.pose.covariance[35] = 0.3 ** 2
    for _ in range(3):                                                  # AMCL may subscribe late; it resets on each message
        m.header.stamp = n.get_clock().now().to_msg(); n.init.publish(m); n.spin_for(0.5)
    print(f'initial pose (map) ({x:.3f}, {y:.3f}, {math.degrees(yaw):.1f} deg); true ({true[0]:.3f}, {true[1]:.3f}, '
          f'{math.degrees(true[2]):.1f} deg)')


def kidnap(n, miw, to, out, spin):
    f = open(out, 'w', newline=''); log = csv.writer(f)
    log.writerow(['t', 'phase', 'est_x', 'est_y', 'est_yaw', 'gt_x', 'gt_y', 'gt_yaw'])
    n.spin_for(3.0, log, 'before')
    req = SetEntityState.Request(); s = req.state
    s.name, s.reference_frame = 'go2', 'world'
    s.pose.position.x, s.pose.position.y, s.pose.position.z = to[0], to[1], 0.30
    s.pose.orientation.z, s.pose.orientation.w = math.sin(to[2] / 2), math.cos(to[2] / 2)
    for _ in range(5):
        n.cmd.publish(Twist())
    ok = n.call(n.create_client(SetEntityState, '/gazebo/set_entity_state'), req).success
    print(f'teleport to ({to[0]}, {to[1]}, {math.degrees(to[2]):.0f} deg): success={ok}')
    n.spin_for(10.0, log, 'after', w=0.4)               # turning, so AMCL updates on scans that no longer fit
    n.call(n.create_client(Empty, '/reinitialize_global_localization'), Empty.Request())
    print('global localisation reinitialised; turning on the spot')
    n.spin_for(spin, log, 'recover', w=0.4)
    for _ in range(5):
        n.cmd.publish(Twist())
    n.spin_for(3.0, log, 'settle')
    f.close(); print(f'log: {out}')


def main():
    ap = argparse.ArgumentParser(usage=__doc__)
    ap.add_argument('cmd', choices=('grab-map', 'init', 'kidnap'))
    ap.add_argument('out', nargs='?')
    ap.add_argument('--miw', type=float, nargs=3, default=(0.0, 0.0, 0.0))
    ap.add_argument('--offset', type=float, nargs=3, default=(0.0, 0.0, 0.0))
    ap.add_argument('--to', type=float, nargs=3)
    ap.add_argument('--out', dest='out_csv')
    ap.add_argument('--spin', type=float, default=32.0)
    a = ap.parse_args()
    rclpy.init()
    n = Loc()
    try:
        if a.cmd == 'grab-map':
            grab_map(n, a.out)
        elif a.cmd == 'init':
            initial_pose(n, a.miw, a.offset)
        else:
            kidnap(n, a.miw, a.to, a.out_csv, a.spin)
    finally:
        for _ in range(3):
            n.cmd.publish(Twist())


if __name__ == '__main__':
    main()
