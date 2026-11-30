#!/usr/bin/env python3
"""9.10 kidnap with the particle cloud logged: same sequence as loc.py kidnap (3 s still, teleport, 10 s turning, global
reset, turn S s, 3 s still) plus, at 1 Hz, the weight-free cloud statistics relative to the true pose and to its mirror image
(180 deg about --centre, map frame): fraction of particles within 0.5 m of each, and the cloud size.
usage: /usr/bin/python3 fix_9_10_loc.py kidnap --miw X Y YAW --to X Y YAW --out CSV [--spin S] [--centre CX CY]"""
import argparse, csv, math
import numpy as np, rclpy
from nav2_msgs.msg import ParticleCloud
from std_srvs.srv import Empty
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import loc as L


class N(L.Loc):
    def __init__(self):
        super().__init__(); self.cloud = None; self.od = None; self.scan = None
        self.create_subscription(LaserScan, 'scan', lambda m: setattr(self, 'scan', m), rclpy.qos.qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', lambda m: setattr(self, 'od', (m.pose.pose.position.x, m.pose.pose.position.y, L.yaw_of(m.pose.pose.orientation))), 10)
        self.create_subscription(ParticleCloud, 'particle_cloud', lambda m: setattr(self, 'cloud', m), rclpy.qos.qos_profile_sensor_data)


def wander(sc, vmax=0.25, half=0.3, cap=4.0):
    """Reactive gap following on the 360 deg /scan: turn towards the front-half direction with the largest clearance (minimum
    range over +-half rad, capped at cap m), walk when the way ahead is free. Returns (v, w)."""
    r = np.array(sc.ranges); r[~np.isfinite(r)] = 15.0
    ang = sc.angle_min + sc.angle_increment * np.arange(len(r))
    cand = np.arange(-1.57, 1.58, 0.1)
    clr = np.array([r[np.abs(np.arctan2(np.sin(ang - c), np.cos(ang - c))) < half].min() for c in cand])
    th = cand[np.argmax(np.minimum(clr, cap) - 0.2 * np.abs(cand))]
    ahead = clr[np.argmin(np.abs(cand))]
    w = float(np.clip(1.5 * th, -0.6, 0.6))
    return (vmax if ahead > 0.8 and abs(th) < 0.5 else 0.0), w


def stats(n, miw, centre):
    if n.cloud is None or n.gt is None:
        return (math.nan,) * 3
    p = np.array([[q.pose.position.x, q.pose.position.y] for q in n.cloud.particles])
    g = L.compose(L.inverse(miw), n.gt)                              # true pose in the map frame
    mir = (2 * centre[0] - g[0], 2 * centre[1] - g[1])
    return (len(p), float(np.mean(np.hypot(*(p - g[:2]).T) < 0.5)), float(np.mean(np.hypot(*(p - mir).T) < 0.5)))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('cmd'); ap.add_argument('--miw', type=float, nargs=3)
    ap.add_argument('--to', type=float, nargs=3); ap.add_argument('--out', dest='o'); ap.add_argument('--spin', type=float, default=32.0)
    ap.add_argument('--wander', action='store_true'); ap.add_argument('--centre', type=float, nargs=2, default=(4.43, 4.9)); a = ap.parse_args()
    rclpy.init(); n = N(); f = open(a.o, 'w', newline=''); log = csv.writer(f); cl = open(a.o.replace('.csv', '_cloud.csv'), 'w')
    cl.write('t,phase,n,frac_true,frac_mirror,odom_x,odom_y,odom_yaw,gt_yaw\n'); log.writerow(['t', 'phase', 'est_x', 'est_y', 'est_yaw', 'gt_x', 'gt_y', 'gt_yaw'])

    def seg(sec, phase, w=None, walk=False):
        for k in range(int(sec)):
            if walk and n.scan is not None:
                t0 = n.now(); nxt = t0
                while n.now() - t0 < 1.0:
                    rclpy.spin_once(n, timeout_sec=0.02); tw = Twist(); tw.linear.x, tw.angular.z = wander(n.scan); n.cmd.publish(tw)
                    if n.gt and n.now() >= nxt: log.writerow([f'{n.now():.2f}', phase, *(f'{v:.4f}' for v in n.amcl() + n.gt)]); nxt += 0.1
            else:
                n.spin_for(1.0, log, phase, w=w)
            cl.write(f'{n.now():.1f},{phase},' + ','.join(f'{v:.3f}' for v in stats(n, a.miw, a.centre) + tuple(n.od or (math.nan,) * 3) + (n.gt[2],)) + '\n')
    seg(3, 'before')
    req = SetEntityState.Request(); s = req.state; s.name, s.reference_frame = 'go2', 'world'
    s.pose.position.x, s.pose.position.y, s.pose.position.z = a.to[0], a.to[1], 0.30
    s.pose.orientation.z, s.pose.orientation.w = math.sin(a.to[2] / 2), math.cos(a.to[2] / 2)
    for _ in range(5): n.cmd.publish(Twist())
    print('teleport', n.call(n.create_client(SetEntityState, '/gazebo/set_entity_state'), req).success)
    seg(10, 'after', 0.4)
    n.call(n.create_client(Empty, '/reinitialize_global_localization'), Empty.Request())
    seg(a.spin, 'recover', 0.4, walk=a.wander)
    for _ in range(5): n.cmd.publish(Twist())
    seg(3, 'settle'); f.close(); cl.close(); print('log', a.o)


main()
