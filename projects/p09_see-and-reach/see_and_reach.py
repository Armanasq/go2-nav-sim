#!/usr/bin/env python3
"""Find the red marker B with the onboard RGB-D camera and walk to it: turn until it is in view, centre it, approach,
stop when the camera is --stop metres from its centre. Steers on the camera only; /odom_gt is read for the log and the
RESULT line, never for control.
usage: python3 projects/p09_see-and-reach/see_and_reach.py [--name RUN] [--stop 0.5] [--search-w 0.4] [--dir ~/p09]
writes DIR/RUN.csv (one row per image pair); the default ~/p09 keeps your runs out of the author's results/runs/"""
import argparse, csv, math, pathlib, sys
import numpy as np
import rclpy, rclpy.parameter
from geometry_msgs.msg import Twist
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image
import seek

A, B = (-4.5, -3.5), (4.0, 3.0)          # == make_arena.py; /odom_gt + A = world
CAM_X = 0.28                              # camera 0.28 m ahead of base_link (go2_nav.xacro)
SEARCH_TIMEOUT, CLOSE = 40.0, 1.0


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class SeeAndReach:
    def __init__(self, a):
        self.a = a
        self.n = rclpy.create_node('see_and_reach', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.pub = self.n.create_publisher(Twist, '/cmd_vel', 10)
        self.K = self.gt = self.last_rng = self.t_search = self.result = None
        self.t_img = self.t0 = None
        self.n.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.n.create_subscription(Odometry, '/odom_gt', self.on_gt, 10)
        # RELIABLE, not sensor-data QoS: a best-effort reader lost almost every 0.9 MB depth image on a loaded machine
        img_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        self.sync = ApproximateTimeSynchronizer([Subscriber(self.n, Image, '/camera/image_raw', qos_profile=img_qos),
                                                 Subscriber(self.n, Image, '/camera/depth/image_raw', qos_profile=img_qos)],
                                                queue_size=5, slop=0.02)
        self.sync.registerCallback(self.on_images)
        self.n.create_timer(0.1, self.watchdog)
        out = pathlib.Path(a.dir).expanduser() / f'{a.name}.csv'
        out.parent.mkdir(parents=True, exist_ok=True)
        self.f = open(out, 'w', newline='')
        self.log = csv.writer(self.f)
        self.log.writerow(['t', 'phase', 'pixels', 'bearing', 'range', 'v', 'w', 'gt_x', 'gt_y', 'gt_yaw', 'true_bearing', 'true_range'])
        self.n.get_logger().info(f'looking for the red marker; stop at {a.stop} m from its centre; log -> {out}')

    def now(self):
        return self.n.get_clock().now().nanoseconds * 1e-9

    def on_info(self, m):
        self.K = np.array(m.k).reshape(3, 3)

    def on_gt(self, m):
        p = m.pose.pose
        self.gt = (p.position.x + A[0], p.position.y + A[1], yaw_of(p.orientation))

    def truth(self):
        """True bearing and horizontal range from the camera to the centre of B (for the log only)."""
        if self.gt is None:
            return math.nan, math.nan
        x, y, th = self.gt
        cx, cy = x + CAM_X * math.cos(th), y + CAM_X * math.sin(th)
        b = math.atan2(B[1] - cy, B[0] - cx) - th
        return math.atan2(math.sin(b), math.cos(b)), math.hypot(B[0] - cx, B[1] - cy)

    def send(self, v, w):
        t = Twist(); t.linear.x, t.angular.z = float(v), float(w)
        self.pub.publish(t)

    def watchdog(self):
        # CHAMP keeps walking on the last command; if the camera stops delivering, stop the robot
        if self.result is None and self.t_img is not None and self.now() - self.t_img > 0.5:
            self.send(0, 0)

    def on_images(self, rgb_msg, depth_msg):
        if self.K is None or self.result is not None:
            return
        t = self.now(); self.t_img = t; self.t0 = t if self.t0 is None else self.t0
        rgb = np.frombuffer(rgb_msg.data, np.uint8).reshape(rgb_msg.height, rgb_msg.width, 3)
        depth = np.frombuffer(depth_msg.data, np.float32).reshape(depth_msg.height, depth_msg.width)
        blob = seek.largest_blob(seek.red_mask(rgb))
        b = rng = math.nan; v = w = 0.0; npx = 0; cut = False
        if blob is not None:
            vs, us = blob; npx = len(us)
            b = seek.bearing(float(us.mean()), self.K[0, 2], self.K[0, 0])
            r = seek.marker_range(vs, us, depth, self.K)
            cut = seek.range_is_cut(vs, us, depth, self.K, rgb.shape[1])     # far rim outside the image: lower bound
        if blob is not None and r is not None:
            rng = r; self.t_search = None
            if not cut:
                self.last_rng = r
            v, w, done = seek.command(b, rng, stop=self.a.stop, cut=cut)
            phase = 'stop' if done else ('turn' if v == 0 else 'approach')
            if done:
                self.result = 'REACHED'
        elif self.last_rng is not None and self.last_rng < CLOSE:
            phase, self.result = 'lost', 'LOST'          # it vanished while close: do not walk on blind
        else:
            self.t_search = t if self.t_search is None else self.t_search
            phase, w = 'search', self.a.search_w
            if t - self.t_search > SEARCH_TIMEOUT:
                phase, w, self.result = 'gave_up', 0.0, 'NOT_FOUND'
        self.send(v, w)
        tb, tr = self.truth()
        gx, gy, gth = self.gt if self.gt else (math.nan,) * 3
        self.log.writerow([f'{t:.2f}', phase, npx, f'{b:.4f}', f'{rng:.3f}', f'{v:.3f}', f'{w:.3f}',
                           f'{gx:.3f}', f'{gy:.3f}', f'{gth:.4f}', f'{tb:.4f}', f'{tr:.3f}'])
        if self.result is not None:
            self.send(0, 0)
            self.t_stop, self.rng_stop = t, rng

    def finish(self):
        """Hold zero for 2 s of simulated time so the gait has stopped, then report against ground truth."""
        t_end = self.now() + 2.0
        while rclpy.ok() and self.now() < t_end:
            self.send(0, 0); rclpy.spin_once(self.n, timeout_sec=0.1)
        tb, tr = self.truth()
        print(f'RESULT {self.result} {self.a.name}  time {self.t_stop - self.t0:.1f} s  estimated range at stop {self.rng_stop:.3f} m  '
              f'true range {tr:.3f} m  error {tr - self.a.stop:+.3f} m  true bearing {math.degrees(tb):+.1f} deg  '
              f'base at ({self.gt[0]:.2f}, {self.gt[1]:.2f})', flush=True)
        self.f.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--name', default='run')
    ap.add_argument('--stop', type=float, default=0.5, help='stop when the camera is this far from the marker centre (m)')
    ap.add_argument('--dir', default='~/p09', help='directory for RUN.csv')
    ap.add_argument('--search-w', type=float, default=0.4, help='turn rate while the marker is not in view (rad/s, + = left)')
    a = ap.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # keep the context alive on Ctrl-C so the zero twist goes out
    node = SeeAndReach(a)
    try:
        while rclpy.ok() and node.result is None:
            rclpy.spin_once(node.n, timeout_sec=0.1)
        node.finish()
    except KeyboardInterrupt:
        pass
    finally:
        node.send(0, 0)
        rclpy.try_shutdown()
    sys.exit(0 if node.result == 'REACHED' else 1)


if __name__ == '__main__':
    main()
