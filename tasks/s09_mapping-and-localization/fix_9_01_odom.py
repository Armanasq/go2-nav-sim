#!/usr/bin/env python3
"""Task 9.01 copy of lidar_odom.py. Change: the translation prediction is the commanded /cmd_vel (times cmd_scale), not the last
estimated velocity, so along a direction the scan does not constrain the estimate follows the command instead of its own last step.
Planar LiDAR-inertial odometry: scan-to-local-map point-to-line ICP in SE(2) (registration.py).

  /lidar/points --TF--> base_footprint -> height band -> voxel downsample
  prediction : constant velocity for translation; yaw increment from the gyro, tilt-compensated with the IMU roll and pitch
  registration: translation-only Gauss-Newton on point-to-line residuals against a keyframed local map, Geman-McClure weights,
                a prior toward the prediction only along directions whose information per point is below a threshold (degeneracy)
  output     : /lidar_odom with covariance sigma^2 H^-1 from the registration and yaw_variance on the yaw (no TF; the EKF owns
               odom -> base_footprint)
  gyro bias  : with gyro_bias_estimation, while the robot is still (no /cmd_vel for still_hold s, the lidar odometry not
               translating) the gyro's yaw change minus the lidar's (scan matched against the scan at the start of the still
               window) over the still time is the z-gyro bias (registration.GyroBias). It is subtracted before integration; the
               corrected IMU goes out on /imu/corrected for the EKF and the bias on /diagnostics. gyro_bias_inject adds a constant to the measured rate
               (experiments only).
Known limits: the height band is gravity-aligned only when base_footprint -> base_link carries roll and pitch (trunk_tf.py,
sim.launch.py base_tf:=legs); no loop closure; slam_toolbox runs passively and does not correct odom."""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu, PointCloud2
from geometry_msgs.msg import Twist
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../src/go2_nav_sim/scripts"))
from registration import GyroBias, GyroYaw, LineMap, register, rot, voxel_downsample, wrap


def band_warning(trunk_z, min_height, standing_height=0.22):
    """None if the height band's lower edge sits 2-20 cm above the floor, else the warning to log. trunk_z is the z of
    base_footprint -> base_link; the trunk stands standing_height above the floor, so base_footprint lies trunk_z -
    standing_height under it. A base_tf mismatch between sim.launch.py and estimation.launch.py moves the band by 0.21 m:
    sim 'champ' with the 'legs' band reaches 0.12 m into the floor (floor hits everywhere), sim 'legs' with the 'champ'
    band starts 0.30 m up (low obstacles missed)."""
    edge = min_height - (trunk_z - standing_height)
    if 0.02 <= edge <= 0.20:
        return None
    return (f'height band starts {edge:+.2f} m above the floor (base_footprint -> base_link z = {trunk_z:.3f} m, band from '
            f'{min_height:.2f} m): give sim.launch.py and estimation.launch.py the same base_tf')


class LidarOdom(Node):
    def __init__(self):
        super().__init__('lidar_odom')
        P = self.declare_parameter
        self.voxel = P('voxel', 0.15).value
        self.min_h, self.max_h = P('min_height', 0.09).value, P('max_height', 0.79).value   # in base_footprint, on the floor (base_tf:=legs)
        self.min_r, self.max_r = P('min_range', 0.5).value, P('max_range', 12.0).value
        self.map_radius = P('map_radius', 12.0).value
        self.key_t, self.key_r = P('keyframe_trans', 0.15).value, P('keyframe_rot', 0.10).value
        self.sigma = P('robust_sigma', 0.12).value           # Geman-McClure scale [m]
        self.fix_yaw = P('fix_yaw', True).value               # yaw from the integrated gyro, ICP solves translation only (gyro error ~1 deg per 6 s here)
        self.trans_prior = P('trans_prior', 10.0).value      # weak pull toward the predicted translation: only matters in directions the scan does not constrain
        self.reseed_after = P('reseed_after', 8).value       # consecutive rejected registrations before the local map is rebuilt
        self.cmd_scale = P('cmd_scale', 0.98).value; self.cmd_tau = P('cmd_tau', 0.2).value; self.vf = np.zeros(2);   # gait: 0.98 x command, first-order lag 0.2 s (legs 1 and 3 of 3 runs, rms 0.02 m)
        self.cmd = np.zeros(3); self.cmd_t = -math.inf   # measured speed / commanded speed
        self.base, self.lidar = P('base_frame', 'base_footprint').value, P('lidar_frame', 'lidar_link').value
        self.stand_h = P('standing_height', 0.22).value       # trunk above the floor when standing [m] (/odom_gt: 0.212-0.213); for band_warning only
        self.band_checked = False
        self.yaw_var = P('yaw_variance', 1e-4).value         # rad^2 on the published yaw, for the EKF: (0.57 deg)^2, near the heading RMSE of N1-N6 (0.35-0.67 deg)
        self.est_bias = P('gyro_bias_estimation', False).value   # estimate and subtract the z-gyro bias while the robot is still
        self.inject = P('gyro_bias_inject', 0.0).value          # rad/s added to the measured z rate: for experiments only
        self.still_hold, self.still_speed = P('still_hold', 1.0).value, P('still_speed', 0.1).value   # s without a command; m/s (standing sway reads 0.03 m/s median)
        self.bias = GyroBias(); self.t_cmd = -math.inf          # sim time of the last non-zero /cmd_vel
        self.still_win = None                                    # (t, gyro integral, LineMap of the scan) at the start of a still window
        self.pose = np.zeros(3)                               # x, y, yaw in odom
        self.vel = np.zeros(3)                                # body-frame vx, vy, wz
        self.t_last = None
        self.gyro = GyroYaw()                                 # integrated gyro z, looked up by time (callback order does not matter)
        self.map = np.empty((0, 2)); self.lmap = None
        self.key_pose = None; self.n = 0; self.fails = 0; self.rej = 0
        # State first, then the inputs: the TF listener's spin thread can run this node's callbacks before __init__ returns.
        self.tf = Buffer(); TransformListener(self.tf, self, spin_thread=True)   # own thread: a blocking lookup in the callback must not starve TF input
        self.pub = self.create_publisher(Odometry, 'lidar_odom', 10)
        self.republish = bool(self.est_bias or self.inject)     # the EKF reads imu/corrected only then (estimation.launch.py)
        self.create_subscription(Twist, 'cmd_vel', self.on_vel, 10)
        if self.republish:
            self.imu_pub = self.create_publisher(Imu, 'imu/corrected', qos_profile_sensor_data)
            self.diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
            self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
            self.create_timer(1.0, self.publish_bias)
        # Separate callback groups + a multi-threaded executor: a slow registration must not delay IMU processing.
        self.create_subscription(PointCloud2, 'lidar/points', self.on_cloud, qos_profile_sensor_data, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_subscription(Imu, 'imu/data', self.on_imu, qos_profile_sensor_data, callback_group=MutuallyExclusiveCallbackGroup())

    # ---- inputs -------------------------------------------------------------------------------------------------
    def on_vel(self, m):
        self.cmd = np.array([m.linear.x, m.linear.y, m.angular.z]); self.cmd_t = self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, m):
        if abs(m.linear.x) + abs(m.linear.y) + abs(m.angular.z) > 1e-3:
            self.t_cmd = self.get_clock().now().nanoseconds * 1e-9

    def on_imu(self, m):
        q = m.orientation; t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)); pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        wz = m.angular_velocity.z + self.inject
        if self.est_bias:
            self.bias.add_rate(t, GyroYaw.yaw_rate(m.angular_velocity.y, wz, roll, pitch)); wz -= self.bias.value   # tilt-compensated:
            # standing, the raw w_z averaged +3.2e-4 rad/s while the true yaw rate was -7e-6 (trunk sway couples w_y into it)
        self.gyro.add(t, wz, m.angular_velocity.y, roll, pitch)
        if self.republish:
            m.angular_velocity.z = wz; self.imu_pub.publish(m)

    def update_bias(self, t, src):
        """Called per scan: open, extend or close the still window (see GyroBias)."""
        still = t - self.t_cmd > self.still_hold and float(np.hypot(*self.vel[:2])) < self.still_speed
        if not still:
            if self.still_win is not None:
                self.bias.close(); self.still_win = None
            return
        c = self.bias.integral_at(t)
        if c is None:                                                             # IMU not yet up to this scan's stamp
            return
        if self.still_win is None:
            self.still_win = (t, c, LineMap(src)); return
        t0, c0, lm = self.still_win
        assert self.sigma is not None
        guess = [0.0, 0.0, (c - c0) - self.bias.value * (t - t0)]                 # true yaw change predicted by the gyro
        x, _, _, ok, _ = register(src, lm, guess, self.sigma, 0.0, fix_yaw=False)
        if ok and np.hypot(x[0], x[1]) < 0.05:                                    # still means still: a moved match is not used
            self.bias.window(c - c0, float(x[2]), t - t0)

    def publish_bias(self):
        d = DiagnosticArray(); d.header.stamp = self.get_clock().now().to_msg()
        d.status = [DiagnosticStatus(level=DiagnosticStatus.OK, name='lidar_odom: gyro z bias', hardware_id='imu_link',
                                     message=f'{self.bias.value:+.5f} rad/s from {self.bias.still_s:.1f} s still',
                                     values=[KeyValue(key='bias_rad_s', value=f'{self.bias.value:.6f}'),
                                             KeyValue(key='still_s', value=f'{self.bias.still_s:.1f}'),
                                             KeyValue(key='inject_rad_s', value=f'{self.inject:.6f}')])]
        self.diag.publish(d)

    def to_base(self, msg):
        """PointCloud2 -> Nx3 in the base frame given by TF."""
        a = np.frombuffer(msg.data, np.float32).reshape(-1, msg.point_step // 4)[:, :3]
        a = a[np.isfinite(a).all(1)]
        assert self.base is not None                                     # declared with a non-None default
        try:
            T = self.tf.lookup_transform(self.base, msg.header.frame_id, Time.from_msg(msg.header.stamp), Duration(seconds=0.3)).transform  # type: ignore[reportArgumentType]  # rclpy infers seconds: int from its default; it accepts float
        except Exception:                                                # TF a little late (loaded machine): use latest instead of dropping the scan
            T = self.tf.lookup_transform(self.base, msg.header.frame_id, Time()).transform
        R = Rotation.from_quat([T.rotation.x, T.rotation.y, T.rotation.z, T.rotation.w]).as_matrix()
        return a @ R.T + np.array([T.translation.x, T.translation.y, T.translation.z])

    def check_band(self):
        """Once, on the first scan with TF: warn if the height band is not where the floor-relative numbers assume."""
        try:
            z = self.tf.lookup_transform(self.base, 'base_link', Time()).transform.translation.z
        except Exception:
            return
        self.band_checked = True; w = band_warning(z, self.min_h, self.stand_h)
        if w:
            self.get_logger().warn(w)
        else:
            self.get_logger().info(f'height band {self.min_h:.2f}-{self.max_h:.2f} m in {self.base}, base_link at z = {z:.3f} m')

    def preprocess(self, p):
        r = np.hypot(p[:, 0], p[:, 1])
        p = p[(p[:, 2] > self.min_h) & (p[:, 2] < self.max_h) & (r > self.min_r) & (r < self.max_r)][:, :2]   # drop ground + own body
        return voxel_downsample(p, self.voxel)

    # ---- map ----------------------------------------------------------------------------------------------------
    def add_keyframe(self, pts_odom):
        m = np.vstack([self.map, pts_odom]) if len(self.map) else pts_odom
        m = m[np.hypot(*(m - self.pose[:2]).T) < self.map_radius]
        self.map = voxel_downsample(m, self.voxel); self.lmap = LineMap(self.map); self.key_pose = self.pose.copy()

    # ---- main loop ----------------------------------------------------------------------------------------------
    def on_cloud(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        try:
            src = self.preprocess(self.to_base(msg))
        except Exception as e:                                           # TF not ready yet
            self.get_logger().warn(f'skip scan: {e}', throttle_duration_sec=5.0); return
        if not self.band_checked:
            self.check_band()
        if len(src) < 30:
            return
        if self.est_bias:
            self.update_bias(t, src)
        if self.lmap is None:
            self.add_keyframe(src @ rot(self.pose[2]).T + self.pose[:2]); self.t_last = t; return
        dt = max(t - self.t_last, 1e-3)
        dyaw = self.gyro.dyaw(self.t_last, t)
        if dyaw is None:
            dyaw = self.vel[2] * dt
        guess = self.pose.copy()
        target = self.cmd[:2] * self.cmd_scale if self.get_clock().now().nanoseconds * 1e-9 - self.cmd_t < 0.5 else np.zeros(2)
        self.vf += (target - self.vf) * (1 - math.exp(-dt / self.cmd_tau))   # the gait follows the command with a lag
        guess[:2] += rot(self.pose[2]) @ (self.vf * dt)                  # gait-model translation (zero when no command)
        guess[2] = wrap(self.pose[2] + dyaw)
        assert self.sigma is not None and self.trans_prior is not None and self.fix_yaw is not None and self.reseed_after is not None   # non-None defaults
        x, matches, rms, ok, cov = register(src, self.lmap, guess, self.sigma, self.trans_prior, self.fix_yaw)
        step = np.hypot(*(x[:2] - self.pose[:2])); turn = abs(wrap(x[2] - self.pose[2]))
        if ok and (step > 0.6 * dt + 0.05 or turn > 0.8 * dt + 0.05):      # implausible jump: keep the prediction
            ok = False
        self.rej = 0 if ok else self.rej + 1
        if self.rej >= self.reseed_after:                                    # lost: restart the local map at the predicted pose
            self.get_logger().warn('registration lost, re-seeding the local map')
            self.map = np.empty((0, 2)); self.lmap = None; self.rej = 0; self.pose = guess; self.t_last = t; return
        if not ok:
            self.fails += 1; x = guess; self.vel *= 0.5
            self.get_logger().warn(f'registration rejected ({matches} matches), using prediction', throttle_duration_sec=2.0)
        d = x - self.pose; d[2] = wrap(d[2])
        self.vel = np.array([*(rot(-self.pose[2]) @ d[:2] / dt), d[2] / dt])
        self.pose = x; self.t_last = t; self.n += 1
        assert self.key_pose is not None                                 # set with self.lmap by add_keyframe
        if (np.hypot(*(self.pose[:2] - self.key_pose[:2])) > self.key_t) or abs(wrap(self.pose[2] - self.key_pose[2])) > self.key_r:
            self.add_keyframe(src @ rot(self.pose[2]).T + self.pose[:2])
        self.publish(msg.header.stamp, ok, matches, rms, cov)

    def publish(self, stamp, ok, matches, rms, cov=None):
        o = Odometry(); o.header.stamp = stamp; o.header.frame_id = 'odom'; o.child_frame_id = self.base
        o.pose.pose.position.x, o.pose.pose.position.y = float(self.pose[0]), float(self.pose[1])
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.pose[2] / 2), math.cos(self.pose[2] / 2)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = (float(v) for v in self.vel)
        pc = np.zeros(36); pc[14] = pc[21] = pc[28] = 1e3; pc[35] = self.yaw_var  # z, roll, pitch unused
        if ok and cov is not None:
            c = np.maximum(cov, 0) + np.diag([1e-4, 1e-4])                       # sigma^2 H^-1 from the registration, floored at 1 cm
            pc[0], pc[1], pc[6], pc[7] = c[0, 0], c[0, 1], c[1, 0], c[1, 1]
        else:
            pc[0] = pc[7] = 1.0                                                  # failed registration: prediction only, 1 m std
        s = 1.0 if ok else 100.0                                                 # twist is not fused by the EKF; kept for other consumers
        tc = np.zeros(36); tc[0] = tc[7] = 0.02 * s; tc[35] = 0.01 * s
        o.pose.covariance = pc.tolist(); o.twist.covariance = tc.tolist()
        self.pub.publish(o)
        if self.n % 50 == 0:
            self.get_logger().info(f'#{self.n} pose=({self.pose[0]:.2f},{self.pose[1]:.2f},{math.degrees(self.pose[2]):.0f}deg) matches={matches} rms={rms:.3f} map={len(self.map)} fails={self.fails} gyro_bias={self.bias.value:+.5f}')


def main():
    rclpy.init(); node = LidarOdom()
    ex = MultiThreadedExecutor(num_threads=3); ex.add_node(node); ex.spin()


if __name__ == '__main__':
    main()
