#!/usr/bin/env python3
"""Stage 7 acceptance tests against the running simulator.
usage: python3 run.py <task-id>|all        e.g. python3 run.py 7.08
Starts the simulator and the estimation launch when they are not running (logs in logs/), restarts them when a task needs
the robot fresh on marker A or another world, and starts Nav2 for 7.13. Writes results/<id>.json (metrics, thresholds from
acceptance.json, verdict) and figures/. Ground truth (/odom_gt) is only recorded and used for scoring."""
import json
import math
import os
import pathlib
import re
import signal
import subprocess
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(ROOT / 'src/go2_nav_sim/scripts'), str(ROOT / 'modules'), str(ROOT / 'projects/p03_move-in-shapes')]

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import rclpy.parameter  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rclpy.time import Time  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import Imu, JointState, LaserScan, PointCloud2  # noqa: E402
from sensor_msgs_py import point_cloud2  # noqa: E402
from std_msgs.msg import String  # noqa: E402
import tf2_ros  # noqa: E402

import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import make_arena as arena  # noqa: E402
import shapes  # noqa: E402  (p03: Follower, square_corners)
import estimation as es  # noqa: E402
import est_7_10 as e7  # noqa: E402  (7.10: wall plane fit, accelerometer-driven Kalman filter)

PY = '/usr/bin/python3'
ACC = json.loads((HERE / 'acceptance.json').read_text())
FIG, RES, LOGS = HERE / 'figures', HERE / 'results', HERE / 'logs'
BAGS = pathlib.Path(os.environ.get('S07_BAGS', '/tmp/s07_bags'))           # 7.13 bag, about 1 MB per simulated minute
WORLDS = {'arena': ROOT / 'src/go2_nav_sim/worlds/arena.world', 'low_friction': HERE / 'worlds/low_friction.world',
          'corridor': HERE / 'worlds/corridor.world'}
A = arena.A
BE = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
SIDE = 1.8                                                                # square of 7.09, 7.11, 7.14 (fits between A and the pallet)
TASKS = {}


def task(tid, world='arena', at_a=True):
    def wrap(f):
        TASKS[tid] = (f, world, at_a)
        return f
    return wrap


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def roll_pitch(q):
    return (math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
            math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))


def quat_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


# ---- ROS side ---------------------------------------------------------------------------------------------------------------
class Probe(Node):
    """Records the topics named in self.on with their header stamps (simulated time) and sends /cmd_vel."""

    def __init__(self):
        super().__init__('s07_probe', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.on, self.r, self.watched = set(), {}, set()
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        sub = lambda typ, topic, key, f: self.create_subscription(typ, topic, lambda m: self.rec(key, f, m), BE)
        sub(Imu, 'imu/data', 'imu', lambda m: (stamp(m), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
                                               *roll_pitch(m.orientation)))
        sub(Odometry, 'odom_gt', 'gt', self.gt_row)
        sub(Odometry, 'odom', 'odom', self.odom_row)
        sub(Odometry, 'lidar_odom', 'lo', self.odom_row)
        sub(Odometry, 'odom/raw', 'raw', self.odom_row)
        sub(LaserScan, 'scan', 'scan', self.front_range)
        sub(JointState, 'joint_states', 'js', lambda m: (stamp(m), dict(zip(m.name, m.position))))
        sub(PointCloud2, 'lidar/points', 'cloud', lambda m: m)
        self.tf = tf2_ros.Buffer(); self.tfl = tf2_ros.TransformListener(self.tf, self)
        t0 = time.time()
        while self.now() == 0 and time.time() - t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.1)

    def watch(self, topic, key):
        """Extra Odometry topic (a second lidar_odom.py) recorded under key. Subscribes once: a task repeated in the same
        process (acceptance 'runs') would otherwise record every message once per repeat."""
        if key in self.watched:
            return
        self.watched.add(key)
        self.create_subscription(Odometry, topic, lambda m: self.rec(key, self.odom_row, m), BE)

    def rec(self, key, f, m):
        if key in self.on:
            self.r.setdefault(key, []).append(f(m))

    @staticmethod
    def gt_row(m):
        p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
        return (stamp(m), p.x + A[0], p.y + A[1], yaw_of(q), p.z, v.x, v.y, v.z, q.x, q.y, q.z, q.w)   # world frame, p3d twist in world

    @staticmethod
    def odom_row(m):
        p = m.pose.pose
        return (stamp(m), p.position.x, p.position.y, yaw_of(p.orientation), m.pose.covariance[0], m.pose.covariance[7])

    @staticmethod
    def front_range(m):
        i = int(round((0.0 - m.angle_min) / m.angle_increment))
        r = np.array(m.ranges[i - 2:i + 3]); r = r[np.isfinite(r)]
        return (stamp(m), float(np.median(r)) if len(r) else float('nan'))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def start(self, *keys):
        """Drop what queued up, then record keys (and the commands sent, under 'cmd')."""
        self.sync(); self.r = {k: [] for k in (*keys, 'cmd')}; self.on = set(keys)

    def stop(self):
        self.on = set(); return {k: (np.array(v) if k not in ('js', 'cloud') else v) for k, v in self.r.items()}

    def send(self, vx=0.0, wz=0.0):
        t = Twist(); t.linear.x, t.angular.z = float(vx), float(wz); self.pub.publish(t)
        if 'cmd' in self.r:
            if not self.r['cmd'] or self.r['cmd'][-1][1:] != (vx, wz):
                self.r['cmd'].append((self.now(), vx, wz))

    def sync(self):
        t_end = time.time() + 0.3
        while time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def spin_for(self, dt):
        t0 = self.now()
        while True:
            rclpy.spin_once(self, timeout_sec=0.02)
            t = self.now()
            if t < t0:
                t0 = t
            if t - t0 >= dt:
                return

    def drive(self, vx, wz, dur):
        """Twist at 20 Hz for dur s of simulated time (CHAMP holds the last command, so it is resent). Returns (t0, t1)."""
        t0 = self.now()
        while self.now() - t0 < dur:
            self.send(vx, wz); self.spin_for(0.05)
        return t0, self.now()

    def stand(self, dur):
        return self.drive(0.0, 0.0, dur)

    def grab(self, msg_type, topic, qos=None, timeout=60.0):
        got = []
        sub = self.create_subscription(msg_type, topic, got.append, qos or BE)
        t0 = time.time()
        while not got and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.destroy_subscription(sub)
        if not got:
            raise RuntimeError(f'no message on {topic} in {timeout} s')
        return got[0]

    def latest(self, topic):
        """Latest (x, y, yaw) on an Odometry topic."""
        m = self.grab(Odometry, topic); p = m.pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    def gt_pose(self):
        m = self.grab(Odometry, 'odom_gt'); p = m.pose.pose
        return p.position.x + A[0], p.position.y + A[1], yaw_of(p.orientation)

    def to_base(self, m, frame='base_footprint'):
        """Cloud -> Nx3 in base_footprint (the transform is constant here: CHAMP's base_footprint -> base_link is fixed)."""
        T = self.tf.lookup_transform(frame, m.header.frame_id, Time(), Duration(seconds=5)).transform
        R = quat_R(T.rotation.x, T.rotation.y, T.rotation.z, T.rotation.w)
        P = point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z'), skip_nans=True).astype(float)
        return P @ R.T + np.array([T.translation.x, T.translation.y, T.translation.z])

    def scan(self):
        m = self.grab(PointCloud2, 'lidar/points')
        return stamp(m), es.crop(self.to_base(m))


def up(n, timeout=20.0):
    try:
        n.grab(Imu, 'imu/data', timeout=timeout); n.grab(Odometry, 'lidar_odom', timeout=timeout)
        return True
    except RuntimeError:
        return False


def start_stack(n, world):
    print(f'starting the simulator ({world} world) and estimation, logs in {LOGS}', flush=True)
    subprocess.run(['bash', str(ROOT / 'scripts/stop.sh')], check=False)
    time.sleep(3); n.tf.clear(); LOGS.mkdir(exist_ok=True)
    for name, cmd in (('sim', ['ros2', 'launch', 'go2_nav_sim', 'sim.launch.py', f'world:={WORLDS[world]}', 'headless:=True']),
                      ('est', ['ros2', 'launch', 'go2_nav_sim', 'estimation.launch.py'])):
        subprocess.Popen(cmd, stdout=open(LOGS / f'{name}.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
        if name == 'sim':
            n.grab(Imu, 'imu/data', timeout=300)
    if not up(n, 120):
        sys.exit('stack did not come up: see logs/')
    (LOGS / 'world.txt').write_text(world)
    n.tf.clear(); n.stand(5.0)


def ensure(n, world, at_a):
    cur = (LOGS / 'world.txt').read_text().strip() if (LOGS / 'world.txt').exists() else None
    if cur != world or not up(n, 10):
        return start_stack(n, world)
    if at_a:
        x, y, yaw = n.gt_pose()
        if math.hypot(x - A[0], y - A[1]) > 0.3 or abs(yaw) > math.radians(3):
            print(f'robot at ({x:.2f}, {y:.2f}, {math.degrees(yaw):+.1f} deg), not on A: restarting', flush=True)
            start_stack(n, world)


def start_nav(n):
    """nav.launch.py with the retry of scripts/up.sh: ready when both lifecycle managers report active."""
    for attempt in range(3):
        log = LOGS / 'nav.log'
        subprocess.Popen(['ros2', 'launch', 'go2_nav_sim', 'nav.launch.py'], stdout=open(log, 'w'), stderr=subprocess.STDOUT,
                         start_new_session=True)
        t0 = time.time()
        while time.time() - t0 < 120:
            s = log.read_text()
            if s.count('Managed nodes are active') >= 2 and 'Aborting bringup' not in s:
                return attempt + 1
            if 'Aborting bringup' in s:
                break
            n.spin_for(1.0)
        print(f'nav2 bring-up failed (attempt {attempt + 1}), retrying', flush=True)
        subprocess.run(['bash', str(ROOT / 'scripts/stop.sh'), 'nav'], check=False)
    sys.exit('nav2 did not come up: see logs/nav.log')


def node_proc(name, topic, **params):
    """A second lidar_odom.py with other parameters, publishing on its own topic."""
    args = ['ros2', 'run', 'go2_nav_sim', 'lidar_odom.py', '--ros-args', '-r', f'__node:={name}', '-r', f'lidar_odom:={topic}',
            '-p', 'use_sim_time:=true'] + [a for k, v in params.items() for a in ('-p', f'{k}:={v}')]
    return subprocess.Popen(args, stdout=open(LOGS / f'{name}.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)


def stop_group(p):
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def save(fig, name):
    p = FIG / f'{name}.png'
    fig.savefig(p, dpi=130, bbox_inches='tight', pad_inches=0.05)
    plt.close(fig)
    assert p.stat().st_size < 400_000, f'{p} over 400 KB'
    return f'figures/{name}.png'


def draw_arena(ax):
    for x, y, sx, sy, *_ in arena.BOXES + [w + (0,) for w in arena.WALLS]:
        ax.add_patch(plt.Rectangle((x - sx / 2, y - sy / 2), sx, sy, fill=False, ec=fs.C['gt'], lw=0.8))
    for x, y, r, *_ in arena.CYLS:
        ax.add_patch(plt.Circle((x, y), r, fill=False, ec=fs.C['gt'], lw=0.8))


def gt_at(G, t):
    return es.interp_pose(G[:, :4], t)[0, 1:]


def overlay(ax, ref, src, pose, title, color):
    q = src @ es.rot(pose[2]).T + pose[:2]
    ax.plot(ref[:, 0], ref[:, 1], '.', ms=2.5, color=fs.C['gt'], label='first scan')
    ax.plot(q[:, 0], q[:, 1], '.', ms=2.5, color=color, label='second scan')
    ax.set_aspect('equal'); ax.set_title(title); ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')


# ---- 7.01, 7.02: gyro and commands ------------------------------------------------------------------------------------------
@task('7.01')
def t701(n):
    import fix_7_01 as fix71                                                    # the zero-rate update
    n.start('imu', 'gt')
    s0 = n.stand(5.0); turns = []
    for wz in (0.5, -0.5):
        a, _ = n.drive(0.0, wz, 6.0); _, b = n.stand(3.0); turns.append((a, b, wz))
    d = n.stop(); I, G = d['imu'], d['gt']
    bias = float(I[(I[:, 0] >= s0[0]) & (I[:, 0] <= s0[1]), 3].mean())
    raw, cor = es.integrate(I[:, 0], I[:, 3]), es.integrate(I[:, 0], I[:, 3] - bias)
    zu = es.integrate(I[:, 0], fix71.heading_rate(I[:, 0], I[:, 3]))                  # the method: zero-rate update and calibrated scale factor
    zr = es.integrate(I[:, 0], fix71.zero_rate_update(I[:, 0], I[:, 3]))              # the same without the scale factor
    tilt = es.integrate(I[:, 0], [es.GyroYaw.yaw_rate(r[2], r[3], r[4], r[5]) for r in I])   # lidar_odom.py's Euler-rate yaw
    gyaw = np.unwrap(G[:, 3])
    rows = []
    for a, b, wz in turns:
        true = np.interp(b, G[:, 0], gyaw) - np.interp(a, G[:, 0], gyaw)
        dr, dc, dt_, dz, dq = (np.interp(b, I[:, 0], y) - np.interp(a, I[:, 0], y) for y in (raw, cor, tilt, zu, zr))
        rows.append(dict(commanded_rads=wz, true_deg=math.degrees(true), raw_error_deg=math.degrees(dr - true),
                         bias_removed_error_deg=math.degrees(dc - true), tilt_compensated_error_deg=math.degrees(dt_ - true),
                         corrected_error_deg=math.degrees(dz - true), zero_rate_only_error_deg=math.degrees(dq - true)))
    fig, ax = plt.subplots(figsize=(6.4, 3.0)); t0 = G[0, 0]
    ax.plot(G[:, 0] - t0, np.degrees(gyaw - gyaw[0]), color=fs.C['gt'], lw=2.2, label='true yaw (/odom_gt)')
    ax.plot(I[:, 0] - t0, np.degrees(zu + np.interp(I[0, 0], G[:, 0], gyaw) - gyaw[0]), color=fs.C['est'], lw=1.0,
            label='integrated gyro, zero-rate update, scale')
    ax.set_xlabel('simulated time [s]'); ax.set_ylabel('yaw change [deg]'); ax.legend(loc='upper right')
    ax.set_title(f'7.01 gyro heading: {rows[0]["corrected_error_deg"]:+.2f} and {rows[1]["corrected_error_deg"]:+.2f} deg off after the turns')
    span = lambda y, tt, a, b: np.interp(b, tt, y) - np.interp(a, tt, y)
    phases = [('standing', *s0)] + [(f'turn {wz:+.1f}', a, b) for a, b, wz in turns]
    gyro_minus_true = {k: (span(raw, I[:, 0], a, b) - span(gyaw, G[:, 0], a, b)) / (b - a) for k, a, b in phases}   # rad/s
    return dict(turns=rows, gyro_bias_rads=bias, true_standing_rate_rads=span(gyaw, G[:, 0], *s0) / (s0[1] - s0[0]),
                gyro_minus_true_rads=gyro_minus_true, turn_error_deg=max(abs(r['corrected_error_deg']) for r in rows),
                raw_turn_error_deg=max(abs(r['raw_error_deg']) for r in rows),
                zero_rate_only_turn_error_deg=max(abs(r['zero_rate_only_error_deg']) for r in rows),
                bias_removed_turn_error_deg=max(abs(r['bias_removed_error_deg']) for r in rows)), [save(fig, '7.01_gyro_heading')]


@task('7.02')
def t702(n):
    n.start('gt')
    for vx, wz, dur in ((0.25, 0, 6.0), (0, 0.5, math.pi), (0.25, 0, 6.0), (0, 0, 2.0)):
        n.drive(vx, wz, dur)
    d = n.stop(); G, C = d['gt'], d['cmd']
    t_end = G[-1, 0]
    DR = es.dead_reckon(C, t_end, tuple(gt_at(G, C[0, 0])))
    g = G[G[:, 0] >= C[0, 0]]
    path = es.path_length(g[:, 1:3]); err = float(np.hypot(*(DR[-1, 1:3] - g[-1, 1:3])))
    legs = []
    for i in (0, 2):                                     # the two straights: achieved over commanded distance
        a, b = C[i, 0], C[i + 1, 0]
        legs.append(float(np.hypot(*(gt_at(G, b)[:2] - gt_at(G, a)[:2])) / (0.25 * (b - a))))
    turn = math.degrees(np.unwrap(G[:, 3])[np.searchsorted(G[:, 0], C[2, 0])] - np.unwrap(G[:, 3])[np.searchsorted(G[:, 0], C[1, 0])])
    fig, ax = plt.subplots(figsize=(4.6, 4.0))
    ax.plot(g[:, 1], g[:, 2], color=fs.C['gt'], lw=2.4, label='ground truth')
    ax.plot(DR[:, 1], DR[:, 2], color=fs.C['plan'], lw=1.4, ls='--', label='commands integrated')
    ax.plot(*A, 'o', color=fs.C['good'], label='A'); ax.set_aspect('equal'); ax.legend(loc='lower right')
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_title(f'7.02 dead reckoning: {err:.3f} m off after {path:.2f} m')
    return dict(final_error_m=err, path_m=path, final_error_pct_of_path=100 * err / path,
                yaw_error_deg=math.degrees(es.wrap(DR[-1, 3] - g[-1, 3])), achieved_over_commanded=legs,
                true_turn_deg=turn, commanded_turn_deg=90.0), [save(fig, '7.02_dead_reckoning')]


# ---- 7.03, 7.04: legs -------------------------------------------------------------------------------------------------------
def leg_walk(n):
    """Stand 3 s, walk 10 s at 0.25 m/s, stand 1 s; leg velocity of chapter 9 Task 1 against ground truth."""
    legs = es.legs()
    urdf = n.grab(String, 'robot_description', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                                          reliability=ReliabilityPolicy.RELIABLE)).data
    chains = legs.leg_chains(urdf)
    n.start('js', 'imu', 'gt', 'raw')
    s = n.stand(3.0); w0, w1 = n.drive(0.25, 0.0, 10.0); n.stand(1.0)
    d = n.stop(); I, G = d['imu'], d['gt']
    js = [r for r in d['js'] if I[0, 0] <= r[0] <= I[-1, 0]]
    t = np.array([r[0] for r in js])
    names = lambda leg: [f'{leg}_{p}_joint' for p in ('hip', 'upper_leg', 'lower_leg')]
    P = np.array([[legs.foot_and_jacobian(chains[leg], [r[1][j] for j in names(leg)])[0] for leg in legs.LEGS] for r in js])
    w = np.stack([np.interp(t, I[:, 0], I[:, k]) for k in (1, 2, 3)], 1)
    v, _ = es.leg_velocity(t, P, w)
    # true body-frame velocity: p3d twist (world) rotated into base_link
    vb = np.array([quat_R(*g[8:12]).T @ g[5:8] for g in G])
    edges = np.arange(t[0], t[-1], 0.1); mid = edges[:-1] + 0.05
    leg_f, leg_l = es.bin_mean(t, v[:, 0], edges), es.bin_mean(t, v[:, 1], edges)
    true_f, true_l = np.interp(mid, G[:, 0], vb[:, 0]), np.interp(mid, G[:, 0], vb[:, 1])
    walk = (true_f > 0.1) & np.isfinite(leg_f)
    standing = float(np.abs(np.gradient(P, t, axis=0)[(t >= s[0]) & (t <= s[1])]).mean())
    inw = (t >= w0) & (t <= w1 + 1.0)
    leg_dist = float(np.sum(v[inw, 0][:-1] * np.diff(t[inw])))
    gw = G[(G[:, 0] >= w0) & (G[:, 0] <= w1 + 1.0)]
    true_dist = float(np.dot(gw[-1, 1:3] - gw[0, 1:3], [math.cos(gw[0, 3]), math.sin(gw[0, 3])]))
    slip = np.hypot(true_f - leg_f, true_l - leg_l)[walk]
    raw = d.get('raw', np.empty((0, 6)))
    return dict(leg_speed_ms=float(leg_f[walk].mean()), true_speed_ms=float(true_f[walk].mean()),
                leg_speed_error_pct=100 * float(leg_f[walk].mean() / true_f[walk].mean() - 1),
                standing_leg_speed_ms=standing, standing_true_speed_ms=float(np.abs(true_f[mid < s[1]]).mean()),
                standing_leg_body_speed_ms=float(np.abs(leg_f[mid < s[1]]).mean()), leg_distance_m=leg_dist, true_distance_m=true_dist,
                leg_distance_error_pct=100 * (leg_dist / true_dist - 1), velocity_rmse_ms=float(np.sqrt(np.mean((leg_f - true_f)[walk] ** 2))),
                slip_speed_rms_ms=float(np.sqrt(np.mean(slip ** 2))), min_base_height_m=float(G[:, 4].min()),
                joint_state_rate_hz=len(t) / (t[-1] - t[0]),
                champ_odom_raw_messages=len(raw), champ_odom_raw_path_m=es.path_length(raw[:, 1:3]) if len(raw) > 1 else 0.0,
                foot_contacts_publishers=n.count_publishers('/foot_contacts')), (mid - mid[0], true_f, leg_f, walk)


def plot_legs(ax, curves, title):
    tm, true_f, leg_f, _ = curves
    ax.plot(tm, true_f, color=fs.C['gt'], lw=2.0, label='ground truth')
    ax.plot(tm, leg_f, color=fs.C['est'], lw=1.0, label='stance legs + gyro')
    ax.set_xlabel('simulated time [s]'); ax.set_ylabel('forward velocity [m/s]'); ax.set_title(title)


@task('7.03')
def t703(n):
    import fix_7_03                          # rolling-sphere foot model; leg_walk (centre at rest) stays for 7.04
    m, (tm, true_f, leg_f, _, old_f) = fix_7_03.walk_metrics(n, sys.modules[__name__])
    fig, ax = plt.subplots(figsize=(6.4, 3.0))
    ax.plot(tm, true_f, color=fs.C['gt'], lw=2.0, label='ground truth')
    ax.plot(tm, old_f, color=fs.C['est'], lw=0.8, alpha=0.5, label=f'foot centre at rest ({m["centre_model_speed_error_pct"]:+.1f} %)')
    ax.plot(tm, leg_f, color=fs.C['est'], lw=1.2, label=f'rolling foot ({m["leg_speed_error_pct"]:+.1f} %)')
    ax.set_xlabel('simulated time [s]'); ax.set_ylabel('forward velocity [m/s]')
    ax.set_title('7.03 stance-leg velocity while walking'); ax.legend(loc='upper left', fontsize=7)
    m['leg_speed_error_pct_abs'] = abs(m['leg_speed_error_pct'])
    return m, [save(fig, '7.03_leg_velocity')]


@task('7.04')
def t704(n):
    normal, c0 = leg_walk(n)
    start_stack(n, 'low_friction')
    low, c1 = leg_walk(n)
    fig, axs = plt.subplots(1, 2, figsize=(8.6, 3.0), sharey=True)
    plot_legs(axs[0], c0, f'mu 0.6: leg distance {normal["leg_distance_error_pct"]:+.1f} %')
    plot_legs(axs[1], c1, f'mu 0.2: leg distance {low["leg_distance_error_pct"]:+.1f} %'); axs[1].legend(loc='upper left')
    out = save(fig, '7.04_slip')
    return dict(normal=normal, low_friction=low, leg_error_change_pp=low['leg_distance_error_pct'] - normal['leg_distance_error_pct'],
                slip_rms_ratio=low['slip_speed_rms_ms'] / normal['slip_speed_rms_ms'],
                true_distance_ratio=low['true_distance_m'] / normal['true_distance_m']), [out]


# ---- 7.05 to 7.08: scan registration ----------------------------------------------------------------------------------------
def reg_result(x, rel):
    return dict(estimate=x.tolist(), translation_error_m=float(np.hypot(*(x[:2] - rel[:2]))),
                yaw_error_deg=abs(math.degrees(es.wrap(x[2] - rel[2]))))


def gyro_dyaw(I, t1, t2):
    y = es.integrate(I[:, 0], I[:, 3])
    return float(np.interp(t2, I[:, 0], y) - np.interp(t1, I[:, 0], y))


@task('7.05')
def t705(n):
    n.start('gt'); n.stand(2.0)
    t1, s1 = n.scan(); n.stand(1.0); t2, s2 = n.scan()
    d = n.stop(); G = d['gt']
    rel = es.relative(gt_at(G, t1), gt_at(G, t2))
    lmap = es.LineMap(s1)
    x, matches, rms, ok, cov = es.register(s2, lmap, [0.0, 0.0, 0.0], fix_yaw=False)
    ev, _ = es.info_per_point(s2, lmap, x)
    fig, ax = plt.subplots(figsize=(4.8, 4.2))
    overlay(ax, s1, s2, x, f'7.05 two standing scans, {matches} matches, rms {100 * rms:.1f} cm', fs.C['est'])
    ax.legend(loc='upper right', markerscale=4)
    return dict(true_relative=rel.tolist(), matches=matches, rms_m=rms, ok=ok, points=[len(s1), len(s2)],
                info_per_point=ev.tolist(), cov_xy_sd_m=np.sqrt(np.diag(cov)).tolist(), **reg_result(x, rel)), [save(fig, '7.05_stationary')]


@task('7.06')
def t706(n):
    n.start('gt', 'imu'); n.stand(1.0)
    t1, s1 = n.scan(); n.drive(0.25, 0.0, 2.5); n.stand(3.0); t2, s2 = n.scan()
    d = n.stop(); G, I, C = d['gt'], d['imu'], d['cmd']
    rel = es.relative(gt_at(G, t1), gt_at(G, t2))
    dr = es.dead_reckon(C, t2)[-1, 1:]                      # commands integrated from the first scan's frame
    guess = np.array([dr[0], dr[1], gyro_dyaw(I, t1, t2)])
    lmap = es.LineMap(s1)
    # yaw is solved too, from the gyro value as its guess: holding it at the gyro's few-tenths-of-a-degree error moved the
    # translation by that angle times an effective lever of about 3.6 m (results/7.06_before_failed.json)
    x, matches, rms, ok, _ = es.register(s2, lmap, guess, fix_yaw=False)
    x0, m0, _, ok0, _ = es.register(s2, lmap, [0.0, 0.0, guess[2]], fix_yaw=False)
    x_held = es.register(s2, lmap, guess, fix_yaw=True)[0]                        # the previous method: yaw held at the gyro value
    fig, axs = plt.subplots(1, 2, figsize=(8.6, 3.9), sharey=True)
    overlay(axs[0], s1, s2, guess, f'guess from commands: {100 * np.hypot(*(guess[:2] - rel[:2])):.1f} cm off', fs.C['plan'])
    overlay(axs[1], s1, s2, x, f'registered: {100 * np.hypot(*(x[:2] - rel[:2])):.1f} cm off', fs.C['est'])
    axs[1].legend(loc='upper right', markerscale=4)
    return dict(true_relative=rel.tolist(), guess=guess.tolist(), guess_error_m=float(np.hypot(*(guess[:2] - rel[:2]))),
                matches=matches, rms_m=rms, ok=ok, zero_guess=dict(ok=ok0, matches=m0, **reg_result(x0, rel)),
                zero_guess_x_m=float(x0[0]), zero_guess_error_m=float(np.hypot(*(x0[:2] - rel[:2]))), zero_guess_matches=m0, zero_guess_ok=bool(ok0),
                true_step_m=float(np.hypot(*rel[:2])), gyro_yaw_error_deg=abs(math.degrees(guess[2] - rel[2])),
                held_yaw_error_m=float(np.hypot(*(x_held[:2] - rel[:2]))), **reg_result(x, rel)), [save(fig, '7.06_translation')]


@task('7.07')
def t707(n):
    n.start('gt', 'imu'); n.stand(1.0)
    t1, s1 = n.scan(); n.drive(0.0, 0.5, 1.2); n.stand(3.0); t2, s2 = n.scan()
    d = n.stop(); G, I = d['gt'], d['imu']
    rel = es.relative(gt_at(G, t1), gt_at(G, t2))
    lmap = es.LineMap(s1)
    guess = np.array([0.0, 0.0, gyro_dyaw(I, t1, t2)])
    x, matches, rms, ok, _ = es.register(s2, lmap, guess, fix_yaw=False)
    x0, m0, _, ok0, _ = es.register(s2, lmap, [0.0, 0.0, 0.0], fix_yaw=False)
    r0 = reg_result(x0, rel)
    fig, axs = plt.subplots(1, 2, figsize=(8.6, 3.9), sharey=True)
    overlay(axs[0], s1, s2, x0, f'zero guess: {r0["yaw_error_deg"]:.1f} deg off', fs.C['bad'])
    overlay(axs[1], s1, s2, x, f'gyro guess: {abs(math.degrees(es.wrap(x[2] - rel[2]))):.2f} deg off', fs.C['est'])
    axs[1].legend(loc='upper right', markerscale=4)
    return dict(true_relative_deg=math.degrees(rel[2]), true_relative=rel.tolist(), gyro_guess_deg=math.degrees(guess[2]),
                gyro_guess_error_deg=abs(math.degrees(es.wrap(guess[2] - rel[2]))), matches=matches, rms_m=rms, ok=ok,
                zero_guess=dict(ok=ok0, matches=m0, **r0), **reg_result(x, rel)), [save(fig, '7.07_rotation')]


def scan_pairs(n, clouds, I, G):
    """Scan-to-scan registration of consecutive clouds as lidar_odom.py predicts: constant velocity, gyro yaw, translation only.
    Returns rows (t, estimate dx dy dyaw, truth dx dy dyaw, smallest information per point at the true pose)."""
    S = [(stamp(m), es.crop(n.to_base(m))) for m in clouds]
    rows, prev = [], np.zeros(2)
    for (ta, a), (tb, b) in zip(S, S[1:]):
        rel = es.relative(gt_at(G, ta), gt_at(G, tb))
        lmap = es.LineMap(a)
        guess = np.array([*prev, gyro_dyaw(I, ta, tb)])
        x, _, _, ok, _ = es.register(b, lmap, guess, fix_yaw=True)
        x = x if ok else guess
        prev = x[:2]
        rows.append((tb, *x, *rel, es.info_per_point(b, lmap, rel)[0][0]))
    return np.array(rows)


def compose(rel_rows, p0):
    P = [np.array(p0, float)]
    for r in rel_rows:
        p = P[-1]; P.append(np.array([*(p[:2] + es.rot(p[2]) @ r[:2]), p[2] + r[2]]))
    return np.array(P)


@task('7.08')
def t708(n):
    import fix_7_08 as fix78                                                    # clouds levelled with the transform at their own stamp
    at = fix78.AtStamp(n); n.spin_for(1.0)
    try:
        n.start('gt', 'imu', 'cloud'); n.stand(1.0); w0, w1 = n.drive(0.25, 0.0, 8.0); n.stand(1.0)
        d = n.stop(); G, I = d['gt'], d['imu']
        R = scan_pairs(at, d['cloud'], I, G)
        R_latest = scan_pairs(n, d['cloud'], I, G)                              # the earlier method: latest transform, final standing tilt
    finally:
        at.close()
    vfw = np.interp(R[:, 0], G[:, 0], np.hypot(G[:, 5], G[:, 6]))
    walk = (R[:, 0] > w0) & (R[:, 0] < w1) & (vfw > 0.1)
    e = np.hypot(R[:, 1] - R[:, 4], R[:, 2] - R[:, 5])
    e_latest = np.hypot(R_latest[:, 1] - R_latest[:, 4], R_latest[:, 2] - R_latest[:, 5])
    p0 = gt_at(G, R[0, 0] - 0.1)
    chain = compose(R[:, 1:4], p0); truth = es.interp_pose(G[:, :4], R[:, 0])
    drift = float(np.hypot(*(chain[-1, :2] - truth[-1, 1:3]))); path = es.path_length(truth[:, 1:3])
    fig, axs = plt.subplots(1, 2, figsize=(8.6, 3.1), gridspec_kw={'width_ratios': [1.4, 1]})
    axs[0].plot(R[:, 0] - R[0, 0], 100 * e, '.-', ms=3, lw=0.6, color=fs.C['est'])
    axs[0].set_xlabel('simulated time [s]'); axs[0].set_ylabel('per-pair error [cm]')
    axs[0].set_title(f'7.08 scan to scan while walking: RMS {100 * np.sqrt(np.mean(e[walk] ** 2)):.2f} cm')
    axs[1].plot(truth[:, 1], truth[:, 2], color=fs.C['gt'], lw=2.4, label='ground truth')
    axs[1].plot(chain[1:, 0], chain[1:, 1], color=fs.C['est'], lw=1.2, label='pairs chained')
    axs[1].set_aspect('equal', adjustable='datalim'); axs[1].legend(); axs[1].set_xlabel('x [m]'); axs[1].set_ylabel('y [m]')
    return dict(pairs=int(len(R)), walking_pairs=int(walk.sum()), pair_translation_rmse_m=float(np.sqrt(np.mean(e[walk] ** 2))),
                pair_translation_max_m=float(e[walk].max()), pair_translation_rmse_latest_tf_m=float(np.sqrt(np.mean(e_latest[walk] ** 2))),
                true_step_mean_m=float(np.hypot(R[walk, 4], R[walk, 5]).mean()),
                chained_drift_m=drift, chained_path_m=path, chained_drift_pct=100 * drift / path,
                min_info_per_point=float(R[:, 7].min()), degenerate_fraction=float(np.mean(R[:, 7] < 0.02))), [save(fig, '7.08_walking_pairs')]


# ---- 7.09 to 7.14: the running estimator ------------------------------------------------------------------------------------
def square(n, laps, keys=('gt', 'odom', 'lo', 'imu')):
    """laps of the SIDE square from the current pose, p03 Follower on /odom (no ground truth in the loop)."""
    x0, y0, a0 = n.latest('odom')
    pts = [(x0 + c * math.cos(a0) - s * math.sin(a0), y0 + c * math.sin(a0) + s * math.cos(a0))
           for _ in range(laps) for c, s in shapes.square_corners(SIDE)]
    f = shapes.Follower(pts, final_yaw=a0)
    odom = {}
    sub = n.create_subscription(Odometry, 'odom', lambda m: odom.update(p=(m.pose.pose.position.x, m.pose.pose.position.y,
                                                                           yaw_of(m.pose.pose.orientation))), BE)
    n.start(*keys); n.stand(1.0); t0, wall0 = n.now(), time.time()
    while n.now() - t0 < 200.0 * laps:
        cmd = f.step(n.now(), *odom['p'])
        if cmd is None:
            break
        n.send(cmd[0], cmd[1]); n.spin_for(0.05)
    n.stand(2.0)
    n.destroy_subscription(sub)
    d = n.stop(); d['rtf'] = (n.now() - t0) / (time.time() - wall0); d['finished'] = cmd is None
    return d


def scored(est, G):
    e, g = es.anchored(est[:, :4], G[:, :4])
    err = np.hypot(e[:, 1] - g[:, 1], e[:, 2] - g[:, 2]); yerr = np.degrees(np.abs(np.vectorize(es.wrap)(e[:, 3] - g[:, 3])))
    return e, g, err, yerr


def rate(rows):
    return (len(rows) - 1) / (rows[-1, 0] - rows[0, 0])


def path_fig(G, curves, title, name):
    fig, ax = plt.subplots(figsize=(4.8, 4.4))
    ax.plot(G[:, 1], G[:, 2], color=fs.C['gt'], lw=2.6, label='ground truth')
    for (e, label, color) in curves:
        ax.plot(e[:, 1], e[:, 2], color=color, lw=1.1, label=label)
    ax.plot(G[0, 1], G[0, 2], 'o', color=fs.C['good'], ms=6, label='start')
    pad = 0.4
    ax.set_xlim(G[:, 1].min() - pad, G[:, 1].max() + pad); ax.set_ylim(G[:, 2].min() - pad, G[:, 2].max() + pad)
    draw_arena(ax); ax.set_aspect('equal'); ax.legend(loc='center', fontsize=8); ax.set_title(title)
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
    return save(fig, name)


@task('7.09')
def t709(n):
    lost0 = (LOGS / 'est.log').read_text().count('registration lost')
    d = square(n, 1); G, L = d['gt'], d['lo']
    e, g, err, _ = scored(L, G); path = es.path_length(g[:, 1:3])
    step_diff = np.hypot(*(np.diff(e[:, 1:3], axis=0) - np.diff(g[:, 1:3], axis=0)).T)
    out = path_fig(G, [(e, '/lidar_odom', fs.C['est'])], f'7.09 one lap: {100 * err[-1]:.1f} cm off at the end', '7.09_lap')
    return dict(lidar_odom_rate_hz=rate(L), messages=len(L), rejected_registrations=int(np.sum(L[:, 4] == 1.0)),
                map_reseeds=(LOGS / 'est.log').read_text().count('registration lost') - lost0,
                final_error_m=float(err[-1]), path_m=path, final_error_pct_of_path=100 * float(err[-1]) / path,
                max_step_discrepancy_m=float(step_diff.max()), rtf=d['rtf'], follower_finished=d['finished']), [out]


@task('7.11')
def t711(n):
    import fix_7_11                          # the EKF of params/7.11_ekf.yaml: lidar_odom_se2 (yaw from the scans) + gyro rate on /odom_711
    p = node_proc('lidar_odom_se2', 'lidar_odom_se2', fix_yaw='false')
    n.watch('lidar_odom_se2', 'se2'); n.watch('odom_711', 'e711')
    n.grab(Odometry, 'lidar_odom_se2', timeout=60)
    q = fix_7_11.ekf_proc(LOGS)
    try:
        n.grab(Odometry, 'odom_711', timeout=60)
        d = square(n, 1, keys=('gt', 'odom', 'lo', 'imu', 'se2', 'e711'))
    finally:
        stop_group(q); stop_group(p)
    G, O, L, S, I, E = d['gt'], d['odom'], d['lo'], d['se2'], d['imu'], d['e711']
    eo, _, err_o, yo = scored(O, G); el, gl, err_l, yl = scored(L, G); _, _, err_s, ys = scored(S, G); _, _, err_e, ye = scored(E, G)
    gyro = np.column_stack([I[:, 0], np.zeros(len(I)), np.zeros(len(I)), es.integrate(I[:, 0], I[:, 3])])
    _, _, _, yg = scored(gyro, G)
    rms = lambda x: float(np.sqrt(np.mean(x ** 2)))
    jump = np.hypot(*(np.diff(el[:, 1:3], axis=0) - np.diff(gl[:, 1:3], axis=0)).T); j = int(np.argmax(jump))   # as 7.09
    fig, axs = plt.subplots(1, 2, figsize=(8.6, 3.0))
    for (rows, x, label, c) in ((E, err_e, 'EKF with scan yaw', fs.C['est']), (S, err_s, 'scan-yaw odometry (its input)', fs.C['est2']),
                                (O, err_o, 'stack EKF /odom', fs.C['muted']), (L, err_l, '/lidar_odom (gyro yaw)', fs.C['plan'])):
        axs[0].plot(rows[:, 0] - G[0, 0], 100 * x, lw=1.0, color=c, label=label)
    for (rows, y, label, c) in ((E, ye, 'EKF with scan yaw', fs.C['est']), (O, yo, 'stack EKF /odom', fs.C['muted']), (I, yg, 'gyro alone', fs.C['plan'])):
        axs[1].plot(rows[:, 0] - G[0, 0], y, lw=1.0, color=c, label=label)
    axs[0].set_ylabel('position error [cm]'); axs[1].set_ylabel('yaw error [deg]'); axs[0].legend(fontsize=6); axs[1].legend(fontsize=6)
    for a in axs:
        a.set_xlabel('simulated time [s]')
    axs[0].set_title(f'7.11 EKF {100 * rms(err_e):.1f} cm, scan-yaw input {100 * rms(err_s):.1f} cm RMS')
    return dict(odom_rate_hz=rate(E), lidar_odom_rate_hz=rate(L), ekf_ate_cm=100 * rms(err_e), lidar_ate_cm=100 * rms(err_l),
                ekf_minus_lidar_ate_cm=100 * (rms(err_e) - rms(err_s)), ekf_minus_gyro_yaw_lidar_ate_cm=100 * (rms(err_e) - rms(err_l)),
                scan_yaw_ate_cm=100 * rms(err_s), stack_ekf_ate_cm=100 * rms(err_o), stack_odom_rate_hz=rate(O),
                yaw_rmse_deg=dict(ekf=rms(ye), stack_ekf=rms(yo), lidar_odom=rms(yl), scan_yaw=rms(ys), gyro_alone=rms(yg)),
                final_yaw_error_deg=dict(ekf=float(ye[-1]), stack_ekf=float(yo[-1]), scan_yaw=float(ys[-1]), gyro_alone=float(yg[-1])),
                ekf_yaw_rmse_deg=rms(ye), gyro_yaw_rmse_deg=rms(yg), ekf_final_yaw_error_deg=float(ye[-1]),
                lidar_max_step_cm=100 * float(jump[j]), lidar_max_step_at_s=float(el[j + 1, 0] - G[0, 0]),
                rtf=d['rtf'], follower_finished=d['finished']), [save(fig, '7.11_fusion')]


@task('7.12')
def t712(n):
    n.start('odom'); n.stand(5.0); O = n.stop()['odom']
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1')
    out = subprocess.run([PY, str(ROOT / 'src/go2_nav_sim/test/test_rep103_signs.py')], capture_output=True, text=True,
                         timeout=600, env=env).stdout
    lines = [ln for ln in out.splitlines() if re.search(r'forward:|ccw turn:|parents of|passed|failed', ln)]
    m = re.search(r'(\d+) passed', out)
    t = re.search(r'odom->base_footprint transforms (\d+), not matching an /odom pose (\d+)', out)
    return dict(sign_tests_passed=int(m.group(1)) if m else 0, odom_rate_hz=rate(O), output=lines,
                transforms=int(t.group(1)) if t else None, unmatched=int(t.group(2)) if t else None), []


@task('7.13')
def t713(n):
    start_stack(n, 'arena'); attempts = start_nav(n)
    BAGS.mkdir(parents=True, exist_ok=True)
    bag = BAGS / f'm713_{time.strftime("%H%M%S")}'
    rec = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(bag), '/odom', '/odom_gt', '/amcl_pose', '/lidar_odom'],
                           stdout=open(LOGS / 'bag.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    n.spin_for(4.0)
    mission = subprocess.run([PY, str(ROOT / 'src/go2_nav_sim/scripts/go_to_goal.py')], capture_output=True, text=True, timeout=900)
    n.spin_for(3.0); stop_group(rec)
    res = [ln for ln in mission.stdout.splitlines() if ln.startswith('RESULT')]
    out = subprocess.run([PY, str(ROOT / 'src/go2_nav_sim/scripts/bag_metrics.py'), str(bag)], capture_output=True, text=True, timeout=300)
    subprocess.run(['bash', str(ROOT / 'scripts/stop.sh'), 'nav'], check=False)
    m = json.loads(out.stdout[out.stdout.index('{'):]) if '{' in out.stdout else dict(error=out.stderr[-500:])
    return dict(**m, mission=res[0] if res else mission.stdout[-300:], nav_attempts=attempts, bag=str(bag)), []


@task('7.14')
def t714(n):
    import fix_7_14                          # follower and scoring on lidar_odom_se2 (yaw from the scans), the stack /odom scored beside it
    return fix_7_14.t714(n, sys.modules[__name__])


# ---- 7.10: Kalman filter ----------------------------------------------------------------------------------------------------
@task('7.10')
def t710(n):
    acc = []                                                          # raw accelerometer: (stamp, ax, ay, az), 100 Hz
    sub = n.create_subscription(Imu, 'imu/data', lambda m: acc.append((stamp(m), m.linear_acceleration.x, m.linear_acceleration.y,
                                                                      m.linear_acceleration.z)), BE)
    n.start('scan', 'gt', 'cloud', 'imu'); s0, s1 = n.stand(2.0); w0, w1 = n.drive(0.25, 0.0, 10.0); n.stand(0.5)
    d = n.stop(); n.destroy_subscription(sub); G, I = d['gt'], d['imu']; acc = np.array(acc)
    rp = lambda tt: (np.interp(tt, I[:, 0], I[:, 4]), np.interp(tt, I[:, 0], I[:, 5]))      # IMU roll, pitch at a stamp
    Z, Zold, g = [], [], None                                      # wall distance (tracked, plane fit) and the old forward-band median
    for m in d['cloud']:
        tt = stamp(m); P = n.to_base(m, 'base_link'); dist = e7.wall_distance(P, *rp(tt), guess=g)
        Zold.append((tt, es.front_distance(P, *rp(tt))))
        if np.isfinite(dist):
            Z.append((tt, dist)); g = dist - (0.025 if tt > w0 else 0.0)        # next scan: 0.1 s at the commanded 0.25 m/s closer
    Z, Zold = np.array(Z), np.array(Zold); Zold = Zold[np.isfinite(Zold[:, 1])]
    B = d['scan']; B = B[np.isfinite(B[:, 1])]                     # the /scan beam straight ahead, for comparison
    def series(Z):
        st = Z[(Z[:, 0] >= s0) & (Z[:, 0] <= s1)]
        r0 = float(st[:, 1].mean()); W = Z[(Z[:, 0] >= w0) & (Z[:, 0] <= w1)]
        return W[:, 0], r0 - W[:, 1], float(st[:, 1].var()), r0, float(np.mean(np.interp(st[:, 0], G[:, 0], G[:, 1])))
    t, z, R, r0, x0 = series(Z)                                    # x0: true position averaged over the same standing scans as r0
    tb, zb, _, rb0, xb0 = series(B); to, zo, _, _, xo0 = series(Zold)
    truth = np.interp(t, G[:, 0], G[:, 1]) - x0
    ta = acc[:, 0]; a_fwd = e7.forward_accel(acc[:, 1:], np.interp(ta, I[:, 0], I[:, 4]), np.interp(ta, I[:, 0], I[:, 5]))
    sa = (ta >= s0) & (ta <= s1); b0, sd_a = float(a_fwd[sa].mean()), float(a_fwd[sa].std())
    qa, qb = sd_a ** 2 * float(np.median(np.diff(ta))), 1e-6        # qa: standing accelerometer variance times the 10 ms sample period
    S, D, nis, used = e7.run_ins_kf(t, z, ta, a_fwd, v0=0.25, qa=qa, qb=qb, r=max(R, 1e-6), gate=e7.GATE, b0=b0)
    dr = z[0] + 0.25 * (t - t[0])
    rms = lambda x: float(np.sqrt(np.mean(x ** 2)))
    cv = {}                                                         # the constant-velocity filter of the first version on the same series
    for qq in (0.1, 0.01):
        Sc, _, nc, uc = es.run_kf(t, z, v0=0.25, q=qq, r=max(R, 1e-6), gate=9.0)
        cv[f'cv_q{qq:g}_kf_over_accepted'] = rms(Sc[:, 0] - truth) / rms((z - truth)[uc]); cv[f'cv_q{qq:g}_gated'] = int((~uc).sum())
        cv[f'cv_q{qq:g}_nis_mean'] = float(nc[1:][uc[1:]].mean())
    last = t >= w1 - 5.0
    true_v = float((truth[last][-1] - truth[last][0]) / (t[last][-1] - t[last][0]))
    kf_v = float(S[last, 1].mean())
    scan_err = zb - (np.interp(tb, G[:, 0], G[:, 1]) - xb0)
    fig, axs = plt.subplots(1, 2, figsize=(8.6, 3.0))
    tt = t - t[0]
    axs[0].plot(tt, 100 * (z - truth), '.', ms=3, color=fs.C['muted'], label='wall distance (plane fit)')
    axs[0].plot(tt, 100 * (dr - truth), color=fs.C['plan'], lw=1.2, label='commanded speed')
    axs[0].plot(tt, 100 * (S[:, 0] - truth), color=fs.C['est'], lw=1.4, label='Kalman filter + accelerometer')
    axs[0].set_ylabel('position error [cm]'); axs[0].legend(loc='upper left')
    axs[0].set_title(f'7.10 RMS: KF {100 * rms(S[:, 0] - truth):.2f} cm, measurement {100 * rms(z - truth):.2f} cm')
    axs[1].fill_between(tt, S[:, 1] - 2 * D[:, 1], S[:, 1] + 2 * D[:, 1], color=fs.C['fill'], label='KF 2 sigma')
    axs[1].plot(tt, S[:, 1], color=fs.C['est'], lw=1.2, label='KF velocity')
    tv = np.gradient(G[:, 1], G[:, 0]); gm = (G[:, 0] >= w0) & (G[:, 0] <= w1)
    axs[1].plot(G[gm, 0] - t[0], tv[gm], color=fs.C['gt'], lw=0.8, label='true')
    axs[1].set_ylim(0, 0.45); axs[1].set_ylabel('velocity [m/s]'); axs[1].legend(loc='lower right')
    for a in axs:
        a.set_xlabel('time since the walk started [s]')
    off = z - truth; rej = off[~used]
    sweep = {}                                                      # the same series refiltered with other qa (worked example)
    for f_ in (0.1, 1.0, 10.0, 100.0):
        Sq, _, nq, uq = e7.run_ins_kf(t, z, ta, a_fwd, v0=0.25, qa=qa * f_, qb=qb, r=max(R, 1e-6), gate=e7.GATE, b0=b0)
        sweep[f'qa_x{f_:g}_kf_over_accepted'] = rms(Sq[:, 0] - truth) / rms(off[uq])
        sweep[f'qa_x{f_:g}_nis_mean'] = float(nq[1:][uq[1:]].mean()); sweep[f'qa_x{f_:g}_gated'] = int((~uq).sum())
    return dict(**sweep, **cv, posterior_sd_over_meas_sd=float(np.median(D[50:][used[50:], 0]) / math.sqrt(max(R, 1e-6))),   # after updates, 2nd half
                kf_rmse_m=rms(S[:, 0] - truth), meas_rmse_m=rms(off), dead_reckoning_rmse_m=rms(dr - truth),
                kf_rmse_over_meas_rmse=rms(S[:, 0] - truth) / rms(off), accepted_meas_rmse_m=rms(off[used]),
                kf_rmse_over_accepted_meas_rmse=rms(S[:, 0] - truth) / rms(off[used]), kf_rmse_at_accepted_m=rms((S[:, 0] - truth)[used]), gated_fraction=float(np.mean(~used)),
                gated_offset_min_m=float(np.abs(rej).min()) if len(rej) else None,
                gated_offset_max_m=float(np.abs(rej).max()) if len(rej) else None,
                old_front_median_rmse_m=rms(zo - (np.interp(to, G[:, 0], G[:, 1]) - xo0)), old_front_median_gt_1m_off=int(np.sum(np.abs(zo - (np.interp(to, G[:, 0], G[:, 1]) - xo0)) > 1.0)),
                scan_beam_more_than_1m_off=int(np.sum(np.abs(scan_err) > 1.0)), measurement_sd_m=math.sqrt(R), qa=qa, qb=qb,
                accel_standing_sd_ms2=sd_a, accel_standing_mean_ms2=b0, accel_bias_final_ms2=float(S[-1, 2]), accel_samples=len(ta),
                kf_speed_ms=kf_v, true_speed_ms=true_v, speed_error_pct_abs=100 * abs(kf_v / true_v - 1),
                nis_mean_used=float(nis[1:][used[1:]].mean()), gated=int((~used).sum()), updates=len(t), start_distance_m=r0,
                scan_beam=dict(start_range_m=rb0, rmse_m=rms(scan_err), more_than_1m_off=int(np.sum(np.abs(scan_err) > 1.0)), n=len(zb)),
                imu_pitch_deg_range=[float(np.degrees(I[:, 5].min())), float(np.degrees(I[:, 5].max()))]), [save(fig, '7.10_kalman')]


# ---- 7.15: corridor ---------------------------------------------------------------------------------------------------------
@task('7.15', world='corridor')
def t715(n):
    p = node_proc('lidar_odom_noprior', 'lidar_odom_noprior', trans_prior='0.0')
    n.watch('lidar_odom_noprior', 'np')
    try:
        n.grab(Odometry, 'lidar_odom_noprior', timeout=60)
        n.start('gt', 'lo', 'np', 'odom', 'imu', 'cloud'); n.stand(2.0); w0, w1 = n.drive(0.25, 0.0, 12.0); n.stand(1.0)
        d = n.stop()
    finally:
        stop_group(p)
    G, I = d['gt'], d['imu']
    R = scan_pairs(n, d['cloud'], I, G)
    out, curves = {}, {}
    for key in ('lo', 'np', 'odom'):
        E = d[key]; E = E[E[:, 0] >= w0 - 0.2]
        e, g = es.anchored(E[:, :4], G[:, :4]); curves[key] = (e, g)
        out[key] = dict(along_m=float(e[-1, 1] - g[-1, 1]), across_m=float(e[-1, 2] - g[-1, 2]),
                        rejected=int(np.sum(E[:, 4] == 1.0)), reported_sd_along_m=float(math.sqrt(E[-1, 4])))
    walked = float(curves['lo'][1][-1, 1] - curves['lo'][1][0, 1])
    # Along-corridor speed of the prior-on estimate (slope of x over a window), to test where its backward run comes from:
    # carried in from the stand before the walk, or built up during the walk.
    e_all, _ = es.anchored(d['lo'][d['lo'][:, 0] >= w0 - 2.0][:, :4], G[:, :4])
    def speed(E, a, b):
        k = (E[:, 0] >= a) & (E[:, 0] <= b)
        return float(np.polyfit(E[k, 0], E[k, 1], 1)[0]) if k.sum() > 3 else math.nan
    v = dict(prior_speed_stand_m_s=speed(e_all, w0 - 2.0, w0), prior_speed_walk_first_2s_m_s=speed(e_all, w0, w0 + 2.0),
             prior_speed_walk_last_2s_m_s=speed(e_all, w1 - 2.0, w1), true_speed_walk_m_s=walked / (w1 - w0))
    fig, axs = plt.subplots(1, 2, figsize=(8.6, 3.1))
    g = curves['lo'][1]; t0 = g[0, 0]
    axs[0].plot(g[:, 0] - t0, g[:, 1] - g[0, 1], color=fs.C['gt'], lw=2.4, label='ground truth')
    for key, label, c in (('lo', 'prior on (stack)', fs.C['est']), ('np', 'prior off', fs.C['bad'])):
        e = curves[key][0]; axs[0].plot(e[:, 0] - t0, e[:, 1] - g[0, 1], color=c, lw=1.2, label=label)
    axs[0].set_xlabel('simulated time [s]'); axs[0].set_ylabel('distance along the corridor [m]'); axs[0].legend()
    axs[0].set_title(f'7.15 corridor: truth {walked:.2f} m')
    axs[1].plot(R[:, 0] - t0, R[:, 7], '.', ms=3, color=fs.C['est'])
    axs[1].axhline(0.02, color=fs.C['bad'], lw=0.8, ls='--'); axs[1].set_yscale('symlog', linthresh=1e-3)
    axs[1].set_xlabel('simulated time [s]'); axs[1].set_ylabel('smallest information per point')
    across = abs(out['lo']['across_m'])
    return dict(true_walked_m=walked, prior=out['lo'], no_prior=out['np'], ekf=out['odom'],
                degenerate_fraction=float(np.mean(R[:, 7] < 0.02)), max_min_info_per_point=float(R[:, 7].max()),
                across_error_prior_m=across, along_error_prior_m=abs(out['lo']['along_m']),
                along_error_noprior_m=abs(out['np']['along_m']), across_error_noprior_m=abs(out['np']['across_m']),
                along_over_across_ratio=abs(out['lo']['along_m']) / max(across, 1e-3), rejected_noprior=out['np']['rejected'],
                reported_sd_along_prior_m=out['lo']['reported_sd_along_m'], **v), [save(fig, '7.15_corridor')]


# ---- results ----------------------------------------------------------------------------------------------------------------
def rule_text(rule):
    k, v = next(iter(rule.items()))
    return {'max': '<=', 'min': '>=', 'equals': '=='}[k] + f' {v}'


def passes(value, rule):
    k, v = next(iter(rule.items()))
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return False
    return value <= v if k == 'max' else value >= v if k == 'min' else value == v


def jsonable(x):
    if isinstance(x, dict):
        return {k: jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple, np.ndarray)):
        return [jsonable(v) for v in x]
    if isinstance(x, (np.floating, float)):
        return None if math.isnan(x) else float(x)
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, np.bool_):
        return bool(x)
    return x


def run(n, tid):
    """Runs the task acc['runs'] times (default 1), each repeat on a fresh simulator; verified only when every run passes."""
    f, world, at_a = TASKS[tid]
    acc = ACC[tid]; t0 = time.time(); runs = []
    for k in range(acc.get('runs', 1)):
        if k:
            start_stack(n, world)
        elif tid != '7.13':
            ensure(n, world, at_a)
        metrics, outputs = f(n)
        n.send(0.0)
        checks = {c: dict(value=metrics.get(c), rule=rule_text(r), passed=passes(metrics.get(c), r)) for c, r in acc['checks'].items()}
        runs.append((metrics, outputs, checks))
    n_pass = sum(all(c['passed'] for c in ch.values()) for _, _, ch in runs)
    metrics, outputs, checks = runs[-1]                       # metrics and figure of the last run; every run's scalars below
    rule = '; '.join(f'{c} {x["rule"]}' for c, x in checks.items()) + (f'; in each of {len(runs)} runs' if len(runs) > 1 else '')
    res = dict(id=tid, title=acc['title'], status='verified' if n_pass == len(runs) else 'failed', metrics=metrics,
               acceptance=f'{rule}. Basis: {acc["basis"]}', checks=checks, runs_passed=n_pass, runs_total=len(runs),
               per_run=[{k: v for k, v in m.items() if isinstance(v, (int, float))} for m, _, _ in runs] if len(runs) > 1 else None,
               outputs=outputs, command=f'python3 tasks/s07_state-estimation/run.py {tid}', world=world, wall_s=round(time.time() - t0, 1))
    (RES / f'{tid}.json').write_text(json.dumps(jsonable(res), indent=2) + '\n')
    fmt = lambda v: f'{v:.4g}' if isinstance(v, float) else repr(v)
    print(f'{tid} {res["status"]} ({n_pass} of {len(runs)} runs): '
          + ', '.join(f'{c}={fmt(x["value"])}' for c, x in checks.items()), flush=True)


ORDER = ['7.05', '7.01', '7.06', '7.07', '7.02', '7.08', '7.03', '7.10', '7.12', '7.09', '7.11', '7.14', '7.13', '7.04', '7.15']

if __name__ == '__main__':
    args = sys.argv[1:]
    ids = ORDER if args == ['all'] else args
    if not ids or any(i not in TASKS for i in ids):
        sys.exit(__doc__)
    RES.mkdir(exist_ok=True); FIG.mkdir(exist_ok=True); LOGS.mkdir(exist_ok=True)
    rclpy.init()
    node = Probe()
    try:
        for i in ids:
            run(node, i)
    finally:
        node.send(0.0)
