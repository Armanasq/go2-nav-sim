#!/usr/bin/env python3
"""Stage 11 acceptance tests: perceptive locomotion and terrain-aware routes for the Gazebo Go2 (CHAMP gait).
usage: /usr/bin/python3 run.py <task-id>|all [--video]        e.g. /usr/bin/python3 run.py 11.01
Starts the simulator (launch/sim_s11.launch.py, worlds/s11_arena.world) and the estimation launch itself when they are not
running, with the gait a task needs; logs in logs/. Steps, bars and rough patches are spawned per trial and the robot is put
back on marker A with /gazebo/set_entity_state between trials. Perception, decisions and control use the robot's sensors and
/odom (lidar odometry + EKF); /odom_gt and /gazebo/link_states are read only to score. Writes results/<id>.json
(metrics, thresholds from acceptance.json, verdict) and figures/. --video records the task's demonstration run to media/
(wrap the call in flock /tmp/go2_render.lock)."""
import importlib.util
import json
import math
import os
import pathlib
import signal
import subprocess
import sys
import threading
import time

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
S04 = ROOT / 'tasks/s04_basic-locomotion'
sys.path[:0] = [str(HERE), str(HERE / 'worlds'), str(ROOT / 'modules'), str(S04), str(ROOT / 'projects/p04_go-to-pose')]

import numpy as np  # noqa: E402
import fix_11_10 as FIX  # noqa: E402  (11.10: clearance band, diagnostics)
import rclpy  # noqa: E402
import rclpy.duration  # noqa: E402
import rclpy.time  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from geometry_msgs.msg import Pose, Twist  # noqa: E402
from gazebo_msgs.msg import LinkStates  # noqa: E402
from gazebo_msgs.srv import DeleteEntity, SetEntityState, SpawnEntity  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, PointCloud2  # noqa: E402
from sensor_msgs_py import point_cloud2  # noqa: E402
import tf2_ros  # noqa: E402
from tf2_sensor_msgs import do_transform_cloud  # noqa: E402

import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import gait as s04gait  # noqa: E402  (stage 4: foot centre from the calf link pose)
import polar  # noqa: E402            (project 4: polar go-to-pose controller)
import s11_worlds as W  # noqa: E402
import terrain as T  # noqa: E402

ACC = json.loads((HERE / 'acceptance.json').read_text())
LIMIT = ACC['limit_m']                             # m, decision limit, frozen in acceptance.json (checked by 11.02)
SIGMA = ACC['sigma_m']                             # m, depth height error in every decision, frozen in acceptance.json (11.01)
FIG, RES, LOGS, MEDIA = HERE / 'figures', HERE / 'results', HERE / 'logs', HERE / 'media'
A = (-4.5, -3.5)                                   # marker A, world frame (make_arena.A)
GAITS = {'default': S04 / 'params/gait.yaml', 'raised': S04 / 'params/gait_swing008.yaml'}   # swing_height 0.04 / 0.08 m
WORLD = HERE / 'worlds/s11_arena.world'
PY = '/usr/bin/python3'
RELIABLE = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
STEP_W, STEP_L = 1.4, 1.6                          # m, width (along the edge) and length of a spawned step
BODY = (0.45, 0.22)                                # m, half length and half width of the box around base_footprint whose lidar returns are the robot's own
NAMES = ('step', 'bar', 'patch', 'slab_high', 'slab_low', 'block')   # every model this stage spawns
TASKS = {}
VIDEO = False                                      # --video


def task(tid, gait='raised'):
    def wrap(f):
        TASKS[tid] = (f, gait)
        return f
    return wrap


# ---- ROS side -----------------------------------------------------------------------------------------------------------------
class Bot(Node):
    """Latest ground truth, link states, depth image and lidar cloud; /cmd_vel; spawn, delete and set-state clients. Spun in a
    thread (stage 4 found that spin_once in the control loop delivered link states up to 1 s late)."""

    def __init__(self):
        super().__init__('s11_bot', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.gt, self.links, self.depth, self.cloud, self.K, self.t_wall = [], None, [], None, None, 0.0
        self.lock = threading.Lock()
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom_gt', self.on_gt, qos_profile_sensor_data)
        self.create_subscription(LinkStates, '/gazebo/link_states', self.on_links, 10)
        self.create_subscription(Image, 'camera/depth/image_raw', self.on_depth, RELIABLE)
        self.create_subscription(PointCloud2, 'lidar/points', lambda m: setattr(self, 'cloud', m), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, 'camera/depth/camera_info', self.on_info, RELIABLE)
        self.tf = tf2_ros.Buffer(cache_time=rclpy.duration.Duration(seconds=30))
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.spawn_c = self.create_client(SpawnEntity, '/spawn_entity')
        self.delete_c = self.create_client(DeleteEntity, '/delete_entity')
        self.state_c = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.spawned = []

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_gt(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        r, pi, y = rpy(q.x, q.y, q.z, q.w)
        if self.gt and stamp(m) < self.gt[-1][0] - 1.0:      # simulator restarted: its clock went back, drop the old TF
            self.tf.clear()
        self.t_wall = time.time()
        with self.lock:
            self.gt.append((stamp(m), p.x + A[0], p.y + A[1], p.z, r, pi, y))
            if len(self.gt) > 20000:
                del self.gt[:10000]

    def on_links(self, m):
        self.links = m

    def on_depth(self, m):
        with self.lock:
            self.depth = (self.depth + [m])[-3:]

    def on_info(self, m):
        self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

    # -- waiting and commanding, in simulated time
    def sleep(self, dt):
        t0, w0 = self.now(), time.time()
        while self.now() - t0 < dt:
            if time.time() - w0 > 30.0 + 5 * dt:          # the clock stopped: simulator gone or this node shut down
                raise RuntimeError('simulated clock does not advance')
            time.sleep(0.005)

    def send(self, vx=0.0, wz=0.0):
        t = Twist()
        t.linear.x, t.angular.z = float(vx), float(wz)
        self.pub.publish(t)

    def stand(self, dur):
        t0 = self.now()
        while self.now() - t0 < dur:
            self.send(0.0, 0.0)
            self.sleep(0.05)

    def pose_gt(self):
        """Latest ground-truth row: t, x, y, z, roll, pitch, yaw (world)."""
        t_end = time.time() + 10
        while not self.gt and time.time() < t_end:
            time.sleep(0.01)
        with self.lock:
            return self.gt[-1]

    def gt_since(self, t0):
        with self.lock:
            return np.array([g for g in self.gt if g[0] >= t0])

    def odom(self, t=None, timeout=2.0):
        """Planar pose (x, y, yaw) of base_footprint in odom (the robot's estimate), at time t (latest if None)."""
        tt = rclpy.time.Time() if t is None else rclpy.time.Time(seconds=t)
        tr = self.tf.lookup_transform('odom', 'base_footprint', tt, rclpy.duration.Duration(seconds=timeout))
        q = tr.transform.rotation
        return tr.transform.translation.x, tr.transform.translation.y, rpy(q.x, q.y, q.z, q.w)[2]

    def feet(self):
        """World foot centres (4, 3) in stage 4 order lf, rf, lh, rh, from the calf link poses."""
        m = self.links
        out = []
        for f in s04gait.FEET:
            p = m.pose[m.name.index(f'go2::{f}_lower_leg_link')]
            out.append(s04gait.foot_from_calf(p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y,
                                              p.orientation.z, p.orientation.w))
        return np.array(out)

    def call(self, client, req, timeout=30.0):
        client.wait_for_service(timeout_sec=timeout)
        fut = client.call_async(req)
        t_end = time.time() + timeout
        while not fut.done() and time.time() < t_end:
            time.sleep(0.01)
        return fut.result()

    # -- world edits
    def spawn(self, name, sdf, x, y, yaw=0.0):
        self.delete(name)
        r = SpawnEntity.Request()
        r.name, r.xml, r.initial_pose = name, sdf, Pose()
        r.initial_pose.position.x, r.initial_pose.position.y = float(x), float(y)
        r.initial_pose.orientation.z, r.initial_pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        res = self.call(self.spawn_c, r)
        if not (res and res.success):
            raise RuntimeError(f'spawn {name} failed: {res.status_message if res else "no answer"}')
        self.spawned.append(name)

    def delete(self, name):
        r = DeleteEntity.Request()
        r.name = name
        self.call(self.delete_c, r)                 # also when this process did not spawn it (left by an interrupted run)
        if name in self.spawned:
            self.spawned.remove(name)

    def clear_world(self):
        for name in set(self.spawned) | set(NAMES):
            self.delete(name)

    def teleport(self, x, y, yaw=0.0, z=0.30):
        r = SetEntityState.Request()
        r.state.name, r.state.reference_frame = 'go2', 'world'
        r.state.pose.position.x, r.state.pose.position.y, r.state.pose.position.z = float(x), float(y), float(z)
        r.state.pose.orientation.z, r.state.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        if not self.call(self.state_c, r).success:
            raise RuntimeError('set_entity_state failed')


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def rpy(x, y, z, w):
    return (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


# ---- stack ------------------------------------------------------------------------------------------------------------------------
STACK = dict(gait=None, est=None, z_floor=None)


def z_floor(n):
    """Floor height in base_footprint, measured once per process on flat ground at A (terrain.calibrate_floor)."""
    if STACK['z_floor'] is None:
        home(n, est=False)
        zs = [T.calibrate_floor(sense(n, lidar=False)['P'])[0] for _ in range(3)]
        STACK['z_floor'] = float(np.median(zs))
        print(f'floor in base_footprint at z = {STACK["z_floor"] * 1000:.1f} mm (3 measurements {[round(z * 1000, 1) for z in zs]})', flush=True)
    return STACK['z_floor']


def sh_ok(cmd):
    return subprocess.run(cmd, shell=True, cwd=ROOT, capture_output=True, text=True).returncode == 0


def wait_for(check, seconds, what):
    t_end = time.time() + seconds
    while time.time() < t_end:
        if check():
            return
        time.sleep(1)
    sys.exit(f'TIMEOUT waiting for {what} (see {LOGS})')


def start_est(n):
    """Start estimation.launch.py as this script's own process group (stopped with stop_est, never by name)."""
    stop_est()
    p = subprocess.Popen(['ros2', 'launch', 'go2_nav_sim', 'estimation.launch.py'], cwd=ROOT, start_new_session=True,
                         stdout=open(LOGS / 'est.log', 'w'), stderr=subprocess.STDOUT)
    (LOGS / 'est.pgid').write_text(str(p.pid))
    STACK['est'] = p.pid
    n.tf.clear()
    wait_for(lambda: tf_ok(n), 90, 'odom -> base_footprint')


def stop_est():
    f = LOGS / 'est.pgid'
    if f.exists():
        pgid = int(f.read_text())
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                break
            time.sleep(3)
        f.unlink()


def tf_ok(n):
    try:
        n.odom(timeout=0.5)
        return True
    except Exception:
        return False


def stack(n, gait):
    """Make sure the simulator runs with this gait and the estimation is up; restart what is missing or different."""
    cur = (LOGS / 'stack.txt').read_text().strip() if (LOGS / 'stack.txt').exists() else None
    time.sleep(1.0)
    alive = time.time() - n.t_wall < 2.0                 # ground truth arrived within the last 2 s: the simulator runs
    if cur == gait and alive:
        if not tf_ok(n):
            start_est(n)
        return
    print(f'starting the simulator ({gait} gait) and estimation, logs in {LOGS}', flush=True)
    stop_est()
    subprocess.run(['bash', 'scripts/stop.sh'], cwd=ROOT)
    port = os.environ.get('GAZEBO_MASTER_URI', 'http://localhost:11345').rsplit(':', 1)[1]
    wait_for(lambda: not sh_ok(f'ss -ltn | grep -q ":{port} "'), 60, 'the Gazebo port to be free')
    LOGS.mkdir(exist_ok=True)
    subprocess.Popen(['ros2', 'launch', str(HERE / 'launch/sim_s11.launch.py'), f'gait:={GAITS[gait]}', f'world:={WORLD}'],
                     cwd=ROOT, stdout=open(LOGS / 'sim.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    with n.lock:
        n.gt.clear()
    n.spawned.clear()
    STACK['z_floor'] = None
    wait_for(lambda: n.tf.clear() or (bool(n.gt) and n.links is not None), 300, '/odom_gt and link states')   # TF from the old clock goes
    want = '0.08' if gait == 'raised' else '0.04'
    wait_for(lambda: sh_ok(f'ros2 param get /quadruped_controller_node gait.swing_height | grep -q {want}'), 90, 'CHAMP params')
    n.stand(4.0)
    start_est(n)
    (LOGS / 'stack.txt').write_text(gait)


def home(n, x=A[0], y=A[1], yaw=0.0, z=0.30, est=True, settle=3.0):
    """Remove spawned models, put the robot on (x, y, yaw), let it settle; restart the estimation (the lidar odometry would
    try to register the jump) when est is True."""
    n.clear_world()
    n.send(0.0, 0.0)
    n.teleport(x, y, yaw, z)
    n.stand(settle)
    if est:
        start_est(n)
        n.stand(1.0)


def spawn_step(n, h, edge_xy, psi, length=STEP_L, width=STEP_W, name='step', material='Wood'):
    """A box step of height h whose near face passes through edge_xy with outward normal yaw psi (world). Returns the
    geometry tuple (cx, cy, sx, sy, h, psi) used by terrain.true_edge."""
    cx, cy = edge_xy[0] + length / 2 * math.cos(psi), edge_xy[1] + length / 2 * math.sin(psi)
    n.spawn(name, W.box_sdf(name, length, width, h, material), cx, cy, psi)
    return (cx, cy, length, width, h, psi)


# ---- sensing ------------------------------------------------------------------------------------------------------------------
def sense(n, n_depth=3, lidar=True):
    """Median of the next n_depth depth images and one lidar cloud, as points in F (base_footprint at the image time), with
    the odom pose of F and the ground-truth row at that time. Returns dict(P, L, D, pose_odom, gt, t)."""
    with n.lock:
        n.depth = []
    t_end = time.time() + 30
    while len(n.depth) < n_depth and time.time() < t_end:
        time.sleep(0.02)
    with n.lock:
        ms = list(n.depth)
    if len(ms) < n_depth or n.K is None:
        raise RuntimeError('no depth images')
    m = ms[-1]
    t = stamp(m)
    D = np.nanmedian(np.stack([np.frombuffer(x.data, np.float32).reshape(x.height, x.step // 4)[:, :x.width].astype(float)
                               for x in ms]), axis=0)
    tr = n.tf.lookup_transform('base_footprint', m.header.frame_id, rclpy.time.Time(seconds=t), rclpy.duration.Duration(seconds=3))
    q, p = tr.transform.rotation, tr.transform.translation
    qt = ((q.x, q.y, q.z, q.w), (p.x, p.y, p.z))
    P = T.depth_to_F(D, n.K, *qt)
    out = dict(P=P, D=D, qt=qt, t=t, pose_odom=n.odom(t), gt=gt_at(n, t))
    if lidar:
        c = n.cloud
        tl = stamp(c)
        trl = n.tf.lookup_transform('base_footprint', c.header.frame_id, rclpy.time.Time(seconds=tl), rclpy.duration.Duration(seconds=3))
        L = point_cloud2.read_points_numpy(do_transform_cloud(c, trl), field_names=('x', 'y', 'z'), skip_nans=True).astype(float)
        L = L[~((np.abs(L[:, 0]) < BODY[0]) & (np.abs(L[:, 1]) < BODY[1]))]            # the robot's own legs and trunk
        out.update(L=L, t_lidar=tl, pose_odom_lidar=n.odom(tl), gt_lidar=gt_at(n, tl))
    return out


def gt_at(n, t):
    with n.lock:
        G = np.array(n.gt[-400:])
    k = int(np.argmin(np.abs(G[:, 0] - t)))
    return G[k]


def odom_to_world(n):
    """Rigid planar transform odom -> world from the current odom and ground-truth poses (used only to place scoring
    geometry and goals given in the world into odom, never to correct the estimate during a run)."""
    ox, oy, oyaw = n.odom()
    g = n.pose_gt()
    dyaw = g[6] - oyaw
    c, s = math.cos(dyaw), math.sin(dyaw)
    tx, ty = g[1] - (c * ox - s * oy), g[2] - (s * ox + c * oy)
    return (tx, ty, dyaw)


def apply2(Tr, x, y):
    tx, ty, a = Tr
    return tx + math.cos(a) * x - math.sin(a) * y, ty + math.sin(a) * x + math.cos(a) * y


def inv2(Tr):
    tx, ty, a = Tr
    c, s = math.cos(a), math.sin(a)
    return (-(c * tx + s * ty), -(-s * tx + c * ty), -a)


# ---- motion -------------------------------------------------------------------------------------------------------------------
W_MAX, K_YAW = 0.5, 1.5


def walk_heading(n, vx, yaw_ref, until, source='odom', t_max=30.0, dt=0.05, trace=None):
    """Walk at vx holding heading yaw_ref (wz = K_YAW * error, clipped) on /odom (or 'gt' for the blind gait tests) until
    until(pose) is True or t_max simulated seconds pass. Returns True if until() fired."""
    t0 = n.now()
    while n.now() - t0 < t_max:
        p = n.odom() if source == 'odom' else (lambda g: (g[1], g[2], g[6]))(n.pose_gt())
        if trace is not None:
            g = n.pose_gt()
            trace.append((n.now(), *p, g[1], g[2], g[6]))     # t, odom x, y, yaw, ground truth x, y, yaw (scoring only)
        if until(p):
            n.send(0.0, 0.0)
            return True
        e = T.wrap(yaw_ref - p[2])
        n.send(vx, max(-W_MAX, min(W_MAX, K_YAW * e)))
        n.sleep(dt)
    n.send(0.0, 0.0)
    return False


def turn_to(n, yaw_ref, tol=math.radians(1.5), t_max=20.0):
    """Turn on the spot on /odom until the heading is within tol (w at least 0.1 rad/s: CHAMP barely turns slower)."""
    t0 = n.now()
    while n.now() - t0 < t_max:
        e = T.wrap(yaw_ref - n.odom()[2])
        if abs(e) < tol:
            break
        n.send(0.0, math.copysign(max(0.1, min(W_MAX, 1.5 * abs(e))), e))
        n.sleep(0.05)
    n.stand(1.0)
    return T.wrap(yaw_ref - n.odom()[2])


def go_to_pose(n, goal, t_max=60.0):
    """Project 4's polar controller on /odom to goal = (x, y, yaw) in odom."""
    ctl = polar.GoToPose(goal, pos_tol=0.05, yaw_tol=math.radians(2.0))
    t0 = n.now()
    while n.now() - t0 < t_max:
        v, w, ph = ctl.step(*n.odom())
        if ph == 'done':
            break
        n.send(v, w)
        n.sleep(0.05)
    n.stand(1.0)
    return ctl.phase


# ---- results ------------------------------------------------------------------------------------------------------------------
def rule_text(rule):
    k, v = next(iter(rule.items()))
    if v == 'limit':
        v = f"{LIMIT} (limit_m, acceptance.json)"
    return {'max': '<=', 'min': '>=', 'equals': '=='}[k] + f' {v}'


def passes(value, rule):
    k, v = next(iter(rule.items()))
    if v == 'limit':
        v = LIMIT
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return False
    return value <= v if k == 'max' else value >= v if k == 'min' else value == v


def jsonable(x):
    if isinstance(x, dict):
        return {str(k): jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple, np.ndarray)):
        return [jsonable(v) for v in x]
    if isinstance(x, (np.floating, float)):
        return None if not math.isfinite(float(x)) else float(x)
    if isinstance(x, np.integer):
        return int(x)
    if isinstance(x, np.bool_):
        return bool(x)
    return x


def save(fig, name):
    p = FIG / f'{name}.png'
    fig.savefig(p, dpi=120, bbox_inches='tight', pad_inches=0.05)
    plt.close(fig)
    return f'figures/{name}.png'


def write_result(tid, metrics, outputs, wall, extra=None):
    acc = ACC[tid]
    checks = {c: dict(value=metrics.get(c), rule=rule_text(r), passed=passes(metrics.get(c), r)) for c, r in acc['checks'].items()}
    ok = all(c['passed'] for c in checks.values())
    res = dict(id=tid, title=acc['title'], status='verified' if ok else 'failed', metrics=metrics,
               acceptance='; '.join(f'{c} {x["rule"]}' for c, x in checks.items()) + f'. Basis: {acc["basis"]}', checks=checks,
               outputs=outputs, command=f'/usr/bin/python3 tasks/s11_perceptive-locomotion/run.py {tid}', wall_s=round(wall, 1),
               load_avg_1min=round(os.getloadavg()[0], 1))
    res.update(extra or {})
    if 'n_runs_passed' in metrics:
        pooled(tid, res, metrics['n_runs_passed'], metrics['n_runs'])
    (RES / f'{tid}.json').write_text(json.dumps(jsonable(res), indent=2) + '\n')
    fmt = lambda v: f'{v:.4g}' if isinstance(v, float) else repr(v)  # noqa: E731
    print(f'{tid} {res["status"]}: ' + ', '.join(f'{c}={fmt(x["value"])}' for c, x in checks.items()), flush=True)
    return res


def pooled(tid, res, passed, runs):
    """A repeated test is judged on every batch on record (curriculum/spec.md: a flaky task is failed, with its pass count).
    results/pooled.json holds the batches per task id since its code last changed; this batch is added to it. verified only
    when every run on record passed. A task without an entry is left alone."""
    f = RES / 'pooled.json'
    P = json.loads(f.read_text()) if f.exists() else {}
    if tid not in P:
        return
    B = P[tid]['batches']
    B.append(dict(passed=passed, runs=runs, source=f'results/{tid}.json of run.py {tid}, {time.strftime("%Y-%m-%d %H:%M")}'))
    f.write_text(json.dumps(P, indent=1) + '\n')
    k, n = sum(b['passed'] for b in B), sum(b['runs'] for b in B)
    res.update(pooled_passed=k, pooled_runs=n, pooled_ci95=T.clopper_pearson(k, n), flaky=0 < k < n,
               status=res['status'] if k == n else 'failed')


def prior(tid, key, default=None):
    """A metric of an earlier task's result file, or default when that task has not been run."""
    f = RES / f'{tid}.json'
    if not f.exists():
        return default
    return json.loads(f.read_text())['metrics'].get(key, default)


# ---- 11.01 detect a step ----------------------------------------------------------------------------------------------------
STEPS_1101 = [(0.03, 12.0, 1.2, 0.0), (0.05, -8.0, 1.2, 0.1), (0.08, 15.0, 1.0, -0.1), (0.12, 0.0, 1.6, 0.0)]   # h, yaw deg, ahead, side
LIDAR_KW = dict(min_top=15, min_face=5, cluster_r=0.8)


def place_step_ahead(n, h, yaw_deg, ahead, side, **kw):
    """Spawn a step whose edge line passes through the point `ahead` m in front and `side` m to the left of the robot."""
    g = n.pose_gt()
    c, s = math.cos(g[6]), math.sin(g[6])
    p = (g[1] + c * ahead - s * side, g[2] + s * ahead + c * side)
    return spawn_step(n, h, p, g[6] + math.radians(yaw_deg), **kw)


def detect_errors(r, step, g):
    off, yw = T.true_edge(step, (g[1], g[2], g[6]))
    if not r['detected']:
        return dict(detected=False)
    return dict(detected=True, height=r['height'], height_err=r['height'] - step[4], offset=r['offset'], offset_err=r['offset'] - off,
                yaw_err_deg=math.degrees(T.wrap(r['yaw'] - yw)), edge_src=r['edge_src'], n_top=r['n_top'], n_face=r['n_face'],
                true_offset=off, true_yaw_deg=math.degrees(yw), sigma_h=r['sigma_h'], rms_line_m=r['rms_line'])


@task('11.01')
def t1101(n, figure=True):
    trials, keep = [], None
    zf = z_floor(n)
    for h, yd, ahead, side in STEPS_1101:
        home(n, est=False)
        step = place_step_ahead(n, h, yd, ahead, side)
        n.stand(1.0)
        s = sense(n)
        rd, rl = T.detect_step(s['P'], z_floor=zf), T.detect_step(s['L'], z_floor=zf, **LIDAR_KW)
        e = dict(h=h, yaw_deg=yd, ahead=ahead, side=side, depth=detect_errors(rd, step, s['gt']),
                 lidar=detect_errors(rl, step, s['gt_lidar']))
        trials.append(e)
        print(f"  h {h:.3f}: depth {e['depth']}\n           lidar {e['lidar']}", flush=True)
        if h == 0.08:
            keep = (s, rd, rl, step)
    home(n, est=False)
    dd = [t['depth'] for t in trials]
    ll = [t['lidar'] for t in trials if t['lidar']['detected']]
    mx = lambda L, k: max(abs(x[k]) for x in L) if L else float('nan')  # noqa: E731
    met = dict(trials=trials, depth_detect_rate=sum(x['detected'] for x in dd) / len(dd),
               depth_max_height_err_m=mx([x for x in dd if x['detected']], 'height_err'),
               depth_max_offset_err_m=mx([x for x in dd if x['detected']], 'offset_err'),
               depth_max_yaw_err_deg=mx([x for x in dd if x['detected']], 'yaw_err_deg'),
               lidar_detect_rate=len(ll) / len(trials), lidar_max_height_err_m=mx(ll, 'height_err'),
               lidar_max_offset_err_m=mx(ll, 'offset_err'), lidar_max_yaw_err_deg=mx(ll, 'yaw_err_deg'), z_floor_m=zf,
               sigma_frozen_m=SIGMA)
    met['within_frozen_sigma'] = bool(met['depth_max_height_err_m'] <= SIGMA)   # reported: the margin later decisions assume
    return met, [fig1101(*keep)] if figure else []


@task('11.01-repeat')
def t1101r(n, runs=5):
    """The 11.01 detection repeated (same four steps, no figure, results/11.01.json untouched): how much the depth and lidar
    errors move from run to run. Three repeats before 2026-11-29: results/11.01-repeat_v1.json."""
    keys = ('depth_max_height_err_m', 'depth_max_offset_err_m', 'depth_max_yaw_err_deg', 'lidar_max_height_err_m',
            'lidar_max_offset_err_m', 'lidar_max_yaw_err_deg')
    rows = []
    for k in range(runs):
        met, _ = t1101(n, figure=False)
        rows.append({**{c: met[c] for c in keys}, 'depth_height_err_by_step_m': {f"{t['h'] * 100:.0f}cm": t['depth'].get('height_err') for t in met['trials']}})
        print(f'  run {k + 1}: ' + ', '.join(f'{c} {met[c]:.4g}' for c in keys), flush=True)
    return dict(runs=rows, spread={c: [min(r[c] for r in rows), max(r[c] for r in rows)] for c in keys}), []


def fig1101(s, rd, rl, step):
    fig, (a0, a1) = plt.subplots(1, 2, figsize=(10.5, 3.6), gridspec_kw=dict(width_ratios=[1.25, 1]))
    D = s['D']
    a0.imshow(D, cmap='Greys_r', vmin=0.3, vmax=4.5)
    ok = np.isfinite(D) & (D > 0) & (D <= 4.0)
    P = s['P']
    roi = (P[:, 0] > 0.25) & (P[:, 0] < 3.0) & (P[:, 1] > -1.2) & (P[:, 1] < 1.2)
    lab = np.zeros(len(P), int)
    sub = np.zeros(roi.sum(), int)
    sub[rd['top_mask']] = 2
    sub[rd['face_mask']] = 1
    lab[roi] = sub
    M = np.zeros(D.shape, int)
    M[ok] = lab
    ov = np.zeros(D.shape + (4,))
    ov[M == 2] = (0.79, 0.52, 0.06, 0.55)
    ov[M == 1] = (0.04, 0.45, 0.66, 0.7)
    a0.imshow(ov)
    a0.set_xticks([]); a0.set_yticks([]); a0.grid(False)
    a0.set_title(f'depth image: top (amber), riser (blue); h = {rd["height"] * 100:.1f} cm, true {step[4] * 100:.0f} cm')
    Q = rd['points']
    a1.scatter(Q[::7, 1], Q[::7, 0], s=0.3, color=fs.C['grid'], rasterized=True)
    a1.scatter(Q[rd['top_mask'], 1][::7], Q[rd['top_mask'], 0][::7], s=0.4, color=fs.C['plan'], rasterized=True, label='depth: top')
    L = rl.get('points')
    if L is not None:
        a1.scatter(L[:, 1], L[:, 0], s=2, color=fs.C['est2'], label='lidar points')
    g = s['gt']
    off, yw = T.true_edge(step, (g[1], g[2], g[6]))
    t = np.linspace(-0.9, 0.9, 2)
    for o, y, col, lab_, ls in ((off, yw, fs.C['gt'], 'true edge', '--'), (rd['offset'], rd['yaw'], fs.C['est'], 'depth edge', '-'),
                                (rl.get('offset'), rl.get('yaw'), fs.C['est2'], 'lidar edge', ':')):
        if o is None:
            continue
        nn = np.array([math.cos(y), math.sin(y)])
        pts = o * nn + np.outer(t, [-nn[1], nn[0]])
        a1.plot(pts[:, 1], pts[:, 0], ls, color=col, lw=1.4, label=lab_)
    a1.plot(0, 0, 'o', color=fs.C['ink'])
    xmin = float(Q[:, 0].min())
    a1.axhspan(-0.1, xmin, color=fs.C['fill'], zorder=0)
    a1.text(0.0, xmin / 2, f'depth camera blind\n(nearest point {xmin:.2f} m)', ha='center', va='center', fontsize=7.5, color=fs.C['muted'])
    a1.set_xlim(1.2, -1.2); a1.set_ylim(-0.1, 3.0); a1.set_aspect('equal')
    a1.set_xlabel('y in base_footprint [m] (left is left)'); a1.set_ylabel('x [m]')
    a1.legend(fontsize=7, loc='upper right', markerscale=6)
    a1.set_title('top view: points and fitted edge lines')
    return save(fig, '11.01_step_detect')


# ---- 11.02 traversable or not -----------------------------------------------------------------------------------------------
def ascent_trial(n, h, ahead=0.6, past=0.55, vx=0.2, yaw_deg=0.0):
    """Blind: from A, a step of height h whose edge is `ahead` m in front; walk with the heading held on ground truth until
    the base is `past` m beyond the edge (or 25 s); stand 1.5 s. Returns dict(success, reason, ...)."""
    home(n, est=False)
    g0 = n.pose_gt()
    g0_feet_z = float(np.median(n.feet()[:, 2]))          # foot centre height standing on the floor (not exactly the radius)
    step = place_step_ahead(n, h, yaw_deg, ahead, 0.0)
    n.stand(0.5)
    t0 = n.now()
    off0, yw = T.true_edge(step, (g0[1], g0[2], g0[6]))
    ex, ey = g0[1] + off0 * math.cos(g0[6] + yw), g0[2] + off0 * math.sin(g0[6] + yw)
    nrm = np.array([math.cos(step[5]), math.sin(step[5])])
    past_of = lambda p: (np.array(p[:2]) - [ex, ey]) @ nrm  # noqa: E731   signed distance of a point past the edge
    got = walk_heading(n, vx, step[5], lambda p: past_of(p) >= past, source='gt', t_max=25.0)
    n.stand(1.5)
    G = n.gt_since(t0)
    F = n.feet()
    tail = G[G[:, 0] >= G[-1, 0] - 1.0]
    feet_past = [float(past_of(f)) for f in F]
    on_top = all(f[2] - g0_feet_z > h / 2 for f in F) and all(d > T.FOOT_R for d in feet_past)
    tilt_end = float(np.degrees(np.abs(tail[:, 4:6]).max()))
    tilt_max = float(np.degrees(np.abs(G[:, 4:6]).max()))
    fell = tilt_max > 30.0
    ok = got and on_top and tilt_end < 5.0 and not fell
    reason = 'ok' if ok else 'fell' if fell else 'stuck at the edge' if not got else 'not all feet on top' if not on_top else 'tilted'
    return dict(h=h, success=ok, reason=reason, reached=got, feet_z=F[:, 2].tolist(), feet_z_floor=g0_feet_z, feet_past_edge=feet_past,
                base_past_edge=float(past_of(G[-1, 1:3])), tilt_end_deg=tilt_end, tilt_max_deg=tilt_max,
                z_gain=float(tail[:, 3].mean() - G[:5, 3].mean()), lateral_m=float(G[-1, 2] - G[0, 2]), t=G[:, 0] - t0,
                z=G[:, 3], pitch=np.degrees(G[:, 5]), x_past=[float(past_of(r[1:3])) for r in G])


def sweep(n, heights, trials=10, min_success=9):
    """Blind ascent sweep: `trials` walks per height; stop after the first height with no success (acceptance.json 11.02)."""
    rows = []
    for h in heights:
        res = [ascent_trial(n, h) for _ in range(trials)]
        k = sum(r['success'] for r in res)
        lo, hi = T.clopper_pearson(k, trials)
        print(f"  h {h:.3f}: {k}/{trials} ({', '.join(r['reason'] for r in res if not r['success']) or 'all ok'}); 95 % interval "
              f"{lo:.2f} to {hi:.2f}", flush=True)
        rows.append(dict(h=h, n_success=k, n=trials, rate=k / trials, ci95=[lo, hi],
                         trials=[{k_: v for k_, v in r.items() if k_ not in ('t', 'z', 'pitch', 'x_past')} for r in res]))
        rows[-1]['_traces'] = res
        if k == 0:
            break
    lim = T.rate_limit([(r['h'], r['n_success']) for r in rows], min_success)
    failed_at = next((r['h'] for r in rows if r['n_success'] < min_success), None)
    return rows, lim, failed_at


DEC_TRIALS, DEC_MIN = 10, 9   # 11.02 decision test: blind walks per test step, successes that make it climbable (the sweep's 9 of 10)


@task('11.02', gait='default')
def t1102(n):
    out = {}
    heights = [round(0.02 + 0.01 * k, 3) for k in range(7)]          # 2 to 8 cm
    for gait in ('default', 'raised'):
        stack(n, gait)
        rows, lim, fail = sweep(n, heights)
        out[gait] = dict(rows=rows, limit=lim, failed_at=fail)
        print(f'{gait} gait: limit {lim}, first failing height {fail}', flush=True)
    lim = LIMIT                                           # the decision uses the frozen limit; the sweep checks it
    sigma = SIGMA
    dec = []
    for h in (0.02, 0.025, 0.045, 0.065):                   # 2 cm: below h_lim - 2 sigma = 2.32 cm, a traversable decision (changes)
        home(n, est=False)
        step = place_step_ahead(n, h, 0.0, 1.2, 0.0)
        n.stand(1.0)
        r = T.detect_step(sense(n, lidar=False)['P'], z_floor=z_floor(n))
        d = T.classify(r['height'], sigma, lim) if r['detected'] else 'not detected'
        tr = [ascent_trial(n, h) for _ in range(DEC_TRIALS)]       # the outcome is a rate, as in the sweep (changes)
        k = sum(t['success'] for t in tr)
        climbable = k >= DEC_MIN
        dec.append(dict(h=h, h_detected=r['height'], decision=d, n_success=k, n=DEC_TRIALS, ci95=T.clopper_pearson(k, DEC_TRIALS),
                        climbable=climbable, outcomes=[t['reason'] for t in tr], agree=(d == 'traversable') == climbable,
                        unsafe=d == 'traversable' and not climbable))
        print(f'  test h {h:.3f}: detected {r["height"]:.4f}, {d}; blind ascent {k}/{DEC_TRIALS}', flush=True)
    home(n, est=False)
    s05 = ROOT / 'tasks/s05_terrain/results/5.08.json'
    s05_lim = json.loads(s05.read_text()) if s05.exists() else None
    up_to = [r['rate'] for r in out['raised']['rows'] if r['h'] <= LIMIT + 1e-9]
    met = dict(limit_m=LIMIT, limit_default_m=out['default']['limit'], failed_default_m=out['default']['failed_at'],
               limit_raised_m=out['raised']['limit'], failed_raised_m=out['raised']['failed_at'],
               rate_at_limit=min(up_to) if up_to else 0.0,
               rates={g: {f"{r['h'] * 100:.0f}cm": dict(n_success=r['n_success'], n=r['n'], ci95=r['ci95']) for r in out[g]['rows']} for g in out},
               limit_found=out['raised']['failed_at'] is not None, sigma_used_m=sigma, decisions=dec,
               n_unsafe=sum(d['unsafe'] for d in dec), n_agree=sum(d['agree'] for d in dec),
               n_traversable=sum(d['decision'] == 'traversable' for d in dec),
               s05_limit_m=(s05_lim['measured'].get('max_successful_height_m') if s05_lim else None),
               s05_status=(s05_lim.get('status') if s05_lim else 'no results/5.08.json: the MuJoCo limit is unknown'),
               sweep={g: [{k: v for k, v in r.items() if k != '_traces'} for r in out[g]['rows']] for g in out})
    return met, [fig1102(out, dec)]


def fig1102(out, dec):
    fig, (a0, a1) = plt.subplots(1, 2, figsize=(10.5, 3.4))
    for k, (g, col) in enumerate((('default', fs.C['gt']), ('raised', fs.C['est']))):
        R = out[g]['rows']
        h = np.array([r['h'] for r in R]) * 100 + (k - 0.5) * 0.12
        p = np.array([r['rate'] for r in R])
        ci = np.array([r['ci95'] for r in R])
        a0.errorbar(h, p, yerr=[p - ci[:, 0], ci[:, 1] - p], fmt='o-', color=col, capsize=3, lw=1.2, ms=4,
                    label=f'swing_height {"0.04" if g == "default" else "0.08"} m')
    a0.axhline(0.9, color=fs.C['muted'], lw=0.8, ls=':')
    for d in dec:
        a0.plot(d['h'] * 100, d['n_success'] / d['n'], 'D', ms=6, mfc='none', color=fs.C['good'] if d['decision'] == 'traversable' else fs.C['bad'])
    a0.plot([], [], 'D', mfc='none', color=fs.C['muted'], label='decision steps (green: traversable)')
    a0.axvline(LIMIT * 100, color=fs.C['plan'], ls='--', lw=1, label=f'decision limit {LIMIT * 100:.0f} cm (frozen)')
    a0.set_xlabel('step height [cm]'); a0.set_ylabel('success rate, 10 trials (95 % interval)'); a0.set_ylim(-0.05, 1.05)
    a0.legend(fontsize=7.5, loc='lower left'); a0.set_title('blind ascent sweep')
    rows = out['raised']['rows']
    ok = next((t for r in rows for t in r['_traces'] if t['success'] and r['h'] >= LIMIT - 1e-9), None)
    bad = next((t for r in rows for t in r['_traces'] if not t['success']), None)
    for r, col, lab in ((ok, fs.C['good'], 'success'), (bad, fs.C['bad'], 'failure')):
        if r is None:
            continue
        a1.plot(r['x_past'], (r['z'] - r['z'][0]) * 100, color=col, lw=1.2, label=f'{lab}: h {r["h"] * 100:.0f} cm ({r["reason"]})')
    a1.axvline(0, color=fs.C['muted'], lw=0.8)
    a1.set_xlabel('base distance past the edge [m]'); a1.set_ylabel('base height change [cm]')
    a1.legend(fontsize=7.5); a1.set_title('raised gait: a success and the first failure')
    return save(fig, '11.02_ascent_limit')


# ---- 11.03 foothold estimate ------------------------------------------------------------------------------------------------
def world_points(P, gt_row, zf):
    """Points of F -> world with the planar pose of a ground-truth row, heights above the fitted floor (terrain.level).
    Returns (points, tilt of F removed, deg)."""
    Q, tilt = T.level(P, zf)
    return T.to_world(Q, (gt_row[1], gt_row[2], gt_row[6])), tilt


def box_edge_dist(box, xy):
    """Distance of points inside a box (cx, cy, sx, sy, h, psi) to its nearest side (negative outside)."""
    cx, cy, sx, sy, _, psi = box
    c, s = math.cos(psi), math.sin(psi)
    u = (xy[:, 0] - cx) * c + (xy[:, 1] - cy) * s
    v = -(xy[:, 0] - cx) * s + (xy[:, 1] - cy) * c
    return np.minimum(sx / 2 - np.abs(u), sy / 2 - np.abs(v))


@task('11.03')
def t1103(n):
    zf = z_floor(n)
    home(n, est=False)
    h = 0.05
    step = place_step_ahead(n, h, 10.0, 1.1, 0.0)
    n.stand(1.0)
    s = sense(n, lidar=False)
    Pw, tilt = world_points(s['P'], s['gt'], zf)
    g = s['gt']
    res = 0.02
    xr, yr = (g[1] + 0.6, g[1] + 3.2), (g[2] - 1.1, g[2] + 1.1)
    Hm = T.HeightMap(res, xr, yr)
    Hm.add(Pw)
    H0 = Hm.H(min_count=3)
    H = T.fill_holes(H0)
    cost, valid, feat = T.foothold_region(H, res, Hm.origin)
    C = pl_centres(Hm)
    on_top_est = valid & (H > h / 2)
    de = box_edge_dist(step, C.reshape(-1, 2)).reshape(H.shape)
    inside = T.inside_box(step, C.reshape(-1, 2)).reshape(H.shape)
    near_n = np.array([math.cos(step[5]), math.sin(step[5])])
    near_p = np.array(step[:2]) - step[2] / 2 * near_n
    d_near = (C.reshape(-1, 2) - near_p) @ near_n
    d_near = d_near.reshape(H.shape)
    seen = np.isfinite(H0)
    prec = float((on_top_est & inside & (de >= T.FOOT_R)).sum() / max(on_top_est.sum(), 1))
    true_valid = inside & (de >= 0.03) & seen
    recall = float((on_top_est & true_valid).sum() / max(true_valid.sum(), 1))
    Ht = T.boxes_height([step], C.reshape(-1, 2)).reshape(H.shape)
    _, valid_t, _ = T.foothold_region(Ht, res, Hm.origin)
    met = dict(h=h, h_detected=float(np.nanmedian(H[on_top_est])) if on_top_est.any() else None, res_m=res,
               n_valid_top=int(on_top_est.sum()), n_true_valid_seen=int(true_valid.sum()),
               foothold_precision=prec, foothold_recall=recall,
               min_valid_edge_margin_m=float(d_near[on_top_est].min()) if on_top_est.any() else None,
               min_valid_side_margin_m=float(de[on_top_est].min()) if on_top_est.any() else None,
               n_valid_top_true_grid=int((valid_t & (Ht > h / 2)).sum()),
               top_area_valid_m2=float(on_top_est.sum() * res * res), top_area_seen_m2=float((inside & seen).sum() * res * res),
               n_filled=int((np.isfinite(H) & ~seen).sum()), n_seen=int(seen.sum()), floor_tilt_removed_deg=tilt,
               top_height_p5_p95_m=[float(np.nanpercentile(H[on_top_est], 5)), float(np.nanpercentile(H[on_top_est], 95))] if on_top_est.any() else None)
    home(n, est=False)
    return met, [fig1103(H, on_top_est, valid, Hm, step, g, h)]


def pl_centres(Hm):
    I, J = np.meshgrid(np.arange(Hm.nx), np.arange(Hm.ny), indexing='ij')
    return Hm.centre(np.c_[I.ravel(), J.ravel()]).reshape(Hm.nx, Hm.ny, 2)


def box_outline(box):
    cx, cy, sx, sy, _, psi = box
    c, s = math.cos(psi), math.sin(psi)
    u = np.array([-1, 1, 1, -1, -1]) * sx / 2
    v = np.array([-1, -1, 1, 1, -1]) * sy / 2
    return cx + c * u - s * v, cy + s * u + c * v


def fig1103(H, on_top, valid, Hm, step, g, h):
    fig, (a0, a1) = plt.subplots(1, 2, figsize=(10.5, 3.8))
    ext = (Hm.xr[0], Hm.xr[1], Hm.yr[0], Hm.yr[1])
    im = a0.imshow(H.T * 100, origin='lower', extent=ext, cmap='Greys', vmin=-1, vmax=h * 100 + 2, interpolation='nearest')
    fig.colorbar(im, ax=a0, shrink=0.8, label='mean height [cm]')
    a0.set_title('2 cm height grid, holes filled (white: unknown)')
    L = np.zeros(H.shape + (4,))
    L[np.isfinite(H) & ~valid] = (0.72, 0.21, 0.18, 0.55)
    L[valid & (H < h / 2)] = (0.04, 0.45, 0.66, 0.35)
    L[on_top] = (0.11, 0.5, 0.28, 0.85)
    a1.imshow(np.transpose(L, (1, 0, 2)), origin='lower', extent=ext)
    for ax in (a0, a1):
        x, y = box_outline(step)
        ax.plot(x, y, '--', color=fs.C['plan'], lw=1.2)
        ax.plot(g[1], g[2], 'o', color=fs.C['ink'])
        ax.set_xlim(Hm.xr); ax.set_ylim(Hm.yr); ax.set_aspect('equal'); ax.grid(False)
        ax.set_xlabel('world x [m]')
    a0.set_ylabel('world y [m]')
    a1.set_title('footholds: top (green), floor (blue), rejected (red)')
    return save(fig, '11.03_footholds')


# ---- 11.04 approach and align -----------------------------------------------------------------------------------------------
D_STOP = 0.08          # m, front foot centres before the edge (s05 lib_step D_STOP)
PRE = 1.0              # m, base before the edge at the pre-pose: the whole riser is in the depth image from 0.92 m (11.01)
STOP_TAU = 0.13        # s, CHAMP rolls on v * STOP_TAU after a zero twist (s04 4.18: 0.04 m from 0.3 m/s)
V_APP = 0.12           # m/s, final approach speed (0.20 was worse: results/11.04_v6_speed020.json)


def edge_in_odom(r, pose_odom):
    """Detected edge (offset, yaw in F) -> a point on the edge line and the normal yaw, in odom."""
    nF = np.array([math.cos(r['yaw']), math.sin(r['yaw'])])
    px, py = apply2(pose_odom, *(r['offset'] * nF))
    return np.array([px, py]), T.wrap(pose_odom[2] + r['yaw'])


def detect(n, down=False):
    s = sense(n, lidar=False)
    r = T.detect_step(s['P'], z_floor=z_floor(n), down=down)
    return s, r


def walk_distance(n, d, vx, yaw_ref, trace=None, t_max=30.0):
    """Walk straight (heading held on /odom) until /odom says the base moved d metres from where it started, stopping
    vx * STOP_TAU early for the roll-on. Odometry is used only for this one short relative move. Returns the odom distance."""
    o0 = np.array(n.odom()[:2])
    go = d - abs(vx) * STOP_TAU
    if go > 0:
        walk_heading(n, vx, yaw_ref, lambda p: np.hypot(*(np.array(p[:2]) - o0)) >= go, t_max=t_max, trace=trace)
    t0 = n.now()
    while n.now() - t0 < 1.5:                            # stand 1.5 s (the roll-on), still tracing
        n.send(0.0, 0.0)
        if trace is not None:
            g = n.pose_gt()
            trace.append((n.now(), *n.odom(), g[1], g[2], g[6]))
        n.sleep(0.05)
    return float(np.hypot(*(np.array(n.odom()[:2]) - o0)))


YAW_FIX = math.radians(1.0)   # after the final walk, turn back to the heading reference when /odom says it is further off
K_YAW_APP = 0.8        # 1/s, heading gain of the final walk; the +-4.5 deg, 2 Hz heading wobble is the trot and is the same
                       # at 1.5 (walk_heading) and 0.8 (11.04 Failure analysis): the lower gain only reacts less to it


def final_walk(n, r, vx, d_stop, trace=None, t_max=30.0):
    """The last, blind walk: put the front feet d_stop before the edge of the last detection r. Both the heading and the
    distance are taken relative to where the robot stands when the walk starts, which is where it stood for the image: the
    heading reference is the odom heading now plus the direction of the detected normal in base_footprint (so the residual
    left by the turn is walked out), and the distance (r offset - FOOT_X - d_stop) is measured along that heading on /odom from
    here. Nothing is anchored to the odom pose of the image: /odom drifts by centimetres while the robot stands still
    (results/11.04_v5_image_anchor_9runs.json). Stops vx * STOP_TAU early for the roll-on, stands 1.5 s. Returns (the believed
    distance of the front feet before the edge after the stand, the heading reference)."""
    o0 = n.odom()
    yaw_ref = T.wrap(o0[2] + r['yaw'])
    nn = np.array([math.cos(yaw_ref), math.sin(yaw_ref)])
    go = r['offset'] - T.FOOT_X - d_stop             # the offset is already the perpendicular distance to the edge line
    prog = lambda p: (np.array(p[:2]) - np.array(o0[:2])) @ nn  # noqa: E731
    t0 = n.now()
    while n.now() - t0 < t_max:
        p = n.odom()
        if trace is not None:
            g = n.pose_gt()
            trace.append((n.now(), *p, g[1], g[2], g[6]))
        if prog(p) >= go - abs(vx) * STOP_TAU:
            break
        n.send(vx, max(-W_MAX, min(W_MAX, K_YAW_APP * T.wrap(yaw_ref - p[2]))))
        n.sleep(0.05)
    t1 = n.now()
    while n.now() - t1 < 1.5:                            # stand 1.5 s (the roll-on), still tracing
        n.send(0.0, 0.0)
        if trace is not None:
            g = n.pose_gt()
            trace.append((n.now(), *n.odom(), g[1], g[2], g[6]))
        n.sleep(0.05)
    if abs(T.wrap(yaw_ref - n.odom()[2])) > YAW_FIX:      # the stop froze the 2 Hz trot wobble: turn back on /odom, which
        turn_to(n, yaw_ref, tol=YAW_FIX)                 # sees heading changes over these few seconds to within 1 deg
    return float(go + d_stop - prog(n.odom())), yaw_ref


def approach(n, log, down=False, d_stop=D_STOP):
    """Put the front feet d_stop before a detected edge, facing it.
    1. detect; walk on /odom to the pre-pose PRE before the edge (project 4 controller) - skipped for a drop, where the robot
       already stands close to the edge;
    2. turn on the spot to the edge normal, detect again; if the normal is still more than 1.5 deg off, turn by the residual
       and detect a third time;
    3. walk straight by (offset - FOOT_X - d_stop), measured on /odom as a relative distance.
    The last detection is in base_footprint, so the odometry only has to be right over the last straight walk (0.7 m): the
    first version kept the edge as a fixed point in odom and missed by up to 11 cm because the odometry heading moved by up
    to 1.8 deg while the robot stood still (Failure analysis)."""
    s, r = detect(n, down)
    if not r['detected']:
        return dict(ok=False, reason='no step detected')
    out = dict(first=dict(h=r['height'], offset=r['offset'], yaw_deg=math.degrees(r['yaw'])))
    if not down:
        e0, yaw0 = edge_in_odom(r, s['pose_odom'])
        pre = e0 - PRE * np.array([math.cos(yaw0), math.sin(yaw0)])
        out['pre_phase'] = go_to_pose(n, (pre[0], pre[1], yaw0))
        s, r = detect(n, down)
        if not r['detected']:
            return dict(out, ok=False, reason='step lost at the pre-pose')
        out['second'] = dict(offset=r['offset'], yaw_deg=math.degrees(r['yaw']))
    for k in range(2):                                   # square up on the detection itself, not on the odometry
        if abs(r['yaw']) < math.radians(1.5):
            break
        turn_to(n, n.odom()[2] + r['yaw'])
        s, r = detect(n, down)
        if not r['detected']:
            return dict(out, ok=False, reason='step lost while turning')
        out[f'turn{k + 1}'] = dict(offset=r['offset'], yaw_deg=math.degrees(r['yaw']))
    log['pre_walk_gt'] = n.pose_gt()                     # scoring only: true pose when the final walk starts
    h, sig = r['height'], r['sigma_h']
    if down:                                             # the descent keeps walk_distance (11.06 was run with it)
        yaw = T.wrap(n.odom()[2] + r['yaw'])
        go = r['offset'] - T.FOOT_X - d_stop
        walked = walk_distance(n, go, V_APP, yaw, trace=log.setdefault('final_walk', [])) if go > 0 else 0.0
        bel = r['offset'] - walked - T.FOOT_X
    else:
        bel, yaw = final_walk(n, r, V_APP, d_stop, trace=log.setdefault('final_walk', []))
        walked = None
    log['post_walk_gt'], log['post_walk_odom'] = n.pose_gt(), n.odom()
    out.update(ok=True, h=h, sigma_h=sig, last_offset=r['offset'], last_yaw_deg=math.degrees(r['yaw']),
               walked=walked, believed_front_dist=bel, yaw_odom=yaw)
    return out


def front_foot_error(n, step):
    """Ground truth after the approach: mean distance of the two front foot centres before the true edge line, the heading
    error to the true normal and whether a foot centre is within the foot radius of (or past) the edge."""
    F = n.feet()
    g = n.pose_gt()
    nn = np.array([math.cos(step[5]), math.sin(step[5])])
    p_edge = np.array(step[:2]) - step[2] / 2 * nn
    d = (p_edge - F[:, :2]) @ nn                        # positive: before the edge
    return dict(front_dist=float(d[:2].mean()), front_dist_err=float(d[:2].mean() - D_STOP), feet_before_edge=d.tolist(),
                yaw_err_deg=math.degrees(T.wrap(g[6] - step[5])), contact=bool((d < T.FOOT_R).any()))


def blind_walk_stats(log, step):
    """Error budget of the last, blind walk (ground truth, scoring only): distance along the true normal by /odom and by
    truth, from the walk start to the end of the stand (so the roll-on is included), heading error before and after, and the
    heading change that /odom saw against the true one."""
    if 'pre_walk_gt' not in log:
        return {}
    g0, g1, o1 = log['pre_walk_gt'], log['post_walk_gt'], log['post_walk_odom']
    fw = np.array(log['final_walk']) if log.get('final_walk') else None
    nn = np.array([math.cos(step[5]), math.sin(step[5])])
    o0 = fw[0, 1:4] if fw is not None else np.array(o1)
    return dict(odom_m=float(np.hypot(*(np.array(o1[:2]) - o0[:2]))), gt_m=float(np.hypot(g1[1] - g0[1], g1[2] - g0[2])),
                gt_along_normal_m=float((np.array([g1[1] - g0[1], g1[2] - g0[2]])) @ nn),
                yaw_err_start_deg=math.degrees(T.wrap(g0[6] - step[5])), yaw_err_end_deg=math.degrees(T.wrap(g1[6] - step[5])),
                dyaw_gt_deg=math.degrees(T.wrap(g1[6] - g0[6])), dyaw_odom_deg=math.degrees(T.wrap(o1[2] - o0[2])))


TRIALS_1104 = [(0.04, 15.0, 1.8, 0.3), (0.04, -12.0, 2.0, -0.3), (0.10, 8.0, 1.7, 0.0)]


REPEATS_1104 = 3       # the three trials run this many times (acceptance.json changes: one run of 3 passed once and failed twice)


@task('11.04')
def t1104(n):
    import fix_11_04 as F    # the approach of 11.04: the last walk stopped on the gait phase and the trunk turned on its planted feet
    F.ensure_sim(n)          # the course robot with maxVel 100 on its feet (launch/sim_11_04.launch.py)
    trials = []
    for rep, (h, yd, ahead, side) in [(k, t) for k in range(REPEATS_1104) for t in TRIALS_1104]:
        F.untrim(n)
        home(n)
        step = place_step_ahead(n, h, yd, ahead, side)
        n.stand(1.0)
        t0 = n.now()
        log = {}
        a = F.approach_v10(n, log)
        e = front_foot_error(n, step) if a['ok'] else {}
        G = n.gt_since(t0)
        Tow = odom_to_world(n)
        bel = a.get('believed_front_dist')
        walk = blind_walk_stats(log, step)
        trials.append(dict(repeat=rep, h=h, yaw_deg=yd, ahead=ahead, side=side, approach={k: v for k, v in a.items() if k not in ('edge_odom',)},
                           believed_front_dist=bel, **e, path_gt=G[::10, 1:3].tolist(), step=step, odom_to_world=Tow,
                           blind_walk=walk, walk_trace=log.get('final_walk', [])[::2]))
        print(f"  trial h {h} yaw {yd}: {a.get('reason', 'ok')}, front feet {e.get('front_dist', float('nan')):.3f} m before the edge "
              f"(believed {bel}), yaw err {e.get('yaw_err_deg', float('nan')):+.2f} deg; blind walk {walk}", flush=True)
    home(n, est=False)
    ok = [t for t in trials if t['approach'].get('ok')]
    met = dict(trials=trials, n_done=len(ok),
               max_blind_walk_odom_err_m=max((abs(t['blind_walk']['odom_m'] - t['blind_walk']['gt_m']) for t in trials if t['blind_walk']), default=None),
               max_odom_yaw_drift_deg=max(abs(math.degrees(t['odom_to_world'][2])) for t in trials),
               max_front_foot_dist_err_m=max(abs(t['front_dist_err']) for t in ok) if ok else None,
               max_yaw_err_deg=max(abs(t['yaw_err_deg']) for t in ok) if ok else None,
               n_contact=sum(t['contact'] for t in ok), d_stop_m=D_STOP, foot_x_m=T.FOOT_X, stop_tau_s=STOP_TAU, v_approach=V_APP,
               front_foot_dist_err_m=[t.get('front_dist_err') for t in trials], yaw_err_deg=[t.get('yaw_err_deg') for t in trials],
               blind_walk_odom_minus_gt_m=[t['blind_walk']['odom_m'] - t['blind_walk']['gt_m'] if t['blind_walk'] else None for t in trials],
               n_within_limits=sum(abs(t['front_dist_err']) <= 0.03 and abs(t['yaw_err_deg']) <= 3.0 and not t['contact'] for t in ok))
    met.update(n_runs=1, n_runs_passed=int(all(passes(met[c], r) for c, r in ACC['11.04']['checks'].items())))   # one batch of 9 approaches, for results/pooled.json
    return met, [fig1104(trials[:len(TRIALS_1104)]), fig1104_spread(trials)]


def fig1104_spread(trials):
    """Every approach: front-foot error against heading error, and the odometry's distance error of the blind walk."""
    fig, (a0, a1) = plt.subplots(1, 2, figsize=(10.5, 3.4))
    ok = [t for t in trials if 'front_dist_err' in t]
    for k, (h, yd, _, _) in enumerate(TRIALS_1104):
        T_ = [t for t in ok if t['yaw_deg'] == yd]
        col = (fs.C['est'], fs.C['est2'], fs.C['plan'])[k]
        lab = f'{h * 100:.0f} cm, normal {yd:+.0f} deg'
        a0.plot([t['yaw_err_deg'] for t in T_], [t['front_dist_err'] * 100 for t in T_], 'o', color=col, label=lab)
        a1.plot([t['blind_walk']['gt_m'] * 100 - t['blind_walk']['odom_m'] * 100 for t in T_], [t['front_dist_err'] * 100 for t in T_],
                'o', color=col, label=lab)
    a0.add_patch(plt.Rectangle((-3, -3), 6, 6, fill=False, ls='--', ec=fs.C['muted']))
    a0.set_xlabel('heading error [deg]'); a0.set_ylabel('front feet: error from 8 cm [cm]'); a0.legend(fontsize=7)
    a0.set_title(f'{len(ok)} approaches; dashed: acceptance box')
    x = np.linspace(-8, 8, 2)
    a1.plot(x, -x, color=fs.C['grid'], lw=1)
    a1.set_xlabel('true minus /odom distance of the blind walk [cm]'); a1.set_ylabel('front feet: error from 8 cm [cm]')
    a1.set_title('no relation: the walk is counted in gait beats, /odom is not read')
    return save(fig, '11.04_spread')


def fig1104(trials):
    fig, axs = plt.subplots(1, len(trials), figsize=(11, 3.4))
    for ax, t in zip(axs, trials):
        x, y = box_outline(t['step'])
        ax.fill(x, y, color=fs.C['fill'], ec=fs.C['plan'], lw=1.2)
        P = np.array(t['path_gt'])
        ax.plot(P[:, 0], P[:, 1], color=fs.C['gt'], lw=1.2, label='base, ground truth')
        ax.plot(P[0, 0], P[0, 1], 'o', color=fs.C['ink'], ms=4)
        if t.get('feet_before_edge'):
            ax.set_title(f"h {t['h'] * 100:.0f} cm, normal {t['yaw_deg']:+.0f} deg: feet {t['front_dist'] * 100:.1f} cm,\n"
                         f"yaw error {t['yaw_err_deg']:+.1f} deg", fontsize=9)
        ax.set_aspect('equal'); ax.set_xlim(P[:, 0].min() - 0.3, P[:, 0].max() + 1.2); ax.set_ylim(P[:, 1].min() - 0.8, P[:, 1].max() + 0.8)
        ax.set_xlabel('world x [m]')
    axs[0].set_ylabel('world y [m]'); axs[0].legend(fontsize=7, loc='lower right')
    return save(fig, '11.04_approach')


# ---- 11.05 climb, 11.06 descend ---------------------------------------------------------------------------------------------
def tilt_stats(G, t_end_window=1.0):
    tail = G[G[:, 0] >= G[-1, 0] - t_end_window]
    return float(np.degrees(np.abs(tail[:, 4:6]).max())), float(np.degrees(np.abs(G[:, 4:6]).max()))


def climb_trial(n, h, yd, video=None):
    home(n)
    z0 = float(np.median(n.feet()[:, 2]))
    step = place_step_ahead(n, h, yd, 1.8, 0.0)
    n.stand(1.0)
    t0 = n.now()
    a = approach(n, {})
    pre = front_foot_error(n, step) if a['ok'] else {}  # scoring only: where the front feet really are before the climb
    rec = start_video(video)
    lim = LIMIT
    sigma = SIGMA
    dec = T.classify(a['h'], sigma, lim) if a['ok'] else 'not detected'
    walked = False
    if dec == 'traversable':                          # base from FOOT_X + D_STOP before the edge to 0.50 m past it
        want = a['believed_front_dist'] + T.FOOT_X + 0.50
        walked = walk_distance(n, want, 0.2, a['yaw_odom'], t_max=25.0) >= want - 0.10
    stop_video(rec)
    G = n.gt_since(t0)
    F = n.feet()
    nn = np.array([math.cos(step[5]), math.sin(step[5])])
    p_edge = np.array(step[:2]) - step[2] / 2 * nn
    past = (F[:, :2] - p_edge) @ nn
    tilt_end, tilt_max = tilt_stats(G)
    on_top = bool(all(F[:, 2] - z0 > h / 2) and all(past > T.FOOT_R))
    ok = dec == 'traversable' and walked and on_top and tilt_end < 5.0 and tilt_max < 30.0
    edge_err = a['believed_front_dist'] - pre['front_dist'] if pre else None    # > 0: the robot believes the edge is farther
    return dict(h=h, yaw_deg=yd, decision=dec, h_detected=a.get('h'), edge_belief_err_m=edge_err,
                front_dist_before_climb_m=pre.get('front_dist'), walked=walked, on_top=on_top, success=ok,
                tilt_end_deg=tilt_end, tilt_max_deg=tilt_max, fell=tilt_max > 30.0, feet_past_edge=past.tolist(),
                feet_z_rel=(F[:, 2] - z0).tolist(), t=(G[:, 0] - t0).tolist(), z=G[:, 3].tolist(), pitch=np.degrees(G[:, 5]).tolist(),
                roll=np.degrees(G[:, 4]).tolist())


@task('11.05')
def t1105(n):
    lim = LIMIT
    h = round(lim - 0.01, 3)
    trials = []
    for k, yd in enumerate((-10.0, -5.0, 0.0, 5.0, 10.0)):
        r = climb_trial(n, h, yd, video=(MEDIA / '11.05_climb.mp4') if (VIDEO and k == 2) else None)
        trials.append(r)
        print(f"  climb h {h} yaw {yd}: {r['decision']}, success {r['success']}, tilt end {r['tilt_end_deg']:.1f} max {r['tilt_max_deg']:.1f}", flush=True)
    home(n, est=False)
    met = dict(h=h, limit_m=lim, trials=[{k: v for k, v in t.items() if k not in ('t', 'z', 'pitch', 'roll')} for t in trials],
               climb_success_rate=sum(t['success'] for t in trials) / len(trials),
               max_standing_tilt_deg=max(t['tilt_end_deg'] for t in trials), n_falls=sum(t['fell'] for t in trials),
               mujoco_path=mujoco_path(h, trials))
    return met, [fig_climb(trials, '11.05_climb', 'climb')]


MJ_PY = ROOT / '.venv-modules/bin/python'       # the MuJoCo environment of stage 5


def mujoco_path(h, trials, x_e=0.49, length=0.70):
    """The s05 foothold crawl (lib_step.cross_edge) on a true step of height h, planning on the step this robot perceived in
    each Gazebo trial: the detected height and the edge where the approach believed it was (mujoco_path.py). One process per
    trial, in parallel. Edge x_e and platform length as the 5.08 trials. Returns what ran, or why it did not."""
    s05 = ROOT / 'tasks/s05_terrain/results/5.08.json'
    st = json.loads(s05.read_text()).get('status') if s05.exists() else 'no result file'
    if st != 'verified':
        return dict(ran=False, reason=f's05 5.08 status: {st}; the basis allows the MuJoCo path only on a verified 5.08')
    todo = [t for t in trials if t.get('h_detected') is not None and t.get('edge_belief_err_m') is not None]
    procs = []
    for k, t in enumerate(todo):
        cfg = HERE / f'mjscenes/in_{k}.json'
        cfg.write_text(json.dumps(dict(h=h, length=length, x_e=x_e, trials=[dict(h_hat=t['h_detected'], edge_err=t['edge_belief_err_m'])])))
        procs.append((subprocess.Popen([str(MJ_PY), str(HERE / 'mujoco_path.py'), str(cfg), str(cfg.with_name(f'out_{k}.json'))],
                                       cwd=HERE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True), cfg.with_name(f'out_{k}.json')))
    res = []
    for pr, out in procs:
        log = pr.communicate()[0]
        res += json.loads(out.read_text()) if out.exists() else [dict(success=False, up=f'crashed: {log[-300:]}')]
        print(log.strip().splitlines()[-1] if log.strip() else '', flush=True)
    return dict(ran=True, what='s05 lib_step.cross_edge in MuJoCo, true step h, planned on the perceived height and edge',
                x_e_m=x_e, length_m=length, n=len(res), n_success=sum(r['success'] for r in res), trials=res)


def fig_climb(trials, name, what):
    fig, (a0, a1) = plt.subplots(1, 2, figsize=(10.5, 3.2))
    for t in trials:
        col = fs.C['good'] if t['success'] else fs.C['bad']
        tt = np.array(t['t'])
        a0.plot(tt, (np.array(t['z']) - t['z'][0]) * 100, color=col, lw=1)
        a1.plot(tt, t['pitch'], color=col, lw=1)
    a0.set_xlabel('time [s]'); a0.set_ylabel('base height change [cm]')
    a1.set_xlabel('time [s]'); a1.set_ylabel('pitch [deg]')
    a0.set_title(f'{what}: 5 trials, green = success')
    a1.set_title('base pitch (ground truth)')
    return save(fig, name)


def descent_trial(n, h, yd):
    # platform 2.4 m long whose far edge is 1.15 m ahead of A along +x; the robot is put on it at A
    n.clear_world()
    n.send(0.0, 0.0)
    n.teleport(A[0], A[1] + 1.6)                        # out of the way: a box spawned through the robot throws it
    n.stand(1.0)
    far_x = A[0] + 1.15
    step = spawn_step(n, h, (far_x - 2.4, A[1]), 0.0, length=2.4)
    home_on = dict(x=A[0], y=A[1], yaw=math.radians(yd), z=h + 0.30)
    n.send(0.0, 0.0)
    n.teleport(**home_on)
    n.stand(3.0)
    start_est(n)
    n.stand(1.0)
    z_top = float(np.median(n.feet()[:, 2]))
    t0 = n.now()
    a = approach(n, {}, down=True)
    if not a['ok']:
        res = dict(h=h, yaw_deg=yd, decision='not detected', success=False, fell=False, tilt_end_deg=float('nan'),
                   tilt_max_deg=float('nan'), reason=a.get('reason'))
        n.clear_world()
        return res
    lim = LIMIT
    sigma = SIGMA
    dec = T.classify(-a['h'], sigma, lim)
    walked = False
    if dec == 'traversable':
        want = a['believed_front_dist'] + T.FOOT_X + 0.55
        walked = walk_distance(n, want, 0.2, a['yaw_odom'], t_max=25.0) >= want - 0.10
    G = n.gt_since(t0)
    F = n.feet()
    past = F[:, 0] - far_x
    tilt_end, tilt_max = tilt_stats(G)
    down = bool(all(F[:, 2] - (z_top - h) < h / 2) and all(past > T.FOOT_R))
    ok = dec == 'traversable' and walked and down and tilt_end < 5.0 and tilt_max < 30.0
    res = dict(h=h, yaw_deg=yd, decision=dec, h_detected=-a['h'], drop_height_err=-a['h'] - h, first=a['first'],
               last_offset=a['last_offset'], last_yaw_deg=a['last_yaw_deg'], believed_front_dist=a['believed_front_dist'],
               walked=walked, down=down, success=ok, tilt_end_deg=tilt_end, tilt_max_deg=tilt_max, fell=tilt_max > 30.0,
               feet_past_edge=past.tolist(), t=(G[:, 0] - t0).tolist(), z=G[:, 3].tolist(), pitch=np.degrees(G[:, 5]).tolist())
    n.clear_world()
    return res


@task('11.06')
def t1106(n):
    lim = LIMIT
    h = round(lim - 0.01, 3)
    z_floor(n)
    trials = []
    for yd in (-10.0, -5.0, 0.0, 5.0, 10.0):
        r = descent_trial(n, h, yd)
        trials.append(r)
        print(f"  descent h {h} yaw {yd}: {r['decision']}, detected {r.get('h_detected')}, success {r['success']}", flush=True)
    home(n, est=False)
    det = [t for t in trials if 'drop_height_err' in t]
    met = dict(h=h, trials=[{k: v for k, v in t.items() if k not in ('t', 'z', 'pitch')} for t in trials],
               descent_success_rate=sum(t['success'] for t in trials) / len(trials),
               max_drop_height_err_m=max(abs(t['drop_height_err']) for t in det) if det else None,
               n_falls=sum(t['fell'] for t in trials))
    return met, [fig_climb(trials, '11.06_descend', 'descent')]


# ---- video ------------------------------------------------------------------------------------------------------------------
def start_video(path, topic='/chase/cam/image_raw'):
    if path is None:
        return None
    return subprocess.Popen([PY, str(ROOT / 'projects/common/record_cam.py'), str(path), '--topic', topic, '--fps', '10',
                             '--width', '960'], start_new_session=True, stdout=subprocess.DEVNULL,
                            stderr=open(LOGS / f'record_{pathlib.Path(path).stem}.log', 'w'))


def stop_video(p):
    if p is None:
        return
    p.send_signal(signal.SIGINT)
    try:
        p.wait(20)
    except subprocess.TimeoutExpired:
        p.kill()


# ---- 11.07 to 11.10: the 2.5D route -----------------------------------------------------------------------------------------
NAV_RES = 0.04         # m, map cell
REPLAN = 1.0           # s, map update and replanning period
LOOKAHEAD = 0.40       # m, pure pursuit
V_NAV = 0.2            # m/s
MIN_PTS = 3            # points before a map cell has a height


DEPTH_RANGE = 2.5      # m, depth points beyond this are not mapped: rows land > 7 cm apart there (11.03) and a 0.5 deg
                       # tilt left after levelling is 2 cm of height
MAX_TILT = 1.5         # deg, largest floor tilt a depth view may need to be levelled by and still be mapped (11.10)
LIDAR_MIN_Z = 0.09     # m, lidar points enter the map only above this (the /scan band): its 1 cm range noise on the floor
                       # would make 2-point cells differ by 3 cm, the size of the step limit


def map_frame(n, M, zf, s, parts=None):
    """Add one sense() result to the odom-frame map: depth (every 3rd point, without the mixed pixels at occlusion edges,
    terrain.drop_mixed) and lidar points within 4 m that are higher than LIDAR_MIN_Z (walls and tall obstacles all around;
    the depth camera only sees ahead), heights above the floor."""
    Pd, tilt = T.level(T.depth_to_F(T.drop_mixed(s['D']), n.K, *s['qt'])[::3], zf)   # mixed edge pixels out (11.10)
    if np.isfinite(tilt) and tilt <= MAX_TILT:          # a view whose floor fit is tilted more is skipped (Failure analysis)
        Pd = Pd[np.hypot(Pd[:, 0], Pd[:, 1]) < DEPTH_RANGE]
        M.add(T.to_world(Pd, s['pose_odom']))
        if parts:
            parts[0].add(T.to_world(Pd, s['pose_odom']))
    L = s['L'][np.hypot(s['L'][:, 0], s['L'][:, 1]) < 4.0].copy()
    L[:, 2] -= zf
    L = L[L[:, 2] > LIDAR_MIN_Z]
    M.add(T.to_world(L, s['pose_odom_lidar']))
    if parts:                                           # the same points per sensor, to tell which one put a height in a cell
        parts[1].add(T.to_world(L, s['pose_odom_lidar']))
    return tilt


def navigate(n, goal_w, limit, t_max=150.0, video=None):
    """Sense, map, plan (A* on terrain.nav_cost) and follow (pure pursuit on /odom) until the base is within 0.15 m of the
    goal on /odom. The goal is given in the world and placed in odom once at the start. Returns a log for scoring."""
    zf = z_floor(n)
    Tow = odom_to_world(n)
    goal_o = np.array(apply2(inv2(Tow), *goal_w))
    o = n.odom()
    xr = (min(o[0], goal_o[0]) - 1.5, max(o[0], goal_o[0]) + 1.5)
    yr = (min(o[1], goal_o[1]) - 2.0, max(o[1], goal_o[1]) + 2.0)
    M = T.HeightMap(NAV_RES, xr, yr)
    parts = (T.HeightMap(NAV_RES, xr, yr), T.HeightMap(NAV_RES, xr, yr))     # depth only, lidar only (diagnosis, not planned on)
    log = dict(gt=[], odom=[], feet=[], plans=[], goal_o=goal_o.tolist(), Tow=Tow, outcome='timeout')
    t0, t_plan, path, misses = n.now(), -1e9, None, 0
    rec = start_video(video) if video else None
    while n.now() - t0 < t_max:
        if n.now() - t_plan >= REPLAN:
            if path is None:
                n.send(0.0, 0.0)
            s = sense(n, n_depth=1)
            log.setdefault('tilt', []).append(map_frame(n, M, zf, s, parts))
            log.setdefault('views', []).append((n.now() - t0, *s['pose_odom']))
            cost, sgrid, lethal = T.nav_cost(M.H(MIN_PTS), NAV_RES, limit)
            o = n.odom()
            new = T.plan(cost, NAV_RES, M.origin, o[:2], goal_o)
            t_plan = n.now()
            if new is None:
                misses += 1
                if misses >= 5:
                    log['outcome'] = 'no path'
                    break
            else:
                path, misses = new, 0
                log['plans'].append((t_plan - t0, path.tolist()))
        o = n.odom()
        g = n.pose_gt()
        log['gt'].append(g)
        log['odom'].append((n.now() - t0, *o))
        log['feet'].append(n.feet()[:, :2].tolist())
        if math.hypot(goal_o[0] - o[0], goal_o[1] - o[1]) < 0.15:
            log['outcome'] = 'arrived'
            break
        if path is None:
            n.sleep(0.05)
            continue
        c = T.carrot(path, np.array(o[:2]), LOOKAHEAD)
        alpha = T.wrap(math.atan2(c[1] - o[1], c[0] - o[0]) - o[2])
        if abs(alpha) > 0.9:
            n.send(0.0, math.copysign(0.4, alpha))
        else:
            n.send(V_NAV * max(0.5, math.cos(alpha)), max(-W_MAX, min(W_MAX, 1.5 * alpha)))
        n.sleep(0.05)
    n.stand(1.5)
    stop_video(rec)
    log.update(map=M, parts=parts, H=M.H(MIN_PTS), cost=T.nav_cost(M.H(MIN_PTS), NAV_RES, limit)[0], t=n.now() - t0)
    return log


def score_nav(log, goal_w, boxes, high=()):
    """Ground-truth scoring of a navigate() log: distance to the goal, the highest true terrain under any foot, falls and
    contacts with the boxes in `high` (feet within the foot radius or trunk footprint points inside)."""
    G = np.array(log['gt'])
    F = np.array(log['feet'])                          # (k, 4, 2)
    hmax = float(T.boxes_height(boxes, F.reshape(-1, 2)).max()) if boxes else 0.0
    contacts = 0
    for b in high:
        for g, f in zip(G, F):
            if T.inside_box(b, f, T.FOOT_R).any() or T.inside_box(b, T.trunk_points(g[1], g[2], g[6])).any():
                contacts += 1
                break
    tilt = float(np.degrees(np.abs(G[:, 4:6]).max()))
    return dict(outcome=log['outcome'], goal_dist_m=float(math.hypot(G[-1, 1] - goal_w[0], G[-1, 2] - goal_w[1])),
                max_true_step_on_path_m=hmax, max_tilt_deg=tilt, fell=tilt > 30.0, contacts=contacts, time_s=float(log['t']),
                path_length_m=float(np.hypot(*np.diff(G[:, 1:3], axis=0).T).sum()), n_replans=len(log['plans']),
                tilt_removed_deg_median=float(np.nanmedian(log['tilt'])) if log.get('tilt') else None,
                tilt_removed_deg_max=float(np.nanmax(log['tilt'])) if log.get('tilt') else None,
                n_views=len(log.get('tilt', [])), n_views_skipped=int(np.sum(np.array(log.get('tilt', []), float) > MAX_TILT)),
                n_lethal_cells=int((~np.isfinite(log['cost'])).sum()))


def planar_plan(log, limit):
    """What a 2D planner would do on the same map: occupied = cells whose height is inside the /scan band (0.09 to 0.69 m
    above the floor, estimation.launch.py BANDS['legs']), inflated as nav_cost does, everything else free."""
    H = log['H']
    occ = np.isfinite(H) & (H >= 0.09) & (H <= 0.69)
    c = np.zeros(H.shape)
    if occ.any():
        c = np.where(T.pl.edt(occ, NAV_RES) < 0.25, np.inf, 0.0)
    G = np.array(log['gt'])
    start = apply2(inv2(log['Tow']), G[0, 1], G[0, 2])
    return T.plan(c, NAV_RES, log['map'].origin, start, log['goal_o'])


def fig_nav(log, boxes, name, title, planar=None):
    M, H = log['map'], log['H']
    np.savez_compressed(RES / f'{name}_map.npz', H=H, cost=log['cost'], count=M.c, xr=M.xr, yr=M.yr, gt=np.array(log['gt']),
                        odom=np.array(log['odom']), Tow=np.array(log['Tow']), goal_o=np.array(log['goal_o']),
                        boxes=np.array(boxes), first_plan=np.array(log['plans'][0][1]) if log['plans'] else np.zeros((0, 2)),
                        sumsq=M.q, sumsq_depth=log['parts'][0].q, sumsq_lidar=log['parts'][1].q, sum_depth=log['parts'][0].s, count_depth=log['parts'][0].c, sum_lidar=log['parts'][1].s,
                        count_lidar=log['parts'][1].c, views=np.array(log.get('views', [])))
    Tow = log['Tow']
    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    # the map is in odom: draw it in odom, and the ground truth and true boxes moved into odom with the start transform
    ext = (M.xr[0], M.xr[1], M.yr[0], M.yr[1])
    im = ax.imshow(np.clip(H, -0.02, 0.2).T * 100, origin='lower', extent=ext, cmap='Greys', vmin=-2, vmax=20)
    fig.colorbar(im, ax=ax, shrink=0.8, label='mapped height [cm] (white: unseen)')
    lethal = ~np.isfinite(log['cost'])
    L = np.zeros(H.shape + (4,))
    L[lethal] = (0.72, 0.21, 0.18, 0.35)
    ax.imshow(np.transpose(L, (1, 0, 2)), origin='lower', extent=ext)
    Two = inv2(Tow)
    for b in boxes:
        x, y = box_outline(b)
        q = np.array([apply2(Two, a, c) for a, c in zip(x, y)])
        ax.plot(q[:, 0], q[:, 1], '--', color=fs.C['plan'], lw=1.0)
    G = np.array(log['gt'])
    q = np.array([apply2(Two, g[1], g[2]) for g in G])
    O = np.array(log['odom'])
    if planar is not None:
        ax.plot(planar[:, 0], planar[:, 1], ':', color=fs.C['est2'], lw=1.6, label='2D-scan plan (not executed)')
    if log['plans']:
        P = np.array(log['plans'][0][1])
        ax.plot(P[:, 0], P[:, 1], '-', color=fs.C['plan'], lw=0.8, alpha=0.7, label='first 2.5D plan')
    ax.plot(O[:, 1], O[:, 2], color=fs.C['est'], lw=1.4, label='base, /odom')
    ax.plot(q[:, 0], q[:, 1], color=fs.C['gt'], lw=1.0, label='base, ground truth')
    ax.plot(*log['goal_o'], '*', color=fs.C['good'], ms=10, label='goal')
    ax.set_aspect('equal'); ax.grid(False)
    ax.set_xlabel('odom x [m]'); ax.set_ylabel('odom y [m]')
    ax.legend(fontsize=7, loc='upper left')
    ax.set_title(title)
    return save(fig, name)


def bar_height(n, zf):
    """Highest mapped height in the lane ahead (|y| < 0.6 m, 0.5 to 2.5 m) from one depth view, 2 cm cells."""
    s = sense(n, lidar=False)
    P = s['P']
    m = (P[:, 0] > 0.5) & (P[:, 0] < 2.5) & (np.abs(P[:, 1]) < 0.6)
    Q = P[m].copy()
    Q[:, 2] -= zf
    H = T.height_grid(Q, 0.02, (0.5, 2.5), (-0.6, 0.6), stat='mean')
    return float(np.nanmax(H))


@task('11.07')
def t1107(n):
    lim = LIMIT
    sigma = SIGMA
    zf = z_floor(n)
    out, figs = {}, []
    for key, h in (('low', round(lim - 0.01, 3)), ('high', 0.10)):     # low bar: limit - 1 cm (acceptance.json changes)
        home(n)
        bar = place_step_ahead(n, h, 0.0, 1.2, 0.0, length=0.06, width=1.0, name='bar', material='Red')
        n.stand(1.0)
        hb = bar_height(n, zf)
        dec = 'step_over' if T.classify(hb, sigma, lim) == 'traversable' else 'go_around'
        g = n.pose_gt()
        goal = (g[1] + 1.2 + 1.5, g[2])
        log = navigate(n, goal, lim, video=(MEDIA / '11.07_go_around.mp4') if (VIDEO and key == 'high') else None)
        sc = score_nav(log, goal, [bar], high=[bar] if key == 'high' else ())
        crossed = bool(np.any(T.inside_box(bar, np.array(log['feet']).reshape(-1, 2), T.FOOT_R)))
        out[key] = dict(h=h, h_detected=hb, decision=dec, crossed_bar=crossed, **sc)
        print(f"  bar {h}: detected {hb:.4f}, {dec}, {sc['outcome']}, goal dist {sc['goal_dist_m']:.2f}, crossed {crossed}", flush=True)
        figs.append(fig_nav(log, [bar], f'11.07_{key}', f'bar {h * 100:.0f} cm: {dec.replace("_", " ")}'))
    home(n, est=False)
    met = dict(runs=out, decision_low=out['low']['decision'], decision_high=out['high']['decision'],
               reached_low=out['low']['goal_dist_m'] <= 0.25, reached_high=out['high']['goal_dist_m'] <= 0.25,
               n_falls=sum(out[k]['fell'] for k in out), high_bar_contacts=out['high']['contacts'], limit_m=lim)
    return met, figs


@task('11.08')
def t1108(n):
    lim = LIMIT
    sigma = SIGMA
    zf = z_floor(n)
    trials = []
    for key, hmax in (('low', 0.02), ('high', 0.06)):
        for seed in range(3):
            home(n)
            g = n.pose_gt()
            x0 = g[1] + 0.8
            cells = W.rough_cells(x0, g[2] - 0.4, 16, 8, 0.10, 0.0, hmax, seed)
            n.spawn('patch', W.rough_sdf('patch', cells, 0.10), 0.0, 0.0)
            boxes = [(cx, cy, 0.10, 0.10, hh, 0.0) for cx, cy, hh in cells]
            n.stand(1.0)
            s = sense(n, lidar=False)
            Q = s['P'].copy()
            Q[:, 2] -= zf
            Hp = T.height_grid(Q, 0.02, (0.6, 2.6), (-0.5, 0.5), stat='mean')
            ls = T.local_step(Hp, r=2)
            in_patch = np.isfinite(Hp)
            s_hat = float(np.nanpercentile(ls[in_patch], 99.5))
            dec = T.classify(s_hat, sigma, lim)
            t0 = n.now()
            Tow = odom_to_world(n)
            end_o = apply2(inv2(Tow), x0 + 1.6 + 0.3, g[2])
            yaw0 = n.odom()[2]
            walk_heading(n, 0.2, yaw0, lambda p: p[0] >= end_o[0], t_max=40.0)
            n.stand(1.0)
            G = n.gt_since(t0)
            on = (G[:, 1] > x0 - 0.2) & (G[:, 1] < x0 + 1.8)
            tilt_on = float(np.degrees(np.abs(G[on, 4:6]).max())) if on.any() else float('nan')
            tilt_max = float(np.degrees(np.abs(G[:, 4:6]).max()))
            done = bool(G[-1, 1] >= x0 + 1.6 + 0.3 - 0.05 and tilt_max < 30.0 and abs(G[-1, 2] - g[2]) < 0.3)
            trials.append(dict(patch=key, h_max=hmax, seed=seed, step_detected=s_hat, step_true_max=float(max(c[2] for c in cells)),
                               decision=dec, completed=done, tilt_on_patch_deg=tilt_on, tilt_max_deg=tilt_max,
                               lateral_m=float(G[-1, 2] - g[2]), unsafe=dec == 'traversable' and not done))
            print(f"  patch {key} seed {seed}: local step {s_hat:.4f}, {dec}, completed {done}, tilt {tilt_on:.1f}", flush=True)
            if key == 'low' and seed == 0:
                keep = (Hp, ls, G, x0, g)
    home(n, est=False)
    lo = [t for t in trials if t['patch'] == 'low']
    met = dict(trials=trials, limit_m=lim, decision_low_traversable=sum(t['decision'] == 'traversable' for t in lo),
               completion_rate_low=sum(t['completed'] for t in lo) / len(lo),
               max_tilt_low_deg=max(t['tilt_on_patch_deg'] for t in lo), n_unsafe=sum(t['unsafe'] for t in trials),
               completion_rate_high=sum(t['completed'] for t in trials if t['patch'] == 'high') / 3)
    return met, [fig1108(trials, *keep)]


def fig1108(trials, Hp, ls, G, x0, g):
    fig, (a0, a1) = plt.subplots(1, 2, figsize=(10.5, 3.4))
    im = a0.imshow(ls.T * 100, origin='lower', extent=(0.6, 2.6, -0.5, 0.5), cmap='magma_r', vmin=0, vmax=4)
    fig.colorbar(im, ax=a0, shrink=0.8, label='local step [cm]')
    a0.set_xlabel('ahead [m]'); a0.set_ylabel('left [m]'); a0.grid(False)
    a0.set_title('low patch, seed 0: local step from one depth view')
    for t in trials:
        col = fs.C['good'] if t['completed'] else fs.C['bad']
        mk = 'o' if t['decision'] == 'traversable' else 'x'
        a1.plot(t['step_true_max'] * 100, t['step_detected'] * 100, mk, color=col, ms=7)
    a1.plot([0, 7], [0, 7], color=fs.C['grid'])
    a1.set_xlabel('largest true block height [cm]'); a1.set_ylabel('detected local step, 99.5th pct [cm]')
    a1.set_title('o traversable, x not; green = walked across')
    return save(fig, '11.08_rough')


SLAB_HIGH = (1.2, 1.0, 1.6, 0.08)        # 11.09: ahead of A to the near face, depth, width, height (on the lane)
SLAB_LOW = (1.2, 1.0, 0.8, 0.025)        # beside it, north (left), touching


def route_costs(log, boxes, lim):
    """11.09 worked example, on a clean map: the walls and arena objects from this run's map (cells above 0.3 m), the slabs
    from their true geometry, floor elsewhere. Length and A* cost of the planner's choice, and of the same plan with the
    arena object north of the low slab removed (free choice and forced around the low slab), so the trade-off between two
    2.5 cm edges and a longer walk can be checked by hand."""
    H, M = log['H'], log['map']
    nx, ny = H.shape
    I, J = np.meshgrid(np.arange(nx), np.arange(ny), indexing='ij')
    C = M.centre(np.c_[I.ravel(), J.ravel()])
    Cw = np.array([apply2(log['Tow'], *c) for c in C])
    Y = C[:, 1].reshape(nx, ny)
    wall = np.isfinite(H) & (H > 0.3)
    Hi = np.where(wall, H, T.boxes_height(boxes, Cw).reshape(nx, ny))
    lo = T.inside_box(boxes[1], Cw).reshape(nx, ny)
    start = apply2(inv2(log['Tow']), log['gt'][0][1], log['gt'][0][2])

    def run(Hm, forbid=None):
        cost, sg, _ = T.nav_cost(Hm, NAV_RES, lim)
        c = cost.copy()
        if forbid is not None:
            c[forbid(sg)] = np.inf
        P = T.plan(c, NAV_RES, M.origin, start, log['goal_o'])
        if P is None:
            return None
        k = np.array([M.cell(q) for q in P])
        st = [NAV_RES * math.hypot(*(b - a)) for a, b in zip(k[:-1], k[1:])]
        J_ = sum(l * (1 + (cost[tuple(a)] + cost[tuple(b)]) / 2) for l, a, b in zip(st, k[:-1], k[1:]))
        return dict(length_m=sum(st), cost=J_, max_height_m=float(max(Hm[tuple(q)] for q in k)))
    north = wall & (Y > boxes[1][1] - log['gt'][0][2] + 0.3)          # the arena object north of the low slab
    Hn = np.where(north, 0.0, Hi)
    return dict(planner_choice=run(Hi), no_north_object_choice=run(Hn),
                no_north_object_around_low_slab=run(Hn, lambda sg: lo | ((sg > 0.005) & (Y > boxes[1][1] - log['gt'][0][2] - 0.5))))


@task('11.09')
def t1109(n):
    lim = LIMIT
    home(n)
    g = n.pose_gt()
    a, dpt, w, h = SLAB_HIGH
    hi = spawn_step(n, h, (g[1] + a, g[2]), 0.0, length=dpt, width=w, name='slab_high', material='Red')
    a2, d2, w2, h2 = SLAB_LOW
    lo = spawn_step(n, h2, (g[1] + a2, g[2] + w / 2 + w2 / 2), 0.0, length=d2, width=w2, name='slab_low')
    n.stand(1.0)
    goal = (g[1] + 4.0, g[2])
    log = navigate(n, goal, lim)
    sc = score_nav(log, goal, [hi, lo], high=[hi])
    pp = planar_plan(log, lim)
    pp_w = np.array([apply2(log['Tow'], *p) for p in pp]) if pp is not None else None
    pp_h = float(T.boxes_height([hi, lo], pp_w).max()) if pp_w is not None else None
    home(n, est=False)
    met = dict(**sc, reached_goal=sc['goal_dist_m'] <= 0.25, n_falls=int(sc['fell']), limit_m=lim,
               planar_plan_found=pp is not None, planar_plan_max_true_height_m=pp_h,
               planar_plan_length_m=float(np.hypot(*np.diff(pp, axis=0).T).sum()) if pp is not None else None,
               high_slab_contacts=sc['contacts'], route_costs=route_costs(log, [hi, lo], lim))
    return met, [fig_nav(log, [hi, lo], '11.09_route', f'8 cm slab (lethal) and 2.5 cm slab: {sc["outcome"]}', planar=pp)]


MIXED = [('bar', 1.2, 0.0, 0.06, 1.2, 0.025, 'Wood'), ('block', 3.8, 0.0, 0.6, 1.0, 0.15, 'Red')]   # name, ahead, side, sx, sy, h


@task('11.10')
def t1110(n, name='11.10_mixed', runs=None):
    """The mixed course `runs` times (acceptance.json 11.10 runs), each from A on a fresh estimation. The top-level numbers
    are run 1's; reached_goal, max_true_step_on_path_m, n_falls and high_block_contacts are over all runs. The figure and
    map are run 1's; a failed later run keeps its own (results/<name>_failed_run<k>_map.npz, figures/)."""
    lim = LIMIT
    runs = runs or ACC['11.10'].get('runs', 1)
    per, figs = [], []
    for k in range(runs):
        home(n)
        g = n.pose_gt()
        boxes, high = [], []
        for model, ahead, side, sx, sy, h, mat in MIXED:
            b = spawn_step(n, h, (g[1] + ahead, g[2] + side), 0.0, length=sx, width=sy, name=model, material=mat)
            boxes.append(b)
            if h > lim:
                high.append(b)
        cells = W.rough_cells(g[1] + 2.2, g[2] - 0.4, 8, 8, 0.10, 0.0, 0.02, 7)
        n.spawn('patch', W.rough_sdf('patch', cells, 0.10), 0.0, 0.0)
        boxes += [(cx, cy, 0.10, 0.10, hh, 0.0) for cx, cy, hh in cells]
        n.stand(1.0)
        goal = (g[1] + 5.5, g[2])
        for v in FIX.DIAG.values():
            v.clear() if isinstance(v, list) else None
        global map_frame                                       # records view poses (fix_11_10.py)
        mf0, map_frame = map_frame, lambda *a: FIX.map_frame(globals(), *a)
        globals()['_map_frame0'] = mf0
        nc0 = T.nav_cost
        if 'infl' in FIX.MODE:                                 # wider and steeper sloped band (fix_11_10.OUTER, W_OUT)
            T.nav_cost = lambda H, res, lim: nc0(H, res, lim, inflate=FIX.INFLATE, outer=FIX.OUTER, w_out=FIX.W_OUT)
        try:
            log = navigate(n, goal, lim, t_max=200.0, video=(MEDIA / '11.10_mixed.mp4') if VIDEO and k == 0 else None)
        finally:
            map_frame, T.nav_cost = mf0, nc0
        sc = score_nav(log, goal, boxes, high=high)
        sc['n_false_cells'] = FIX.false_cells(log, boxes, g[1], g[2])
        sc['view_pose'] = FIX.DIAG['view_pose'][-sc['n_views']:]
        sc['first_contact'] = FIX.first_contact(log, high) if sc['contacts'] else None
        r = dict(**sc, reached_goal=sc['goal_dist_m'] <= 0.25)
        r['passed'] = r['reached_goal'] and r['max_true_step_on_path_m'] <= lim and not r['fell'] and r['contacts'] == 0   # the checks, per run
        per.append(r)
        print(f"  run {k + 1}/{runs}: {sc['outcome']}, {sc['goal_dist_m']:.2f} m from the goal after {sc['time_s']:.1f} s, "
              f"{sc['n_views_skipped']} views skipped", flush=True)
        if k == 0 or not r['passed']:
            figs.append(fig_nav(log, boxes, name if k == 0 else f'{name}_failed_run{k + 1}',
                                f'mixed course{"" if k == 0 else f", run {k + 1}"}: {sc["outcome"]} in {sc["time_s"]:.0f} s'))
    home(n, est=False)
    met = {k: v for k, v in per[0].items() if k != 'passed'}   # run 1's numbers, then the checks over all runs
    met.update(runs=per, n_runs=runs, n_runs_passed=sum(r['passed'] for r in per), n_reached=sum(r['reached_goal'] for r in per), reached_goal=all(r['reached_goal'] for r in per),
               max_true_step_on_path_m=max(r['max_true_step_on_path_m'] for r in per),
               n_falls=sum(int(r['fell']) for r in per), high_block_contacts=sum(r['contacts'] for r in per), limit_m=lim)
    return met, figs


@task('11.10-mixed')
def t1110m(n):
    """The mixed depth pixels of 11.10 (Failure analysis), on purpose: one standing view of the 15 cm block from 1.6 m
    north-west of it, where the course passes. Counts the points in mid-air (1 to 14 cm) in the floor area behind and beside
    the block, with and without terrain.drop_mixed, and in the image the depth jumps that hold a pixel in between."""
    _, ahead, side, sx, sy, h, mat = MIXED[1]
    zf = z_floor(n)
    home(n, x=A[0] + ahead - 1.3, y=A[1] + side + 1.0, yaw=-0.3)
    b = spawn_step(n, h, (A[0] + ahead, A[1] + side), 0.0, length=sx, width=sy, name='block', material=mat)
    n.stand(1.0)
    s = sense(n, n_depth=1, lidar=False)
    g = s['gt']
    x0, x1, y0, y1 = b[0] - sx / 2, b[0] + sx / 2, b[1] - sy / 2, b[1] + sy / 2
    out, pts = {}, {}
    for k, D in (('raw', s['D']), ('drop_mixed', T.drop_mixed(s['D']))):
        Q, _ = T.level(T.depth_to_F(D, n.K, *s['qt']), zf)
        Wp = T.to_world(Q, (g[1], g[2], g[6]))
        on = (Wp[:, 0] > x0 - 0.03) & (Wp[:, 0] < x1 + 0.03) & (Wp[:, 1] > y0 - 0.03) & (Wp[:, 1] < y1 + 0.03)
        behind = ~on & (Wp[:, 0] > x0) & (Wp[:, 0] < x1 + 1.5) & (Wp[:, 1] > y0 - 0.8) & (Wp[:, 1] < y1 + 0.3)
        air = behind & (Wp[:, 2] > 0.01) & (Wp[:, 2] < 0.14)
        out[k] = dict(n_points=len(Q), mid_air_behind=int(air.sum()), floor_behind=int((behind & (np.abs(Wp[:, 2]) < 0.01)).sum()),
                      block_top=int((on & (Wp[:, 2] > 0.13)).sum()))
        pts[k] = Wp[behind | on]
    D = s['D']
    with np.errstate(invalid='ignore'):
        up, mid, dn = D[:-2], D[1:-1], D[2:]
        jump = np.abs(up - dn) > 0.2 * np.fmin(up, dn)
        inter = jump & (mid > np.fmin(up, dn) + 0.05) & (mid < np.fmax(up, dn) - 0.05)
        frac = (mid - np.fmin(up, dn)) / np.abs(up - dn)
    i, j = np.argwhere(inter)[np.argmax(np.abs(up - dn)[inter])] if inter.any() else (0, 0)
    met = dict(robot_pose_world=[g[1], g[2], math.degrees(g[6])], block=b, points=out,
               vertical_jumps_over_20pct=int(jump.sum()), jumps_with_a_pixel_in_between=int(inter.sum()),
               in_between_fraction_p5_50_95=np.percentile(frac[inter], [5, 50, 95]).tolist() if inter.any() else None,
               example_column=dict(row=int(i) + 1, col=int(j), depths_m=D[i:i + 3, j].tolist()),
               pixels_dropped=int(np.isfinite(D).sum() - np.isfinite(T.drop_mixed(D)).sum()), pixels_valid=int(np.isfinite(D).sum()))
    fig, ax = plt.subplots(1, 2, figsize=(10.5, 3.2), sharey=True)
    for a, k in zip(ax, ('raw', 'drop_mixed')):
        Wp = pts[k]
        a.plot(Wp[:, 0], Wp[:, 2] * 100, '.', ms=1, color=fs.C['est'])
        a.axvspan(x0, x1, color=fs.C['muted'], alpha=0.25, lw=0)
        a.set_xlabel('world x [m] (block shaded)'); a.set_title(f"{k}: {out[k]['mid_air_behind']} points in mid-air behind the block")
    ax[0].set_ylabel('height above the floor [cm]')
    home(n, est=False)
    return met, [save(fig, '11.10_mixed_pixels')]


# ---- demonstration videos (no acceptance: wrap in flock /tmp/go2_render.lock) -------------------------------------------------
def fit_video(mp4, max_s=19.5):
    """Speed a recording up to at most max_s seconds (H.264, CRF 28): the README videos stay short and under 4 MB."""
    dur = float(subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0', str(mp4)],
                               capture_output=True, text=True).stdout.strip() or 0)
    if dur > max_s:
        tmp = mp4.with_name(mp4.stem + '_full.mp4')
        mp4.rename(tmp)
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', str(tmp), '-filter:v', f'setpts=PTS*{max_s / dur:.4f}', '-r', '10',
                        '-c:v', 'libx264', '-crf', '28', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(mp4)], check=False)
        tmp.unlink()
    return dur


def frame_of(mp4, at=None):
    """Poster frame: 3 s before the end, or at the fraction `at` of the video's duration."""
    png = mp4.with_suffix('.png')
    if at is None:
        pos = ['-sseof', '-3']
    else:
        dur = float(subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0', str(mp4)],
                                   capture_output=True, text=True).stdout.strip() or 0)
        pos = ['-ss', f'{at * dur:.2f}']
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', *pos, '-i', str(mp4), '-frames:v', '1', str(png)], check=False)
    return png


@task('11.05-video')
def t1105v(n):
    lim = LIMIT
    out = MEDIA / '11.05_climb.mp4'
    r = climb_trial(n, round(lim - 0.01, 3), 5.0, video=out)
    home(n, est=False)
    dur = fit_video(out)
    return dict(success=r['success'], decision=r['decision'], file=str(out.relative_to(HERE)), recorded_s=dur,
                size_mb=out.stat().st_size / 1e6), [str(frame_of(out).relative_to(HERE))]


@task('11.05-forced')
def t1105f(n):
    """Break it on purpose: climbs one and two sweep increments above the limit (4 cm x 5, 5 cm x 3) with the decision
    overridden, after the same perceptive approach as 11.05. Compare with the blind sweep of 11.02 (no approach)."""
    real = T.classify
    T.classify = lambda *a, **k: 'traversable'
    out = {}
    try:
        for h, yaws in ((0.04, (0.0, 5.0, -5.0, 10.0, -10.0)), (0.05, (0.0, 5.0, -5.0))):
            tr = [climb_trial(n, h, yd) for yd in yaws]
            for t in tr:
                print(f"  forced h {h} yaw {t['yaw_deg']}: success {t['success']}, tilt max {t['tilt_max_deg']:.1f}, feet z {np.round(t['feet_z_rel'], 3).tolist()}", flush=True)
            out[h] = tr
    finally:
        T.classify = real
    home(n, est=False)
    met = {f'{h * 100:.0f}cm': dict(n=len(tr), n_success=sum(t['success'] for t in tr),
                                    trials=[{k: v for k, v in t.items() if k not in ('t', 'z', 'pitch', 'roll')} for t in tr])
           for h, tr in out.items()}
    return met, [fig_climb(out[0.04], '11.05_forced_4cm', 'forced 4 cm climb')]


@task('11.10-video')
def t1110v(n):
    global VIDEO
    VIDEO = True
    met, figs = t1110(n, name='11.10_video_run', runs=1)        # its own figure and map file: the acceptance run's stay as they are
    out = MEDIA / '11.10_mixed.mp4'
    dur = fit_video(out)
    return dict(reached_goal=met['reached_goal'], time_s=met['time_s'], file=str(out.relative_to(HERE)), recorded_s=dur,
                size_mb=out.stat().st_size / 1e6), [str(frame_of(out, at=0.3).relative_to(HERE))] + figs   # after the bar, patch and block ahead


# ---- main ---------------------------------------------------------------------------------------------------------------------
ORDER = ['11.01', '11.02', '11.03', '11.04', '11.05', '11.06', '11.07', '11.08', '11.09', '11.10']

if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    VIDEO = '--video' in sys.argv
    ids = ORDER if args == ['all'] else args
    if not ids or any(i not in TASKS for i in ids):
        sys.exit(__doc__)
    for d in (RES, FIG, LOGS, MEDIA):
        d.mkdir(exist_ok=True)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit('terminated'))
    rclpy.init()
    node = Bot()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    t_wait = time.time() + 10
    while node.now() == 0 and time.time() < t_wait:
        time.sleep(0.1)
    try:
        for i in ids:
            f, gait = TASKS[i]
            stack(node, gait)
            z_floor(node)                  # calibrate before a task spawns anything: z_floor() clears the world the first time
            t0 = time.time()
            metrics, outputs = f(node)
            if '-' in i:                   # extra experiments and videos: no acceptance test
                (RES / f'{i}.json').write_text(json.dumps(jsonable(dict(id=i, metrics=metrics, outputs=outputs,
                                               command=(f'flock /tmp/go2_render.lock ' if i.endswith('-video') else '') + f'/usr/bin/python3 tasks/s11_perceptive-locomotion/run.py {i}')), indent=2) + '\n')
                print(i, metrics, flush=True)
            else:
                write_result(i, metrics, outputs, time.time() - t0)
    finally:
        node.send(0.0, 0.0)
        ex.shutdown()
        spin.join(5.0)                     # a spin thread still inside rcl at exit aborts the process (terminate called ...)
        node.destroy_node()
        rclpy.try_shutdown()
