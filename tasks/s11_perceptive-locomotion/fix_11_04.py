"""11.04 experiments and the nose-down look: python3 tasks/s11_perceptive-locomotion/fix_11_04.py <experiment>
Imports run.py (nothing in it is changed); experiments register in EXP like run.py's TASKS."""
import json
import math
import os
import pathlib
import signal
import subprocess
import sys
import threading
import time

import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import collections  # noqa: E402
import importlib  # noqa: E402
_m = sys.modules.get('__main__')
R = _m if hasattr(_m, 'final_walk') else importlib.import_module('run')   # run.py as a script: this is its own module, not a second copy
import terrain as T  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from geometry_msgs.msg import Pose  # noqa: E402

EXP = {}


def exp(f):
    EXP[f.__name__] = f
    return f


def pose_msg(pitch=0.0, z=0.0):
    m = Pose()
    m.position.z = float(z)
    m.orientation.y, m.orientation.w = math.sin(pitch / 2), math.cos(pitch / 2)
    return m


def set_pitch(n, pitch, dur=2.5, z=0.0):
    """Publish /body_pose (CHAMP keeps the last message) and keep the zero twist going while the trunk follows."""
    if not hasattr(n, 'pose_pub'):
        n.pose_pub = n.create_publisher(Pose, 'body_pose', 1)
    t0 = n.now()
    while n.now() - t0 < dur:
        n.pose_pub.publish(pose_msg(pitch, z))
        n.send(0.0, 0.0)
        n.sleep(0.05)


def put(n, step, c, lateral=0.0):
    """Teleport the robot to c metres before the edge of `step` (true), facing its normal, and restart the estimation."""
    nn = np.array([math.cos(step[5]), math.sin(step[5])])
    p_edge = np.array(step[:2]) - step[2] / 2 * nn
    b = p_edge - c * nn + lateral * np.array([-nn[1], nn[0]])
    n.teleport(b[0], b[1], step[5])
    n.stand(3.0)
    R.start_est(n)
    n.stand(1.0)


def true_c(n, step):
    g = n.pose_gt()
    nn = np.array([math.cos(step[5]), math.sin(step[5])])
    p_edge = np.array(step[:2]) - step[2] / 2 * nn
    return float((p_edge - np.array(g[1:3])) @ nn), math.degrees(T.wrap(g[6] - step[5])), g


@exp
def pitch_look(n):
    """Detect the step from c = 0.6 and 0.5 m with the trunk pitched nose-down by several angles; compare with the truth."""
    out = []
    R.home(n)
    step = R.place_step_ahead(n, 0.04, 8.0, 1.7, 0.0)
    for c0 in (0.62, 0.50):
        for pit in (0.0, 0.17, 0.3, 0.4):
            set_pitch(n, 0.0, 1.5)
            put(n, step, c0)
            set_pitch(n, pit, 3.0)
            zf = R.z_floor(n)
            s = R.sense(n, lidar=False)
            c, ye, g = true_c(n, step)
            Pl, tilt = T.level(s['P'], zf)
            rr = T.detect_step(s['P'], z_floor=zf)
            r2 = T.detect_step(np.c_[s['P'][:, :2], Pl[:, 2]], z_floor=0.0)
            row = dict(c0=c0, pitch=pit, true_c=c, true_yaw_deg=ye, gt_pitch_deg=math.degrees(g[5]), gt_z=g[3], tilt=tilt,
                       raw=dict(det=bool(rr['detected']), off=rr.get('offset'), yaw=math.degrees(rr.get('yaw', float('nan'))), n_face=rr['n_face'], src=rr['edge_src']),
                       lev=dict(det=bool(r2['detected']), off=r2.get('offset'), yaw=math.degrees(r2.get('yaw', float('nan'))), n_face=r2['n_face'], src=r2['edge_src']))
            print(json.dumps(row), flush=True)
            out.append(row)
    set_pitch(n, 0.0, 2.0)
    return dict(rows=out)


def snap(n):
    g = n.pose_gt()
    o = n.odom()
    return np.array([g[1], g[2], g[6], o[0], o[1], o[2]])


@exp
def unpitch(n):
    """What does pitching the trunk and levelling it again do to the base, on ground truth and on /odom?"""
    out = []
    R.home(n)
    step = R.place_step_ahead(n, 0.04, 8.0, 1.7, 0.0)
    for k, pit in enumerate((0.3, 0.3, 0.3, 0.3, 0.25, 0.25)):
        set_pitch(n, 0.0, 1.0)
        put(n, step, 0.60)
        a = snap(n)
        set_pitch(n, pit, 3.0)
        b = snap(n)
        s = R.sense(n, lidar=False)
        r = T.detect_step(s['P'], z_floor=R.z_floor(n))
        c1, ye1, _ = true_c(n, step)
        set_pitch(n, 0.0, 3.0)
        d = snap(n)
        c2, ye2, _ = true_c(n, step)
        nn = np.array([math.cos(step[5]), math.sin(step[5])])
        row = dict(k=k, pitch=pit, det=bool(r['detected']), off=r.get('offset'), yaw_det=math.degrees(r.get('yaw', float('nan'))),
                   true_c_pitched=c1, true_c_level=c2, yaw_err_pitched=ye1, yaw_err_level=ye2, c_start=true_c(n, step)[0],
                   dgt_along_pitch=float((b[:2] - a[:2]) @ nn), dgt_along_unpitch=float((d[:2] - b[:2]) @ nn),
                   dodom_along_unpitch=float((d[3:5] - b[3:5]) @ nn),
                   dyaw_gt_unpitch=math.degrees(T.wrap(d[2] - b[2])), dyaw_odom_unpitch=math.degrees(T.wrap(d[5] - b[5])))
        print(json.dumps(row), flush=True)
        out.append(row)
    return dict(rows=out)


def ramp_pitch(n, p0, p1, dur):
    """Move the commanded pitch linearly from p0 to p1 over dur s (zero twist throughout)."""
    if not hasattr(n, 'pose_pub'):
        n.pose_pub = n.create_publisher(Pose, 'body_pose', 1)
    t0 = n.now()
    while n.now() - t0 < dur:
        f = (n.now() - t0) / dur
        n.pose_pub.publish(pose_msg(p0 + f * (p1 - p0)))
        n.send(0.0, 0.0)
        n.sleep(0.05)
    n.pose_pub.publish(pose_msg(p1))


@exp
def ramp(n):
    """Same as drift but the pitch is ramped (up 6 s, down 6 s): does the level-again jump of 4 cm and 6 deg go away?"""
    out = []
    R.home(n)
    step = R.place_step_ahead(n, 0.04, 8.0, 1.7, 0.0)
    for dur in (6.0, 12.0):
        set_pitch(n, 0.0, 1.0)
        put(n, step, 0.62)
        for phase, p0, p1 in (('up', 0.0, 0.3), ('hold', 0.3, 0.3), ('down', 0.3, 0.0), ('rest', 0.0, 0.0)):
            d = dur if phase in ('up', 'down') else 2.0
            t0 = n.now()
            for k in range(int(d / 0.5)):
                ramp_pitch(n, p0 + (p1 - p0) * k * 0.5 / d, p0 + (p1 - p0) * (k + 1) * 0.5 / d, 0.5)
                c, ye, g = true_c(n, step)
                o = n.odom()
                row = dict(dur=dur, phase=phase, k=k, c=round(c, 4), yaw_err=round(ye, 2), pitch=round(math.degrees(g[5]), 1),
                           odom=[round(o[0], 3), round(o[1], 3), round(math.degrees(o[2]), 1)])
                print(json.dumps(row), flush=True)
                out.append(row)
    return dict(rows=out)


V = R.V_APP


def walk_time(n, secs, trace=None, v=V, k=R.K_YAW_APP):
    """Walk at v for secs (heading held on the IMU from the start), then stand 1.5 s. Returns the odom heading it held."""
    yaw0 = iy(n).y
    t0 = n.now()
    while n.now() - t0 < secs:
        n.send(v, max(-R.W_MAX, min(R.W_MAX, k * T.wrap(yaw0 - iy(n).y))))
        n.sleep(0.05)
    n.stand(1.5)


@exp
def walkcal(n):
    """Walk-by-time calibration: truth distance along the start heading after walking for T seconds at V_APP and a 1.5 s stand."""
    out = []
    for secs in (1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 2.0, 3.0):
        R.home(n)
        n.stand(1.0)
        g0 = n.pose_gt()
        walk_time(n, secs)
        g1 = n.pose_gt()
        u = np.array([math.cos(g0[6]), math.sin(g0[6])])
        d = np.array([g1[1] - g0[1], g1[2] - g0[2]])
        row = dict(secs=secs, along=float(d @ u), across=float(d[0] * -u[1] + d[1] * u[0]), dyaw=math.degrees(T.wrap(g1[6] - g0[6])))
        print(json.dumps(row), flush=True)
        out.append(row)
    return dict(rows=out)


def ramp_yaw(n, y0, y1, dur):
    if not hasattr(n, 'pose_pub'):
        n.pose_pub = n.create_publisher(Pose, 'body_pose', 1)
    t0 = n.now()
    while n.now() - t0 < dur:
        y = y0 + (y1 - y0) * (n.now() - t0) / dur
        m = Pose()
        m.orientation.z, m.orientation.w = math.sin(y / 2), math.cos(y / 2)
        n.pose_pub.publish(m)
        n.send(0.0, 0.0)
        n.sleep(0.05)
    m = Pose()
    m.orientation.z, m.orientation.w = math.sin(y1 / 2), math.cos(y1 / 2)
    n.pose_pub.publish(m)


@exp
def yawtrim(n):
    """Trunk yaw by /body_pose with the feet planted: truth heading change and base displacement per commanded yaw, /odom's heading change."""
    out = []
    R.home(n)
    for y in (0.05, 0.1, 0.2, -0.05, -0.1, -0.2, 0.1, -0.1):
        n.stand(1.0)
        a = snap(n)
        ramp_yaw(n, 0.0, y, 2.0)
        n.stand(1.5)
        b = snap(n)
        ramp_yaw(n, y, 0.0, 2.0)
        n.stand(1.5)
        c = snap(n)
        u = np.array([math.cos(a[2]), math.sin(a[2])])
        row = dict(cmd_deg=math.degrees(y), dyaw_gt=math.degrees(T.wrap(b[2] - a[2])), dyaw_odom=math.degrees(T.wrap(b[5] - a[5])),
                   dxy_gt_cm=[round(float(v) * 100, 2) for v in ((b[:2] - a[:2]) @ u, (b[:2] - a[:2]) @ np.array([-u[1], u[0]]))],
                   dyaw_back_gt=math.degrees(T.wrap(c[2] - a[2])), dxy_back_cm=round(float(np.hypot(*(c[:2] - a[:2]))) * 100, 2))
        print(json.dumps(row), flush=True)
        out.append(row)
    return dict(rows=out)


@exp
def drift(n):
    """gt along-normal position and yaw error every 0.5 s while the trunk pitches and levels again (and a detection in between)."""
    R.home(n)
    step = R.place_step_ahead(n, 0.04, 8.0, 1.7, 0.0)
    nn = np.array([math.cos(step[5]), math.sin(step[5])])
    out = []
    set_pitch(n, 0.0, 1.0)
    put(n, step, 0.62)
    for phase, pit in (('level', 0.0), ('pitch', 0.3), ('level', 0.0)):
        for k in range(8):
            set_pitch(n, pit, 0.5)
            c, ye, g = true_c(n, step)
            row = dict(phase=phase, t=round(n.now(), 1), c=round(c, 4), yaw_err=round(ye, 2), z=round(g[3], 3), pitch=round(math.degrees(g[5]), 1))
            if phase == 'pitch' and k == 5:
                s = R.sense(n, lidar=False)
                r = T.detect_step(s['P'], z_floor=R.z_floor(n))
                c, ye, g = true_c(n, step)
                row.update(det_off=r.get('offset'), det_yaw=math.degrees(r.get('yaw', float('nan'))), c_after=round(c, 4))
            print(json.dumps(row), flush=True)
            out.append(row)
    return dict(rows=out)


TRIM_GAIN = 1.07       # true heading change per radian of /body_pose yaw (results/11.04_fix_yawtrim.json: 1.03 to 1.09)


def iy(n):
    """The IMU heading of node n (one subscription per node)."""
    if not hasattr(n, 'imu_yaw'):
        n.imu_yaw = ImuYaw(n)
        time.sleep(0.5)
    return n.imu_yaw


def pose_py(pitch, yaw):
    """Pose message with the trunk pitched nose-down by `pitch` and yawed by `yaw` (rad), as CHAMP's /body_pose reads it."""
    m = Pose()
    cy, sy, cz, sz = math.cos(pitch / 2), math.sin(pitch / 2), math.cos(yaw / 2), math.sin(yaw / 2)
    m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = cz * cy, -sz * sy, cz * sy, sz * cy
    return m


def trunk_to(n, pitch=None, yaw=None, dur=2.0):
    """Ramp the trunk pose (pitch, yaw) linearly to the target over dur s with the zero twist going; n.trunk keeps the state."""
    if not hasattr(n, 'pose_pub'):
        n.pose_pub = n.create_publisher(Pose, 'body_pose', 1)
    p0, y0 = getattr(n, 'trunk', (0.0, 0.0))
    p1 = p0 if pitch is None else pitch
    y1 = y0 if yaw is None else yaw
    t0 = n.now()
    while n.now() - t0 < dur:
        f = (n.now() - t0) / dur
        n.pose_pub.publish(pose_py(p0 + f * (p1 - p0), y0 + f * (y1 - y0)))
        n.send(0.0, 0.0)
        n.sleep(0.05)
    n.pose_pub.publish(pose_py(p1, y1))
    n.trunk = (p1, y1)


def hold_pose(n):
    if hasattr(n, 'pose_pub'):
        n.pose_pub.publish(pose_py(*getattr(n, 'trunk', (0.0, 0.0))))


class keepalive:
    """Publish the zero twist and the trunk pose at 20 Hz from a thread while the main thread is blocked (sensing)."""

    def __init__(self, n):
        self.n = n

    def __enter__(self):
        self.on = True

        def loop():
            while self.on:
                hold_pose(self.n)
                self.n.send(0.0, 0.0)
                time.sleep(0.05)
        self.th = threading.Thread(target=loop, daemon=True)
        self.th.start()

    def __exit__(self, *a):
        self.on = False
        self.th.join(1.0)


def trim_yaw(n, yaw_ref, tol=math.radians(0.3), iters=4):
    """Turn the trunk on its planted feet (/body_pose yaw: the base moves under 0.6 cm, results/11.04_fix_yawtrim.json) until
    the IMU heading is within tol of yaw_ref. A turn by walking slides the base back by up to 5.9 cm (README 11.04)."""
    n.stand(0.3)
    for _ in range(iters):
        e = T.wrap(yaw_ref - iy(n).y)
        if abs(e) < tol:
            break
        trunk_to(n, yaw=getattr(n, 'trunk', (0.0, 0.0))[1] + e / TRIM_GAIN, dur=2.0)
        n.stand(1.0)
    return T.wrap(yaw_ref - iy(n).y)


def untrim(n):
    """Trunk back to level and to the feet's heading (before a teleport)."""
    if any(abs(v) > 1e-4 for v in getattr(n, 'trunk', (0.0, 0.0))):
        trunk_to(n, 0.0, 0.0, 1.0)
        n.stand(0.5)


def feet_front(n):
    return n.feet()[:2, :2].mean(0)


class JointTap:
    """/joint_states at 250 Hz: the gait phase from the front thigh angles. The walk is counted in gait events, not in seconds: an event is
    a front thigh angle falling through ANGLE (one every 0.25 s of simulated time, the left and the right front leg alternate), so the
    walk is stopped on a phase of the gait, where the base slides on by the same amount every time. reset(stop_at) zeroes the count; the
    callback itself sends the zero twist at the stop_at-th event (the stop is not delayed by the 20 Hz loop), sets stopped and t_stop
    (simulated stamp of the joint message) and keeps counting events in count."""
    JOINTS = ('lf_upper_leg_joint', 'rf_upper_leg_joint')
    ANGLE = 1.15       # rad, in the middle of the 0.14 rad swing flank (the swing peak is 1.29, the stance level 0.97 to 1.05)
    REFRACTORY = 0.3   # s: one leg's thigh cannot fall through ANGLE twice within a stride (0.5 s); a chatter at the crossing counted twice stopped one event early (-1.7 cm)

    def __init__(self, n):
        from sensor_msgs.msg import JointState
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        self.n, self.prev, self.last, self.stop_at, self.stopped, self.t_stop, self.count = n, {}, {}, None, False, None, 0
        n.create_subscription(JointState, 'joint_states', self.on_js, QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT))

    def reset(self, stop_at=None):
        self.stop_at, self.stopped, self.t_stop, self.count = stop_at, False, None, 0

    def on_js(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        for j in self.JOINTS:
            if j not in m.name:
                continue
            th = m.position[m.name.index(j)]
            p = self.prev.get(j)
            self.prev[j] = th
            if p is not None and p > self.ANGLE >= th and t - self.last.get(j, -1.0) > self.REFRACTORY:
                self.last[j] = t
                self.count += 1
                if self.stop_at is not None and self.count >= self.stop_at and not self.stopped:
                    self.n.send(0.0, 0.0)
                    self.stopped, self.t_stop = True, t


def tap(n):
    if not hasattr(n, 'joint_tap'):
        n.joint_tap = JointTap(n)
        time.sleep(0.5)
    return n.joint_tap


@exp
def evcount(n):
    """Walk at V_APP from standing at home until the N-th gait event (EV_N = '20,30,40,...'), 1.5 s stand, trunk trim: front-foot displacement
    against the number of events and against the simulated walking time, with the simulated seconds per wall second of the walk."""
    jt = tap(n)
    out = []
    lst = [int(x) for x in os.environ.get('EV_N', '40').split(',')]
    v = float(os.environ.get('EV_V', V))
    for k in range(int(os.environ.get('EV_REP', 3)) * len(lst)):
        N = lst[k % len(lst)]
        untrim(n)
        yl = [float(x) for x in os.environ.get('EV_YAW', '0').split(',')]
        R.home(n, yaw=math.radians(yl[(k // len(lst)) % len(yl)]))      # the start heading in the world, set by the teleport
        n.stand(1.0)
        if os.environ.get('EV_TURN'):                 # approach-like start: a turn by walking, then a detection while standing
            R.turn_to(n, n.odom()[2] + math.radians(float(os.environ['EV_TURN'])))
            R.detect(n)
            n.stand(float(os.environ.get('EV_SETTLE', 0.0)))
        g0, f0, yaw0 = n.pose_gt(), feet_front(n), iy(n).y
        n.feet0 = n.feet()
        jt.reset(N)
        ts, tw = n.now(), time.time()
        while not jt.stopped and n.now() - ts < 0.3 * N + 3.0:
            if os.environ.get('EV_LOOP'):             # the loop of final_walk_v10: /odom and the ground truth read every cycle
                n.odom(), n.pose_gt()
            n.send(v, max(-R.W_MAX, min(R.W_MAX, R.K_YAW_APP * T.wrap(yaw0 - iy(n).y))))
            n.sleep(0.02)
        jt.reset()
        walked, wall = (jt.t_stop or n.now()) - ts, time.time() - tw
        n.send(0.0, 0.0)
        n.stand(1.5)
        trim_yaw(n, yaw0)
        g2, f2 = n.pose_gt(), feet_front(n)
        u = np.array([math.cos(g0[6]), math.sin(g0[6])])
        row = dict(N=N, v_cmd=v, walked_s=walked, rtf=walked / wall, front=float((f2 - f0) @ u), base=float(np.array([g2[1] - g0[1], g2[2] - g0[2]]) @ u),
                   lat=float(np.array([g2[1] - g0[1], g2[2] - g0[2]]) @ np.array([-u[1], u[0]])), foot0=float((f0 - np.array(g0[1:3])) @ u), roll0=math.degrees(g0[4]), pitch0=math.degrees(g0[5]), z0=g0[3],
                   feet0=(((n.feet0[:, :2] - np.array(g0[1:3])) @ np.array([[u[0], -u[1]], [u[1], u[0]]])).round(4).tolist()), foot1=float((f2 - np.array(g2[1:3])) @ u), yaw0_deg=math.degrees(T.wrap(g0[6] - yaw0)))
        print(json.dumps(row), flush=True)
        out.append(row)
    untrim(n)
    return dict(rows=out)


@exp
def walkvar(n):
    """Scatter of the walk itself: WV_N walks of WV_SECS s (default 12 of 8.0 s) from standing at home, 1.5 s stand, trunk trim; front-foot displacement
    along the start heading, the sim/wall time ratio and the steady speed (truth, 1 s to the end of the walk)."""
    import os
    out = []
    lst = [float(x) for x in os.environ.get('WV_SECS', '8.0').split(',')]
    for k in range(int(os.environ.get('WV_N', 12))):
        secs = lst[k % len(lst)]
        untrim(n)
        R.home(n)
        n.stand(1.0)
        g0, f0, yaw0 = n.pose_gt(), feet_front(n), iy(n).y
        tw, ts = time.time(), n.now()
        tr = []
        t0 = n.now()
        while n.now() - t0 < secs:
            n.send(V, max(-R.W_MAX, min(R.W_MAX, R.K_YAW_APP * T.wrap(yaw0 - iy(n).y))))
            g = n.pose_gt()
            tr.append((n.now() - t0, g[1], g[2]))
            n.sleep(0.05)
        rtf = (n.now() - ts) / (time.time() - tw)
        n.stand(1.5)
        trim_yaw(n, yaw0)
        g2, f2 = n.pose_gt(), feet_front(n)
        u = np.array([math.cos(g0[6]), math.sin(g0[6])])
        tr = np.array(tr)
        m = tr[:, 0] > 2.0
        sp = np.polyfit(tr[m, 0], (tr[m, 1:3] - tr[0, 1:3]) @ u, 1)     # steady line: speed, and where it cuts t = 0
        base = float(np.array([g2[1] - g0[1], g2[2] - g0[2]]) @ u)
        row = dict(secs=secs, front=float((f2 - f0) @ u), base=base, v=float(sp[0]), start_off=float(sp[1]), end_extra=base - float(np.polyval(sp, secs)),
                   rtf=rtf)
        print(json.dumps(row), flush=True)
        out.append(row)
    untrim(n)
    f = np.array([r['front'] for r in out])
    print(f'front mean {f.mean() * 100:.2f} cm sd {f.std(ddof=1) * 100:.2f} cm', flush=True)
    return dict(rows=out, front_mean=float(f.mean()), front_sd=float(f.std(ddof=1)))


@exp
def walkcal2(n):
    """Front-foot displacement along the start heading after walk-by-time T, 1.5 s stand and yaw trim, from standing."""
    out = []
    for secs in (6.5, 7.0, 7.5, 8.0, 8.5, 9.0, 6.5, 7.0, 7.5, 8.0, 8.5, 9.0):
        untrim(n)
        R.home(n)
        n.stand(1.0)
        g0 = n.pose_gt()
        f0 = feet_front(n)
        yaw0 = iy(n).y
        walk_time(n, secs)
        g1 = n.pose_gt()
        f1 = feet_front(n)
        e_pre = math.degrees(T.wrap(g1[6] - g0[6]))
        res = trim_yaw(n, yaw0)
        g2 = n.pose_gt()
        f2 = feet_front(n)
        u = np.array([math.cos(g0[6]), math.sin(g0[6])])
        row = dict(secs=secs, front=float((f1 - f0) @ u), front_trim=float((f2 - f0) @ u), base=float(np.array([g2[1] - g0[1], g2[2] - g0[2]]) @ u),
                   dyaw_pre=e_pre, dyaw_post=math.degrees(T.wrap(g2[6] - g0[6])), odom_res_deg=math.degrees(res))
        print(json.dumps(row), flush=True)
        out.append(row)
    untrim(n)
    return dict(rows=out)


CAL = yaml.safe_load((HERE / 'params/11.04_walk_cal.yaml').read_text()) if (HERE / 'params/11.04_walk_cal.yaml').exists() else {}


def final_walk_v9(n, r, d_stop, trace=None):
    """Last, blind walk by time. The front feet have to move D = offset - FOOT_X - d_stop along the detected normal; the walk at
    V_APP with the heading held on the IMU lasts (D - a) / b seconds (a, b: the calibration of the front feet's displacement
    against walking time, params/11.04_walk_cal.yaml), then 1.5 s stand, then the trunk is turned on the planted feet to the
    heading reference. /odom is read only for a safety stop (D + 20 cm); its distance (3 to 13 cm error over
    0.75 m from standing, README 11.04) is not used. Returns (D, the heading reference, odom progress, seconds walked)."""
    o0 = n.odom()
    yaw_ref = T.wrap(iy(n).y + r['yaw'])
    nn = np.array([math.cos(o0[2] + r['yaw']), math.sin(o0[2] + r['yaw'])])
    D = r['offset'] - T.FOOT_X - d_stop
    secs = max(0.0, (D - CAL['a']) / CAL['b'])
    prog = lambda p: float((np.array(p[:2]) - np.array(o0[:2])) @ nn)  # noqa: E731
    tr = lambda: trace.append((n.now(), *n.odom(), *(lambda g: (g[1], g[2], g[6]))(n.pose_gt()))) if trace is not None else None  # noqa: E731
    t0 = n.now()
    while n.now() - t0 < secs:
        p = n.odom()
        tr()
        if prog(p) > D + 0.20:
            break
        n.send(R.V_APP, max(-R.W_MAX, min(R.W_MAX, R.K_YAW_APP * T.wrap(yaw_ref - iy(n).y))))
        n.sleep(0.05)
    t1 = n.now()
    while n.now() - t1 < 1.5:
        n.send(0.0, 0.0)
        tr()
        n.sleep(0.05)
    res = trim_yaw(n, yaw_ref)
    return D, yaw_ref, prog(n.odom()), n.now() - t0, math.degrees(res)


def approach_v9(n, log, d_stop=None, walk=None):
    """R.approach (detect, walk to the pre-pose 1.0 m before the edge, detect, square up on the detection) with the last walk
    replaced by final_walk_v9 (or by `walk`, same arguments and return values: approach_v10 passes final_walk_v10)."""
    d_stop = R.D_STOP if d_stop is None else d_stop
    walk = walk or final_walk_v9
    s, r = R.detect(n)
    if not r['detected']:
        return dict(ok=False, reason='no step detected')
    out = dict(first=dict(h=r['height'], offset=r['offset'], yaw_deg=math.degrees(r['yaw'])))
    e0, yaw0 = R.edge_in_odom(r, s['pose_odom'])
    pre = e0 - R.PRE * np.array([math.cos(yaw0), math.sin(yaw0)])
    out['pre_phase'] = R.go_to_pose(n, (pre[0], pre[1], yaw0))
    s, r = R.detect(n)
    if not r['detected']:
        return dict(out, ok=False, reason='step lost at the pre-pose')
    out['second'] = dict(offset=r['offset'], yaw_deg=math.degrees(r['yaw']))
    for k in range(2):
        if abs(r['yaw']) < math.radians(1.5):
            break
        R.turn_to(n, n.odom()[2] + r['yaw'])
        s, r = R.detect(n)
        if not r['detected']:
            return dict(out, ok=False, reason='step lost while turning')
        out[f'turn{k + 1}'] = dict(offset=r['offset'], yaw_deg=math.degrees(r['yaw']))
    log['pre_walk_gt'] = n.pose_gt()
    D, yaw, prog_odom, secs, res_deg = walk(n, r, d_stop, trace=log.setdefault('final_walk', []))
    log['post_walk_gt'], log['post_walk_odom'] = n.pose_gt(), n.odom()
    out.update(ok=True, h=r['height'], sigma_h=r['sigma_h'], last_offset=r['offset'], last_yaw_deg=math.degrees(r['yaw']), walked=None,
               believed_front_dist=d_stop, yaw_odom=yaw, walk_secs=secs, **getattr(n, 'walk_info', {}), odom_progress=prog_odom, odom_front_dist=r['offset'] - T.FOOT_X - prog_odom,
               trim_residual_deg=res_deg, trunk_yaw_deg=math.degrees(getattr(n, 'trunk', (0.0, 0.0))[1]))
    return out


CAL10 = yaml.safe_load((HERE / 'params/11.04_walk_cal_v10.yaml').read_text()) if (HERE / 'params/11.04_walk_cal_v10.yaml').exists() else {}


def final_walk_v10(n, r, d_stop, trace=None):
    """Last, blind walk, counted in gait events. The front feet have to move D = offset - FOOT_X - d_stop along the detected normal. They
    move a + c N after N events when the zero twist is sent at the N-th event (params/11.04_walk_cal_v10.yaml: a the start offset, c the
    displacement per event, 0.25 s of gait), so N is the whole number nearest to (D - a) / c and the commanded speed is scaled by
    (D - a) / (c N) (within 2 % of V_APP) to take up the rest. Stopping on a gait phase and not on a time is what removes the scatter of
    the stop (README 11.04). Heading held on the IMU as before; /odom only for a safety stop at D + 0.20 m. Then 1.5 s stand and the trunk
    trim. Returns (D, heading reference, odom progress, seconds walked, trim residual)."""
    jt = tap(n)
    o0 = n.odom()
    yaw_ref = T.wrap(iy(n).y + r['yaw'])
    nn = np.array([math.cos(o0[2] + r['yaw']), math.sin(o0[2] + r['yaw'])])
    D = r['offset'] - T.FOOT_X - d_stop
    N = max(1, round((D - CAL10['a']) / CAL10['c']))
    v = R.V_APP * (D - CAL10['a']) / (N * CAL10['c']) if CAL10.get('scale', True) else R.V_APP
    prog = lambda p: float((np.array(p[:2]) - np.array(o0[:2])) @ nn)  # noqa: E731
    tr = lambda: trace.append((n.now(), *n.odom(), *(lambda g: (g[1], g[2], g[6]))(n.pose_gt()))) if trace is not None else None  # noqa: E731
    jt.reset(N)
    t0, w0 = n.now(), time.time()
    while not jt.stopped and n.now() - t0 < 0.3 * N + 3.0:
        p = n.odom()
        tr()
        if prog(p) > D + 0.20:
            break
        n.send(v, max(-R.W_MAX, min(R.W_MAX, R.K_YAW_APP * T.wrap(yaw_ref - iy(n).y))))
        n.sleep(0.02)
    jt.reset()
    walked, wall = (jt.t_stop or n.now()) - t0, time.time() - w0
    n.send(0.0, 0.0)
    t1 = n.now()
    while n.now() - t1 < 1.5:
        n.send(0.0, 0.0)
        tr()
        n.sleep(0.05)
    res = trim_yaw(n, yaw_ref)
    n.walk_info = dict(n_events=N, v_cmd=v, sim_per_wall=walked / wall)
    return D, yaw_ref, prog(n.odom()), walked, math.degrees(res)


def approach_v10(n, log, d_stop=None):
    return approach_v9(n, log, d_stop, walk=final_walk_v10)


SIM_MARK = 'raised-11.04'
WORLD_1104 = HERE / 'worlds/s11_arena_11_04.world'       # s11_arena.world with ODE's cone friction model


def ensure_sim(n):
    """Run 11.04 on the simulator of launch/sim_11_04.launch.py and worlds/s11_arena_11_04.world (the course robot with maxVel 100 on the foot links, the course arena with the cone friction model; README 11.04): restart
    the stack on it unless it is up already. The marker in LOGS/stack.txt is not 'raised', so the next task's stack() restarts the course
    simulator. Same steps as run.stack()."""
    mark = R.LOGS / 'stack.txt'
    alive = time.time() - n.t_wall < 2.0
    if mark.exists() and mark.read_text().strip() == SIM_MARK and alive:
        if not R.tf_ok(n):
            R.start_est(n)
        return
    print('starting the simulator of launch/sim_11_04.launch.py and estimation', flush=True)
    R.stop_est()
    subprocess.run(['bash', 'scripts/stop.sh'], cwd=R.ROOT)
    port = os.environ.get('GAZEBO_MASTER_URI', 'http://localhost:11345').rsplit(':', 1)[1]
    R.wait_for(lambda: not R.sh_ok(f'ss -ltn | grep -q ":{port} "'), 60, 'the Gazebo port to be free')
    R.LOGS.mkdir(exist_ok=True)
    subprocess.Popen(['ros2', 'launch', str(HERE / 'launch/sim_11_04.launch.py'), f'gait:={R.GAITS["raised"]}', f'world:={WORLD_1104}'],
                     cwd=R.ROOT, stdout=open(R.LOGS / 'sim.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    with n.lock:
        n.gt.clear()
    n.spawned.clear()
    R.STACK['z_floor'] = None
    R.wait_for(lambda: n.tf.clear() or (bool(n.gt) and n.links is not None), 300, '/odom_gt and link states')
    R.wait_for(lambda: R.sh_ok('ros2 param get /quadruped_controller_node gait.swing_height | grep -q 0.08'), 90, 'CHAMP params')
    n.stand(4.0)
    R.start_est(n)
    mark.write_text(SIM_MARK)
    R.z_floor(n)


@exp
def task(n):
    """The acceptance run of 11.04 (run.py's t1104: approach_v10 on the simulator of sim_11_04.launch.py) with this file's private LOGS; its
    result is results/11.04.json and a copy results/11.04_v10_run<k>.json."""
    f, _ = R.TASKS['11.04']
    t0 = time.time()
    m, o = f(n)
    if os.environ.get('DEV'):                        # a calibration run: result file only, not 11.04.json and not the pool
        k = 1
        while (R.RES / f'11.04_v10_dev{k}.json').exists():
            k += 1
        (R.RES / f'11.04_v10_dev{k}.json').write_text(json.dumps(R.jsonable(dict(id='11.04', metrics=m, outputs=o)), indent=1) + '\n')
        return dict(copy=f'11.04_v10_dev{k}.json')
    k = 1
    while (R.RES / f'11.04_v10_run{k}.json').exists():
        k += 1
    res = R.write_result('11.04', m, o, time.time() - t0)
    (R.RES / f'11.04_v10_run{k}.json').write_text((R.RES / '11.04.json').read_text())
    return dict(status=res['status'], copy=f'11.04_v10_run{k}.json')


S07 = HERE.parent / 's07_state-estimation'


class LegOdom:
    """Distance walked from the stance legs, integrated online (stage 7.03 model: the foot is a sphere of the URDF radius that
    rolls on the floor, the stance pair is the trot diagonal whose feet are lower). Reads /joint_states and /imu/data; no
    ground truth. progress = forward displacement of the base in the level frame since reset()."""

    def __init__(self, n):
        import importlib.util
        from sensor_msgs.msg import Imu, JointState
        from std_msgs.msg import String
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        sys.path.insert(0, str(S07))
        import estimation as es
        sp = importlib.util.spec_from_file_location('fix_7_03', S07 / 'fix_7_03.py')
        f703 = importlib.util.module_from_spec(sp)
        sp.loader.exec_module(f703)
        self.legs = es.legs()
        got = []
        n.create_subscription(String, 'robot_description', lambda m: got.append(m.data),
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        t0 = time.time()
        while not got and time.time() - t0 < 20:
            time.sleep(0.05)
        self.chains = self.legs.leg_chains(got[0])
        self.radius = f703.foot_radius(got[0])
        be = QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.w, self.rp, self.prev, self.progress, self.on = np.zeros(3), (0.0, 0.0), None, 0.0, False
        self.js, self.imu, self.names, self.n_js = collections.deque(), collections.deque(), None, 0
        n.create_subscription(Imu, 'imu/data', self.on_imu, be)
        n.create_subscription(JointState, 'joint_states', self.on_js, be)

    def reset(self):
        self.on = False
        self.js.clear()
        self.progress, self.prev, self.n_js = 0.0, None, 0
        self.on = True

    def on_imu(self, m):                    # callbacks only store: the arithmetic runs in update(), in the control thread
        q = m.orientation
        self.imu.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z]),
                         R.rpy(q.x, q.y, q.z, q.w)[:2]))

    def on_js(self, m):
        if self.on:
            if self.names is None:
                self.names = {nm: i for i, nm in enumerate(m.name)}
            self.js.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, np.array(m.position)))

    def update(self):
        """Integrate every stored joint-state sample; returns the progress in metres."""
        while self.js:
            t, pos = self.js.popleft()
            while self.imu and self.imu[0][0] <= t:
                _, self.w, self.rp = self.imu.popleft()
            q = {leg: np.array([pos[self.names[f'{leg}_{p}_joint']] for p in ('hip', 'upper_leg', 'lower_leg')]) for leg in self.legs.LEGS}
            self.step(t, q)
        return self.progress

    def step(self, t, q):
        P = np.stack([self.legs.foot_and_jacobian(self.chains[leg], q[leg])[0] for leg in self.legs.LEGS])
        if self.prev is not None and 0 < t - self.prev[0] < 0.05:
            dt = t - self.prev[0]
            Wf = np.zeros((4, 3))
            for k, leg in enumerate(self.legs.LEGS):
                Rm, ax = np.eye(3), []
                for (off, axis), qi in zip(self.chains[leg][0], q[leg]):
                    ax.append(Rm @ axis)
                    Rm = Rm @ self.legs.rot(axis, qi)
                Wf[k] = self.w + np.stack(ax, 1) @ ((q[leg] - self.prev[2][leg]) / dt)
            roll, pitch = self.rp
            up = np.array([-math.sin(pitch), math.sin(roll) * math.cos(pitch), math.cos(roll) * math.cos(pitch)])
            vrol = -np.cross(self.w, P) - (P - self.prev[1]) / dt + np.cross(Wf, self.radius * up)
            first = (P[0, 2] + P[3, 2]) < (P[1, 2] + P[2, 2])
            v = vrol[[0, 3]].mean(0) if first else vrol[[1, 2]].mean(0)
            fwd = np.array([math.cos(pitch), math.sin(pitch) * math.sin(roll), math.sin(pitch) * math.cos(roll)])
            self.progress += float(fwd @ v) * dt
            self.n_js += 1
        self.prev = (t, P, q)


@exp
def walkcal3(n):
    """Leg-odometry distance against the true displacement of the front feet, for walk-by-time T (then 1.5 s stand, trunk trim)."""
    lo = LegOdom(n)
    out = []
    for secs in (0.0, 3.0, 4.5, 6.0, 7.5, 3.5, 5.0, 6.5, 4.0, 5.5, 7.0, 4.5, 6.0, 7.5, 3.0, 5.0, 7.0):
        untrim(n)
        R.home(n)
        n.stand(1.0)
        g0, f0, yaw0 = n.pose_gt(), feet_front(n), n.odom()[2]
        lo.reset()
        t0 = n.now()
        while n.now() - t0 < secs:
            n.send(V, max(-R.W_MAX, min(R.W_MAX, R.K_YAW_APP * T.wrap(yaw0 - n.odom()[2]))))
            n.sleep(0.05)
            lo.update()
        p_walk = lo.update()
        n.stand(1.5)
        p_stand = lo.update()
        trim_yaw(n, yaw0)
        lo.update()
        g2, f2 = n.pose_gt(), feet_front(n)
        u = np.array([math.cos(g0[6]), math.sin(g0[6])])
        row = dict(secs=secs, p_walk=p_walk, p_stand=p_stand, p_end=lo.progress, n_js=lo.n_js, front=float((f2 - f0) @ u),
                   base=float(np.array([g2[1] - g0[1], g2[2] - g0[2]]) @ u))
        print(json.dumps(row), flush=True)
        out.append(row)
    untrim(n)
    return dict(rows=out)


class ImuYaw:
    """Heading from /imu/data's orientation (latest sample), as a difference to the value at reset()."""

    def __init__(self, n):
        from sensor_msgs.msg import Imu
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        self.y, self.y0, self.gz = 0.0, None, 0.0
        n.create_subscription(Imu, 'imu/data', self.cb, QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))

    def cb(self, m):
        q = m.orientation
        self.y = R.rpy(q.x, q.y, q.z, q.w)[2]
        self.gz = m.angular_velocity.z

    def reset(self):
        self.y0 = self.y

    def yaw(self):
        return T.wrap(self.y - self.y0)


@exp
def imuyaw(n):
    """Does the IMU heading follow the true heading over a walk, better than /odom?"""
    iy = ImuYaw(n)
    out = []
    for secs in (6.0, 6.0, 6.0):
        untrim(n)
        R.home(n)
        n.stand(1.0)
        iy.reset()
        g0, o0 = n.pose_gt(), n.odom()
        for _ in range(int(secs / 0.05)):
            n.send(V, max(-R.W_MAX, min(R.W_MAX, R.K_YAW_APP * T.wrap(-iy.yaw()))))
            n.sleep(0.05)
        n.stand(1.5)
        g1, o1 = n.pose_gt(), n.odom()
        row = dict(secs=secs, gt=math.degrees(T.wrap(g1[6] - g0[6])), imu=math.degrees(iy.yaw()), odom=math.degrees(T.wrap(o1[2] - o0[2])))
        print(json.dumps(row), flush=True)
        out.append(row)
    return dict(rows=out)


def put2(n, step, c):
    """Teleport to c metres before the edge, facing its normal (no estimation restart: for the look experiments only)."""
    nn = np.array([math.cos(step[5]), math.sin(step[5])])
    b = np.array(step[:2]) - step[2] / 2 * nn - c * nn
    n.teleport(b[0], b[1], step[5])
    n.stand(3.0)


@exp
def look2(n):
    """Pitched look: riser detection against the truth for a grid of (true c, pitch), 4 cm and 10 cm steps, level again between."""
    out = []
    R.home(n)
    for h in (0.04, 0.10):
        step = R.place_step_ahead(n, h, 8.0, 1.7, 0.0)
        for pit in (0.35, 0.45):
            for c0 in (0.52, 0.56, 0.60, 0.64):
                ramp_pitch(n, 0.0, 0.0, 0.5)
                put2(n, step, c0)
                ramp_pitch(n, 0.0, pit, 5.0)
                n.stand(1.0)
                c, ye, g = true_c(n, step)
                s = R.sense(n, lidar=False)
                r = T.detect_step(s['P'], z_floor=R.z_floor(n))
                c2, ye2, g2 = true_c(n, step)
                row = dict(h=h, pitch=pit, c0=c0, c_gt=c, c_gt_after=c2, yaw_gt=ye, det=bool(r['detected']), off=r.get('offset'),
                           yaw_det=math.degrees(r.get('yaw', float('nan'))), src=r['edge_src'], n_face=r['n_face'])
                print(json.dumps(row), flush=True)
                out.append(row)
                ramp_pitch(n, pit, 0.0, 5.0)
    return dict(rows=out)


PITCH_LOOK = 0.35      # rad, nose-down pitch of the trunk for the close look (results/11.04_fix_look2.json: riser seen from c >= 0.55 m)


def stand_hold(n, secs):
    t0 = n.now()
    while n.now() - t0 < secs:
        hold_pose(n)
        n.send(0.0, 0.0)
        n.sleep(0.05)


def walk_hold(n, secs, yaw_ref, v=V):
    t0 = n.now()
    while n.now() - t0 < secs:
        hold_pose(n)
        n.send(v, max(-R.W_MAX, min(R.W_MAX, R.K_YAW_APP * T.wrap(yaw_ref - iy(n).y))))
        n.sleep(0.05)


def look(n):
    """Detect the step with the trunk pitched; the zero twist and the pose go on from a thread while the detection runs."""
    with keepalive(n):
        s = R.sense(n, lidar=False)
        r = T.detect_step(s['P'], z_floor=R.z_floor(n))
    return r


@exp
def lookwalk(n):
    """From c0 before the edge: pitch the trunk, look, walk pitched for T s, stand, level the trunk. Records what the detection said
    and where the front feet ended (true), to fit front_dist = c_det - K - b * T."""
    out = []
    R.home(n, est=False)
    iy(n)
    for h, c0, secs in ((0.04, 0.60, 2.0), (0.04, 0.64, 2.5), (0.10, 0.68, 3.0), (0.04, 0.62, 2.7), (0.10, 0.60, 2.5), (0.04, 0.68, 3.5),
                        (0.04, 0.64, 3.0), (0.10, 0.62, 2.7), (0.04, 0.60, 3.0), (0.10, 0.68, 3.5), (0.04, 0.62, 2.7), (0.10, 0.64, 2.5)):
        untrim(n)
        R.home(n, est=False)
        step = R.place_step_ahead(n, h, 8.0, 1.7, 0.0)
        put2(n, step, c0)
        trunk_to(n, PITCH_LOOK, 0.0, 5.0)
        stand_hold(n, 1.0)
        c_a, ye_a, _ = true_c(n, step)
        r = look(n)
        c_b, ye_b, _ = true_c(n, step)
        f0 = feet_front(n)
        g0 = n.pose_gt()
        if not r['detected']:
            out.append(dict(h=h, c0=c0, detected=False))
            continue
        yaw_ref = T.wrap(iy(n).y + r['yaw'])
        walk_hold(n, secs, yaw_ref)
        stand_hold(n, 1.5)
        g1 = n.pose_gt()
        e_pitched = R.front_foot_error(n, step)
        trunk_to(n, 0.0, None, 6.0)
        stand_hold(n, 1.0)
        e = R.front_foot_error(n, step)
        row = dict(h=h, c0=c0, secs=secs, c_det=r['offset'], c_gt_at_look=c_a, c_gt_after_look=c_b, yaw_det=math.degrees(r['yaw']), yaw_gt=ye_a,
                   front_pitched=e_pitched['front_dist'], front=e['front_dist'], yaw_err_end=e['yaw_err_deg'],
                   dfront=float((feet_front(n) - f0) @ np.array([math.cos(step[5]), math.sin(step[5])])))
        print(json.dumps(row), flush=True)
        out.append(row)
    untrim(n)
    return dict(rows=out)


@exp
def legtest(n):
    """Leg odometry against the truth over short walks (no estimation restart), with the sample rate per simulated second."""
    lo = LegOdom(n)
    out = []
    R.home(n, est=False)
    for secs in (3.0, 3.0, 6.0, 6.0, 4.5, 4.5, 7.5, 7.5):
        stand_hold(n, 2.0)
        g0, f0, yaw0 = n.pose_gt(), feet_front(n), iy(n).y
        lo.reset()
        ts, tw = n.now(), time.time()
        walk_hold(n, secs, yaw0)
        p_walk = lo.update()
        stand_hold(n, 1.5)
        p_end = lo.update()
        dt, dw = n.now() - ts, time.time() - tw
        g1, f1 = n.pose_gt(), feet_front(n)
        u = np.array([math.cos(g0[6]), math.sin(g0[6])])
        row = dict(secs=secs, p_walk=p_walk, p_end=p_end, n_js=lo.n_js, rate_hz=lo.n_js / dt, wall_s=dw, sim_s=dt,
                   front=float((f1 - f0) @ u), base=float(np.array([g1[1] - g0[1], g1[2] - g0[2]]) @ u))
        print(json.dumps(row), flush=True)
        out.append(row)
        R.home(n, est=False)
    return dict(rows=out)


def main():
    ids = sys.argv[1:]
    R.LOGS = pathlib.Path(f"/tmp/fix_{os.environ.get('ROS_DOMAIN_ID', '71')}/logs_11_04")   # private: est.pgid and stack.txt of run.py's own LOGS are shared with the other fixes
    R.LOGS.mkdir(parents=True, exist_ok=True)
    R.RES.mkdir(exist_ok=True)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit('terminated'))
    rclpy.init()
    node = R.Bot()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    t_wait = time.time() + 10
    while node.now() == 0 and time.time() < t_wait:
        time.sleep(0.1)
    try:
        if os.environ.get('SIM') == 'course':             # the experiments of versions 1 to 9 ran on the course simulator
            R.stack(node, 'raised')
        else:
            ensure_sim(node)
        R.z_floor(node)
        for i in ids:
            res = EXP[i](node)
            (R.RES / f'11.04_fix_{i}.json').write_text(json.dumps(R.jsonable(res), indent=1) + '\n')
    finally:
        try:
            set_pitch(node, 0.0, 0.5)
        except Exception:
            pass
        node.send(0.0, 0.0)
        ex.shutdown()
        spin.join(5.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
