"""FR13 helper: the FR11 recovery loop on a floor tilted by 10 deg.

Reused unchanged: FR11_recover.Runner (OBSERVE, GETUP, ROLL, FLIP, SAFE_STOP, retries) and the FR05 classifier. Two changes, both
for the slope:
  * SlopeClassifier: the FR05 'standing' test (tilt to gravity <= 5 deg) cannot hold on a 10 deg slope, so a rest that FR05 calls
    'prone' with the base high (h >= STAND_H) is relabelled 'standing' when the body z axis is within 5 deg of the normal of the
    plane through the four foot centres (encoders and leg kinematics only, module 11 Legs).
  * SlopeTracker: the standing predicate of FR07, measured against the slope normal n (height = p . n, tilt = angle(R e_z, n),
    foot force = F . n); speed is the base speed. Same row layout as FR07.Tracker, so the Runner ends the run on it."""
import importlib.util
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import scenes as S  # noqa: E402
import sim  # noqa: E402
import mujoco  # noqa: E402
import task_FR05 as F5  # noqa: E402
import task_FR07 as F7  # noqa: E402
import FR11_recover as R  # noqa: E402
from common import quat_to_R  # noqa: E402

def _private(name, fname):
    """A private copy of a task module: patching its keyframes here cannot change FR08, FR09 or FR11 in the same process."""
    sp = importlib.util.spec_from_file_location(name, HERE / fname)
    mod = importlib.util.module_from_spec(sp)
    sp.loader.exec_module(mod)
    return mod


F8p, F9p = _private('fr13_f8', 'task_FR08.py'), _private('fr13_f9', 'task_FR09.py')
SIGN, COLS = F9p.SIGN, F9p.COLS
KEYS_FILE = HERE / 'FR13_keys.json'


def default_params():
    """Roll keyframes (FR08: lower f1, f2, upper f1, f2, three numbers each, then the two durations) and the flip (FR11_flip.json)."""
    f8 = F8p
    roll = [*f8.LOWER['f1'], *f8.LOWER['f2'], *f8.UPPER['f1'], *f8.UPPER['f2'], *f8.T_KEY]
    return dict(roll=[float(x) for x in roll], flip=list(R.FLIP['p']), flip_mirror='none')


PARAMS = json.loads(KEYS_FILE.read_text()) if KEYS_FILE.exists() else default_params()


def apply_roll(x):
    for mod in (F8p, F9p.F8):
        mod.LOWER = dict(f1=tuple(x[0:3]), f2=tuple(x[3:6]))
        mod.UPPER = dict(f1=tuple(x[6:9]), f2=tuple(x[9:12]))
        mod.T_KEY = (float(x[12]), float(x[13]))


def set_params(P):
    PARAMS.clear(); PARAMS.update(P)
    apply_roll(PARAMS['roll'])


SLOPE_DEG = 10.0
FOOT_PLANE_DEG = 5.0


def slope_normal(m):
    """World unit normal of the floor plane (geom 0)."""
    return _geom_R(m)[:, 2].copy()


def _geom_R(m):
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, m.geom_quat[0])
    return R.reshape(3, 3)


def set_slope(m, d, azimuth, slope_deg=SLOPE_DEG):
    """Floor normal tilted slope_deg from vertical towards `azimuth` (rad, world frame; the plane rises towards -azimuth...):
    n = (sin t cos a, sin t sin a, cos t). Solved for the (pitch, roll) of scenes.tilt_floor: n = (-sin p, -cos p sin r, cos p cos r)."""
    t = np.radians(slope_deg)
    n = np.array([np.sin(t) * np.cos(azimuth), np.sin(t) * np.sin(azimuth), np.cos(t)])
    pitch = np.degrees(np.arcsin(-n[0]))
    roll = np.degrees(np.arctan2(-n[1], n[2]))
    S.tilt_floor(m, d, pitch, roll)
    mujoco.mj_setConst(m, d)          # mj_forward does not refresh the pose of a world-body geom; setConst does, and it survives mj_resetData
    return slope_normal(m)


def random_fallen_slope(seed, conditions=None, azimuth=None, slope_deg=SLOPE_DEG):
    """scenes.random_fallen on the slope: same draws (friction, payload, joints, orientation), the tilt applied before the drop.
    Uphill direction: azimuth drawn from default_rng(seed + 31337) unless given."""
    m, d, cond = S.scene(seed, conditions)
    c = {**S.CONDITIONS, **(conditions or {})}
    rng = cond.pop('rng_state')
    az = float(np.random.default_rng(seed + 31337).uniform(-np.pi, np.pi)) if azimuth is None else float(azimuth)
    n = set_slope(m, d, az, slope_deg)
    lo, hi = S._limits(m); mid, half = (lo + hi) / 2, 0.9 * (hi - lo) / 2
    q = rng.uniform(mid - half, mid + half)
    quat = rng.normal(size=4); quat /= np.linalg.norm(quat)
    rested = S.drop(m, d, quat_to_R(quat), q, 0.0, gap=c['drop_gap_m'], settle_s=c['settle_s'])
    cond.update(q0=q.tolist(), quat0=quat.tolist(), rested=rested, azimuth=az, n=n.tolist())
    return m, d, cond


POSTURES = ('prone', 'left', 'right', 'inverted')


def posture_of(seed):
    """The posture a seed starts in: the four classes of FR07 to FR10 in turn."""
    return POSTURES[int(seed) % 4]


def fallen_slope(seed, posture, conditions=None, azimuth=None, slope_deg=SLOPE_DEG):
    """scenes.fallen on the slope: the posture, joints around Q_LIE (Q_LOWER / Q_UPPER on a side) + N(0, 0.05), heading drawn from the
    seed, dropped and settled after the tilt; redrawn (up to 8) until it rests in `posture` (class measured against the world up)."""
    m, d, cond = S.scene(seed, conditions)
    c = {**S.CONDITIONS, **(conditions or {})}
    rng = cond.pop('rng_state')
    az = float(np.random.default_rng(seed + 31337).uniform(-np.pi, np.pi)) if azimuth is None else float(azimuth)
    n = set_slope(m, d, az, slope_deg)
    from common import axis_angle_R
    for attempt in range(1, 9):
        q = np.clip(S.q_posture(posture) + rng.normal(0, c['joint_offset_sd_rad'], 12), *S._limits(m))
        yaw = rng.uniform(-np.pi, np.pi)
        rested = S.drop(m, d, axis_angle_R([1, 0, 0], S.ROLL[posture]), q, yaw, gap=c['drop_gap_m'], settle_s=c['settle_s'])
        if rested and S.true_posture(d) == posture:
            break
    cond.update(posture=posture, yaw=float(yaw), q0=q.tolist(), rested=rested, attempts=attempt, azimuth=az, n=n.tolist())
    return m, d, cond


def tilt_to(d, n):
    return float(np.degrees(np.arccos(np.clip(quat_to_R(d.qpos[3:7])[:, 2] @ n, -1, 1))))


def rel_posture(d, n):
    """standing / prone / inverted / side relative to the slope normal (same 45 deg cones and 0.20 m as scenes.true_posture)."""
    c = quat_to_R(d.qpos[3:7])[:, 2] @ n
    h = float(d.qpos[:3] @ n)
    if c > np.cos(np.pi / 4):
        return 'standing' if (h >= S.STAND_Z and tilt_to(d, n) <= S.STAND_TILT_DEG) else 'prone'
    return 'inverted' if c < -np.cos(np.pi / 4) else 'side'


class SlopeTracker(F7.Tracker):
    def __init__(self, n, p0):
        super().__init__()
        self.n, self.p0, self.max_slide = np.asarray(n), np.asarray(p0, float), 0.0

    def __call__(self, m, d):
        n = self.n
        Fn = float((sim.foot_forces(m, d) @ n).min())
        tilt, speed, h = tilt_to(d, n), float(np.linalg.norm(d.qvel[:3])), float(d.qpos[:3] @ n)
        base = bool(Fn > F7.F_ON and tilt < S.STAND_TILT_DEG and speed < F7.V_MAX)
        ok = base and h >= F7.Z_MIN
        self.since = (d.time if self.since is None else self.since) if ok else None
        if ok and self.t_first is None:
            self.t_first = d.time
        if ok and self.t_done is None and d.time - self.since >= F7.HOLD_S:
            self.t_done = d.time
        dp = d.qpos[:3] - self.p0
        self.max_slide = max(self.max_slide, float(np.linalg.norm(dp - (dp @ n) * n)))
        self.rows.append([d.time, h, tilt, speed, Fn, ok, rel_posture(d, n) == 'standing'])


class SlopeClassifier(F5.PostureClassifier):
    def update(self, gyro, acc, q):
        lab = super().update(gyro, acc, q)
        if self.still and self.label == 'prone' and self.info['height_m'] >= F5.STAND_H and self.info['tilt_deg'] < 25.0:
            F, _, _ = self.legs(np.array([x[2] for x in self.buf]).mean(0))
            c = F - F.mean(0)
            nf = np.linalg.svd(c)[2][-1]                      # normal of the plane through the four foot centres, IMU frame
            if np.degrees(np.arccos(min(1.0, abs(nf[2])))) <= FOOT_PLANE_DEG:
                self.label = 'standing'
        return self.label


class Done(Exception):
    """Search mode: raised when the robot is belly down and the get-up would start (the get-up slides 0.02 to 0.05 m)."""


class SlopeRunner(R.Runner):
    """FR11 Runner with its own copies of the roll and flip keyframes (PARAMS) and the slope tracker / classifier."""

    def skill_roll(self, which):
        self.mark('ROLL_' + which)
        skill, st = (F8p if which == 'left' else F9p).make_skill()
        self.advance(skill.controller(self.m, None), 6.5)
        return st

    def flip(self):
        self.mark('FLIP')
        p = np.array(PARAMS['flip'])
        d = self.d
        k1 = np.concatenate([p[0:3], p[3:6], p[0:3], p[3:6]])
        k2 = np.concatenate([p[6:9], p[9:12], p[6:9], p[9:12]])
        mode = PARAMS.get('flip_mirror', 'none')
        if mode == 'auto':
            mode = 'mirror' if self.flip_to_left() else 'none'
        if mode == 'mirror':
            k1, k2 = k1[COLS] * SIGN, k2[COLS] * SIGN
        T1, T2 = p[12], p[13]
        qs = d.qpos[7:].copy()
        t_start = d.time

        def ctrl(m, d):
            t = d.time - t_start
            if t < T1:
                q = qs + (k1 - qs) * R.smooth5(t / T1)
            elif t < T1 + T2:
                q = k1 + (k2 - k1) * R.smooth5((t - T1) / T2)
            else:
                q = k2
            return R.KP_FLIP * (q - d.qpos[7:]) - R.KD_FLIP * d.qvel[6:]
        self.advance(ctrl, T1 + T2 + 1.0)

    search = False
    attempts = []

    def getup(self):
        if self.search:
            raise Done
        return super().getup()

    def flip_to_left(self):
        """IMU: lying on the back, the body y axis is horizontal up to the slope; the accelerometer y component says which side is
        lower. True when the left side is the lower one (accelerometer y negative)."""
        return bool(self.acc_lp[1] < 0)


def trial(seed, conditions=None, rec=None, rec_hook=None, azimuth=None, slope_deg=SLOPE_DEG, start='posture', search=False):
    start_kind = start
    m, d, cond = (fallen_slope(seed, posture_of(seed), conditions, azimuth, slope_deg) if start == 'posture'
                  else random_fallen_slope(seed, conditions, azimuth, slope_deg))
    n = np.array(cond['n'])
    start_class = S.true_posture(d)
    start, start_tilt = rel_posture(d, n), tilt_to(d, n)
    p0 = d.qpos[:3].copy()
    apply_roll(PARAMS['roll'])
    r = SlopeRunner(m, d, seed, rec=rec)
    r.clf = SlopeClassifier(m)
    r.search = search
    r.tr = SlopeTracker(n, p0)
    if rec_hook is not None:
        rec_hook(r)
    try:
        ok = r.run()
    except Done:
        ok = r.search = True
    A = np.array(r.tr.rows)
    stood = r.tr.t_done is not None
    after = A[A[:, 0] >= (r.tr.t_first if r.tr.t_first is not None else np.inf)]
    end = A[A[:, 0] > A[-1, 0] - 0.1]
    slope_err = abs(float(np.degrees(np.arccos(np.clip(n[2], -1, 1)))) - slope_deg)
    out = dict(seed=int(seed), posture=start_class, start=start, start_tilt_to_slope_deg=start_tilt, azimuth_deg=float(np.degrees(cond['azimuth'])),
               rested=bool(cond['rested']), friction_scale=float(cond['friction_scale']), payload_kg=float(cond['payload_kg']),
               first_label=r.first_label, success=bool(ok), recovery_s=float(r.tr.t_done - r.t0) if stood else None,
               final_posture=rel_posture(d, n), final_height_m=float(end[:, 1].min()), final_tilt_to_slope_deg=float(end[:, 2].max()),
               final_min_foot_force_N=float(end[:, 4].min()), final_speed_ms=float(end[:, 3].max()),
               max_slide_m=float(r.tr.max_slide), slope_error_deg=slope_err, refall=bool(len(after) and not after[:, 6].all()),
               attempts=[(round(t, 2), lab, tru) for t, lab, tru in r.attempts], phases=[(round(t, 2), nm) for t, nm, _ in r.phases],
               trace=A[::10][:, [0, 1, 2]].tolist(), t0=float(r.t0), n=n.tolist())
    if rec is not None:
        out['m'], out['d'] = m, d
    return out


def trial_job(args):
    return trial(*args)
