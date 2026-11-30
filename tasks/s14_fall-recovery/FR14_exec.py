"""FR14 helper: one recovery repeat with a push on the base.

recover_with_push(start_seed, posture, repeat, conditions, ...) drops the robot (scenes.fallen), then runs an IMU-driven executive:
  sense   at rest, classify the posture from the accelerometer (belly down, left, right, back down) and the gyro (still);
  act     the skill of that posture: FR07 get-up (belly down), the FR08/FR09 roll (left, right, FR10's calf-margin keyframes) or the FR10
          half turn (back down), each ending in a stand; then the module 09 stand gait holds the stand until the push is over and settled;
  retry   if a skill times out or aborts (a push can leave the robot on another side), sense again and dispatch again (at most MAX_FAILS failed skills).
Every motor command is clipped to TAU_CLIP x tau_max (the roll of FR08 asks for 1.0 x tau_max for 0.4 s; the clip is the torque margin).
The push is d.xfrc_applied on the base, force 60 N horizontal for 0.2 s, azimuth and onset from default_rng([seed, repeat]); the IMU gets
white noise and a constant bias drawn from default_rng([seed, repeat, 1]). Decisions use only the noisy IMU; the standing test, the done
test and the scores use the simulator state."""
import importlib.util
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills')); sys.path.insert(0, str(HERE))
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import scenes as S  # noqa: E402
import FR10_side as SIDE  # noqa: E402


def _load(name):
    sp = importlib.util.spec_from_file_location(f'fr14_ref_{name}', HERE / f'task_{name}.py')
    mod = importlib.util.module_from_spec(sp); sp.loader.exec_module(mod)
    return mod


F7, F8, F10 = _load('FR07'), _load('FR08'), _load('FR10')

import os  # noqa: E402
PUSH_N, PUSH_S, PUSH_WINDOW_S = float(os.environ.get('FR14_PUSH_N', 60.0)), 0.2, 4.0          # force, duration, onset uniform over [0, window] from the start
SETTLE_S = 2.0                                          # the stand must hold this long after the push ends
TAU_CLIP = 0.90                                         # motor command limit, fraction of tau_max
GYRO_SD, GYRO_BIAS, ACC_SD, ACC_BIAS = 0.01, 0.01, 0.05, 0.05   # rad/s, rad/s, m/s^2, m/s^2 (IMU noise: sample sd and per-repeat bias sd)
MAX_FAILS, MAX_STEPS, T_TOTAL, T_FINAL_CAP = 3, 8, 40.0, 10.0   # failed skills allowed, skills allowed, total sim time, cap of the final stand
STILL_S, STILL_W = 0.3, 0.3                             # sensed rest: gyro below STILL_W rad/s for STILL_S
SIDE_COS, INV_COS = np.cos(np.radians(40.0)), np.cos(np.radians(45.0))
LIMIT_EPS, TAU_LIMIT_FRAC = 0.01, 0.99                  # 'at a limit': within 0.01 rad of the joint range, torque above 0.99 tau_max


def classify(acc):
    """posture from the accelerometer (body frame, reaction to gravity): inverted, left, right or prone (anything else belly down)."""
    a = acc / max(np.linalg.norm(acc), 1e-9)
    if a[2] < -INV_COS:
        return 'inverted'
    if a[1] < -SIDE_COS:
        return 'left'
    if a[1] > SIDE_COS:
        return 'right'
    return 'prone' if a[2] > 0 else 'inverted'


class Rec:
    """Step hook: truth tracker (FR07 predicate), push, IMU noise, torque and limit bookkeeping. Call as rec(m, d)."""
    def __init__(self, m, t0, t_push, force, bias, noise_rng, extra=None):
        self.m, self.t0, self.t_push, self.force = m, t0, t_push, force          # t_push from t0
        self.idx, self.dt = sim.index(m), m.opt.timestep
        self.lim = ml.feasibility.Limits.from_model(m)
        self.lo, self.hi = S._limits(m)
        self.bias, self.rng, self.extra = bias, noise_rng, extra
        self.tr = F7.Tracker()
        self.impulse = np.zeros(3)
        self.peak_tau, self.t_tau_lim, self.rows = 0.0, 0.0, []
        self.t_push_end = t_push + PUSH_S

    def __call__(self, m, d):
        self.tr(m, d)
        t = d.time - self.t0
        on = self.t_push <= t < self.t_push_end
        d.xfrc_applied[self.idx.base, :3] = self.force if on else 0.0
        if on:
            self.impulse += self.force * self.dt
        frac = np.abs(d.actuator_force[self.idx.act]) / self.lim.tau_max
        self.peak_tau = max(self.peak_tau, float(frac.max()))
        self.t_tau_lim += self.dt if frac.max() >= TAU_LIMIT_FRAC else 0.0
        q = d.qpos[7:]
        self.rows.append((t, float(d.qpos[2]), S.true_tilt_deg(d), float(np.linalg.norm(d.qvel[:3])), float(frac.max()),
                          float(np.minimum(q - self.lo, self.hi - q).min()), int(on), self.cur_skill if hasattr(self, 'cur_skill') else ''))
        n = self.rng.normal(0.0, 1.0, 6)                                          # IMU read by the controllers on the next step
        d.sensordata[0:3] += self.bias[:3] + GYRO_SD * n[:3]
        d.sensordata[3:6] += self.bias[3:] + ACC_SD * n[3:]
        if self.extra is not None:
            self.extra(m, d)


def clipped(skill, frac=TAU_CLIP):
    """The same skill with every motor command clipped to frac x tau_max."""
    f = skill.controller

    def factory(m, ref):
        c = f(m, ref); tm = ml.feasibility.Limits.from_model(m).tau_max
        return lambda m, d: np.clip(c(m, d), -frac * tm, frac * tm)
    skill.controller = factory
    return skill


def _stand_done(tr, t0, t_after):
    def done(m, d, info):
        return d.time - t0 >= t_after and tr.since is not None and d.time - tr.since >= F7.HOLD_S
    return done


def hold_skill(duration):
    """Joint PD hold at the current joints (the settle skill: nothing moves, the IMU is read)."""
    def make(m, ref):
        st = {}

        def ctrl(m, d):
            st.setdefault('q', d.qpos[7:].copy())
            return F8._pd(d, st['q'], np.zeros(12), F8.KP, F8.KD)
        return ctrl
    return ml.Skill('fr14_settle', None, make, ml.anything, duration=duration, timeout=0.0,
                    safety=ml.Safety(max_tilt_deg=181.0, min_base_height=0.0, body_ground=False, max_speed_frac=1.0))


def side_skill(mirror, tr, st):
    ctrl = SIDE.make_ctrl_factory(F10.LOWER, F10.UPPER, F10.Q_LIE, mirror, st)

    def done(m, d, info):
        return tr.since is not None and d.time - tr.since >= F7.HOLD_S
    return ml.Skill('fr14_right' if mirror else 'fr14_left', None, ctrl, ml.anything, done=done, safety=ml.Safety(**F10.SAFETY),
                    duration=F8.T_MAX, timeout=0.0)


def half_skill():
    """FR10's half turn on its own: keyframe move to F10.KF (PD), done when the IMU sees one side down and the gyro still."""
    S_ = {}

    def make(m, ref):
        def ctrl(m, d):
            if 't0' not in S_:
                S_['t0'] = d.time
                S_['half'] = ml.keyframes(d.qpos[7:].copy(), [(F10.KF, F10.T_HALF)], None, 'quintic', stance=(False,) * 4)
            tp = d.time - S_['t0']
            q, qd, _ = S_['half'](min(tp, S_['half'].duration))
            return F8._pd(d, q, qd if tp < S_['half'].duration else np.zeros(12), F10.KP, F10.KD)
        return ctrl

    def done(m, d, info):
        a = d.sensordata[3:6]
        return (d.time - S_['t0'] >= F10.T_HALF and abs(a[1]) / max(np.linalg.norm(a), 1e-9) > F10.SIDE_COS
                and np.linalg.norm(d.sensordata[0:3]) < F10.STILL_W)
    return ml.Skill('fr14_half', None, make, ml.anything, done=done, duration=F10.T_HALF + F10.WAIT_MAX_S, timeout=0.0,
                    safety=ml.Safety(**F10.SAFETY))


def reset_skill(t_move=1.0, t_still=STILL_S):
    """PD move to the folded lying posture (F10.Q_LIE), then wait for the sensed rest: the common start of every retry."""
    S_ = dict(n=0)

    def make(m, ref):
        def ctrl(m, d):
            if 'tr' not in S_:
                S_['t0'] = d.time
                S_['tr'] = ml.interpolate(d.qpos[7:].copy(), F10.Q_LIE, t_move)
            tp = d.time - S_['t0']
            q, qd, _ = S_['tr'](min(tp, t_move))
            return F8._pd(d, q, qd if tp < t_move else np.zeros(12), F8.KP, F8.KD)
        return ctrl

    def done(m, d, info):
        S_['n'] = S_['n'] + 1 if np.linalg.norm(d.sensordata[0:3]) < STILL_W else 0
        return d.time - S_['t0'] >= t_move and S_['n'] * m.opt.timestep >= t_still
    return ml.Skill('fr14_reset', None, make, ml.anything, done=done, duration=t_move + 3.0, timeout=0.0,
                    safety=ml.Safety(max_tilt_deg=181.0, min_base_height=0.0, body_ground=False, max_speed_frac=1.0))


def recover_with_push(start_seed, posture, repeat, conditions=None, push=True, extra=None, tau_clip=TAU_CLIP, rec_hook=None):
    """One repeat. Returns a dict of measured values (see below) and the per-step rows."""
    m, d, cond = S.fallen(start_seed, posture, conditions)
    prng = np.random.default_rng([start_seed, repeat])
    t_push = float(prng.uniform(0.0, PUSH_WINDOW_S)); az = float(prng.uniform(0.0, 2 * np.pi))
    force = PUSH_N * np.array([np.cos(az), np.sin(az), 0.0]) if push else np.zeros(3)
    nrng = np.random.default_rng([start_seed, repeat, 1])
    bias = np.r_[nrng.normal(0, GYRO_BIAS, 3), nrng.normal(0, ACC_BIAS, 3)]
    t0 = d.time
    rec = Rec(m, t0, t_push, force, bias, nrng, extra)
    hook = (lambda m, d: (rec(m, d), rec_hook(m, d))) if rec_hook else rec
    attempts, fails, need_reset, final_ok = [], 0, False, False
    for _ in range(MAX_STEPS):
        if d.time - t0 >= T_TOTAL or fails >= MAX_FAILS:
            break
        if need_reset:
            rec.cur_skill = 'reset'
            ml.run_skill(m, d, clipped(reset_skill(), tau_clip), hook, feasibility=False)
            need_reset = False
        label = classify(d.sensordata[3:6].copy())
        rec.cur_skill = label
        entry = dict(label=label, t=float(d.time - t0), true=S.true_posture(d))
        st_side = dict(phase_log=[], reason='')
        sk = {'prone': lambda: F7.skills(rec.tr)[0], 'inverted': half_skill,
              'left': lambda: side_skill(False, rec.tr, st_side), 'right': lambda: side_skill(True, rec.tr, st_side)}[label]()
        r = ml.run_skill(m, d, clipped(sk, tau_clip), hook, monitor=lambda m, d, n, t: 'cancel' if st_side['reason'] else None,
                         feasibility=False)
        status, reason = r['status'], r['reason'] or st_side['reason']
        if status == 'success' and label != 'inverted':                    # hold the stand gait until the push is over and settled
            rec.cur_skill = 'stand'
            fin = ml.Skill('fr14_stand', None, ml.locomotion('stand'), ml.anything, duration=T_FINAL_CAP, timeout=0.0,
                           done=_stand_done(rec.tr, t0, rec.t_push_end + SETTLE_S),
                           safety=ml.Safety(max_tilt_deg=25.0, min_base_height=0.15, body_ground=False))
            r = ml.run_skill(m, d, clipped(fin, tau_clip), hook, feasibility=False)
            status, reason = r['status'], r['reason']
        entry.update(status=status, reason=reason, t_end=float(d.time - t0))
        attempts.append(entry)
        if status == 'success' and label != 'inverted':
            final_ok = True
            break
        if status != 'success':
            fails += 1; need_reset = True
    A = np.array([r[:7] for r in rec.rows])
    end = A[A[:, 0] > A[-1, 0] - 0.1]
    stood_end = bool(S.true_posture(d) == 'standing' and sim.foot_forces(m, d)[:, 2].min() > F7.F_ON
                     and np.linalg.norm(d.qvel[:3]) < F7.V_MAX and d.qpos[2] >= F7.Z_MIN)
    lim_end = bool(end[:, 5].min() < LIMIT_EPS)
    out = dict(success=bool(final_ok and stood_end), t_push=t_push, az_deg=float(np.degrees(az)), impulse_Ns=float(np.linalg.norm(rec.impulse)),
               recovery_s=None if rec.tr.t_done is None else float(rec.tr.t_done - t0), peak_tau=rec.peak_tau, t_tau_limit_s=rec.t_tau_lim,
               end_speed=float(np.linalg.norm(d.qvel[:3])), end_joint_at_limit=lim_end, end_tilt_deg=S.true_tilt_deg(d),
               end_height_m=float(d.qpos[2]), n_attempts=len(attempts), attempts=attempts, posture=posture, start_seed=int(start_seed),
               repeat=int(repeat), friction_scale=cond['friction_scale'], payload_kg=cond['payload_kg'], t_total=float(d.time - t0))
    out['unsafe'] = bool(out['t_tau_limit_s'] > 1.0 or lim_end or out['end_speed'] > F7.V_MAX)
    return out, A, (m, d)


def job(a):
    """Process-pool entry: a = (start_seed, posture, repeat, conditions); returns the summary dict of recover_with_push."""
    o, _, _ = recover_with_push(*a)
    return o
