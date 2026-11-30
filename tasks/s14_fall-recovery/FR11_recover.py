"""FR11 helper: classify the resting posture, pick the recovery, check the outcome, retry or stop safely.

One loop, driven by the IMU and the encoders (module 15 sensor models, FR05 classifier); the simulator truth is used only to
score and to end the run on the standing predicate. Phases per attempt:
  OBSERVE  damped joint hold (kp = 30) until FR05 commits a label (still for 0.3 s)
  ACT      prone: GETUP (fold to Q_LIE, then Q_STAND, module 07 pdg); left: FR08 skill; right: FR09 skill;
           inverted: FLIP (two keyframes of the leg search, then a hold), after which the robot is observed again
  CHECK    the standing predicate held 1 s ends the run; a primitive that ends elsewhere is followed by OBSERVE and another ACT
An attempt that leaves the posture unchanged counts as a stall; after MAX_ATTEMPTS or the time budget the legs go to a damped hold
(SAFE_STOP) with the joints inside their range and the base still."""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import scenes as S  # noqa: E402
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import mujoco  # noqa: E402
import task_FR05 as F5  # noqa: E402
import task_FR07 as F7  # noqa: E402
import task_FR08 as F8  # noqa: E402
import task_FR09 as F9  # noqa: E402

N = S.N
KP_HOLD, KD_HOLD = 30.0, 2.0            # damped hold between primitives
KP_GU, KD_GU = 120.0, 3.0               # get-up gains (FR07)
T_LIE_GU, T_PAUSE_GU, T_STAND_GU = 1.2, 0.3, 1.5
KP_FLIP, KD_FLIP = 100.0, 3.0
MAX_ATTEMPTS, BUDGET_S, T_END_HOLD = 8, 19.0, 1.0
FLIP = json.loads((HERE / 'FR11_flip.json').read_text()) if (HERE / 'FR11_flip.json').exists() else None


def smooth5(x):
    x = np.clip(x, 0.0, 1.0)
    return 10 * x ** 3 - 15 * x ** 4 + 6 * x ** 5


class Runner:
    def __init__(self, m, d, seed, rec=None):
        self.m, self.d, self.rec = m, d, rec
        self.prop = N.Proprioception(m, seed + 777)
        self.clf = F5.PostureClassifier(m)
        self.idx = sim.index(m)
        self.lo, self.hi = m.actuator_ctrlrange.T[0][self.idx.act], m.actuator_ctrlrange.T[1][self.idx.act]
        self.tr = F7.Tracker()
        self.t0 = d.time
        self.k = 0
        self.acc_lp = np.array([0.0, 0.0, 9.81])
        self.phases = []                    # (t, name, detail)
        self.torque_sat = 0.0               # s with any |tau| at 98 % of the limit
        self.min_range_gap, self.sat_stop = 9.0, 0.0
        self.jlo, self.jhi = S._limits(m)
        self.first_label, self.first_true = None, None

    # ---- stepping -------------------------------------------------------------------------------------------------------
    def step(self, tau):
        m, d = self.m, self.d
        tau = np.clip(tau, self.lo, self.hi)
        d.ctrl[self.idx.act] = tau
        mujoco.mj_step(m, d)
        self.prop.physics_step(m, d)
        self.k += 1
        self.acc_lp += 0.02 * (d.sensordata[3:6] - self.acc_lp)
        if self.k % 2 == 0:
            gy, ac, q, _, _ = self.prop.read()
            self.clf.update(gy, ac, q)
        self.tr(m, d)
        if np.any(np.abs(tau) >= 0.98 * self.hi):
            self.torque_sat += m.opt.timestep
            if self.phases and self.phases[-1][1] == 'SAFE_STOP':
                self.sat_stop += m.opt.timestep
        self.min_range_gap = min(self.min_range_gap, float(np.min(np.minimum(d.qpos[7:] - self.jlo, self.jhi - d.qpos[7:]))))
        if self.rec is not None:
            self.rec(m, d)

    def now(self):
        return self.d.time - self.t0

    def mark(self, name, detail=''):
        self.phases.append((float(self.now()), name, detail))

    def advance(self, ctrl, dur, stop=None, ignore_done=False):
        for _ in range(round(dur / self.m.opt.timestep)):
            self.step(ctrl(self.m, self.d))
            if (self.tr.t_done is not None and not ignore_done) or (stop is not None and stop()):
                return True
        return False

    def pd(self, q_des, kp, kd, qd_des=0.0):
        return lambda m, d: kp * (q_des - d.qpos[7:]) - kd * (d.qvel[6:] - qd_des)

    def pdg_hold(self, q_des):
        """Joint PD plus the static torques of the four stance feet (module 07 pdg): holds the stand against gravity."""
        z = np.zeros(12)
        return ml.joint_pdg(KP_GU, KD_GU)(self.m, lambda dd: (q_des, z, z, np.ones(4, bool)))

    # ---- phases ---------------------------------------------------------------------------------------------------------
    def observe(self, max_s=2.0):
        """Hold the joints, wait for a committed label."""
        self.mark('OBSERVE')
        q_hold = self.d.qpos[7:].copy()
        self.clf.label = None
        ctrl = self.pd(q_hold, KP_HOLD, KD_HOLD)
        self.advance(ctrl, max_s, stop=lambda: self.clf.label is not None and self.clf.still)
        lab = self.clf.label if self.clf.still else None
        if lab is not None and self.first_label is None:
            self.first_label, self.first_true = lab, S.true_posture(self.d)
        return lab

    def getup(self):
        self.mark('GETUP')
        d = self.d
        q0 = d.qpos[7:].copy()
        tr = ml.interpolate(q0, S.Q_LIE, T_LIE_GU).then(ml.hold(S.Q_LIE, T_PAUSE_GU)).then(ml.interpolate(S.Q_LIE, sim.Q_STAND, T_STAND_GU))
        cur = {}
        ctrl_pdg = ml.joint_pdg(KP_GU, KD_GU)(self.m, lambda dd: (*cur['ref'], np.ones(4, bool)))
        t_start = d.time

        def ctrl(m, d):
            cur['ref'] = tr(d.time - t_start)
            return ctrl_pdg(m, d)
        T = T_LIE_GU + T_PAUSE_GU + T_STAND_GU
        if not self.advance(ctrl, T + 1.0, stop=self.toppled):
            self.advance(self.pdg_hold(sim.Q_STAND), 1.0, stop=self.toppled)

    def toppled(self):
        """IMU only: the low-passed accelerometer (tau 0.1 s, so a fall or a push does not read as gravity) puts the body z axis more
        than 70 deg from up."""
        ac = self.acc_lp
        return bool(ac[2] / max(np.linalg.norm(ac), 1e-9) < np.cos(np.radians(70)))

    def skill_roll(self, which):
        self.mark('ROLL_' + which)
        skill, st = (F8 if which == 'left' else F9).make_skill()
        ctrl = skill.controller(self.m, None)
        self.advance(ctrl, 6.5)
        return st

    def flip(self):
        self.mark('FLIP')
        p = np.array(FLIP['p'])
        d = self.d
        k1 = np.concatenate([p[0:3], p[3:6], p[0:3], p[3:6]])
        k2 = np.concatenate([p[6:9], p[9:12], p[6:9], p[9:12]])
        T1, T2 = p[12], p[13]
        qs = d.qpos[7:].copy()
        t_start = d.time

        def ctrl(m, d):
            t = d.time - t_start
            if t < T1:
                q = qs + (k1 - qs) * smooth5(t / T1)
            elif t < T1 + T2:
                q = k1 + (k2 - k1) * smooth5((t - T1) / T2)
            else:
                q = k2
            return KP_FLIP * (q - d.qpos[7:]) - KD_FLIP * d.qvel[6:]
        self.advance(ctrl, T1 + T2 + 1.0)

    def safe_stop(self):
        self.mark('SAFE_STOP')
        q = self.d.qpos[7:].copy()
        self.advance(self.pd(q, KP_HOLD, 4.0), 1.0)

    # ---- the loop -------------------------------------------------------------------------------------------------------
    def run(self):
        attempts = []
        for a in range(MAX_ATTEMPTS):
            if self.tr.t_done is not None or self.now() > BUDGET_S:
                break
            lab = self.observe()
            if self.tr.t_done is not None:
                break
            true = S.true_posture(self.d)
            attempts.append((float(self.now()), lab, true))
            if lab is None:
                continue
            if lab == 'standing':
                self.mark('HOLD')
                self.advance(self.pdg_hold(sim.Q_STAND), 1.5)
            elif lab == 'prone':
                self.getup()
            elif lab in ('left', 'right'):
                self.skill_roll(lab)
            elif lab == 'inverted':
                self.flip()
        self.attempts = attempts
        if self.tr.t_done is None:
            self.safe_stop()
            return False
        self.mark('HOLD_END')
        self.advance(self.pdg_hold(sim.Q_STAND), T_END_HOLD, ignore_done=True)
        return bool(self.tr.rows[-1][5])


# ---- one start, scored ----------------------------------------------------------------------------------------------------
LIMIT_GAP_RAD, SAT_S, V_MOVING, W_MOVING = 0.01, 1.0, 0.05, 0.2


def trial(seed, conditions=None, rec=None, rec_hook=None):
    """One start. Returns plain data (no mujoco objects) except under rec, when the model and data are returned too."""
    m, d, cond = S.random_fallen(seed, conditions)
    start = S.true_posture(d)
    start_tilt = S.true_tilt_deg(d)
    q_start = d.qpos[7:].copy()
    r = Runner(m, d, seed, rec=rec)
    if rec_hook is not None:
        rec_hook(r)
    ok = r.run()
    v, w = sim.base_velocity(d)
    stood = r.tr.t_done is not None
    rows = np.array(r.tr.rows)
    failed = not ok
    jlo, jhi = S._limits(m)
    end_gap = float(np.min(np.minimum(d.qpos[7:] - jlo, jhi - d.qpos[7:])))   # distance of the nearest joint to its range limit at the end
    unsafe = bool(failed and (end_gap < LIMIT_GAP_RAD or r.sat_stop > SAT_S
                              or np.linalg.norm(v) > V_MOVING or np.linalg.norm(w) > W_MOVING))
    out = dict(seed=int(seed), start=start, start_tilt_deg=float(start_tilt), rested=bool(cond['rested']),
               friction_scale=float(cond['friction_scale']), payload_kg=float(cond['payload_kg']),
               first_label=r.first_label, label_correct=bool(r.first_label == r.first_true), success=bool(ok),
               recovery_s=float(r.tr.t_done - r.t0) if stood else None, final_posture=S.true_posture(d),
               final_tilt_deg=float(S.true_tilt_deg(d)), final_height_m=float(d.qpos[2]), final_speed_ms=float(np.linalg.norm(v)),
               unsafe_stop=unsafe, end_range_gap_rad=end_gap, min_range_gap_run_rad=float(r.min_range_gap), torque_sat_s=float(r.torque_sat), torque_sat_stop_s=float(r.sat_stop),
               attempts=[(round(t, 2), lab, tru) for t, lab, tru in r.attempts], phases=[(round(t, 2), n) for t, n, _ in r.phases],
               q_start=q_start.tolist(), trace=rows[::10][:, [0, 1, 2]].tolist(), t0=float(r.t0))
    if rec is not None:
        out['m'], out['d'] = m, d
    return out


def trial_job(args):
    return trial(*args)


