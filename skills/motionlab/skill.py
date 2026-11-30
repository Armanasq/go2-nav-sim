"""The skill contract and its runner.

A Skill names: the initial-state precondition, the objective (plan: a reference Traj built from the measured start state),
the controller (a factory from modules 07, 08 or 09), the termination condition, the safety limits with a safe abort, and the
metrics recorded on every run. run_skill() executes one skill in MuJoCo; sequence() chains skills, with cancel and
recover-on-abort.

State used by the runner: joint encoders and foot forces from MuJoCo; body attitude from module 11's LegOdometry driven by
the base angular velocity (an ideal gyro); contact flags for the metrics from module 06's hysteresis detector (12 N on, 3 N
off, the values module 11 uses). Truth (base height, robot-floor contacts, true tilt) is logged for evaluation and used for
the height and body-contact aborts."""
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

import balance as B                                            # module 08
import control as C                                            # module 07
import locomotion as LOC                                       # module 09
import sim
from common import quat_to_R
from dynamics import Tree, from_mj_vel                         # module 05
from estimation import Legs, LegOdometry                       # module 11
from sensors import detect_contact                             # module 06
from .feasibility import Limits, check
from .trajectory import DT, Player, body_shift, com_offset, legs

F_ON, F_OFF = 12.0, 3.0         # N, contact hysteresis (modules/m11_estimation/validate.py F_ON, F_OFF)


# ---- controllers: factory(m, ref) -> ctrl(m, d) -> 12 torques; ref(d) -> (q_d, v_d, a_d, stance) -----------------------

def _feet(m, d, idx, st):
    return [(m.geom_bodyid[g] - 1, d.geom_xpos[g].copy()) for g in idx.feet[st]]


def joint_ct(wn=20.0, zeta=1.0, b=2.0):
    """Module 07 stance computed torque: joint acceleration a = a_d + wn^2 e + 2 zeta wn e_dot, made consistent with the
    planned stance feet held still, through rigid-body inverse dynamics. Defaults are module 07's STANCE_CT design."""
    def make(m, ref):
        T, idx, dt = Tree(m), sim.index(m), m.opt.timestep

        def ctrl(m, d):
            q_d, v_d, a_d, st = ref(d)
            if not st.any():
                raise ValueError('joint_ct needs at least one stance foot')
            return C.stance_computed_torque(T, d.qpos.copy(), from_mj_vel(d.qpos, d.qvel), q_d, v_d, a_d, wn ** 2,
                                            2 * zeta * wn, _feet(m, d, idx, st), b, dt)[0]
        return ctrl
    return make


def joint_pdg(kp=60.0, kd=2.0):
    """Module 07 joint PD plus the static contact-consistent torques of the planned stance feet (module 07 'pdg')."""
    def make(m, ref):
        T, idx = Tree(m), sim.index(m)

        def ctrl(m, d):
            q_d, v_d, _, st = ref(d)
            tau = C.pd(d.qpos[7:], d.qvel[6:], q_d, v_d, kp, kd)
            return tau + (C.static_torques(T, d.qpos.copy(), _feet(m, d, idx, st))[0] if st.any() else 0)
        return ctrl
    return make


def balance_hold(**kw):
    """Module 08 standing balance: holds the CoM and base orientation it finds on its first call. Four feet down."""
    return lambda m, ref: B.Balance(m, **kw)


def locomotion(gait='trot', cmd=(0.0, 0.0, 0.0), **kw):
    """Module 09 gait controller with a constant (vx, vy, wz) command in the heading frame."""
    def make(m, ref):
        ctrl = LOC.Locomotion(m, LOC.gaits()[gait], **kw); ctrl.cmd = np.asarray(cmd, float)
        return ctrl
    return make


# ---- contract -------------------------------------------------------------------------------------------------------------

@dataclass
class Safety:
    max_tilt_deg: float = 25.0       # estimated tilt (module 11 attitude)
    min_base_height: float = 0.10    # m, base origin above the floor
    body_ground: bool = True         # abort when anything but a foot touches the floor
    max_speed_frac: float = 1.0      # of the joint speed limits
    abort_hold_s: float = 1.0        # s of safe controller after an abort or a cancel


def standing(m, d):
    """Precondition: four feet loaded, body within 5 deg of upright, base still."""
    Fz = sim.foot_forces(m, d)[:, 2]
    tilt = np.degrees(np.arccos(np.clip(quat_to_R(d.qpos[3:7])[2, 2], -1, 1)))
    v, w = sim.base_velocity(d)
    for bad, why in ((Fz.min() < F_ON, f'foot unloaded (min Fz {Fz.min():.1f} N)'), (tilt > 5, f'tilted {tilt:.1f} deg'),
                     (np.linalg.norm(v) > 0.05 or np.linalg.norm(w) > 0.2, 'base moving')):
        if bad:
            return False, why
    return True, ''


def anything(m, d):
    return True, ''


def four_down(m, d):
    """Precondition: four feet loaded, any posture."""
    return bool((sim.foot_forces(m, d)[:, 2] > F_ON).all()), 'not all four feet down'


@dataclass
class Skill:
    name: str
    plan: Callable | None                            # objective: plan(m, d) -> Traj; None for a timed controller
    controller: Callable = field(default_factory=joint_ct)   # factory(m, ref) -> ctrl(m, d)
    precondition: Callable = standing                # (m, d) -> (ok, reason)
    done: Callable | None = None                     # (m, d, info) -> bool; default: reference over and settled
    safety: Safety = field(default_factory=Safety)
    duration: float | None = None                    # s, for skills without a reference
    timeout: float = 1.0                             # s allowed after the reference ends
    tol: float = 0.03                                # rad, joint error accepted as arrived
    abort: Callable | None = None                    # safe controller factory; default balance_hold or joint_pdg hold


class _Stop(Exception):
    pass


def at(*events):
    """monitor() from timed events: at((1.0, 'pause'), (2.0, 'resume'), (2.5, 'cancel')), times from the skill start."""
    ev = sorted(events)

    def monitor(m, d, name, t):
        return ev.pop(0)[1] if ev and t >= ev[0][0] else None
    return monitor


def run_skill(m, d, skill, rec=None, monitor=None, feasibility=True, limits=None, runner=None):
    """Execute one skill from the current state of d. Returns a result: status (success, infeasible, precondition_failed,
    aborted, cancelled, timeout), reason, the log arrays and the metrics. monitor(m, d, name, t) may return 'pause',
    'resume' or 'cancel' at any step. runner has sim.run's signature (the default); the ROS 2 bridge passes one that paces
    the steps against the wall clock and publishes its topics in between (src/go2_mujoco_bridge, executive.py)."""
    runner = runner or sim.run
    lim = limits or Limits.from_model(m)
    res = dict(skill=skill.name, t_start=float(d.time))
    ok, why = skill.precondition(m, d)
    if not ok:
        return dict(res, status='precondition_failed', reason=why)
    traj = skill.plan(m, d) if skill.plan is not None else None
    if traj is not None and feasibility:
        rep = check(m, d, traj, lim)
        res['feasibility'] = dict(ok=rep['ok'], failures=rep['failures'], worst=rep['worst'])
        if not rep['ok']:
            return dict(res, status='infeasible', reason=', '.join(f['check'] for f in rep['failures']))
    idx, t0 = sim.index(m), d.time
    player = Player(traj) if traj is not None else None
    stance_all = np.ones(4, bool)

    def ref(d):
        if player is None:
            return d.qpos[7:].copy(), np.zeros(12), np.zeros(12), stance_all
        q, qd, qdd = player(d.time - t0)
        return q, qd, qdd, traj.stance_at(player.tau)
    ctrl = skill.controller(m, ref)
    p0, _, R0 = sim.base_pose(d)
    att = LegOdometry(Legs(m), R0, p0)                     # module 11; only its attitude is used
    log, state = [], dict(status=None, reason='', phase='run', t_done=None, t_ref_end=None)

    def on_step(m, d):
        t = d.time - t0
        F = sim.foot_forces(m, d)
        Rest = att.step(d.qvel[3:6].copy(), d.qpos[7:].copy(), d.qvel[6:].copy(), F[:, 2] > F_ON, m.opt.timestep, F[:, 2])[1]
        tilt_est = np.degrees(np.arccos(np.clip(Rest[2, 2], -1, 1)))
        tilt = np.degrees(np.arccos(np.clip(quat_to_R(d.qpos[3:7])[2, 2], -1, 1)))
        body = any(0 in (c.geom1, c.geom2) and (c.geom1 + c.geom2) not in idx.feet for c in d.contact[:d.ncon])
        q_d = player.traj(player.tau)[0] if player is not None else d.qpos[7:]
        st = traj.stance_at(player.tau) if player is not None else stance_all
        log.append(np.r_[t, player.tau if player else t, d.qpos[7:], d.qvel[6:], d.actuator_force[idx.act], q_d, st,
                         F[:, 2], d.qpos[:3], tilt, tilt_est, body, sim.foot_positions(m, d)[:, :2].ravel(),
                         state['phase'] == 'run'])
        if rec is not None:
            rec(m, d)
        if state['phase'] != 'run':
            return
        sf = skill.safety
        speed = np.max(np.abs(d.qvel[6:]) / lim.qd_max)
        for bad, why in ((tilt_est > sf.max_tilt_deg, f'tilt {tilt_est:.1f} deg'),
                         (d.qpos[2] < sf.min_base_height, f'base height {d.qpos[2]:.3f} m'),
                         (sf.body_ground and body, 'body touched the floor'),
                         (speed > sf.max_speed_frac, f'joint speed {speed:.2f} of limit')):
            if bad:
                state.update(status='aborted', reason=why); raise _Stop
        cmd = monitor(m, d, skill.name, t) if monitor else None
        if cmd == 'cancel':
            state.update(status='cancelled', reason=f'cancelled at {t:.2f} s'); raise _Stop
        if cmd in ('pause', 'resume') and player is not None:
            getattr(player, cmd)(t)
        if player is not None:
            if player.done and state['t_ref_end'] is None:
                state['t_ref_end'] = t
            fin = player.done and (skill.done(m, d, state) if skill.done else
                                   np.abs(d.qpos[7:] - traj.q[-1]).max() < skill.tol and np.abs(d.qvel[6:]).max() < 0.5)
        else:
            fin = skill.done(m, d, state) if skill.done else t >= skill.duration
        if fin:
            state.update(status='success', t_done=t); raise _Stop
        t_end = state['t_ref_end'] if player is not None else skill.duration
        if t_end is not None and t >= t_end + skill.timeout:
            state.update(status='timeout', reason=f'not settled {skill.timeout} s after the reference'); raise _Stop

    try:
        runner(m, d, ctrl, 3600.0, on_step=on_step)
    except _Stop:
        pass
    if state['status'] in ('aborted', 'cancelled'):
        state['phase'] = 'abort'
        q_hold, down = d.qpos[7:].copy(), sim.foot_forces(m, d)[:, 2] > F_ON
        safe = skill.abort or (balance_hold() if down.all() else joint_pdg())
        runner(m, d, safe(m, lambda d: (q_hold, np.zeros(12), np.zeros(12), down)), skill.safety.abort_hold_s,
                on_step=on_step)
    A = np.array(log)
    res.update(status=state['status'], reason=state['reason'], t_end=float(d.time), log=_split(A))
    res['metrics'] = metrics(m, res['log'], traj, lim, skill.safety, state['t_done'])
    return res


def _split(A):
    cols = dict(t=1, tau_ref=1, q=12, dq=12, tau=12, q_ref=12, stance=4, Fz=4, base=3, tilt=1, tilt_est=1, body=1,
                foot_xy=8, running=1)
    out, k = {}, 0
    for name, n in cols.items():
        out[name] = A[:, k] if n == 1 else A[:, k:k + n]; k += n
    for b in ('stance', 'body', 'running'):
        out[b] = out[b].astype(bool)
    return out


def metrics(m, log, traj, lim, safety, t_done):
    """Measured quality of one run (README, metrics). Tracking is over the running phase; falls and energy over everything."""
    run = log['running']; t = log['t']
    e = (log['q'] - log['q_ref'])[run]
    dt = DT
    k = max(1, int(round(0.01 / dt)))                         # jerk from 10 ms samples: 2 ms differences amplify noise
    jerk = lambda Q: np.sqrt(np.mean(np.diff(Q[::k], 3, axis=0) ** 2)) / (k * dt) ** 3 if len(Q[::k]) > 3 else 0.0  # noqa: E731
    contact = detect_contact(log['Fz'], F_ON, F_OFF)          # module 06 hysteresis
    out = dict(
        completion_s=None if t_done is None else float(t_done),
        joint_rms_error_rad=float(np.sqrt(np.mean(e ** 2))) if len(e) else None,
        joint_max_error_rad=float(np.abs(e).max()) if len(e) else None,
        jerk_rms_rad_s3=float(jerk(log['q'][run])), jerk_ref_rms_rad_s3=float(jerk(log['q_ref'][run])),
        max_tilt_deg=float(log['tilt'].max()), max_tilt_est_deg=float(log['tilt_est'].max()),
        attitude_est_error_deg=float(np.abs(log['tilt'] - log['tilt_est']).max()),
        fell=bool(log['body'].any() or log['tilt'].max() > safety.max_tilt_deg or log['base'][:, 2].min() < safety.min_base_height),
        contact_consistency=float(np.mean(contact[run] == log['stance'][run])) if run.any() else None,
        energy_J=float(np.sum(np.abs(log['tau'] * log['dq'])) * dt),
        peak_torque_frac=float(np.max(np.abs(log['tau']) / lim.tau_max)),
        base_z_start_m=float(log['base'][0, 2]), base_z_min_m=float(log['base'][:, 2].min()),
        base_z_end_m=float(log['base'][-1, 2]))
    st = log['stance'].all(0)                                  # feet planned down for the whole skill
    xy = log['foot_xy'].reshape(-1, 4, 2)
    out['max_foot_slip_m'] = float(np.linalg.norm(xy[:, st] - xy[0, st], axis=2).max()) if st.any() else 0.0
    if traj is None:            # timed controller (locomotion, balance_hold): no reference, no planned stance, feet may step
        out.update(dict.fromkeys(('joint_rms_error_rad', 'joint_max_error_rad', 'jerk_rms_rad_s3', 'jerk_ref_rms_rad_s3',
                                  'contact_consistency', 'max_foot_slip_m')))
    if traj is not None and traj.feet is not None and run.any():
        L, P = legs(m), []
        tgt = np.array([traj._at(traj.feet, x) for x in log['tau_ref'][run]])
        q = log['q'][run]
        for i, Li in enumerate(L):
            k = ~np.isnan(tgt[:, i, 0])                        # samples with a Cartesian target (not a joint hold)
            if k.any():
                P.append(np.linalg.norm(np.array([Li.fk(x[3 * i:3 * i + 3]) for x in q[k]]) - tgt[k, i], axis=1))
        out['foot_rms_error_m'] = float(np.sqrt(np.mean(np.concatenate(P) ** 2))) if P else None
    return out


def sequence(m, d, skills, rec=None, recover=None, monitor=None):
    """Run skills in order; stop at the first that does not succeed. If it was aborted or cancelled and `recover` is given,
    run recover from wherever the robot is (its precondition decides whether it may). Returns the list of results."""
    out = []
    for s in skills:
        r = run_skill(m, d, s, rec, monitor); out.append(r)
        if r['status'] != 'success':
            if recover is not None and r['status'] in ('aborted', 'cancelled'):
                out.append(run_skill(m, d, recover, rec))
            break
    return out


def return_to_stand(T=1.5, q_nom=sim.Q_STAND):
    """Recovery skill, any start with all four feet down: translate the body (feet planted, body_shift) until the mean foot
    position in the base frame equals that of the nominal stand q_nom. A joint-space move to q_nom would make the feet
    slide whenever the start posture is not a scaled copy of q_nom (README, pitfalls). Body rotation is not corrected."""
    def plan(m, d):
        L, q = legs(m), d.qpos[7:].copy()
        F = np.array([Li.fk(q[3 * i:3 * i + 3]) for i, Li in enumerate(L)])
        F_nom = np.array([Li.fk(q_nom[3 * i:3 * i + 3]) for i, Li in enumerate(L)])
        return body_shift(m, q, [((F - F_nom).mean(0), T)])
    return Skill('return_to_stand', plan, precondition=four_down)


def com_shift(lift, margin=0.04, T=1.0):
    """Skill for sequence() before a skill that lifts `lift` (a leg or a list): move the body, feet planted (body_shift), until
    the CoM is `margin` inside the support triangle of the other feet (com_offset, the kinematic form of module 09's
    xy_offset). joint_ct holds the shifted posture afterwards. Undo it with return_to_stand()."""
    plan = lambda m, d: body_shift(m, d.qpos[7:].copy(), [(com_offset(m, d.qpos[7:].copy(), lift, margin), T)])  # noqa: E731
    return Skill(f'com_shift_{lift}', plan, precondition=four_down)
