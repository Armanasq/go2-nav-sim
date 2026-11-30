"""PB08 lift one front leg: three-leg balance. Shift the body so the CoM is inside the triangle of FR, RL, RR, lift the front-left
foot 0.05 m, hold, put it back, return to the standing posture, on perturbed starts.

sequence(com_shift('FL', 0.04, 1.0), lift_hold_lower, return_to_stand(1.0)): module 09's xy offset (com_offset), module 04 IK for the
foot path, module 07 stance computed torque on the feet that are planned down, module 08 for the CoM, hull and margin, module 11 for
the attitude estimate that guards each skill. The force prediction is module 08's three-foot statics on the measured CoM and feet.
run(args) -> {'measured', 'per_seed', 'outputs', 'details'}."""
import dataclasses
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules')]
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import balance as B  # noqa: E402
import figstyle as fs  # noqa: E402
from common import G  # noqa: E402
from dynamics import Tree  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

LEG, LIFT, MARGIN = 'FL', 0.05, 0.05              # lifted leg, m of foot lift, m of CoM margin asked of the shift
T_SHIFT, T_LIFT, T_HOLD, T_LOWER, T_RET = 1.0, 1.0, 1.0, 1.0, 1.0
FL = 0                                            # index of FL in sim.LEGS order
STANCE3 = [1, 2, 3]
F_ON, F_OFF = ml.skill.F_ON, ml.skill.F_OFF       # N, module 11 contact hysteresis


def joint_ct_i(wn=20.0, zeta=1.0, ki=10.0, kz=10.0, zmax=0.05, cmax=0.02, tau_decay=0.2):
    """Module 07 stance computed torque on the planned stance feet, plus two integrators on a leg that is planned in swing, both
    added to the reference so that the law of module 07 itself is unchanged.
    (1) Joint integral z' = ki e. The MJCF joints carry Coulomb friction (frictionloss 0.2 N m) that the rigid-body model of
        module 05 lacks, so a swing leg held by a PD law of stiffness M wn^2 stops about frictionloss / (M wn^2) short.
    (2) Foot-position integral c' = kz R^T (p_target - p), p the foot centre in the world. The plan is a base-frame path, and the
        base itself drifts, dips and rolls by a few millimetres when the leg unloads. p_target is the foot's world position when
        the leg left the floor plus the planned base-frame displacement rotated by the base attitude at that moment, so the foot
        goes up and comes down where it would have if the body had not moved. c moves the base-frame target (module 04 IK).
    ki and kz stay below 2 zeta wn (the Routh limit of an integrator on a critically damped loop, 40 s^-1 here). Both decay with
    tau_decay s once the leg is in stance; (2) also decays while the foot touches the floor (anti-windup: the floor, not the
    controller, holds it there). The foot is leg FL."""
    def make(m, ref):
        z, c, dt = np.zeros(12), np.zeros(3), m.opt.timestep
        L, idx, s0 = ml.legs(m)[FL], sim.index(m), {}

        def ref2(d):
            q_d, v_d, a_d, st = ref(d)
            sw = np.repeat(~np.asarray(st, bool), 3)
            z[:] = np.where(sw, np.clip(z + dt * ki * (q_d - d.qpos[7:]), -zmax, zmax), z * np.exp(-dt / tau_decay))
            q_c, F, p = q_d + z, L.fk(q_d[:3]), d.geom_xpos[idx.feet[FL]].copy()
            if not s0:
                s0.update(F=F, p=p, R=sim.base_pose(d)[2])
            touching = sim.foot_forces(m, d)[FL, 2] > F_OFF
            if not st[FL] and not touching:
                err = s0['p'] + s0['R'] @ (F - s0['F']) - p
                c[:] = np.clip(c + dt * kz * (sim.base_pose(d)[2].T @ err), -cmax, cmax)
            else:
                c[:] *= np.exp(-dt / tau_decay)
            if np.abs(c).max() > 1e-6:
                sol = L.ik_closed_form(L.fk(q_c[:3]) + c)
                if len(sol):
                    q_c[:3] = sol[np.argmin(np.abs(sol - q_c[:3]).sum(1))]
            return q_c, v_d, a_d, st
        return ml.joint_ct(wn, zeta)(m, ref2)
    return make


def lift_hold_lower(wn=20.0, zeta=1.0, ki=10.0):
    """Skill: the lifted leg goes up LIFT m (line, T_LIFT), holds T_HOLD, comes down to where it was (T_LOWER); the other three
    feet are planned down all the time (joint_ct holds them still by inverse dynamics). The foot is planned in contact again on
    the last sample only, so the touchdown check sees it land."""
    def plan(m, d):
        q = d.qpos[7:].copy(); L = ml.legs(m)
        F = L[FL].fk(q[:3])
        up = F + np.array([0.0, 0.0, LIFT])
        sw = (False, True, True, True)
        a = ml.foot_paths(m, q, {LEG: ml.line(F, up)}, T_LIFT, stance=sw)
        b = ml.hold(a.q[-1], T_HOLD, sw)
        c = ml.foot_paths(m, a.q[-1], {LEG: ml.line(up, F)}, T_LOWER, stance=sw)
        c.stance[-1] = True
        return a.then(b).then(c)
    return ml.Skill(f'lift_{LEG}', plan, joint_ct_i(wn, zeta, ki), precondition=ml.skill.four_down,
                    safety=ml.Safety(max_tilt_deg=25.0, min_base_height=0.10), timeout=1.0, tol=0.03)


def pipeline(wn=20.0, zeta=1.0, ki=10.0):
    return [ml.com_shift(LEG, MARGIN, T_SHIFT), lift_hold_lower(wn, zeta, ki), ml.return_to_stand(T_RET)]


class Probe:
    """Per-step recorder passed as `rec` to run_skill (called every physics step): time, base pose, joint state, foot world
    positions and normal forces; the CoM is computed afterwards. Forwards to a sim.Recorder when one is given."""
    def __init__(self, m, video=None):
        self.m, self.video, self.rows = m, video, []

    def __call__(self, m, d):
        self.rows.append((d.time, d.qpos.copy(), sim.foot_positions(m, d), sim.foot_forces(m, d)[:, 2]))
        if self.video is not None:
            self.video(m, d)

    def arrays(self):
        t, Q, P, F = (np.array(x) for x in zip(*self.rows))
        return t, Q, P, F


def predict_forces(P, c, mass):
    """Module 08 three-foot statics: F1 + F2 + F3 = m g, sum F_i p_i = m g c (horizontal plane). P (3, 2+) feet, c CoM (world)."""
    A = np.vstack([np.ones(3), P[:, 0], P[:, 1]])
    return np.linalg.solve(A, mass * G * np.array([1.0, c[0], c[1]]))


def analyse(m, probe, res):
    """The task metrics of one run from the probe and the three results of the sequence (README, Measurement)."""
    t, Q, P, F = probe.arrays()
    s0, s1, s2 = res[0]['t_start'], res[1]['t_start'], res[2]['t_start'] if len(res) > 2 else res[1]['t_end']
    t_end = res[-1]['t_end']
    z0 = P[np.searchsorted(t, s1), FL, 2]; xy0 = P[np.searchsorted(t, s1), FL, :2]
    hold = (t >= s1 + T_LIFT) & (t <= s1 + T_LIFT + T_HOLD)
    h = P[hold, FL, 2] - z0
    mass = float(m.body_subtreemass[sim.index(m).base]); T = Tree(m)
    k = np.flatnonzero((t >= s1) & (t <= s1 + T_LIFT + T_HOLD + T_LOWER))[::5]       # lift, hold, lower, every 10 ms
    com = np.array([B.com(T, Q[i]) for i in k])
    V = [B.hull(P[i, STANCE3, :2]) for i in k]
    marg = np.array([B.margin(c, v) for c, v in zip(com, V)])
    hk = np.flatnonzero(hold)[::5]
    ck = np.array([B.com(T, Q[i]) for i in hk])
    pred = np.array([predict_forces(P[i, STANCE3, :2], c, mass) for i, c in zip(hk, ck)])
    sel = (t[hk] >= s1 + T_LIFT + 0.5)                                             # the last 0.5 s of the hold: statics holds
    ferr = np.abs(F[hk][:, STANCE3] - pred)
    rest = (t >= s1) & (t <= t_end)
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (Q[:, 4] ** 2 + Q[:, 5] ** 2), -1, 1)))
    xy = P[:, STANCE3, :2]
    i0 = np.searchsorted(t, s0)
    lowered = np.searchsorted(t, s1 + T_LIFT + T_HOLD + T_LOWER + 0.3)             # touchdown plus 0.3 s of settling
    out = dict(
        lift_height_m=float(h.min()), lift_height_max_m=float(h.max()), lift_height_error_m=float(np.abs(h - LIFT).max()),
        lifted_foot_max_Fz_N=float(F[hold, FL].max()),
        stance_foot_min_Fz_N=float(F[hold][:, STANCE3].min()),
        place_error_m=float(np.linalg.norm(P[lowered, FL, :2] - xy0)),
        min_com_margin_m=float(marg.min()),
        three_leg_force_error_N=float(ferr[sel].max()),
        three_leg_force_error_mean_N=float(ferr[sel].mean()),
        max_tilt_deg=float(tilt[i0:].max()),
        max_foot_slip_m=float(np.linalg.norm(xy[i0:] - xy[i0], axis=2).max()),
        peak_torque_frac=float(max(r['metrics']['peak_torque_frac'] for r in res)),
        total_s=float(t_end - s0), base_z_min_m=float(Q[i0:, 2].min()))
    return out, dict(t=t - s0, h=P[:, FL, 2] - z0, F=F, k=(t[k] - s0), marg=marg, hk=(t[hk] - s0), ferr=ferr, pred=pred,
                     meas=F[hk][:, STANCE3], s1=s1 - s0, tilt=tilt, slip=np.linalg.norm(xy - xy[i0], axis=2))


def run_one(seed, entry, video=None, wn=20.0, zeta=1.0, ki=10.0):
    m, d, cond = ml.perturbed_start(seed, entry['conditions'])
    probe = Probe(m, video(m) if video else None)
    res = ml.sequence(m, d, pipeline(wn, zeta, ki), rec=probe, recover=ml.return_to_stand())
    status = [r['status'] for r in res]
    ok = len(res) == 3 and all(s == 'success' for s in status)
    out = dict(seed=int(seed), friction_scale=cond['friction_scale'], payload_kg=cond['payload_kg'], status=status,
               reasons=[r.get('reason', '') for r in res],
               fell=bool(any(r.get('metrics', {}).get('fell', False) for r in res)), ok=ok)
    trace = None
    if ok:
        out['metrics'], trace = analyse(m, probe, res)
    return out, trace, (m, d, probe)


def figure(runs, traces, path):
    fig, ax = plt.subplots(1, 4, figsize=(15, 3.4))
    for r, tr in zip(runs, traces):
        if tr is None:
            continue
        ax[0].plot(tr['t'], tr['h'] * 1e3, color=fs.C['gt'], lw=0.8); ax[0].plot(tr['t'], tr['F'][:, FL], color=fs.C['est'], lw=0.5)
        ax[1].plot(tr['k'], tr['marg'] * 1e3, color=fs.C['gt'], lw=0.8)
        ax[2].plot(tr['pred'].ravel(), tr['meas'].ravel(), '.', ms=2, color=fs.C['gt'])
        ax[3].plot(tr['t'], tr['slip'].max(1) * 1e3, color=fs.C['gt'], lw=0.8)
    ax[0].axhline(LIFT * 1e3, color=fs.C['plan'], ls='--', lw=0.8)
    ax[0].set(xlabel='time (s)', ylabel='FL foot height (mm), FL force (N)', title='lift, hold, lower')
    ax[1].axhline(25, color=fs.C['bad'], ls=':', lw=0.8)
    ax[1].set(xlabel='time (s)', ylabel='CoM margin to FR-RL-RR (mm)', title='margin, threshold 25 mm')
    lim = [0, 90]; ax[2].plot(lim, lim, color=fs.C['plan'], lw=0.8, ls='--')
    ax[2].set(xlabel='predicted (N)', ylabel='measured (N)', title='three-foot statics, hold')
    ax[3].axhline(9, color=fs.C['bad'], ls=':', lw=0.8)
    ax[3].set(xlabel='time (s)', ylabel='stance-foot slip (mm)', title='slip, threshold 9 mm')
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry = args.entry
    seeds = entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_lift_front_leg.mp4'
    fac = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.6, azimuth=140, elevation=-12, contacts=True)) \
        if args.video else None
    runs, traces, per_seed = [], [], []
    for s in seeds:
        r, tr, (m, d, probe) = run_one(s, entry, fac if s == seeds[0] else None)
        if probe.video is not None:
            r['video'] = str(probe.video.close()); probe.video.still(d, pathlib.Path(r['video']).with_suffix('.png')); probe.video.__exit__()
        runs.append(r); traces.append(tr); per_seed.append(r)
    ok = [r for r in runs if r['ok']]
    keys = ['lift_height_m', 'lift_height_error_m', 'lifted_foot_max_Fz_N', 'stance_foot_min_Fz_N', 'place_error_m',
            'min_com_margin_m', 'three_leg_force_error_N', 'max_tilt_deg', 'max_foot_slip_m', 'peak_torque_frac', 'total_s']
    lo = {'lift_height_m', 'stance_foot_min_Fz_N', 'min_com_margin_m'}
    measured = dict(success_rate=float(np.mean([r['ok'] for r in runs])), n_falls=int(sum(r['fell'] for r in runs)), n_seeds=len(runs))
    for k in keys:
        v = [r['metrics'][k] for r in ok]
        if v:
            measured[k] = float(min(v) if k in lo else max(v))
    name = f'{args.id}_lift_front_leg' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, traces, args.figures / name)
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs,
                details=dict(pipeline=[f'com_shift({LEG!r}, {MARGIN}, {T_SHIFT})', f'lift {LIFT} m, hold {T_HOLD}, lower, {T_LIFT}/{T_LOWER} s',
                                        f'return_to_stand({T_RET})']))
