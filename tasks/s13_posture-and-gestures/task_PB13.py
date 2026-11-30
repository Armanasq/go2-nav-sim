"""PB13 Maintain a rear-supported posture: stand, fold into the rear-supported kneel (hind calves on the floor, front legs folded up),
hold 5 s with a 10 N lateral push of 0.1 s at 2 s, unfold and stand. Controller: whole-body GRF QP over the contacts the simulator
reports plus joint PD (pb13_wbc.RearSupport). Measured values are the worst case over the seeds of the split; definitions in README.md
(Measurement) and notes/PB13.md. Thresholds, seeds, conditions: acceptance.json['PB13']."""
import pathlib
import sys

import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import pb13_wbc as W  # noqa: E402
import scenes  # noqa: E402
import motionlab as ml  # noqa: E402
import balance as B  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

STATUS = 'built'
WEIGHT_PUSH_S = 2.0                                  # push 2 s into the hold
KP, KD, CTRL_DT = 80.0, 3.0, 0.004                   # joint PD gains (N m/rad, N m s/rad) and control period
TILT_FALL_DEG, Z_FALL_M = 50.0, 0.12


def tilt_pitch_roll(d):
    R = sim.base_pose(d)[2]
    return (float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))), float(np.degrees(np.arcsin(-R[2, 0]))),
            float(np.degrees(np.arctan2(R[2, 1], R[2, 2]))))


def support_margin(m, d, T, rear_geoms, fmin=0.5):
    """Signed distance (m) from the CoM's ground projection to the convex hull of the rear-support contact points (floor contacts of the
    base and hind legs carrying more than fmin N). -inf with fewer than three points."""
    P, f6 = [], np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        if 0 not in (c.geom1, c.geom2):
            continue
        g = int(c.geom2 if c.geom1 == 0 else c.geom1)
        if g in rear_geoms:
            mujoco.mj_contactForce(m, d, i, f6)
            if f6[0] > fmin:
                P.append(c.pos[:2].copy())
    if len(P) < 3:
        return -np.inf
    V = B.hull(np.array(P))
    return B.margin(B.com(T, d.qpos.copy())[:2], V) if len(V) >= 3 else -np.inf


def slide_step(m, d, geoms, acc, dt):
    """Add to acc[geom] (2-vector) the sliding displacement of each rear-support geom over dt: the velocity of its material point at the
    floor contact, tangential to the floor (the floor is fixed), averaged over the geom's contact points. A foot sphere that rolls without
    slipping adds nothing although its centre moves, and jitter adds nothing on average: the sum is a net displacement."""
    v6, vs, n = np.zeros(6), {}, {}
    for i in range(d.ncon):
        c = d.contact[i]
        if 0 not in (c.geom1, c.geom2):
            continue
        g = int(c.geom2 if c.geom1 == 0 else c.geom1)
        if g in geoms:
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_GEOM, g, v6, 0)       # [omega, v] at the geom centre, world axes
            v = v6[3:] + np.cross(v6[:3], c.pos - d.geom_xpos[g])
            vs[g] = vs.get(g, 0.0) + v[:2]; n[g] = n.get(g, 0) + 1
    for g, v in vs.items():
        acc[g] = acc.get(g, np.zeros(2)) + v / n[g] * dt


def run_seed(seed, entry, hold, video=None):
    """One execution from perturbed_start(seed). Returns (metrics, log dict, plan)."""
    cond = entry['conditions']
    m, d, c = ml.perturbed_start(seed, cond)
    plan = W.Plan(m, d, hold)
    t0 = d.time                                                      # perturbed_start leaves the clock at its settle time
    ctrl = W.RearSupport(m, lambda tt: plan(tt - t0), kp=KP, kd=KD)
    idx, weight = sim.index(m), float(m.body_subtreemass[1]) * B.G
    t_push, t_h0, t_h1 = W.T_UP + WEIGHT_PUSH_S, W.T_UP, W.T_UP + W.T_HOLD
    rec = sim.Recorder(m, video, width=960, height=540, distance=1.5, azimuth=150, elevation=-10, contacts=True) if video else None
    n_ctrl = {'k': 0}
    slide = {}
    L = dict(t=[], tilt=[], pitch=[], roll=[], z=[], q=[], q_d=[], front=[], rump=[], other=[], margin=[], slip=[], res=[], vbase=[])
    rear_geoms = ctrl.rear_geoms

    def on_step(m, d):
        t = d.time - t0
        if t_push <= t < t_push + cond['push_s']:                      # lateral = the base's y axis projected on the floor
            ey = sim.base_pose(d)[2][:, 1].copy(); ey[2] = 0.0
            d.xfrc_applied[idx.base, :3] = cond['push_N'] * ey / np.linalg.norm(ey)
        else:
            d.xfrc_applied[idx.base, :3] = 0.0
        if rec is not None:
            rec(m, d)
        slide_step(m, d, ctrl.rear_geoms, slide, m.opt.timestep)
        n_ctrl['k'] += 1
        if n_ctrl['k'] % 5:                                           # log at 100 Hz
            return
        cr = scenes.contact_report(m, d)
        tl, pt, rl = tilt_pitch_roll(d)
        L['t'].append(t); L['tilt'].append(tl); L['pitch'].append(pt); L['roll'].append(rl); L['z'].append(float(d.qpos[2]))
        L['q'].append(d.qpos[7:].copy()); L['q_d'].append(plan(t)[0].copy())
        L['front'].append(float(cr['feet'][0] + cr['feet'][1] + cr['front_legs']) / weight)
        L['rump'].append(float(cr['rump'])); L['other'].append(float(cr['other']))
        L['margin'].append(support_margin(m, d, ctrl.T, rear_geoms) if t_h0 - 0.5 <= t <= t_h1 + 0.5 else np.nan)
        L['slip'].append(max((float(np.linalg.norm(v)) for v in slide.values()), default=0.0))
        L['res'].append(ctrl.log[-1]['res'] if ctrl.log else np.nan)
        L['vbase'].append(float(np.linalg.norm(d.qvel[:3])))

    sim.run(m, d, ctrl, W.T_PLAN + 0.5, ctrl_dt=CTRL_DT, on_step=on_step)
    out = {}
    if rec is not None:
        out['video'] = rec.close(); out['still'] = rec.still(d, pathlib.Path(out['video']).with_suffix('.png')) if out['video'] else None
        rec.__exit__()
    A = {k: np.array(v) for k, v in L.items()}
    t = A['t']; hold_m = (t >= t_h0) & (t <= t_h1)
    err = A['q'] - A['q_d']
    pitch_ref = np.median(A['pitch'][(t >= t_h0 + 0.2) & (t <= t_h0 + 1.0)])
    roll_ref = np.median(A['roll'][(t >= t_h0 + 0.2) & (t <= t_h0 + 1.0)])
    late = hold_m & (t >= t_h0 + 0.2)
    ok_hold = (A['front'] <= entry['checks']['front_load_frac']['max']) & (A['tilt'] <= entry['checks']['max_tilt_deg']['max'])
    bad = np.flatnonzero(~ok_hold[hold_m])
    hold_s = float(bad[0] * 0.01) if len(bad) else float(t_h1 - t_h0)
    # recovery: first time after the push ends that pitch and roll are within 0.5 deg of their pre-push values and the base is slower than 1 cm/s, for good
    pre = (t >= t_push - 0.5) & (t < t_push)
    p0, r0 = np.median(A['pitch'][pre]), np.median(A['roll'][pre])
    post = t >= t_push + cond['push_s']
    settled = (np.abs(A['pitch'] - p0) < 0.5) & (np.abs(A['roll'] - r0) < 0.5) & (A['vbase'] < 0.01)
    s_post = settled[post & hold_m]
    notok = np.flatnonzero(~s_post)
    recovery = float((notok[-1] + 1) * 0.01) if len(notok) else 0.0
    if len(notok) and notok[-1] == len(s_post) - 1:
        recovery = float('inf')
    done = (t >= W.T_PLAN) & (np.abs(err).max(1) < 0.03) & (np.abs(np.gradient(A['q'], 0.01, axis=0)).max(1) < 0.5)
    total_s = float(t[np.argmax(done)]) if done.any() else float('inf')
    fell = bool((A['tilt'] > TILT_FALL_DEG).any() or (A['z'] < Z_FALL_M).any())
    m_hold = A['margin'][hold_m]
    resid = np.array([l['res'] for l in ctrl.log if t_h0 <= l['t'] - t0 <= t_h1])
    met = dict(hold_s=hold_s, pitch_drift_deg=float(np.abs(A['pitch'][late] - pitch_ref).max()), push_recovery_s=recovery,
               grf_residual_frac=float(resid.max()), front_load_frac=float(A['front'][hold_m].max()),
               rump_slip_m=float(A['slip'].max()), rear_support_com_margin_m=float(np.nanmin(m_hold)),
               max_tilt_deg=float(A['tilt'].max()), joint_rms_error_rad=float(np.sqrt(np.mean(err ** 2))), total_s=total_s,
               fell=fell, max_rump_force_N=float(A['rump'].max()), max_other_force_N=float(A['other'].max()),
               max_joint_error_rad=float(np.abs(err).max()), pitch_hold_deg=float(pitch_ref), front_load_max_all=float(A['front'].max()),
               front_reach_fail=plan.reach_fail is not None)
    met['success'] = bool(not fell and np.isfinite(total_s))
    return met, A, plan, c, out


def figure(runs, entry, path):
    fig, ax = plt.subplots(1, 4, figsize=(15, 3.5))
    t_h0 = W.T_UP
    for met, A, plan, c, _ in runs:
        ax[0].plot(A['t'], -np.array(A['pitch']), color=fs.C['est'], lw=0.7)
        ax[1].plot(A['t'], A['front'] * 100, color=fs.C['gt'], lw=0.7)
        ax[2].plot(A['t'], np.abs(A['q'] - A['q_d']).max(1), color=fs.C['plan'], lw=0.7)
    for a in ax[:3]:
        a.axvspan(W.T_UP, W.T_UP + W.T_HOLD, color=fs.C['fill'], zorder=0); a.axvline(W.T_UP + WEIGHT_PUSH_S, color=fs.C['bad'], lw=0.8, ls=':')
        a.set_xlabel('time (s)')
    ax[0].set(ylabel='nose-up pitch (deg)', title=f'{len(runs)} seeds, hold shaded, push dotted')
    ax[1].axhline(entry['checks']['front_load_frac']['max'] * 100, color=fs.C['bad'], lw=0.8, ls='--')
    ax[1].set(ylabel='front-leg floor force (% of weight)', title='front legs load', ylim=(0, 60))
    ax[2].axhline(0.03, color=fs.C['bad'], lw=0.8, ls='--'); ax[2].set(ylabel='max joint error (rad)', title='tracking', yscale='log')
    keys = [('hold_s', 5.0, 'min'), ('pitch_drift_deg', 2.0, 'max'), ('push_recovery_s', 2.0, 'max'), ('grf_residual_frac', 0.02, 'max'),
            ('front_load_frac', 0.02, 'max'), ('rump_slip_m', 0.02, 'max'), ('joint_rms_error_rad', 0.03, 'max'), ('max_tilt_deg', 38.0, 'max'),
            ('total_s', 14.0, 'max')]
    for i, (k, thr, kind) in enumerate(keys):
        v = np.array([r[0][k] for r in runs]) / thr
        good = v >= 1 if kind == 'min' else v <= 1
        ax[3].scatter(np.full(len(v), i) + np.linspace(-0.2, 0.2, len(v)), np.minimum(v, 2), s=10, color=[fs.C['good'] if g else fs.C['bad'] for g in good])
    ax[3].axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[3].set_xticks(range(len(keys)), ['hold', 'pitch drift', 'recovery', 'residual', 'front load', 'slip', 'joint RMS', 'tilt', 'total'], rotation=30)
    ax[3].set(ylabel='value / threshold, 1 = threshold', title='per seed', ylim=(0, 2.1))
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry, seeds = args.entry, args.entry[f'{args.split}_seeds']
    hold = W.settled_hold()
    video = args.media / 'PB13_rear_supported.mp4' if args.video else None
    runs = [run_seed(s, entry, hold, video if (video and s == seeds[0]) else None) for s in seeds]
    mets = [r[0] for r in runs]
    measured = dict(success_rate=float(np.mean([x['success'] for x in mets])), n_falls=int(sum(x['fell'] for x in mets)), n_seeds=len(mets))
    lower = ['pitch_drift_deg', 'push_recovery_s', 'grf_residual_frac', 'front_load_frac', 'rump_slip_m', 'max_tilt_deg', 'joint_rms_error_rad', 'total_s']
    for k in lower:
        measured[k] = float(max(x[k] for x in mets))
    measured['hold_s'] = float(min(x['hold_s'] for x in mets))
    measured['rear_support_com_margin_m'] = float(min(x['rear_support_com_margin_m'] for x in mets))
    name = 'PB13_rear_supported' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, entry, args.figures / name)
    per_seed = [dict(seed=s, friction_scale=r[3]['friction_scale'], payload_kg=r[3]['payload_kg'], **r[0]) for s, r in zip(seeds, runs)]
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, details=dict(posture=dict(pitch_deg=float(np.degrees(hold['pitch'])))))
