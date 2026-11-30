"""PB05 bow forward: body posture and IK. Pitch the trunk nose down by 0.30 rad about the centroid of the four planted feet
(foot targets R^T (f - c) + c in the base frame, module 04 IK, legs together), hold, return, on perturbed starts.

Skill: motionlab.Skill with plan = foot_paths x4 (quintic 2.0 s down) . hold 0.5 s . foot_paths x4 (2.0 s up), joint_ct (module 07).
The pitch is the base attitude relative to the start attitude, from the world quaternion; the CoM margin is module 08 on the
measured state. run(args) -> {'measured', 'per_seed', 'outputs', 'feasibility', 'plan'}."""
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules')]
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import balance as B  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from common import quat_to_R  # noqa: E402
from dynamics import Tree  # noqa: E402
from motionlab.trajectory import LEGS, legs, line, scaling  # noqa: E402

THETA, T_MOVE, T_HOLD = 0.30, 2.0, 0.5                      # rad, s, s
PROFILE = lambda t: scaling('quintic', np.clip(t / T_MOVE, 0, 1))[0] if np.isscalar(t) else scaling('quintic', np.clip(np.asarray(t) / T_MOVE, 0, 1))[0]  # noqa: E731
SAFETY = ml.Safety(max_tilt_deg=25.0, min_base_height=0.10)


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def bow_targets(m, q, theta):
    """Start feet F0 and bowed feet R^T (F0 - c) + c in the base frame, c = centroid of the feet (README, Theory)."""
    L = legs(m)
    F0 = np.array([l.fk(q[3 * i:3 * i + 3]) for i, l in enumerate(L)])
    c = F0.mean(0)
    return F0, (F0 - c) @ rot_y(theta) + c


def plan_bow(m, d, theta=THETA, t_move=T_MOVE, t_hold=T_HOLD):
    q0 = d.qpos[7:].copy()
    F0, Fn = bow_targets(m, q0, theta)
    down = ml.foot_paths(m, q0, {l: line(F0[i], Fn[i]) for i, l in enumerate(LEGS)}, t_move, stance=(True,) * 4)
    top = ml.hold(down.q[-1], t_hold)
    up = ml.foot_paths(m, down.q[-1], {l: line(Fn[i], F0[i]) for i, l in enumerate(LEGS)}, t_move, stance=(True,) * 4)
    return down.then(top).then(up)


def skill(theta=THETA):
    return ml.Skill('bow_forward', lambda m, d: plan_bow(m, d, theta), ml.joint_ct(wn=20.0, zeta=1.0), ml.standing,
                    safety=SAFETY, timeout=1.0, tol=0.03)


def pitch_of(qpos):
    R = quat_to_R(qpos[3:7])
    return np.arctan2(-R[2, 0], R[0, 0])


def one_run(seed, entry, theta=THETA, rec_factory=None):
    """One perturbed start. Returns the run result with the pitch and CoM-margin series added."""
    m, d, cond = ml.perturbed_start(seed, entry['conditions'])
    store = []

    def runner(m, d, ctrl, T, on_step=None):
        def step(m, d):
            store.append(np.r_[d.qpos, sim.foot_positions(m, d).ravel()])
            return on_step(m, d)
        return sim.run(m, d, ctrl, T, on_step=step)
    rec = rec_factory(m) if rec_factory else None
    r = ml.run_skill(m, d, skill(theta), rec=rec, runner=runner)
    if rec is not None:
        r['video'] = rec.close(); r['still'] = rec.still(d, pathlib.Path(r['video']).with_suffix('.png')) if r['video'] else None
        rec.__exit__()
    S = np.array(store); q = S[:, :19]
    lg = r['log']
    pitch = np.array([pitch_of(x) for x in q]); pitch -= pitch[0]
    T = Tree(m); k = np.arange(0, len(q), 5)
    mg = np.full(len(q), np.nan)
    for j in k:
        P = S[j, 19:].reshape(4, 3).copy(); P[:, 2] = 0.0
        mg[j] = B.margin(B.com(T, q[j]), B.hull(P))
    r.update(condition=cond, pitch=pitch, margin=mg, qpos0=q[0])
    return r


def pitch_metrics(r, theta=THETA):
    """Peak pitch, hold error (mean of the last 0.2 s of the hold against theta), return error (pitch at the end of the run)."""
    lg, p = r['log'], r['pitch']
    tr = lg['tau_ref']
    hold = (tr > T_MOVE + T_HOLD - 0.2) & (tr <= T_MOVE + T_HOLD) & lg['running']
    run = lg['running']
    return dict(bow_pitch_deg=float(np.degrees(p[run].max())),
                bow_pitch_error_deg=float(abs(np.degrees(p[hold].mean() - theta))),
                return_pitch_error_deg=float(abs(np.degrees(p[-1]))),
                min_com_margin_m=float(np.nanmin(r['margin'][run])))


def rejection(entry, theta=0.6):
    """A 0.6 rad bow must fail motionlab.check before anything moves."""
    m, d, _ = ml.perturbed_start(entry['tuning_seeds'][0], entry['conditions'])
    rep = ml.check(m, d, plan_bow(m, d, theta))
    nom = ml.check(m, d, plan_bow(m, d, THETA))
    brief = lambda x: [dict(check=f['check'], value=f['value'], t=f['t']) for f in x['failures']]  # noqa: E731
    return dict(too_deep=brief(rep), nominal_worst=nom['worst'], nominal_ok=bool(nom['ok'])), not rep['ok']


def figure(runs, path):
    fig, ax = plt.subplots(1, 4, figsize=(15, 3.4))
    th = np.degrees(THETA)
    for r in runs:
        lg = r['log']; t = lg['t']
        ax[0].plot(t, np.degrees(r['pitch']), color=fs.C['gt'], lw=0.8)
        ax[1].plot(t, np.degrees(r['pitch']) - th * PROFILE_FULL(lg['tau_ref']), color=fs.C['est'], lw=0.8)
        ax[2].plot(t, r['margin'] * 1e3, '.', ms=1.5, color=fs.C['gt'])
    tt = np.linspace(0, 4.5, 400)
    ax[0].plot(tt, th * PROFILE_FULL(tt), color=fs.C['plan'], ls='--', label='plan'); ax[0].plot([], [], color=fs.C['gt'], label='measured (MuJoCo)')
    ax[0].set(xlabel='time (s)', ylabel='pitch, nose down (deg)', title=f'{len(runs)} seeds'); ax[0].legend(loc='lower center')
    ax[1].axhline(1.5, color=fs.C['bad'], lw=0.8, ls=':'); ax[1].axhline(-1.5, color=fs.C['bad'], lw=0.8, ls=':')
    ax[1].set(xlabel='time (s)', ylabel='measured - plan (deg)', title='pitch tracking error')
    ax[2].axhline(90, color=fs.C['bad'], lw=0.8, ls=':'); ax[2].set(xlabel='time (s)', ylabel='CoM margin (mm)', title='module 08 margin, measured')
    keys = [('joint_rms_error_rad', 0.02), ('foot_rms_error_m', 0.01), ('max_foot_slip_m', 0.009), ('peak_torque_frac', 0.6)]
    for i, (k, thr) in enumerate(keys):
        v = np.array([r['metrics'][k] for r in runs]) / thr
        ax[3].scatter(np.full(len(v), i) + np.linspace(-0.15, 0.15, len(v)), v, s=12, color=[fs.C['good'] if x <= 1 else fs.C['bad'] for x in v])
    ax[3].axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[3].set_xticks(range(4), ['joint RMS', 'foot RMS', 'foot slip', 'peak torque'], rotation=20)
    ax[3].set(ylabel='value / threshold', title='per seed, 1 = threshold', ylim=(0, 1.2))
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def PROFILE_FULL(t):
    """Planned pitch fraction: quintic down over T_MOVE, hold T_HOLD, quintic up."""
    t = np.asarray(t, float)
    down = PROFILE(np.clip(t, 0, T_MOVE)); up = PROFILE(np.clip(t - T_MOVE - T_HOLD, 0, T_MOVE))
    return down - up


def run(args):
    entry = args.entry
    info, deep_rej = rejection(entry)
    video = args.media / f'{args.id}_bow_forward.mp4'
    seeds = entry[f'{args.split}_seeds']
    rec = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.6, azimuth=90, elevation=-8, contacts=True)) \
        if args.video else None
    runs = [one_run(s, entry, rec_factory=rec if s == seeds[0] else None) for s in seeds]
    pm = [pitch_metrics(r) for r in runs]
    measured = dict(success_rate=float(np.mean([r['status'] == 'success' for r in runs])),
                    n_falls=int(sum(r.get('metrics', {}).get('fell', False) for r in runs)), n_seeds=len(runs))
    for k in ml.protocol.LOWER_BETTER + ml.protocol.HIGHER_BETTER:
        v = [r['metrics'][k] for r in runs if r.get('metrics', {}).get(k) is not None]
        if v:
            measured[k] = float(max(v) if k in ml.protocol.LOWER_BETTER else min(v))
    measured.update(bow_pitch_deg=min(x['bow_pitch_deg'] for x in pm), bow_pitch_error_deg=max(x['bow_pitch_error_deg'] for x in pm),
                    return_pitch_error_deg=max(x['return_pitch_error_deg'] for x in pm),
                    min_com_margin_m=min(x['min_com_margin_m'] for x in pm), too_deep_rejected=deep_rej)
    name = f'{args.id}_bow_forward' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, args.figures / name)
    per_seed = [dict(seed=r['condition']['seed'], friction_scale=r['condition']['friction_scale'], payload_kg=r['condition']['payload_kg'],
                     status=r['status'], reason=r['reason'], metrics=r['metrics'], **p) for r, p in zip(runs, pm)]
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, feasibility=info,
                plan=dict(theta_rad=THETA, t_move_s=T_MOVE, t_hold_s=T_HOLD, controller='joint_ct wn=20 zeta=1'))
