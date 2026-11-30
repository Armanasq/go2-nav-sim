"""TI02 walk across a lateral slope. Reuses stage 5 task 5.04 (run.walk on lib.side_scene with the run.SIDE_T crawl and its
drift_per_m definition). This file draws each seed's slope (8 to 15 deg; 5.04 swept 5, 10, 15, 20 deg), records the first
seed's attitude, foot-height spread and (with --video) a 4x time-lapse. Every number that decides a result is in the checks
of acceptance.json; the extra fields below are diagnostics only."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

REUSES = ('s05_terrain', 'run.walk', 'run.SIDE_T', 'lib.side_scene')
ANGLE_DEG = (8.0, 15.0)
X_GOAL = 0.6                  # m, as 5.04
SPAWN_S = 4.0                 # rest 2 s + stand up 2 s, not recorded
TRACK_M = 0.284               # feet at y = +-0.142 m


def spread(log, angle):
    """Diagnostic: median over the walk of (left feet mean z) - (right feet mean z), the leg-length difference the level trunk
    must absorb, against the prediction w tan(theta) with w the measured left-right foot y distance."""
    f = log['feet']                                          # (N, 4, 3) world foot centres, legs FL FR RL RR
    dz = 0.5 * (f[:, 0, 2] + f[:, 2, 2]) - 0.5 * (f[:, 1, 2] + f[:, 3, 2])
    w = 0.5 * (f[:, 0, 1] + f[:, 2, 1]) - 0.5 * (f[:, 1, 1] + f[:, 3, 1])
    return float(np.median(dz)), float(np.median(w)), float(np.median(w) * np.tan(np.deg2rad(angle)))


def attitude_figure(log, angle, path):
    import figstyle as fs
    import matplotlib.pyplot as plt
    t = log['t'] - log['t'][0]
    e = np.rad2deg(log['rpy'][:, :2] - log['ref_rpy'][:, :2])
    fig, ax = plt.subplots(2, 1, figsize=(6.4, 4.4), sharex=True)
    ax[0].plot(t, e[:, 0], color=fs.C['gt'], lw=1.0, label='roll error')
    ax[0].plot(t, e[:, 1], color=fs.C['est2'], lw=1.0, label='pitch error')
    for s in (3.0, -3.0):
        ax[0].axhline(s, color=fs.C['bad'], lw=0.8, ls=':')
    ax[0].set(ylabel='attitude error [deg]', title=f'TI02 seed 0, {angle:g} deg lateral slope (dotted: 3 deg limit)'); ax[0].legend(loc='upper right', ncol=2)
    ax[1].plot(t, 1e3 * (log['p'][:, 1] - log['p'][0, 1]), color=fs.C['est'], lw=1.0, label='lateral position (downhill is negative)')
    ax[1].plot(t, 1e3 * (log['p'][:, 0] - log['p'][0, 0]), color=fs.C['plan'], lw=1.0, label='forward position')
    ax[1].set(ylabel='base position [mm]', xlabel='time [s]'); ax[1].legend(loc='upper left')
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    S5 = ti.stage('s05_terrain')
    rows, per_seed, seeds = [], [], args.entry[f'{args.split}_seeds']
    outs, log0, a0 = [], None, None
    for k, s in enumerate(seeds):
        a = round(float(np.random.default_rng(s).uniform(*ANGLE_DEG)), 1)
        scene, rec = S5.G.side_scene(a), None
        if args.video and k == 0:
            rec = S5.G.Lapse(S5.G.model_for(scene), args.media / f'{args.id}_lateral_slope.mp4', speed=4.0, t_skip=SPAWN_S,
                             distance=1.6, azimuth=0, elevation=-12)
        r, log, _, pose = S5.walk(scene, X_GOAL, rec=rec, T=S5.SIDE_T)
        if rec is not None:
            _, o = S5.G.finish(rec, pose.d, args.media / f'{args.id}_lateral_slope.png', args.stage, {})
            outs += [f'media/{pathlib.Path(p).name}' for p in o]
        if k == 0:
            log0, a0 = log, a
        r = S5.slim(r)
        dz, w, pred = spread(log, a) if log is not None else (None, None, None)
        row = dict(success=bool(r['completed']), drift_per_m=abs(r['lateral_drift_m']) / r['distance_m'] if r.get('distance_m') else None,
                   **{k_: r.get(k_) for k_ in ('max_roll_error_deg', 'max_pitch_error_deg', 'max_stance_slip_m', 'n_other_contacts_max',
                                               'max_torque_fraction')})
        rows.append(row); per_seed.append(dict(seed=int(s), angle_deg=a, foot_z_spread_m=dz, foot_y_track_m=w, w_tan_theta_m=pred, **r))
        print(f'  seed {s}: {a} deg {r["outcome"]}', flush=True)
    measured = ti.worst(rows, lower=('max_roll_error_deg', 'max_pitch_error_deg', 'drift_per_m', 'max_stance_slip_m',
                                     'n_other_contacts_max', 'max_torque_fraction'))
    measured['success_rate'] = float(np.mean([r['success'] for r in rows]))
    name = f'{args.id}_{args.split}'
    ti.threshold_figure(rows, args.entry, args.figures / name, f'{args.id} per seed, 1 = threshold ({args.split})')
    outs.append(f'figures/{name}.png')
    if log0 is not None:
        attitude_figure(log0, a0, args.figures / f'{name}_attitude')
        outs.append(f'figures/{name}_attitude.png')
    return dict(measured=measured, per_seed=per_seed, outputs=outs, reuse=REUSES)
