"""EX01 crouch and rise: lower the body 0.10 m with the feet planted, hold, rise, on perturbed starts.

run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec'}; called by run.py (motionlab.stage_main). Steps: two plans that
must be rejected by the feasibility check (too fast, too deep), then the skill on every seed of args.split, a figure, and with
--video a recording of the first seed."""
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

DROP, T_MOVE, T_HOLD = 0.10, 1.2, 0.3
SPEC = dict(name='crouch_and_rise', kind='body', interp='quintic',
            moves=[[[0.0, 0.0, -DROP], T_MOVE], [[0.0, 0.0, -DROP], T_HOLD], [[0.0, 0.0, 0.0], T_MOVE]],
            controller=dict(type='joint_ct', wn=20.0, zeta=1.0), precondition='standing',
            safety=dict(max_tilt_deg=25.0, min_base_height=0.10), timeout=1.0, tol=0.03)


def rejections(entry):
    """The nominal plan 12.5 x faster, and a 0.20 m drop: both must fail the check before anything moves."""
    m, d, _ = ml.perturbed_start(entry['tuning_seeds'][0], entry['conditions'])
    skill = ml.build(SPEC)
    fast = ml.check(m, d, skill.plan(m, d).scaled(0.08))
    deep = ml.check(m, d, ml.build(dict(SPEC, moves=[[[0.0, 0.0, -0.20], T_MOVE]])).plan(m, d))
    nominal = ml.check(m, d, skill.plan(m, d))
    brief = lambda r: [dict(check=f['check'], value=f['value'], t=f['t']) for f in r['failures']]  # noqa: E731
    return dict(too_fast=brief(fast), too_deep=brief(deep), nominal_worst=nominal['worst']), not fast['ok'], not deep['ok']


def reference_height(log, plan):
    """Planned base height: start height minus the planned rise of the mean base-frame foot target."""
    fz = np.nanmean(plan.feet[:, :, 2], axis=1)
    return log['base'][0, 2] - (np.interp(log['tau_ref'], plan.t, fz) - fz[0])


def figure(runs, path):
    fig, ax = plt.subplots(1, 3, figsize=(12, 3.4))
    for r in runs:
        lg = r['log']; m, d, _ = ml.perturbed_start(r['condition']['seed'])        # same start: rebuild the plan for it
        z_ref = reference_height(lg, ml.build(SPEC).plan(m, d))
        ax[0].plot(lg['t'], lg['base'][:, 2], color=fs.C['gt'], lw=0.8)
        ax[0].plot(lg['t'], z_ref, color=fs.C['plan'], lw=0.8, ls='--')
        ax[1].plot(lg['t'], (lg['base'][:, 2] - z_ref) * 1e3, color=fs.C['est'], lw=0.8)
    ax[0].plot([], [], color=fs.C['gt'], label='measured (MuJoCo)'); ax[0].plot([], [], color=fs.C['plan'], ls='--', label='plan')
    ax[0].set(xlabel='time (s)', ylabel='base height (m)', title=f'{len(runs)} seeds'); ax[0].legend(loc='upper center')
    ax[1].set(xlabel='time (s)', ylabel='measured - plan (mm)', title='height tracking error')
    keys = [('joint_rms_error_rad', 0.02), ('foot_rms_error_m', 0.010), ('max_foot_slip_m', 0.008), ('peak_torque_frac', 0.6),
            ('max_tilt_deg', 3.0)]
    for i, (k, thr) in enumerate(keys):
        v = np.array([r['metrics'][k] for r in runs]) / thr
        ax[2].scatter(np.full(len(v), i) + np.linspace(-0.15, 0.15, len(v)), v, s=12,
                      color=[fs.C['good'] if x <= 1 else fs.C['bad'] for x in v])
    ax[2].axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[2].set_xticks(range(len(keys)), ['joint RMS', 'foot RMS', 'foot slip', 'peak torque', 'max tilt'], rotation=20)
    ax[2].set(ylabel='value / threshold', title='per seed, 1 = threshold', ylim=(0, 1.2))
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry = args.entry
    info, fast_rej, deep_rej = rejections(entry)
    video = args.media / f'{args.id}_crouch_and_rise.mp4'
    seeds = entry[f'{args.split}_seeds']
    rec = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.4, azimuth=150, elevation=-12, contacts=True)) \
        if args.video else None
    measured, runs = ml.evaluate(ml.build(SPEC), entry, args.split, rec_seed=seeds[0], rec_factory=rec)
    k = [r['metrics'] for r in runs]
    measured.update(min_drop_m=float(min(x['base_z_start_m'] - x['base_z_min_m'] for x in k)),
                    max_return_error_m=float(max(abs(x['base_z_end_m'] - x['base_z_start_m']) for x in k)),
                    too_fast_rejected=fast_rej, too_deep_rejected=deep_rej)
    name = f'{args.id}_crouch_and_rise' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, args.figures / name)
    per_seed = [dict(seed=r['condition']['seed'], friction_scale=r['condition']['friction_scale'],
                     payload_kg=r['condition']['payload_kg'], status=r['status'], reason=r['reason'], metrics=r['metrics'])
                for r in runs]
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=SPEC, feasibility=info)
