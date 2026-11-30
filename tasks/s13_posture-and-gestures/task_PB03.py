"""PB03 crouch and rise: body-height control. Lower the body 0.14 m with the feet planted, hold, rise, on perturbed starts.

Same skill pattern as EX01 (stage_template) at a deeper height change; adds the planned-versus-measured base height as the
controlled quantity. run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec', 'feasibility'}; also called by PB03_main.py
with ENTRY when acceptance.json has no PB03 entry yet."""
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules')]
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

DROP, T_MOVE, T_HOLD, LEG = 0.14, 1.6, 0.4, 0.213          # m, s, s, m (thigh = calf length)
SPEC = dict(name='crouch_and_rise_deep', kind='body', interp='quintic',
            moves=[[[0.0, 0.0, -DROP], T_MOVE], [[0.0, 0.0, -DROP], T_HOLD], [[0.0, 0.0, 0.0], T_MOVE]],
            controller=dict(type='joint_ct', wn=20.0, zeta=1.0), precondition='standing',
            safety=dict(max_tilt_deg=25.0, min_base_height=0.10), timeout=1.0, tol=0.03)
ENTRY = {
    "title": "Crouch and rise",
    "checks": {
        "success_rate": {"min": 1.0}, "n_falls": {"equals": 0},
        "joint_rms_error_rad": {"max": 0.02}, "foot_rms_error_m": {"max": 0.010},
        "min_drop_m": {"min": 0.130}, "max_return_error_m": {"max": 0.005},
        "height_rms_error_m": {"max": 0.003}, "height_max_error_m": {"max": 0.006},
        "max_tilt_deg": {"max": 3.0}, "contact_consistency": {"min": 0.99}, "completion_s": {"max": 4.1},
        "peak_torque_frac": {"max": 0.6}, "max_foot_slip_m": {"max": 0.009},
        "too_fast_rejected": {"equals": True}, "too_deep_rejected": {"equals": True}},
    "tuning_seeds": [0, 1, 2],
    "heldout_seeds": [1000, 1001, 1002, 1003, 1004, 1005, 1006, 1007, 1008, 1009],
    "conditions": {"joint_offset_sd_rad": 0.03, "friction_scale": [0.5, 1.0], "payload_kg": [0.0, 1.5], "settle_s": 0.5}}


def rejections(entry):
    """The nominal plan 20 x faster, and a 0.20 m drop: both must fail the check before anything moves."""
    m, d, _ = ml.perturbed_start(entry['tuning_seeds'][0], entry['conditions'])
    skill = ml.build(SPEC)
    fast = ml.check(m, d, skill.plan(m, d).scaled(0.05))
    deep = ml.check(m, d, ml.build(dict(SPEC, moves=[[[0.0, 0.0, -0.20], T_MOVE]])).plan(m, d))
    nominal = ml.check(m, d, skill.plan(m, d))
    brief = lambda r: [dict(check=f['check'], value=f['value'], t=f['t']) for f in r['failures']]  # noqa: E731
    return dict(too_fast=brief(fast), too_deep=brief(deep), nominal_worst=nominal['worst']), not fast['ok'], not deep['ok']


def reference_height(log, plan):
    """Planned base height: start height minus the planned rise of the mean base-frame foot target (feet planted)."""
    fz = np.nanmean(plan.feet[:, :, 2], axis=1)
    return log['base'][0, 2] - (np.interp(log['tau_ref'], plan.t, fz) - fz[0])


def height_errors(runs, entry):
    """Per run: RMS and max of |measured base height - planned base height| while the skill runs."""
    out = []
    for r in runs:
        lg = r['log']; m, d, _ = ml.perturbed_start(r['condition']['seed'], entry['conditions'])
        e = (lg['base'][:, 2] - reference_height(lg, ml.build(SPEC).plan(m, d)))[lg['running']]
        out.append((float(np.sqrt(np.mean(e ** 2))), float(np.abs(e).max())))
    return out


def figure(runs, errs, path):
    fig, ax = plt.subplots(1, 4, figsize=(15, 3.4))
    for r in runs:
        lg = r['log']; m, d, _ = ml.perturbed_start(r['condition']['seed'])
        z_ref = reference_height(lg, ml.build(SPEC).plan(m, d))
        ax[0].plot(lg['t'], lg['base'][:, 2], color=fs.C['gt'], lw=0.8); ax[0].plot(lg['t'], z_ref, color=fs.C['plan'], lw=0.8, ls='--')
        ax[1].plot(lg['t'], (lg['base'][:, 2] - z_ref) * 1e3, color=fs.C['est'], lw=0.8)
    ax[0].plot([], [], color=fs.C['gt'], label='measured (MuJoCo)'); ax[0].plot([], [], color=fs.C['plan'], ls='--', label='plan')
    ax[0].set(xlabel='time (s)', ylabel='base height (m)', title=f'{len(runs)} seeds'); ax[0].legend(loc='upper center')
    ax[1].set(xlabel='time (s)', ylabel='measured - plan (mm)', title='height tracking error')
    drop = np.linspace(0, 0.17, 100)                                   # IK of the planted foot: H = 2 L cos(thigh angle)
    th0 = 0.9
    ax[2].plot(drop * 1e3, np.arccos(np.clip((2 * LEG * np.cos(th0) - drop) / (2 * LEG), -1, 1)), color=fs.C['plan'], label='thigh, IK')
    ax[2].plot(drop * 1e3, -2 * np.arccos(np.clip((2 * LEG * np.cos(th0) - drop) / (2 * LEG), -1, 1)), color=fs.C['plan'], ls='--', label='calf = -2 x thigh')
    for r in runs:
        lg = r['log']; z = lg['base'][0, 2] - lg['base'][:, 2]
        ax[2].plot(z * 1e3, lg['q'][:, 1], '.', ms=1.5, color=fs.C['gt']); ax[2].plot(z * 1e3, lg['q'][:, 2], '.', ms=1.5, color=fs.C['gt'])
    ax[2].axhline(-2.7227, color=fs.C['bad'], lw=0.8, ls=':'); ax[2].text(2, -2.69, 'calf limit', fontsize=7, color=fs.C['bad'])
    ax[2].set(xlabel='body lowered (mm)', ylabel='front-left joint angle (rad)', title='joint angles against height'); ax[2].legend(loc='center left', fontsize=7)
    keys = [('joint_rms_error_rad', 0.02), ('foot_rms_error_m', 0.010), ("max_foot_slip_m", 0.009), ('peak_torque_frac', 0.6),
            ('max_tilt_deg', 3.0)]
    for i, (k, thr) in enumerate(keys):
        v = np.array([r['metrics'][k] for r in runs]) / thr
        ax[3].scatter(np.full(len(v), i) + np.linspace(-0.15, 0.15, len(v)), v, s=12, color=[fs.C['good'] if x <= 1 else fs.C['bad'] for x in v])
    v = np.array([e[0] for e in errs]) / 0.003
    ax[3].scatter(np.full(len(v), 5) + np.linspace(-0.15, 0.15, len(v)), v, s=12, color=[fs.C['good'] if x <= 1 else fs.C['bad'] for x in v])
    ax[3].axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[3].set_xticks(range(6), ['joint RMS', 'foot RMS', 'foot slip', 'peak torque', 'max tilt', 'height RMS'], rotation=20)
    ax[3].set(ylabel='value / threshold', title='per seed, 1 = threshold', ylim=(0, 1.2))
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry = args.entry
    info, fast_rej, deep_rej = rejections(entry)
    video = args.media / f'{args.id}_crouch_and_rise.mp4'
    seeds = entry[f'{args.split}_seeds']
    rec = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.4, azimuth=150, elevation=-12, contacts=True)) \
        if args.video else None
    measured, runs = ml.evaluate(ml.build(SPEC), entry, args.split, rec_seed=seeds[0], rec_factory=rec)
    errs = height_errors(runs, entry)
    k = [r['metrics'] for r in runs]
    measured.update(min_drop_m=float(min(x['base_z_start_m'] - x['base_z_min_m'] for x in k)),
                    max_return_error_m=float(max(abs(x['base_z_end_m'] - x['base_z_start_m']) for x in k)),
                    height_rms_error_m=max(e[0] for e in errs), height_max_error_m=max(e[1] for e in errs),
                    too_fast_rejected=fast_rej, too_deep_rejected=deep_rej)
    name = f'{args.id}_crouch_and_rise' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, errs, args.figures / name)
    per_seed = [dict(seed=r['condition']['seed'], friction_scale=r['condition']['friction_scale'],
                     payload_kg=r['condition']['payload_kg'], status=r['status'], reason=r['reason'], metrics=r['metrics'],
                     height_rms_error_m=e[0], height_max_error_m=e[1]) for r, e in zip(runs, errs)]
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=SPEC, feasibility=info)
