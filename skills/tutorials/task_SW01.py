"""SW01 side sway, the worked skill of chapter 14 (docs/14-design-a-skill.md): move the body 0.06 m to the left, 0.12 m to the
right and back, four feet planted, on perturbed starts. run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec'}.

Steps: one plan that must be rejected before motion (0.14 m sway, CoM margin), the skill on every seed of args.split, a pause and
resume on the first seed, a figure, and with --video a recording of the first seed and a kinematic preview of the plan."""
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from common import quat_to_R  # noqa: E402

A, T_SIDE, T_HOLD, T_CROSS = 0.06, 1.0, 0.3, 1.6
TOO_FAR = 0.14


def spec(a=A):
    return dict(name='side_sway', kind='body', interp='quintic',
                moves=[[[0.0, a, 0.0], T_SIDE], [[0.0, a, 0.0], T_HOLD], [[0.0, -a, 0.0], T_CROSS], [[0.0, -a, 0.0], T_HOLD],
                       [[0.0, 0.0, 0.0], T_SIDE]],
                controller=dict(type='joint_ct', wn=20.0, zeta=1.0), precondition='standing',
                safety=dict(max_tilt_deg=25.0, min_base_height=0.10), timeout=1.0, tol=0.03)


SPEC = spec()


def lateral(log):
    """Base displacement along the start heading's left axis (m), from the logged base position and the start yaw."""
    p = log['base'][:, :2] - log['base'][0, :2]
    return p @ LEFT[0]


LEFT = [np.array([0.0, 1.0])]


def one(seed, conditions, monitor=None, rec=None):
    m, d, cond = ml.perturbed_start(seed, conditions)
    R = quat_to_R(d.qpos[3:7]); LEFT[0] = R[:2, 1] / np.linalg.norm(R[:2, 1])
    r = ml.run_skill(m, d, ml.build(SPEC), rec, monitor=monitor)
    y = lateral(r['log'])
    return dict(r, condition=cond, sway_m=float((y.max() - y.min()) / 2), y=y)


def figure(runs, path):
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4))
    for r in runs:
        ax[0].plot(r['log']['t'], 1e3 * r['y'], color=fs.C['gt'], lw=0.8)
    ax[0].set(xlabel='time (s)', ylabel='base to the left of the start (mm)', title=f'{len(runs)} seeds')
    keys = [('joint_rms_error_rad', 0.02), ('foot_rms_error_m', 0.010), ('max_foot_slip_m', 0.008), ('peak_torque_frac', 0.6),
            ('max_tilt_deg', 3.0)]
    for i, (k, thr) in enumerate(keys):
        v = np.array([r['metrics'][k] for r in runs]) / thr
        ax[1].scatter(np.full(len(v), i) + np.linspace(-0.15, 0.15, len(v)), v, s=12,
                      color=[fs.C['good'] if x <= 1 else fs.C['bad'] for x in v])
    ax[1].axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[1].set_xticks(range(len(keys)), ['joint RMS', 'foot RMS', 'foot slip', 'peak torque', 'max tilt'], rotation=20)
    ax[1].set(ylabel='value / threshold', title='per seed, 1 = threshold', ylim=(0, 1.2))
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry = args.entry; cond = entry['conditions']; seeds = entry[f'{args.split}_seeds']
    m, d, _ = ml.perturbed_start(seeds[0], cond)
    far = ml.check(m, d, ml.build(spec(TOO_FAR)).plan(m, d))
    nominal = ml.check(m, d, ml.build(SPEC).plan(m, d))
    video = args.media / f'{args.id}_side_sway.mp4'
    rec = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.5, azimuth=180, elevation=-15, contacts=True))
    runs = []
    for s in seeds:
        rr = rec(ml.perturbed_start(s, cond)[0]) if (args.video and s == seeds[0]) else None
        r = one(s, cond, rec=rr)
        if rr is not None:
            r['video'] = rr.close(); rr.__exit__()
        runs.append(r)
    pr = one(seeds[0], cond, monitor=ml.at((1.2, 'pause'), (2.0, 'resume')))
    k = [r['metrics'] for r in runs]
    measured = dict(success_rate=float(np.mean([r['status'] == 'success' for r in runs])), n_falls=int(sum(x['fell'] for x in k)),
                    n_seeds=len(runs), min_sway_m=float(min(r['sway_m'] for r in runs)),
                    max_tilt_change_deg=float(max(r['log']['tilt'].max() - r['log']['tilt'][0] for r in runs)),
                    too_far_rejected=not far['ok'],
                    pause_resume_ok=bool(pr['status'] == 'success' and pr['metrics']['completion_s'] <= 4.8 + 0.8))
    for key in ('joint_rms_error_rad', 'foot_rms_error_m', 'max_tilt_deg', 'completion_s', 'peak_torque_frac', 'max_foot_slip_m'):
        measured[key] = float(max(x[key] for x in k))
    measured['contact_consistency'] = float(min(x['contact_consistency'] for x in k))
    name = f'{args.id}_side_sway' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, args.figures / name)
    outputs = [f'figures/{name}.png']
    if args.video:
        ml.preview(m, nominal, args.media / f'{args.id}_preview.mp4')
        outputs += [f'media/{video.name}', f'media/{args.id}_preview.mp4']
    per_seed = [dict(seed=r['condition']['seed'], friction_scale=r['condition']['friction_scale'], payload_kg=r['condition']['payload_kg'],
                     status=r['status'], reason=r['reason'], sway_m=r['sway_m'], metrics=r['metrics']) for r in runs]
    brief = lambda rep: [dict(check=f['check'], value=f['value'], t=f['t']) for f in rep['failures']]  # noqa: E731
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=SPEC,
                feasibility=dict(nominal_worst=nominal['worst'], too_far=brief(far)),
                pause_resume=dict(status=pr['status'], completion_s=pr['metrics']['completion_s']))
