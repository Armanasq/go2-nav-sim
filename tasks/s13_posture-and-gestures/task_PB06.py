"""PB06 stretch the front legs: move the body 0.14 m back with all four feet planted, so the front feet reach 0.78 of the
leg's workspace radius; hold, return. Skill kind 'body' (motionlab.body_shift) with joint_ct (module 07).

Measured here beyond the lab metrics: leg extension rho = |fk(q) - hip| / diffik.reach_radius from the measured joint
angles; the CoM margin (module 08) from the measured joints and the base pose fitted to the planted feet (module 11
umeyama); the 0.30 m shift sent to motionlab.check. run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec', ...}."""
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules')]
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import balance as B  # noqa: E402
import diffik  # noqa: E402
import figstyle as fs  # noqa: E402
from dynamics import Tree  # noqa: E402
from estimation import umeyama  # noqa: E402
from motionlab.trajectory import legs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

SHIFT, T_MOVE, T_HOLD, FAR = 0.14, 2.0, 0.5, 0.30            # m, s, s, m
SPEC = dict(name='stretch_front_legs', kind='body', interp='quintic',
            moves=[[[-SHIFT, 0.0, 0.0], T_MOVE], [[-SHIFT, 0.0, 0.0], T_HOLD], [[0.0, 0.0, 0.0], T_MOVE]],
            controller=dict(type='joint_ct', wn=20.0, zeta=1.0), precondition='standing',
            safety=dict(max_tilt_deg=25.0, min_base_height=0.10), timeout=1.0, tol=0.03)


def rejection(entry):
    """A 0.30 m shift must fail the check before anything moves; the nominal 0.14 m plan is reported alongside."""
    m, d, _ = ml.perturbed_start(entry['tuning_seeds'][0], entry['conditions'])
    brief = lambda r: [dict(check=f['check'], value=f['value'], t=f['t']) for f in r['failures']]  # noqa: E731
    far = ml.check(m, d, ml.build(dict(SPEC, moves=[[[-FAR, 0.0, 0.0], T_MOVE]])).plan(m, d))
    nom = ml.check(m, d, ml.build(SPEC).plan(m, d))
    return dict(too_far=brief(far), nominal_worst={k: float(v) for k, v in nom['worst'].items()}, nominal_ok=bool(nom['ok'])), not far['ok']


def measure(m, log):
    """Per sample: extension of the two front legs and the CoM margin of the measured posture (world frame from the feet)."""
    L, T = legs(m), Tree(m)
    r = np.array([diffik.reach_radius(l) for l in L])
    q = log['q']; n = len(q)
    F = np.array([[l.fk(q[k, 3 * i:3 * i + 3]) for i, l in enumerate(L)] for k in range(n)])      # n x 4 x 3, base frame
    ext = np.linalg.norm(F - np.array([l.hip for l in L]), axis=2) / r                             # n x 4
    fxy = log['foot_xy'].reshape(n, 4, 2)
    mg = np.zeros(n)
    for k in range(n):
        W = np.c_[fxy[k], F[k, :, 2] - F[k, :, 2].min()]      # world feet: logged xy, heights relative to the lowest
        _, R, p = umeyama(F[k], W)
        c = R @ B.com(T, np.r_[0, 0, 0, 1, 0, 0, 0, q[k]]) + p
        mg[k] = B.margin(c, B.hull(W))
    return ext[:, :2], mg


def per_run(runs):
    out = []
    for r in runs:
        lg = r['log']; e, mg = measure(r['_m'] if '_m' in r else MODEL, lg)
        run = lg['running']
        out.append(dict(ext=e[run], mg=mg[run], t=lg['t'][run]))
    return out


def figure(runs, meas, path):
    fig, ax = plt.subplots(1, 4, figsize=(15, 3.4))
    for r, s in zip(runs, meas):
        ax[0].plot(s['t'], s['ext'].max(1), color=fs.C['gt'], lw=0.8); ax[1].plot(s['t'], s['mg'] * 1e3, color=fs.C['est'], lw=0.8)
    ax[0].axhline(0.75, color=fs.C['good'], ls=':', lw=0.8); ax[0].axhline(0.90, color=fs.C['bad'], ls=':', lw=0.8)
    ax[0].set(xlabel='time (s)', ylabel='front-leg extension', title=f'{len(runs)} seeds, thresholds 0.75 and 0.90')
    ax[1].axhline(35, color=fs.C['bad'], ls=':', lw=0.8)
    ax[1].set(xlabel='time (s)', ylabel='CoM margin (mm)', title='measured margin, limit 35 mm')
    rho = np.linspace(0.5, 0.97, 100)
    ax[2].plot(rho, 1 / (rho * np.sqrt(1 - rho ** 2)), color=fs.C['plan'])
    for x in (0.70, 0.78, 0.90):
        ax[2].axvline(x, color='0.6', ls=':', lw=0.8)
    ax[2].set(xlabel='extension', ylabel='joint speed per foot speed (rel.)', title='1 / (rho sqrt(1 - rho^2))', ylim=(0, 8))
    keys = [('joint_rms_error_rad', 0.02), ('foot_rms_error_m', 0.01), ('max_foot_slip_m', 0.009), ('peak_torque_frac', 0.7)]
    for i, (k, thr) in enumerate(keys):
        v = np.array([r['metrics'][k] for r in runs]) / thr
        ax[3].scatter(np.full(len(v), i) + np.linspace(-0.15, 0.15, len(v)), v, s=12, color=[fs.C['good'] if x <= 1 else fs.C['bad'] for x in v])
    ax[3].axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[3].set_xticks(range(4), ['joint RMS', 'foot RMS', 'foot slip', 'peak torque'], rotation=20)
    ax[3].set(ylabel='value / threshold', title='per seed, 1 = threshold', ylim=(0, 1.2))
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    global MODEL
    entry = args.entry
    info, far_rej = rejection(entry)
    video = args.media / f'{args.id}_stretch_front_legs.mp4'
    seeds = entry[f'{args.split}_seeds']
    rec = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.6, azimuth=90, elevation=-8, contacts=True)) \
        if args.video else None
    measured, runs = ml.evaluate(ml.build(SPEC), entry, args.split, rec_seed=seeds[0], rec_factory=rec)
    MODEL = ml.perturbed_start(seeds[0], entry['conditions'])[0]
    meas = per_run(runs)
    k = [r['metrics'] for r in runs]
    measured.update(front_extension_reached=float(min(s['ext'].max(0).min() for s in meas)),
                    front_extension_peak=float(max(s['ext'].max() for s in meas)),
                    min_com_margin_m=float(min(s['mg'].min() for s in meas)),
                    max_return_error_m=float(max(np.linalg.norm(r['log']['base'][-1] - r['log']['base'][0]) for r in runs)),
                    too_far_rejected=far_rej)
    name = f'{args.id}_stretch_front_legs' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, meas, args.figures / name)
    per_seed = [dict(seed=r['condition']['seed'], friction_scale=r['condition']['friction_scale'], payload_kg=r['condition']['payload_kg'],
                     status=r['status'], reason=r['reason'], metrics=r['metrics'], ext_reached=float(s['ext'].max(0).min()),
                     ext_peak=float(s['ext'].max()), min_com_margin_m=float(s['mg'].min())) for r, s in zip(runs, meas)]
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=SPEC, feasibility=info)
