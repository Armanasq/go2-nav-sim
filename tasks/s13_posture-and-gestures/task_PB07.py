"""PB07 shift weight to the rear legs: centre-of-mass control. Move the body 0.08 m back with the four feet planted, hold, return,
on perturbed starts, and compare the measured rear load share with the statics prediction (x_f - x_c) / (x_f - x_r).

Skill pattern of EX01 / PB03 (body_shift + module 07 stance computed torque). The load comes from sim.foot_forces; the prediction
from module 08 com on the live state and the mean front and rear foot x at the same step. run(args) -> {'measured', 'per_seed',
'outputs', 'skill_spec', 'feasibility'}."""
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules')]
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import balance as B  # noqa: E402                                  # module 08
from dynamics import Tree  # noqa: E402                            # module 05
import matplotlib.pyplot as plt  # noqa: E402

SHIFT, T_MOVE, T_HOLD = -0.08, 1.5, 1.0                         # m (CoM displacement along x, backwards), s, s
SHARE = 0.732                                                   # rear share that the nominal 0.08 m shift gives (README, theory)
T_SETTLE = 0.3                                                  # s after the end of the move before the window opens (PB02)
SPEC = dict(name='shift_weight_rear', kind='body', interp='quintic',
            moves=[[[SHIFT, 0.0, 0.0], T_MOVE], [[SHIFT, 0.0, 0.0], T_HOLD], [[0.0, 0.0, 0.0], T_MOVE]],
            controller=dict(type='joint_ct', wn=20.0, zeta=1.0), precondition='standing',
            safety=dict(max_tilt_deg=25.0, min_base_height=0.10), timeout=1.0, tol=0.03)


def predicted_share(m, q0, dx):
    """Statics share (x_f - x_c) / (x_f - x_r) of the planted-feet posture after a base shift dx: foot x from the leg FK of the
    final IK posture, CoM from module 08 com, both in the base frame (feet fixed in the world, so the ratio is frame-free)."""
    q1 = ml.body_shift(m, q0, [((dx, 0.0, 0.0), 0.1)]).q[-1]
    F = np.array([Li.fk(q1[3 * i:3 * i + 3]) for i, Li in enumerate(ml.trajectory.legs(m))])
    xc = B.com(Tree(m), np.r_[0, 0, 0, 1, 0, 0, 0, q1])[0]
    xf, xr = F[:2, 0].mean(), F[2:, 0].mean()
    return (xf - xc) / (xf - xr), xf - xr


def base_shift_for_share(m, q0, target=SHARE, iters=5):
    """Base displacement dx (base frame x) that puts the statics rear share at `target`. A plain 0.08 m base shift gives 0.732 only
    from the nominal posture: the legs' own mass moves with the feet planted and a payload or joint offsets change the start share
    (0.49 to 0.53 here). Newton-like fixed point on the share, whose slope is -1/L per metre of base shift (L = x_f - x_r)."""
    dx = SHIFT
    for _ in range(iters):
        share, L = predicted_share(m, q0, dx)
        dx += (share - target) * L / 0.9                    # share rises as dx falls; 0.9 = measured slope factor (leg mass)
    return float(dx)


def plan_shift(m, d):
    """Skill plan: base shift that makes the statics rear share SHARE, hold, return; feet planted."""
    q0 = d.qpos[7:].copy(); dx = base_shift_for_share(m, q0)
    return ml.body_shift(m, q0, [((dx, 0.0, 0.0), T_MOVE), ((dx, 0.0, 0.0), T_HOLD), ((0.0, 0.0, 0.0), T_MOVE)])


def make_skill():
    s = ml.build(SPEC); s.plan = plan_shift
    return s


W0, W1 = T_MOVE + T_SETTLE, T_MOVE + T_HOLD                     # measurement window: after settling to the end of the hold


def probe(m):
    """Extra per-step recorder: time, CoM, foot positions, foot loads. Returns (runner, rows); rows are filled while the skill runs."""
    T, rows, state = Tree(m), [], {}

    def runner(m, d, ctrl, duration, on_step=None):
        t0 = d.time

        def step(m, d):
            F = sim.foot_forces(m, d)[:, 2]
            P = sim.foot_positions(m, d)
            rows.append(np.r_[d.time - t0, B.com(T, d.qpos), F, P[:, :2].ravel(), d.qpos[:3]])
            return on_step(m, d) if on_step else None
        return sim.run(m, d, ctrl, duration, on_step=step)
    return runner, rows


def analyse(rows, t_move_end=T_MOVE):
    """Window statistics from the probe rows (columns: t, com xyz, Fz x4, foot xy x8, base xyz)."""
    A = np.array(rows); t = A[:, 0]
    com, F, P, base = A[:, 1:4], A[:, 4:8], A[:, 8:16].reshape(-1, 4, 2), A[:, 16:19]
    # feet FL FR RL RR: the mean x of the front pair and of the rear pair, at the same step
    xf, xr = P[:, :2, 0].mean(1), P[:, 2:, 0].mean(1)
    share = F[:, 2:].sum(1) / np.maximum(F.sum(1), 1e-9)
    pred = (xf - com[:, 0]) / (xf - xr)
    w = (t >= W0) & (t <= W1)
    mg = np.array([B.margin(c, B.hull(p)) for c, p in zip(com[::5, :2], P[::5])])
    return dict(t=t, share=share, pred=pred, F=F, margin=mg, margin_t=t[::5], window=w, com=com, base=base,
                rear_load_share=float(share[w].min()), rear_share_error=float(np.abs(share - pred)[w].max()),
                min_front_foot_load_N=float(F[w][:, :2].min()), min_com_margin_m=float(mg.min()),
                return_error_m=float(np.linalg.norm(base[-1] - base[0])))


def evaluate_with_probe(entry, split, rec_seed=None, rec_factory=None):
    """ml.evaluate with the probe attached (same loop, same aggregation); returns measured, runs, analyses."""
    runs, ans = [], []
    skill = make_skill()
    for s in entry[f'{split}_seeds']:
        m, d, cond = ml.perturbed_start(s, entry.get('conditions'))
        rec = rec_factory(m) if rec_factory and s == rec_seed else None
        runner, rows = probe(m)
        r = ml.run_skill(m, d, skill, rec, runner=runner)
        if rec is not None:
            r['video'] = rec.close(); r['still'] = rec.still(d, pathlib.Path(r['video']).with_suffix('.png')) if r['video'] else None
            rec.__exit__()
        runs.append(dict(r, condition=cond)); ans.append(analyse(rows))
    k = [r['metrics'] for r in runs]
    measured = dict(success_rate=float(np.mean([r['status'] == 'success' for r in runs])),
                    n_falls=int(sum(x['fell'] for x in k)), n_seeds=len(runs))
    for key in ml.protocol.LOWER_BETTER + ml.protocol.HIGHER_BETTER:
        v = [x[key] for x in k if x.get(key) is not None]
        if v:
            measured[key] = float(max(v) if key in ml.protocol.LOWER_BETTER else min(v))
    measured.update(rear_load_share=min(a['rear_load_share'] for a in ans), rear_share_error=max(a['rear_share_error'] for a in ans),
                    min_front_foot_load_N=min(a['min_front_foot_load_N'] for a in ans),
                    min_com_margin_m=min(a['min_com_margin_m'] for a in ans),
                    max_return_error_m=max(a['return_error_m'] for a in ans))
    return measured, runs, ans


def rejection(entry):
    """A 0.30 m shift must fail the check before anything moves (the CoM leaves the support polygon or a leg leaves its reach)."""
    m, d, _ = ml.perturbed_start(entry['tuning_seeds'][0], entry['conditions'])
    far = ml.check(m, d, ml.build(dict(SPEC, moves=[[[-0.30, 0.0, 0.0], T_MOVE]])).plan(m, d))
    nominal = ml.check(m, d, plan_shift(m, d))
    return dict(too_far=[dict(check=f['check'], value=f['value']) for f in far['failures']], nominal_worst=nominal['worst']), not far['ok']


def figure(runs, ans, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.5))
    for a in ans:
        ax[0].plot(a['t'], a['share'], color=fs.C['gt'], lw=0.8); ax[0].plot(a['t'], a['pred'], color=fs.C['plan'], lw=0.8, ls='--')
        ax[1].plot(a['t'], a['F'][:, :2].min(1), color=fs.C['est'], lw=0.8)
    ax[0].axvspan(W0, W1, color=fs.C['good'], alpha=0.12, lw=0); ax[0].axhline(0.70, color=fs.C['bad'], lw=0.8, ls=':')
    ax[0].plot([], [], color=fs.C['gt'], label='measured (MuJoCo)'); ax[0].plot([], [], color=fs.C['plan'], ls='--', label='statics')
    ax[0].set(xlabel='time (s)', ylabel='rear load share', title=f'{len(ans)} seeds, window shaded'); ax[0].legend(loc='center right', fontsize=7)
    ax[1].axhline(12.0, color=fs.C['bad'], lw=0.8, ls=':'); ax[1].axvspan(W0, W1, color=fs.C['good'], alpha=0.12, lw=0)
    ax[1].set(xlabel='time (s)', ylabel='lighter front foot (N)', title='front foot load, 12 N = contact threshold')
    keys = [('rear_load_share', 0.70, -1), ('rear_share_error', 0.03, 1), ('min_front_foot_load_N', 12.0, -1), ('min_com_margin_m', 0.08, -1),
            ('max_foot_slip_m', 0.009, 1), ('peak_torque_frac', 0.6, 1)]
    for i, (k, thr, sgn) in enumerate(keys):
        raw = np.array([a[k] if k in a else r['metrics'][k] for a, r in zip(ans, runs)]) / thr
        v = 1.0 / raw if sgn < 0 else raw                                      # 1 = threshold, above 1 fails, for min and max alike
        ax[2].scatter(np.full(len(v), i) + np.linspace(-0.15, 0.15, len(v)), v, s=12, color=[fs.C['good'] if x <= 1 else fs.C['bad'] for x in v])
    ax[2].axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[2].set_xticks(range(len(keys)), ['rear share', 'share error', 'front load', 'CoM margin', 'foot slip', 'peak torque'], rotation=20)
    ax[2].set(ylabel='margin factor (threshold / value or value / threshold)', title='per seed, 1 = threshold, above fails', ylim=(0, 1.3))
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry = args.entry
    info, far_rej = rejection(entry)
    video = args.media / f'{args.id}_shift_weight_rear.mp4'
    seeds = entry[f'{args.split}_seeds']
    rec = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.4, azimuth=150, elevation=-12, contacts=True)) \
        if args.video else None
    measured, runs, ans = evaluate_with_probe(entry, args.split, rec_seed=seeds[0], rec_factory=rec)
    measured['too_far_rejected'] = far_rej
    name = f'{args.id}_shift_weight_rear' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, ans, args.figures / name)
    per_seed = [dict(seed=r['condition']['seed'], friction_scale=r['condition']['friction_scale'], payload_kg=r['condition']['payload_kg'],
                     status=r['status'], reason=r['reason'], metrics=r['metrics'], rear_load_share=a['rear_load_share'],
                     rear_share_error=a['rear_share_error'], min_front_foot_load_N=a['min_front_foot_load_N'],
                     min_com_margin_m=a['min_com_margin_m'], return_error_m=a['return_error_m']) for r, a in zip(runs, ans)]
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=SPEC, feasibility=info)
