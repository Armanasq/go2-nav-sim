"""MP04 change movement duration: traj.scaled(k) of the A -> B joint move, k = 0.5, 1, 2 (T = 0.6, 1.2, 2.4 s).

Plan numbers: same path, velocity ~ 1/k, acceleration ~ 1/k^2, the feasibility check's torque against k. Robot numbers: all
three durations executed."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import mp_common as mc  # noqa: E402
mc.pin('29f6f0013635')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
ml, sim, fs = mc.ml, mc.sim, mc.fs

SHIFT, T0, KS, K_STATIC = (0.03, 0.0, -0.06), 1.2, (0.5, 1.0, 2.0), 6.0
RULES = dict(success_rate='min', n_falls='sum', path_error_rad='max', speed_scaling_error='max', accel_scaling_error='max',
             torque_monotone='all', torque_ratio_at_least_4='all', completion_scaling_error_s='max', joint_rms_error_rad='max',
             peak_torque_frac='max', max_foot_slip_m='max')


def seed_fn(m, d, cond, rec, entry):
    A = d.qpos[7:19].copy()
    B = ml.body_shift(m, A, [(SHIFT, 1.0)]).q[-1]
    base = ml.interpolate(A, B, T0)
    plans = {k: base.scaled(k) for k in KS}
    t = base.t
    path = max(np.abs(np.array([plans[k](k * x)[0] for x in t[::25]]) - base.q[::25]).max() for k in KS)
    v1, a1 = np.abs(base.qd).max(), np.abs(base.qdd).max()
    sp = max(abs(np.abs(plans[k].qd).max() * k / v1 - 1) for k in KS)
    ac = max(abs(np.abs(plans[k].qdd).max() * k ** 2 / a1 - 1) for k in KS)
    tau = {k: ml.check(m, d, plans[k])['worst']['torque'] for k in KS}
    tau_g = ml.check(m, d, base.scaled(K_STATIC))['worst']['torque']
    ratio = (tau[0.5] - tau_g) / (tau[1.0] - tau_g)
    row = dict(path_error_rad=float(path), speed_scaling_error=float(sp), accel_scaling_error=float(ac),
               torque_monotone=bool(tau[0.5] > tau[1.0] > tau[2.0] >= tau_g), torque_ratio_at_least_4=bool(ratio >= 3.96),
               torque_ratio=float(ratio), torque_frac_by_k={str(k): float(v) for k, v in tau.items()}, torque_static=float(tau_g))
    res, done = {}, {}
    for k in KS:
        res[k] = ml.run_skill(m, d, ml.Skill(f'move_k{k}', lambda m, d, k=k: ml.interpolate(d.qpos[7:19].copy(), B, T0).scaled(k)),
                              rec if k == 1.0 else None)
        if res[k]['status'] == 'success':
            ml.run_skill(m, d, ml.Skill('back', lambda m, d: ml.interpolate(d.qpos[7:19].copy(), A, 1.2)))
    ok, fell = mc.run_ok(list(res.values()))
    if not ok:
        return dict(row, success_rate=0.0, n_falls=int(fell), reason={str(k): v['reason'] for k, v in res.items()})
    ks = {k: r['metrics'] for k, r in res.items()}
    return dict(row, success_rate=1.0, n_falls=int(fell),
                completion_scaling_error_s=float(abs((ks[2.0]['completion_s'] - ks[0.5]['completion_s']) - 1.5 * T0)),
                joint_rms_error_rad=max(x['joint_rms_error_rad'] for x in ks.values()),
                peak_torque_frac=max(x['peak_torque_frac'] for x in ks.values()),
                max_foot_slip_m=max(x['max_foot_slip_m'] for x in ks.values()),
                rms_by_k={str(k): x['joint_rms_error_rad'] for k, x in ks.items()},
                completion_by_k={str(k): x['completion_s'] for k, x in ks.items()},
                _plans={k: (plans[k].t, plans[k].qd[:, 5], plans[k].qdd[:, 5]) for k in KS})


def figure(rows, entry, measured, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    r = rows[0]
    if '_plans' in r:
        for k, c in zip(KS, (fs.C['bad'], fs.C['est'], fs.C['good'])):
            t, qd, qdd = r['_plans'][k]
            ax[0].plot(t, qd, color=c, lw=1.0, label=f'k = {k}'); ax[2].plot(t, qdd, color=c, lw=1.0, label=f'k = {k}')
        ax[0].set(xlabel='time (s)', ylabel='FL knee speed (rad/s)', title=f'seed {r["seed"]}: speed ~ 1/k'); ax[0].legend()
        ax[2].set(xlabel='time (s)', ylabel='FL knee acceleration (rad/s$^2$)', title='acceleration ~ 1/k$^2$')
    mc.ratio_panel(ax[1], rows, entry, measured)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    return mc.seed_loop(args, seed_fn, RULES, figure, 'time_scaling')
