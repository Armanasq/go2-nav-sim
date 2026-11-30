"""MP03 generate a smooth movement: cubic against quintic time scaling.

Plan numbers: the same A -> B joint move (T = 1.0 s) with the cubic and the quintic scaling, each between two holds so that the
acceleration step of the cubic is visible in the sampled reference; the quintic's boundary values and peaks against the closed
forms; the minimum-jerk property against random perturbations. Robot numbers: both moves executed."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import mp_common as mc  # noqa: E402
mc.pin('29f6f0013635')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from numpy.polynomial import polynomial as P  # noqa: E402
ml, sim, fs = mc.ml, mc.sim, mc.fs

SHIFT, T = (0.03, 0.0, -0.06), 1.0
DT = ml.DT
RULES = dict(success_rate='min', n_falls='sum', quintic_end_accel_rad_s2='max', cubic_accel_step_error='max', jerk_peak_ratio='min',
             quintic_peak_vel_error='max', quintic_peak_acc_error='max', min_jerk_cost_gap='min', joint_rms_error_rad='max',
             peak_torque_frac='max', max_foot_slip_m='max')


def move(q0, q1, kind):
    return ml.hold(q0, 0.3).then(ml.interpolate(q0, q1, T, kind)).then(ml.hold(q1, 0.3))


def jerk_cost(c):
    """Integral over [0, 1] of s'''^2 for s = quintic + tau^3 (1 - tau)^3 (c0 + c1 tau + c2 tau^2)."""
    s = np.array([0, 0, 0, 10, -15, 6.0])
    w = P.polymul(P.polypow([0, 0, 0, 1.0], 1), P.polypow([1, -1.0], 3))        # tau^3 (1 - tau)^3
    s = P.polyadd(s, P.polymul(w, c))
    j = P.polyder(s, 3); j2 = P.polymul(j, j); I = P.polyint(j2)
    return float(P.polyval(1.0, I) - P.polyval(0.0, I))


def seed_fn(m, d, cond, rec, entry):
    A = d.qpos[7:19].copy()
    B = ml.body_shift(m, A, [(SHIFT, 1.0)]).q[-1]
    dq = np.abs(B - A).max()
    cub, qui = move(A, B, 'cubic'), move(A, B, 'quintic')
    n0 = int(round(0.3 / DT))
    peak_jerk = lambda tr: np.abs(np.diff(tr.qdd, axis=0)).max() / DT        # noqa: E731   largest change of qdd per sample
    mid = slice(n0, n0 + int(round(T / DT)) + 1)
    rng = np.random.default_rng(int(cond['seed']))
    j0 = jerk_cost(np.zeros(1))
    gap = min(jerk_cost(rng.normal(0, 30, 3)) - j0 for _ in range(40))
    row = dict(quintic_end_accel_rad_s2=float(np.abs(ml.interpolate(A, B, T).qdd[[0, -1]]).max()),
               cubic_accel_step_error=float(abs(np.abs(ml.interpolate(A, B, T, 'cubic').qdd[0]).max() / (6 * dq / T ** 2) - 1)),
               jerk_peak_ratio=float(peak_jerk(cub) / peak_jerk(qui)),
               quintic_peak_vel_error=float(abs(np.abs(qui.qd[mid]).max() / (1.875 * dq / T) - 1)),
               quintic_peak_acc_error=float(abs(np.abs(qui.qdd[mid]).max() / (10 / np.sqrt(3) * dq / T ** 2) - 1)),
               min_jerk_cost_gap=float(gap), jerk_cubic_per_quintic_peak_accel=float(np.abs(cub.qdd).max() / np.abs(qui.qdd).max()))
    res = {}
    for kind, tr in (('cubic', cub), ('quintic', qui)):
        res[kind] = ml.run_skill(m, d, ml.Skill(f'move_{kind}', lambda m, d, kind=kind: move(d.qpos[7:19].copy(), B, kind)),
                                 rec if kind == 'quintic' else None)
        if res[kind]['status'] == 'success':                            # back to A before the next one
            ml.run_skill(m, d, ml.Skill('back', lambda m, d: move(d.qpos[7:19].copy(), A, 'quintic')))
    ok, fell = mc.run_ok(list(res.values()))
    if not ok:
        return dict(row, success_rate=0.0, n_falls=int(fell), reason={k: v['reason'] for k, v in res.items()})
    ks = [r['metrics'] for r in res.values()]
    row.update(success_rate=1.0, n_falls=int(fell), joint_rms_error_rad=max(k['joint_rms_error_rad'] for k in ks),
               peak_torque_frac=max(k['peak_torque_frac'] for k in ks), max_foot_slip_m=max(k['max_foot_slip_m'] for k in ks),
               cubic_over_quintic_measured_jerk=ks[0]['jerk_rms_rad_s3'] / ks[1]['jerk_rms_rad_s3'],
               _tr=(cub.t, cub.qdd[:, 4], qui.qdd[:, 4]), _tau=[(r['log']['t'], r['log']['tau'][:, 5]) for r in res.values()])
    return row


def figure(rows, entry, measured, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    r = rows[0]
    if '_tr' in r:
        t, ac, aq = r['_tr']
        ax[0].plot(t, ac, color=fs.C['bad'], lw=1.0, label='cubic'); ax[0].plot(t, aq, color=fs.C['est'], lw=1.0, label='quintic')
        ax[0].set(xlabel='time (s)', ylabel='FL knee reference acceleration (rad/s$^2$)', title=f'seed {r["seed"]}'); ax[0].legend()
        for (tt, y), c, lab in zip(r['_tau'], (fs.C['bad'], fs.C['est']), ('cubic', 'quintic')):
            ax[2].plot(tt, y, color=c, lw=0.8, label=lab)
        ax[2].set(xlabel='skill time (s)', ylabel='FL knee torque (N m)', title='measured torque'); ax[2].legend()
    mc.ratio_panel(ax[1], rows, entry, measured)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    return mc.seed_loop(args, seed_fn, RULES, figure, 'cubic_vs_quintic')
