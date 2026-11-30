"""MP06 move a foot along a circle (parametric trajectory).

FL foot: lift 0.05 m, one turn of radius 0.03 m in the sagittal (x, z) plane in 2.0 s starting and ending at the lifted point,
lower; after com_shift. Plan numbers: every sample on the circle, the peak acceleration against the closed form
(2 pi r / T^2) sqrt(s''^2 + (2 pi s'^2)^2), IK branch continuity. Robot numbers: radial, plane and closure error of the
measured foot trace."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import mp_common as mc  # noqa: E402
mc.pin('29f6f0013635')
import mp_gesture as mg  # noqa: E402
mg.pin('f0ebfe4bb361')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
ml, fs = mc.ml, mc.fs

LEG, R, T_CURVE = 'FL', 0.03, 2.0
U = np.array([1.0, 0, 0])
make = lambda p0: ml.circle(p0, R, u=U, v=(0, 0, 1))  # noqa: E731
RULES = dict(success_rate='min', n_falls='sum', plan_radius_error_m='max', plan_peak_accel_error='max', plan_joint_jump_ratio='max',
             radial_error_m='max', plane_error_m='max', closure_error_m='max', foot_rms_error_m='max', joint_rms_error_rad='max',
             max_foot_slip_m='max', peak_torque_frac='max', contact_consistency='min', com_margin_m='min')


def closed_form_peak_accel():
    tau = np.linspace(0, 1, 20001)
    _, s1, s2, _ = ml.scaling('quintic', tau)
    return float((2 * np.pi * R / T_CURVE ** 2 * np.sqrt(s2 ** 2 + (2 * np.pi * s1 ** 2) ** 2)).max())


def seed_fn(m, d, cond, rec, entry):
    tr, info = mc.gesture_plan(m, d.qpos[7:19].copy(), LEG, make, T_CURVE)
    P, _ = mg.plan_trace(m, tr, info, LEG)
    c = info['p0'] - R * U
    acc = np.linalg.norm(P[2:] - 2 * P[1:-1] + P[:-2], axis=1) / ml.DT ** 2
    row = dict(plan_radius_error_m=float(np.abs(np.linalg.norm(P - c, axis=1) - R).max()),
               plan_peak_accel_error=float(abs(acc.max() / closed_form_peak_accel() - 1)), plan_joint_jump_ratio=mg.joint_jump_ratio(tr))
    got, ex = mg.gesture_run(m, d, rec, LEG, make, T_CURVE)
    if ex is None:
        return {**row, **got}
    b = ex['box']; c = b['p0'] - R * U; T = ex['trace']
    return {**row, **got, 'radial_error_m': float(np.abs(np.linalg.norm(T - c, axis=1) - R).max()),
            'plane_error_m': float(np.abs(T[:, 1] - b['p0'][1]).max()), 'closure_error_m': float(np.linalg.norm(T[-1] - T[0])),
            '_trace': T[:, [0, 2]] - c[[0, 2]]}


def figure(rows, entry, measured, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    th = np.linspace(0, 2 * np.pi, 200)
    ax[0].plot(R * 1e3 * np.cos(th), R * 1e3 * np.sin(th), color=fs.C['plan'], lw=1.6, label='planned circle')
    r = rows[0]
    for r in rows:
        if '_trace' in r:
            ax[0].plot(r['_trace'][:, 0] * 1e3, r['_trace'][:, 1] * 1e3, color=fs.C['est'], lw=0.7, alpha=0.7)
    ax[0].set(xlabel='x from the centre (mm)', ylabel='z from the centre (mm)', title='measured foot, all seeds', aspect='equal')
    ax[0].legend(loc='upper right', fontsize=7)
    for r in rows:
        if '_trace' in r:
            ax[2].plot(np.linspace(0, 1, len(r['_trace'])), (np.linalg.norm(r['_trace'], axis=1) - R) * 1e3, color=fs.C['est'], lw=0.7, alpha=0.7)
    ax[2].axhline(0, color=fs.C['plan'], lw=0.8)
    ax[2].set(xlabel='fraction of the turn', ylabel='radius - 30 mm (mm)', title='radial error')
    mc.ratio_panel(ax[1], rows, entry, measured)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    return mc.seed_loop(args, seed_fn, RULES, figure, 'foot_circle')
