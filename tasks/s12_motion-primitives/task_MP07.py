"""MP07 draw a figure-eight with one foot (Cartesian trajectory).

FL foot: lift 0.055 m, one Lemniscate of Gerono (half-width 0.04 m, half-height 0.02 m) in the sagittal plane in 3.0 s, crossing
at the lifted start point at s = 0, 0.5 and 1, lower; after com_shift. Plan numbers: Hausdorff distance between the plan and the
curve (point-to-segment, both directions), the crossing at s = 0.5, IK branch continuity (the crossing is where a branch
choice by closeness could go wrong). Robot numbers: the same two measures on the measured foot trace."""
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

LEG, HALF_W, HALF_H, T_CURVE, H = 'FL', 0.04, 0.02, 3.0, 0.055
make = lambda p0: ml.figure_eight(p0, HALF_W, 2 * HALF_H)  # noqa: E731    b = 2 x half-height (the z amplitude is b / 2)
RULES = dict(success_rate='min', n_falls='sum', plan_hausdorff_m='max', plan_crossing_error_m='max', plan_joint_jump_ratio='max',
             hausdorff_m='max', crossing_error_m='max', foot_rms_error_m='max', joint_rms_error_rad='max', max_foot_slip_m='max',
             peak_torque_frac='max', contact_consistency='min', com_margin_m='min')


def seed_fn(m, d, cond, rec, entry):
    tr, info = mc.gesture_plan(m, d.qpos[7:19].copy(), LEG, make, T_CURVE, h=H)
    P, t = mg.plan_trace(m, tr, info, LEG)
    mid = int(np.argmin(np.abs(t - (info['t_curve'][0] + T_CURVE / 2))))
    row = dict(plan_hausdorff_m=mg.hausdorff_poly(P, info['curve']), plan_crossing_error_m=float(np.linalg.norm(P[mid] - info['p0'])),
               plan_joint_jump_ratio=mg.joint_jump_ratio(tr))
    got, ex = mg.gesture_run(m, d, rec, LEG, make, T_CURVE, h=H)
    if ex is None:
        return {**row, **got}
    b, T = ex['box'], ex['trace']
    k = int(np.argmin(np.abs(ex['tau'] - (b['t_curve'][0] + T_CURVE / 2))))
    return {**row, **got, 'hausdorff_m': mg.hausdorff_poly(T, b['curve']), 'crossing_error_m': float(np.linalg.norm(T[k] - b['p0'])),
            '_trace': (T - b['p0'])[:, [0, 2]], '_curve': (b['curve'](np.linspace(0, 1, 400)) - b['p0'])[:, [0, 2]]}


def figure(rows, entry, measured, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    r = next((r for r in rows if '_curve' in r), None)
    if r is not None:
        ax[0].plot(r['_curve'][:, 0] * 1e3, r['_curve'][:, 1] * 1e3, color=fs.C['plan'], lw=1.6, label='planned figure-eight')
        ax[0].legend(loc='upper right', fontsize=7)
    for r in rows:
        if '_trace' in r:
            ax[0].plot(r['_trace'][:, 0] * 1e3, r['_trace'][:, 1] * 1e3, color=fs.C['est'], lw=0.7, alpha=0.7)
    ax[0].set(xlabel='x from the crossing (mm)', ylabel='z from the crossing (mm)', title='measured foot, all seeds', aspect='equal')
    for r in rows:
        if '_trace' in r and '_curve' in rows[0]:
            C = rows[0]['_curve']
            e = mg.poly_dist(np.c_[r['_trace'][:, 0], np.zeros(len(r['_trace'])), r['_trace'][:, 1]],
                             np.c_[C[:, 0], np.zeros(len(C)), C[:, 1]])
            ax[2].plot(np.linspace(0, 1, len(e)), e * 1e3, color=fs.C['est'], lw=0.7, alpha=0.7)
    ax[2].axhline(entry['checks']['hausdorff_m']['max'] * 1e3, color=fs.C['bad'], lw=0.8, ls=':')
    ax[2].set(xlabel='fraction of the curve', ylabel='distance to the curve (mm)', title='distance to the curve')
    mc.ratio_panel(ax[1], rows, entry, measured)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    return mc.seed_loop(args, seed_fn, RULES, figure, 'figure_eight')
