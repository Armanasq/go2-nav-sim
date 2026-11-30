"""MP05 move a foot along a straight line (closed-form IK).

FL foot: up 0.05 m, forward 0.08 m on a straight line in 1.5 s, back to the start, after com_shift (mp_common.gesture_plan).
Plan numbers: IK residual, distance of the plan to the line, peak foot speed against 1.875 L / T, IK branch continuity, and a
target beyond the reach that must be refused before anything moves. Robot numbers: the measured foot trace against the line."""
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

LEG, LENGTH, T_CURVE, BEYOND = 'FL', 0.08, 1.5, 0.40
make = lambda p0: ml.line(p0, p0 + [LENGTH, 0, 0])  # noqa: E731
RULES = dict(success_rate='min', n_falls='sum', plan_ik_residual_m='max', plan_line_deviation_m='max', plan_peak_speed_error='max',
             plan_joint_jump_ratio='max', unreachable_target_rejected='all', line_deviation_m='max', endpoint_error_m='max',
             foot_rms_error_m='max', joint_rms_error_rad='max', max_foot_slip_m='max', peak_torque_frac='max',
             contact_consistency='min', com_margin_m='min')


def seed_fn(m, d, cond, rec, entry):
    q = d.qpos[7:19].copy()
    tr, info = mc.gesture_plan(m, q, LEG, make, T_CURVE)
    P, _ = mg.plan_trace(m, tr, info, LEG)
    V = np.array([info['p0'], info['p1']])
    speed = np.linalg.norm(np.gradient(P, ml.DT, axis=0), axis=1).max()
    row = dict(plan_ik_residual_m=mg.plan_residual(m, tr, LEG), plan_line_deviation_m=float(mg.poly_dist(P, V).max()),
               plan_peak_speed_error=float(abs(speed / (1.875 * LENGTH / T_CURVE) - 1)), plan_joint_jump_ratio=mg.joint_jump_ratio(tr))
    far = ml.foot_paths(m, q, {LEG: ml.line(info['f'], info['p1'] + [BEYOND, 0, 0])}, T_CURVE)       # moves nothing: plan only
    r = ml.run_skill(m, d, ml.Skill('beyond_reach', lambda m, d: far))
    row['unreachable_target_rejected'] = bool(far.unreachable.any() and r['status'] == 'infeasible' and 'reachable' in r['reason'])
    got, ex = mg.gesture_run(m, d, rec, LEG, make, T_CURVE)
    if ex is None:
        return {**row, **got}
    b = ex['box']                                                   # the plan made after com_shift: the base frame moved
    Vb = np.array([b['p0'], b['p1']])
    dev = mg.poly_dist(ex['trace'], Vb)
    return {**row, **got, 'line_deviation_m': float(dev.max()), 'endpoint_error_m': float(np.linalg.norm(ex['trace'][-1] - b['p1'])),
            '_line': Vb, '_trace': ex['trace'], '_dev': (ex['tau'], dev)}


def figure(rows, entry, measured, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    for r in rows:
        if '_trace' in r:
            ax[0].plot(r['_trace'][:, 0] * 1e3, r['_trace'][:, 2] * 1e3, color=fs.C['est'], lw=0.8, alpha=0.7)
            ax[2].plot(*r['_dev'], color=fs.C['est'], lw=0.8, alpha=0.7)
    r = next((r for r in rows if '_line' in r), None)
    if r is not None:
        ax[0].plot(r['_line'][:, 0] * 1e3, r['_line'][:, 2] * 1e3, color=fs.C['plan'], lw=1.6, label='planned line')
        ax[0].legend()
    ax[0].set(xlabel='foot x in the base frame (mm)', ylabel='foot z (mm)', title='measured foot, all seeds')
    ax[2].axhline(entry['checks']['line_deviation_m']['max'], color=fs.C['bad'], lw=0.8, ls=':')
    ax[2].set(xlabel='plan time (s)', ylabel='distance to the line (m)', title='deviation from the line')
    mc.ratio_panel(ax[1], rows, entry, measured)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    return mc.seed_loop(args, seed_fn, RULES, figure, 'foot_line')
