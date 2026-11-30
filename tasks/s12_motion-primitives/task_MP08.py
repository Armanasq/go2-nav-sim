"""MP08 mirror a movement to the opposite leg (coordinate transformation).

A circle of radius 0.03 m in the frontal (y, z) plane for FL, 2.0 s, then the same gesture for FR from ml.mirror_curve. Plan
numbers, from the nominal symmetric posture: ml.mirror(plan of FL) against the plan of FR (joint angles, foot targets, stance
masks). Robot numbers: both gestures on the perturbed robot, each side's radial error, and the asymmetry between the measured
traces (the left displacement reflected y -> -y minus the right displacement)."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import mp_common as mc  # noqa: E402
mc.pin('29f6f0013635')
import mp_gesture as mg  # noqa: E402
mg.pin('f0ebfe4bb361')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
ml, sim, fs = mc.ml, mc.sim, mc.fs

R, T_CURVE = 0.03, 2.0
U, V, FLIP = np.array([0, 1.0, 0]), (0, 0, 1), np.array([1.0, -1.0, 1.0])
make_fl = lambda p0: ml.circle(p0, R, u=U, v=V)                                            # noqa: E731
make_fr = lambda p0: ml.mirror_curve(ml.circle(p0 * FLIP, R, u=U, v=V))                   # noqa: E731
RULES = dict(success_rate='min', n_falls='sum', mirror_plan_error_rad='max', mirror_feet_error_m='max', mirror_stance_mismatch='sum',
             radial_error_m='max', foot_rms_error_m='max', mirror_trace_asymmetry_m='max', joint_rms_error_rad='max',
             max_foot_slip_m='max', peak_torque_frac='max', contact_consistency='min', com_margin_m='min')


def plan_numbers(m):
    q = sim.Q_STAND.copy()
    L, _ = mc.gesture_plan(m, q, 'FL', make_fl, T_CURVE)
    Rt, _ = mc.gesture_plan(m, q, 'FR', make_fr, T_CURVE)
    M = ml.mirror(L)
    nan = np.isnan(M.feet)
    assert (nan == np.isnan(Rt.feet)).all(), 'mirrored and planned foot targets differ in which legs have a target'
    return dict(mirror_plan_error_rad=float(np.abs(M.q - Rt.q).max()),
                mirror_feet_error_m=float(np.abs(M.feet[~nan] - Rt.feet[~nan]).max()),
                mirror_stance_mismatch=int((M.stance != Rt.stance).sum()))


def seed_fn(m, d, cond, rec, entry):
    row = plan_numbers(m)
    sides, ex = {}, {}
    for leg, make in (('FL', make_fl), ('FR', make_fr)):
        got, ex[leg] = mg.gesture_run(m, d, rec, leg, make, T_CURVE)
        if ex[leg] is None:
            return {**row, **got}
        sides[leg] = got
    rad = []
    for leg, e in ex.items():
        c = e['box']['p0'] - R * (U if leg == 'FL' else U * FLIP)          # the mirrored circle's centre
        rad.append(np.abs(np.linalg.norm(e['trace'] - c, axis=1) - R).max())
    g = np.linspace(0, 1, 200)
    D = {}
    for leg, e in ex.items():
        f = (e['tau'] - e['box']['t_curve'][0]) / T_CURVE
        D[leg] = np.c_[[np.interp(g, f, e['trace'][:, j] - e['trace'][0, j]) for j in range(3)]].T
    asym = np.linalg.norm(D['FL'] * FLIP - D['FR'], axis=1).max()
    both = list(sides.values())
    pick = lambda k, f: float(f(s[k] for s in both))                                      # noqa: E731
    return {**row, 'success_rate': 1.0, 'n_falls': int(sum(s['n_falls'] for s in both)), 'radial_error_m': float(max(rad)),
            'mirror_trace_asymmetry_m': float(asym), 'foot_rms_error_m': pick('foot_rms_error_m', max),
            'joint_rms_error_rad': pick('joint_rms_error_rad', max), 'max_foot_slip_m': pick('max_foot_slip_m', max),
            'peak_torque_frac': pick('peak_torque_frac', max), 'contact_consistency': pick('contact_consistency', min),
            'com_margin_m': pick('com_margin_m', min), '_D': D}


def figure(rows, entry, measured, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    th = np.linspace(0, 2 * np.pi, 200)
    ax[0].plot(R * 1e3 * (np.cos(th) - 1), R * 1e3 * np.sin(th), color=fs.C['plan'], lw=1.6, label='planned circle (FL)')
    for r in rows:
        if '_D' in r:
            D = r['_D']
            ax[0].plot(D['FL'][:, 1] * 1e3, D['FL'][:, 2] * 1e3, color=fs.C['est'], lw=0.7, alpha=0.7)
            ax[0].plot(-D['FR'][:, 1] * 1e3, D['FR'][:, 2] * 1e3, color=fs.C['est2'], lw=0.7, alpha=0.7)
            ax[2].plot(np.linspace(0, 1, 200), np.linalg.norm(D['FL'] * np.array([1, -1, 1]) - D['FR'], axis=1) * 1e3, color=fs.C['est'],
                       lw=0.7, alpha=0.7)
    ax[0].plot([], [], color=fs.C['est'], label='FL'); ax[0].plot([], [], color=fs.C['est2'], label='FR reflected')
    ax[0].legend(loc='lower right', fontsize=7)
    ax[0].set(xlabel='y from the start (mm, FR reflected)', ylabel='z displacement (mm)', title='measured, all seeds', aspect='equal')
    ax[2].axhline(entry['checks']['mirror_trace_asymmetry_m']['max'] * 1e3, color=fs.C['bad'], lw=0.8, ls=':')
    ax[2].set(xlabel='fraction of the turn', ylabel='|left reflected - right| (mm)', title='trace asymmetry')
    mc.ratio_panel(ax[1], rows, entry, measured)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    return mc.seed_loop(args, seed_fn, RULES, figure, 'mirror_circle')
