"""MP02 transition between two postures (joint interpolation).

Posture B = the measured stand with the body moved (0.03, 0, -0.06) m, feet planted (body_shift, module 04 IK). The skill
interpolates A -> B in joint space (quintic, 1.5 s), holds 0.3 s, interpolates back in 1.5 s. Plan numbers come from the Traj,
robot numbers from run_skill."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import mp_common as mc  # noqa: E402
mc.pin('29f6f0013635')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
ml, sim, fs = mc.ml, mc.sim, mc.fs

SHIFT, T_MOVE, T_HOLD = (0.03, 0.0, -0.06), 1.5, 0.3
RULES = dict(success_rate='min', n_falls='sum', plan_end_error_rad='max', plan_end_rates='max', speed_formula_error='max',
             plan_stance_slip_m='max', reach_joint_error_rad='max', return_joint_error_rad='max', joint_rms_error_rad='max',
             max_foot_slip_m='max', peak_torque_frac='max', max_tilt_deg='max', completion_s='max', contact_consistency='min')


def plan(m, d):
    q = d.qpos[7:19].copy()
    qB = ml.body_shift(m, q, [(SHIFT, 1.0)]).q[-1]                    # posture B from the measured start, feet planted
    return ml.keyframes(q, [(qB, T_MOVE), (qB, T_HOLD), (q, T_MOVE)]), q, qB


def seed_fn(m, d, cond, rec, entry):
    tr, A, B = plan(m, d)
    dq = B - A
    n = int(round(T_MOVE / ml.DT))
    k1 = tr.q[n]                                                       # sample at the end of the first move
    peak = np.abs(tr.qd[:n + 1]).max(axis=0)
    r = ml.run_skill(m, d, ml.Skill('posture_transition', lambda m, d: plan(m, d)[0]), rec)
    row = dict(plan_end_error_rad=float(np.abs(k1 - B).max()), plan_end_rates=float(max(np.abs(tr.qd[n]).max(), np.abs(tr.qdd[n]).max())),
               speed_formula_error=float(abs(peak.max() / (1.875 * np.abs(dq).max() / T_MOVE) - 1)))
    L = ml.legs(m)
    chord = 0.0                                                         # informational: foot path against its chord, base frame
    for i in range(4):
        F = np.array([L[i].fk(q[3 * i:3 * i + 3]) for q in tr.q[:n + 1:5]])
        u = (F[-1] - F[0]); u = u / max(np.linalg.norm(u), 1e-9)
        chord = max(chord, float(np.linalg.norm((F - F[0]) - ((F - F[0]) @ u)[:, None] * u, axis=1).max()))
    row['foot_chord_deviation_m'] = chord
    if r['status'] != 'success':
        return dict(row, success_rate=0.0, n_falls=int(r.get('metrics', {}).get('fell', False)), reason=r['reason'],
                    plan_stance_slip_m=float(r.get('feasibility', {}).get('worst', {}).get('stance_slip', np.nan)))
    g, k = r['log'], r['metrics']
    at_B = (g['tau_ref'] >= T_MOVE + T_HOLD - 0.05) & (g['tau_ref'] <= T_MOVE + T_HOLD)
    return dict(row, success_rate=1.0, n_falls=int(k['fell']), plan_stance_slip_m=float(r['feasibility']['worst']['stance_slip']),
                reach_joint_error_rad=float(np.abs(g['q'][at_B] - B).max()), return_joint_error_rad=float(np.abs(g['q'][-1] - A).max()),
                joint_rms_error_rad=k['joint_rms_error_rad'], max_foot_slip_m=k['max_foot_slip_m'],
                peak_torque_frac=k['peak_torque_frac'], max_tilt_deg=k['max_tilt_deg'], completion_s=k['completion_s'],
                contact_consistency=k['contact_consistency'], _t=g['tau_ref'], _q=g['q'][:, 4], _qr=g['q_ref'][:, 4], _z=g['base'][:, 2])


def figure(rows, entry, measured, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    for r in rows:
        if '_q' in r:
            ax[0].plot(r['_t'], r['_q'], color=fs.C['gt'], lw=0.8); ax[0].plot(r['_t'], r['_qr'], color=fs.C['plan'], lw=0.8, ls='--')
            ax[2].plot(r['_t'], (r['_q'] - r['_qr']) * 1e3, color=fs.C['est'], lw=0.8)
    ax[0].plot([], [], color=fs.C['gt'], label='measured'); ax[0].plot([], [], color=fs.C['plan'], ls='--', label='reference')
    ax[0].set(xlabel='reference time (s)', ylabel='FL thigh angle (rad)', title='A to B, hold, back'); ax[0].legend()
    ax[2].set(xlabel='reference time (s)', ylabel='measured - reference (mrad)', title='FL thigh tracking error')
    mc.ratio_panel(ax[1], rows, entry, measured)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    return mc.seed_loop(args, seed_fn, RULES, figure, 'posture_transition')
