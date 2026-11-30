"""MP09 execute synchronised leg movements (multi-joint trajectory).

All four feet move on straight base-frame lines on one clock (ml.foot_paths) to pitch the body 10 deg nose down with the feet
planted: the target of each foot is R_y(theta)^T times its start. 1.5 s down, 0.3 s hold, 1.5 s back. Plan numbers: the time at
which each leg has covered half of its excursion (skew), the stance slip of the straight lines against the arcs. Robot
numbers: the same skew from the measured feet, the body pitch from the base quaternion at the end of the hold and its overshoot."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import mp_common as mc  # noqa: E402
mc.pin('29f6f0013635')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
ml, sim, fs = mc.ml, mc.sim, mc.fs
from common import quat_to_R  # noqa: E402

THETA, T_MOVE, T_HOLD = np.radians(10.0), 1.5, 0.3
RULES = dict(success_rate='min', n_falls='sum', plan_leg_skew_s='max', plan_stance_slip_m='max', leg_skew_s='max', pitch_error_deg='max',
             pitch_overshoot_deg='max', foot_rms_error_m='max', joint_rms_error_rad='max', max_foot_slip_m='max',
             peak_torque_frac='max', contact_consistency='min')


def pitch_deg(d):
    R = quat_to_R(d.qpos[3:7])
    return float(np.degrees(np.arctan2(R[0, 2], R[2, 2])))               # R_y(theta) = [[c, 0, s], [0, 1, 0], [-s, 0, c]]


def plan(m, q):
    c, s = np.cos(THETA), np.sin(THETA)
    Ry = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    F = np.array([L.fk(q[3 * i:3 * i + 3]) for i, L in enumerate(ml.legs(m))])
    down = ml.foot_paths(m, q, {l: ml.line(F[i], Ry.T @ F[i]) for i, l in enumerate(mc.LEGS)}, T_MOVE, stance=(True,) * 4)
    held = down.then(ml.hold(down.q[-1], T_HOLD))
    back = ml.foot_paths(m, held.q[-1], {l: ml.line(Ry.T @ F[i], F[i]) for i, l in enumerate(mc.LEGS)}, T_MOVE, stance=(True,) * 4)
    return held.then(back)


def half_times(P, t, e):
    """Time at which each leg's progress along its excursion e (4, 3) first reaches 0.5. P (N, 4, 3) foot positions."""
    out = []
    for i in range(4):
        p = ((P[:, i] - P[0, i]) @ e[i]) / (e[i] @ e[i])
        k = int(np.argmax(p >= 0.5))
        out.append(float(np.interp(0.5, p[k - 1:k + 1], t[k - 1:k + 1])))
    return np.array(out)


class Tap:
    """run_skill recorder: keeps (time, pitch) at every step and forwards to the video recorder if there is one."""

    def __init__(self, rec):
        self.rec, self.t, self.pitch = rec, [], []

    def __call__(self, m, d):
        self.t.append(float(d.time)); self.pitch.append(pitch_deg(d))
        if self.rec is not None:
            self.rec(m, d)


def seed_fn(m, d, cond, rec, entry):
    q = d.qpos[7:19].copy()
    tr = plan(m, q)
    P = np.array([[L.fk(x[3 * i:3 * i + 3]) for i, L in enumerate(ml.legs(m))] for x in tr.q])
    k = int(round(T_MOVE / ml.DT))
    e = P[k] - P[0]
    row = dict(plan_leg_skew_s=float(np.ptp(half_times(P[:k + 1], tr.t[:k + 1], e))))
    tap, t0, p0 = Tap(rec), float(d.time), pitch_deg(d)
    r = ml.run_skill(m, d, ml.Skill('pitch_down_and_back', lambda m, d: tr), tap)
    if r['status'] != 'success':
        return dict(row, success_rate=0.0, n_falls=int(r.get('metrics', {}).get('fell', False)), reason=r['reason'])
    k_ = r['metrics']; lg = r['log']
    row['plan_stance_slip_m'] = float(r['feasibility']['worst']['stance_slip'])
    run = lg['running']
    M = np.array([[L.fk(x[3 * i:3 * i + 3]) for i, L in enumerate(ml.legs(m))] for x in lg['q'][run]])
    t = lg['t'][run]
    hold = (t >= T_MOVE + T_HOLD - 0.1) & (t <= T_MOVE + T_HOLD)
    kk = int(np.argmax(t >= T_MOVE + T_HOLD))
    pt, pp = np.array(tap.t) - t0, np.array(tap.pitch) - p0
    reached = float(np.mean(pp[(pt >= T_MOVE + T_HOLD - 0.1) & (pt <= T_MOVE + T_HOLD)]))
    row.update(success_rate=1.0, n_falls=0, leg_skew_s=float(np.ptp(half_times(M[:kk], t[:kk], M[hold].mean(0) - M[0]))),
               pitch_error_deg=abs(reached - np.degrees(THETA)), pitch_overshoot_deg=float(max(0.0, pp.max() - np.degrees(THETA))),
               foot_rms_error_m=k_['foot_rms_error_m'], joint_rms_error_rad=k_['joint_rms_error_rad'],
               max_foot_slip_m=k_['max_foot_slip_m'], peak_torque_frac=k_['peak_torque_frac'], contact_consistency=k_['contact_consistency'],
               _pitch=(pt, pp), _plan=tr.t, _prog=[((M[:kk, i] - M[0, i]) @ (M[hold].mean(0) - M[0])[i]) / ((M[hold].mean(0) - M[0])[i] @
                                                  (M[hold].mean(0) - M[0])[i]) for i in range(4)], _tk=t[:kk])
    return row


def figure(rows, entry, measured, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    r = next((r for r in rows if '_pitch' in r), None)
    if r is not None:
        for j, (leg, c) in enumerate(zip(mc.LEGS, (fs.C['est'], fs.C['est2'], fs.C['good'], fs.C['bad']))):
            ax[2].plot(r['_tk'], r['_prog'][j], color=c, lw=1.0, label=leg)
        ax[2].axhline(0.5, color=fs.C['gt'], lw=0.6, ls=':')
        ax[2].set(xlabel='time (s)', ylabel='share of excursion covered', title=f'seed {r["seed"]}: four feet, one clock'); ax[2].legend(fontsize=7)
    for r in rows:
        if '_pitch' in r:
            ax[0].plot(*r['_pitch'], color=fs.C['est'], lw=0.7, alpha=0.7)
    ax[0].axhline(10, color=fs.C['plan'], lw=1.0, label='planned 10 deg'); ax[0].legend(fontsize=7)
    ax[0].set(xlabel='time (s)', ylabel='pitch change (deg)', title='body pitch, all seeds')
    mc.ratio_panel(ax[1], rows, entry, measured)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    return mc.seed_loop(args, seed_fn, RULES, figure, 'synchronised_legs')
