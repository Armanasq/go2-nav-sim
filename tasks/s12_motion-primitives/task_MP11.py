"""MP11 pause and resume a movement (trajectory execution).

The MP06 circle gesture (FL, radius 0.03 m, 2.0 s). A pause is commanded 0.6 s into the curve and the resume 1.0 s later
(ml.at; ml.Player ramps the clock rate with a 0.25 s quintic). Plan numbers: Player alone, no robot: reference velocity steps
per sample against max|qdd| DT, a hard stop as positive control, the clock during the plateau, the time lost. Robot numbers: the
paused gesture against an unpaused one."""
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

LEG, R, T_CURVE, T_LIFT = 'FL', 0.03, 2.0, 0.8
T_PAUSE, T_RESUME, SETTLED = T_LIFT + 0.6, T_LIFT + 1.6, 0.4           # skill time of the commands; plateau starts SETTLED after
make = lambda p0: ml.circle(p0, R)  # noqa: E731
RULES = dict(success_rate='min', n_falls='sum', ref_velocity_jump_ratio='max', hard_stop_jump_ratio='min', tau_advance_in_pause_s='max',
             lost_time_error_s='max', completion_delay_error_s='max', hold_joint_drift_rad='max', joint_rms_error_rad='max',
             max_tilt_deg='max', foot_rms_error_m='max')


def player_run(tr, ramp):
    """Drive a Player with the pause and resume commands on the DT grid, as run_skill does. Returns t, tau, qd, t_done."""
    p, t, T, Q, done = ml.Player(tr, ramp), 0.0, [], [], None
    sent = set()
    while t < tr.duration + 3.0 and done is None:
        for name, at_ in (('pause', T_PAUSE), ('resume', T_RESUME)):
            if t >= at_ and name not in sent:
                getattr(p, name)(t); sent.add(name)
        _, qd, _ = p(t)
        T.append((t, p.tau)); Q.append(qd)
        if p.done:
            done = t
        t += ml.DT
    T = np.array(T)
    return T[:, 0], T[:, 1], np.array(Q), done


def seed_fn(m, d, cond, rec, entry):
    tr, _ = mc.gesture_plan(m, d.qpos[7:19].copy(), LEG, make, T_CURVE)
    bound = float(np.abs(tr.qdd).max() * ml.DT)
    t, tau, qd, done = player_run(tr, 0.25)
    _, _, qd_hard, _ = player_run(tr, 0.001)
    win = (t >= T_PAUSE + SETTLED) & (t <= T_RESUME)
    row = dict(ref_velocity_jump_ratio=float(np.abs(np.diff(qd, axis=0)).max() / bound),
               hard_stop_jump_ratio=float(np.abs(np.diff(qd_hard, axis=0)).max() / bound),
               tau_advance_in_pause_s=float(np.ptp(tau[win])), lost_time_error_s=float(abs(done - (tr.duration + T_RESUME - T_PAUSE))))
    base, ex0 = mg.gesture_run(m, d, None, LEG, make, T_CURVE)       # unpaused reference run
    if ex0 is None:
        return {**row, **base}
    got, ex = mg.gesture_run(m, d, rec, LEG, make, T_CURVE, monitor=ml.at((T_PAUSE, 'pause'), (T_RESUME, 'resume')))
    if ex is None:
        return {**row, **got}
    lg = ex['results'][1]['log']
    w = (lg['t'] >= T_PAUSE + SETTLED) & (lg['t'] <= T_RESUME) & lg['running']
    return {**row, **got, 'completion_delay_error_s': float(abs(got['completion_s'] - base['completion_s'] - (T_RESUME - T_PAUSE))),
            'hold_joint_drift_rad': float(np.ptp(lg['q'][w], axis=0).max()),
            '_clock': (t, tau), '_hard': (t, np.abs(qd_hard).max(1)), '_soft': (t, np.abs(qd).max(1)), '_ref': (lg['t'], lg['tau_ref'])}


def figure(rows, entry, measured, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    r = next((r for r in rows if '_clock' in r), None)
    if r is not None:
        ax[0].plot(*r['_clock'], color=fs.C['plan'], lw=1.2, label='planned clock')
        ax[0].plot(*r['_ref'], color=fs.C['est'], lw=0.9, ls='--', label='measured run')
        ax[0].axvspan(T_PAUSE, T_RESUME, color=fs.C['gt'], alpha=0.15)
        ax[0].set(xlabel='time (s)', ylabel='trajectory time (s)', title=f'seed {r["seed"]}: the clock stops, then resumes'); ax[0].legend(fontsize=7)
        ax[2].plot(*r['_soft'], color=fs.C['est'], lw=1.0, label='ramp 0.25 s'); ax[2].plot(*r['_hard'], color=fs.C['bad'], lw=0.9, label='hard stop')
        ax[2].set(xlabel='time (s)', ylabel='max reference joint speed (rad/s)', title='reference speed at the pause'); ax[2].legend(fontsize=7)
        ax[2].set_xlim(T_PAUSE - 0.3, T_PAUSE + 0.8)
    mc.ratio_panel(ax[1], rows, entry, measured)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    return mc.seed_loop(args, seed_fn, RULES, figure, 'pause_resume')
