"""FR15 reinitialise locomotion after recovery: belly-down fall, get-up, gate, fresh module 09 controller, walking test.

The robot lies prone (scenes.fallen). Phase 1, get-up: joint PD on a min-jerk path to the standing joints (module 07 joint_pd,
2 s). Phase 2, balance: module 09's 'stand' gait (module 08 GRF QP) lifts and holds the body. The gate (motionlab.standing plus
a height floor, held for 0.3 s) decides when locomotion may start. Phase 3, reinitialisation: a NEW module 09 Locomotion is
created at the hand-over (target pose = measured pose, yaw target = measured yaw), the trot clock restarts at the hand-over
(shifted gait), the command is rate limited from zero. Phase 4, walking test: forward, arc, sideways, stop.
naive=True skips phase 2 and the reset (trot on the absolute clock, command step): the control experiment.

run(args) is called by run.py (motionlab.stage_main). Run standalone (acceptance entry read from acceptance.json):
    python task_FR15.py --split tuning|heldout [--video] [--naive]"""
import argparse
import datetime
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills')); sys.path.insert(0, str(HERE))
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import locomotion as L  # noqa: E402
import scenes as S  # noqa: E402
import balance as B  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from common import quat_to_R  # noqa: E402

CTRL_DT = 0.004                       # s, 250 Hz, module 09 validate.py
ACC = np.array([1.0, 1.0, 2.0])       # command rate limits m/s^2, m/s^2, rad/s^2, module 09 validate.py
T_UP, KP, KD = 2.0, 60.0, 2.0         # get-up duration (s) and joint PD gains (module 07 joint_pd defaults)
Z_MIN, HOLD_S = 0.26, 0.3             # gate: base height floor (m) and time the gate must hold continuously (s)
FALL_TILT_DEG, FALL_Z = 35.0, 0.15    # fall during the walking test: tilt beyond this or base below this height
# walking test, seconds from the hand-over: (duration, (vx, vy, wz)); the last 1.5 s of each is measured
WALK = [(4.0, (0.4, 0.0, 0.0)), (3.0, (0.2, 0.0, 0.6)), (3.0, (0.0, 0.2, 0.0)), (2.0, (0.0, 0.0, 0.0))]
WINDOW = 1.5
MAX_WAIT_S = 3.0                      # s the gate may stay closed after the get-up before the trial is given up


class _Done(Exception):
    pass


class Gate:
    """Locomotion may start when the robot is standing (four feet above 12 N, tilt below 5 deg, base still) and the base is at
    least Z_MIN high, continuously for HOLD_S."""
    def __init__(self):
        self.since = None

    def __call__(self, m, d):
        ok = ml.standing(m, d)[0] and d.qpos[2] >= Z_MIN
        self.since = (d.time if self.since is None else self.since) if ok else None
        return self.since is not None and d.time - self.since >= HOLD_S


def profile(segments):
    ends = np.cumsum([dur for dur, _ in segments]); levels = np.array([lv for _, lv in segments], float)
    st = dict(t=0.0, u=np.zeros(3))

    def cmd(t):
        k = int(np.searchsorted(ends, t, side='right'))
        target = levels[k] if k < len(levels) else np.zeros(3)
        dt = max(t - st['t'], 0.0); st['t'] = t
        st['u'] = st['u'] + np.clip(target - st['u'], -ACC * dt, ACC * dt)
        return st['u'].copy()
    return cmd


def step_cmd(t):
    """The naive command: the WALK levels with no rate limit."""
    ends = np.cumsum([dur for dur, _ in WALK])
    k = int(np.searchsorted(ends, t, side='right'))
    return np.array(WALK[k][1] if k < len(WALK) else (0, 0, 0), float)


def shifted(gait, t0):
    return L.Gait(gait.name, gait.period, gait.duty, gait.offsets - t0 / gait.period)


def trial(seed, entry, rec=None, naive=False):
    """One seed. Returns dict(metrics, log) with log columns in LOG."""
    m, d, cond = S.fallen(seed, 'prone', entry.get('conditions'))
    idx = sim.index(m); q_lo, q_hi = m.jnt_range[1:, 0], m.jnt_range[1:, 1]
    q0 = d.qpos[idx.qpos].copy(); t_start = d.time
    gate, walk_cmd = Gate(), profile(WALK)
    st = dict(phase='getup', t_hand=None, loc=None, premature=False, sat=0, n=0, hand=None)
    walk_s = sum(x for x, _ in WALK)
    rows = []
    lim = np.tile([23.7, 23.7, 45.43], 4)

    def q_des(t):
        s = min(max((t - t_start) / T_UP, 0.0), 1.0)
        return q0 + (sim.Q_STAND - q0) * (10 * s**3 - 15 * s**4 + 6 * s**5)

    def ctrl(m, d):
        t = d.time - t_start
        ready = gate(m, d)
        if st['phase'] == 'getup':
            if ready and t < T_UP:
                st['premature'] = True                       # the gate opened before the get-up path was finished
            tau = sim.joint_pd(m, q_des, KP, KD)(m, d)
            if t >= T_UP:
                st['phase'] = 'naive' if naive else 'balance'
                if naive:
                    st.update(loc=L.Locomotion(m, L.gaits()['trot']), t_hand=d.time, hand=_snap(m, d))
                else:
                    st['loc'] = L.Locomotion(m, L.gaits()['stand'])
        if st['phase'] == 'balance':
            tau = st['loc'](m, d)
            if ready:                                        # reinitialise: new controller, restart the clock, zero command
                loc = L.Locomotion(m, L.gaits()['stand']); loc.gait = shifted(L.gaits()['trot'], d.time)
                st.update(phase='walk', loc=loc, t_hand=d.time, hand=_snap(m, d))
                tau = loc(m, d)
        elif st['phase'] in ('walk', 'naive'):
            tw = d.time - st['t_hand']
            st['loc'].cmd[:] = walk_cmd(tw) if st['phase'] == 'walk' else step_cmd(tw)
            tau = st['loc'](m, d)
        if st['t_hand'] is not None and d.time - st['t_hand'] > walk_s:
            raise _Done
        sat = np.abs(tau) >= lim * 0.999
        R = quat_to_R(d.qpos[3:7]); yaw = np.arctan2(R[1, 0], R[0, 0])
        c, s_ = np.cos(yaw), np.sin(yaw)
        v = d.qvel[:2]; wz = (R @ d.qvel[3:6])[2]
        loc = st['loc']
        rows.append([t, *d.qpos[:3], yaw, S.true_tilt_deg(d), c * v[0] + s_ * v[1], -s_ * v[0] + c * v[1], wz,
                     *sim.foot_forces(m, d)[:, 2], *(loc.stance if loc is not None and st['phase'] != 'balance' else [np.nan] * 4),
                     sat.any(), {'getup': 0, 'balance': 1, 'walk': 2, 'naive': 2}[st['phase']]])
        return tau

    try:
        sim.run(m, d, ctrl, T_UP + MAX_WAIT_S + walk_s + 0.5, CTRL_DT, on_step=rec)
    except _Done:
        pass
    a = np.array(rows, float)
    return dict(log=a, cond=cond, st=st, m=m, d=d)


def _snap(m, d):
    return dict(tilt=S.true_tilt_deg(d), z=float(d.qpos[2]), speed=float(np.linalg.norm(d.qvel[:3])))


def metrics(r):
    """Per-seed numbers from the log (heading-frame speeds, true tilt and height, foot forces), all documented in the README."""
    a, st = r['log'], r['st']
    if st['t_hand'] is None:
        return dict(handed_over=False, fell=True)
    t0 = a[:, 0][np.argmax(a[:, 18] == 2)]                    # log time of the first walking row (= hand-over)
    w = a[a[:, 18] == 2]; tw = w[:, 0] - t0
    ends = np.cumsum([x for x, _ in WALK]); begs = ends - np.array([x for x, _ in WALK])
    win = lambda k: (tw >= ends[k] - WINDOW) & (tw < ends[k])        # noqa: E731
    mean = lambda col, k: float(w[win(k), col].mean())              # noqa: E731
    yaw = np.unwrap(w[:, 4]); i_end = np.searchsorted(tw, ends[0]) - 1
    dx, dy = w[i_end, 1] - w[0, 1], w[i_end, 2] - w[0, 2]
    lateral = -np.sin(yaw[0]) * dx + np.cos(yaw[0]) * dy
    stance_sched = w[:, 13:17] == 1
    touch = (w[1:, 9:13] > 12.0) & ~(w[:-1, 9:13] > 12.0)
    stop = (tw >= ends[3] - 0.5)
    return dict(
        handed_over=True, fell=bool((w[:, 5] > FALL_TILT_DEG).any() or (w[:, 3] < FALL_Z).any()),
        gate_refused_while_down=not st['premature'], time_to_engage_s=float(t0), handover=st['hand'],
        fwd_speed_err_mps=abs(mean(6, 0) - WALK[0][1][0]), fwd_cross_speed_mps=abs(mean(7, 0)),
        arc_yaw_rate_err_radps=abs(mean(8, 1) - WALK[1][1][2]), arc_speed_err_mps=abs(mean(6, 1) - WALK[1][1][0]),
        lat_speed_err_mps=abs(mean(7, 2) - WALK[2][1][1]),
        fwd_yaw_drift_deg=float(abs(np.degrees(yaw[i_end] - yaw[0]))), fwd_lateral_drift_m=float(abs(lateral)),
        max_tilt_deg=float(w[:, 5].max()), min_base_height_m=float(w[:, 3].min()),
        contact_agreement=float(np.mean(stance_sched == (w[:, 9:13] > 1.0))),
        min_steps_per_foot=int(touch.sum(axis=0).min()),
        stop_speed_mps=float(np.linalg.norm(w[stop][:, 6:8], axis=1).mean()),
        torque_saturation_frac=float(w[:, 17].mean()))


MAX_KEYS = ['time_to_engage_s', 'fwd_speed_err_mps', 'fwd_cross_speed_mps', 'arc_yaw_rate_err_radps', 'arc_speed_err_mps',
            'lat_speed_err_mps', 'fwd_yaw_drift_deg', 'fwd_lateral_drift_m', 'max_tilt_deg', 'stop_speed_mps',
            'torque_saturation_frac']
MIN_KEYS = ['min_base_height_m', 'contact_agreement', 'min_steps_per_foot']


def figure(res, entry, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    for r in res:
        a = r['log']; t = a[:, 0]
        ax[0].plot(t, a[:, 3], color=fs.C['gt'], lw=0.8)
        ax[0].plot(t, a[:, 5] / 100, color=fs.C['est'], lw=0.6, alpha=0.7)
    t_h = [r['st']['t_hand'] - r['log'][0, 0] for r in res if r['st']['t_hand'] is not None]
    ax[0].axvline(T_UP, color=fs.C['plan'], ls=':', lw=1); ax[0].axvline(np.mean(t_h), color=fs.C['good'], ls='--', lw=1)
    ax[0].text(T_UP + 0.05, 0.02, 'get-up ends', fontsize=7, color=fs.C['plan']); ax[0].text(np.mean(t_h) + 0.05, 0.1, 'hand-over', fontsize=7, color=fs.C['good'])
    ax[0].plot([], [], color=fs.C['gt'], label='base height (m)'); ax[0].plot([], [], color=fs.C['est'], label='tilt / 100 (deg)')
    ax[0].set(xlabel='time (s)', title=f'recovery and hand-over, {len(res)} seeds'); ax[0].legend(loc='center right', fontsize=7)
    cmd = profile(WALK); tt = np.arange(0, sum(x for x, _ in WALK), 0.01); C_ = np.array([cmd(x) for x in tt])
    for k, (lab, col) in enumerate([('vx', fs.C['est']), ('vy', fs.C['est2']), ('wz', fs.C['good'])]):
        for r in res:
            a = r['log']; w = a[a[:, 18] == 2]; tw = w[:, 0] - w[0, 0]
            ax[1].plot(tw, w[:, 6 + k], color=col, lw=0.4, alpha=0.5)
        ax[1].plot(tt, C_[:, k], color=col, lw=1.4, ls='--', label=f'{lab} command')
    ax[1].set(xlabel='time since hand-over (s)', ylabel='m/s or rad/s', title='heading-frame velocity, thin = measured'); ax[1].legend(fontsize=7, ncol=3, loc='lower center')
    checks = entry['checks']; keys = [k for k in checks if k in MAX_KEYS + MIN_KEYS][:9]
    for i, k in enumerate(keys):
        (op, thr), = checks[k].items(); v = np.array([r['metrics'][k] for r in res], float)
        x = v / thr if op == 'max' else thr / np.maximum(v, 1e-9)
        ax[2].scatter(np.full(len(x), i) + np.linspace(-0.15, 0.15, len(x)), x, s=10, color=[fs.C['good'] if y <= 1 else fs.C['bad'] for y in x])
    ax[2].axhline(1, color=fs.C['bad'], ls=':', lw=0.8); ax[2].set_xticks(range(len(keys)), [k.replace('_', ' ')[:16] for k in keys], rotation=45, ha='right', fontsize=6)
    ax[2].set(ylabel='worse side of threshold, 1 = limit', title='per seed', ylim=(0, 1.3))
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


MEASURED = ('success_rate', 'n_falls', 'n_seeds', 'gate_refused_while_down', 'handover_tilt_deg', 'handover_height_m', 'handover_speed_mps', 'time_to_engage_s', 'fwd_speed_err_mps', 'fwd_cross_speed_mps', 'arc_yaw_rate_err_radps', 'arc_speed_err_mps', 'lat_speed_err_mps', 'fwd_yaw_drift_deg', 'fwd_lateral_drift_m', 'max_tilt_deg', 'stop_speed_mps', 'torque_saturation_frac', 'min_base_height_m', 'contact_agreement', 'min_steps_per_foot')   # keys of run(args)["measured"]; tests/test_stage.py checks the acceptance entry against them


def run(args):
    entry = args.entry; seeds = entry[f'{args.split}_seeds']
    res, per_seed = [], []
    for s in seeds:
        rec = None
        if args.video and s == seeds[0]:
            m0, _, _ = S.scene(s)
            rec = sim.Recorder(m0, args.media / f'{args.id}_recovery_to_walk.mp4', width=960, height=540, distance=1.7, azimuth=150,
                               elevation=-18, contacts=True)
        r = trial(s, entry, rec=None if rec is None else _rec_for(rec), naive=getattr(args, 'naive', False))
        if rec is not None:
            rec.m = r['m']; rec.close(); rec.still(r['d'], args.media / f'{args.id}_recovery_to_walk.png'); rec.__exit__()
        r['metrics'] = metrics(r); res.append(r)
        per_seed.append(dict(seed=int(s), friction_scale=r['cond']['friction_scale'], payload_kg=r['cond']['payload_kg'],
                             yaw=r['cond']['yaw'], attempts=r['cond']['attempts'], metrics=r['metrics']))
    ok = [r for r in res if r['metrics'].get('handed_over')]
    k = [r['metrics'] for r in res]
    measured = dict(success_rate=float(np.mean([x.get('handed_over', False) and not x['fell'] for x in k])),
                    n_falls=int(sum(x['fell'] for x in k)), n_seeds=len(k),
                    gate_refused_while_down=bool(all(x.get('gate_refused_while_down', False) for x in k)),
                    handover_tilt_deg=float(max(x['handover']['tilt'] for x in k if x.get('handed_over'))),
                    handover_height_m=float(min(x['handover']['z'] for x in k if x.get('handed_over'))),
                    handover_speed_mps=float(max(x['handover']['speed'] for x in k if x.get('handed_over'))))
    for key in MAX_KEYS:
        measured[key] = float(max(x.get(key, np.inf) for x in k))
    for key in MIN_KEYS:
        measured[key] = float(min(x.get(key, -np.inf) for x in k))
    name = f'{args.id}_recovery_to_walk' + ('' if args.split == 'heldout' else '_tuning') + ('_naive' if getattr(args, 'naive', False) else '')
    if ok:
        figure(ok, entry, args.figures / name)
    outputs = ([f'figures/{name}.png'] if ok else []) + ([f'media/{args.id}_recovery_to_walk.mp4', f'media/{args.id}_recovery_to_walk.png'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs)


def _rec_for(rec):
    return lambda m, d: rec(m, d)


def main(argv=None):
    ap = argparse.ArgumentParser(); ap.add_argument('--split', choices=('tuning', 'heldout'), default='tuning')
    ap.add_argument('--video', action='store_true'); ap.add_argument('--naive', action='store_true')
    a = ap.parse_args(argv)
    entry = json.loads((HERE / 'acceptance.json').read_text())['FR15']
    args = argparse.Namespace(id='FR15', split=a.split, video=a.video, naive=a.naive, entry=entry, stage=HERE,
                              figures=HERE / 'figures', media=HERE / 'media')
    out = run(args)
    checks, ok = ml.judge(entry['checks'], out['measured'])
    st = ('verified' if ok else 'failed') if a.split == 'heldout' else ('tuning-pass' if ok else 'tuning-fail')
    h = ml.protocol._entry_hash(entry, (HERE / 'task_FR15.py').read_bytes())
    res = dict(id='FR15', stage=HERE.name, title=entry['title'], split=a.split, status=st, checks=checks, measured=out['measured'],
               seeds=entry[f'{a.split}_seeds'], acceptance_hash=h, outputs=out['outputs'], per_seed=out['per_seed'],
               command=f'python tasks/{HERE.name}/task_FR15.py --split {a.split}' + (' --naive' if a.naive else ''),
               date=datetime.date.today().isoformat())
    suffix = '' if a.split == 'heldout' else '-tuning'
    (HERE / 'results' / f'FR15{suffix}{"-naive" if a.naive else ""}.json').write_text(json.dumps(res, indent=1, default=float) + '\n')
    print(st, {k: (round(v['value'], 4) if isinstance(v['value'], float) else v['value']) for k, v in checks.items()})
    print('FAILED:', {k: (v['value'], v['rule']) for k, v in checks.items() if not v['passed']})


if __name__ == '__main__':
    main()
