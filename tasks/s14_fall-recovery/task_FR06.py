"""FR06 interrupt locomotion following a fall: command arbitration.

The Go2 trots under a navigator that keeps sending a forward velocity command. A shove knocks it over; the arbiter
(FR06_arbiter.py) must take the torques away from the gait within a bounded time of the body passing 45 deg, refuse every
navigator command while the robot is down, never interrupt a walk that does not fall, and give the gait back only after the
robot has stood for 1 s.

run(args) -> {'measured', 'per_seed', 'outputs'}; called by run.py (motionlab.stage_main) when acceptance.json has an FR06 entry,
and by `python task_FR06.py --split tuning|heldout [--video]` (entry in FR06_acceptance.json) before it has.
Per seed: fall (arbiter on), the same fall with the arbiter off (what the gait does alone), shove (a shove the robot survives),
clean walk (straight, turn, sidestep, no push), and the re-arm test (see rearm_trial)."""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import FR06_arbiter as A  # noqa: E402
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import scenes as S  # noqa: E402
import navigation as N  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

ONSET_DEG = 45.0                    # true tilt that defines the start of a fall (scenes.true_posture boundary)
T_LOG = 3.6                         # s logged after the start of the push: the takeover (up to ~1 s later) + 2.0 s bound + 0.3 s rest hold
DWELL_S = 0.10                      # a dip beyond 45 deg shorter than the reaction budget is a stumble that recovered, not a fall
T_SETTLE = 0.5                      # s of joint computed torque before the trot starts
FALL_DIRS = [(0, 1), (0, -1), (-1, 0)]            # shove directions that topple the trotting robot (probe: +x does not at 300 N)
SHOVE_DIRS = [(0, 1), (0, -1), (1, 0), (-1, 0)]
COLS = ['t', 'tilt_true', 'tilt_est', 'state', 'cmd_in', 'cmd_out', 'z', 'v', 'w', 'qd_frac', 'tau_frac', 'src', 'rate_est', 'pred_deg']
SRC = dict(loco=0, reflex=1, recovery=2)


def nav_straight(v):
    return lambda t: (v, 0.0, 0.0)


def nav_course(t):                  # straight, then a turn while moving, then a sidestep (t counted from the trot start)
    return (0.3, 0.0, 0.0) if t < 1.5 else (0.2, 0.0, 0.6) if t < 3.0 else (0.0, 0.15, 0.0)


def trial(seed, kind, enabled=True, conditions=None, rec=None, rearm=False, arb_kw=None):
    """kind: 'fall' | 'shove' | 'clean'. Returns dict(log, arbiter, truth fields). The push is drawn from default_rng(seed + 100)."""
    rng = np.random.default_rng(seed + 100)
    m, d, cond = S.scene(seed, conditions); cond.pop('rng_state', None)
    q0 = sim.Q_STAND + rng.normal(0, 0.03, 12)
    sim.place_on_ground(m, d, q0)
    hold = ml.joint_ct()(m, lambda d: (q0, np.zeros(12), np.zeros(12), np.ones(4, bool)))
    sim.run(m, d, hold, T_SETTLE)
    prox = N.Proprioception(m, seed + 9000)
    v = rng.uniform(0.2, 0.4)
    nav = nav_course if kind == 'clean' else nav_straight(v)
    t_push = rng.uniform(1.8, 2.4)
    if kind == 'fall':
        F, dr = rng.uniform(220, 300), FALL_DIRS[rng.integers(len(FALL_DIRS))]
    else:
        F, dr = rng.uniform(60, 120), SHOVE_DIRS[rng.integers(len(SHOVE_DIRS))]
    t_end = {'fall': t_push + T_LOG, 'shove': t_push + T_LOG, 'clean': 4.5}[kind]
    arb = A.Arbiter(m, nav, prox, enabled=enabled, **(arb_kw or {}))
    base, idx, rows = m.jnt_bodyid[0], sim.index(m), []
    t0, k, dec = d.time, [0], round(A.DT / m.opt.timestep)

    def step(m, d):
        t = d.time - t0
        d.xfrc_applied[base, :3] = np.array([dr[0], dr[1], 0.0]) * F if (kind != 'clean' and t_push <= t < t_push + 0.3) else 0.0
        prox.physics_step(m, d)
        k[0] += 1
        if rec:
            rec(m, d)
        if k[0] % dec == 0:
            tau = d.actuator_force[idx.act]
            rows.append([t, S.true_tilt_deg(d), np.degrees(arb.mon.tilt), arb.state == 'latched', arb.cmd_in[0], arb.cmd_out[0],
                         d.qpos[2], np.linalg.norm(d.qvel[:3]), np.linalg.norm(d.qvel[3:6]),
                         np.max(np.abs(d.qvel[6:]) / np.tile(A.QD_MAX, 4)), np.max(np.abs(tau) / A.TAU_MAX), SRC[arb.src], arb.mon.rate, np.degrees(arb.mon.pred)])
    sim.run(m, d, arb, t_end, ctrl_dt=A.DT, on_step=step)
    L = np.array(rows, float)
    out = dict(seed=seed, kind=kind, enabled=enabled, log=L, arb=arb, cond=dict(cond, push_N=float(F) if kind != 'clean' else 0.0,
               push_dir=list(dr), t_push=float(t_push), speed=float(v)), posture=S.true_posture(d), m=m, d=d, t0=t0)
    out['t_onset'] = onset_time(L)
    out['t_take'] = None if arb.t_take is None else arb.t_take + (L[0, 0] - A.DT)   # arbiter clock starts at the first control tick
    return out


def onset_time(L, deg=ONSET_DEG, dwell=DWELL_S):
    """First time the true tilt passes `deg` and stays beyond it for `dwell` s; None if it never does."""
    n = round(dwell / A.DT)
    ok = L[:, 1] >= deg
    for i in range(len(ok) - n):
        if ok[i:i + n].all():
            return float(L[i, 0])
    return None


def at_rest(L, t_from, v=0.05, w=0.2, hold=0.3):
    """First time after t_from at which the true base speed stays below v and angular speed below w for `hold` s; None if never."""
    ok = (L[:, 7] < v) & (L[:, 8] < w) & (L[:, 0] >= t_from)
    n = round(hold / A.DT)
    for i in range(len(ok) - n):
        if ok[i:i + n].all():
            return float(L[i, 0])
    return None


def score_fall(r, t_on):
    """t_on: time the true tilt passes 45 deg in the run without the arbiter (the gait alone), the same trial up to the takeover."""
    L, arb = r['log'], r['arb']
    t_tk = r['t_take']
    lat = None if (t_on is None or t_tk is None) else t_tk - t_on
    lat_rows = L[L[:, 0] >= (t_tk + 2 * A.DT if t_tk is not None else 1e9)]      # the reflex torque acts from the tick after the takeover; the row of the takeover still shows the gait's
    rest = None if t_tk is None else at_rest(L, t_tk)
    return dict(seed=r['seed'], onset_s=t_on, takeover_s=t_tk, latency_s=lat, reason=arb.why, posture=r['posture'],
                max_tilt_deg=float(L[:, 1].max()), nav_ticks_latched=int(arb.n_rej + arb.n_acc_latched), nav_rejected=int(arb.n_rej),
                nav_accepted_latched=int(arb.n_acc_latched), loco_ticks_latched=int(np.sum((L[:, 3] > 0) & (L[:, 11] == 0))),
                cmd_out_latched_max=float(np.abs(L[L[:, 3] > 0][:, 5]).max()) if (L[:, 3] > 0).any() else 0.0,
                settle_s=None if rest is None else rest - t_tk,
                peak_tau_frac_latched=float(lat_rows[:, 10].max()) if len(lat_rows) else None,
                peak_qd_frac_latched=float(lat_rows[:, 9].max()) if len(lat_rows) else None, condition=r['cond'])


def rearm_trial(seed, conditions=None, arb_kw=None):
    """Fall (arbiter on), then the robot is put back on its feet by a stand-in for the recovery of tasks FR07 to FR10 (pose reset to
    the standing posture, module 07 joint PD with the stance feet's gravity torques holding it, attached as the arbiter's recovery
    source). The navigator keeps commanding the same speed. Measured: the navigator's command must not reach the gait until the robot
    has stood for rearm_s, and the gait must then walk on for 2 s without a new interruption. The log runs 2.5 s past the release."""
    r = trial(seed, 'fall', True, conditions, arb_kw=arb_kw)
    arb, m, d = r['arb'], r['m'], r['d']
    q0 = sim.Q_STAND
    sim.place_on_ground(m, d, q0)
    arb.recovery = ml.joint_pdg()(m, lambda d: (q0, np.zeros(12), np.zeros(12), np.ones(4, bool)))
    c0, prox, acc0 = arb.clock, arb.prox, arb.n_acc_latched
    for _ in range(int(7.0 / 0.5)):                      # 0.5 s chunks until the walk has run 2.5 s after the release
        sim.run(m, d, arb, 0.5, ctrl_dt=A.DT, on_step=lambda m, d: prox.physics_step(m, d))
        if arb.t_release is not None and arb.clock - arb.t_release >= 2.5:
            break
    t_rel = None if arb.t_release is None else arb.t_release - c0
    walked = None if arb.t_release is None else arb.clock - arb.t_release
    return dict(seed=seed, release_delay_s=t_rel, walk_after_release_s=walked, early_accepts=int(arb.n_acc_latched - acc0),
                second_takeover=bool(arb.state == 'latched'), posture_end=S.true_posture(d), tilt_end_deg=S.true_tilt_deg(d), rearm_s=arb.rearm_s)


# ---- scoring over the split -------------------------------------------------------------------------------------------------

def episode(seed, kind, cond, arb_kw=None, rec=None):
    """One trial with the arbiter on. If the arbiter took over (or kind is 'fall'), the same trial without it says whether the robot
    would have fallen: fell = the true tilt of the gait alone passes 45 deg, or the gait itself fails (module 08 QP infeasible: it
    produces no torque, the same as a fall for the walk). Until the takeover the two runs are identical. The latency is measured
    from the 45 deg crossing, or from the gait failure when the tilt never reaches 45 deg."""
    on = trial(seed, kind, True, cond, rec=rec, arb_kw=arb_kw)
    took = on['arb'].t_take is not None
    base = trial(seed, kind, False, cond) if (took or kind == 'fall') else on
    t_on = base['t_onset']
    t_fault = None if base['arb'].t_fault is None else base['arb'].t_fault + (base['log'][0, 0] - A.DT)
    crossed = t_on is not None
    t_ref = t_on if crossed else t_fault
    ep = dict(seed=seed, kind=kind, on=on, base=base, took=took, fell=bool(crossed or t_fault is not None), crossed=crossed, t_onset=t_ref,
              t_fault=t_fault, acc_frac=on['arb'].n_acc_walk / max(1, on['arb'].n_nav_ticks), max_tilt=float(on['log'][:, 1].max()),
              base_max_tilt=float(base['log'][:, 1].max()))
    ep['score'] = score_fall(on, t_ref) if (took and t_ref is not None) else None
    return ep


def figure(eps, path):
    F = [e for e in eps if e['fell'] and e['took']]
    surv = [e for e in eps if not e['fell']]
    fig, ax = plt.subplots(2, 2, figsize=(11, 6.4))
    a = ax[0, 0]
    for e in F:
        L = e['on']['log']; s = e['score']
        a.plot(L[:, 0] - s['takeover_s'], L[:, 1], color=fs.C['gt'], lw=0.7)
        a.plot(L[:, 0] - s['takeover_s'], L[:, 2], color=fs.C['est'], lw=0.7)
    a.plot([], [], color=fs.C['gt'], label='true tilt'); a.plot([], [], color=fs.C['est'], label='IMU estimate')
    a.axhline(ONSET_DEG, color=fs.C['plan'], ls='--', lw=0.8, label='45 deg'); a.axvline(0, color=fs.C['bad'], lw=0.8, label='takeover')
    a.legend(loc='upper left')
    a.set(xlabel='time from the takeover (s)', ylabel='tilt (deg)', title=f'{len(F)} falls, arbiter on', xlim=(-0.6, 2.5))
    a = ax[0, 1]
    e = F[0]; L = e['on']['log']; s = e['score']
    a.plot(L[:, 0], L[:, 4], color=fs.C['plan'], lw=1.2, label='navigator command vx')
    a.plot(L[:, 0], L[:, 5], color=fs.C['est'], lw=1.2, ls='--', label='command reaching the gait')
    a.plot(L[:, 0], L[:, 11] * 0.1, color=fs.C['good'], lw=0.9, label='torque source (0.1 reflex)')
    a.axvline(s['takeover_s'], color=fs.C['bad'], lw=0.8)
    a.set(xlabel='time since trot start (s)', ylabel='m/s', title=f'arbitration, seed {e["seed"]}'); a.legend(loc='upper right')
    a = ax[1, 0]
    for e in surv:
        L = e['on']['log']; a.plot(L[:, 0], L[:, 1], color=fs.C['good'] if e['kind'] != 'clean' else fs.C['est2'], lw=0.6)
    a.axhline(ONSET_DEG, color=fs.C['plan'], ls='--', lw=0.8)
    a.set(xlabel='time since trot start (s)', ylabel='true tilt (deg)', title=f'{len(surv)} walks the gait survives: shoves and clean courses')
    a = ax[1, 1]
    a.scatter(range(len(F)), [e['score']['latency_s'] * 1e3 for e in F], color=fs.C['est'], s=18, label='takeover - 45 deg crossing (gait alone)')
    ft = [(e['t_fault'] - e['t_onset']) * 1e3 if (e['t_fault'] is not None and e['t_onset'] is not None) else np.nan for e in F]
    a.scatter(range(len(F)), ft, color=fs.C['bad'], marker='x', s=22, label='gait fault - 45 deg crossing')
    a.axhline(0, color=fs.C['grid'], lw=0.8); a.axhline(100, color=fs.C['plan'], ls='--', lw=0.8, label='0.10 s bound')
    a.set(xlabel='fall index', ylabel='ms', title='latency per fall'); a.legend(loc='best')
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


MEASURED = ('n_seeds', 'n_falls', 'n_survived_walks', 'fall_interrupted_rate', 'max_latency_s', 'n_false_interrupts', 'walk_command_accept_rate', 'nav_rejected_rate', 'nav_accepted_while_latched', 'gait_torque_ticks_while_latched', 'max_gait_command_while_latched', 'max_settle_s', 'peak_torque_frac_latched', 'rearm_early_accepts', 'rearm_max_delay_s', 'rearm_min_delay_s', 'rearm_walk_ok')   # keys of run(args)["measured"]; tests/test_stage.py checks the acceptance entry against them


def run(args):
    entry = args.entry
    seeds = entry[f'{args.split}_seeds']
    cond = entry.get('conditions')
    kw = getattr(args, 'arb_kw', None)
    eps, R = [], []
    for s in seeds:
        for kind in ('fall', 'shove', 'clean'):
            rec = None
            if args.video and s == seeds[0] and kind == 'fall':
                rec = sim.Recorder(S.scene(s)[0], args.media / f'{args.id}_interrupt.mp4', width=960, height=540, distance=1.8, azimuth=140,
                                   elevation=-15, contacts=False)
            e = episode(s, kind, cond, kw, rec=rec); eps.append(e)
            if rec:
                rec.close(); rec.still(e['on']['d'], args.media / f'{args.id}_interrupt.png'); rec.__exit__()
        R.append(rearm_trial(s, cond, kw))
    falls = [e for e in eps if e['fell']]
    surv = [e for e in eps if not e['fell']]
    sc = [e['score'] for e in falls if e['score'] is not None]
    lat = [e['score']['latency_s'] for e in falls if e['score'] is not None]
    walk_ok = [(not x['second_takeover']) and x['posture_end'] == 'standing' and (x['walk_after_release_s'] or 0) >= 2.0 for x in R]
    measured = dict(
        n_seeds=len(seeds), n_falls=len(falls), n_survived_walks=len(surv),
        fall_interrupted_rate=float(np.mean([e['took'] for e in falls])) if falls else 0.0,
        max_latency_s=float(max(lat)) if (lat and len(lat) == len(falls)) else None,
        n_false_interrupts=int(sum(e['took'] for e in surv)),
        walk_command_accept_rate=float(min([e['acc_frac'] for e in surv] or [0.0])),
        nav_rejected_rate=float(min([x['nav_rejected'] / max(1, x['nav_ticks_latched']) for x in sc] or [0.0])),
        nav_accepted_while_latched=int(sum(x['nav_accepted_latched'] for x in sc)),
        gait_torque_ticks_while_latched=int(sum(x['loco_ticks_latched'] for x in sc)),
        max_gait_command_while_latched=float(max([x['cmd_out_latched_max'] for x in sc] or [0.0])),
        max_settle_s=float(max([x['settle_s'] if x['settle_s'] is not None else 9.9 for x in sc] or [9.9])),
        peak_torque_frac_latched=float(max([x['peak_tau_frac_latched'] or 0 for x in sc] or [0.0])),
        rearm_early_accepts=int(sum(x['early_accepts'] for x in R)),
        rearm_max_delay_s=float(max(x['release_delay_s'] if x['release_delay_s'] is not None else 99 for x in R)),
        rearm_min_delay_s=float(min(x['release_delay_s'] if x['release_delay_s'] is not None else 99 for x in R)),
        rearm_walk_ok=bool(all(walk_ok)),
    )
    name = f'{args.id}_interrupt' + ('' if args.split == 'heldout' else '_tuning')
    figure(eps, args.figures / name)
    per_seed = []
    for e in eps:
        x = e['score'] or {}
        per_seed.append(dict(seed=e['seed'], kind=e['kind'], fell_without_arbiter=e['fell'], took_over=e['took'], base_max_tilt_deg=e['base_max_tilt'], crossed_45=e['crossed'],
                             onset_s=e['t_onset'], takeover_s=x.get('takeover_s'), latency_s=x.get('latency_s'), reason=e['on']['arb'].why, posture=e['on']['posture'],
                             settle_s=x.get('settle_s'), peak_tau_frac_latched=x.get('peak_tau_frac_latched'), accept_frac=e['acc_frac'],
                             max_tilt_deg=e['max_tilt'], push_N=e['on']['cond']['push_N']))
    per_seed += [dict(kind='rearm', **r) for r in R]
    outputs = [f'figures/{name}.png'] + ([f'media/{args.id}_interrupt.mp4', f'media/{args.id}_interrupt.png'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs)


if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('--split', default='tuning', choices=('tuning', 'heldout'))
    ap.add_argument('--video', action='store_true')
    ap.add_argument('--seeds', type=int, nargs='*')
    a = ap.parse_args()
    entry = json.loads((HERE / 'FR06_acceptance.json').read_text())['FR06']
    if a.seeds is not None:
        entry = dict(entry, **{f'{a.split}_seeds': a.seeds})
    args = argparse.Namespace(id='FR06', split=a.split, video=a.video, entry=entry, figures=HERE / 'figures', media=HERE / 'media')
    out = run(args)
    checks, ok = ml.judge(entry['checks'], out['measured']) if entry.get('checks') else ({}, None)
    print(json.dumps(out['measured'], indent=1, default=float))
    for k, v in checks.items():
        print(('PASS ' if v['passed'] else 'FAIL '), k, v['value'], v['rule'])
    for p in out['per_seed']:
        print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in p.items()})
