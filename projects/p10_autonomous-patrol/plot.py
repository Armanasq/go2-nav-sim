#!/usr/bin/env python3
"""Figures and the results table from results/NAME.json, .npz and NAME_bag.json.
usage: python3 projects/p10_autonomous-patrol/plot.py patrol OUT.png RUN [RUN ...]   one map panel per run
       python3 projects/p10_autonomous-patrol/plot.py chain OUT.png RUN FREEZE_RUN [FREEZE_RUN ...]   delay histogram, dead-man stop
       python3 projects/p10_autonomous-patrol/plot.py table RUN [RUN ...]           the Markdown table in Results
       python3 projects/p10_autonomous-patrol/plot.py ages RUN [RUN ...]            command ages and the chi-square tests
       python3 projects/p10_autonomous-patrol/plot.py delay OUT.png RUN [RUN ...]   lateral error on leg 0 against added delay (Try this 4)"""
import importlib.util, json, pathlib, sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
for p in (HERE, HERE.parent / 'p08_navigate-with-nav2', HERE.parent / 'p02_teleop-and-safety', HERE.parents[1] / 'src/go2_nav_sim/scripts'):
    sys.path.insert(0, str(p))
# project 8's arena drawing and house colours; loaded by path because this file is also called plot.py
_spec = importlib.util.spec_from_file_location('p08_plot', HERE.parent / 'p08_navigate-with-nav2/plot.py'); p08 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(p08)  # type: ignore[union-attr]
draw_arena, plans_of, GT, ODOM, AMCL, PLAN = p08.draw_arena, p08.plans_of, p08.GT, p08.ODOM, p08.AMCL, p08.PLAN
import patrol_logic as pl  # noqa: E402
import mission_logic as ml  # noqa: E402
from measure_stop import stop_time  # noqa: E402


def load(n):
    j = json.loads((HERE / f'results/{n}.json').read_text())
    bag = HERE / f'results/{n}_bag.json'
    return j, np.load(HERE / f'results/{n}.npz'), json.loads(bag.read_text()) if bag.exists() else {}


def patrol(out, names):
    runs = [load(n) for n in names]
    fig, axes = plt.subplots(1, len(runs), figsize=(6.5 * len(runs), 5.6), squeeze=False)
    for ax, (j, d, _) in zip(axes[0], runs):
        draw_arena(ax, pl.WAYPOINTS)
        sel = lambda a: a[(a[:, 0] >= j['t_start']) & (a[:, 0] <= j['t_end'])]
        gt, od, am = sel(d['gt']), sel(d['odom']), sel(d['amcl'])
        ax.plot(gt[:, 1], gt[:, 2], color=GT, lw=2.5, label='ground truth (/odom_gt)')
        ax.plot(od[:, 1], od[:, 2], color=ODOM, lw=1, label='lidar-inertial odometry (/odom)')
        ax.plot(am[:, 1], am[:, 2], '.', color=AMCL, ms=3, label=f"AMCL on {j['map']}, in world frame")
        b = j.get('box_run')
        if b:
            ax.add_patch(Rectangle((b['x'] - pl.BOX / 2, b['y'] - pl.BOX / 2), pl.BOX, pl.BOX, fill=False, hatch='///', ec='black', lw=1.5,
                                   label='spawned box (not on the map)'))
            plans = plans_of(d)
            ax.plot(*[p for t, p in plans if t <= b['t']][-1].T, '--', color=PLAN, lw=2, label='last plan before the box')
            if 't_replan' in b:
                ax.plot(*next(p for t, p in plans if abs(t - b['t_replan']) < 1e-6).T, '-', color=PLAN, lw=2,
                        label=f"first plan around it, {b['replan_after_s']} s later")
            ax.plot(*b['robot'], 'x', color='black', ms=9, mew=2, label='robot when the box appeared')
        f = j.get('freeze')
        if f:
            k = np.searchsorted(gt[:, 0], f['t_last_in'])
            ax.plot(gt[k, 1], gt[k, 2], 's', color='crimson', ms=8, label='velocity_smoother paused')
        ax.set_title(f"{j['name']}: {j['result']}, missed {j['missed_waypoints']}, {j['time_s']} s", fontsize=10)
        ax.legend(loc='lower center', fontsize=8, bbox_to_anchor=(0.5, -0.32), ncol=2)
    save(fig, out)


def chain(out, name, freeze_name, *others):
    j, d, _ = load(name); jf, df, _ = load(freeze_name); f = jf['freeze']
    fig, (a1, a2, a3) = plt.subplots(1, 3, figsize=(19, 4.6))
    t = age_test(j, d)
    k = np.arange(len(t['obs']))
    a1.bar(5 * k, t['obs'], width=4.2, color=ODOM, label=f"measured, {t['n']} moving commands")
    a1.step(5 * k[:10], np.full(10, t['n_u'] / 10), where='mid', color='black', ls=':', lw=1.5,
            label=f"uniform, period 50 ms: chi2 {t['chi_u']:.0f}, p {t['p_u']:.0e}")
    a1.plot(5 * k, t['exp'], 'o-', color=PLAN, ms=4, lw=1.5,
            label=f"from Nav2's gaps (mean {t['gap_ms']:.1f} ms): chi2 {t['chi_r']:.0f}, p {t['p_r']:.0e}")
    a1.set_xticks(5 * k); a1.set_xticklabels([str(5 * i) for i in k[:-1]] + [f'>={5 * k[-1]}'], fontsize=7)
    a1.set_xlabel('age of the Nav2 command the safety node sent on (ms, 5 ms grid of /clock)'); a1.set_ylabel('/cmd_vel messages')
    a1.set_title(f"{name}: median {t['median']:.0f} ms, 95 % {t['p95']:.0f} ms, mean {t['mean']:.1f} ms (grid +-5 ms)", fontsize=10)
    a1.legend(fontsize=7, loc='lower left')
    t0 = f['t_last_in']; w = lambda a: a[(a[:, 0] >= t0 - 1.5) & (a[:, 0] <= f['t_resume'] + 1.0)]
    a, b = w(df['nav_cmd']), w(df['cmd'])
    a2.step(a[:, 0] - t0, a[:, 1], where='post', color=PLAN, lw=4, alpha=0.7, label='/nav/cmd_vel (Nav2, into the safety node)')
    a2.step(b[:, 0] - t0, b[:, 1], where='post', color=ODOM, lw=1.5, label='/cmd_vel (safety node, to CHAMP)')
    rows = [tuple(r[:3]) for r in df['gt'] if t0 - 2 <= r[0] <= f['t_resume'] + 1.0]
    _, sp = stop_time(rows, t0); sp = np.array(sp)
    a2.plot(sp[:, 0] - t0, sp[:, 1], color=GT, lw=2.5, label='true speed (/odom_gt, 0.5 s window)')
    a2.axvspan(f['t'] - t0, f['t_resume'] - t0, color='crimson', alpha=0.08, label='velocity_smoother paused')
    if f['standstill_after_s']:
        a2.axvline(f['standstill_after_s'], color='black', ls=':', lw=1)
    a2.set_xlabel('time after the last Nav2 command (simulated s)'); a2.set_ylabel('forward speed (m/s)')
    a2.set_title(f"{freeze_name}: zero sent after {f['zero_out_after_s']} s, standstill after {f['standstill_after_s']} s, "
                 f"{f['walked_m']} m", fontsize=10)
    a2.legend(fontsize=8, loc='upper right')
    pauses, kinds = [], []
    for n, c in zip((freeze_name, *others), (ODOM, 'crimson', PLAN)):           # true speed of each freeze run, same time axis
        jf, df, _ = load(n); f = jf['freeze']; t0 = f['t_last_in']
        pauses.append(f['t_resume'] - f['t']); kinds.append(f"{n} ({'safety node' if 'cmd_safety' in jf['chain']['/cmd_vel'] else 'no safety node'})")
        _, sp = stop_time([tuple(r[:3]) for r in df['gt'] if t0 - 2 <= r[0] <= t0 + 3.5], t0); sp = np.array(sp)
        stop = f'standstill after {f["standstill_after_s"]} s, {f["walked_m"]} m' if f['standstill_after_s'] else 'no standstill'
        a3.plot(sp[:, 0] - t0, sp[:, 1], color=c, lw=2, label=f"{n}: {stop} (pause {f['t_resume'] - f['t']:.1f} s)")
    a3.set_xlabel('time after the last Nav2 command (simulated s)'); a3.set_ylabel('true forward speed (m/s)')
    span = '-'.join(sorted({f'{p:.1f}' for p in (min(pauses), max(pauses))}))           # the title names only the runs passed
    a3.set_title(f"pause {span} s: " + ', '.join(kinds), fontsize=10); a3.legend(fontsize=8, loc='lower left')
    save(fig, out)


H = 0.005     # /clock step: Gazebo publishes simulated time at 200 Hz, so every recorded time is a multiple of 5 ms


def age_test(j, d, k_max=11):
    """Command ages of a run on the 5 ms grid, and chi-square tests against two models: uniform over one 50 ms period, and
    the renewal model built from the measured gaps between Nav2's commands (mission_logic.age_pmf). Last bin: >= 50 ms."""
    from scipy.stats import chi2                                   # imported here so the other subcommands run without scipy
    nin, nout = d['nav_cmd'], d['cmd']
    win = lambda a: a[(a[:, 0] >= j['t_start']) & (a[:, 0] <= j['t_end'])]
    moving = win(nout)[np.abs(win(nout)[:, 1:]).max(1) > 0]
    age = ml.hold_age(nin[:, 0], moving[:, 0]); age = age[~np.isnan(age)]
    k = np.round(age / H).astype(int)                              # bins centred on the grid values, not edged on them
    gaps = np.diff(win(nin)[:, 0]); gaps = gaps[gaps < 0.2]        # Nav2's publishing gaps while it drives
    obs = np.bincount(np.minimum(k, k_max - 1), minlength=k_max)
    exp = len(k) * ml.age_pmf(gaps, H, k_max); m = exp >= 5       # chi-square needs about 5 expected per bin
    ku = np.bincount(k[k < 10], minlength=10); eu = ku.sum() / 10
    chi_u, chi_r = float(((ku - eu) ** 2 / eu).sum()), float(((obs - exp)[m] ** 2 / exp[m]).sum())
    return dict(n=len(k), n_u=int(ku.sum()), obs=obs, exp=exp, gap_ms=1000 * gaps.mean(), chi_u=chi_u, p_u=chi2.sf(chi_u, 9),
                chi_r=chi_r, p_r=chi2.sf(chi_r, int(m.sum()) - 1), dof_r=int(m.sum()) - 1, median=1000 * np.median(age),
                p95=1000 * np.percentile(age, 95), mean=1000 * age.mean(), pred_mean=1000 * (H * (np.round(gaps / H) ** 2).mean() / np.round(gaps / H).mean() - H) / 2)


def ages(names):
    """The command-age numbers of 'How the code works' for each run."""
    for n in names:
        j, d, _ = load(n); t = age_test(j, d)
        print(f"{n}: n {t['n']}, median {t['median']:.0f} ms, 95 % {t['p95']:.0f} ms, mean {t['mean']:.1f} ms (renewal prediction "
              f"{t['pred_mean']:.1f}), Nav2 gap mean {t['gap_ms']:.1f} ms; uniform chi2 {t['chi_u']:.1f} (9 dof) p {t['p_u']:.1e}; "
              f"renewal chi2 {t['chi_r']:.1f} ({t['dof_r']} dof) p {t['p_r']:.1e}")
        print('   observed', t['obs'].tolist(), ' renewal expected', np.round(t['exp']).astype(int).tolist())


def leg0(j, d, skip=8.0):
    """Leg 0 (A to waypoint 0 along the south wall) after the first `skip` s: the true track's lateral error to the plan Nav2
    was following at that moment, the yaw rate that reached CHAMP, and the chain's lag. The lag is the shift that best lines
    up the yaw rate reaching CHAMP with Nav2's; hold_age cannot see a delay_node.py hold, because a newer Nav2 command has
    always arrived by the time a delayed one leaves."""
    t0 = j['t_start'] + skip; t1 = j['arrivals'][0] if j['arrivals'] else j['t_end']
    gt = d['gt'][(d['gt'][:, 0] >= t0) & (d['gt'][:, 0] <= t1)][::10]          # 20 Hz is plenty for a 0.25 m/s walk
    plans = plans_of(d); tp = np.array([t for t, _ in plans])
    e = np.array([ml.cross_track(r[None, 1:3], plans[np.searchsorted(tp, r[0], side='right') - 1][1])[0] for r in gt])
    tg = np.arange(j['t_start'] + 2, j['t_end'] - 2, H)
    x, y = (ml.held_value(c[:, 0], c[:, 3], tg) for c in (d['nav_cmd'], d['cmd']))
    lags = np.arange(300)                                          # 0 to 1.5 s in 5 ms steps
    lag = H * lags[int(np.argmin([np.mean((x[:len(x) - k] - y[k:]) ** 2) for k in lags]))]
    tw = np.arange(t0, t1, 0.05); wz = ml.held_value(d['cmd'][:, 0], d['cmd'][:, 3], tw)
    F = np.abs(np.fft.rfft(wz - wz.mean())); f = np.fft.rfftfreq(len(wz), 0.05); m = (f > 0.1) & (f < 2.5)
    return dict(e=e, lag=lag, t=tw - j['t_start'], wz=wz, wz_rms=float(np.sqrt(np.mean(wz ** 2))), period=1 / f[m][np.argmax(F[m])],
                leg=(t1 - j['t_start']) if j['arrivals'] else None)


def delay(out, names):
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(15, 5), gridspec_kw=dict(width_ratios=[2.2, 1]))
    rows = []
    for i, (n, c) in enumerate(zip(names, plt.cm.viridis(np.linspace(0, 0.85, len(names))))):
        j, d, _ = load(n); r = leg0(j, d); rows.append(r)
        leg = f"leg 0 {r['leg']:.1f} s" if r['leg'] else 'leg 0 not done in 45 s'
        a1.plot(r['t'], r['wz'] + 0.8 * i, color=c, lw=1.2, label=f"{n}: lag {1000 * r['lag']:.0f} ms, {leg}")
        a1.axhline(0.8 * i, color=c, lw=0.5)
        print(f"{n}: chain lag {1000 * r['lag']:.0f} ms, lateral error to the followed plan RMS {100 * np.sqrt(np.mean(r['e'] ** 2)):.1f} cm, "
              f"max {100 * np.abs(r['e']).max():.1f} cm; yaw rate to CHAMP RMS {r['wz_rms']:.3f} rad/s, strongest period {r['period']:.1f} s; "
              f"{leg}; model pole at this lag: {ml.pursuit_pole(r['lag'], 1 / 1.5):.2f} 1/s")
    a1.set_xlabel('time into the patrol (simulated s)'); a1.set_ylabel('yaw rate sent to CHAMP (rad/s), runs offset by 0.8')
    a1.set_title('leg 0 along the south wall with a pure delay before the safety node: the weave slows and grows', fontsize=10)
    a1.legend(fontsize=7, loc='lower right')
    lag = 1000 * np.array([r['lag'] for r in rows])
    a2.plot(lag, [r['wz_rms'] for r in rows], 'o-', color=ODOM, label='yaw rate RMS (rad/s)')
    a2.plot(lag, [np.sqrt(np.mean(r['e'] ** 2)) * 10 for r in rows], 's--', color=PLAN, label='lateral error to the plan RMS (dm)')
    a2.axvline(780, color='black', ls=':', lw=1); a2.text(790, 0.02, 'model margin 0.78 s', fontsize=8, rotation=90)
    a2.set_xlabel('lag from Nav2 to CHAMP (ms)'); a2.set_ylim(bottom=0); a2.legend(fontsize=8, loc='upper left')
    a2.set_title('after the first 8 s of leg 0', fontsize=10)
    save(fig, out)


def table(names):
    print('| Run | Map | Result | Missed | Time (s) | Legs 0-3 (s) | Walked (m) | End error (m) | AMCL RMSE / max (m) | AMCL RMSE, no frame fix (m) '
          '| Replan after (s) | Robot clearance to box (m) | Odometry ATE / RPE 1 m (bag) | Command age median / 95 % (ms) |')
    print('|' + '---|' * 14)
    for n in names:
        j, _, g = load(n); b = j.get('box_run') or {}; c = j['cmd']
        print(f"| {n} | {j['map']} | {j['result']} | {j['missed_waypoints']} | {j['time_s']} | {', '.join(map(str, j['leg_times_s']))} | "
              f"{j['path_m']} | {j['final_error_m']} | {j['amcl_rmse_m']} / {j['amcl_max_m']} | {j['amcl_rmse_no_frame_fix_m']} | "
              f"{b.get('replan_after_s', '-')} | {b.get('robot_clear_m', '-')} | "
              f"{g.get('odom_ate_aligned_cm', '-')} cm / {g.get('odom_rpe_1m_pct', '-')} % | {c['age_ms_median']} / {c['age_ms_p95']} |")


def save(fig, out):
    fig.tight_layout(); (HERE / 'figures').mkdir(exist_ok=True)
    fig.savefig(HERE / 'figures' / out, dpi=110, bbox_inches='tight'); print('figures/' + out)


if __name__ == '__main__':
    cmd, *args = sys.argv[1:]
    {'patrol': lambda: patrol(args[0], args[1:]), 'chain': lambda: chain(*args), 'table': lambda: table(args), 'ages': lambda: ages(args),
     'delay': lambda: delay(args[0], args[1:])}[cmd]()
