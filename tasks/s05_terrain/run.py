#!/usr/bin/env python3
"""Stage 5 experiments: the Go2 on known terrain in MuJoCo, no support, stage 3 posture controller under a crawl gait.
Part A (5.01-5.04, 5.12, 5.13, 5.16): slopes, rough ground, friction, pushes (lib.py). Part B (5.05-5.11, 5.14, 5.15): steps,
obstacles, gaps, stairs (lib_step.py); 5.05-5.09 share one sweep of single-step trials, run once per process.
usage: python run.py <task-id>|all        e.g. python run.py 5.02
       python run.py <task-id>-video      re-run the task's demonstration with a camera (wrap in flock /tmp/go2_render.lock)
Writes results/<id>.json (measured values, thresholds from acceptance.json, pass/fail) and figures/; the -video runs write
media/ and results/<id>-video.json."""
import json
import os
import sys
import time

import numpy as np

import lib as G
from lib import DT, LEGS
import sim
import figstyle as fs
import matplotlib.pyplot as plt
import mujoco

HERE = G.HERE
ACC = json.loads((HERE / 'acceptance.json').read_text())
FIG, MEDIA, RES = HERE / 'figures', HERE / 'media', HERE / 'results'
deg = np.rad2deg
TASKS = {}


def task(tid):
    def wrap(f):
        TASKS[tid] = f
        return f
    return wrap


# ---- runner -----------------------------------------------------------------------------------------------------------------
def judge(tid, meas):
    checks, ok = {}, True
    for key, rule in ACC[tid]['checks'].items():
        v = meas.get(key)
        (op, x), = rule.items()
        p = v is not None and bool(v <= x if op == 'max' else v >= x if op == 'min' else v == x)
        checks[key] = dict(value=v, rule=f'{op} {x}', passed=p)
        ok &= p
    return checks, ok


def run(tid):
    t0 = time.time()
    meas, outputs = TASKS[tid]()
    out = dict(id=tid, command=f'python run.py {tid}', measured=meas, outputs=outputs)
    if tid in ACC:
        checks, ok = judge(tid, meas)
        out.update(title=ACC[tid]['title'], status='verified' if ok else 'failed', checks=checks)
    out.update(mujoco=mujoco.__version__, wall_s=round(time.time() - t0, 1), load_avg_1min=round(os.getloadavg()[0], 1))
    RES.mkdir(exist_ok=True)
    (RES / f'{tid}.json').write_text(json.dumps(out, indent=2, default=float) + '\n')
    fmt = lambda v: f'{v:.4g}' if isinstance(v, float) else str(v)  # noqa: E731
    print(f'{tid} {out.get("status", "done")} ' + ', '.join(f'{k}={fmt(v["value"])}' for k, v in out.get('checks', {}).items()), flush=True)


# =============================================================================================================================
# Part A: slopes, rough ground, friction, pushes (5.01-5.04, 5.12, 5.13, 5.16)
# =============================================================================================================================
GAIT = dict(L=0.12, T=(0.6, 0.2, 0.6, 0.2), margin=0.04, clearance=0.04)   # one crawl for every part A task
TROT = dict(v=0.2, Ts=0.25, clearance=0.05)                                 # the faster gait, flat and slopes only
PROGRESS_MIN = 0.9      # completed = the gait finished AND the base covered >= 90 % of the reference distance (acceptance.json changes)


def stance_slip(log):
    """Slip of each stance: |integral of the contact point's horizontal velocity| over every run of samples in which the
    foot's load weight is 1. The contact point velocity is that of the foot's material point at the contact (rolling of the
    sphere gives zero), from TerrainPosture.sample. Returns (n,) metres."""
    out = []
    for i in range(4):
        on = np.r_[0, (log['ref_w'][:, i] > 1 - 1e-9).astype(int), 0]
        e = np.flatnonzero(np.diff(on))
        out += [float(np.linalg.norm(log['vcp'][a:b, i, :2].sum(0) * DT)) for a, b in zip(e[::2], e[1::2]) if b - a > 10]
    return np.array(out)


def three_leg_margins(log, every=10):
    """Margin of the measured CoM projection inside the triangle of the measured contact points of the three loaded feet,
    every `every` samples in which exactly one foot is unloaded."""
    w = log['ref_w']
    k = np.flatnonzero((w < 1e-9).sum(1) == 1)[::every]
    out = []
    for j in k:
        cp = log['cp'][j][w[j] > 1e-9]
        out.append(G.support_margin(cp, log['com'][j]) if not np.isnan(cp).any() else -np.inf)
    return np.array(out)


def placement_errors(log, events):
    """|foot centre - foot target| (3D) of the legs just placed: at the end of each crawl 'load' phase, and at touchdown
    (end of the swing) of each trot pair."""
    out = []
    for leg, ph, a, b in events:
        if ph == 'load' or (ph == 'swing' and '-' in leg):
            j = min(np.searchsorted(log['t'], b - 1e-9), len(log['t']) - 1)
            out += [float(np.linalg.norm(log['feet'][j, i] - log['ref_P'][j, i])) for i in map(LEGS.index, leg.split('-'))]
    return np.array(out)


def walk_metrics(pose, log, events, outcome):
    p, t = log['p'], log['t']
    e = deg(log['rpy'][:, :2] - log['ref_rpy'][:, :2])
    sl, mg, pe = stance_slip(log), three_leg_margins(log), placement_errors(log, events)
    dist, ref_dist = float(p[-1, 0] - p[0, 0]), float(log['ref_p'][-1, 0] - log['ref_p'][0, 0])
    return dict(completed=outcome == 'done' and dist >= PROGRESS_MIN * ref_dist, outcome=outcome, distance_m=dist, ref_distance_m=ref_dist,
                progress_ratio=dist / ref_dist if ref_dist > 0 else None, duration_s=float(t[-1] - t[0]),
                speed_m_s=float((p[-1, 0] - p[0, 0]) / (t[-1] - t[0])),
                n_steps=sum(1 if ev[1] == 'load' else 2 for ev in events if ev[1] == 'load' or '-' in ev[0]),
                lateral_drift_m=float(p[-1, 1] - p[0, 1]), max_abs_roll_deg=float(np.abs(deg(log['rpy'][:, 0])).max()),
                max_abs_pitch_deg=float(np.abs(deg(log['rpy'][:, 1])).max()), max_roll_error_deg=float(np.abs(e[:, 0]).max()),
                max_pitch_error_deg=float(np.abs(e[:, 1]).max()), rms_roll_error_deg=float(np.sqrt(np.mean(e[:, 0] ** 2))),
                rms_pitch_error_deg=float(np.sqrt(np.mean(e[:, 1] ** 2))),
                max_stance_slip_m=float(sl.max()) if len(sl) else None, median_stance_slip_m=float(np.median(sl)) if len(sl) else None,
                min_three_leg_margin_m=float(mg.min()) if len(mg) else None,
                max_placement_error_m=float(pe.max()) if len(pe) else None,
                max_torque_fraction=float((np.abs(log['tau']) / pose.limit).max()), n_other_contacts_max=int(log['n_other'].max()),
                height_gain_m=float(p[-1, 2] - p[0, 2]))


def walk(scene, x_goal, rec=None, gait='crawl', **kw):
    """Spawn on `scene`, crawl (or trot) until the body reference passes x_goal. Returns (metrics, log, events, pose)."""
    try:
        m, d, pose, terrain = G.spawn(scene, rec=rec, cls=G.TrotPosture if gait == 'trot' else None)
    except G.Rejected as e:
        return dict(completed=False, outcome=f'rejected at spawn: {e.reason}'), None, [], None
    n0 = len(pose._log)
    if gait == 'trot':
        events, outcome = G.trot(pose, x_goal, **{**TROT, **kw})
    else:
        events, outcome = G.crawl(pose, x_goal, **{**GAIT, **kw})
    log = pose.log(n0)
    return walk_metrics(pose, log, events, outcome), log, events, pose


def slim(r):
    return {k: v for k, v in r.items() if not isinstance(v, (list, dict))}


def sweep(kind, angles, x_goal, gait='crawl'):
    """Walk the slope `kind` ('up', 'down', 'side') at increasing angles, stopping after the first failure."""
    rows, logs = [], {}
    for a in angles:
        scene = G.side_scene(a) if kind == 'side' else G.ramp_scene(a, down=kind == 'down')
        r, log, ev, _ = walk(scene, x_goal, gait=gait)
        rows.append(dict(angle_deg=a, **slim(r)))
        logs[a] = log
        print(f'  {gait} {kind} {a} deg: {r["outcome"]}', flush=True)
        if not r['completed']:
            break
    return rows, logs


def design(rows, angle, prefix=''):
    r = next((x for x in rows if x['angle_deg'] == angle), dict(completed=False))
    return {prefix + k: v for k, v in r.items()}


def max_ok(rows):
    ok = [r['angle_deg'] for r in rows if r['completed']]
    return max(ok) if ok else None


def attitude_figure(name, title, log, ref_key='pitch', extra=None, feet_legend='upper left'):
    t = log['t'] - log['t'][0]
    j = 1 if ref_key == 'pitch' else 0
    fig, ax = plt.subplots(3, 1, figsize=(6.4, 5.6), sharex=True)
    ax[0].plot(t, deg(log['ref_rpy'][:, j]), color=fs.C['plan'], label=f'{ref_key} reference')
    ax[0].plot(t, deg(log['rpy'][:, j]), color=fs.C['gt'], label=f'{ref_key} measured')
    ax[0].set_ylabel(f'{ref_key} [deg]'); ax[0].legend(loc='best'); ax[0].set_title(title)
    k = 1 - j
    ax[1].plot(t, deg(log['rpy'][:, j] - log['ref_rpy'][:, j]), color=fs.C['est'], label=f'{ref_key} error')
    ax[1].plot(t, deg(log['rpy'][:, k] - log['ref_rpy'][:, k]), color=fs.C['est2'], label=f'{"roll" if k == 0 else "pitch"} error')
    ax[1].set_ylabel('error [deg]'); ax[1].legend(loc='best', ncol=2)
    for i, l in enumerate(LEGS):
        ax[2].plot(t, log['feet'][:, i, 2], color=fs.LEGS[l], lw=1.0, label=l)
    ax[2].set_ylabel('foot centre z [m]'); ax[2].set_xlabel('time [s]'); ax[2].legend(loc=feet_legend, ncol=4)
    fs.save(fig, FIG / name)
    return f'figures/{name}.png'


def sweep_figure(name, title, rows, keys):
    a = [r['angle_deg'] for r in rows]
    col = [fs.C['good'] if r['completed'] else fs.C['bad'] for r in rows]
    fig, ax = plt.subplots(1, len(keys), figsize=(6.4, 2.8))
    for axi, (k, lab, scale) in zip(np.atleast_1d(ax), keys):
        v = [scale * r[k] if r.get(k) is not None else np.nan for r in rows]
        axi.bar([str(x) for x in a], v, color=col)
        axi.set_xlabel('slope [deg]'); axi.set_ylabel(lab)
    np.atleast_1d(ax)[0].set_title(title)
    fs.save(fig, FIG / name)
    return f'figures/{name}.png'


# ---- 5.01 -------------------------------------------------------------------------------------------------------------------
def top_view(name, title, log, events, pose, cycle=2):
    """Top view of the crawl: foot contact points, the CoM path, and, for one gait cycle, the support triangle and the CoM at
    the middle of each swing."""
    fig, ax = plt.subplots(figsize=(6.4, 3.0))
    for i, l in enumerate(LEGS):
        c = log['cp'][::25, i]
        ax.plot(c[:, 0], c[:, 1], '.', color=fs.LEGS[l], ms=2.5, label=f'{l} contact')
    ax.plot(log['com'][::10, 0], log['com'][::10, 1], color=fs.C['gt'], lw=1.0, label='CoM projection')
    swings = [e for e in events if e[1] == 'swing'][4 * cycle:4 * cycle + 4]
    for leg, ph, a, b in swings:
        j = np.searchsorted(log['t'], (a + b) / 2)
        cp = log['cp'][j][np.array(LEGS) != leg][:, :2]
        if not np.isnan(cp).any():
            ax.fill(cp[:, 0], cp[:, 1], color=fs.LEGS[leg], alpha=0.12, lw=0)
            ax.plot(*np.vstack([cp, cp[:1]]).T, color=fs.LEGS[leg], lw=0.8)
        ax.plot(*log['com'][j, :2], 'o', color=fs.LEGS[leg], ms=5, mec='k', mew=0.5, label=f'CoM at mid-swing of {leg}')
    ax.set_aspect('equal'); ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_title(title)
    ax.legend(loc='upper left', bbox_to_anchor=(1.0, 1.0), fontsize=7.5)
    fs.save(fig, FIG / name)
    return f'figures/{name}.png'


@task('5.01')
def t501():
    T501 = (0.9, 0.15, 0.45, 0.15)       # shift 0.9 s (peak acceleration 0.44 of the 0.6 s shift), the other phases shortened to keep the cycle time
    flat, lf, ef, pf = walk(G.flat_scene(), 0.9, T=T501)
    inc, li, ei, pi = walk(G.ramp_scene(5), 0.9, T=T501)
    tflat, ltf, *_ = walk(G.flat_scene(), 0.9, gait='trot')
    tinc, lti, *_ = walk(G.ramp_scene(5), 0.9, gait='trot')
    slow, *_ = walk(G.ramp_scene(5), 0.9, T=(1.2,) + GAIT['T'][1:])      # failure analysis: the CoM shift twice as slow
    base, *_ = walk(G.ramp_scene(5), 0.9)                                # the shared default crawl (shift 0.6 s), for comparison
    bflat, *_ = walk(G.flat_scene(), 0.9)
    figs = [top_view('5-01_top_view', '5.01 crawl on the flat: support triangles of the third cycle', lf, ef, pf),
            attitude_figure('5-01_incline', '5.01 crawl from the flat onto a 5 deg incline', li),
            attitude_figure('5-01_trot_incline', '5.01 trot (0.2 m/s) from the flat onto a 5 deg incline', lti)]
    meas = {**{f'flat_{k}': v for k, v in slim(flat).items()}, **slim(inc),
            **{f'trot_flat_{k}': v for k, v in slim(tflat).items()}, **{f'trot_{k}': v for k, v in slim(tinc).items()}}
    meas.update({f'slow_shift_{k}': slow[k] for k in ('completed', 'max_stance_slip_m', 'median_stance_slip_m', 'speed_m_s')})
    meas.update({f'default_gait_{k}': base[k] for k in ('completed', 'max_stance_slip_m', 'median_stance_slip_m', 'speed_m_s')})
    meas.update({f'default_gait_flat_{k}': bflat[k] for k in ('max_stance_slip_m', 'speed_m_s')})
    meas['crawl_T_s'] = list(T501)
    meas['speed_ratio_to_flat'] = inc['speed_m_s'] / flat['speed_m_s']
    meas['nominal_speed_m_s'] = GAIT['L'] / (4 * sum(T501))
    meas['trot_nominal_speed_m_s'] = TROT['v']
    return meas, figs


# ---- 5.02, 5.03 -------------------------------------------------------------------------------------------------------------
GAIT_502 = json.loads((HERE / 'params' / '5.02_gait.json').read_text())   # crawl timings and CoM margin for 5.02 (see README 5.02)


def sweep_502(kind, angles, x_goal):
    """sweep() with the 5.02 crawl: a faster unload, swing and load and a 30 mm CoM margin, so a foot spends less time under its
    tangential load f sin(theta)."""
    rows, logs = [], {}
    for a in angles:
        r, log, ev, _ = walk(G.ramp_scene(a), x_goal, **{**GAIT_502, 'T': tuple(GAIT_502['T'])})
        rows.append(dict(angle_deg=a, **slim(r)))
        logs[a] = log
        print(f'  crawl {kind} {a} deg: {r["outcome"]}', flush=True)
        if not r['completed']:
            break
    return rows, logs


@task('5.02')
def t502():
    rows, logs = sweep_502('up', [10, 15, 20, 25, 30, 35, 40], 0.9)
    trows, tlogs = sweep('up', [10, 15, 20, 25, 30, 35, 40], 0.9, gait='trot')
    figs = []
    if logs.get(20) is not None:
        figs.append(attitude_figure('5-02_uphill_20deg', '5.02 uphill, 20 deg ramp: body pitch follows the foot plane', logs[20]))
    figs.append(sweep_figure('5-02_sweep', '5.02 uphill sweep (green done, red failed)', rows,
                             [('rms_pitch_error_deg', 'RMS pitch error [deg]', 1), ('max_stance_slip_m', 'max stance slip [mm]', 1e3),
                              ('max_torque_fraction', 'peak torque / limit', 1)]))
    return dict(design_angle_deg=20, max_completed_deg=max_ok(rows), **design(rows, 20), trot_max_completed_deg=max_ok(trows),
                **design(trows, 20, 'trot_'), sweep=rows, trot_sweep=trows), figs


@task('5.03')
def t503():
    import fix_5_03 as FX3   # crawl that re-reads the stance before every leg, slower shift, no CoM bias (README 5.03)
    gait = {k: tuple(v) if isinstance(v, list) else v for k, v in FX3.PARAMS.items()}
    rows, logs = [], {}
    with FX3.reanchored():
        for a in [10, 15, 20, 25, 30, 35, 40]:
            r, log, ev, _ = walk(G.ramp_scene(a, down=True), 0.9, **gait)
            rows.append(dict(angle_deg=a, **slim(r)))
            logs[a] = log
            print(f'  crawl down {a} deg: {r["outcome"]}', flush=True)
            if not r['completed']:
                break
    trows, tlogs = sweep('down', [10, 15, 20, 25, 30, 35, 40], 0.9, gait='trot')
    figs = []
    if logs.get(20) is not None:
        figs.append(attitude_figure('5-03_downhill_20deg', '5.03 downhill, 20 deg ramp', logs[20],
                                    feet_legend='lower left'))   # downhill: the feet start high, the lower left stays empty
    figs.append(sweep_figure('5-03_sweep', '5.03 downhill sweep (green done, red failed)', rows,
                             [('rms_pitch_error_deg', 'RMS pitch error [deg]', 1), ('max_stance_slip_m', 'max stance slip [mm]', 1e3),
                              ('max_torque_fraction', 'peak torque / limit', 1)]))
    return dict(design_angle_deg=20, max_completed_deg=max_ok(rows), **design(rows, 20), trot_max_completed_deg=max_ok(trows),
                **design(trows, 20, 'trot_'), sweep=rows, trot_sweep=trows), figs


# ---- 5.04 -------------------------------------------------------------------------------------------------------------------
SIDE_T = (1.2, 0.2, 0.4, 0.2)   # shift, unload, swing, load [s] of the 5.04 crawl (GAIT has 0.6, 0.2, 0.6, 0.2)


@task('5.04')
def t504():
    rows, logs = [], {}                  # crawl with a 1.2 s shift and a 0.4 s swing (SIDE_T): slip is mostly elastic, see README
    for a in [5, 10, 15, 20, 25, 30]:
        r, log, _, _ = walk(G.side_scene(a), 0.6, T=SIDE_T)
        rows.append(dict(angle_deg=a, **slim(r))); logs[a] = log
        print(f'  crawl side {a} deg: {r["outcome"]}', flush=True)
        if not r['completed']:
            break
    trows, tlogs = sweep('side', [5, 10, 15, 20, 25, 30], 0.6, gait='trot')
    for rs, lg in ((rows, logs), (trows, tlogs)):
        for r in rs:
            log = lg.get(r['angle_deg'])
            if log is not None:   # lateral move of the body reference: the planned CoM shifts towards each stance triangle
                r['ref_lateral_drift_m'] = float(log['ref_p'][-1, 1] - log['ref_p'][0, 1])
            # Drift only for completed walks: a walk cut off mid CoM shift measures the planned shift, not downhill drift.
            if r.get('completed') and r.get('distance_m'):
                r['drift_per_m'] = abs(r['lateral_drift_m']) / r['distance_m']
    figs = []
    if logs.get(15) is not None:
        figs.append(attitude_figure('5-04_side_15deg', '5.04 lateral slope 15 deg: trunk held level in roll', logs[15], ref_key='roll'))
    figs.append(sweep_figure('5-04_sweep', '5.04 lateral slope sweep (green done, red failed)', rows,
                             [('max_roll_error_deg', 'max roll error [deg]', 1), ('drift_per_m', 'downhill drift [mm/m]', 1e3),
                              ('max_torque_fraction', 'peak torque / limit', 1)]))
    return dict(design_angle_deg=15, max_completed_deg=max_ok(rows), **design(rows, 15), trot_max_completed_deg=max_ok(trows),
                **design(trows, 15, 'trot_'), sweep=rows, trot_sweep=trows), figs


# ---- 5.12 -------------------------------------------------------------------------------------------------------------------
ROUGH = dict(h=(0.02, 0.04, 0.06), seeds=range(5), x_goal=1.3)
import fix_5_12 as FX  # noqa: E402  (crawl with flat-footprint footholds, used by 5.12 only)


def _rough_trial(h, s):
    scene, H = G.rough_scene(s, h)
    r, *_ = FX.walk(scene, ROUGH['x_goal'], GAIT, walk_metrics)   # flat-footprint footholds (fix_5_12.py)
    return dict(h_max_m=h, seed=s, box_min_m=float(H.min()), box_max_m=float(H.max()), **slim(r))


@task('5.12')
def t512():
    import multiprocessing as mp
    with mp.get_context('fork').Pool(len(ROUGH['h']) * len(ROUGH['seeds'])) as pool:   # the 15 walks are independent
        rows = pool.starmap(_rough_trial, [(h, s) for h in ROUGH['h'] for s in ROUGH['seeds']])
    for r in rows:
        print(f'  rough {r["h_max_m"]} m seed {r["seed"]}: {r["outcome"]}', flush=True)
    rate = {h: float(np.mean([r['completed'] for r in rows if r['h_max_m'] == h])) for h in ROUGH['h']}
    done = [r for r in rows if r['completed']]
    fig, ax = plt.subplots(1, 3, figsize=(6.4, 2.8))
    hs = [f'{1e3 * h:.0f}' for h in ROUGH['h']]
    ax[0].bar(hs, [rate[h] for h in ROUGH['h']], color=fs.C['est']); ax[0].set_ylim(0, 1.05)
    ax[0].set_xlabel('box height max [mm]'); ax[0].set_ylabel(f'completion rate (N = {len(ROUGH["seeds"])})')
    ax[0].set_title('5.12 rough patch')
    for axi, k, lab in ((ax[1], 'max_roll_error_deg', 'max roll error [deg]'), (ax[2], 'max_pitch_error_deg', 'max pitch error [deg]')):
        for r in rows:
            axi.plot(f'{1e3 * r["h_max_m"]:.0f}', r[k], 'o', color=fs.C['good'] if r['completed'] else fs.C['bad'], ms=4)
        axi.set_xlabel('box height max [mm]'); axi.set_ylabel(lab)
    fs.save(fig, FIG / '5-12_rough')
    meas = {f'completion_rate_{1e3 * h:.0f}mm': rate[h] for h in ROUGH['h']}
    meas.update(n_trials_per_height=len(ROUGH['seeds']),
                max_roll_error_deg_completed=max((r['max_roll_error_deg'] for r in done), default=None),
                max_pitch_error_deg_completed=max((r['max_pitch_error_deg'] for r in done), default=None),
                max_stance_slip_m_completed=max((r['max_stance_slip_m'] for r in done), default=None),
                trials=rows)
    return meas, ['figures/5-12_rough.png']


# ---- 5.13 -------------------------------------------------------------------------------------------------------------------
import fix_5_13 as F513  # noqa: E402  (shift time sized to the friction, rubber rolling resistance; 5.13 only)
FRICTION = dict(slope_deg=10, mu=(0.6, 0.4, 0.3, 0.25, 0.2, 0.15), flat_mu=(0.1, 0.05))


@task('5.13')
def t513():
    rows = []
    for mu in FRICTION['mu']:
        r, *_ = F513.walk(G.ramp_scene(FRICTION['slope_deg'], mu=mu), 0.9, mu, FRICTION['slope_deg'])   # fix_5_13.py
        rows.append(dict(surface=f'{FRICTION["slope_deg"]} deg', mu=mu, shift_s=F513.shift_time(mu, FRICTION['slope_deg']), **slim(r)))
        print(f'  10 deg mu {mu}: {r["outcome"]} slip {r.get("max_stance_slip_m")}', flush=True)
    for mu in FRICTION['flat_mu']:
        r, *_ = F513.walk(G.flat_scene(mu), 0.6, mu)
        rows.append(dict(surface='flat', mu=mu, shift_s=F513.shift_time(mu), **slim(r)))
        print(f'  flat mu {mu}: {r["outcome"]} slip {r.get("max_stance_slip_m")}', flush=True)
    slope = [r for r in rows if r['surface'] != 'flat']
    fig, ax = plt.subplots(1, 2, figsize=(6.4, 2.9))
    for r in slope:
        c = fs.C['good'] if r['completed'] else fs.C['bad']
        ax[0].plot(r['mu'], 1e3 * (r['max_stance_slip_m'] or np.nan), 'o', color=c)
        ax[0].plot(r['mu'], 1e3 * (r['median_stance_slip_m'] or np.nan), 's', color=c, mfc='none')
        ax[1].plot(r['mu'], 1e3 * r['speed_m_s'] if r.get('speed_m_s') else np.nan, 'o', color=c)
    for a in ax:
        a.axvline(np.tan(np.deg2rad(FRICTION['slope_deg'])), color=fs.C['plan'], ls='--', lw=0.9, label=r'$\tan 10^\circ$')
        a.set_xlabel(r'friction coefficient $\mu$'); a.set_yscale('log')
    ax[0].set_ylabel('stance slip [mm] (o max, □ median)'); ax[0].legend(loc='upper right'); ax[0].set_title('5.13 10 deg uphill')
    ax[1].set_ylabel('forward speed [mm/s]'); ax[1].set_yscale('linear')
    fs.save(fig, FIG / '5-13_friction')
    get = lambda surf, mu, k: next((r.get(k) for r in rows if r['surface'] == surf and r['mu'] == mu), None)  # noqa: E731
    ok = [r['mu'] for r in slope if r['completed'] and (r['max_stance_slip_m'] or 1) <= ACC['5.13']['slip_limit_m']]
    return dict(slope_deg=FRICTION['slope_deg'], coulomb_mu_min=float(np.tan(np.deg2rad(FRICTION['slope_deg']))),
                completed_mu03=get('10 deg', 0.3, 'completed'), max_stance_slip_m_mu03=get('10 deg', 0.3, 'max_stance_slip_m'),
                completed_flat_mu01=get('flat', 0.1, 'completed'), max_stance_slip_m_flat_mu01=get('flat', 0.1, 'max_stance_slip_m'),
                lowest_mu_no_slip=min(ok) if ok else None, runs=rows), ['figures/5-13_friction.png']


# ---- 5.16 -------------------------------------------------------------------------------------------------------------------
PUSH = dict(dur=0.1, impulses=(2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 24, 28, 32), directions={'lateral': (0, 1, 0), 'forward': (1, 0, 0)},
            t_after=3.0)


def push_trial(J, direction, rec=None):
    """Stand on the flat, hold 0.5 s, push the trunk with a horizontal force J / dur for dur seconds, hold t_after seconds."""
    m, d, pose, _ = G.spawn(G.flat_scene(), rec=rec)
    pose.hold(0.5)
    n0, rpy0, p0 = len(pose._log), pose.log()['rpy'][-1].copy(), sim.base_pose(d)[0]
    push = G.Push(m, d.time, J / PUSH['dur'] * np.asarray(direction, float), PUSH['dur'], rec)
    pose.rec = push
    fell = None
    try:
        pose.hold(PUSH['dur'] + 0.4); G.check_upright(pose, 45.0)
        pose.hold(PUSH['t_after'] - 0.4); G.check_upright(pose, 45.0)
    except G.Fell as e:
        fell = str(e)
    pose.rec = rec
    log = pose.log(n0)
    end = log['t'] > log['t'][-1] - 0.3
    v = np.linalg.norm(np.diff(log['p'][end], axis=0), axis=1).max() / DT
    att = float(np.abs(deg(log['rpy'][end].mean(0)[:2] - rpy0[:2])).max())
    feet = int((log['F'][end][:, :, 2].mean(0) > 1).sum())
    sl = np.linalg.norm(log['vcp'][:, :, :2].sum(0) * DT, axis=1)
    ok = bool(fell is None and feet == 4 and int(log['n_other'].max()) == 0 and att <= 1.0 and v <= 0.01)
    return dict(impulse_Ns=J, impulse_applied_Ns=push.impulse, direction=direction, recovered=ok, fell=fell, feet_in_contact_end=feet,
                n_other_contacts_max=int(log['n_other'].max()), attitude_error_end_deg=att, base_speed_end_m_s=float(v),
                peak_roll_deg=float(np.abs(deg(log['rpy'][:, 0] - rpy0[0])).max()), peak_pitch_deg=float(np.abs(deg(log['rpy'][:, 1] - rpy0[1])).max()),
                base_displacement_m=float(np.linalg.norm(log['p'][-1, :2] - p0[:2])), max_foot_slip_m=float(sl.max()),
                min_foot_fz_N=float(log['F'][:, :, 2].min())), log, pose


def tipping_impulse():
    """Rigid-body bound: the smallest impulse whose kinetic energy lifts the CoM over the support edge,
    J = m sqrt(2 g (sqrt(H^2 + w^2) - H)), H the CoM height above the contacts, w its horizontal distance to the edge
    (left feet for a +y push, front feet for a +x push). Read from the standing robot before any push."""
    m, d, pose, _ = G.spawn(G.flat_scene())
    s = pose.sample()
    cp, com = s['cp'], s['com']
    H = com[2] - cp[:, 2].mean()
    w = dict(lateral=cp[[0, 2], 1].mean() - com[1], forward=cp[[0, 1], 0].mean() - com[0])
    J = {k: float(pose.M * np.sqrt(2 * 9.81 * (np.hypot(H, v) - H))) for k, v in w.items()}
    return dict(mass_kg=pose.M, com_height_m=float(H), edge_distance_m={k: float(v) for k, v in w.items()}, tipping_impulse_Ns=J)


@task('5.16')
def t516():
    tip = tipping_impulse()
    rows = {}
    for name, u in PUSH['directions'].items():
        rows[name] = []
        for J in PUSH['impulses']:
            r, *_ = push_trial(J, u)
            rows[name].append(r)
            print(f'  {name} {J} N s: recovered={r["recovered"]} {r["fell"] or ""}', flush=True)
            if not r['recovered'] and len(rows[name]) > 1 and not rows[name][-2]['recovered']:
                break                                      # two failures in a row: larger pushes are not tried
    best = {k: max([r['impulse_Ns'] for r in v if r['recovered']], default=0) for k, v in rows.items()}
    first_fail = {k: min([r['impulse_Ns'] for r in v if not r['recovered']], default=None) for k, v in rows.items()}
    fig, ax = plt.subplots(1, 2, figsize=(6.4, 2.9))
    for (name, rs), axi in zip(rows.items(), ax):
        J = [r['impulse_Ns'] for r in rs]
        col = [fs.C['good'] if r['recovered'] else fs.C['bad'] for r in rs]
        key = 'peak_roll_deg' if name == 'lateral' else 'peak_pitch_deg'
        axi.scatter(J, [r[key] for r in rs], c=col, s=16)
        axi.set_xlabel('impulse [N s]'); axi.set_ylabel(f'peak {key.split("_")[1]} change [deg]'); axi.set_title(f'5.16 {name} push, 0.1 s')
        axi.axvline(tip['tipping_impulse_Ns'][name], color=fs.C['plan'], ls='--', lw=0.9, label='rigid tipping bound')
        axi.set_yscale('log'); axi.legend(loc='upper left')
    fs.save(fig, FIG / '5-16_push')
    return dict(push_duration_s=PUSH['dur'], **tip, max_recovered_lateral_Ns=best['lateral'], max_recovered_forward_Ns=best['forward'],
                first_failed_lateral_Ns=first_fail['lateral'], first_failed_forward_Ns=first_fail['forward'],
                trials=rows), ['figures/5-16_push.png']


@task('5.13-creep')
def creep():
    """Diagnostic for the stance slip seen in 5.01 to 5.04 and 5.13: contact point speed against tangential foot force, all
    stance samples (load weight 1, Fz > 5 N) of a crawl from the flat up a 10 deg ramp to x = 0.6 m, mu 0.8."""
    r, log, ev, pose = walk(G.ramp_scene(10), 0.6)
    st = (log['ref_w'] > 1 - 1e-9) & (log['F'][:, :, 2] > 5)
    Ft, Fn = np.linalg.norm(log['F'][:, :, :2], axis=2)[st], log['F'][:, :, 2][st]
    v = np.linalg.norm(log['vcp'][:, :, :2], axis=2)[st]
    edges = np.array([0, 1, 2, 4, 8, 16, 32])
    bins = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        w = (Ft >= lo) & (Ft < hi)
        if w.sum() > 20:
            bins.append(dict(ft_lo_N=float(lo), ft_hi_N=float(hi), n=int(w.sum()), median_speed_m_s=float(np.median(v[w])),
                             p90_speed_m_s=float(np.percentile(v[w], 90)), median_ft_over_fn=float(np.median(Ft[w] / Fn[w]))))
    fig, ax = plt.subplots(figsize=(6.4, 3.0))
    mid = [np.sqrt(max(b['ft_lo_N'], 0.5) * b['ft_hi_N']) for b in bins]
    ax.plot(mid, [1e3 * b['median_speed_m_s'] for b in bins], 'o-', color=fs.C['est'], label='median')
    ax.plot(mid, [1e3 * b['p90_speed_m_s'] for b in bins], 's--', color=fs.C['est2'], label='90th percentile')
    ax.set_xscale('log'); ax.set_yscale('log'); ax.set_xlabel('tangential foot force $|F_t|$ [N]'); ax.set_ylabel('contact point speed [mm/s]')
    ax.set_title(f'5.13 stance feet, 10 deg crawl (median $|F_t|/F_n$ = {np.median(Ft / Fn):.3f}, $\\mu$ = 0.8)')
    ax.legend(loc='upper left')
    fs.save(fig, FIG / '5-13_creep')
    by_phase = {}                                         # slip of the loaded feet accumulated in each crawl phase
    for leg, ph, a, b in ev:
        w = (log['t'] > a) & (log['t'] <= b)
        for i in range(4):
            if LEGS[i] != leg and (log['ref_w'][w, i] > 1 - 1e-9).all():
                by_phase.setdefault(ph, []).append(float(np.linalg.norm(log['vcp'][w, i, :2].sum(0) * DT)))
    return dict(slip_per_phase_mean_m={k: float(np.mean(v)) for k, v in by_phase.items()},
                phase_duration_s=dict(zip(('shift', 'unload', 'swing', 'load'), GAIT['T'])), n_samples=int(st.sum()), corr_ft_speed=float(np.corrcoef(Ft, v)[0, 1]), median_ft_over_fn=float(np.median(Ft / Fn)),
                p99_ft_over_fn=float(np.percentile(Ft / Fn, 99)), bins=bins, walk=slim(r)), ['figures/5-13_creep.png']


@task('5.12-falls')
def falls():
    """Diagnostic: rerun the 60 mm trials that fell, recording which robot bodies touched the terrain first."""
    res = json.loads((RES / '5.12.json').read_text())['measured']['trials']
    out = []
    for t in res:
        if not t['completed']:
            scene, _ = G.rough_scene(t['seed'], t['h_max_m'])
            r, log, ev, pose = FX.walk(scene, ROUGH['x_goal'], GAIT, walk_metrics)   # the walk of 5.12 (flat-footprint footholds)
            out.append(dict(h_max_m=t['h_max_m'], seed=t['seed'], outcome=r['outcome'], n_steps=r.get('n_steps'),
                            same_as_5_12=r.get('n_steps') == t['n_steps']))
            print(f'  {t["h_max_m"]} m seed {t["seed"]}: {r["outcome"]}', flush=True)
    return dict(trials=out), []


# ---- videos (one at a time: flock /tmp/go2_render.lock) ------------------------------------------------------------------------
SPAWN_S = 4.0                                              # rest 2 s + stand up 2 s, not recorded


@task('5.02-video')
def v502():
    """20 deg uphill: the crawl at 4x speed, then the trot at real time, in one file."""
    scene = G.ramp_scene(20)
    rec = G.Lapse(G.model_for(scene), MEDIA / '5-02_uphill_20deg.mp4', speed=4.0, t_skip=SPAWN_S, distance=1.7, azimuth=100, elevation=-12)
    r, log, ev, pose = walk(scene, 0.9, rec=rec, **{**GAIT_502, 'T': tuple(GAIT_502['T'])})
    rec.still(pose.d, MEDIA / '5-02_uphill_20deg.png')
    rec.segment(SPAWN_S); rec.speed = 1.0
    rt, *_ = walk(scene, 0.9, rec=rec, gait='trot')
    meas, out = G.finish(rec, None, None, HERE, dict(crawl=dict(speed=4.0, **slim(r)), trot=dict(speed=1.0, **slim(rt))))
    return meas, out + ['media/5-02_uphill_20deg.png']


@task('5.12-video')
def v512():
    scene, _ = G.rough_scene(0, 0.04)
    rec = G.Lapse(G.model_for(scene), MEDIA / '5-12_rough_40mm.mp4', speed=4.0, t_skip=SPAWN_S, distance=1.5, azimuth=120, elevation=-22)
    r, log, ev, pose = FX.walk(scene, ROUGH['x_goal'], GAIT, walk_metrics, rec=rec)
    return G.finish(rec, pose.d, MEDIA / '5-12_rough_40mm.png', HERE, dict(speed=4.0, h_max_m=0.04, seed=0, **slim(r)))


@task('5.16-video')
def v516():
    """Two lateral pushes in one video, real time: the largest recovered impulse from results/5.16.json, then the first
    failed one."""
    res = json.loads((RES / '5.16.json').read_text())['measured']
    rec = G.Lapse(G.model_for(G.flat_scene()), MEDIA / '5-16_push_lateral.mp4', t_skip=SPAWN_S, distance=1.6, azimuth=180,
                  elevation=-12, contacts=True)
    meas = {}
    for J, tag in ((res['max_recovered_lateral_Ns'], 'recovered'), (res['first_failed_lateral_Ns'], 'failed')):
        if J:
            rec.segment(SPAWN_S)
            r, log, pose = push_trial(J, PUSH['directions']['lateral'], rec=rec)
            meas[tag] = {k: v for k, v in r.items() if k != 'direction'}
            d_last = pose.d
            if tag == 'recovered':
                rec.still(d_last, MEDIA / '5-16_push_lateral.png')
    return G.finish(rec, None, None, HERE, meas)[0], ['media/5-16_push_lateral.mp4', 'media/5-16_push_lateral.png']


# =============================================================================================================================
# Part B: steps, obstacles, gaps, stairs (5.05-5.11, 5.14, 5.15)
# =============================================================================================================================
import lib_step as S  # noqa: E402
from functools import lru_cache  # noqa: E402
from multiprocessing import Pool  # noqa: E402

STEP = dict(x_edge=(0.45, 0.47, 0.49, 0.51, 0.53), length=0.70, dh=0.02, h_stop=0.25, rate_min=0.8)
PH = ('approach', 'FL', 'FR', 'transfer', 'RL', 'RR', 'settle', 'end')
WORKERS = 5             # trials of one height run in parallel, one process each
SUB = 5                 # keep every 5th sample (10 ms) of a trial for the figures


def front_share(F):
    """Fraction of the vertical foot force on the two front feet, averaged over the samples of F (N, 4, 3)."""
    fz = F[:, :, 2].mean(0)
    return float(fz[S.FRONT].sum() / fz.sum())


def phase_stats(lg, limit):
    """Attitude, torque (against the actuator limits), contact and slip statistics of one log segment (None if empty)."""
    if lg is None:
        return None
    e = deg(lg['rpy'][:, :2] - lg['ref_rpy'][:, :2])
    sl = stance_slip(lg)
    return dict(max_roll_error_deg=float(np.abs(e[:, 0]).max()), max_pitch_error_deg=float(np.abs(e[:, 1]).max()),
                max_abs_roll_deg=float(np.abs(deg(lg['rpy'][:, 0])).max()), max_abs_pitch_deg=float(np.abs(deg(lg['rpy'][:, 1])).max()),
                max_torque_fraction=float((np.abs(lg['tau']) / limit).max()),
                n_other_contacts_max=int(lg['n_other'].max()), n_other_contact_samples=int((lg['n_other'] > 0).sum()),
                max_stance_slip_m=float(sl.max()) if len(sl) else 0.0)


def on_level(foot, contact, z, z0, x_lo, x_hi):
    """Measured foot centre on the level at height z: in contact, centre height z + z0 (the standing centre height) within
    5 mm, and the whole sphere between x_lo and x_hi."""
    return bool(contact and abs(foot[2] - z - z0) < 0.005 and x_lo + G.R_FOOT < foot[0] < x_hi - G.R_FOOT)


def records_summary(recs):
    """Worst values over a list of S.step_records entries (with 'edge_distance_m' added)."""
    fin = [r['edge_clearance_m'] for r in recs if np.isfinite(r['edge_clearance_m'])]
    return dict(n_placements=len(recs), min_edge_clearance_m=min(fin) if fin else None,
                min_landing_edge_distance_m=min((r['edge_distance_m'] for r in recs), default=None),
                max_placement_error_m=max((r['placement_error_m'] for r in recs), default=None),
                max_placement_error_body_m=max((r['placement_error_body_m'] for r in recs), default=None),
                all_placed_in_contact=all(r['contact'] for r in recs))


def light(log, tr, x0=-0.4, x1=1.9):
    """Every SUB-th sample of the quantities the figures plot, plus the terrain profile along y = 0."""
    xs = np.arange(x0, x1, 0.002)
    return dict(t=log['t'][::SUB], feet=log['feet'][::SUB], com=log['com'][::SUB], Fz=log['F'][::SUB, :, 2], p=log['p'][::SUB],
                profile=(xs, np.array([tr.z(x, 0.0) for x in xs])))


def step_trial(h, x_e, rec=None, down=True):
    """One trial: spawn on the flat facing a platform of height h whose edge is at x_e, cross_edge up (forward, front feet
    first), then, if that succeeded and down is set, cross_edge back down the same edge walking backward (rear feet first).
    Returns (summary dict, light arrays)."""
    x_d = x_e + STEP['length']
    scene = S.step_scene(h, x_e, STEP['length'])
    m, d, pose, _ = G.spawn(scene, rec=rec)
    tr = S.prepare(pose, m)
    n0 = len(pose._log)
    feet0 = sim.foot_positions(m, d)
    z0 = float(feet0[:, 2].mean())
    share_stand = front_share(pose._log[-1]['F'][-100:])
    ev, marks = [], {}
    up = S.run_safely(S.cross_edge, pose, x_e, ev, marks, 'up')
    dn = S.run_safely(S.cross_edge, pose, x_e, ev, marks, 'down', **S.DESCENT) if up == 'done' and down else 'not run'
    log = pose.log(n0)
    recs = S.step_records(pose, log, ev)
    for r in recs:
        r['edge_distance_m'] = float(min(abs(r['foot'][0] - x) for x in (x_e, x_d)))
    N = len(pose._log)
    t_at = lambda k: pose._log[marks[k]]['t'][0] if k in marks and marks[k] < N else (log['t'][-1] if k in marks else None)  # noqa: E731
    out = dict(h_m=h, x_edge_m=x_e, start_distance_m=float(x_e - feet0[S.FRONT, 0].mean()), up=up, down=dn,
               share_stand=share_stand, z_stand_m=z0)
    groups = {'5.05': ('up', 'approach', 'FR'), '5.06': ('up', 'FR', 'transfer'), '5.07': ('up', 'transfer', 'RL'),
              '5.08': ('up', 'approach', 'end'), '5.09': ('down', 'approach', 'end')}
    for g, (tag, a, b) in groups.items():
        ka, kb = f'{tag}:{a}', f'{tag}:{b}'
        done = kb in marks
        ia, ib = marks.get(ka), marks.get(kb)
        seg = S.segment_log(pose, ia, ib) if ia is not None else None
        ta, tb = t_at(ka), t_at(kb) if done else log['t'][-1] + 1
        rs = [r for r in recs if ta is not None and ta <= r['t'] < tb]
        out[g] = dict(reached=ka in marks, done=done, **(phase_stats(seg, pose.limit) or {}), **records_summary(rs))
    feet_at = lambda k: S.segment_log(pose, marks[k], marks[k] + 1)['feet'][0] if k in marks and marks[k] < N else None  # noqa: E731
    f = feet_at('up:FL')
    out['approach_stop_m'] = float(x_e - f[S.FRONT, 0].mean()) if f is not None else None
    f = feet_at('up:RL')
    out['rear_stop_m'] = float(x_e - f[S.REAR, 0].mean()) if f is not None else None
    for leg, nxt, g in (('FL', 'up:FR', '5.05'), ('FR', 'up:transfer', '5.06')):
        r = [x for x in recs if x['leg'] == leg and out[g]['done'] and t_at(f'up:{leg}') <= x['t'] < t_at(nxt)]
        out[leg] = r[0] if r else None
    if out['5.06']['done']:
        j = np.searchsorted(log['t'], t_at('up:transfer')) - 1
        out['both_front_on_top'] = all(on_level(log['feet'][j, i], not np.isnan(log['cp'][j, i, 0]), h, z0, x_e, x_d) for i in S.FRONT)
        out['share_before'] = front_share(log['F'][j - 100:j])
        tr_ev = next(e for e in ev if e[1] == 'transfer')
        k = (log['t'] > tr_ev[3] - 0.2) & (log['t'] <= tr_ev[3])
        out['share_after'] = front_share(log['F'][k])
    if out['5.07']['done']:
        seg = S.segment_log(pose, marks['up:transfer'], marks['up:RL'])
        mg = three_leg_margins(seg)
        out['min_three_leg_margin_m'] = float(mg.min()) if len(mg) else None
    if up == 'done':
        j = np.searchsorted(log['t'], t_at('up:end')) - 1
        out['ascent_end_on_top'] = all(on_level(log['feet'][j, i], not np.isnan(log['cp'][j, i, 0]), h, z0, x_e, x_d) for i in range(4))
    if dn == 'done':
        out['descent_end_on_ground'] = all(on_level(log['feet'][-1, i], not np.isnan(log['cp'][-1, i, 0]), 0.0, z0, -9.0, x_e) for i in range(4))
    clean = lambda g: out[g]['done'] and out[g]['n_other_contacts_max'] == 0  # noqa: E731
    out['s05'] = bool(clean('5.05') and out['FL'] is not None and on_level(out['FL']['foot'], out['FL']['contact'], h, z0, x_e, x_d))
    out['s06'] = bool(out['s05'] and clean('5.06') and out.get('both_front_on_top', False))
    out['s07'] = bool(out['s06'] and clean('5.07'))
    out['ascent_success'] = bool(up == 'done' and clean('5.08') and out.get('ascent_end_on_top', False))
    out['descent_success'] = bool(dn == 'done' and clean('5.09') and out.get('descent_end_on_ground', False))
    out['placements'] = recs
    print(f'  step {1e3 * h:.0f} mm edge {x_e} m: up {up}; down {dn}', flush=True)
    return out, dict(light(log, tr), marks={k: t_at(k) for k in marks})


def workspace():
    """First step height from the reachable workspace (m04 closed-form IK, stage 2 joint margin 0.05 rad) and the trunk
    clearance of the standing robot."""
    m = G.model_for(G.flat_scene())
    xs, rise = S.swing_rise_limit(m)
    _, d, pose, _ = G.spawn(G.flat_scene())
    z0 = float(sim.foot_positions(pose.m, d)[:, 2].mean())
    allowance = S.GAIT['clearance'] + G.R_FOOT - z0          # swing top above the standing foot centre, minus the step height
    h_kin = float(rise.min() - allowance)
    trunk = float(S.s03.trunk_clearance(pose.p, G.rpy_to_R(pose.rpy)))
    return dict(rise_x_m=xs.tolist(), rise_m=rise.tolist(), min_rise_m=float(rise.min()), x_at_min_rise_m=float(xs[rise.argmin()]),
                z_stand_m=z0, swing_allowance_m=allowance, h_kinematic_m=h_kin, trunk_lowest_m=trunk,
                h_trunk_m=trunk - S.s03.MIN_CLEARANCE, first_height_m=float(np.floor(h_kin / 2 / 0.01 + 1e-9) * 0.01))


@lru_cache(None)
def step_sweep():
    """5 trials (edge at STEP['x_edge']) per height, from the first height up in steps of dh, while the ascent success rate
    stays >= rate_min. Shared by 5.05-5.09; also written to results/step-sweep.json."""
    ws = workspace()
    h, rows, arrs = ws['first_height_m'], [], {}
    while h <= STEP['h_stop'] + 1e-9:
        with Pool(WORKERS) as pool:
            res = pool.starmap(step_trial, [(h, x) for x in STEP['x_edge']])
        for r, a in res:
            rows.append(r)
            arrs[(h, r['x_edge_m'])] = a
        rate = float(np.mean([r['ascent_success'] for r, _ in res]))
        print(f'step {1e3 * h:.0f} mm: ascent success {rate:.2f}', flush=True)
        if rate < STEP['rate_min']:
            break
        h = round(h + STEP['dh'], 3)
    RES.mkdir(exist_ok=True)
    (RES / 'step-sweep.json').write_text(json.dumps(dict(workspace=ws, step=STEP, trials=rows), indent=1, default=float) + '\n')
    return ws, rows, arrs


def agg(trials, g):
    """Worst value of every group-g statistic over the trials that reached the group."""
    T = [t[g] for t in trials if t[g]['reached']]
    out = {}
    for k in ('max_roll_error_deg', 'max_pitch_error_deg', 'max_abs_roll_deg', 'max_abs_pitch_deg', 'max_torque_fraction',
              'n_other_contacts_max', 'n_other_contact_samples', 'max_stance_slip_m', 'max_placement_error_m', 'max_placement_error_body_m'):
        v = [t[k] for t in T if t.get(k) is not None]
        out[k] = max(v) if v else None
    for k in ('min_edge_clearance_m', 'min_landing_edge_distance_m'):
        v = [t[k] for t in T if t.get(k) is not None]
        out[k] = min(v) if v else None
    return out


def sweep_rates(rows, key):
    hs = sorted({r['h_m'] for r in rows})
    return {f'{1e3 * h:.0f}mm': float(np.mean([r[key] for r in rows if r['h_m'] == h])) for h in hs}


def max_passed(rows, key, rate_min=STEP['rate_min']):
    """Largest height whose success rate (key) is >= rate_min with every lower height also passing."""
    best = None
    for h in sorted({r['h_m'] for r in rows}):
        if np.mean([r[key] for r in rows if r['h_m'] == h]) < rate_min:
            break
        best = h
    return best


def falls(trials, tag):
    return sum(1 for t in trials if str(t[tag]).startswith('fell'))


def reasons(trials, tag):
    return sorted({t[tag] for t in trials if t[tag] not in ('done', 'not run')})


def side_view(ax, a, title, legs=('FL', 'RL'), z_top=None):
    xs, zs = a['profile']
    lo = min(-0.05, np.nanmin(zs[np.isfinite(zs) & (zs > -0.5)]) - 0.03)
    zz = np.where(zs < lo, lo, zs)
    ax.fill_between(xs, lo, zz, color=fs.C['gt'], alpha=0.35, lw=0, label='terrain (y = 0)')
    for leg in legs:
        i = LEGS.index(leg)
        ax.plot(a['feet'][:, i, 0], a['feet'][:, i, 2] - G.R_FOOT, color=fs.LEGS[leg], lw=1.0, label=f'{leg} foot (sphere bottom)')
    ax.plot(a['com'][:, 0], a['com'][:, 2], color=fs.C['gt'], lw=1.3, label='CoM')
    ax.set_aspect('equal'); ax.set_xlabel('x [m]'); ax.set_ylabel('z [m]'); ax.set_title(title)
    x = a['feet'][:, :, 0]
    ax.set_xlim(x.min() - 0.15, x.max() + 0.2); ax.set_ylim(lo, max(a['com'][:, 2].max(), 0.2) + 0.05)


def workspace_figure(ws):
    """Reachable swing rise against forward offset, and the rise a step of height h needs (h + swing allowance)."""
    fig, ax = plt.subplots(figsize=(6.4, 3.0))
    x, r = 1e3 * np.array(ws['rise_x_m']), 1e3 * np.array(ws['rise_m'])
    ax.plot(x, r, 'o-', ms=3, color=fs.C['est'], label='highest reachable foot-centre rise (m04 IK, 0.05 rad joint margin)')
    a = 1e3 * ws['swing_allowance_m']
    for h, c, ls in ((ws['first_height_m'], fs.C['good'], '--'), (ws['h_kinematic_m'], fs.C['bad'], ':')):
        ax.axhline(1e3 * h + a, color=c, ls=ls, lw=1.0, label=f'needed for a {1e3 * h:.0f} mm step: h + {a:.0f} mm')
    ax.set_xlabel('foot target ahead of its standing position [mm]'); ax.set_ylabel('rise above standing [mm]')
    ax.set_ylim(0, 260); ax.legend(loc='lower left', fontsize=7)
    ax.set_title('5.05 reachable swing height of one leg, trunk level and still')
    fs.save(fig, FIG / '5-05_workspace')
    return 'figures/5-05_workspace.png'


def geometry_figure(h):
    """Side view of the rules that decide where a foot may go at a step of height h (real constants, real swing path)."""
    x_e = 0.49
    m = G.model_for(S.step_scene(h, x_e, STEP['length']))
    tr = S.StepTerrain(m)
    sink = -0.013                                            # MODULE_SPEC: the soft foot sits ~13 mm low
    zc = G.R_FOOT + sink
    stop, on = x_e - S.D_STOP, x_e + S.A_ON
    P = np.zeros((4, 3)); P[0] = [stop, 0.0, zc]
    fake = type('P', (), dict(terrain=tr, P=P, sink=sink))()
    path = G.swing_path(fake, 0, np.array([on, 0.0]), 0.6, S.GAIT['clearance'])
    fig, ax = plt.subplots(figsize=(6.4, 3.2))
    xs = np.linspace(x_e - 0.25, x_e + 0.2, 400)
    ax.fill_between(xs, -0.03, [tr.z(u, 0.0) for u in xs], color=fs.C['gt'], alpha=0.35, lw=0, label=f'{1e3 * h:.0f} mm step')
    ax.axvspan(x_e - S.EDGE, x_e + S.EDGE, color=fs.C['bad'], alpha=0.08, lw=0, label=f'no foothold centre within EDGE = {1e3 * S.EDGE:.0f} mm')
    ax.plot(path[:, 0], path[:, 2], color=fs.C['plan'], lw=1.3, label=f'planned swing of the foot centre (clearance {1e3 * S.GAIT["clearance"]:.0f} mm)')
    for x0, z0 in ((stop, zc), (on, h + zc)):
        ax.add_patch(plt.Circle((x0, z0), G.R_FOOT, fill=False, color=fs.C['est'], lw=1.2))
    c, s_ = np.cos(tr.calf), np.sin(tr.calf)
    s = np.array(S.CALF_S)
    ax.plot(on - s * c, h + zc + s * s_, color=fs.C['est2'], lw=1.2, label=f'calf axis, {np.rad2deg(tr.calf):.0f} deg, {1e3 * S.CALF_R:.0f} mm band below it must be free')
    ax.plot(on - s * c, h + zc + s * s_ - S.CALF_R, color=fs.C['est2'], lw=0.8, ls='--')
    ax.annotate('', (x_e, zc - 0.012), (stop, zc - 0.012), arrowprops=dict(arrowstyle='<->', color=fs.C['ink'], lw=0.8))
    ax.text((x_e + stop) / 2, zc - 0.026, f'D_STOP {1e3 * S.D_STOP:.0f} mm', ha='center', fontsize=7)
    ax.annotate('', (on, h - 0.008), (x_e, h - 0.008), arrowprops=dict(arrowstyle='<->', color=fs.C['ink'], lw=0.8))
    ax.text((x_e + on) / 2, h - 0.022, f'A_ON {1e3 * S.A_ON:.0f} mm', ha='center', fontsize=7)
    ax.set_aspect('equal'); ax.set_xlim(x_e - 0.2, x_e + 0.2); ax.set_ylim(-0.03, h + 0.2)
    ax.set_xlabel('x [m]'); ax.set_ylabel('z [m]'); ax.legend(loc='upper left', fontsize=6.5)
    ax.set_title(f'Foothold rules at a {1e3 * h:.0f} mm step')
    fs.save(fig, FIG / '5-05_geometry')
    return 'figures/5-05_geometry.png'


@task('5.05')
def t505():
    ws, rows, _ = step_sweep()
    h1 = ws['first_height_m']
    figs = [workspace_figure(ws), geometry_figure(h1)]
    T = [r for r in rows if r['h_m'] == h1]
    fl = [t['FL'] for t in T if t['FL']]
    st = [t['approach_stop_m'] for t in T if t['approach_stop_m'] is not None]
    return dict(step_height_m=h1, n_trials=len(T), start_distances_m=[t['start_distance_m'] for t in T],
                planned_stop_m=S.D_STOP, stop_distances_m=st, max_stop_distance_error_m=max(abs(s - S.D_STOP) for s in st) if st else None,
                fl_success_rate=float(np.mean([t['s05'] for t in T])),
                min_fl_edge_clearance_m=min((r['edge_clearance_m'] for r in fl), default=None),
                max_fl_placement_error_m=max((r['placement_error_m'] for r in fl), default=None),
                max_fl_placement_error_body_m=max((r['placement_error_body_m'] for r in fl), default=None),
                fl_heights_above_platform_m=[r['foot'][2] - h1 for r in fl], **agg(T, '5.05'), workspace=ws,
                outcomes=[t['up'] for t in T], approach_slip_by_start_m={f"{t['start_distance_m']:.3f}": t['5.05'].get('max_stance_slip_m') for t in T}), figs


@task('5.06')
def t506():
    ws, rows, _ = step_sweep()
    h1 = ws['first_height_m']
    T = [r for r in rows if r['h_m'] == h1]
    fr = [t['FR'] for t in T if t['FR']]
    return dict(step_height_m=h1, n_trials=len(T), both_front_success_rate=float(np.mean([t['s06'] for t in T])),
                min_fr_edge_clearance_m=min((r['edge_clearance_m'] for r in fr), default=None),
                max_fr_placement_error_m=max((r['placement_error_m'] for r in fr), default=None),
                max_fr_placement_error_body_m=max((r['placement_error_body_m'] for r in fr), default=None),
                **agg(T, '5.06')), []


@task('5.07')
def t507():
    ws, rows, arrs = step_sweep()
    h1 = ws['first_height_m']
    T = [r for r in rows if r['h_m'] == h1]
    d = [t['share_after'] - t['share_stand'] for t in T if t.get('share_after') is not None]
    mg = [t['min_three_leg_margin_m'] for t in T if t.get('min_three_leg_margin_m') is not None]
    rs = [t['rear_stop_m'] for t in T if t['rear_stop_m'] is not None]
    figs = []
    a = arrs.get((h1, 0.49))
    if a is not None and a['marks'].get('up:RL'):
        t0, t1 = a['marks']['up:FR'], a['marks']['up:RL']
        k = (a['t'] >= t0) & (a['t'] <= t1)
        fig, ax = plt.subplots(2, 1, figsize=(6.4, 4.4), sharex=True)
        for i, l in enumerate(LEGS):
            ax[0].plot(a['t'][k] - t0, a['Fz'][k, i], color=fs.LEGS[l], lw=0.9, label=l)
        ax[0].set_ylabel('vertical foot force [N]'); ax[0].legend(loc='upper right', ncol=4)
        ax[0].set_title(f'5.07 {1e3 * h1:.0f} mm step: FR placed, weight transferred, rear feet walked to the edge')
        fz = a['Fz'][k]
        ax[1].plot(a['t'][k] - t0, fz[:, :2].sum(1) / np.maximum(fz.sum(1), 1e-6), color=fs.C['est'], lw=1.0, label='front share')
        ax[1].axhline(T[2]['share_stand'], color=fs.C['plan'], ls='--', lw=0.9, label='standing on the flat')
        for kk in ('up:transfer',):
            ax[1].axvline(a['marks'][kk] - t0, color=fs.C['gt'], lw=0.8)
        ax[1].set_ylim(0, 1); ax[1].set_ylabel('front feet / total'); ax[1].set_xlabel('time from FR placement start [s]')
        ax[1].legend(loc='lower right')
        fs.save(fig, FIG / '5-07_forces'); figs.append('figures/5-07_forces.png')
    return dict(step_height_m=h1, n_trials=len(T), transfer_success_rate=float(np.mean([t['s07'] for t in T])),
                share_stand=[t['share_stand'] for t in T], share_before=[t.get('share_before') for t in T],
                share_after=[t.get('share_after') for t in T], max_share_change_from_standing=max(map(abs, d)) if d else None,
                min_three_leg_margin_m=min(mg) if mg else None, planned_rear_stop_m=S.D_STOP, rear_stop_distances_m=rs,
                max_rear_stop_error_m=max(abs(s - S.D_STOP) for s in rs) if rs else None, **agg(T, '5.07')), figs


@task('5.08')
def t508():
    ws, rows, arrs = step_sweep()
    h1 = ws['first_height_m']
    T = [r for r in rows if r['h_m'] == h1]
    hmax = max_passed(rows, 'ascent_success')
    figs = []
    panels = [(h, arrs.get((h, 0.49))) for h in dict.fromkeys([h1, hmax]) if h is not None]
    if panels:
        fig, ax = plt.subplots(len(panels), 1, figsize=(6.4, 2.6 * len(panels)), squeeze=False)
        for axi, (h, a) in zip(ax[:, 0], panels):
            k = a['t'] <= (a['marks'].get('up:end') or a['t'][-1])
            side_view(axi, {**a, 'feet': a['feet'][k], 'com': a['com'][k]}, f'5.08 measured ascent, {1e3 * h:.0f} mm step (edge 0.49 m)')
        ax[0, 0].legend(loc='upper left', fontsize=7, ncol=2)
        fs.save(fig, FIG / '5-08_side_view'); figs.append('figures/5-08_side_view.png')
    hs = sorted({r['h_m'] for r in rows})
    fig, ax = plt.subplots(figsize=(6.4, 2.6))
    w = 0.38
    for j, (key, lab, c) in enumerate((('ascent_success', 'ascent', fs.C['est']), ('descent_success', 'descent', fs.C['est2']))):
        ax.bar(np.arange(len(hs)) + (j - 0.5) * w, [np.mean([r[key] for r in rows if r['h_m'] == h]) for h in hs], w, color=c, label=lab)
    ax.axhline(STEP['rate_min'], color=fs.C['plan'], ls='--', lw=0.9, label='pass rate')
    ax.set_xticks(range(len(hs))); ax.set_xticklabels([f'{1e3 * h:.0f}' for h in hs]); ax.set_ylim(0, 1.05)
    ax.set_xlabel('step height [mm]'); ax.set_ylabel(f'success rate (N = {len(STEP["x_edge"])})'); ax.legend(loc='upper right')
    ax.set_title('5.08 / 5.09 single step, sweep stops at the first height below the pass rate')
    fs.save(fig, FIG / '5-08_sweep'); figs.append('figures/5-08_sweep.png')
    return dict(step_height_m=h1, n_trials=len(T), ascent_success_rate=float(np.mean([t['ascent_success'] for t in T])),
                max_successful_height_m=hmax, heights_tried_m=hs, ascent_rate_by_height=sweep_rates(rows, 'ascent_success'),
                falls=falls(T, 'up'), failure_reasons_by_height={f'{1e3 * h:.0f}mm': reasons([r for r in rows if r['h_m'] == h], 'up') for h in hs},
                **agg(T, '5.08'), at_max_height=agg([r for r in rows if r['h_m'] == hmax], '5.08') if hmax else None), figs


@task('5.09')
def t509():
    ws, rows, arrs = step_sweep()
    h1 = ws['first_height_m']
    T = [r for r in rows if r['h_m'] == h1]
    hd = max_passed(rows, 'ascent_success')
    panels = [(h, arrs.get((h, 0.49))) for h in dict.fromkeys([h1, hd]) if h is not None and arrs.get((h, 0.49)) is not None]
    figs = []
    if panels and all(a['marks'].get('down:approach') for _, a in panels):
        fig, ax = plt.subplots(len(panels), 1, figsize=(6.4, 2.6 * len(panels)), squeeze=False)
        for axi, (h, a) in zip(ax[:, 0], panels):
            k = a['t'] >= a['marks']['down:approach']
            side_view(axi, {**a, 'feet': a['feet'][k], 'com': a['com'][k]}, f'5.09 measured descent, walking backward, {1e3 * h:.0f} mm step')
        ax[0, 0].legend(loc='upper right', fontsize=7, ncol=2)
        fs.save(fig, FIG / '5-09_side_view'); figs.append('figures/5-09_side_view.png')
    slip = {f'{1e3 * h:.0f}mm': [t['5.09'].get('max_stance_slip_m') for t in rows if t['h_m'] == h] for h in sorted({r['h_m'] for r in rows})}
    return dict(descent_slip_by_height_m=slip, step_height_m=h1, n_trials=len(T), n_descents_tried=sum(t['down'] != 'not run' for t in T),
                descent_success_rate=float(np.mean([t['descent_success'] for t in T])),
                max_successful_descent_height_m=max_passed(rows, 'descent_success'), descent_rate_by_height=sweep_rates(rows, 'descent_success'),
                falls=falls(T, 'down'), failure_reasons_by_height={f'{1e3 * h:.0f}mm': reasons([r for r in rows if r['h_m'] == h], 'down') for h in sorted({r['h_m'] for r in rows})},
                **agg(T, '5.09')), figs


# ---- 5.10, 5.11, 5.14, 5.15: one crawl over a course, footholds from lib_step.foothold -----------------------------------------
TREAD = 0.30


def course_scene(kind, v):
    """(scene, edge x positions, height of the last level) for an obstacle of height v, a gap of width v, or n steps of rise v."""
    if kind == 'obstacle':
        return S.obstacle_scene(v), [0.45, 0.50], 0.0
    if kind == 'gap':
        return S.gap_scene(v), [0.45, 0.45 + v], 0.0
    n = int(kind[-1])
    return S.stairs_scene(n, v, TREAD), [0.45 + k * TREAD for k in range(n)], n * v


def course_trial(kind, v, rec=None):
    """Spawn, crawl_to until the rear feet stand 0.10 m past the last edge, level. Completed: no exception, no contact other
    than the feet, all four feet measured on the last level past the last edge."""
    scene, edges, z_end = course_scene(kind, v)
    m, d, pose, _ = G.spawn(scene, rec=rec)
    tr = S.prepare(pose, m)
    n0 = len(pose._log)
    z0 = float(sim.foot_positions(m, d)[:, 2].mean())
    caps = edges[-1] + 0.10 - pose.off[S.REAR].mean() + pose.off
    ev = []

    def go():
        S.crawl_to(pose, caps, ev)
        S.level(pose, ev)
    out = S.run_safely(go)
    log = pose.log(n0)
    recs = S.step_records(pose, log, ev)
    for r in recs:
        r['edge_distance_m'] = float(min(abs(r['foot'][0] - x) for x in edges))
    end = all(on_level(log['feet'][-1, i], not np.isnan(log['cp'][-1, i, 0]), z_end, z0, edges[-1], 9.0) for i in range(4))
    st = phase_stats(log, pose.limit)
    r = dict(kind=kind, value_m=v, outcome=out, end_on_last_level=end, completed=bool(out == 'done' and end and st['n_other_contacts_max'] == 0),
             distance_m=float(log['p'][-1, 0] - log['p'][0, 0]), duration_s=float(log['t'][-1] - log['t'][0]), **st, **records_summary(recs),
             placements=recs)
    print(f'  {kind} {1e3 * v:.0f} mm: {out}', flush=True)
    return r, light(log, tr)


def course_sweep(kind, values):
    with Pool(min(WORKERS, len(values))) as pool:
        res = pool.starmap(course_trial, [(kind, v) for v in values])
    return [r for r, _ in res], {r['value_m']: a for r, a in res}


def course_meas(rows, design):
    r = next(x for x in rows if x['value_m'] == design)
    ok = None
    for x in rows:                                         # largest value with every smaller one completed
        if not x['completed']:
            break
        ok = x['value_m']
    keep = ('outcome', 'completed', 'end_on_last_level', 'max_roll_error_deg', 'max_pitch_error_deg', 'max_abs_roll_deg', 'max_abs_pitch_deg',
            'max_torque_fraction', 'n_other_contacts_max', 'n_other_contact_samples', 'max_stance_slip_m', 'min_edge_clearance_m',
            'min_landing_edge_distance_m', 'max_placement_error_m', 'max_placement_error_body_m', 'distance_m', 'duration_s')
    return dict(design_value_m=design, **{k: r[k] for k in keep}, max_completed_value_m=ok,
                sweep=[{k: v for k, v in x.items() if k != 'placements'} for x in rows], design_placements=r['placements'])


def verdict(r):
    if r['completed']:
        return 'completed'
    kind, why = (r['outcome'].split(': ', 1) + [''])[:2]
    why = why if kind == 'fell' else why.split(':')[0]               # 'fell (body contact: FL_calf)', 'rejected (no_foothold)'
    return f'{kind} ({why})' if why else kind


def course_figure(name, panels):
    fig, ax = plt.subplots(len(panels), 1, figsize=(6.4, 2.5 * len(panels)), squeeze=False)
    for axi, (title, a) in zip(ax[:, 0], panels):
        side_view(axi, a, title)
    ax[0, 0].legend(loc='upper left', fontsize=7, ncol=2)
    fs.save(fig, FIG / name)
    return f'figures/{name}.png'


@task('5.10')
def t510():
    rows, arrs = course_sweep('obstacle', (0.05, 0.08, 0.11, 0.14))
    f = course_figure('5-10_obstacle', [(f'5.10 step over a {1e3 * r["value_m"]:.0f} mm bar (50 mm deep): {verdict(r)}', arrs[r['value_m']])
                                        for r in rows if r['value_m'] in (0.05, 0.11)])
    return course_meas(rows, 0.05), [f]


@task('5.11')
def t511():
    rows, arrs = course_sweep('gap', (0.06, 0.10, 0.14, 0.18))
    f = course_figure('5-11_gap', [(f'5.11 cross a {1e3 * r["value_m"]:.0f} mm gap: {verdict(r)}', arrs[r['value_m']])
                                   for r in rows if r['value_m'] in (0.10, 0.14)])
    return course_meas(rows, 0.10), [f]


def stairs_task(n, tid):
    h1 = workspace()['first_height_m']
    vals = tuple(round(h1 + STEP['dh'] * k, 3) for k in range(4))
    rows, arrs = course_sweep(f'stairs{n}', vals)
    ok = [r['value_m'] for r in rows if r['completed']]
    show = [h1] + ([max(ok)] if ok and max(ok) != h1 else [])
    f = course_figure(f'{tid.replace(".", "-")}_stairs{n}', [(f'{tid} {n} steps of {1e3 * r["value_m"]:.0f} mm, tread {1e3 * TREAD:.0f} mm: {verdict(r)}',
                                                              arrs[r['value_m']]) for r in rows if r['value_m'] in show])
    return dict(n_steps=n, tread_m=TREAD, **course_meas(rows, h1)), [f]


@task('5.14')
def t514():
    import fix_5_14
    with fix_5_14.edge():                  # foothold disc 48 mm: the rolling of the foot after landing is budgeted (README 5.14, also used by 5.15)
        return stairs_task(2, '5.14')


@task('5.15')
def t515():
    import fix_5_14
    with fix_5_14.edge():                  # the same 48 mm foothold disc as 5.14: same cause, same fix (README 5.14)
        return stairs_task(4, '5.15')


# ---- part B diagnostic: change one thing, measure what breaks ---------------------------------------------------------------
ABLATE = {   # name: (course or 'step', value, changes); the reference runs are the 5.08, 5.10 and 5.14 design trials
    'reference_at_max_step': ('step', None, dict(profile=True)),   # None: the largest height that passed 5.08; per-joint torque
    'open_loop_step': ('step', 0.05, dict(anchor=False)),
    'open_loop_obstacle': ('obstacle', 0.05, dict(anchor=False)),
    'open_loop_stairs2': ('stairs2', 0.07, dict(anchor=False)),
    'no_lean_step': ('step', None, dict(lean=0.0)),
    'clearance_15mm_step': ('step', 0.05, dict(clearance=0.015)),
    'calf_test_off_obstacle': ('obstacle', 0.05, dict(calf=False)),
    'descend_forward_step': ('step', 0.05, dict(forward_down=True, profile=True)),
    'fast_shift_step': ('step', 0.05, dict(T=(0.6, 0.2, 0.6, 0.2), x_e=0.53)),   # part A shift time, at the start with the most slip
}
JOINT_NAMES = [f'{l}_{j}' for l in LEGS for j in ('hip', 'thigh', 'calf')]


def ablate_trial(name, h_max):
    """One ABLATE run in its own process (the module flags it changes are per process)."""
    kind, v, ch = ABLATE[name]
    S.REANCHOR = ch.get('anchor', True)
    S.GAIT['clearance'] = ch.get('clearance', S.GAIT['clearance'])
    S.GAIT['T'] = ch.get('T', S.GAIT['T'])
    if not ch.get('calf', True):
        S.CALF_S = (0.0, 0.0)                               # empty corridor: the calf test always passes
    if 'lean' in ch:
        f = S.cross_edge
        S.cross_edge = lambda *a, **k: f(*a, **{'lean': ch['lean'], **k})   # ascent only; the descent passes its own lean
    if kind != 'step':
        r, _ = course_trial(kind, v)
        keep = ('outcome', 'completed', 'max_placement_error_m', 'max_placement_error_body_m', 'min_edge_clearance_m',
                'min_landing_edge_distance_m', 'max_pitch_error_deg', 'max_torque_fraction', 'max_stance_slip_m', 'n_other_contacts_max')
        return dict(name=name, kind=kind, value_m=v, changes=ch, **{k: r[k] for k in keep})
    h, x_e = v or h_max, ch.get('x_e', 0.49)
    if ch.get('profile'):                                  # up as 5.08 with the per-joint torque peaks; then forward off the far edge
        m, d, pose, _ = G.spawn(S.step_scene(h, x_e, STEP['length']))
        S.prepare(pose, m)
        n0, ev, marks = len(pose._log), [], {}
        up = S.run_safely(S.cross_edge, pose, x_e, ev, marks, 'up')
        lg = pose.log(n0)
        frac = np.abs(lg['tau']).max(0) / pose.limit
        j = int(np.argmax(np.abs(lg['tau']).max(0) / pose.limit))
        k = int(np.argmax(np.abs(lg['tau'][:, j])))
        t_marks = {ph: pose._log[i]['t'][0] for ph, i in marks.items() if i < len(pose._log)}
        phase = max((ph for ph, t in t_marks.items() if t <= lg['t'][k]), key=t_marks.get, default=None)
        out = dict(name=name, kind=kind, value_m=h, changes=ch, up=up, up_joint_torque_fraction=dict(zip(JOINT_NAMES, frac.round(3).tolist())),
                   up_peak_joint=JOINT_NAMES[j], up_peak_fraction=float(frac[j]), up_peak_phase=phase,
                   up_peak_torque_Nm=float(lg['tau'][k, j]), up_peak_q=lg['q'][k, 3 * (j // 3):3 * (j // 3) + 3].tolist())
        if ch.get('forward_down'):
            n1 = len(pose._log)
            out['down'] = S.run_safely(S.cross_edge, pose, x_e + STEP['length'], ev, marks, 'down', sgn=1, d_stop=S.DESCENT['d_stop'],
                                       a=S.DESCENT['a'], lean=S.DESCENT['lean']) if up == 'done' else 'not run'
            out['down_n_other_contacts_max'] = phase_stats(pose.log(n1), pose.limit)['n_other_contacts_max'] if len(pose._log) > n1 else None
        return out
    r, _ = step_trial(h, x_e)
    g = {k: r['5.08'].get(k) for k in ('max_placement_error_m', 'min_edge_clearance_m', 'min_landing_edge_distance_m',
                                       'max_pitch_error_deg', 'max_torque_fraction', 'max_stance_slip_m', 'n_other_contacts_max')}
    return dict(name=name, kind=kind, value_m=h, x_edge_m=x_e, changes=ch, up=r['up'], down=r['down'], ascent_success=r['ascent_success'],
                descent_success=r['descent_success'], approach_stop_m=r['approach_stop_m'], rear_stop_m=r['rear_stop_m'],
                approach_slip_m=r['5.05'].get('max_stance_slip_m'), descent_slip_m=r['5.09'].get('max_stance_slip_m'),
                descent_min_edge_clearance_m=r['5.09'].get('min_edge_clearance_m'), **g)


@task('B-ablate')
def ablate():
    """Run after 5.08 (reads its largest passing height)."""
    h_max = json.loads((RES / '5.08.json').read_text())['measured']['max_successful_height_m']
    with Pool(len(ABLATE), maxtasksperchild=1) as pool:          # a fresh process per run: the flags must not leak
        rows = pool.starmap(ablate_trial, [(k, h_max) for k in ABLATE])
    for r in rows:
        print(f'  {r["name"]}: {r.get("outcome") or (r.get("up"), r.get("down"))}', flush=True)
    return dict(reference_height_m=h_max, runs=rows), []


def contact_report(m, d, pose):
    """Who touches what at the end of a run: every contact with its bodies and position, and per leg the foot, knee and the
    calf elevation (angle of the foot-to-knee line above the horizontal, towards the rear)."""
    feet, legs = sim.foot_positions(m, d), {}
    for i, leg in enumerate(LEGS):
        k = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f'{leg}_calf')]
        legs[leg] = dict(target=pose.P[i].round(4).tolist(), foot=feet[i].round(4).tolist(), knee=k.round(4).tolist(),
                         calf_elevation_deg=round(float(deg(np.arctan2(k[2] - feet[i, 2], feet[i, 0] - k[0]))), 1))
    con = [dict(bodies=[mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) for g in (c.geom1, c.geom2)],
                pos=np.round(c.pos, 4).tolist()) for c in d.contact[:d.ncon]]
    return dict(legs=legs, contacts=con, rpy_ref_deg=deg(pose.rpy).round(1).tolist(),
                rpy_deg=deg(G.R_to_rpy(sim.base_pose(d)[2])).round(1).tolist())


def contact_trial(kind, v):
    scene, edges, _ = course_scene(kind, v)
    m, d, pose, _ = G.spawn(scene)
    S.prepare(pose, m)
    caps, ev = edges[-1] + 0.10 - pose.off[S.REAR].mean() + pose.off, []

    def go():
        S.crawl_to(pose, caps, ev)
        S.level(pose, ev)
    out = S.run_safely(go)
    return dict(kind=kind, value_m=v, edges_m=edges, outcome=out, last_events=[(e[0], e[1], round(e[2], 2), round(e[3], 2)) for e in ev[-4:]],
                **contact_report(m, d, pose))


def slip_trial(h, x_e, T_shift):
    """One 5.08/5.09 trial (up, then down backward) with every stance's slip split by the crawl phase it happened in, and for
    the worst ones the smallest vertical force and the largest |F_t| / F_n of that foot in that phase."""
    S.GAIT['T'] = (T_shift,) + tuple(S.GAIT['T'][1:])
    m, d, pose, _ = G.spawn(S.step_scene(h, x_e, STEP['length']))
    S.prepare(pose, m)
    n0, ev, marks = len(pose._log), [], {}
    up = S.run_safely(S.cross_edge, pose, x_e, ev, marks, 'up')
    n_up = len(ev)
    dn = S.run_safely(S.cross_edge, pose, x_e, ev, marks, 'down', **S.DESCENT) if up == 'done' else 'not run'
    log = pose.log(n0)
    rows = []
    for k, (leg, ph, a, b) in enumerate(ev):
        w = (log['t'] > a) & (log['t'] <= b)
        for i in range(4):
            if w.any() and (log['ref_w'][w, i] > 1 - 1e-9).all():
                Ft, Fn = np.linalg.norm(log['F'][w, i, :2], axis=1), log['F'][w, i, 2]
                rows.append(dict(part='up' if k < n_up else 'down', moving=leg, phase=ph, foot=LEGS[i], t0=round(a, 2),
                                 slip_m=float(np.linalg.norm(log['vcp'][w, i, :2].sum(0) * DT)), min_fz_N=float(Fn.min()),
                                 max_ft_over_fn=float((Ft / np.maximum(Fn, 1e-3)).max())))
    sh = []                                                # horizontal distance the body reference moves in each shift
    for leg, ph, a, b in ev:
        w = (log['t'] > a - 1e-9) & (log['t'] <= b)
        if ph == 'shift' and w.sum() > 1:
            sh.append(float(np.linalg.norm(log['ref_p'][w][-1, :2] - log['ref_p'][w][0, :2])))
    by = {}
    for r in rows:
        key = f"{r['part']}:{r['phase']}"
        by[key] = by.get(key, 0.0) + r['slip_m']
    rows.sort(key=lambda r: -r['slip_m'])
    return dict(h_m=h, x_edge_m=x_e, T_shift_s=T_shift, up=up, down=dn, slip_sum_by_phase_m=by, worst=rows[:8],
                shift_distance_median_m=float(np.median(sh)), shift_distance_max_m=float(np.max(sh)), n_shifts=len(sh),
                share_of_slip_in_shift=float(sum(r['slip_m'] for r in rows if r['phase'] == 'shift') / sum(r['slip_m'] for r in rows)))


def roll_split(log, i, a, b):
    """Foot i from time a to b: how far its centre moved along x, the slip (integral of the x velocity of the foot's material
    point at the contact, zero for pure rolling), the change of calf pitch phi = trunk pitch + thigh + knee, and the mean
    centre-to-contact distance r_e (the rolling radius). Rolling predicts moved = r_e * dphi + slip (5.14)."""
    k = (log['t'] >= a) & (log['t'] < b)
    phi = log['rpy'][k, 1] + log['q'][k, 3 * i + 1] + log['q'][k, 3 * i + 2]
    f, cp = log['feet'][k, i], log['cp'][k, i]
    on = ~np.isnan(cp[:, 0])
    return dict(t0=float(log['t'][k][0]), t1=float(log['t'][k][-1]), moved_m=float(f[-1, 0] - f[0, 0]),
                slip_m=float(np.nan_to_num(log['vcp'][k, i, 0]).sum() * DT), dphi_rad=float(phi[-1] - phi[0]),
                r_e_m=float(np.linalg.norm(f[on] - cp[on], axis=1).mean()) if on.any() else None)


def rolling_rows(log, ev, n, i):
    """For the swing ev[n] of leg i: the stance before it split at the end of its load (touchdown -> end of load -> lift-off),
    where touchdown is the first contact sample after the previous swing left the ground; how far ahead of its swing target
    the foot was there; and how far the other three feet moved while the step that put this foot down ran (shift start to
    the end of that swing)."""
    leg, a = LEGS[i], ev[n][2]
    sw = [e for e in ev[:n] if e[0] == leg and e[1] == 'swing']
    ld = [e for e in ev[:n] if e[0] == leg and e[1] == 'load']
    if not sw or not ld:
        return None
    s0, td = sw[-1][2], sw[-1][3]
    sh = [e for e in ev[:n] if e[0] == leg and e[1] == 'shift' and e[3] <= s0 + 1e-9]
    k = np.flatnonzero((log['t'] >= s0) & (log['t'] < td))
    air = np.isnan(log['cp'][k, i, 0])
    if not air.any() or air[-1]:                  # never left the ground, or no contact before the swing ended
        return None
    jc = k[np.flatnonzero(air)[-1] + 1]          # first contact sample after the foot was in the air
    jt = min(np.searchsorted(log['t'], td - 1e-9), len(log['t']) - 1)
    j0, j1 = (np.searchsorted(log['t'], t) for t in (ld[-1][3], a))
    return dict(touchdown_t=float(log['t'][jc]), swing_end_t=td,
                ahead_at_touchdown_m=float(log['feet'][jc, i, 0] - log['ref_P'][jt, i, 0]),
                load=roll_split(log, i, log['t'][jc], ld[-1][3]), stance=roll_split(log, i, ld[-1][3], a),
                trunk_moved_in_stance_m=float(log['p'][j1, 0] - log['p'][j0, 0]),
                others_during_step={LEGS[j]: roll_split(log, j, sh[-1][2], td) for j in range(4) if j != i} if sh else None)


def swing_trial(kind, v, legs=('RL', 'RR')):
    """A course run with every swing of `legs` that passes a riser broken down: where the foot was planned (previous load
    target), where it was at the end of that load, at the start of the swing, and at the closest approach to a riser
    (measured), with the swing fraction tau of that moment; and the closest approach of the planned (reference) path."""
    scene, edges, _ = course_scene(kind, v)
    m, d, pose, _ = G.spawn(scene)
    tr = S.prepare(pose, m)
    n0, ev = len(pose._log), []
    caps = edges[-1] + 0.10 - pose.off[S.REAR].mean() + pose.off
    out = S.run_safely(lambda: (S.crawl_to(pose, caps, ev), S.level(pose, ev)))
    log, rows = pose.log(n0), []
    at = lambda t: min(np.searchsorted(log['t'], t - 1e-9), len(log['t']) - 1)  # noqa: E731
    for n, (leg, ph, a, b) in enumerate(ev):
        if ph != 'swing' or leg not in legs:
            continue
        i, k = LEGS.index(leg), (log['t'] >= a) & (log['t'] <= b)
        cm, cp = S.swing_clearance(tr, log['feet'][k, i]), S.swing_clearance(tr, log['ref_P'][k, i])
        if not np.isfinite(cm.min()):
            continue
        prev = [e for e in ev[:n] if e[0] == leg and e[1] == 'load']
        j = int(cm.argmin())
        x_rise = min((r[0] for r in S.risers(tr, float(log['feet'][k, i][0, 1])) if r[0] > log['feet'][k, i][0, 0]), default=None)
        rows.append(dict(leg=leg, t0=round(a, 2), riser_x_m=x_rise,
                         planned_x_m=float(log['ref_P'][at(prev[-1][3]), i, 0]) if prev else None,
                         x_end_of_load_m=float(log['feet'][at(prev[-1][3]), i, 0]) if prev else None,
                         x_swing_start_m=float(log['feet'][k, i][0, 0]), x_at_min_m=float(log['feet'][k, i][j, 0]),
                         z_at_min_m=float(log['feet'][k, i][j, 2]), tau_at_min=float(j / max(k.sum() - 1, 1)),
                         measured_min_clearance_m=float(cm.min()), planned_min_clearance_m=float(cp.min()),
                         rolling=rolling_rows(log, ev, n, i)))
    return dict(kind=kind, value_m=v, outcome=out, swings=rows)


@task('B-diagnose')
def diagnose():
    """Failure diagnostics for part B: the contacts at the end of the course runs that fell (5.10 at 80 mm, 5.15 at 90 mm),
    the slip of the 50 mm trial with the most approach slip (edge 0.53 m) split by phase, with the shift at 0.6 s (part A) and
    1.2 s (part B), the calf test of the 80 mm bar foothold sampled every 5 mm (as planned) and every 0.5 mm, and the rear swings
    of the two 50 mm steps (5.14) near the risers, each with the rolling split of the stance before it."""
    with Pool(5, maxtasksperchild=1) as pool:
        a = pool.starmap_async(contact_trial, [('obstacle', 0.08), ('stairs4', 0.09)])
        b = pool.starmap_async(slip_trial, [(0.05, 0.53, 0.6), (0.05, 0.53, 1.2)])
        c = pool.apply_async(swing_trial, ('stairs2', 0.05))
        contacts, slip, swings = a.get(), b.get(), c.get()
    fl = contacts[0]['legs']['FL']['target']                # the 80 mm bar: the calf test at the FL foothold, as sampled and finer
    tr = S.StepTerrain(G.model_for(S.obstacle_scene(0.08)))
    m, d, pose, _ = G.spawn(G.flat_scene())
    S.prepare(pose, m)
    tr.zc, tr.calf = pose.terrain.zc, pose.terrain.calf
    c, sn = np.cos(tr.calf), np.sin(tr.calf)
    margin = lambda ds: min(tr.zc + s * sn - S.CALF_R - tr.z(fl[0] - s * c, fl[1]) for s in np.arange(*S.CALF_S, ds))  # noqa: E731
    calf = dict(foothold_x_m=fl[0], valid_as_sampled=bool(tr.valid(fl[0], fl[1])), worst_margin_5mm_m=float(margin(0.005)),
                worst_margin_0p5mm_m=float(margin(0.0005)), calf_elevation_deg=float(deg(tr.calf)))
    return dict(contacts=contacts, slip=slip, calf_test_80mm_bar=calf, rear_swings_stairs2_50mm=swings), []


# ---- part B videos (one at a time: flock /tmp/go2_render.lock) ----------------------------------------------------------------
@task('5.08-video')
def v508():
    """The full single-step ascent at the largest height that passed 5.08, edge at 0.49 m, 5x speed."""
    res = json.loads((RES / '5.08.json').read_text())['measured']
    h = res['max_successful_height_m'] or res['step_height_m']
    rec = G.Lapse(G.model_for(S.step_scene(h, 0.49, STEP['length'])), MEDIA / '5-08_step_ascent.mp4', speed=5.0, t_skip=SPAWN_S,
                  distance=1.5, azimuth=90, elevation=-8)
    r, _ = step_trial(h, 0.49, rec=rec, down=False)
    meas, out = G.finish(rec, None, None, HERE, dict(speed=5.0, h_m=h, up=r['up'], ascent_success=r['ascent_success']))
    return meas, out


@task('5.15-video')
def v515():
    """The staircase attempt at the design riser of 5.15, 8x speed."""
    res = json.loads((RES / '5.15.json').read_text())['measured']
    h = res['design_value_m']
    scene, _, _ = course_scene('stairs4', h)
    rec = G.Lapse(G.model_for(scene), MEDIA / '5-15_stairs.mp4', speed=8.0, t_skip=SPAWN_S, distance=1.7, azimuth=90, elevation=-8)
    import fix_5_14
    with fix_5_14.edge():
        r, _ = course_trial('stairs4', h, rec=rec)
    meas, out = G.finish(rec, None, None, HERE, dict(speed=8.0, riser_m=h, outcome=r['outcome'], completed=r['completed']))
    return meas, out


if __name__ == '__main__':
    ids = [k for k in TASKS if '-' not in k] if sys.argv[1:] == ['all'] else sys.argv[1:]
    if not ids or any(i not in TASKS for i in ids):
        raise SystemExit(f'usage: python run.py <task-id>|all   ids: {" ".join(TASKS)}')
    for i in ids:
        run(i)
