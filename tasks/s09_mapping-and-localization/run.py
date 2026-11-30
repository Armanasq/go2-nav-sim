#!/usr/bin/env python3
"""Stage 9 acceptance tests. Each task starts the stack it needs with up.sh and stops it at the end.
usage: /usr/bin/python3 run.py <task-id>|all [--rescore]          e.g. /usr/bin/python3 run.py 9.02
Writes results/<id>.json, logs to results/runs/, maps to results/maps/, figures to figures/. Thresholds: acceptance.json.
9.05 and 9.06 score the latest rooms mapping run (the one 9.04 makes) and make it only when it is missing; 9.07 to 9.10
localise on the map that run saved.
--rescore scores the existing logs and maps again without the simulator."""
import csv, json, math, os, pathlib, subprocess, sys, time

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analysis as A  # noqa: E402
import compare_9_11  # noqa: E402

ACC = json.loads((HERE / 'acceptance.json').read_text())
RES, RUNS, MAPS = HERE / 'results', HERE / 'results/runs', HERE / 'results/maps'
PY = '/usr/bin/python3'
RESCORE = '--rescore' in sys.argv
TASKS = {}


def task(*ids):
    def wrap(f):
        for i in ids:
            TASKS[i] = f
        return f
    return wrap


def sh(cmd, timeout=1800, env=None):
    print(f'  $ {cmd}', flush=True)
    p = subprocess.run(cmd, shell=True, cwd=HERE, capture_output=True, text=True, timeout=timeout,
                       env={**os.environ, **(env or {})}, executable='/bin/bash')
    return p.returncode, p.stdout + p.stderr


def up(mode, world, map_='', odom='lidar', slam_args=''):
    for _ in range(2):
        rc, out = sh(f'bash up.sh {mode} {world} {map_}', timeout=600, env={'ODOM': odom, 'SLAM_ARGS': slam_args})
        if rc == 0:
            return
        print(out[-600:])
    sys.exit(f'stack did not come up: {mode} {world}')


def stop():
    sh('bash ../../scripts/stop.sh')


def drive(world, name, *args):
    rc, out = sh(f'{PY} drive.py {world} --name {name} {" ".join(args)}', timeout=2400)
    print('\n'.join('    ' + l.split(']: ')[-1] for l in out.splitlines() if 'waypoint' in l or 'start at' in l))


def mapping_run(world, name, odom='lidar', slam_args=''):
    """Map a world: slam_toolbox in mapping mode, walk its route, save the map, keep the live /map for 9.06."""
    if RESCORE:
        return
    up('map', world, odom=odom, slam_args=slam_args)
    drive(world, name)
    # --free 0.19: with the default 0.25 map_server reloads the unknown cells (grey 205, occupancy 0.196) as free (9.07)
    sh(f'ros2 run nav2_map_server map_saver_cli -f {MAPS / name} --free 0.19 --ros-args -p use_sim_time:=true', timeout=120)
    sh(f'{PY} loc.py grab-map {RUNS / name}_live.npz', timeout=120)
    stop()


def score_mapping(world, name):
    """Track errors of slam_toolbox and /odom against the truth, and the saved map against the true map."""
    log = A.load_log(RUNS / f'{name}.csv')
    anc = A.anchor(log['gt'], log['est'])
    e, h, _ = A.pose_errors(A.apply(anc, log['est']), log['gt'])
    eo, ho, _ = A.pose_errors(A.apply(A.anchor(log['gt'], log['odom']), log['odom']), log['gt'])
    sm = A.score_map(world, MAPS / f'{name}.yaml', anc)
    walked = float(np.sum(np.hypot(*np.diff(log['gt'][:, :2], axis=0).T)))
    m = dict(timeouts=len({l for l, p in zip(log['leg'], log['phase']) if p == 'timeout'}), sim_time_s=round(float(log['t'][-1]), 1),
             walked_m=round(walked, 2), slam_rmse_m=round(float(np.sqrt(np.mean(e ** 2))), 4), slam_max_m=round(float(e.max()), 4),
             slam_end_m=round(float(e[-1]), 4), slam_end_deg=round(float(h[-1]), 2), odom_end_m=round(float(eo[-1]), 4),
             odom_end_deg=round(float(ho[-1]), 2), **{k: sm['fitted'][k] for k in ('precision_1cell', 'recall_1cell', 'dist_median_m')},
             iou_fitted=sm['fitted']['iou_occupied'], fit_shift_m=sm['fit_shift_m'], fit_failed=sm['fit_failed'], map_empty=sm['map_empty'],
             precision_placed=sm['placed']['precision_1cell'],
             recall_placed=sm['placed']['recall_1cell'], iou_placed=sm['placed']['iou_occupied'])
    if world == 'corridor':
        tr = A.truth(world)
        outline, _ = A.mapcmp.visible_outline(tr, A.mw.A)
        (w0, e0), (w1, e1) = A.end_faces(outline.astype(np.int8), tr), A.end_faces(sm['placed']['grid'], tr)
        m.update(west_end_err_m=round(w1 - w0, 3), east_end_err_m=round(e1 - e0, 3),
                 length_error_abs_m=round(abs((e1 - w1) - (e0 - w0)), 3))
    (RUNS / f'{name}_score.json').write_text(json.dumps({**m, 'fit': sm['fit'], 'anchor': [round(float(v), 4) for v in anc],
                                                         'fitted': {k: v for k, v in sm['fitted'].items() if k != 'grid'}}, indent=1))
    return m, log, anc, sm


def world_box(world):
    """x0, x1, y0, y1 around the map grid and every wall, 0.3 m margin: a wall on the grid border stays in view (9.01, 9.11)."""
    x0, x1, y0, y1 = A.mw.grid_bounds(world)
    R = np.array(A.mw.WORLDS[world]['rects'])
    return (min(x0, *(R[:, 0] - R[:, 2] / 2)) - 0.3, max(x1, *(R[:, 0] + R[:, 2] / 2)) + 0.3,
            min(y0, *(R[:, 1] - R[:, 3] / 2)) - 0.3, max(y1, *(R[:, 1] + R[:, 3] / 2)) + 0.3)


def draw_mapping(tid, world, log, anc, sm, title):
    """The saved map on the true walls with the three tracks. When the true path leaves the map by more than 0.5 m (9.01),
    a second panel shows the whole walk, so the first one can stay on the map."""
    box = world_box(world)
    (gx0, gy0), (gx1, gy1) = log['gt'][:, :2].min(0) - 0.3, log['gt'][:, :2].max(0) + 0.3
    wide = gx0 < box[0] - 0.5 or gx1 > box[1] + 0.5 or gy0 < box[2] - 0.5 or gy1 > box[3] + 0.5
    lims = [box] + ([(min(box[0], gx0), max(box[1], gx1), min(box[2], gy0), max(box[3], gy1))] if wide else [])
    h = 9 * (box[3] - box[2]) / (box[1] - box[0]) + 1.0
    fig, axes = A.plt.subplots(1, len(lims), figsize=(9 * len(lims), max(h, 5.5) if wide else h), squeeze=False)
    for ax, (a0, a1, b0, b1) in zip(axes[0], lims):
        A.draw_world(ax, world)
        A.draw_map(ax, world, sm['fitted']['grid'])
        ax.plot(*log['gt'][:, :2].T, color=A.GT, lw=2.2, label='ground truth')
        ax.plot(*A.apply(A.anchor(log['gt'], log['odom']), log['odom'])[:, :2].T, color=A.ODOM, lw=1, label='/odom')
        ax.plot(*A.apply(anc, log['est'])[:, :2].T, color=A.EST, lw=1, ls='--', label='slam_toolbox')
        ax.set_xlim(a0, a1); ax.set_ylim(b0, b1)
        ax.legend(loc='best', fontsize=8)
    axes[0, 0].set_title(title, fontsize=10)
    if wide:
        axes[0, 1].set_title('the whole walk; grey frame: the left panel', fontsize=10)
        axes[0, 1].add_patch(A.plt.Rectangle((box[0], box[2]), box[1] - box[0], box[3] - box[2], fill=False, ec='0.5', lw=0.8))
    fig.tight_layout()
    return A.save(fig, f'{tid}_{world}.png')


def check(checks, m):
    return {k: (v := m.get(k)) is not None and (v <= c['max'] if 'max' in c else v >= c['min'] if 'min' in c else v == c['equals'])
            for k, c in checks.items()}


def judge(tid, m, command):
    checks = ACC[tid]['checks']
    verdicts = check(checks, m)
    text = '; '.join(f"{k} {'<=' if 'max' in c else '>=' if 'min' in c else '=='} {c.get('max', c.get('min', c.get('equals')))}"
                     for k, c in checks.items())
    status = 'verified' if all(verdicts.values()) else 'failed'
    out = dict(id=tid, status=status, metrics=m, acceptance=text, checks=verdicts, command=command)
    rl = m.get('runs') or m.get('run_list')
    if rl:
        pooled(tid, out, sum(r['passed'] for r in rl), len(rl))
    status = out['status']
    (RES / f'{tid}.json').write_text(json.dumps(out, indent=1))
    print(f'{tid} {status}: ' + ', '.join(f'{k}={m.get(k)}' for k in checks), flush=True)
    return status


def pooled(tid, out, passed, runs):
    """A repeated test is judged on every batch on record (curriculum/spec.md: a flaky task is failed, with its pass count).
    results/pooled.json holds the batches per task id since its code last changed; this invocation's batch is added unless
    --rescore (the same logs again). verified only when every run on record passed. A task without an entry is left alone."""
    f = RES / 'pooled.json'
    P = json.loads(f.read_text()) if f.exists() else {}
    if tid not in P:
        return
    B = P[tid]['batches']
    if not RESCORE:
        B.append(dict(passed=passed, runs=runs, source=f'results/{tid}.json of run.py {tid}, {time.strftime("%Y-%m-%d %H:%M")}'))
        f.write_text(json.dumps(P, indent=1) + '\n')
    k, n = sum(b['passed'] for b in B), sum(b['runs'] for b in B)
    out.update(pooled_passed=k, pooled_runs=n, flaky=0 < k < n, status=out['status'] if k == n else 'failed')


@task('9.01', '9.02', '9.03', '9.04')
def map_world(tid):
    if tid == '9.01':                               # own stack: params/9.01_slam.yaml, fix_9_01_odom.py, fix_9_01_map.py
        import fix_9_01
        return fix_9_01.run_task(tid)
    if tid == '9.04':                               # own stack and parameters: params/9.04_slam.yaml, fix_9_04.py (10 runs)
        import fix_9_04
        return fix_9_04.run_task(tid)
    world = ACC[tid]['world']
    mapping_run(world, world)
    m, log, anc, sm = score_mapping(world, world)
    draw_mapping(tid, world, log, anc, sm, f'{tid} {world}: rigid fit failed, saved map placed by the run\'s anchor' if m['fit_failed'] else
                 f'{tid} {world}: saved map after the rigid fit (moved {m["fit_shift_m"]:.2f} m), '
                 f'precision {m["precision_1cell"]:.2f}, recall {m["recall_1cell"]:.2f}')
    if world == 'one_wall':                         # the same walk on ground-truth odometry: is it the mapper or the odometry?
        mapping_run(world, 'one_wall_gtodom', odom='gt')
        g, glog, ganc, gsm = score_mapping(world, 'one_wall_gtodom')
        keys = ('timeouts', 'slam_rmse_m', 'slam_end_m', 'precision_1cell', 'recall_1cell', 'fit_shift_m', 'fit_failed', 'map_empty')
        m['with_gt_odom'] = {k: g[k] for k in keys}
        draw_mapping('9.01_gtodom', world, glog, ganc, gsm, '9.01 on ground-truth odometry: ' + ('rigid fit failed' if g['fit_failed'] else
                     f'precision {g["precision_1cell"]:.2f}, recall {g["recall_1cell"]:.2f}'))
        mapping_run(world, 'one_wall_gtodom_nomatch', odom='gt', slam_args='-p use_scan_matching:=false')   # and without scan matching
        n = score_mapping(world, 'one_wall_gtodom_nomatch')[0]
        m['with_gt_odom_no_scan_matching'] = {k: n[k] for k in keys}
    runs = ACC[tid].get('runs', 1)                  # the same mapping run repeated; run 1 (named after the world) feeds 9.05-9.11
    if runs > 1:
        per_run = {k: c for k, c in ACC[tid]['checks'].items() if k != 'pass_rate'}
        m['runs'] = []
        for name in [world] + [f'{world}_{i}' for i in range(2, runs + 1)]:
            if name != world:
                mapping_run(world, name)
            r = m if name == world else score_mapping(world, name)[0]
            m['runs'].append(dict(name=name, passed=all(check(per_run, r).values()), **{k: r[k] for k in per_run}))
        m['pass_rate'] = round(sum(r['passed'] for r in m['runs']) / runs, 3)
    return judge(tid, m, f'python3 run.py {tid}  (up.sh map {world}; drive.py {world}; map_saver_cli)')


def rooms_run():
    if not (RUNS / 'rooms.csv').exists() or not (MAPS / 'rooms.yaml').exists():
        mapping_run('rooms', 'rooms')
    return score_mapping('rooms', 'rooms')


@task('9.05')
def loop_closure(tid):
    m, log, anc, sm = rooms_run()
    c = A.corrections(log['odom'], log['est'])
    e, h, ok = A.pose_errors(A.apply(anc, log['est']), log['gt'])
    eo, ho, _ = A.pose_errors(A.apply(A.anchor(log['gt'], log['odom']), log['odom']), log['gt'])
    ret = log['t'][np.flatnonzero(log['leg'] >= 10)[0]]          # leg 10 = the turn at the far end (waypoint 5): the return
    out = {k: m[k] for k in ('slam_end_m', 'slam_end_deg', 'odom_end_m', 'odom_end_deg', 'slam_rmse_m', 'walked_m')}
    out.update(slam_max_deg=round(float(h.max()), 2), odom_max_deg=round(float(ho.max()), 2), odom_max_m=round(float(eo.max()), 4),
               return_at_s=round(float(ret), 1),
               map_to_odom_yaw_end_deg=round(float(np.degrees(c[-1, 2] - c[np.flatnonzero(ok)[0], 2])), 2))
    fig, (a1, a2) = A.plt.subplots(2, 1, figsize=(9, 5.5), sharex=True)
    a1.plot(log['t'], ho, color=A.ODOM, lw=1, label='/odom'); a1.plot(log['t'][ok], h, color=A.EST, lw=1, label='slam_toolbox')
    a1.set_ylabel('heading error (deg)'); a1.legend(fontsize=8)
    a2.plot(log['t'], eo, color=A.ODOM, lw=1); a2.plot(log['t'][ok], e, color=A.EST, lw=1)
    a2.set_ylabel('position error (m)'); a2.set_xlabel('simulated time (s)')
    for ax in (a1, a2):
        ax.axvline(ret, color='0.5', ls=':')
    a1.text(ret, a1.get_ylim()[1] * 0.85, ' return starts', fontsize=8)
    a1.set_title(f'{tid}: rooms run against the truth; TF map -> odom turned {out["map_to_odom_yaw_end_deg"]:.1f} deg to '
                 'cancel the /odom heading drift', fontsize=9)
    fig.tight_layout(); A.save(fig, f'{tid}_correction.png')
    return judge(tid, out, 'python3 run.py 9.05  (scores the 9.04 run: results/runs/rooms.csv)')


def trinary(cells):
    """/map values -> -1 unknown, 0 free, 1 occupied, with the thresholds the map is saved with (occupied >= 65, free <= 19)."""
    out = np.full(cells.shape, A.mapcmp.UNKNOWN, np.int8)
    out[(cells >= 0) & (cells <= 19)] = A.mapcmp.FREE
    out[cells >= 65] = A.mapcmp.OCC
    return out


@task('9.06')
def save_map(tid):
    rooms_run()
    saved = A.mapcmp.load(MAPS / 'rooms.yaml')
    live = np.load(RUNS / 'rooms_live.npz')
    same = saved[0].shape == live['cells'].shape
    m = dict(files_written=(MAPS / 'rooms.yaml').exists() and (MAPS / 'rooms.pgm').exists(), resolution_m=round(saved[1], 4),
             shape=list(saved[0].shape), live_shape=list(live['cells'].shape),
             saved_vs_live=round(float(np.mean(saved[0] == trinary(live['cells']))), 5) if same else 0.0,
             origin_diff_m=round(float(np.hypot(*(saved[2] - live['origin']))), 6),
             cells={k: int(np.sum(saved[0] == v)) for k, v in (('occupied', 1), ('free', 0), ('unknown', -1))},
             pgm_bytes=(MAPS / 'rooms.pgm').stat().st_size)
    return judge(tid, m, f'ros2 run nav2_map_server map_saver_cli -f {MAPS.relative_to(HERE)}/rooms --free 0.19  (end of the 9.04 run), '
                 'compared with /map grabbed by loc.py grab-map')


def loc_up():
    rooms_run()
    fit = json.loads((RUNS / 'rooms_score.json').read_text())['fit']
    if fit is None:
        raise RuntimeError('the rooms map has no rigid fit (9.04), so the map frame is not known in the world')
    if not RESCORE:
        up('loc', 'rooms', str(MAPS / 'rooms.yaml'))
    return fit


def init(fit, offset=(0, 0, 0)):
    rc, out = sh(f'{PY} loc.py init --miw {" ".join(map(str, fit))} --offset {" ".join(map(str, offset))}', timeout=120)
    print('    ' + out.strip().splitlines()[-1])


@task('9.07')
def reload(tid):
    loc_up()
    if not RESCORE:
        sh(f'{PY} loc.py grab-map {RUNS}/rooms_reloaded.npz', timeout=120)
        stop()
    saved, back = A.mapcmp.load(MAPS / 'rooms.yaml'), np.load(RUNS / 'rooms_reloaded.npz')
    same = saved[0].shape == back['cells'].shape
    m = dict(same_shape=same, reload_vs_file=round(float(np.mean(saved[0] == trinary(back['cells']))), 6) if same else 0.0,
             origin_diff_m=float(np.hypot(*(saved[2] - back['origin']))), resolution_m=round(float(back['res']), 4))
    return judge(tid, m, 'up.sh loc rooms results/maps/rooms.yaml (map_server); loc.py grab-map')


def amcl_errors(name, fit):
    log = A.load_log(RUNS / f'{name}.csv')
    e, h, ok = A.pose_errors(A.apply(fit, log['est']), log['gt'])
    return log, e, h, ok


def draw_errors(tid, t, e, h, title, marks=()):
    fig, (a1, a2) = A.plt.subplots(2, 1, figsize=(9, 5), sharex=True)
    a1.plot(t, e, color=A.EST); a1.set_ylabel('AMCL position error (m)')
    a2.plot(t, h, color=A.EST); a2.set_ylabel('heading error (deg)'); a2.set_xlabel('t (s)')
    for x, label in marks:
        for ax in (a1, a2):
            ax.axvline(x, color='0.5', ls=':')
        a1.text(x, a1.get_ylim()[1] * 0.9, ' ' + label, fontsize=8)
    a1.set_title(title, fontsize=9); fig.tight_layout()
    return A.save(fig, f'{tid}_error.png')


@task('9.08')
def localise(tid):
    fit = loc_up()
    if not RESCORE:
        init(fit, ACC[tid]['offset'])
        drive('rooms', tid, '--legs 2 --steer odom')
        stop()
    log, e, h, ok = amcl_errors(tid, fit)
    t = log['t'][ok]
    above = np.flatnonzero(e > 0.15)                          # converged = the error stays below 0.15 m from then on
    conv = None if len(above) and above[-1] == len(t) - 1 else round(float(t[above[-1] + 1] - t[0]), 1) if len(above) else 0.0
    m = dict(initial_m=round(float(e[0]), 3), initial_deg=round(float(h[0]), 2), final_m=round(float(e[-1]), 4),
             final_deg=round(float(h[-1]), 2), converged_after_s=conv,
             walked_m=round(float(np.sum(np.hypot(*np.diff(log['gt'][:, :2], axis=0).T))), 2))
    draw_errors(tid, t, e, h, f'{tid}: AMCL started {e[0]:.2f} m and {h[0]:.0f} deg off, steering on /odom; error at the end {e[-1]:.3f} m')
    return judge(tid, m, f'python3 run.py 9.08  (up.sh loc rooms; loc.py init --offset {ACC[tid]["offset"]}; drive.py rooms --legs 2 --steer odom)')


@task('9.09')
def keep_localised(tid):
    # AMCL with motion noise from the measured odometry error (params/9.09_amcl.yaml), on the rooms map kept in results/9.09_map/
    fit = json.loads((RES / '9.09_map/rooms_score.json').read_text())['fit']
    if not RESCORE:
        for _ in range(2):
            rc, out = sh(f'bash fix_9_09_up.sh loc rooms {RES}/9.09_map/rooms.yaml', timeout=600,
                         env={'AMCL_PARAMS': str(HERE / 'params/9.09_amcl.yaml'), 'FIXLOGS': str(HERE / 'logs')})
            if rc == 0:
                break
        else:
            sys.exit('stack did not come up: loc rooms')
        init(fit)
        drive('rooms', tid, '--steer slam')
        stop()
    log, e, h, ok = amcl_errors(tid, fit)
    m = dict(timeouts=len({l for l, p in zip(log['leg'], log['phase']) if p == 'timeout'}),
             amcl_rmse_m=round(float(np.sqrt(np.mean(e ** 2))), 4), amcl_max_m=round(float(e.max()), 4),
             amcl_max_deg=round(float(h.max()), 2), end_m=round(float(e[-1]), 4),
             walked_m=round(float(np.sum(np.hypot(*np.diff(log['gt'][:, :2], axis=0).T))), 2), sim_time_s=round(float(log['t'][-1]), 1))
    draw_errors(tid, log['t'][ok], e, h, f'{tid}: steering on AMCL through the three rooms and back; RMSE {m["amcl_rmse_m"]:.3f} m, '
                f'max {m["amcl_max_m"]:.3f} m')
    return judge(tid, m, 'python3 run.py 9.09  (fix_9_09_up.sh loc rooms with params/9.09_amcl.yaml; loc.py init; drive.py rooms --steer slam)')


@task('9.10')
def kidnapped(tid):
    # own AMCL parameters (params/9.10_amcl.yaml: beam range model, the sum over beams of the likelihood field cannot tell a pose from its mirror image)
    rooms_run()
    fit = json.loads((RUNS / 'rooms_score.json').read_text())['fit']
    if not RESCORE:
        for _ in range(2):
            rc, out = sh(f'bash fix_9_10_up.sh loc rooms {MAPS / "rooms.yaml"}', timeout=600, env={'AMCL_PARAMS': str(HERE / 'params/9.10_amcl.yaml')})
            if rc == 0:
                break
        else:
            sys.exit('stack did not come up: loc rooms (9.10)')
    to = ACC[tid]['to']
    if not RESCORE:
        init(fit)
        drive('rooms', f'{tid}_drive', '--legs 1 --steer slam')
        rc, out = sh(f'{PY} loc.py kidnap --miw {" ".join(map(str, fit))} --to {" ".join(map(str, to))} --out {RUNS}/{tid}.csv', timeout=600)
        print('\n'.join('    ' + l for l in out.strip().splitlines()[-4:]))
        stop()
    rows = list(csv.DictReader(open(RUNS / f'{tid}.csv')))
    col = lambda *k: np.array([[float(r[c]) for c in k] for r in rows])
    t, ph = col('t')[:, 0], np.array([r['phase'] for r in rows])
    e, h, ok = A.pose_errors(A.apply(fit, col('est_x', 'est_y', 'est_yaw')), col('gt_x', 'gt_y', 'gt_yaw'))
    t, ph = t[ok] - t[ok][0], ph[ok]
    last = lambda p: (round(float(e[ph == p][-1]), 3), round(float(h[ph == p][-1]), 1)) if np.any(ph == p) else (None, None)
    rec = np.flatnonzero((ph == 'recover') | (ph == 'settle'))
    good = rec[e[rec] <= 0.30]
    m = dict(before_m=last('before')[0], after_kidnap_m=last('after')[0], after_kidnap_deg=last('after')[1],
             recovered_m=last('settle')[0], recovered_deg=last('settle')[1],
             first_within_030_s=round(float(t[good[0]] - t[rec[0]]), 1) if len(good) else None, teleport_to=to)
    marks = [(t[np.flatnonzero(ph == p)[0]], lab) for p, lab in (('after', 'teleport'), ('recover', 'global reinit + turn'))
             if np.any(ph == p)]
    draw_errors(tid, t, e, h, f'{tid}: teleported {math.dist(to[:2], (-4.5, -1.5)):.1f} m; error before {m["before_m"]} m, '
                f'10 s after {m["after_kidnap_m"]} m, after relocalisation {m["recovered_m"]} m', marks)
    return judge(tid, m, f'python3 run.py 9.10  (up.sh loc rooms; drive.py --legs 1; loc.py kidnap --to {to})')


@task('9.11')
def compare(tid):
    fig, axes = A.plt.subplot_mosaic([['room', 'rooms'], ['corridor', 'corridor'], ['one_wall', 'one_wall']], figsize=(11, 10),
                                     gridspec_kw=dict(height_ratios=[3, 0.9, 1.1]))
    rows = {}
    for w, ax in axes.items():
        if not (RUNS / f'{w}_score.json').exists():
            map_world(next(k for k, v in ACC.items() if isinstance(v, dict) and v.get('world') == w))
        s = json.loads((RUNS / f'{w}_score.json').read_text())
        sm = A.score_map(w, MAPS / f'{w}.yaml', np.array(s['anchor']))
        rows[w] = dict(iou_placed=sm['placed']['iou_occupied'], iou_fitted=sm['fitted']['iou_occupied'],
                       precision_1cell_fitted=sm['fitted']['precision_1cell'], recall_1cell_fitted=sm['fitted']['recall_1cell'],
                       fit_shift_m=sm['fit_shift_m'], fit_rms_m=sm['fit_rms_m'])
        nat = compare_9_11.native_iou(w, MAPS / f'{w}.yaml', None if sm['fit'] is None else np.array(sm['fit']))
        rows[w].update(iou_native=round(float(nat['iou']), 4), precision_native=round(float(nat['precision']), 4),
                       recall_native=round(float(nat['recall']), 4), mapped_per_outline_native=round(float(nat['mapped_per_outline']), 2))
        outline, occ = A.mapcmp.visible_outline(A.truth(w), A.mw.A)[0], sm['fitted']['grid'] == A.mapcmp.OCC
        rows[w].update(mapped_per_outline=round(float(occ.sum() / outline.sum()), 2),
                       outline_hit_exactly=round(float((occ & outline).sum() / outline.sum()), 3))
        A.draw_world(ax, w); A.draw_map(ax, w, sm['fitted']['grid'])
        b = world_box(w); ax.set_xlim(b[:2]); ax.set_ylim(b[2:])
        ax.set_title(f'{w}: IoU {rows[w]["iou_native"]:.2f} on the map cells ({rows[w]["iou_fitted"]:.2f} resampled on the true cells)', fontsize=9)
    fig.tight_layout(); A.save(fig, f'{tid}_maps.png')
    m = dict(worlds=rows, min_iou_native=min(rows[w]['iou_native'] for w in ACC[tid]['worlds']),
             min_iou_fitted=min(rows[w]['iou_fitted'] for w in ACC[tid]['worlds']))
    return judge(tid, m, 'python3 run.py 9.11  (analysis.score_map on results/maps/*.yaml against worlds/*.yaml)')


if __name__ == '__main__':
    ids = [a for a in sys.argv[1:] if not a.startswith('--')]
    if not ids:
        sys.exit(__doc__)
    RUNS.mkdir(parents=True, exist_ok=True); MAPS.mkdir(parents=True, exist_ok=True)
    failed = []
    for tid in (sorted(TASKS, key=lambda k: float(k[2:])) if ids == ['all'] else ids):
        print(f'== {tid}', flush=True)
        try:
            TASKS[tid](tid)
        except (Exception, SystemExit) as e:          # one broken task must not stop the others: record it and go on
            import traceback
            err = traceback.format_exc()
            print(err, flush=True)
            if not RESCORE:
                stop()
            (RES / f'{tid}.json').write_text(json.dumps(dict(id=tid, status='failed', metrics={}, error=f'{type(e).__name__}: {e}',
                                                             traceback=err.splitlines()[-6:]), indent=1))
            failed.append(tid)
    if failed:
        print('tasks that raised: ' + ', '.join(failed), flush=True)
