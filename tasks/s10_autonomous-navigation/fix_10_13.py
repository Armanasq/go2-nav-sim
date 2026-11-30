#!/usr/bin/env python3
"""10.13 patrol, repeated on fresh stacks with its own logs, and a map choice.
usage: python3 fix_10_13.py <filled|outline> <n_runs> <tag>     -> results/10.13_fix_<tag>.json, results/runs/10.13f_<tag>_<k>_*
filled = src/go2_nav_sim/maps/arena.yaml (as 10.13 before); outline = params/10.13_arena_outline.yaml (obstacle interiors unknown).
Per run: tree log, true track, AMCL-vs-true track (fix_10_13_track.py), Nav2 warnings. Same tree, same Nav2 parameters."""
import json, pathlib, re, signal, subprocess, sys, time
import run as R

MAPS = {'filled': R.ROOT / 'src/go2_nav_sim/maps/arena.yaml', 'outline': R.HERE / 'params/10.13_arena_outline.yaml'}
L = R.HERE / 'logs/10.13'


def one(kind, tag, k):
    base = R.RUNS / f'10.13f_{tag}_{k}'
    rc, out = R.sh(f'bash {R.HERE}/fix_10_13_up.sh {R.ARENA[0]} {MAPS[kind]}', env={'NAV': '0'})
    if rc:
        R.sh('bash scripts/stop.sh'); return dict(ok=False, error='stack ' + out[-200:])
    p = R.launch_bg(f'ros2 launch {R.HERE}/params/10.13_nav_bt.launch.py map:={MAPS[kind]} bt_xml:={R.P13}/trees/patrol.xml', L / 'nav_bt.log', 2)
    bt = open(f'{base}_bt.log', 'w')
    procs = [subprocess.Popen([R.PY, str(R.P13 / 'bt_log.py'), '--gt', f'{base}_gt.csv'], cwd=R.ROOT, stdout=bt, stderr=subprocess.STDOUT, start_new_session=True),
             subprocess.Popen([R.PY, str(R.HERE / 'fix_10_13_track.py'), f'{base}_track.csv'], cwd=R.ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)]
    rc, txt = R.sh(f'{R.PY} src/go2_nav_sim/scripts/go_to_goal.py -4.5 -3.5 -2.03', timeout=900)
    time.sleep(2)
    for q in procs:
        q.send_signal(signal.SIGINT)
    for q in procs:
        q.wait(timeout=20)
    bt.close()
    warn = [l for l in (L / 'nav_bt.log').read_text(errors='replace').splitlines() if '[WARN]' in l or '[ERROR]' in l]
    pathlib.Path(f'{base}_nav_warnings.log').write_text('\n'.join(warn) + '\n')
    R.end_bg(p)
    log = pathlib.Path(f'{base}_bt.log').read_text()
    res = re.search(r'RESULT (\S+)\s+sim_time ([\d.]+) s\s+ground-truth final error ([\d.]+) m', txt)
    ev = re.findall(r'^\s*([\d.]+)\s+(Leg\w+|At\w+|Repeat)\s+RUNNING\s+-> (\w+)', log, re.M)
    err = [float(l.split(',')[-1]) for l in pathlib.Path(f'{base}_track.csv').read_text().splitlines()[1:]]
    r = dict(go_to_goal=res.group(0) if res else txt[-300:], last_events=[' '.join(x) for x in ev[-2:]],
             amcl_err_max_m=max(err, default=None), amcl_err_rms_m=round((sum(e * e for e in err) / len(err)) ** .5, 3) if err else None,
             nav_warnings=len(warn), patrol_succeeded=any(n == 'Repeat' and s == 'SUCCESS' for _, n, s in ev) and bool(res and res.group(1) == 'SUCCEEDED'),
             sim_time_s=float(res.group(2)) if res else None, final_error_m=float(res.group(3)) if res else None)
    r['ok'] = r['patrol_succeeded'] and r['final_error_m'] is not None and r['final_error_m'] <= R.ACC['_common']['final_error_m']
    return r


if __name__ == '__main__':
    kind, n, tag = sys.argv[1], int(sys.argv[2]), sys.argv[3]
    R.RUNS.mkdir(parents=True, exist_ok=True); L.mkdir(parents=True, exist_ok=True)
    out, runs = R.RES / f'10.13_fix_{tag}.json', []
    for k in range(n):
        r = one(kind, tag, k); runs.append(r)
        print(f'{kind} run {k}: ok={r["ok"]} {r.get("go_to_goal")} amcl max {r.get("amcl_err_max_m")} rms {r.get("amcl_err_rms_m")} warn {r.get("nav_warnings")}', flush=True)
        out.write_text(json.dumps(dict(map=kind, n=n, passed=sum(x['ok'] for x in runs), runs=runs, date=time.strftime('%Y-%m-%d %H:%M')), indent=1))
