#!/usr/bin/env python3
"""9.10 repeat runs: N kidnap runs (rooms, leg 1 steering on AMCL, teleport, global reinit, turn), each on a fresh stack.
usage: /usr/bin/python3 fix_9_10.py <tag> <N> [params-name] [--walk]   params/<params-name>.yaml (default amcl)
-> results/9.10_<tag>.json, logs results/runs/9.10_<tag>K.csv. Map and fit: results/9.10_map/ (copy of the 9.04 rooms map).
--walk uses fix_9_10_loc.py (translate after the reset) instead of loc.py kidnap."""
import json, os, sys
import numpy as np
import run as R

args = [a for a in sys.argv[1:] if not a.startswith('--')]
tag, n = args[0], int(args[1])
pname = args[2] if len(args) > 2 else 'amcl'
loc = 'fix_9_10_loc.py' if '--walk' in sys.argv else 'loc.py'
os.environ.setdefault('FIXLOGS', '/tmp/fix_77/logs')
MAP = R.RES / '9.10_map'
fit = json.loads((MAP / 'rooms_score.json').read_text())['fit']
to = R.ACC['9.10']['to']
out = R.RES / f'9.10_{tag}.json'
res = []
for k in range(1, n + 1):
    name = f'9.10_{tag}{k}'
    R.sh(f'bash fix_9_10_up.sh loc rooms {MAP}/rooms.yaml', timeout=600, env={'AMCL_PARAMS': str(R.HERE / f'params/{pname}.yaml')})
    R.init(fit)
    R.drive('rooms', f'{name}_drive', '--legs 1 --steer slam')
    rc, o = R.sh(f'{R.PY} {loc} kidnap --miw {" ".join(map(str, fit))} --to {" ".join(map(str, to))} --out {R.RUNS}/{name}.csv' + (' --wander' if '--wander' in sys.argv else ''), timeout=600)
    R.stop()
    import csv
    rows = list(csv.DictReader(open(R.RUNS / f'{name}.csv')))
    col = lambda *c: np.array([[float(r[x]) for x in c] for r in rows])
    t, ph = col('t')[:, 0], np.array([r['phase'] for r in rows])
    e, h, ok = R.A.pose_errors(R.A.apply(fit, col('est_x', 'est_y', 'est_yaw')), col('gt_x', 'gt_y', 'gt_yaw'))
    t, ph = t[ok] - t[ok][0], ph[ok]
    last = lambda p: (round(float(e[ph == p][-1]), 3), round(float(h[ph == p][-1]), 1)) if np.any(ph == p) else (None, None)
    rec = np.flatnonzero((ph == 'recover') | (ph == 'settle'))
    good = rec[e[rec] <= 0.30]
    m = dict(before_m=last('before')[0], after_kidnap_m=last('after')[0], recovered_m=last('settle')[0], recovered_deg=last('settle')[1],
             first_within_030_s=round(float(t[good[0]] - t[rec[0]]), 1) if len(good) else None)
    m['passed'] = bool(m['before_m'] <= 0.15 and m['recovered_m'] <= 0.30)
    res.append(dict(name=name, **m)); print(m, flush=True)
    json.dump(dict(tag=tag, params=pname, loc=loc, runs=res, passed=sum(x['passed'] for x in res), n=len(res)), open(out, 'w'), indent=1)
