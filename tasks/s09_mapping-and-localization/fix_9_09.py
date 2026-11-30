#!/usr/bin/env python3
"""9.09 repeat runs: N localisation runs of the rooms route steering on AMCL, each on a fresh stack.
usage: /usr/bin/python3 fix_9_09.py <tag> <N> [params-name]   params/<params-name>.yaml (default 9.09_amcl)
-> results/9.09_<tag>.json, logs results/runs/9.09_<tag>K.csv. Uses the rooms map and fit copied to results/9.09_map/ and
fix_9_09_up.sh (up.sh with its logs in $FIXLOGS and the AMCL parameter file in $AMCL_PARAMS)."""
import json, os, sys
import numpy as np
import run as R

tag, n = sys.argv[1], int(sys.argv[2])
pname = sys.argv[3] if len(sys.argv) > 3 else '9.09_amcl'
os.environ.setdefault('FIXLOGS', '/tmp/fix_76/logs')
MAP = R.RES / '9.09_map'
fit = json.loads((MAP / 'rooms_score.json').read_text())['fit']
per_run = R.ACC['9.09']['checks']
out = R.RES / f'9.09_{tag}.json'
res = []
for k in range(1, n + 1):
    name = f'9.09_{tag}{k}'
    R.sh(f'bash fix_9_09_up.sh loc rooms {MAP}/rooms.yaml', timeout=600, env={'AMCL_PARAMS': str(R.HERE / f'params/{pname}.yaml')})
    R.init(fit)
    R.drive('rooms', name, '--steer slam')
    R.stop()
    log, e, h, ok = R.amcl_errors(name, fit)
    m = dict(timeouts=len({l for l, p in zip(log['leg'], log['phase']) if p == 'timeout'}),
             amcl_rmse_m=round(float(np.sqrt(np.mean(e ** 2))), 4), amcl_max_m=round(float(e.max()), 4),
             amcl_max_deg=round(float(h.max()), 2), end_m=round(float(e[-1]), 4), sim_time_s=round(float(log['t'][-1]), 1))
    m['passed'] = all(R.check(per_run, m).values())
    res.append(dict(name=name, **m)); print(m, flush=True)
    json.dump(dict(tag=tag, params=pname, runs=res, passed=sum(x['passed'] for x in res), n=len(res)), open(out, 'w'), indent=1)
