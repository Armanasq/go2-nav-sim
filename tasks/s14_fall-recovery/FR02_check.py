"""FR02 end-to-end check of task_FR02.simulate/finish on a seed list (tuning or development seeds only).
usage: python FR02_check.py SEED [SEED ...]"""
import json, pathlib, sys
import numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import task_FR02 as T
ac = json.load(open(pathlib.Path(__file__).parent / 'acceptance.json'))['FR02']
rows = []
for sd in map(int, sys.argv[1:]):
    row = dict(seed=sd)
    for kind in ('trot', 'tip', 'drop'):
        r = T.simulate(kind, sd, ac['conditions']); row[kind] = T.finish(r); row[kind]['end_tilt'] = float(r['tilt'][-1]); row['fs'] = r['friction_scale']
    rows.append(row)
sc = [r[k] for r in rows for k in ('trot', 'tip', 'drop')]
lat = [x for r in rows for k in ('tip', 'drop') for x in r[k]['latencies_s'] if x is not None]
print(json.dumps(dict(acc_min=min(s['accuracy'] for s in sc), acc_mean=float(np.mean([s['accuracy'] for s in sc])), missed=sum(s['n_missed'] for s in sc),
                      false=sum(s['n_false'] for s in sc), lat=(min(lat), max(lat)), sched_free_min=min(r['trot']['schedule_free_alarms'] for r in rows),
                      tips=[(r['seed'], round(r['fs'], 2), round(r['tip']['end_tilt']), round(r['tip']['accuracy'], 4)) for r in rows]), default=float))
