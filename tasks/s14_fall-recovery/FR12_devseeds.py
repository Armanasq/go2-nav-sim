"""FR12 on dev seeds (not tuning, not held-out): the same three trials per seed. usage: FR12_devseeds.py first last"""
import json, pathlib, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR12 as T
cond = json.loads((HERE / 'acceptance.json').read_text())['FR12']['conditions']
out = []
for s in range(int(sys.argv[1]), int(sys.argv[2]) + 1):
    o, f, b = T.one(s, cond, True), T.one(s, cond, False), T.one(s, cond, True, side=-1.0)
    ch = lambda r: round(float(np.array(r['st']['curve'])[np.searchsorted(np.array(r['st']['curve'])[:, 0], 3.0), 1]), 1)
    row = dict(seed=s, box=o['status'], reason=o['reason'], stop=o['metrics']['stop_t'], change3_box=ch(o), change3_free=ch(f), change3_back=ch(b),
               free=f['status'], back=b['status'], limit=o['metrics']['n_limit_samples'], v=o['metrics']['speed_after_1s'],
               tau=max(r['metrics']['peak_torque_frac'] for r in (o, f, b)), tau_after=o['metrics']['torque_after_stop'], attempts=o['condition']['attempts'])
    print(row, flush=True); out.append(row)
(HERE / 'results' / 'FR12_devseeds.json').write_text(json.dumps(out, indent=1, default=float) + '\n')
