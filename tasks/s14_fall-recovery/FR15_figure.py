"""FR15 demonstration figure from a replay of the held-out seeds (no new numbers: the per-seed metrics are compared with results/FR15.json).
The hand-over marker uses the log time of the first walking row (log time starts at the get-up; d.time also contains the settle)."""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR15 as T  # noqa: E402

entry = json.loads((HERE / 'acceptance.json').read_text())['FR15']
saved = {p['seed']: p['metrics'] for p in json.loads((HERE / 'results' / 'FR15.json').read_text())['per_seed']}
res = []
for s in entry['heldout_seeds']:
    r = T.trial(s, entry)
    m = T.metrics(r)
    for k in ('time_to_engage_s', 'max_tilt_deg', 'lat_speed_err_mps'):
        assert abs(m[k] - saved[s][k]) < 1e-9, (s, k, m[k], saved[s][k])
    a = r['log']
    r['metrics'] = m
    r['st']['t_hand'] = float(a[a[:, 18] == 2][0, 0])
    res.append(r)
T.figure(res, entry, HERE / 'figures' / 'FR15_recovery_to_walk.png')
print('figure replayed, per-seed metrics identical to results/FR15.json')
