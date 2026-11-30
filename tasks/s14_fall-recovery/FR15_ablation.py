"""FR15 ablation on the tuning seeds (no new thresholds): which part of the restart matters? Variants by monkeypatching the two
restart ingredients of task_FR15.trial: the shifted trot clock (T.shifted) and the rate-limited command (T.profile).
Run: python tasks/s14_fall-recovery/FR15_ablation.py   -> results/FR15_ablation.json"""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR15 as T  # noqa: E402

entry = json.loads((HERE / 'acceptance.json').read_text())['FR15']
shift0, prof0 = T.shifted, T.profile
VARIANTS = {'baseline': (shift0, prof0), 'absolute clock': (lambda g, t0: g, prof0),
            'step command': (shift0, lambda seg: T.step_cmd), 'absolute clock + step command': (lambda g, t0: g, lambda seg: T.step_cmd)}
KEYS = ['max_tilt_deg', 'fwd_speed_err_mps', 'arc_yaw_rate_err_radps', 'arc_speed_err_mps', 'lat_speed_err_mps', 'contact_agreement', 'min_base_height_m']
out = {}
for name, (sh, pr) in VARIANTS.items():
    T.shifted, T.profile = sh, pr
    rows = []
    for s in entry['tuning_seeds']:
        r = T.trial(s, entry); mt = T.metrics(r)
        rows.append(dict(seed=s, fell=mt.get('fell'), **{k: mt.get(k) for k in KEYS}))
    out[name] = rows
    print(name, [(round(x['max_tilt_deg'], 1), round(x['lat_speed_err_mps'], 3), round(x['contact_agreement'], 3)) for x in rows], flush=True)
(HERE / 'results' / 'FR15_ablation.json').write_text(json.dumps(out, indent=1, default=float) + '\n')
