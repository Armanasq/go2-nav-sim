"""FR12 ablations on the tuning seeds 0 to 2 (not the held-out seeds): one monitor setting changed at a time. Writes
results/FR12_ablation.json. usage: python FR12_ablation.py   (no rendering)"""
import json, pathlib, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR12 as T
ACC = json.loads((HERE / 'acceptance.json').read_text())['FR12']
base = {k: getattr(T, k) for k in ('TILT_MIN_DEG', 'TAU_CAP', 'FILTER_INNER', 'KP_HOLD', 'HOLD_IN', 'MARGIN')}
VARIANTS = {'baseline': {}, 'tilt 20 deg': dict(TILT_MIN_DEG=20.0), 'tilt 45 deg': dict(TILT_MIN_DEG=45.0),
            'no torque cap': dict(TAU_CAP=1.0), 'raw accelerometer in the roll': dict(FILTER_INNER=False),
            'hold 10 N m/rad, target at the stop posture': dict(KP_HOLD=10.0, HOLD_IN=0.0), 'frames 0.03 rad from limits': dict(MARGIN=0.03)}
out = {}
for name, kw in VARIANTS.items():
    for k, v in {**base, **kw}.items():
        setattr(T, k, v)
    rows = []
    for s in ACC['tuning_seeds']:
        o, f = T.one(s, ACC['conditions'], True), T.one(s, ACC['conditions'], False)
        rows.append(dict(seed=s, box=f"{o['status']}:{o['reason']}", stop=o['metrics']['stop_t'], box_limit_samples=o['metrics']['n_limit_samples'],
                         box_peak_tau=round(o['metrics']['peak_torque_frac'], 3), hold_speed=o['metrics']['speed_after_1s'],
                         tau_after=o['metrics']['torque_after_stop'], free=f['status'],
                         free_peak_tau=round(f['metrics']['peak_torque_frac'], 3), free_s=f['metrics']['recovery_s']))
    out[name] = rows
    print(name, [(r['box'], r['box_limit_samples'], r['box_peak_tau'], None if r['hold_speed'] is None else round(r['hold_speed'], 3), r['free']) for r in rows], flush=True)
(HERE / 'results' / 'FR12_ablation.json').write_text(json.dumps(out, indent=1, default=float) + '\n')
