"""FR07 ablations on the tuning seeds: get-up time and PD gain. Writes results/FR07_ablation.json."""
import json, pathlib, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent; sys.path.insert(0, str(HERE))
import task_FR07 as T  # noqa: E402
import sim, scenes as S  # noqa: E402
acc = json.loads((HERE / 'acceptance.json').read_text())['FR07']
out = []
for t_up, kp, kd in [(2.0, 120, 3), (2.0, 60, 2), (1.0, 120, 3), (0.5, 120, 3), (0.25, 120, 3)]:
    T.T_UP = t_up
    row = dict(T_UP=t_up, kp=kp, kd=kd, seeds=[])
    for s in acc['tuning_seeds']:
        r = T.trial(s, acc, kp=kp, kd=kd); m = r['metrics']
        row['seeds'].append(dict(seed=s, status=m['status'], getup=m['getup_status'], recovery_s=m['recovery_s'], peak_torque_frac=m['peak_torque_frac'],
                                 final_height_m=m['final_height_m'], hold_max_tilt_deg=m['hold_max_tilt_deg'], refall=m['refall'],
                                 reason=m['reason']))
    out.append(row); print(row['T_UP'], kp, [(x['status'], round(x['peak_torque_frac'], 2), round(x['recovery_s'], 2), x['reason'][:30]) for x in row['seeds']], flush=True)
(HERE / 'results' / 'FR07_ablation.json').write_text(json.dumps(out, indent=1, default=float))
