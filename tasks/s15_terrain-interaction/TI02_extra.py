"""TI02 diagnostic outside the acceptance draw: the same walk at 15 and 20 deg (the top of the spec and the 5.04 ceiling).
Writes results/TI02_extra.json. Not a check."""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402
import task_TI02 as t  # noqa: E402

S5 = ti.stage('s05_terrain')
out = []
for a in (15.0, 20.0):
    r, log, *_ = S5.walk(S5.G.side_scene(a), t.X_GOAL, T=S5.SIDE_T)
    dz, w, pred = t.spread(log, a)
    r = S5.slim(r)
    out.append(dict(angle_deg=a, foot_z_spread_m=dz, foot_y_track_m=w, w_tan_theta_m=pred, **r))
    print(a, r['outcome'], round(dz, 4), round(pred, 4), round(r['max_roll_error_deg'], 3), round(r['max_stance_slip_m'], 4), round(abs(r['lateral_drift_m']) / r['distance_m'], 4), flush=True)
(HERE / 'results' / 'TI02_extra.json').write_text(json.dumps(out, indent=1, default=float) + '\n')
