"""TI07 probe of the foothold-reachability rule, outside acceptance: the widest drawn gap (0.14 m) and two beyond it, one at the
rule limit g_max = L_FAR - 2 EDGE = 0.16 m and one past it. Writes results/TI07_probe.json. Run alone (no render)."""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

S5 = ti.stage('s05_terrain')
out = []
for w in (0.14, 0.155, 0.16, 0.18):
    r, _ = S5.course_trial('gap', w)
    keep = ('outcome', 'completed', 'max_roll_error_deg', 'max_pitch_error_deg', 'max_torque_fraction', 'max_stance_slip_m',
            'min_edge_clearance_m', 'min_landing_edge_distance_m')
    out.append(dict(value_m=w, **{k: r.get(k) for k in keep}))
    print(out[-1], flush=True)
(HERE / 'results' / 'TI07_probe.json').write_text(json.dumps(out, indent=1))
