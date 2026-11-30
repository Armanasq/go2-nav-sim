"""5.15 experiment driver: runs the staircase with a given foothold distance EDGE (sweep behind README 5.15). The task itself uses
fix_5_14.edge() (48 mm), the same fix as 5.14.
Usage: python fix_5_15.py <EDGE_m> <h_mm,h_mm> <x_edge,x_edge> [tag]"""
import json, sys, pathlib
from multiprocessing import Pool
import numpy as np
import run as R
import lib_step as S

HERE = pathlib.Path(__file__).resolve().parent


def trial(h, x_e, edge):
    S.EDGE = edge
    sc = R.course_scene
    R.course_scene = lambda kind, v: (S.stairs_scene(4, v, R.TREAD, x_e=x_e), [x_e + k * R.TREAD for k in range(4)], 4 * v)
    r, _ = R.course_trial('stairs4', h)
    r.update(x_edge_m=x_e, edge_m=edge)
    return r


if __name__ == '__main__':
    edge = float(sys.argv[1]); hs = [float(a) / 1e3 for a in sys.argv[2].split(',')]; xs = [float(a) for a in sys.argv[3].split(',')]
    tag = sys.argv[4] if len(sys.argv) > 4 else 'trial'
    jobs = [(h, x, edge) for h in hs for x in xs]
    with Pool(min(R.WORKERS, len(jobs))) as p:
        rows = p.starmap(trial, jobs)
    keep = ('x_edge_m', 'value_m', 'outcome', 'completed', 'max_roll_error_deg', 'max_pitch_error_deg', 'max_torque_fraction', 'max_stance_slip_m',
            'n_other_contacts_max', 'min_edge_clearance_m', 'min_landing_edge_distance_m', 'max_placement_error_m', 'duration_s')
    out = [{k: r[k] for k in keep} for r in rows]
    for o in out:
        print(f"h={1e3*o['value_m']:.0f} x={o['x_edge_m']} {o['outcome']} comp={o['completed']} clr={1e3*(o['min_edge_clearance_m'] or 0):.1f} "
              f"roll={o['max_roll_error_deg']:.2f} pit={o['max_pitch_error_deg']:.2f} tq={o['max_torque_fraction']:.2f} slip={1e3*o['max_stance_slip_m']:.1f} land={1e3*o['min_landing_edge_distance_m']:.1f}")
    (R.RES / f'5.15-fix-{tag}.json').write_text(json.dumps(dict(edge_m=edge, rows=out), indent=1, default=float) + '\n')
