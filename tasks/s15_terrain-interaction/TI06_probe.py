"""TI06 probe (not part of the acceptance): the top of the drawn range and above it, 55, 60, 65 and 70 mm, same function as the task.
.venv-modules/bin/python tasks/s15_terrain-interaction/TI06_probe.py   -> results/TI06_probe.json"""
import json
import pathlib
import sys
from multiprocessing import Pool

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

KEYS = ('outcome', 'completed', 'max_roll_error_deg', 'max_pitch_error_deg', 'max_torque_fraction', 'max_stance_slip_m',
        'n_other_contacts_max', 'min_edge_clearance_m', 'min_landing_edge_distance_m')


def one(v):
    r, _ = ti.stage('s05_terrain').course_trial('obstacle', v)
    return dict(value_m=v, **{k: r.get(k) for k in KEYS})


if __name__ == '__main__':
    vs = (0.055, 0.060, 0.065, 0.070)
    with Pool(4) as p:
        rows = p.map(one, vs)
    json.dump(rows, open(HERE / 'results' / 'TI06_probe.json', 'w'), indent=1)
    for r in rows:
        print(r)
