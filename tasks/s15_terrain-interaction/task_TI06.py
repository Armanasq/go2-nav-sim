"""TI06 cross a small obstacle. Reuses stage 5 task 5.10 (run.course_trial('obstacle', v): the foothold crawl lib_step.crawl_to over a 50 mm deep bar).
This file only draws each seed's bar height (0.03 to 0.06 m; 5.10 ran 50, 80, 110 and 140 mm)."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

REUSES = ('s05_terrain', 'run.course_trial', 'lib_step.crawl_to', 'lib_step.obstacle_scene')
KIND = 'obstacle'
VALUE_M = (0.03, 0.06)
LOWER = ('max_roll_error_deg', 'max_pitch_error_deg', 'max_torque_fraction', 'max_stance_slip_m', 'n_other_contacts_max')
HIGHER = ('min_edge_clearance_m', 'min_landing_edge_distance_m')


def run(args):
    S5 = ti.stage('s05_terrain')
    rows, per_seed = [], []
    for s in args.entry[f'{args.split}_seeds']:
        v = round(float(np.random.default_rng(s).uniform(*VALUE_M)), 3)
        r, _ = S5.course_trial(KIND, v)
        rows.append(dict(success=bool(r['completed']), **{k: r.get(k) for k in LOWER + HIGHER}))
        per_seed.append(dict(seed=int(s), value_m=v, outcome=r['outcome'], **{k: r.get(k) for k in ('completed',) + LOWER + HIGHER}))
    measured = ti.worst(rows, lower=LOWER, higher=HIGHER)
    measured['success_rate'] = float(np.mean([r['success'] for r in rows]))
    name = f'{args.id}_{args.split}'
    ti.threshold_figure(rows, args.entry, args.figures / name, f'{args.id} per seed, 1 = threshold ({args.split})')
    return dict(measured=measured, per_seed=per_seed, outputs=[f'figures/{name}.png'], reuse=REUSES)
