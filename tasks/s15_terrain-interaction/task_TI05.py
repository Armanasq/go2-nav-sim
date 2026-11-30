"""TI05 descend a single step (after the climb that puts the robot on top, as 5.09 does). Reuses stage 5 task 5.09 (run.step_trial: the foothold crawl lib_step.cross_edge on lib_step.step_scene, scored
by the group '5.09'). This file only draws each seed's step height (0.05 to 0.10 m, 1 mm resolution; 5.09 ran 50, 70, 90, 110 mm)
and edge position (0.45 to 0.53 m, the 5.09 range)."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

REUSES = ('s05_terrain', 'run.step_trial', 'lib_step.cross_edge', 'lib_step.step_scene')
GROUP, OK_KEY, DOWN = '5.09', 'descent_success', True
HEIGHT_M = (0.05, 0.10)
EDGE_M = (0.45, 0.53)
LOWER = ('max_roll_error_deg', 'max_pitch_error_deg', 'max_torque_fraction', 'max_stance_slip_m', 'n_other_contacts_max')
HIGHER = ('min_edge_clearance_m', 'min_landing_edge_distance_m')


def run(args):
    S5 = ti.stage('s05_terrain')
    rows, per_seed = [], []
    for s in args.entry[f'{args.split}_seeds']:
        rng = np.random.default_rng(s)
        h, x_e = round(float(rng.uniform(*HEIGHT_M)), 3), round(float(rng.uniform(*EDGE_M)), 3)
        out, _ = S5.step_trial(h, x_e, down=DOWN)
        g = out[GROUP]
        rows.append(dict(success=bool(out[OK_KEY]), **{k: g.get(k) for k in LOWER + HIGHER}))
        per_seed.append(dict(seed=int(s), h_m=h, x_edge_m=x_e, up=out['up'], down=out['down'], success=bool(out[OK_KEY]),
                             **{k: g.get(k) for k in LOWER + HIGHER}))
    measured = ti.worst(rows, lower=LOWER, higher=HIGHER)
    measured['success_rate'] = float(np.mean([r['success'] for r in rows]))
    name = f'{args.id}_{args.split}'
    ti.threshold_figure(rows, args.entry, args.figures / name, f'{args.id} per seed, 1 = threshold ({args.split})')
    return dict(measured=measured, per_seed=per_seed, outputs=[f'figures/{name}.png'], reuse=REUSES)
