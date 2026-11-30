"""TI01 walk on an inclined surface. Reuses stage 5: 5.02 uphill (run.GAIT_502 crawl, run.walk, lib.ramp_scene) and 5.03 downhill
(fix_5_03 re-anchored crawl). Not rebuilt: this file only draws the slope of each seed (10 to 18 deg, between the 5.02 and 5.03
grid points of 10, 15 and 20 deg) and calls those functions. run(args) -> {'measured', 'per_seed', 'outputs', 'reuse'}."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

REUSES = ('s05_terrain', 'run.walk', 'run.GAIT_502', 'fix_5_03.reanchored')
ANGLE_DEG = (10.0, 18.0)      # drawn uniformly per seed
X_GOAL = 0.9                  # m, as 5.02 and 5.03


def trial(S5, a):
    import fix_5_03 as FX3
    up, *_ = S5.walk(S5.G.ramp_scene(a), X_GOAL, **{**S5.GAIT_502, 'T': tuple(S5.GAIT_502['T'])})
    gait = {k: tuple(v) if isinstance(v, list) else v for k, v in FX3.PARAMS.items()}
    with FX3.reanchored():
        down, *_ = S5.walk(S5.G.ramp_scene(a, down=True), X_GOAL, **gait)
    return S5.slim(up), S5.slim(down)


def run(args):
    S5 = ti.stage('s05_terrain')
    rows, per_seed = [], []
    for s in args.entry[f'{args.split}_seeds']:
        a = round(float(np.random.default_rng(s).uniform(*ANGLE_DEG)), 1)
        up, down = trial(S5, a)
        ok = bool(up['completed'] and down['completed'])
        row = dict(success=ok, **{k: max(up.get(k) or 0.0, down.get(k) or 0.0) for k in
                                  ('rms_pitch_error_deg', 'max_pitch_error_deg', 'max_roll_error_deg', 'max_stance_slip_m',
                                   'n_other_contacts_max', 'max_torque_fraction')})
        rows.append(row)
        per_seed.append(dict(seed=int(s), angle_deg=a, up=up, down=down))
        print(f'  seed {s}: {a} deg up {up["outcome"]}, down {down["outcome"]}', flush=True)
    measured = ti.worst(rows, lower=('rms_pitch_error_deg', 'max_pitch_error_deg', 'max_roll_error_deg', 'max_stance_slip_m',
                                     'n_other_contacts_max', 'max_torque_fraction'))
    measured['success_rate'] = float(np.mean([r['success'] for r in rows]))
    name = f'{args.id}_{args.split}'
    ti.threshold_figure(rows, args.entry, args.figures / name, f'{args.id} per seed, 1 = threshold ({args.split})')
    return dict(measured=measured, per_seed=per_seed, outputs=[f'figures/{name}.png'], reuse=REUSES)
