"""FR13 Recover on a mildly inclined surface (10 deg).

Each start is FR13_slope.fallen_slope(seed, posture): the floor tilted 10 deg towards a random azimuth, then the robot dropped in
the posture of the seed (prone, left, right, inverted in turn: seed mod 4) with the joints around the folded posture, heading drawn
from the seed, friction and payload from the seed, settled with zero torque. The FR11 loop (FR11_recover.Runner, selection by the
FR05 label, retries, safe stop) runs with three changes in FR13_slope: a slope-aware 'standing' label (normal of the foot plane),
roll and flip keyframes found by search for a short base slide (FR13_keys.json), and a flip direction chosen by the accelerometer
(towards the lower side). Standing predicate against the slope normal n: height p.n >= 0.27 m, body z within 5 deg of n, every
foot force F.n above 12 N, base speed below 0.05 m/s, held 1 s. Standalone: python run.py FR13 --split tuning|heldout [--video]"""
import concurrent.futures as cf
import os
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import FR13_slope as W  # noqa: E402

MEASURED = {
    "success_rate": "fraction of seeds that end standing (predicate against the slope normal held 1 s)",
    "final_height_m": "smallest base height above the slope plane over the last 0.1 s, over seeds, m",
    "final_tilt_to_slope_deg": "largest angle between the body z axis and the slope normal in the last 0.1 s, over seeds",
    "final_min_foot_force_N": "smallest normal force on any foot in the last 0.1 s, over seeds",
    "final_speed_ms": "largest base speed in the last 0.1 s, over seeds",
    "max_slide_m": "largest in-plane distance of the base from its rest position at any time, over seeds",
    "slope_error_deg": "largest |floor tilt - 10 deg| over seeds",
    "n_refalls": "seeds whose body left 'standing' (tilt to n over 5 deg or height under 0.20 m) after the predicate first held",
}


def run(args):
    entry, seeds = args.entry, args.entry[f'{args.split}_seeds']
    jobs = int(os.environ.get('FR13_JOBS', '1'))
    cond = entry.get('conditions')
    if jobs > 1:
        with cf.ProcessPoolExecutor(jobs) as ex:
            res = list(ex.map(W.trial_job, [(s, cond) for s in seeds]))
    else:
        res = [W.trial(s, cond) for s in seeds]
    for r in res:
        print(f"  seed {r['seed']} az {r['azimuth_deg']:6.1f} {r['posture']:8s} {r['start_tilt_to_slope_deg']:5.1f} -> {r['final_posture']:8s} "
              f"{'ok ' if r['success'] else 'FAIL'} t {r['recovery_s'] if r['recovery_s'] is None else round(r['recovery_s'], 2)} "
              f"slide {r['max_slide_m']:.2f} tilt {r['final_tilt_to_slope_deg']:.1f} h {r['final_height_m']:.3f} F {r['final_min_foot_force_N']:.0f} "
              f"v {r['final_speed_ms']:.3f} refall {r['refall']} {r['attempts']}", flush=True)
    measured = dict(
        success_rate=float(np.mean([r['success'] for r in res])),
        final_height_m=min(r['final_height_m'] for r in res),
        final_tilt_to_slope_deg=max(r['final_tilt_to_slope_deg'] for r in res),
        final_min_foot_force_N=min(r['final_min_foot_force_N'] for r in res),
        final_speed_ms=max(r['final_speed_ms'] for r in res),
        max_slide_m=max(r['max_slide_m'] for r in res),
        slope_error_deg=max(r['slope_error_deg'] for r in res),
        n_refalls=int(sum(r['refall'] for r in res)))
    per_seed = [{k: v for k, v in r.items() if k not in ('trace', 'm', 'd')} for r in res]
    outputs = []
    import FR13_figure as FG
    tag = 'FR13_slope' + ('' if args.split == 'heldout' else '_tuning')
    pathlib.Path(args.figures).mkdir(exist_ok=True, parents=True)
    FG.figure(res, pathlib.Path(args.figures) / tag)
    outputs += [f'figures/{tag}.png', f'figures/{tag}.svg']
    if args.video:
        FG.video(res, entry, pathlib.Path(args.media) / f'{tag}.mp4')
        outputs.append(f'media/{tag}.mp4')
    return dict(measured=measured, per_seed=per_seed, outputs=outputs)
