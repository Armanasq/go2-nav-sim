"""FR11 Recover from randomised joint configurations.

Each start is scenes.random_fallen(seed): uniformly random orientation, joint angles uniform inside 0.9 of the range, dropped and
settled with zero torque. FR11_recover.Runner reads the IMU and the encoders (module 15 sensor models), classifies the resting
posture with the FR05 classifier, runs the recovery chosen by the label (prone: fold and stand, left: FR08, right: FR09, inverted:
FLIP, two keyframes found by search, then prone), observes again after every attempt and tries again if the robot is not standing,
up to 5 attempts or 19 s; otherwise it stops in a damped hold. Scored from the simulator state: standing = the module 08 predicate
(four feet above 12 N, tilt below 5 deg, base speed below 0.05 m/s, base at least 0.27 m) held for 1 s, and still true 1 s later.
Standalone: python run.py FR11 --split tuning|heldout [--video]   (video: flock /tmp/go2_render.lock ...)"""
import concurrent.futures as cf
import os
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import scenes as S  # noqa: E402
import FR11_recover as R  # noqa: E402

MEASURED = {
    "success_rate": "fraction of seeds that end standing",
    "classification_correct_rate": "fraction of starts whose FR05 label equals scenes.true_posture at rest",
    "n_unsafe_stops": "failed seeds that ended with a joint at its limit, a torque at the limit for over 1 s, or the base moving",
    "recovery_s": "longest successful recovery, s",
    "n_not_at_rest_starts": "seeds whose drop did not come to rest within 3 s"
}

def run(args):
    entry, seeds = args.entry, args.entry[f'{args.split}_seeds']
    jobs = int(os.environ.get('FR11_JOBS', '1'))
    cond = entry.get('conditions')
    if jobs > 1:
        with cf.ProcessPoolExecutor(jobs) as ex:
            res = list(ex.map(R.trial_job, [(s, cond) for s in seeds]))
    else:
        res = [R.trial(s, cond) for s in seeds]
    for r in res:
        print(f"  seed {r['seed']} {r['start']:8s} {r['start_tilt_deg']:5.1f} deg -> {r['final_posture']:8s} "
              f"{'ok ' if r['success'] else 'FAIL'} t {r['recovery_s'] if r['recovery_s'] is None else round(r['recovery_s'], 2)} "
              f"{r['attempts']}", flush=True)
    ok = [r for r in res if r['success']]
    measured = dict(
        success_rate=len(ok) / len(res),
        classification_correct_rate=float(np.mean([r['label_correct'] for r in res])),
        n_unsafe_stops=int(sum(r['unsafe_stop'] for r in res)),
        recovery_s=max((r['recovery_s'] for r in ok), default=float('inf')),
        n_not_at_rest_starts=int(sum(not r['rested'] for r in res)))
    classes = ('prone', 'left', 'right', 'inverted')
    by_class = {c: dict(n=sum(r['start'] == c for r in res), ok=sum(r['success'] for r in res if r['start'] == c),
                        t_med=float(np.median([r['recovery_s'] for r in res if r['start'] == c and r['success']] or [np.nan])))
                for c in classes}
    per_seed = [{k: v for k, v in r.items() if k not in ('q_start', 'trace', 'm', 'd')} for r in res]
    outputs = []
    tag = 'FR11_random_starts' + ('' if args.split == 'heldout' else '_tuning')
    try:
        from FR11_figure import figure
        pathlib.Path(args.figures).mkdir(exist_ok=True, parents=True)
        figure(res, pathlib.Path(args.figures) / tag)
        outputs += [f'figures/{tag}.png', f'figures/{tag}.svg']
    except Exception as e:  # noqa: BLE001
        print('figure failed:', type(e).__name__, e)
    if args.video:
        try:
            from FR11_figure import video
            mp4 = pathlib.Path(args.media) / f'{tag}.mp4'
            video(res, entry, mp4)
            outputs.append(f'media/{tag}.mp4')
        except Exception as e:  # noqa: BLE001
            print('video failed:', type(e).__name__, e)
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, by_class=by_class,
                n_attempts_hist={str(k): int(sum(len(r['attempts']) == k for r in res)) for k in range(1, 7)})
