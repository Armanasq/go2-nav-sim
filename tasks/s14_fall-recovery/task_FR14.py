"""FR14 Recover after an external disturbance (repeatability).

Five fixed starts (scenes.fallen, seed = the split's seed, posture cycling belly down, left side, right side, back down, belly down),
each repeated REPEATS = 10 times. In every repeat the base is pushed with 60 N for 0.2 s (12 N s) through d.xfrc_applied, horizontal,
azimuth and onset (uniform over the first 4 s) from default_rng([seed, repeat]); the IMU noise and bias come from
default_rng([seed, repeat, 1]). The recovery is FR14_exec.recover_with_push: an IMU-driven executive over the FR07 get-up, the FR08/FR09
roll and the FR10 half turn, followed by the module 09 stand gait until the push is over and settled (FR14_exec.py has the details).
Repeats run in parallel processes (one simulation each); each is deterministic in (seed, repeat).
Standalone: python task_FR14.py --split tuning|heldout [--video]   (or run.py FR14)"""
import argparse
import concurrent.futures as cf
import multiprocessing as mp
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills')); sys.path.insert(0, str(HERE))
import motionlab as ml  # noqa: E402
import FR14_exec as X  # noqa: E402
import FR14_figs as FIG  # noqa: E402

REPEATS = 10
POSTURES = ('prone', 'left', 'right', 'inverted', 'prone')      # the posture of start i
WORKERS = 8

MEASURED = {
    "min_success_rate_per_start": "for each of the 5 starts, successes / 10 repeats; the smallest",
    "recovery_time_sd_s": "standard deviation of the recovery time over the successful repeats of a start, s; the largest over starts",
    "min_impulse_Ns": "smallest applied impulse (integral of the push force) over all repeats, N s",
    "n_unsafe": "repeats that ended with a joint at its limit, a torque at the limit for over 1 s, or the base moving",
    "max_peak_torque_frac": "largest |tau| / tau_max over all repeats",
    "n_starts": "number of distinct starts"
}


def run_all(seeds, cond, repeats=REPEATS, workers=WORKERS):
    jobs = [(int(s), POSTURES[i % len(POSTURES)], r, cond) for i, s in enumerate(seeds) for r in range(repeats)]
    with cf.ProcessPoolExecutor(workers, mp_context=mp.get_context('spawn')) as ex:
        res = list(ex.map(X.job, jobs))
    return res


def summarise(res, seeds):
    per_start = []
    for s in seeds:
        R = [r for r in res if r['start_seed'] == s]
        ts = np.array([r['recovery_s'] for r in R if r['success'] and r['recovery_s'] is not None])
        per_start.append(dict(seed=int(s), posture=R[0]['posture'], n=len(R), n_success=int(sum(r['success'] for r in R)),
                              success_rate=float(np.mean([r['success'] for r in R])),
                              t_mean_s=float(ts.mean()) if len(ts) else None,
                              t_sd_s=float(ts.std(ddof=1)) if len(ts) > 1 else float('inf'),
                              t_min_s=float(ts.min()) if len(ts) else None, t_max_s=float(ts.max()) if len(ts) else None,
                              n_retries=int(sum(any(a['status'] != 'success' for a in r['attempts']) for r in R)), n_unsafe=int(sum(r['unsafe'] for r in R))))
    measured = dict(min_success_rate_per_start=min(p['success_rate'] for p in per_start),
                    recovery_time_sd_s=max(p['t_sd_s'] for p in per_start),
                    min_impulse_Ns=min(r['impulse_Ns'] for r in res), n_unsafe=int(sum(r['unsafe'] for r in res)),
                    max_peak_torque_frac=max(r['peak_tau'] for r in res), n_starts=len({r['start_seed'] for r in res}))
    return measured, per_start


def run(args):
    entry, seeds = args.entry, args.entry[f'{args.split}_seeds']
    res = run_all(seeds, entry.get('conditions'))
    measured, per_start = summarise(res, seeds)
    outputs = []
    name = 'FR14_push_recovery' + ('' if args.split == 'heldout' else '_tuning')
    try:
        FIG.figure(res, per_start, args.figures / name); outputs.append(f'figures/{name}.png')
    except Exception as e:  # noqa: BLE001
        print('figure failed:', e)
    if args.video:
        try:
            outputs += FIG.video(args, res, entry.get('conditions'), name)
        except Exception as e:  # noqa: BLE001
            print('video failed:', e)
    return dict(measured=measured, per_start=per_start, per_repeat=[{k: v for k, v in r.items()} for r in res], outputs=outputs)


if __name__ == '__main__':
    import json
    ap = argparse.ArgumentParser(); ap.add_argument('--split', default='tuning'); ap.add_argument('--video', action='store_true')
    a = ap.parse_args()
    acc = json.loads((HERE / 'acceptance.json').read_text())['FR14']
    out = run(argparse.Namespace(id='FR14', split=a.split, video=a.video, entry=acc, figures=HERE / 'figures', media=HERE / 'media'))
    print(json.dumps(out['measured'], indent=1)); print(ml.judge(acc['checks'], out['measured'])[1])
