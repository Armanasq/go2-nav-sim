"""FR02 detector v2 (proposal, not frozen). Two changes to task_FR02: a longer window with lower hysteresis so that the ~2 N
touch of a foot on a robot lying on its side counts as contact, and an alarm that is held until all required feet have read
'contact' for HOLD samples, so detector chatter on a lying robot does not produce new alarm edges.
usage: python FR02_v2.py dev|heldout   (heldout here is a post-hoc run on the FR02 held-out seeds, not a protocol result)"""
import json
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import task_FR02 as T  # noqa: E402

W2, ON2, OFF2, HOLD = 20, 1.8, 0.6, 100       # samples, N, N, samples (0.2 s)
DEV_SEEDS = [3005, 3013, 3061, 3065, 3068, 3113, 3117, 3133, 3141, 3161, 3201, 3256]   # outside tuning and held-out lists; 5 end on the side
_Det0 = T.Detector


def alarm_hold(det, req):
    bad = req & ~det
    n = np.zeros(4, int); out = np.zeros(len(bad), bool); cur, q = False, 0
    for k in range(len(bad)):
        n = np.where(bad[k], n + 1, 0)
        if not cur and (n >= T.N_CONFIRM).any():
            cur = True
        elif cur:
            q = 0 if bad[k].any() else q + 1
            if q >= HOLD:
                cur, q = False, 0
        out[k] = cur
    return out


def main(which):
    T.Detector = lambda: _Det0(W2, ON2, OFF2); T.alarm_signal = alarm_hold
    ac = json.load(open(pathlib.Path(__file__).parent / 'acceptance.json'))['FR02']
    seeds = DEV_SEEDS if which == 'dev' else ac['heldout_seeds']
    rows = []
    for sd in seeds:
        row = dict(seed=sd)
        for kind in ('trot', 'tip', 'drop'):
            r = T.simulate(kind, sd, ac['conditions']); sc = T.finish(r); sc['end_tilt_deg'] = float(r['tilt'][-1]); row[kind] = sc
        rows.append(row)
    sc = [row[k] for row in rows for k in ('trot', 'tip', 'drop')]
    lat = [x for row in rows for k in ('tip', 'drop') for x in row[k]['latencies_s'] if x is not None]
    meas = dict(accuracy_min=min(s['accuracy'] for s in sc), accuracy_mean=float(np.mean([s['accuracy'] for s in sc])),
                events_missed=sum(s['n_missed'] for s in sc), false_alarms=sum(s['n_false'] for s in sc),
                latency_max_s=max(lat), latency_min_s=min(lat), n_side_lying=sum(row['tip']['end_tilt_deg'] < 150 for row in rows),
                tip_accuracy_by_seed={row['seed']: round(row['tip']['accuracy'], 3) for row in rows})
    out = pathlib.Path(__file__).parent / 'results' / f'FR02_v2_{which}.json'
    json.dump(dict(params=dict(W=W2, on=ON2, off=OFF2, hold=HOLD), measured=meas, per_seed=rows), open(out, 'w'), indent=1, default=float)
    print(json.dumps(meas, default=float))


if __name__ == '__main__':
    main(sys.argv[1])
