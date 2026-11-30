"""FR05 post-hoc proposal: score the tumble drops against the TRUE posture at each instant instead of the posture at 4 s.
Same classifier as task_FR05.py (not changed). Dev seeds 2000-2009 are neither tuning (0-2) nor held-out (1000-1009).
  python FR05_v2.py            -> results/FR05_v2_dev.json   (dev seeds, and the held-out drops re-scored; proposal, not acceptance)"""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR05 as T  # noqa: E402
import scenes as S  # noqa: E402

DEV = list(range(2000, 2010))
HELD = list(range(1000, 1010))


def timeline(seed, k, cond):
    log = []
    def on_step(m, d, clf, lab, ac):
        log.append((d.time, S.true_posture(d), lab))
    m, d, _ = S.random_fallen(seed + k * T.SEED_STEP, {**cond, 'drop_gap_m': T.GAP_TUMBLE, 'settle_s': 0.0})
    r = T.stream(m, d, seed + k * T.SEED_STEP, T.T_TUMBLE, on_step=on_step)
    t0 = log[0][0]
    first = next(((t, tp, lab) for t, tp, lab in log if lab is not None), None)
    wrong_s, run, worst = 0.0, 0.0, 0.0
    dt = 2 * 0.002                      # the stream feeds the classifier every second physics step
    for t, tp, lab in log:
        if lab is not None and lab != tp:
            run += dt; wrong_s += dt; worst = max(worst, run)
        else:
            run = 0.0
    return dict(seed=seed + k * T.SEED_STEP, first=None if first is None else first[2],
                true_at_commit=None if first is None else first[1], final_true=log[-1][1], final=r['final'], rested=r['rested'],
                premature_v2=bool(first is not None and first[2] != first[1]), stale_longest_s=worst, stale_total_s=wrong_s,
                posture_changed_after_commit=bool(first is not None and any(tp != first[1] for tt, tp, _l in log if tt > first[0])))


def summarise(rows):
    return dict(n=len(rows), premature_v2=sum(r['premature_v2'] for r in rows), max_stale_longest_s=max(r['stale_longest_s'] for r in rows),
                changed_after_commit=sum(r['posture_changed_after_commit'] for r in rows),
                never_labelled=sum(r['first'] is None for r in rows),
                final_eq_true=sum(r['final'] == r['final_true'] for r in rows),
                premature_original=sum(r['first'] is not None and r['first'] != r['final_true'] for r in rows))


if __name__ == '__main__':
    out = {}
    for name, seeds in (('dev', DEV), ('heldout_rescored', HELD)):
        rows = [timeline(s, k, S.CONDITIONS) for s in seeds for k in range(3)]
        out[name] = dict(summary=summarise(rows), rows=rows)
        print(name, json.dumps(out[name]['summary']), flush=True)
    (HERE / 'results' / 'FR05_v2_dev.json').write_text(json.dumps(out, indent=1, default=float) + '\n')
