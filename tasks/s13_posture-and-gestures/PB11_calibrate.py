"""PB11 calibration of the foot sinkage law sink(F) = a F^b used by task_PB11.py (floor height from the stance feet, pad height at the
12 N detection). Pass 1: the sink law (fit below). Pass 2, after the law is in task_PB11.py: DELTA_DET = mean over the taps of PAD_TOP - (c_det - RF),
which folds the dynamic sinkage at detection and the floor-estimate bias into one constant. Runs the tap sequence on the tuning seeds, takes every stance foot sample (force F, true penetration RF - z_centre)
of the lift, over, down, up and back phases, and fits log(delta) = log(a) + b log(F) for F > 10 N. Writes results/PB11_calibration.json.
usage: python PB11_calibrate.py"""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_PB11 as T  # noqa: E402

acc = json.loads((HERE / 'acceptance.json').read_text())['PB11']
X, Y, per, dd = [], [], [], []
for seed in acc['tuning_seeds']:
    r, L = T.run_one(seed, 'tap', acc)
    run = np.isin(L[:, 1], [T.PH[k] for k in ('lift', 'over', 'down', 'up', 'back')])
    for k in np.flatnonzero(run)[::10]:
        for j in range(3):
            X.append(L[k, 5 + j]); Y.append(T.RF - L[k, 11 + j])
    per.append(dict(seed=seed, status=r['status']))
    dd += [T.PAD_TOP - (t['c_det'] - T.RF) for t in r['taps']]       # sinkage at detection that makes the estimate exact on this tap
X, Y = np.array(X), np.array(Y); ok = X > 10
b, la = np.polyfit(np.log(X[ok]), np.log(Y[ok]), 1)
fit = np.exp(la) * X[ok] ** b
out = dict(law='delta = a F^b (m, N)', a=float(np.exp(la)), b=float(b), n_samples=int(ok.sum()), tuning_seeds=acc['tuning_seeds'],
           rms_error_m=float(np.sqrt(np.mean((fit - Y[ok]) ** 2))), max_error_m=float(np.abs(fit - Y[ok]).max()),
           delta_mm_at=dict((str(F), float(1e3 * np.exp(la) * F ** b)) for F in (12, 25, 40, 60, 80)), in_code=dict(a=T.SINK_A, b=T.SINK_B, delta_det=T.DELTA_DET),
           delta_det_mean_m=float(np.mean(dd)), delta_det_sd_m=float(np.std(dd)), delta_det_n=len(dd), runs=per)
(HERE / 'results' / 'PB11_calibration.json').write_text(json.dumps(out, indent=1) + '\n')
print(json.dumps(out))
