"""FR04 diagnosis tool: records the sensor streams of the five trial kinds once, then replays the detector offline with other
parameters (the physics does not depend on the FR04 detector, only on the FR03 alarm, so a replay equals a live run).
  python FR04_diag.py record DIR seed [seed ...]      one pickle per trial in DIR (sensor stream, FR03 alarm, true speeds)
  python FR04_diag.py sweep DIR [DIR ...] OUT.json    miss / premature / late counts for the settings listed in SWEEP, truth variants TRUTH
Seeds must not be held-out seeds. The settings of the table in the FR04 section of README.md are the entries of SWEEP and TRUTH."""
import glob
import json
import os
import pathlib
import pickle
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR04 as T  # noqa: E402
import scenes as SC  # noqa: E402

LEGS = T.E11.Legs(SC.scene(0, None)[0])
SWEEP = {'gyro 0.07 raw, no FR03 flag, no load gate (first-rise latch)': dict(W0=0.07, GF=1, K=1, A_F=0.30, latch=False),
         'gyro 0.05 raw': dict(W0=0.05, GF=1, K=1, A_F=0.30, latch=True),
         'gyro 0.04 raw, blocks': dict(W0=0.04, GF=1, K=8, A_F=0.60, latch=True),
         'gyro 0.045 smoothed, blocks (final)': dict(W0=0.045, GF=12, K=8, A_F=0.60, latch=True),
         'gyro 0.05 smoothed, blocks': dict(W0=0.05, GF=12, K=8, A_F=0.60, latch=True)}
TRUTH = {'W_REST 0.20 (first freeze)': lambda L: T.truth_rest(L, 0.20), 'W_REST 0.05 (final)': lambda L: T.truth_rest(L, 0.05)}


def record(out, seeds):
    cond = json.loads((HERE / 'acceptance.json').read_text())['FR04']['conditions']
    S, orig = [], T.FallDetector.update

    def upd(self, t, gyro, acc, q, alarm):
        S.append((t, *np.asarray(gyro, float), *np.asarray(acc, float), float(alarm), *np.asarray(q, float)))
        return orig(self, t, gyro, acc, q, alarm)
    T.FallDetector.update = upd
    os.makedirs(out, exist_ok=True)
    held = json.loads((HERE / 'acceptance.json').read_text())['FR04']['heldout_seeds']
    for s in seeds:
        assert s not in held
        for k in T.KINDS:
            S.clear(); r = T.one(s, k, cond)
            pickle.dump(dict(S=np.array(S), L=r['log'], fallen=r['fallen'], posture=r['posture']), open(f'{out}/{s}_{k}.pkl', 'wb'))


def replay(r, W0, GF, K, A_F, latch, dwell=0.20, A0=0.30):
    """Same rule as task_FR04.FallDetector on a recorded stream; returns (first rise, start of the last run) of the declaration, None, None if never."""
    S = r['S']; t = S[:, 0]; n = round(dwell / 0.004)
    cal = t < T.T_CAL
    bias = S[cal, 1:4].mean(0)
    g = np.linalg.norm(S[:, 1:4] - bias, axis=1)
    g = np.convolve(g, np.ones(GF) / GF)[:len(g)] if GF > 1 else g
    ac, fn, alarm, q = S[:, 4:7], np.linalg.norm(S[:, 4:7], axis=1), np.maximum.accumulate(S[:, 7]), S[:, 8:20]
    quiet_since, state, first, last, bad = None, False, None, None, 0
    for i in range(int(np.searchsorted(t, T.T_CAL)), len(t)):
        if K == 1:
            df = np.linalg.norm(ac[i] - ac[i - 1])
        else:
            df = np.linalg.norm(ac[i - K + 1:i + 1].mean(0) - ac[i - 2 * K + 1:i - K + 1].mean(0)) if i >= 2 * K else np.inf
        ok = g[i] < W0 and abs(fn[i] - T.G) < A_F and df < A0
        bad = 0 if ok else bad + 1
        quiet_since = (t[i] if quiet_since is None else quiet_since) if (ok or (quiet_since is not None and bad <= T.N_DEB)) else None
        on = False
        if quiet_since is not None and t[i] - quiet_since >= dwell - 1e-9 and i >= n and (alarm[i] > 0 or not latch):
            on = T.base_height(LEGS, ac[i - n + 1:i + 1].mean(0), q[i - n + 1:i + 1].mean(0)) < T.H_STAND
        if on and not state:
            last = float(t[i]); first = last if first is None else first
        state = on
        if not latch and first is not None:      # without the FR03 flag the first rise is the only one (v1 behaviour: a latch)
            last = first
    return first, last


def sweep(dirs, out):
    D = {}
    for d in dirs:
        for f in sorted(glob.glob(d + '/*.pkl')):
            D[f] = pickle.load(open(f, 'rb'))
    res = {}
    for sname, kw in SWEEP.items():
        td = {f: replay(r, **kw) for f, r in D.items()}
        for tname, tf in TRUTH.items():
            n = miss = 0; prem1, prem, late, lat = [], [], [], []
            for f, r in D.items():
                if not r['fallen']:
                    continue
                n += 1; tr = tf(np.array(r['L'])); first, last = td[f]; nm = os.path.basename(f)[:-4]
                if last is None:
                    miss += 1
                elif tr is not None:
                    lat.append(last - tr)
                    if first - tr < 0:
                        prem1.append(nm)
                    if last - tr < 0:
                        prem.append(nm)
                    elif last - tr > 0.4:
                        late.append(nm)
            res[f'{sname} | {tname}'] = dict(fallen=n, missed=miss, premature_first_rise=prem1, premature_last_run=prem, late_last_run=late,
                                             max_latency=max(lat), median_latency=float(np.median(lat)),
                                             false_alarms=[os.path.basename(f)[:-4] for f, r in D.items() if not r['fallen'] and td[f][0] is not None])
            print(sname, '|', tname, {k: (v if not isinstance(v, list) else len(v)) for k, v in res[f'{sname} | {tname}'].items()}, flush=True)
    pathlib.Path(out).write_text(json.dumps(res, indent=1) + '\n')


if __name__ == '__main__':
    if sys.argv[1] == 'record':
        record(sys.argv[2], [int(x) for x in sys.argv[3:]])
    else:
        sweep(sys.argv[2:-1], sys.argv[-1])
