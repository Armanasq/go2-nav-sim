"""FR02 development: compare detectors offline on cached tuning/development runs (FR02_cache.py).
usage: python FR02_dev.py"""
import pathlib, sys, tempfile
import numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import task_FR02 as T
import FR02_v2 as V2

SEEDS = [0, 1, 2, 3005, 3013, 3061, 3065, 3068, 3113, 3117, 3133, 3141, 3161, 3201, 3256]
CACHE = pathlib.Path(tempfile.gettempdir()) / 'fr02'


def adaptive(Fm, wmin=8, wmax=150, z_reset=5.0, k_on=4.5, k_off=1.3, sigma=T.SIGMA_F, recent=8):
    """Per foot: mean over a window that grows while the force is stationary (sd sigma/sqrt(n)) and restarts when the last
    `recent` samples differ from the earlier ones by more than z_reset standard errors. Hysteresis levels scale with the
    standard error: on above k_on*se, off below k_off*se."""
    N = len(Fm); det = np.zeros((N, 4), bool); cs = np.vstack([np.zeros(4), np.cumsum(Fm, 0)])
    for f in range(4):
        s, st = 0, False
        for k in range(N):
            n = min(k - s + 1, wmax); a = k + 1 - n
            if k - s + 1 > recent + 4:
                nr, no = recent, (k - s + 1 - recent)
                mr = (cs[k + 1, f] - cs[k + 1 - nr, f]) / nr; mo = (cs[k + 1 - nr, f] - cs[s, f]) / no
                if abs(mr - mo) > z_reset * sigma * np.sqrt(1 / nr + 1 / no):
                    s = k + 1 - nr; n = nr; a = s
            mean = (cs[k + 1, f] - cs[a, f]) / n; se = sigma / np.sqrt(n)
            st = (mean > k_off * se) if st else (mean > k_on * se)
            det[k, f] = st
    return det


def evaluate(make_det, alarm, seeds=SEEDS, verbose=False):
    T.alarm_signal = alarm
    rows = []
    for sd in seeds:
        row = dict(seed=sd)
        for kind in ('trot', 'tip', 'drop'):
            z = np.load(CACHE / f'{kind}_{sd}.npz'); r = dict(Fm=z['Fm'], truth=z['truth'], req=z['req'], F=z['F'], tilt=z['tilt'])
            r['det'] = make_det(z['Fm'])
            row[kind] = T.score(r, 0.002)
            row[kind]['tilt_end'] = float(z['tilt'][-1])
        rows.append(row)
    sc = [r[k] for r in rows for k in ('trot', 'tip', 'drop')]
    lat = [x for r in rows for k in ('tip', 'drop') for x in r[k]['latencies_s'] if x is not None]
    side = [r['tip']['accuracy'] for r in rows if r['tip']['tilt_end'] < 150]
    return dict(acc_min=round(min(s['accuracy'] for s in sc), 4), acc_mean=round(float(np.mean([s['accuracy'] for s in sc])), 4),
                trot_min=round(min(r['trot']['accuracy'] for r in rows), 4), side_tip_min=round(min(side), 4), side_tip_mean=round(float(np.mean(side)), 4),
                missed=sum(s['n_missed'] for s in sc), false=sum(s['n_false'] for s in sc), lat=(round(min(lat), 3), round(max(lat), 3)))


def two_scale(Fm, wslow=100, gate_n=20.0, on=1.0, off=0.4):
    """Fast path = module 06 detector (W=15, 3.5/1.0 N). Slow path = mean of the last wslow samples, only valid while no sample
    in that window exceeded gate_n (no real load, so the force is stationary at a small value); contact if fast or slow says so."""
    fast = old(Fm); N = len(Fm); cs = np.vstack([np.zeros(4), np.cumsum(Fm, 0)]); big = (Fm > gate_n).astype(int); cb = np.vstack([np.zeros(4, int), np.cumsum(big, 0)])
    slow = np.zeros((N, 4), bool); st = np.zeros(4, bool)
    for k in range(wslow - 1, N):
        a = k + 1 - wslow; mean = (cs[k + 1] - cs[a]) / wslow; ok = (cb[k + 1] - cb[a]) == 0
        st = np.where(st, mean > off, mean > on) & ok; slow[k] = st
    return fast | slow


def old(Fm):
    d = T.Detector(); out = []
    for x in Fm:
        d(x); out.append(d.state.copy())     # fast path only: the module 06 detector
    return np.array(out)


def v2(Fm):
    d = T.Detector(20, 1.8, 0.6); out = []
    for x in Fm:
        d(x); out.append(d.state.copy())
    return np.array(out)


if __name__ == '__main__':
    base_alarm = T.alarm_signal
    print('old      ', evaluate(old, base_alarm))
    print('v2       ', evaluate(v2, V2.alarm_hold))
    print('old+hold ', evaluate(old, V2.alarm_hold))
    print('2scale   ', evaluate(two_scale, base_alarm))
    print('2scale+hd', evaluate(two_scale, V2.alarm_hold))
    print('adaptive ', evaluate(adaptive, base_alarm))
    print('adapt+hld', evaluate(adaptive, V2.alarm_hold))


def sweep():
    for w in (60, 100, 150, 200):
        for g in (15.0, 20.0):
            se = T.SIGMA_F / np.sqrt(w)
            print(w, g, evaluate(lambda F: two_scale(F, w, g, 4.5 * se, 1.3 * se), T.alarm_signal))
