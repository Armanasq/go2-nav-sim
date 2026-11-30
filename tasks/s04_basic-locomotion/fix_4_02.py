"""Task 4.02: gait timing with a lift-off threshold set by the measured height noise of a standing foot (3 sigma, median-5
filtered) instead of a fixed 4 mm. `python3 fix_4_02.py N [gait.yaml]` drives N strides tests on the running stack and writes
results/4.02_runs.json."""
import json
import sys

import numpy as np
from scipy.signal import medfilt

import gait as g


def swings_floor(run, k=3.0):
    """Swing phases per foot: clearance median-5 filtered; lift-off above k sigma of the standing noise, touchdown below k/2 sigma.
    Returns (swings dict, up threshold in m)."""
    stand = run['ft'] < run['pre']
    c = np.stack([medfilt(run['clear'][:, j], 5) for j in range(4)], axis=1)
    sig = float(np.mean([run['clear'][stand, j].std() for j in range(4)]))
    return {f: g.swings(c[:, j], k * sig, 0.5 * k * sig) for j, f in enumerate(g.FEET)}, k * sig


def stats(run, ta=2.0):
    """gait_stats on the noise-floor swings between ta and the end of the command; adds the threshold used."""
    sw, up = swings_floor(run)
    s = g.gait_stats(run['ft'], sw, ta, run['t_end'])
    s['up_m'] = up
    s['air_s'] = [float(run['ft'][b] - run['ft'][a]) for f in g.FEET for a, b, p in sw[f] if ta <= run['ft'][a] <= run['t_end']]
    return s


def task(R):
    """4.02 for run.py (R is the run module): gait with swing height 0.08 m (params/gait_swing008.yaml), noise-floor swings.
    The default gait is restored afterwards."""
    R.ensure('swing008')
    try:
        run = R.drive('4.02', [(4.0, 0.2, 0, 0)])
        sw, up = swings_floor(run)
        s = stats(run)
        s4 = g.gait_stats(run['ft'], R.swings_of(run), 2.0, run['t_end'])
        met = dict(stride_period_s=s['period'], duty_factor=s['duty'], phase_rf=s['phase']['rf'], phase_lh=s['phase']['lh'],
                   phase_rh_wrapped=g.wrapped_phase(s['phase']['rh']), n_lifts=s['n_lifts'], swing_height_m=0.08,
                   lift_threshold_mm=up * 1e3, air_time_median_s=float(np.median(s['air_s'])), duty_factor_fixed_4mm=s4['duty'])
        plt, fs = R.plt, R.fs
        fig, (a1, a2) = plt.subplots(2, 1, figsize=(6.4, 4.4), sharex=True, gridspec_kw=dict(height_ratios=[2, 1]))
        R.clearance_axes(a1, run, 2.0, 3.5); a1.axhline(100 * up, color='k', lw=0.8, ls='--', label=f'lift-off {up * 1e3:.1f} mm')
        a1.legend(fontsize=7.5, ncol=3); a1.set_xlabel('')
        a1.set_title(f"4.02 one gait cycle at 0.2 m/s: period {s['period']:.3f} s, duty factor {s['duty']:.2f}")
        for k, f in enumerate(g.FEET):
            a2.broken_barh([(run['ft'][a], run['ft'][b] - run['ft'][a]) for a, b, p in sw[f] if 2.0 <= run['ft'][a] <= 3.5],
                           (3 - k - 0.35, 0.7), color=R.FOOT_C[f])
        a2.set_yticks([3, 2, 1, 0], g.FEET); a2.set_xlim(2.0, 3.5); a2.set_xlabel('time [s] (bars: swing above the lift-off threshold)')
        return met, R.save(fig, '4-02_gait_cycle')
    finally:
        R.ensure('default')


def main(n, gait='default'):
    import run as R
    R.node()
    out = []
    for i in range(n):
        run = R.drive(f'4.02_fix{i}', [(4.0, 0.2, 0, 0)])
        s0 = g.gait_stats(run['ft'], R.swings_of(run), 2.0, run['t_end'])
        s = stats(run)
        out.append(dict(old_duty=s0['duty'], duty=s['duty'], period=s['period'], phase=s['phase'], up_mm=s['up_m'] * 1e3,
                        air_min=min(s['air_s']), air_max=max(s['air_s']), n=len(s['air_s'])))
        print(json.dumps(out[-1]), flush=True)
    R.RES.joinpath(f'4.02_runs_{gait}.json').write_text(json.dumps(out, indent=1))
    R.EXEC.shutdown()


if __name__ == '__main__':
    main(int(sys.argv[1]), sys.argv[2] if len(sys.argv) > 2 else 'default')
