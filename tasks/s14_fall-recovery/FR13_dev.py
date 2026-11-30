"""FR13 dev sweep on seeds that are neither tuning nor held-out: python FR13_dev.py first n [slope_deg]"""
import concurrent.futures as cf, sys, pathlib, json
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parents[1] / 'skills'))
import FR13_slope as W
if __name__ == '__main__':
    a, n = int(sys.argv[1]), int(sys.argv[2]); sl = float(sys.argv[3]) if len(sys.argv) > 3 else 10.0; START = sys.argv[4] if len(sys.argv) > 4 else "posture"
    with cf.ProcessPoolExecutor(12) as ex:
        res = list(ex.map(W.trial_job, [(s, None, None, None, None, sl, START) for s in range(a, a + n)]))
    for r in res:
        print(r['seed'], r['start'][:5], f"{r['start_tilt_to_slope_deg']:.0f}", f"fr {r['friction_scale']:.2f} az {r['azimuth_deg']:.0f}", 'ok' if r['success'] else 'FAIL',
              f"t {r['recovery_s'] and round(r['recovery_s'], 1)} slide {r['max_slide_m']:.2f} tilt {r['final_tilt_to_slope_deg']:.1f} refall {r['refall']} {[x[1] for x in r['attempts']]}")
    sl_ = [r['max_slide_m'] for r in res]
    print('success', np.mean([r['success'] for r in res]), 'slide max', max(sl_), 'p90', np.percentile(sl_, 90), 'n>0.5', sum(x > 0.5 for x in sl_), 'refalls', sum(r['refall'] for r in res))
    json.dump([{k: v for k, v in r.items() if k != 'trace'} for r in res], open(f'/tmp/claude-1000/-home-arman-project-slam-paper/7cb5e33f-9fe9-469b-8cb5-2ecc66553abc/scratchpad/dev_{a}_{n}_{int(sl)}.json', 'w'))
