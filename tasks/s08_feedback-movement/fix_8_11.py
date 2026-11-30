#!/usr/bin/env python3
"""8.11 ablation: which part of the fix removes the round-trip heading error?
usage: python3 fix_8_11.py [--runs N]   (writes results/8.11_ablation.json and results/8.11_<variant>_<k>.csv)
variants: gyro = the stack's estimator (yaw from the integrated gyro), no retry; gyro+retry; scan = yaw from the scans, no retry.
The accepted method (scan yaw + retry) is `python3 run.py 8.11 --runs 3`."""
import argparse, json, math
import rclpy
import run as r
import motion as m

VARIANTS = {'gyro': (0, None), 'gyro_retry': (m.RETRIES, None), 'scan': (0, (str(r.SCAN_YAW),))}

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs', type=int, default=3)
    ap.add_argument('--only', nargs='*', default=list(VARIANTS))
    a = ap.parse_args()
    rclpy.init()
    out = {}
    try:
        for name in a.only:
            retries, est = VARIANTS[name]
            out[name] = []
            for k in range(a.runs):
                rows, _ = r.drive(f'8.11_{name}_{k + 1}', m.Poses(m.OUT_AND_BACK, retries=retries), False, estimation=est)
                z = rows[-1]
                out[name].append(dict(pos_err_m=m.dist(z, m.OUT_AND_BACK[-1]), heading_err_deg=r.heading_err(z, 0.0),
                                      odom_heading_err_deg=math.degrees(m.wrap(z['yaw'])),
                                      odom_yaw_drift_deg=math.degrees(m.wrap(z['yaw'] - z['gyaw'])), time_s=z['t'],
                                      retries=sum(1 for q in rows if q['label'].startswith('retry'))))
                print(name, k + 1, {a: round(b, 3) for a, b in out[name][-1].items()}, flush=True)
    finally:
        rclpy.shutdown()
        (r.RES / '8.11_ablation.json').write_text(json.dumps(out, indent=2) + '\n')
