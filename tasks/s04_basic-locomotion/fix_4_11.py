#!/usr/bin/env python3
"""Task 4.11 fix: turn on the spot without the trunk walking away. The trunk moves at a constant velocity v_b in the body frame while
the gait turns (about (-0.040, -0.010) m/s at wz 0.5); adding -v_b to the command makes the trunk centre stand still.
`python3 run.py 4.11` applies the constants in params/4.11_turn_ff.json (run.turn).
usage (stack up): python3 fix_4_11.py calib | probe VX VY       (calib rewrites the constants)"""
import json
import math
import sys

import numpy as np

R = sys.modules['__main__'] if hasattr(sys.modules['__main__'], 'drive') else __import__('run')   # one module, one ROS node

RES, HERE = R.RES, R.HERE
WZ = 0.5
PARAMS = HERE / 'params/4.11_turn_ff.json'


def body_velocity(run, t0=2.0):
    """Mean trunk velocity in the body frame (vx, vy) and mean yaw rate over the turning part, from the ground-truth path."""
    t = run['t']; i = np.where((t > t0) & (t < run['t_end']))[0]
    i0, i1 = i[0], i[-1]
    dx, dy, ya = np.diff(run['x'][i0:i1 + 1]), np.diff(run['y'][i0:i1 + 1]), run['yaw'][i0:i1]
    T = t[i1] - t[i0]
    return (float(np.sum(np.cos(ya) * dx + np.sin(ya) * dy) / T), float(np.sum(-np.sin(ya) * dx + np.cos(ya) * dy) / T),
            float((run['yaw'][i1] - run['yaw'][i0]) / T))


def turn_run(name, deg, ff):
    T = math.radians(deg) / WZ
    run = R.drive(name, [(T, ff[0], ff[1], WZ)])
    e = math.degrees(run['yaw'][-1]) - deg
    return run, dict(final_heading_deg=math.degrees(run['yaw'][-1]), heading_error_deg=e,
                     position_drift_m=float(np.max(np.hypot(run['x'], run['y']))), body_velocity=body_velocity(run))


def calib(iters=3, deg=180):
    ff = [0.0, 0.0]; log = []
    for k in range(iters):
        run, m = turn_run(f'4.11_fix_cal{k}', deg, ff)
        vx, vy, w = m['body_velocity']
        log.append(dict(ff=list(ff), **m)); print(f'cal{k} ff={ff} v_b=({vx:.4f},{vy:.4f}) w={w:.3f} drift={m["position_drift_m"]:.3f} err={m["heading_error_deg"]:.1f}', flush=True)
        ff = [ff[0] - vx, ff[1] - vy]       # fixed-point iteration: the gait's speed gain (about 0.93) is absorbed by the next pass
    PARAMS.write_text(json.dumps(dict(wz=WZ, ff_vx=ff[0], ff_vy=ff[1], calibration=log), indent=1) + '\n')
    return ff


def figure(n=3):
    """Trunk path and heading of the open-loop runs (results/4.11_openloop*) and of the scored runs with the feed-forward."""
    fig, ax = R.plt.subplots(1, 2, figsize=(8.4, 3.6))
    for names, c, lab in [(['4.11_openloop', '4.11_openloop_r1', '4.11_openloop_r2'], 'C3', 'before: wz only'),
                          (R.rep_names('4.11', n), 'C0', 'after: wz + feedforward')]:
        for i, nm in enumerate(names):
            r = R.load(nm); kw = dict(color=c, label=lab) if i == 0 else dict(color=c, lw=0.8)
            ax[0].plot(r['x'], r['y'], **kw); ax[1].plot(r['t'], np.degrees(r['yaw']), **kw)
    t = np.linspace(0, 2 * math.pi, 100); ax[0].plot(0.15 * np.cos(t), 0.15 * np.sin(t), 'k:', lw=1, label='limit 0.15 m')
    ax[0].plot(0, 0, 'k^'); ax[0].set_aspect('equal', adjustable='datalim'); ax[0].set_xlabel('x, start frame [m]'); ax[0].set_ylabel('y [m]'); ax[0].legend(fontsize=7)
    ax[1].axhline(180, color='k', ls=':', lw=1); ax[1].set_xlabel('time [s]'); ax[1].set_ylabel('heading [deg]'); ax[1].legend(fontsize=7)
    fig.suptitle('4.11 turn 180 deg on the spot, trunk path and heading', fontsize=9); fig.tight_layout()
    return R.save(fig, '4-11_fix')


if __name__ == '__main__':
    cmd = sys.argv[1]
    R.STATE['gait'] = 'default'
    if cmd == 'calib':
        calib()
    elif cmd == 'probe':
        _, m = turn_run('4.11_fix_probe', 180, (float(sys.argv[2]), float(sys.argv[3]))); print(m)
    R.NODE.send(); R.EXEC.shutdown(); R.SPIN[0].join(timeout=10); R.NODE.destroy_node(); R.rclpy.try_shutdown()
