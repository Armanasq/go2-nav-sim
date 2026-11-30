#!/usr/bin/env python3
"""4.07 walk sideways, with the creep cancelled by a calibrated forward feed-forward (called by run.py 4.07).
1. calibration: walk left with vx = 0 and read the x drift x_end at the end of the run;
2. vx_ff = -x_end / (T g)  with g = 4.04's measured forward gain (distance / commanded distance); one correction step on the residual;
3. verification: 3 runs with the final vx_ff (4.07, 4.07_r1, 4.07_r2), scored with the worst cross-track and the smallest distance."""
import json, math
import gait as g

T, VY = 2.5, 0.2


def task(R):
    """R: the run.py module (one ROS context). Returns (metrics, outputs) like the other task functions."""
    def walk(name, vx):
        run = R.drive(name, [(T, vx, VY, 0)])
        along, cross = g.line_errors(run['x'], run['y'], 0.0, 1.0)
        return dict(vx_ff=vx, along_m=along, distance_ratio=along / (VY * T), max_cross_track_m=cross,
                    cross_track_over_distance=cross / (VY * T), x_end_m=float(run['x'][-1]), heading_change_deg=math.degrees(run['yaw'][-1]))
    gain = json.loads((R.RES / '4.04.json').read_text())['metrics']['distance_ratio']   # forward gain of 4.04 (measured)
    steps = [walk('4.07_cal0', 0.0)]
    vx = -steps[0]['x_end_m'] / (T * gain)
    steps.append(walk('4.07_cal1', vx))
    vx -= steps[1]['x_end_m'] / (T * gain)                          # one correction on the residual
    ms = [walk(n, vx) for n in R.rep_names('4.07')]
    worst = max(ms, key=lambda m: m['max_cross_track_m'])
    met = dict(vx_ff=vx, forward_gain_4_04=gain, calibration=steps, runs=ms, scored='worst of 3 verification runs',
               along_m=min(m['along_m'] for m in ms), distance_ratio=min(m['distance_ratio'] for m in ms),
               max_cross_track_m=worst['max_cross_track_m'], cross_track_over_distance=worst['cross_track_over_distance'],
               heading_change_deg=max((m['heading_change_deg'] for m in ms), key=abs))
    fig, ax = R.plt.subplots(figsize=(4.6, 4.4))
    for lab, nm in [('vx = 0 (before)', '4.07_cal0')] + [(f'vx = {vx:.3f} m/s, run {i + 1}', n) for i, n in enumerate(R.rep_names('4.07'))]:
        d = R.load(nm); ax.plot(d['x'], d['y'], lw=1.5, label=lab)
    ax.plot([0, 0], [0, VY * T], 'k:', lw=1); ax.axvspan(-0.05, 0.05, color='gray', alpha=.15, lw=0)
    ax.set_aspect('equal', adjustable='datalim'); ax.set_xlabel('x, start frame [m]'); ax.set_ylabel('y [m]'); ax.legend(fontsize=7)
    ax.set_title('4.07 walk left 0.5 m: creep cancelled by feed-forward')
    return met, R.save(fig, '4-07_fix') + R.trans_figure()
