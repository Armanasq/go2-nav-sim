#!/usr/bin/env python3
"""Top-down replay of one 10.08 run from its logs: map, global plan, spawned box, true track.
usage: flock /tmp/go2_render.lock python3 anim.py [k]       writes media/10.08_replan.mp4 from results/runs/10.08_<k>*
One frame per 0.5 s of simulated time at 10 fps (5x speed). The spectator camera gave no frames on the loaded machine
(README, 10.08), so the video is drawn from the recorded data instead."""
import json, math, pathlib, subprocess, sys
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import plot                                   # draw_map, figstyle
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

k = sys.argv[1] if len(sys.argv) > 1 else '0'
R = HERE / 'results/runs'
run = json.loads((R / f'10.08_{k}.json').read_text())
gt = np.loadtxt(R / f'10.08_{k}.csv', delimiter=',', skiprows=1)
P = np.loadtxt(R / f'10.08_{k}_plans.csv', delimiter=',', skiprows=1)
leg, box = run['legs'][0], run['box']
ts = np.unique(P[:, 0])
c, s = math.cos(box['yaw']), math.sin(box['yaw'])
corners = [(box['x'] + c * u - s * v, box['y'] + s * u + c * v) for u, v in [(-.15, -.8), (.15, -.8), (.15, .8), (-.15, .8)]]

fig, ax = plt.subplots(figsize=(6.4, 5.6), dpi=100)
ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgba', '-s', '640x560', '-r', '10',
                       '-i', '-', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '26', '-pix_fmt', 'yuv420p',
                       '-movflags', '+faststart', str(HERE / 'media/10.08_replan.mp4')], stdin=subprocess.PIPE)
for t in np.arange(leg['t_start'], leg['t_end'] + 2.0, 0.5):
    ax.clear(); plot.draw_map(ax, 'room')
    if t >= box['t']:
        ax.add_patch(Polygon(corners, fc=plot.fs.C['plan'], ec='none', alpha=0.6))
    tp = ts[ts <= t]
    if len(tp):
        ax.plot(*P[P[:, 0] == tp[-1], 1:].T, color=plot.fs.C['plan'], lw=1.6, label='global plan')
    g = gt[(gt[:, 0] >= leg['t_start']) & (gt[:, 0] <= t)]
    if len(g):
        ax.plot(g[:, 1], g[:, 2], color=plot.fs.C['est'], lw=1.4, label='true track')
        ax.plot(g[-1, 1], g[-1, 2], 'o', color=plot.fs.C['est'], ms=7)
    msg = 'box spawned on the plan' if box['t'] <= t < box['t'] + box['replan_s'] + 1.0 else ''
    ax.set_title(f'10.08 replan   t = {t - leg["t_start"]:5.1f} s   {msg}', fontsize=10)
    ax.legend(loc='upper left', fontsize=8, frameon=False)
    fig.canvas.draw()
    ff.stdin.write(np.asarray(fig.canvas.buffer_rgba()).tobytes())
ff.stdin.close(); ff.wait()
print((HERE / 'media/10.08_replan.mp4').stat().st_size // 1024, 'KB')
