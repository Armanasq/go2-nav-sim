"""Ablations for 4.03 (writes results/4.03_ablate_*.npz): feedback only, feedforward only."""
import math, numpy as np
import run as r, fix_4_03 as f
r.STATE['gait'] = 'default'; r.node()
for tag, over in [('fb_only', dict(creep=0.0)), ('ff_only', dict(kp=0.0))]:
    f.P.update(f.yaml.safe_load(open('params/4.03_walk_in_place.yaml')))
    f.P.update(over)
    run = f.drive_in_place(r, f'4.03_ablate_{tag}')
    m = run['t'] > 8
    print(f'{tag}: x_end {run["x"][-1]:+.4f}  x_mean(t>8) {run["x"][m].mean():+.4f}  y_end {run["y"][-1]:+.4f}  yaw {math.degrees(run["yaw"][-1]):+.2f}  mean vx_cmd {run["cmd"][:,1].mean():+.4f}', flush=True)
r.node().send()
