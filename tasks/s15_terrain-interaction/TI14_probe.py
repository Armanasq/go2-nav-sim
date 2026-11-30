"""TI14 probe (not part of the acceptance run): the seeds never draw a step above the 5.08 limit, so cast the same rays at 0.12 to
0.15 m steps, and climb the tallest step the rule accepts (0.103 m, h + 2 sigma = 0.1098 m). usage: python TI14_probe.py"""
import json
import sys
import pathlib

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402
import task_TI14 as t14  # noqa: E402

S5 = ti.stage('s05_terrain')
T = t14.load(t14.S11 / 'terrain.py', 's11_terrain')
MP = t14.load(t14.S11 / 'mujoco_path.py', 's11_mujoco_path')
S5.G.SCENES = ti.SCENES
out = dict(cloud=[], climb=None)
for i, h in enumerate((0.103, 0.12, 0.13, 0.14, 0.15)):
    rng = np.random.default_rng(500 + i)
    det = T.detect_step(t14.depth_points(S5, h, 0.50, rng), z_floor=0.0)
    e_hat = t14.X_SENSE + det['offset'] / np.cos(det['yaw'])
    dec = T.classify(det['height'], t14.SIGMA_H, 0.11, t14.K_SIGMA)
    out['cloud'].append(dict(h=h, h_hat=float(det['height']), edge_hat=float(e_hat), decision=dec, sigma_h=float(det['sigma_h'])))
    print(out['cloud'][-1], flush=True)
h = 0.103
r = MP.trial(h, t14.LENGTH_M, 0.50, h, 0.0)
out['climb'] = {k: r[k] for k in ('h', 'up', 'on_top', 'success', 'max_tilt_deg')}
print(out['climb'], flush=True)
(HERE / 'results' / 'TI14_probe.json').write_text(json.dumps(out, indent=1, default=float))
