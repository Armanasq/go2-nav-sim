"""TI06 demonstration: held-out seed 1001's bar (48 mm, the highest of the ten draws) crossed at 5x, one video, and the
figure of the four feet over the bar from the same run. Run under the render lock:
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI06_video.py  (MUJOCO_GL=glfw, DISPLAY set)."""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

SEED, SPEED = 1001, 5.0
S5 = ti.stage('s05_terrain')
v = round(float(np.random.default_rng(SEED).uniform(0.03, 0.06)), 3)
mp4 = HERE / 'media' / 'TI06_obstacle.mp4'
mp4.parent.mkdir(exist_ok=True)
scene, edges, _ = S5.course_scene('obstacle', v)
rec = S5.G.Lapse(S5.G.model_for(scene), mp4, speed=SPEED, t_skip=S5.SPAWN_S, distance=1.6, azimuth=90, elevation=-8)
r, a = S5.course_trial('obstacle', v, rec=rec)
S5.G.finish(rec, None, None, HERE, {})
print(f'v {v}: completed {r["completed"]} clearance {r["min_edge_clearance_m"]:.4f} landing {r["min_landing_edge_distance_m"]:.4f}', flush=True)
json.dump(dict(seed=SEED, bar_m=v, edges=edges, placements=r['placements'], completed=r['completed']), open(HERE / 'results' / 'TI06_trace.json', 'w'), indent=1)

import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
fig, ax = plt.subplots(figsize=(7.0, 3.4))
xs, zs = a['profile']
ax.fill_between(xs, 0, zs, color=fs.C.get('muted', '0.7'), alpha=0.6, label=f'bar {1e3 * v:.0f} mm')
for i, leg in enumerate(('FL', 'FR', 'RL', 'RR')):
    ax.plot(a['feet'][:, i, 0], a['feet'][:, i, 2], lw=0.9, label=leg)
ax.set(xlim=(0.0, 1.0), ylim=(-0.01, 0.16), xlabel='foot x (m)', ylabel='foot centre z (m)', title=f'TI06 seed {SEED}: four feet over a {1e3 * v:.0f} mm bar')
ax.legend(fontsize=7, ncol=5, loc='upper left')
fig.tight_layout(); fs.save(fig, HERE / 'figures' / 'TI06_feet'); plt.close(fig)
