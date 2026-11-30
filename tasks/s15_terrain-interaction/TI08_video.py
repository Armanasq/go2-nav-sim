"""TI08 demonstration: one stepping-stone crossing at 6x (video) and the top view of the four foot tracks over the stones from the
same run. usage under the render lock: flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI08_video.py [seed]
(MUJOCO_GL=glfw, DISPLAY set)."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402
import task_TI08 as t8  # noqa: E402

SEED = int(sys.argv[1]) if len(sys.argv) > 1 else 1000
S5 = ti.stage('s05_terrain')
mp4 = HERE / 'media' / 'TI08_stones.mp4'
mp4.parent.mkdir(exist_ok=True)
rec = S5.G.Lapse(S5.G.model_for(t8.stones_scene(SEED, f'TI08_stones_s{SEED}')), mp4, speed=6.0, t_skip=S5.SPAWN_S, distance=1.7,
                 azimuth=90, elevation=-10)
row, pose = t8.trial(SEED, rec)
S5.G.finish(rec, pose.d, HERE / 'media' / 'TI08_stones.png', HERE, {})
print({k: row[k] for k in ('outcome', 'success', 'stone_margin_min_m', 'min_foot_z_m', 'max_placement_error_m')}, flush=True)

import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402
log = pose.log(0)
fig, ax = plt.subplots(figsize=(7.0, 3.4))
for x0, x1, y0, y1 in t8.layout(SEED)[1:-1]:
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc='0.85', ec='0.4', lw=0.7))
    ax.add_patch(Rectangle((x0 + 0.03, y0 + 0.03), x1 - x0 - 0.06, y1 - y0 - 0.06, fc='none', ec='0.6', lw=0.5, ls=':'))
ax.axvspan(0.0, t8.X_START_END, color='0.9'); ax.axvspan(t8.X_END_START, 1.6, color='0.9')
for i, leg in enumerate(('FL', 'FR', 'RL', 'RR')):
    f = log['feet'][:, i]
    ax.plot(f[:, 0], f[:, 1], lw=0.9, label=leg)
ax.set(xlim=(0.0, 1.6), ylim=(-0.32, 0.32), aspect='equal', xlabel='x (m)', ylabel='y (m)',
       title=f'TI08 seed {SEED}: foot tracks over the stones (dotted: 30 mm foothold zone)')
ax.legend(fontsize=7, ncol=4, loc='upper right')
fig.tight_layout(); fs.save(fig, HERE / 'figures' / 'TI08_feet'); plt.close(fig)
