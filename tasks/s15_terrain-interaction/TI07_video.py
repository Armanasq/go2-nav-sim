"""TI07 demonstration video: held-out seed 1001's gap (the widest of the ten, 109 mm at x = 0.45 m) crossed at 5x, one file.
Run under the render lock: flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI07_video.py
(MUJOCO_GL=glfw, DISPLAY set)."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

SEED, SPEED = 1001, 5.0
S5 = ti.stage('s05_terrain')
w = round(float(np.random.default_rng(SEED).uniform(0.06, 0.14)), 3)
mp4 = HERE / 'media' / 'TI07_gap.mp4'
mp4.parent.mkdir(exist_ok=True)
rec = S5.G.Lapse(S5.G.model_for(S5.S.gap_scene(w)), mp4, speed=SPEED, t_skip=S5.SPAWN_S, distance=1.5, azimuth=90, elevation=-8)
r, _ = S5.course_trial('gap', w, rec=rec)
S5.G.finish(rec, None, None, HERE, {})
print(f'gap {w}: {r["outcome"]}, completed {r["completed"]}', flush=True)
