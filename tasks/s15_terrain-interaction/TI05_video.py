"""TI05 demonstration video: held-out seed 1001 (the highest of the ten, 81 mm, edge 0.451 m): climbed, then descended backward, at 8x, one file.
Run under the render lock: flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI05_video.py
(MUJOCO_GL=glfw, DISPLAY set)."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

SEED, SPEED = 1001, 8.0
S5 = ti.stage('s05_terrain')
rng = np.random.default_rng(SEED)
h, x_e = round(float(rng.uniform(0.05, 0.10)), 3), round(float(rng.uniform(0.45, 0.53)), 3)
mp4 = HERE / 'media' / 'TI05_step_down.mp4'
mp4.parent.mkdir(exist_ok=True)
rec = S5.G.Lapse(S5.G.model_for(S5.S.step_scene(h, x_e, S5.STEP['length'])), mp4, speed=SPEED, t_skip=S5.SPAWN_S,
                 distance=1.5, azimuth=90, elevation=-8)
r, _ = S5.step_trial(h, x_e, rec=rec, down=True)
S5.G.finish(rec, None, None, HERE, {})
print(f'h {h} x_edge {x_e}: up {r["up"]}, down {r["down"]}, descent_success {r["descent_success"]}', flush=True)
