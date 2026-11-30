"""TI12 demonstration video: seed 1000 (a seed of the first, failed held-out run, used here as a demonstration only), camera on the left side so the foot meets the pad in
profile; a still is saved at the first frame with the pad 8 mm in. Run under the render lock:
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI12_video.py  (MUJOCO_GL=glfw, DISPLAY set)."""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_TI12 as T  # noqa: E402
import sim  # noqa: E402

entry = json.load(open(HERE / 'acceptance.json'))['TI12']
mp4 = HERE / 'media' / 'TI12_press_button.mp4'
png = HERE / 'media' / 'TI12_pressed.png'
seed = 1000


class Rec(sim.Recorder):
    saved = False

    def __call__(self, m, d):
        if not self.saved and d.mocap_pos[0][0] - self.p0 >= T.TRIGGER and self.ok:
            self.still(d, png); self.saved = True
        return super().__call__(m, d)


def factory(m):
    r = Rec(m, mp4, width=960, height=540, distance=1.1, azimuth=-100, elevation=-8, contacts=True)
    return r


rng = np.random.default_rng(20_000 + seed)
truth = np.array([rng.uniform(*T.X_FACE), rng.uniform(*T.Y_PAD), rng.uniform(*T.Z_PAD)])
scene = T.button_scene(*truth, name=f'TI12_button_s{seed}')
hat = T.perceive(scene, rng)
# the pad's rest x is the mocap start: read it from the scene's centre, face + half thickness
Rec.p0 = truth[0] + T.PAD_T / 2
row = T.one(seed, entry, scene, hat, T.PUSH, factory)
print({k: row.get(k) for k in ('skills_ok', 'press_depth_m', 'pressed_s', 'peak_press_force_N', 'video')}, flush=True)
