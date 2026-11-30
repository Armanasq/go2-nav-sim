"""TI03 demonstration video: held-out seed 1000, weight shift, FL foot onto the platform, hold, retrace. One file, run under the render lock:
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI03_video.py  (MUJOCO_GL=glfw, DISPLAY set)."""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_TI03 as T  # noqa: E402
import sim  # noqa: E402

entry = json.load(open(HERE / 'acceptance.json'))['TI03']
mp4 = HERE / 'media' / 'TI03_place_foot.mp4'
mp4.parent.mkdir(exist_ok=True)
rf = lambda m: sim.Recorder(m, mp4, width=960, height=540, distance=1.5, azimuth=60, elevation=-14, contacts=True)  # noqa: E731
row = T.one_seed(1000, entry, T.nominal_scene(), rf)
print({k: row.get(k) for k in ('success', 'press_force_min_N', 'placement_error_m', 'video')}, flush=True)
