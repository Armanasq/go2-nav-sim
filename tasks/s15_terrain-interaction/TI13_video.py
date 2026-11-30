"""TI13 demonstration video: held-out seed 1000 (the same run as in the task), camera looking down the path from the hinge side with the
contact forces drawn; a still is saved at the end. Run under the render lock:
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI13_video.py [seed]  (MUJOCO_GL=glfw, DISPLAY set)."""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_TI13 as T  # noqa: E402
import sim  # noqa: E402

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 1000
entry = json.load(open(HERE / 'acceptance.json'))['TI13']
mp4 = HERE / 'media' / 'TI13_door.mp4'
mp4.parent.mkdir(exist_ok=True)
row = T.one_seed(seed, entry, lambda m: sim.Recorder(m, mp4, width=960, height=540, distance=1.7, azimuth=150, elevation=-35, contacts=True))
print({k: row.get(k) for k in ('success', 'door_angle_at_pass_deg', 'peak_door_force_N', 'max_tilt_deg', 'video', 'still')}, flush=True)
