"""Render the held-out seed 1000 video of PB07 (the acceptance run was made without --video; the run is deterministic).
usage: MUJOCO_GL=glfw DISPLAY=:1 flock /tmp/go2_render.lock python PB07_video.py"""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_PB07 as T  # noqa: E402
import sim  # noqa: E402

entry = json.loads((HERE / 'acceptance.json').read_text())['PB07']
entry['heldout_seeds'] = [1000]
video = HERE / 'media' / 'PB07_shift_weight_rear.mp4'
rec = lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.4, azimuth=150, elevation=-12, contacts=True)  # noqa: E731
measured, runs, ans = T.evaluate_with_probe(entry, 'heldout', rec_seed=1000, rec_factory=rec)
print(runs[0]['video'], runs[0]['still'], measured['rear_load_share'])
