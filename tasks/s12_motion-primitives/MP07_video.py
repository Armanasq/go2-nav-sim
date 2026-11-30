"""MP07 demonstration video: held-out seed 1000 (the first held-out seed, the same run as in results/MP07.json), recorded alone.
    DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/MP07_video.py"""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import mp_common as mc  # noqa: E402
import task_MP07 as T  # noqa: E402

ml = mc.ml
entry = json.loads((HERE / 'acceptance.json').read_text())['MP07']
m, d, cond = ml.perturbed_start(entry['heldout_seeds'][0], entry['conditions'])
rec = mc.TraceRecorder(m, HERE / 'media' / 'MP07_figure_eight.mp4', width=960, height=540, distance=1.5, azimuth=150, elevation=-12, contacts=True)
row = T.seed_fn(m, d, cond, rec, entry)
print(rec.close(), rec.still(d, HERE / 'media' / 'MP07_figure_eight.png'), row['hausdorff_m'], row['foot_rms_error_m'])
rec.__exit__()
