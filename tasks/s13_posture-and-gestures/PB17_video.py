"""PB17 demonstration video: re-renders held-out seed 1000 (wave) with the frozen task file, and prints the seed's metrics for comparison
with results/PB17.json. usage (inside flock /tmp/go2_render.lock): python PB17_video.py"""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(q for q in HERE.parents if (q / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(HERE), str(ROOT / 'skills')]
import motionlab  # noqa: E402,F401  (adds the module directories to sys.path)
import task_PB17 as t  # noqa: E402

entry = json.loads((HERE / 'acceptance.json').read_text())['PB17']
mp4 = HERE / 'media' / 'PB17_interrupted_wave.mp4'
fac = lambda m: t.sim.Recorder(m, mp4, width=960, height=540, distance=1.6, azimuth=125, elevation=-12, contacts=True)  # noqa: E731
o, ctx, cond = t.run_cancel(1000, entry, fac)
print('video ok', ctx[2].video.ok)
tr = t.analyse_cancel(o, ctx)
ctx[2].video.close(); ctx[2].video.still(ctx[1], mp4.with_suffix('.png')); ctx[2].video.__exit__()
print({k: o[k] for k in ('cancelled', 'cancel_latency_s', 'recovery_s', 'max_tilt_deg', 'touchdown_speed_m_s', 'min_com_margin_m', 't_cancel_planned_s')})
