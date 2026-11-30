"""MP11 demonstration video: re-runs the first held-out seed with the recorder (results are not rewritten)."""
import json, pathlib, sys, types
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import mp_common as mc, task_MP11 as t
ml = mc.ml
here = pathlib.Path(__file__).resolve().parent
entry = json.load(open(here / 'acceptance.json'))['MP11']
s = entry['heldout_seeds'][0]
m, d, cond = ml.perturbed_start(s, entry['conditions'])
rec = mc.TraceRecorder(m, here / 'media/MP11_pause_resume.mp4', width=960, height=540, distance=1.5, azimuth=150, elevation=-12, contacts=True)
row = t.seed_fn(m, d, cond, rec, entry)
v = rec.close(); rec.still(d, here / 'media/MP11_pause_resume.png'); rec.__exit__()
print(v, row['success_rate'], row['completion_delay_error_s'])
