"""MP09 demonstration video: re-runs the first held-out seed with the recorder (results are not rewritten)."""
import json, pathlib, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import mp_common as mc, task_MP09 as t
ml = mc.ml
here = pathlib.Path(__file__).resolve().parent
entry = json.load(open(here / 'acceptance.json'))['MP09']
s = entry['heldout_seeds'][0]
m, d, cond = ml.perturbed_start(s, entry['conditions'])
rec = mc.TraceRecorder(m, here / 'media/MP09_synchronised_legs.mp4', width=960, height=540, distance=1.5, azimuth=150, elevation=-12, contacts=True)
row = t.seed_fn(m, d, cond, rec, entry)
v = rec.close(); rec.still(d, here / 'media/MP09_synchronised_legs.png'); rec.__exit__()
print(v, row['success_rate'], row['leg_skew_s'], row['pitch_error_deg'])
