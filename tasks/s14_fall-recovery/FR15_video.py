"""FR15 demonstration video: replays held-out seed 1000 of task_FR15.trial with a recorder (no new numbers).
Run: flock /tmp/go2_render.lock python tasks/s14_fall-recovery/FR15_video.py"""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR15 as T  # noqa: E402

entry = json.loads((HERE / 'acceptance.json').read_text())['FR15']
seed = entry['heldout_seeds'][0]
m0, _, _ = T.S.scene(seed)
out = HERE / 'media' / 'FR15_recovery_to_walk.mp4'
rec = T.sim.Recorder(m0, out, width=960, height=540, distance=1.7, azimuth=150, elevation=-18, contacts=True)
def on_step(m, d):
    if rec.n == 0:
        rec.n = int(round(d.time * rec.fps))       # the settle time before the get-up is not filmed
    rec(m, d)


r = T.trial(seed, entry, rec=on_step)
rec.m = r['m']; rec.close(); rec.still(r['d'], HERE / 'media' / 'FR15_recovery_to_walk.png'); rec.__exit__()
print(out, T.metrics(r)['fell'])
