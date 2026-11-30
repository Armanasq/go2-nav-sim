"""FR06 demonstration video: one held-out fall (default seed 1000), trial() unchanged, arbiter on. Run under flock /tmp/go2_render.lock."""
import json, pathlib, sys
HERE = pathlib.Path(__file__).resolve().parent; sys.path.insert(0, str(HERE))
import task_FR06 as T, sim, scenes as S  # noqa: E402,E401
seed = int(sys.argv[1]) if len(sys.argv) > 1 else 1000
cond = json.loads((HERE / 'acceptance.json').read_text())['FR06']['conditions']
rec = sim.Recorder(S.scene(seed, cond)[0], HERE / 'media' / 'FR06_interrupt.mp4', width=960, height=540, distance=1.8, azimuth=140, elevation=-15, contacts=False)
r = T.trial(seed, 'fall', True, cond, rec=rec)
rec.m = r['m']; rec.close(); rec.still(r['d'], HERE / 'media' / 'FR06_interrupt.png'); rec.__exit__()
a = r['arb']; print(seed, 'takeover', r['t_take'], 'onset', r['t_onset'], a.why, r['posture'])
