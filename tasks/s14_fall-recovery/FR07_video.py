"""FR07 demonstration video of one held-out seed (default 1000), re-running trial() unchanged. Run under flock /tmp/go2_render.lock."""
import json, pathlib, sys
HERE = pathlib.Path(__file__).resolve().parent; sys.path.insert(0, str(HERE))
import task_FR07 as T, sim, scenes as S  # noqa: E402,E401
seed = int(sys.argv[1]) if len(sys.argv) > 1 else 1000
acc = json.loads((HERE / 'acceptance.json').read_text())['FR07']
m0, _, _ = S.scene(seed)
rec = sim.Recorder(m0, HERE / 'media' / 'FR07_belly_down_getup.mp4', width=960, height=540, distance=1.7, azimuth=150, elevation=-18, contacts=True)
r = T.trial(seed, acc, rec=rec)
rec.m = r['m']; rec.close(); rec.still(r['d'], HERE / 'media' / 'FR07_belly_down_getup.png'); rec.__exit__()
print({k: v for k, v in r['metrics'].items() if k in ('recovery_s', 'peak_torque_frac', 'final_height_m', 'status')})
