"""PB11 demonstration video: the tap sequence (com_shift, three taps, return) on one seed in the 'tap' world, with contact points and
forces drawn. Run under the render lock:
    flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s13_posture-and-gestures/PB11_video.py [seed] [azimuth]
Writes media/PB11_tap_the_ground.mp4 and .png (default seed 1000, the first held-out seed: the same run as in results/PB11.json)."""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_PB11 as T  # noqa: E402

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 1000
az = float(sys.argv[2]) if len(sys.argv) > 2 else 225.0
entry = json.loads((HERE / 'acceptance.json').read_text())['PB11']
video = HERE / 'media' / 'PB11_tap_the_ground.mp4'
r, L = T.run_one(seed, 'tap', entry, lambda m: T.sim.Recorder(m, video, width=960, height=540, distance=1.25, azimuth=az, elevation=-24, contacts=True))
print(seed, r['status'], [round(1e3 * x) for x in r['latency_s']], 'ms; total', round(r['total_s'], 2), 's')
