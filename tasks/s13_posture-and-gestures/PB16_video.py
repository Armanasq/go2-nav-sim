"""PB16 demonstration video: the dance of one held-out seed (1000) rendered once, no new measurement. Usage: PB16_video.py <out.mp4>"""
import json
import pathlib
import sys

import task_PB16 as T
import sim

entry = json.loads((T.HERE / 'acceptance.json').read_text())['PB16']
out = pathlib.Path(sys.argv[1])
rec = lambda m: sim.Recorder(m, out, width=960, height=540, distance=2.0, azimuth=60, elevation=-12, contacts=True)  # noqa: E731
r = T.one_run(1000, entry, rec_factory=rec)
print(r['video'], r['still'], round(r['t_end'], 2), r['standing'])
