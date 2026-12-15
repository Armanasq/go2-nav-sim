"""FR02 development helper: resting foot force of tips that end on the side, over many seeds outside every task list.
usage: python FR02_pop.py A B   (seeds A..B-1) -> <tempdir>/fr02/pop_A_B.json"""
import json, pathlib, sys, tempfile
import numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import task_FR02 as T
ac = json.load(open(pathlib.Path(__file__).parent / 'acceptance.json'))['FR02']
(pathlib.Path(tempfile.gettempdir()) / 'fr02').mkdir(exist_ok=True)
a, b = int(sys.argv[1]), int(sys.argv[2]); rows = []
for sd in range(a, b):
    r = T.simulate('tip', sd, ac['conditions']); F = r['F'][-500:].mean(0)
    rows.append(dict(seed=sd, fs=r['friction_scale'], payload=r['payload_kg'], axis=r['axis'], tilt=float(r['tilt'][-1]), F=F.tolist(), truth=r['truth'][-500:].mean(0).tolist()))
json.dump(rows, open(pathlib.Path(tempfile.gettempdir()) / 'fr02' / f'pop_{a}_{b}.json', 'w'))
