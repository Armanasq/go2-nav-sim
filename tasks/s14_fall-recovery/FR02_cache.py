"""FR02 development helper: cache raw simulate() arrays (force, truth, req) per seed so detector designs can be compared offline.
usage: python FR02_cache.py SEED [SEED ...]   -> <tempdir>/fr02/<kind>_<seed>.npz  (tuning/development seeds only)"""
import json, pathlib, sys, tempfile
import numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import task_FR02 as T
ac = json.load(open(pathlib.Path(__file__).parent / 'acceptance.json'))['FR02']
out = pathlib.Path(tempfile.gettempdir()) / 'fr02'; out.mkdir(exist_ok=True)
for sd in map(int, sys.argv[1:]):
    for kind in ('trot', 'tip', 'drop'):
        r = T.simulate(kind, sd, ac['conditions'])
        np.savez_compressed(out / f'{kind}_{sd}.npz', **{k: r[k] for k in ('t', 'F', 'Fm', 'truth', 'req', 'tilt', 'det')}, axis=np.array(r.get('axis', (0, 0, 0))), fs=r['friction_scale'])
    print(sd, flush=True)
