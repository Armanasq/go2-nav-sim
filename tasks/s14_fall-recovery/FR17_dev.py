import sys, time, pathlib, json
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import numpy as np
from FR17_chain import *
seed = int(sys.argv[1]); mode = sys.argv[2] if len(sys.argv) > 2 else 'fix'
t0 = time.time()
o = run_mission_chain(seed, shove=(mode != 'base'), reassess=(mode != 'naive'))
skip = ('trace', 'est', 'plans')
print({k: (np.round(v, 3).tolist() if isinstance(v, (float, np.ndarray)) else v) for k, v in o.items() if k not in skip}, 'wall', round(time.time() - t0, 1))
