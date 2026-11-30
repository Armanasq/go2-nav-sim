import sys, time, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import numpy as np
from FR17_chain import *
from multiprocessing import Pool
def job(a):
    seed, F, dr, dur, arm = a
    o = run_mission_chain(seed, force=F, direction=dr, dur=dur, probe=True, arm=arm)
    p = np.array(o['prior_at_fall'][:2]) if 'prior_at_fall' in o else None
    return (seed, F, dr, dur, arm, o.get('stage'), o.get('posture'), None if 't_detect' not in o else round(o['t_detect'], 2),
            None if 'rest_xy' not in o else np.round(np.array(o['rest_xy']) - np.array(o['true_at_detect']) + 0, 2).tolist(),
            None if 'rest_xy' not in o else np.round(o['rest_xy'], 2).tolist(), round(o['path_len'], 2), o.get('gait_fault'))
if __name__ == '__main__':
    jobs = [(s, F, dr, 0.12, 0.0) for s in (0, 1, 2, 3, 4, 5) for dr in ((0, 1), (0, -1)) for F in (330, 360, 400, 450)]
    with Pool(12) as p:
        for r in p.imap(job, jobs): print(r, flush=True)
