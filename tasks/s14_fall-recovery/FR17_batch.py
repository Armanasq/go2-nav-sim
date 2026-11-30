import sys, time, pathlib, json
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import numpy as np
from FR17_chain import *
from multiprocessing import Pool
def job(a):
    seed, mode = a
    t0 = time.time()
    o = run_mission_chain(seed, shove=(mode != 'base'), reassess=(mode in ('fix', 'base')), running=(mode == 'running'))
    keep = {k: v for k, v in o.items() if k not in ('trace', 'est', 'plans', 'cond', 'recovery_phases')}
    keep['mode'] = mode; keep['wall'] = round(time.time() - t0)
    return keep
if __name__ == '__main__':
    seeds = [int(x) for x in sys.argv[1].split(',')]; modes = sys.argv[2].split(',')
    jobs = [(s, md) for s in seeds for md in modes]
    with Pool(min(len(jobs), 14)) as p:
        for r in p.imap(job, jobs):
            ra = r.get('reassess')
            print(r['seed'], r['mode'], 'stage', r['stage'], 'post', r.get('attempts'), 'dir', r.get('shove_dir'), 'F', round(r['shove_N']), 'tdet', r.get('t_detect'),
                  'delay', r.get('resume_delay_s'), 'arr', r['arrived'], 'err', round(r['final_err'], 3), 'coll', r['n_collisions'], r.get('first_hit'), 'path', round(r['path_len'], 2), 'driven', round(r['driven_len'], 2), 'ratio', round(r['driven_len'] / 4.13, 3),
                  'fix', None if not isinstance(ra, dict) else (np.round(ra['prior_err'], 2).tolist(), np.round(ra['fix_err'], 3).tolist()), 'wall', r['wall'], flush=True)
