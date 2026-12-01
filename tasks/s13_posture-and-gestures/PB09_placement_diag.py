"""PB09 development diagnostic: python PB09_placement_diag.py task_PB09.py 3,6,8 [--joints] prints, per seed (not held-out), the FL world distance from its first sample at t = 1, 2, 5, 6, 6.5, 7 s and the end joint errors."""
import sys, importlib.util, pathlib, json
sys.path.insert(0, "/home/arman/project/slam_paper/go2-nav-sim/skills")
import motionlab, numpy as np
mod = sys.argv[1]; seeds = [int(s) for s in sys.argv[2].split(',')]
sd = pathlib.Path('/home/arman/project/slam_paper/go2-nav-sim/tasks/s13_posture-and-gestures')
spec = importlib.util.spec_from_file_location('tk', sd/mod); tk = importlib.util.module_from_spec(spec); spec.loader.exec_module(tk)
entry = json.load(open(sd/'acceptance.json'))['PB09']
ml = tk.ml
ctl = tk.WorldLanding()
skill = ml.Skill('w', tk.plan, ctl, precondition=ml.standing, safety=ml.Safety(), timeout=1.0, tol=0.03, done=ctl.done)
for s in seeds:
    m, d, c = ml.perturbed_start(s, entry['conditions'])
    r = ml.run_skill(m, d, skill)
    lg = r['log']; t = lg['t']; xy = lg['foot_xy'].reshape(-1, 4, 2)[:, 0]
    pe = np.linalg.norm(xy[-1]-xy[0])
    at = lambda tt: xy[np.searchsorted(t, tt)]
    ds = [np.linalg.norm(at(tt)-xy[0])*1e3 for tt in (1.0, 2.0, 5.0, 6.0, 6.5, 7.0)]
    st = lg['foot_xy'].reshape(-1,4,2)[:, 1:]
    slip = np.linalg.norm(st[-1]-st[0], axis=1)*1e3
    print(f"seed {s} {r['status']} place {pe*1e3:.2f}mm | t=1,2,5,6,6.5,7: " + ' '.join(f'{x:.2f}' for x in ds) + f" | other feet net move mm {slip.round(2)} | base dxy {((lg['base'][-1,:2]-lg['base'][0,:2])*1e3).round(2)}", flush=True)
    if '--joints' in sys.argv:
        print('  err vs q_cmd', np.round(lg['q'][-1]-ctl.q_cmd,3), 'vs plan', np.round(lg['q'][-1]-lg['q_ref'][-1],3), 'dq max', np.abs(lg['dq'][-1]).max().round(3), 't_end', t[-1])
