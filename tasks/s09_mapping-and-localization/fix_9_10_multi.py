#!/usr/bin/env python3
"""9.10 screening: K kidnap trials on the stack that is already up (fix_9_10_up.sh loc rooms ...), the robot put back at the start and
AMCL re-initialised before each trial, the kidnap sequence of loc.py unchanged (3 s, teleport, 10 s turning, reset, 32 s turning, 3 s).
usage: /usr/bin/python3 fix_9_10_multi.py <tag> <K>  -> results/9.10_<tag>.json (recovered_m per trial), logs results/runs/9.10_<tag>K.csv"""
import csv, json, math, sys
import numpy as np, rclpy
import loc as L
import analysis as A
from gazebo_msgs.srv import SetEntityState

tag, K = sys.argv[1], int(sys.argv[2])
fit = json.load(open('results/9.10_map/rooms_score.json'))['fit']; to = json.load(open('acceptance.json'))['9.10']['to']
rclpy.init(); n = L.Loc(); res = []


def put(pose):
    req = SetEntityState.Request(); s = req.state; s.name, s.reference_frame = 'go2', 'world'
    s.pose.position.x, s.pose.position.y, s.pose.position.z = pose[0], pose[1], 0.30
    s.pose.orientation.z, s.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
    n.call(n.create_client(SetEntityState, '/gazebo/set_entity_state'), req)


for k in range(1, K + 1):
    put((-4.46, -1.6, 1.57)); n.spin_for(3.0); L.initial_pose(n, fit, (0, 0, 0)); n.spin_for(4.0)
    out = f'results/runs/9.10_{tag}{k}.csv'
    if '--wander' in sys.argv:
        import subprocess
        subprocess.run(['/usr/bin/python3', 'fix_9_10_loc.py', 'kidnap', '--miw', *map(str, fit), '--to', *map(str, to), '--out', out, '--wander'], capture_output=True)
    else:
        L.kidnap(n, fit, to, out, 32.0)
    rows = list(csv.DictReader(open(out)))
    col = lambda *c: np.array([[float(r[x]) for x in c] for r in rows])
    e, h, ok = A.pose_errors(A.apply(fit, col('est_x', 'est_y', 'est_yaw')), col('gt_x', 'gt_y', 'gt_yaw'))
    ph = np.array([r['phase'] for r in rows])[ok]
    m = dict(trial=k, before_m=round(float(e[ph == 'before'][-1]), 3), recovered_m=round(float(e[ph == 'settle'][-1]), 3),
             recovered_deg=round(float(h[ph == 'settle'][-1]), 1))
    m['passed'] = bool(m['before_m'] <= 0.15 and m['recovered_m'] <= 0.30); res.append(m); print(m, flush=True)
    json.dump(dict(tag=tag, trials=res, passed=sum(x['passed'] for x in res), n=len(res)), open(f'results/9.10_{tag}.json', 'w'), indent=1)
