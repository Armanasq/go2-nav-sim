#!/usr/bin/env python3
"""9.11 repeat mapping runs with other slam_toolbox map-occupancy parameters, each run on a fresh stack, each map scored by A.score_map.
usage: /usr/bin/python3 fix_9_11.py <tag> <world> <N> "<slam args>"      e.g. a room 1 "-p occupancy_threshold:=0.4"
-> results/9.11_<tag>_<world>.json; maps in results/9.11_maps/; logs results/runs/9.11_<tag>_<world>K.csv. Uses fix_9_11_up.sh."""
import json, os, sys
import numpy as np
import run as R
import compare_9_11 as C

tag, world, n, args = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4] if len(sys.argv) > 4 else ''
os.environ.setdefault('FIXLOGS', '/tmp/fix_73/logs')
MAPS = R.RES / '9.11_maps'; MAPS.mkdir(exist_ok=True)
out = R.RES / f'9.11_{tag}_{world}.json'
res = []
for k in range(1, n + 1):
    name = f'9.11_{tag}_{world}{k}'
    R.sh(f'bash fix_9_11_up.sh map {world}', timeout=600, env={'SLAM_ARGS': args})
    R.drive(world, name)
    R.sh(f'ros2 run nav2_map_server map_saver_cli -f {MAPS / name} --free 0.19 --ros-args -p use_sim_time:=true', timeout=120)
    R.stop()
    log = R.A.load_log(R.RUNS / f'{name}.csv')
    anc = R.A.anchor(log['gt'], log['est'])
    sm = R.A.score_map(world, MAPS / f'{name}.yaml', anc)
    f = sm['fitted']
    outline = R.A.mapcmp.visible_outline(R.A.truth(world), R.A.mw.A)[0]
    occ = f['grid'] == R.A.mapcmp.OCC
    m = dict(name=name, iou_fitted=f['iou_occupied'], precision_1cell=f['precision_1cell'], recall_1cell=f['recall_1cell'],
             fit_shift_m=sm['fit_shift_m'], mapped_per_outline=round(float(occ.sum() / outline.sum()), 2),
             outline_hit_exactly=round(float((occ & outline).sum() / outline.sum()), 3),
             timeouts=len({l for l, p in zip(log['leg'], log['phase']) if p == 'timeout'}))
    m['native'] = {k: round(float(v), 4) for k, v in C.native_iou(world, MAPS / f'{name}.yaml', None if sm['fit'] is None else np.array(sm['fit'])).items()}
    res.append(m); print(m, flush=True)
    json.dump(dict(tag=tag, world=world, slam_args=args, runs=res), open(out, 'w'), indent=1)
