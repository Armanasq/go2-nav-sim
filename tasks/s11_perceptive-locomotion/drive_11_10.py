#!/usr/bin/env python3
"""usage: python3 drive_11_10.py <tag> [runs]  -- run.py's t1110 `runs` times from A, writes results/11.10_fix_<tag>.json only
(no acceptance verdict, no pooled.json)."""
import json
import sys
import threading
import time

import run as R
from rclpy.executors import SingleThreadedExecutor

tag, runs = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 5
R.rclpy.init()
node = R.Bot()
ex = SingleThreadedExecutor()
ex.add_node(node)
sp = threading.Thread(target=ex.spin, daemon=True)
sp.start()
t_w = time.time() + 10
while node.now() == 0 and time.time() < t_w:
    time.sleep(0.1)
try:
    f, gait = R.TASKS['11.10']
    R.stack(node, gait)
    R.z_floor(node)
    t0 = time.time()
    met, figs = f(node, name=f'11.10_fix_{tag}', runs=runs)
    (R.RES / f'11.10_fix_{tag}.json').write_text(json.dumps(R.jsonable(dict(metrics=met, outputs=figs, wall_s=time.time() - t0,
        load=R.os.getloadavg())), indent=1) + '\n')
    print({k: met[k] for k in ('n_runs', 'n_runs_passed', 'n_reached')}, flush=True)
finally:
    node.send(0.0, 0.0)
    ex.shutdown()
    sp.join(5.0)
    node.destroy_node()
    R.rclpy.try_shutdown()
