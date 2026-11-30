#!/usr/bin/env python3
"""9.04: replay the recorded inputs of a rooms mapping run (/scan, /tf, /clock in /tmp/fix_73/bags/<name>) through
slam_toolbox with other parameters, and score the saved map like run.py does.
usage: /usr/bin/python3 fix_9_04_replay.py <tag> <bag name>[,<bag name>...] [-p name:=value ...]
Run only while no live stack of this ROS domain is up. Prints one line per bag; appends to results/9.04_replay.jsonl."""
import json, os, subprocess, sys, time
import run as R, analysis as A

tag, bags, args = sys.argv[1], sys.argv[2].split(','), sys.argv[3:]
ROOT = R.HERE.parents[1]
for bag in bags:
    out = f'{R.MAPS}/{bag}_rp_{tag}_{os.getpid()}'
    slam = subprocess.Popen(f'{os.environ.get("PIN", "")} ros2 run slam_toolbox {os.environ.get("NODE", "async_slam_toolbox_node")} --ros-args --params-file {ROOT}/src/go2_nav_sim/config/slam.yaml '
                            f'-p map_frame:=slam_map2 -p transform_publish_period:=0.05 -p use_sim_time:=true {" ".join(args)}',
                            shell=True, executable='/bin/bash', stdout=open(f'/tmp/fix_73/replay_slam_{os.getpid()}.log', 'w'), stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    time.sleep(6)
    subprocess.run(f'ros2 bag play /tmp/fix_73/bags/{bag} -r 1 >/dev/null 2>&1', shell=True, executable='/bin/bash')
    time.sleep(3)
    R.sh(f'ros2 run nav2_map_server map_saver_cli -f {out} --free 0.19 --ros-args -p use_sim_time:=true -r map:=/map', timeout=120)
    os.killpg(slam.pid, 15); slam.wait(); time.sleep(2)
    log = A.load_log(R.RUNS / f'{bag}.csv')
    anc = A.anchor(log['gt'], log['est'])
    sm = A.score_map('rooms', pathlib_yaml := __import__('pathlib').Path(out + '.yaml'), anc)
    r = dict(bag=bag, tag=tag, args=' '.join(args), precision=sm['fitted']['precision_1cell'], recall=sm['fitted']['recall_1cell'],
             fit_shift=sm['fit_shift_m'], fit_failed=sm['fit_failed'],
             drops=[l.split('time ')[1].split(' ')[0] for l in open(f'/tmp/fix_73/replay_slam_{os.getpid()}.log') if 'dropping' in l])
    print(r, flush=True)
    open(R.RES / '9.04_replay.jsonl', 'a').write(json.dumps(r) + '\n')
