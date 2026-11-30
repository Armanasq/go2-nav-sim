#!/usr/bin/env python3
"""9.04 fix runner: N mapping runs of the rooms, each on a fresh stack, slam_toolbox with this task's own parameters
(params/9.04_slam.yaml: a scan every 0.05 m / 0.05 rad / 0.1 s instead of 0.15 / 0.15 / 0.3), scored with run.py's score_mapping.
usage: /usr/bin/python3 fix_9_04.py <tag> <N> [YAML=params/9.04_slam.yaml] [slam_toolbox -p args ...]   -> results/9.04_<tag>.json
run.py 9.04 calls run_task(). Logs of the stack go to $FIXLOGS (default logs/9.04), runs to results/runs/rooms_<tag>K.*"""
import json, os, sys
import run as R

YAML = str(R.HERE / 'params/9.04_slam.yaml')
WORST = dict(slam_rmse_m=max, slam_end_m=max, precision_1cell=min, recall_1cell=min, fit_shift_m=max, timeouts=max)


def map_once(name, args='', yaml=YAML):
    for _ in range(3):                         # a bring-up under heavy machine load can time out: try again
        rc = R.sh('bash fix_9_04_up.sh map rooms', timeout=600,
                  env={'ODOM': 'lidar', 'SLAM_ARGS': args, 'SLAMYAML': yaml, 'FIXLOGS': os.environ.get('FIXLOGS', str(R.HERE / 'logs/9.04'))})[0]
        if rc == 0:
            break
    else:
        sys.exit('stack did not come up')
    if os.environ.get('FIXBAG'):               # record the inputs of slam_toolbox (to replay other parameters on the same walk)
        os.makedirs('/tmp/fix_73/bags', exist_ok=True)
        R.sh(f'rm -rf /tmp/fix_73/bags/{name}; (setsid ros2 bag record -o /tmp/fix_73/bags/{name} /scan /tf /tf_static /clock >/dev/null 2>&1 &)')
    R.drive('rooms', name)
    R.sh(f'ros2 run nav2_map_server map_saver_cli -f {R.MAPS / name} --free 0.19 --ros-args -p use_sim_time:=true', timeout=120)
    R.stop()
    return R.score_mapping('rooms', name)


def run_task(tid, n=None, tag='fix'):
    """The mapping repeated n times (acceptance.json runs, at least 10 for a test that was flaky); judged on the worst value of
    each check over the runs, with every run's numbers listed under run_list."""
    n = n or max(R.ACC[tid].get('runs', 1), 10)
    per_run = {k: c for k, c in R.ACC[tid]['checks'].items() if k != 'pass_rate'}
    outs = [(f'rooms_{tag}{k}',) + tuple(map_once(f'rooms_{tag}{k}')) for k in range(1, n + 1)] if not R.RESCORE else \
           [(f'rooms_{tag}{k}',) + tuple(R.score_mapping('rooms', f'rooms_{tag}{k}')) for k in range(1, n + 1)]
    m = dict(outs[0][1])
    m['run_list'] = [dict(name=o[0], passed=all(R.check(per_run, o[1]).values()), **{k: o[1][k] for k in per_run}, walked_m=o[1]['walked_m'])
                     for o in outs]
    for k, f in WORST.items():
        m[k] = f(o[1][k] for o in outs)
    m['pass_rate'] = round(sum(r['passed'] for r in m['run_list']) / n, 3)
    m['worst_of_runs'] = n
    m['slam_toolbox_params'] = 'params/9.04_slam.yaml'
    o = outs[0]
    R.draw_mapping(tid, 'rooms', o[2], o[3], o[4], f'{tid} rooms: saved map of run 1 after the rigid fit (moved {o[1]["fit_shift_m"]:.2f} m), '
                   f'precision {o[1]["precision_1cell"]:.2f}, recall {o[1]["recall_1cell"]:.2f}')
    return R.judge(tid, m, f'python3 run.py {tid}  ({n} runs of fix_9_04_up.sh map rooms with params/9.04_slam.yaml; drive.py rooms; map_saver_cli)')


if __name__ == '__main__':
    tag, n = sys.argv[1], int(sys.argv[2])
    rest = [a for a in sys.argv[3:] if not a.startswith('YAML=')]
    yaml = next((a[5:] for a in sys.argv[3:] if a.startswith('YAML=')), YAML)
    res = []
    for k in range(1, n + 1):
        name = f'rooms_{tag}{k}'
        m = map_once(name, ' '.join(rest), yaml)[0]
        per_run = {c: v for c, v in R.ACC['9.04']['checks'].items() if c != 'pass_rate'}
        r = dict(name=name, passed=all(R.check(per_run, m).values()), **{x: m[x] for x in per_run}, walked_m=m['walked_m'], recall=m['recall_1cell'])
        res.append(r); print(r, flush=True)
        json.dump(dict(tag=tag, slam_args=' '.join(rest), yaml=yaml, runs=res, passed=sum(x['passed'] for x in res), n=len(res)), open(R.RES / f'9.04_{tag}.json', 'w'), indent=1)
