#!/usr/bin/env python3
"""9.01 fix runner: maps one_wall on a stack with this task's own slam_toolbox parameters (params/9.01_slam.yaml) and,
optionally, its own lidar odometry (fix_9_01_odom.py). Logs go to logs/9.01/, results to results/runs/9.01_*.
usage: /usr/bin/python3 fix_9_01.py <name> [gt|lidar] [fixodom]   -> prints the scored metrics, writes results/runs/<name>_score.json"""
import json, subprocess, sys

import run as R

WORLD = 'one_wall'
SCAN_ARGS = __import__('os').environ.get('F_SCAN_ARGS', '')      # extra pointcloud_to_laserscan parameters


def align_prior(slam, truth_outline_pts, guess, prior=10.0):
    """mapcmp.align with registration's degeneracy prior toward the guess (the run's anchor): a one-wall map has a rank-1 fit,
    so without it the fit slides along the wall by whatever the wall ends and the noise decide (9.01: 0.09 m on a perfect map)."""
    pose, matches, rms, ok, _ = A.mapcmp.registration.register(A.mapcmp.centres(slam, slam[0] == A.mapcmp.OCC), A.mapcmp.registration.LineMap(truth_outline_pts),
                                                        guess, sigma=0.05, trans_prior=prior, fix_yaw=False, iters=40)
    assert ok, 'alignment failed: too few occupied cells near the true outline'
    return pose, matches, rms


A = R.A
A.mapcmp.align = align_prior                # this process only


def up(odom, fixodom, yaml, odom_args=''):
    for _ in range(2):
        rc, out = R.sh('bash fix_9_01_up.sh map one_wall', timeout=600,
                       env={'ODOM': odom, 'SLAMYAML': str(R.HERE / yaml), 'ODOMFIX': '1' if fixodom else '', 'ODOM_ARGS': odom_args, 'SCAN_ARGS': SCAN_ARGS})
        if rc == 0:
            return
        print(out[-600:])
    sys.exit('stack did not come up')


def stop():
    R.sh('bash fix_9_01_stop.sh')


def map_once(name, odom='lidar', fixodom=False, yaml='params/9.01_slam.yaml', odom_args=''):
    if R.RESCORE:                                   # score the logs and maps on disk again
        return R.score_mapping(WORLD, name)
    up(odom, fixodom, yaml, odom_args)
    scans = R.RUNS / f'{name}_scans.npz'
    rec = subprocess.Popen([R.PY, 'fix_9_01_rec.py', str(scans)], cwd=R.HERE, stdout=subprocess.DEVNULL)
    try:
        R.drive(WORLD, name)
        R.sh(f'ros2 run nav2_map_server map_saver_cli -f {R.MAPS / (name + "_saver")} --free 0.19 --ros-args -p use_sim_time:=true', timeout=120)
    finally:
        rec.terminate(); rec.wait(30)
        stop()
    import fix_9_01_map
    print('  render', fix_9_01_map.render(scans, str(R.MAPS / name)))
    return R.score_mapping(WORLD, name)


CHECKS = dict(timeouts=max, slam_rmse_m=max, slam_end_m=max, precision_1cell=min, recall_1cell=min, fit_shift_m=max)


def run_task(tid):
    """9.01: three mapping runs on the fixed stack (the first, named one_wall, is the one other tasks read), judged on the worst
    value of each check over the runs, plus one run on ground-truth odometry with the same slam_toolbox parameters."""
    runs = [map_once(n, 'lidar', True) for n in ('one_wall', 'one_wall_2', 'one_wall_3')]
    m = dict(runs[0][0])
    per_run = {k: c for k, c in R.ACC[tid]['checks'].items()}
    m['runs'] = [dict(name=n, passed=all(R.check(per_run, r[0]).values()), **{k: r[0][k] for k in per_run}) for n, r in zip(('one_wall', 'one_wall_2', 'one_wall_3'), runs)]
    m['pass_rate'] = round(sum(r['passed'] for r in m['runs']) / len(runs), 3)
    for k, f in CHECKS.items():
        m[k] = f(r[0][k] for r in runs)             # the checks see the worst run
    m['walked_m'] = round(float(sum(r[0]['walked_m'] for r in runs) / len(runs)), 2)
    m['worst_of_runs'] = len(runs)
    m['slam_toolbox_params'] = 'params/9.01_slam.yaml'
    R.draw_mapping(tid, WORLD, runs[0][1], runs[0][2], runs[0][3], f'{tid} {WORLD}: saved map after the rigid fit (moved {runs[0][0]["fit_shift_m"]:.2f} m), '
                   f'precision {runs[0][0]["precision_1cell"]:.2f}, recall {runs[0][0]["recall_1cell"]:.2f}')
    g = map_once('one_wall_gtodom', 'gt', False)
    keys = ('timeouts', 'slam_rmse_m', 'slam_end_m', 'precision_1cell', 'recall_1cell', 'fit_shift_m', 'fit_failed', 'map_empty')
    m['with_gt_odom'] = {k: g[0][k] for k in keys}
    R.draw_mapping('9.01_gtodom', WORLD, g[1], g[2], g[3], f'9.01 on ground-truth odometry: precision {g[0]["precision_1cell"]:.2f}, recall {g[0]["recall_1cell"]:.2f}')
    return R.judge(tid, m, 'python3 run.py 9.01  (fix_9_01_up.sh map one_wall, 3 runs; fix_9_01_rec.py; fix_9_01_map.py)')


if __name__ == '__main__':
    name = sys.argv[1]; odom = sys.argv[2] if len(sys.argv) > 2 else 'lidar'
    m = map_once(name, odom, 'fixodom' in sys.argv, odom_args=next((a[5:] for a in sys.argv if a.startswith('args=')), ''))[0]
    keys = ('timeouts', 'walked_m', 'slam_rmse_m', 'slam_end_m', 'odom_end_m', 'precision_1cell', 'recall_1cell', 'fit_shift_m', 'fit_failed', 'map_empty')
    print('RESULT', name, json.dumps({k: m[k] for k in keys}))
