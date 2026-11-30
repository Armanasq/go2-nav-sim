"""7.11 support: a second EKF (same robot_localization node, params/7.11_ekf.yaml) that fuses lidar_odom_se2 (yaw from the scans)
and the gyro rate, publishing /odom_711 with no TF. Started next to the stack's own EKF, which still drives the follower."""
import os
import pathlib
import signal
import subprocess

HERE = pathlib.Path(__file__).resolve().parent


def ekf_proc(logs, **over):
    args = ['ros2', 'run', 'robot_localization', 'ekf_node', '--ros-args', '--params-file', str(HERE / 'params/7.11_ekf.yaml'),
            '-r', '__node:=odom_ekf_711', '-r', 'odometry/filtered:=/odom_711'] + [a for k, v in over.items() for a in ('-p', f'{k}:={v}')]
    return subprocess.Popen(args, stdout=open(logs / 'odom_ekf_711.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)


if __name__ == '__main__':       # python3 fix_7_11.py [run|one]: task 7.11 of run.py with private logs; 'one' = a single run
    import sys
    import rclpy
    import run as R
    R.LOGS = pathlib.Path('/tmp/fix_77/logs'); R.LOGS.mkdir(parents=True, exist_ok=True)
    if sys.argv[1:] == ['one']:
        R.ACC['7.11']['runs'] = 1
    rclpy.init(); n = R.Probe()
    try:
        R.run(n, '7.11')
    finally:
        n.send(0.0)
