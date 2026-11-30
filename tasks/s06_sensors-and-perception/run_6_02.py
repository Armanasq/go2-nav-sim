#!/usr/bin/env python3
"""python3 run_6_02.py [runs]: the official 6.02 (run.py run(), acceptance.json) with 6.02's own logs dir and simulator start."""
import pathlib, sys, subprocess, time
import run as R
LOG = pathlib.Path('/tmp/fix_72/logs'); LOG.mkdir(parents=True, exist_ok=True)
R.LOGS = LOG
def start(n, world):
    subprocess.run(['bash', str(R.ROOT / 'scripts/stop.sh')], check=False)
    n.tf.clear(); time.sleep(3)
    subprocess.Popen(['ros2', 'launch', 'go2_nav_sim', 'sim.launch.py', f'world:={R.WORLDS[world]}', 'headless:=True'],
                     stdout=open(LOG / 'sim.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    n.grab(R.Imu, 'imu/data', timeout=300)
    n.tf.clear(); n.stand(5.0)
R.start_stack = start
if len(sys.argv) > 1: R.ACC['6.02']['runs'] = int(sys.argv[1])
if __name__ == '__main__':
    R.rclpy.init(); n = R.Probe()
    try:
        R.run(n, '6.02', False)
    finally:
        n.send(0.0); subprocess.run(['bash', str(R.ROOT / 'scripts/stop.sh')], check=False)
