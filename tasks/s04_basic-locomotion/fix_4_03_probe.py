"""Probe for 4.03: constant vx for 10 s, mean trunk speed from x(t) over t in 3..11 s. KEEP=1 reuses the stack."""
import sys, os, math, subprocess, time, numpy as np
import run as r

def up():
    subprocess.run(['bash', 'scripts/stop.sh'], cwd=r.ROOT)
    r.wait_for(lambda: not r.ok('ss -ltn | grep -q ":11375 "'), 40, 'port')
    subprocess.Popen(['ros2', 'launch', str(r.HERE / 'launch/sim_gait.launch.py'), f'gait:={r.GAIT["default"]}'], cwd=r.ROOT,
                     stdout=open('/tmp/fix_75/sim.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    r.wait_for(lambda: r.ok('timeout 10 gz stats -d 1 | grep -q Factor'), 300, 'gazebo')
    r.wait_for(lambda: r.ok('timeout 10 ros2 topic echo --once /imu/data --no-daemon'), 150, '/imu/data')
    time.sleep(8)

if __name__ == '__main__':
    if not os.environ.get('KEEP'): up()
    r.STATE['gait'] = 'default'; r.node()
    for vx in [float(a) for a in sys.argv[1:]]:
        run = r.drive(f'4.03_probe_{vx}', [(10.0, vx, 0, 0)])
        t, x = run['t'], run['x']; m = (t > 3) & (t < 11)
        print(f'vx_cmd {vx:.3f}  x_end {x[-1]:+.3f} y_end {run["y"][-1]:+.3f}  v_fit {np.polyfit(t[m], x[m], 1)[0]:+.4f} m/s  yaw {math.degrees(run["yaw"][-1]):+.1f}', flush=True)
    r.node().send()
