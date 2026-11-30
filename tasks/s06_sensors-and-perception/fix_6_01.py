#!/usr/bin/env python3
"""6.01 stationary IMU on a robot whose feet carry it. usage: python3 fix_6_01.py <maxVel> <runs> <out-name>  (results/<out-name>.json)
start() launches the course simulator (launch/fix_6_01.launch.py: sim.launch.py with `maxVel` set on the four foot links) and lets
the robot settle 8 s; run.py 6.01 calls it. As a script it records, per fresh simulator, 20 s of /imu/data against /odom_gt and the
share of contact messages in which a calf box (not a foot sphere) touches the floor, for the given maxVel."""
import json, math, os, subprocess, sys, time
import numpy as np
import run as R
from run import rclpy, Imu, ROOT, HERE

MAXVEL = '100'                                           # m/s, ODE's cap on the contact push-out velocity (SDF default 0.01)


def start(n, maxvel=MAXVEL):
    subprocess.run(['bash', str(ROOT / 'scripts/stop.sh')], check=False)
    n.tf.clear(); time.sleep(3)
    R.LOGS.mkdir(exist_ok=True)
    subprocess.Popen(['ros2', 'launch', str(HERE / 'launch/fix_6_01.launch.py'), f'world:={R.WORLDS["arena"]}', 'headless:=True'],
                     env={**os.environ, 'S601_MAXVEL': str(maxvel)}, stdout=open(R.LOGS / 'sim_6_01.log', 'w'),
                     stderr=subprocess.STDOUT, start_new_session=True)
    n.grab(Imu, 'imu/data', timeout=300)
    (R.LOGS / 'world.txt').write_text('fix_6_01')        # not the course simulator: the next task's ensure() starts a fresh one
    n.tf.clear(); n.stand(8.0)


def calf_share(seconds=3):
    """Share of ground contacts (messages of /gazebo/arena/physics/contacts) whose body is a lower-leg link's own collision box."""
    out = subprocess.run(['gz', 'topic', '-e', '/gazebo/arena/physics/contacts', '-d', str(seconds)], capture_output=True, text=True,
                         timeout=60).stdout
    names = [l.split('"')[1] for l in out.splitlines() if l.strip().startswith('collision1:')]
    calf = [s for s in names if s.endswith('lower_leg_link_collision')]
    return len(calf) / max(len(names), 1), len(names)


if __name__ == '__main__':
    maxvel, runs, name = sys.argv[1], int(sys.argv[2]), sys.argv[3]
    rclpy.init(); n = R.Probe(); res = []
    try:
        for k in range(runs):
            start(n, maxvel)
            share, nc = calf_share()
            n.clear(); n.stand(20.0)
            I, G = np.array(n.imu), np.array(n.gt)
            g = I[:, 1:4].mean(0)
            res.append(dict(maxvel=float(maxvel), gyro_mean_rads=g.tolist(), gyro_mean_abs_max_rads=float(abs(g).max()),
                            gyro_std_rads=I[:, 1:4].std(0).tolist(), trunk_z_m=float(G[:, 3].mean()),
                            gt_rate_rads=((G[-1, 4:7] - G[0, 4:7]) / (G[-1, 0] - G[0, 0])).tolist(),
                            calf_contact_share=share, n_contact_messages=nc))
            print(k, {c: (round(v, 5) if isinstance(v, float) else v) for c, v in res[-1].items() if c in
                      ('maxvel', 'gyro_mean_abs_max_rads', 'trunk_z_m', 'calf_contact_share')}, flush=True)
    finally:
        n.send(0.0); subprocess.run(['bash', str(ROOT / 'scripts/stop.sh')], check=False)
    (HERE / 'results' / f'{name}.json').write_text(json.dumps(dict(id='6.01', maxvel=float(maxvel), runs=res), indent=2) + '\n')


def figure():
    """figures/6.01_gyro_vs_contact.png from the saved results: gyro mean per run against the foot-contact setting."""
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    L = lambda f: json.loads((HERE / 'results' / f).read_text())
    rows = [('course,\nbefore (5)', [r['gyro_mean_abs_max_rads'] for r in L('6.01_before.json')['per_run']], None)]
    for mv in ('0.01', '1', '100'):
        d = L(f'6.01_maxvel_{mv}.json')['runs']
        rows.append((f'maxVel {mv}\n(3)', [r['gyro_mean_abs_max_rads'] for r in d], np.mean([r['calf_contact_share'] for r in d])))
    f = L('6.01.json')
    rows.append(('maxVel 100,\nrun.py 6.01 (5)', [p['gyro_mean_abs_max_rads'] for p in f['per_run']], np.mean([p['calf_contact_share'] for p in f['per_run']])))
    fig, ax = plt.subplots(figsize=(7.2, 3.6))
    for i, (lab, v, sh) in enumerate(rows):
        ax.plot([i] * len(v), v, 'o', color='#2a6fb0' if i < 4 else '#2a9d5c', alpha=0.8)
        if sh is not None:
            ax.text(i, 2e-5, f'calf box in {100 * sh:.0f} %\nof contacts', ha='center', fontsize=7)
    ax.axhline(0.005, color='#c0392b', lw=1); ax.text(4.45, 0.0055, 'limit 0.005', color='#c0392b', ha='right', fontsize=8)
    ax.set_yscale('log'); ax.set_ylim(1e-5, 0.03); ax.set_xticks(range(len(rows)), [r[0] for r in rows], fontsize=8)
    ax.set_ylabel('largest gyro mean per run [rad/s]'); ax.grid(axis='y', alpha=0.3)
    fig.savefig(HERE / 'figures/6.01_gyro_vs_contact.png', dpi=130, bbox_inches='tight', pad_inches=0.05)
