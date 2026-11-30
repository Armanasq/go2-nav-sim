#!/usr/bin/env python3
"""6.03 IMU noise and bias, measured on the sensor itself. usage: python3 fix_6_03.py [runs] [out-name]  (writes results/<out-name>.json)
Each run starts a fresh simulator (the course's sim.launch.py, arena world), spawns a bench IMU (a static 5 cm box carrying the
same <sensor type="imu"> block as go2_description gazebo.xacro, topic /imu_bench/data) 1 m beside the robot, and records 60 s of
both it and the robot's own /imu/data. The Allan analysis is the same code as run.py 6.03 (perception.allan_deviation); the checks
are acceptance.json's 6.03 checks applied to the bench IMU. The robot's own IMU is analysed too, for the before -> after numbers."""
import json, math, pathlib, subprocess, sys, time
import numpy as np
import run as R
from run import rclpy, Imu, qos_profile_sensor_data, stamp, pc, ACC, HERE, ROOT, fs, plt, SpawnEntity, DeleteEntity

OUT = pathlib.Path('/tmp/fix_71/l603'); OUT.mkdir(parents=True, exist_ok=True)
W, ACCEL = 2e-4, 1.7e-2                                   # configured stddev per sample (gazebo.xacro), 100 Hz
NOISE = lambda s: f'<noise type="gaussian"><mean>0.0</mean><stddev>{s}</stddev></noise>'
SDF = f'''<?xml version="1.0"?><sdf version="1.6"><model name="imu_bench"><static>true</static><pose>{R.A[0]} {R.A[1] + 1.0} 0.05 0 0 0</pose>
<link name="l"><visual name="v"><geometry><box><size>0.05 0.05 0.05</size></box></geometry></visual>
<sensor name="imu_sensor" type="imu"><always_on>true</always_on><update_rate>100</update_rate><imu>
<angular_velocity><x>{NOISE(W)}</x><y>{NOISE(W)}</y><z>{NOISE(W)}</z></angular_velocity>
<linear_acceleration><x>{NOISE(ACCEL)}</x><y>{NOISE(ACCEL)}</y><z>{NOISE(ACCEL)}</z></linear_acceleration></imu>
<plugin name="imu_plugin" filename="libgazebo_ros_imu_sensor.so"><ros><namespace>imu_bench</namespace><remapping>~/out:=data</remapping></ros>
<initial_orientation_as_reference>false</initial_orientation_as_reference></plugin></sensor></link></model></sdf>'''


def attach(n):
    """Spawn the bench IMU (replacing an earlier one) and record /imu_bench/data into n.bench. Returns the subscription."""
    n.bench = []
    n.call(n.delete, DeleteEntity.Request(name='imu_bench'))              # fails harmlessly when absent
    sub = n.create_subscription(Imu, 'imu_bench/data', lambda m: n.bench.append(
        (stamp(m), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
         m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)), qos_profile_sensor_data)
    r = n.call(n.spawn, SpawnEntity.Request(name='imu_bench', xml=SDF))
    assert r.success, r.status_message
    n.grab(Imu, 'imu_bench/data', timeout=60)
    return sub


def detach(n, sub):
    n.destroy_subscription(sub)
    n.call(n.delete, DeleteEntity.Request(name='imu_bench'))              # leave the world as the other tasks expect it


def start(n):
    subprocess.run(['bash', str(ROOT / 'scripts/stop.sh')], check=False)
    n.tf.clear(); time.sleep(3)
    subprocess.Popen(['ros2', 'launch', 'go2_nav_sim', 'sim.launch.py', f'world:={R.WORLDS["arena"]}', 'headless:=True'],
                     stdout=open(OUT / 'sim.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    n.grab(Imu, 'imu/data', timeout=300)
    n.stand(8.0)


def analyse(X, name):
    t = X[:, 0]; dt = float(np.median(np.diff(t)))
    taus = np.logspace(np.log10(dt), np.log10((t[-1] - t[0]) / 9), 30)
    cfg = W * math.sqrt(dt)
    ad = {k: pc.allan_deviation(X[:, i], dt, taus) for i, k in enumerate('gx gy gz ax ay az'.split(), 1)}
    N = {k: float(pc.allan_deviation(X[:, i], dt, [0.1])[0] * math.sqrt(0.1)) for i, k in enumerate('gx gy gz ax ay az'.split(), 1)}
    ratios = [N[k] / cfg for k in ('gx', 'gy', 'gz')]
    # slope of the gyro curves between 0.1 s and 1 s (white noise: -0.5)
    sl = []
    for k in ('gx', 'gy', 'gz'):
        a, b = pc.allan_deviation(X[:, 'gx gy gz ax ay az'.split().index(k) + 1], dt, [0.1, 1.0])
        sl.append(float(np.log10(b / a)))
    return dict(dt_s=dt, n_samples=len(X), bias_rads=X[:, 1:4].mean(0).tolist(), bias_abs_max_rads=float(np.abs(X[:, 1:4].mean(0)).max()),
                std_rads=X[:, 1:4].std(0).tolist(), N_est=[N[k] for k in ('gx', 'gy', 'gz')], N_cfg=cfg, ratios=ratios,
                ratio_min=min(ratios), ratio_max=max(ratios), slope_0p1_to_1s=sl,
                accel_std_ms2=X[:, 4:7].std(0).tolist(), accel_mean_ms2=X[:, 4:7].mean(0).tolist(),
                accel_N_est=[N[k] for k in ('ax', 'ay', 'az')], accel_N_cfg=ACCEL * math.sqrt(dt)), taus, ad, cfg


def one(n, fig=None):
    n.clear(); n.bench.clear(); n.stand(60.0)
    B, I = np.array(n.bench), np.array(n.imu)
    mb, taus, ad, cfg = analyse(B, 'bench'); mr, *_ = analyse(I, 'robot')
    m = dict(gyro_bias_abs_max_rads=mb['bias_abs_max_rads'], gyro_white_noise_ratio_min=mb['ratio_min'], gyro_white_noise_ratio_max=mb['ratio_max'],
             bench=mb, robot_imu=mr, duration_s=float(B[-1, 0] - B[0, 0]))
    if fig:
        f, ax = plt.subplots(1, 2, figsize=(7.6, 3.2))
        for k, c in zip(('gx', 'gy', 'gz'), (fs.C['est'], fs.C['est2'], fs.C['plan'])):
            ax[0].loglog(taus, ad[k], color=c, label=k[1])
        ax[0].loglog(taus, cfg / np.sqrt(taus), color=fs.C['gt'], ls='--', label='configured white noise')
        ax[0].set_xlabel(r'averaging time $\tau$ [s]'); ax[0].set_ylabel('Allan deviation [rad/s]'); ax[0].legend(); ax[0].set_title('gyro, bench IMU 60 s')
        _, taus_r, adr, _ = analyse(I, 'robot')
        for k, c in zip(('gx', 'gy', 'gz'), (fs.C['est'], fs.C['est2'], fs.C['plan'])):
            ax[1].loglog(taus_r, adr[k], color=c, label=k[1])
        ax[1].loglog(taus_r, cfg / np.sqrt(taus_r), color=fs.C['gt'], ls='--', label='configured white noise')
        ax[1].set_xlabel(r'averaging time $\tau$ [s]'); ax[1].legend(); ax[1].set_title('gyro, robot IMU, same 60 s')
        m['figure'] = R.save(f, fig)
    return m


if __name__ == '__main__':
    runs = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    name = sys.argv[2] if len(sys.argv) > 2 else '6.03_fix'
    acc = ACC['6.03']; res = []
    rclpy.init(); n = R.Probe()
    try:
        for k in range(runs):
            start(n); sub = attach(n)
            m = one(n, '6.03_allan_bench' if k == 0 else None); n.send(0.0); detach(n, sub)
            ok = {c: (m[c] <= r['max'] if 'max' in r else m[c] >= r['min']) for c, r in acc['checks'].items()}
            res.append(dict(metrics=m, checks=ok, passed=all(ok.values())))
            b, r_ = m['bench'], m['robot_imu']
            print(f'run {k+1}/{runs}', 'passed' if res[-1]['passed'] else 'failed', 'bench bias', round(b['bias_abs_max_rads'], 7),
                  'ratio', round(b['ratio_min'], 3), round(b['ratio_max'], 3), 'slope', np.round(b['slope_0p1_to_1s'], 2),
                  '| robot ratio', round(r_['ratio_min'], 1), round(r_['ratio_max'], 1), 'bias', round(r_['bias_abs_max_rads'], 4), flush=True)
    finally:
        n.send(0.0)
        subprocess.run(['bash', str(ROOT / 'scripts/stop.sh')], check=False)
    (HERE / 'results' / f'{name}.json').write_text(json.dumps(dict(
        id='6.03', method='bench IMU model (same sensor block) in the world, 60 s', thresholds=acc['checks'],
        runs_passed=sum(r['passed'] for r in res), runs_total=runs, runs=res), indent=2) + '\n')
    print(f'{sum(r["passed"] for r in res)} of {runs} passed')
