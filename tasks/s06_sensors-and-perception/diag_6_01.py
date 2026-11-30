#!/usr/bin/env python3
"""6.01 stationary IMU, anti-aliased. usage: python3 diag_6_01.py [runs] [out-name]   (writes results/<out-name>.json)
Each run starts a fresh simulator from launch/diag_6_01.launch.py (which adds /imu_fast/data, the same IMU sampled at the
1 kHz physics rate), records 20 s of /imu/data (100 Hz, no filter), /imu_fast/data and /odom_gt, then averages the fast stream in
blocks of 10 (a boxcar low-pass plus decimation) to get a 100 Hz IMU without aliasing. Acceptance.json thresholds are unchanged."""
import json, math, pathlib, subprocess, sys, time
import numpy as np
import run as R
from rclpy.qos import QoSProfile, ReliabilityPolicy
from run import rclpy, Imu, qos_profile_sensor_data, stamp, pc, ACC, HERE, ROOT, LOGS

OUT = pathlib.Path('/tmp/fix_77/l601')


def boxcar_decimate(x, dt=0.01, min_frac=0.8, k=10):
    """Mean of the samples in each dt-wide time bin (a boxcar low-pass of width dt, then decimation to 1/dt). Binning by stamp
    instead of by count keeps the average right when the subscriber drops a few samples; bins with < min_frac*k samples are
    discarded. The boxcar has zeros at multiples of 1/dt, exactly the frequencies that fold onto DC when sampled at 1/dt."""
    b = np.floor((x[:, 0] - x[0, 0]) / dt + 1e-9).astype(int)
    out = [x[b == i].mean(0) for i in np.unique(b) if (b == i).sum() >= min_frac * k]
    return np.array(out)


class Fast(R.Probe):
    def __init__(self):
        super().__init__()
        self.fast = []
        self.create_subscription(Imu, 'imu_fast/data', self.on_fast, QoSProfile(depth=20000, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_fast(self, m):
        w, a = m.angular_velocity, m.linear_acceleration
        self.fast.append((stamp(m), w.x, w.y, w.z, a.x, a.y, a.z))


def start(n):
    subprocess.run(['bash', str(ROOT / 'scripts/stop.sh')], check=False)
    n.tf.clear(); time.sleep(3)
    subprocess.Popen(['ros2', 'launch', str(HERE / 'launch/diag_6_01.launch.py'), f'world:={R.WORLDS["arena"]}', 'headless:=True'],
                     stdout=open(OUT / 'sim.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    n.grab(Imu, 'imu_fast/data', timeout=300)
    n.stand(8.0)


def one(n):
    n.clear(); n.fast.clear(); n.stand(20.0)
    I, F, G = np.array(n.imu), np.array(n.fast), np.array(n.gt)
    np.savez(OUT / f'raw_{int(time.time())}.npz', I=I, F=F, G=G)
    D = boxcar_decimate(F)
    a = D[:, 4:7].mean(0)
    roll, pitch = pc.tilt_from_accel(a)
    rate = lambda X: (len(X) - 1) / (X[-1, 0] - X[0, 0])
    gyr = lambda X: np.abs(X[:, 1:4].mean(0)).max()
    return dict(n_samples=len(D), n_samples_fast=len(F), imu_rate_hz_sim=rate(D), fast_rate_hz_sim=rate(F),
                accel_mean_ms2=a.tolist(), accel_norm_error_ms2=abs(float(np.linalg.norm(a)) - 9.8),
                gyro_mean_rads=D[:, 1:4].mean(0).tolist(), gyro_mean_abs_max_rads=float(gyr(D)),
                gyro_mean_abs_max_raw100_rads=float(gyr(I)), gyro_mean_abs_max_fast_rads=float(gyr(F)),
                gyro_std_raw100_rads=I[:, 1:4].std(0).tolist(), gyro_std_decimated_rads=D[:, 1:4].std(0).tolist(),
                tilt_vs_gt_deg=math.degrees(max(abs(roll - G[:, 4].mean()), abs(pitch - G[:, 5].mean()))),
                tilt_raw100_vs_gt_deg=math.degrees(max(abs(pc.tilt_from_accel(I[:, 4:7].mean(0))[i] - G[:, 4 + i].mean()) for i in (0, 1))),
                gt_rate_mean_abs_max_rads=float(np.abs((G[-1, 4:7] - G[0, 4:7]) / (G[-1, 0] - G[0, 0])).max()),
                gt_pitch_change_deg=math.degrees(G[-1, 5] - G[0, 5]),
                raw100_integrated_gyro_y_deg=math.degrees(float(np.trapz(I[:, 2], I[:, 0]))))


if __name__ == '__main__':
    runs = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    name = sys.argv[2] if len(sys.argv) > 2 else '6.01_diag'
    acc = ACC['6.01']; res = []
    rclpy.init(); n = Fast()
    try:
        for k in range(runs):
            start(n)
            m = one(n); n.send(0.0)
            ok = {c: bool(m[c] <= r["max"] if "max" in r else m[c] >= r["min"]) for c, r in acc['checks'].items()}
            res.append(dict(metrics=m, checks=ok, passed=all(ok.values())))
            print(f'run {k+1}/{runs}', 'passed' if res[-1]['passed'] else 'failed',
                  {c: round(m[c], 5) for c in acc['checks']}, 'raw100 gyro', round(m['gyro_mean_abs_max_raw100_rads'], 5),
                  'fast', round(m['gyro_mean_abs_max_fast_rads'], 5), flush=True)
    finally:
        n.send(0.0)
        subprocess.run(['bash', str(ROOT / 'scripts/stop.sh')], check=False)
    (HERE / 'results' / f'{name}.json').write_text(json.dumps(dict(
        id='6.01', method='fast IMU 1 kHz, boxcar-10 decimated to 100 Hz', thresholds=acc['checks'], runs_passed=sum(r['passed'] for r in res),
        runs_total=runs, runs=res), indent=2) + '\n')
    print(f'{sum(r["passed"] for r in res)} of {runs} passed')
