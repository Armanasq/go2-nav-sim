#!/usr/bin/env python3
"""4.14 fix: track the commanded speed with a feed-forward table plus a PI loop on the measured speed.
The open-loop gait delivers v = f(v_cmd) with f(0.05) = 0.009 (the trunk creeps back at ~0.04 m/s, see 4.03). Two steps:
1. feed-forward: invert f, built from the mean speeds of the open-loop 4.14 sweeps (results/4.14*.npz): v_cmd = f^-1(v_ref);
2. feedback: v_cmd += KP e + KI int(e), e = v_ref - v_meas, v_meas = displacement over the last W s projected on the mean heading.
usage (stack up, ROS_DOMAIN_ID=74, or --up to restart it): python3 fix_4_14.py run N [--up] [--kp A --ki B --ffonly]"""
import json, math, pathlib, sys
import numpy as np
import gait as g

HERE = pathlib.Path(__file__).resolve().parent
SWEEP, W = [0.05, 0.10, 0.15, 0.20, 0.25, 0.30], 1.0      # = run.SWEEP
KP, KI = 0.3, 0.6
PARAMS = HERE / 'params/4.14_ff.json'


def load_table():
    return json.loads(PARAMS.read_text())


def open_loop_table(runs):
    out = []
    for k in range(len(SWEEP)):
        v = []
        for r in runs:
            i, j = np.searchsorted(r['t'], [r['pre'] + 6 * k + 2, r['pre'] + 6 * (k + 1)])
            v.append(g.heading_speed(r['t'][i:j], r['x'][i:j], r['y'][i:j], r['yaw'][i:j])[0])
        out.append(float(np.mean(v)))
    return out


def controller(n, table, kp, ki, ffonly):
    """Replace n.send by the speed loop: the plan's vx is the reference speed, a zero twist stands still."""
    raw, st = n.send, dict(ref=None, I=0.0, t=None, log=[])
    vs, cs = np.array(table['speed']), np.array(table['cmd'])

    def measure(t_now):
        gt = np.array(n.gt[-400:]); i = np.searchsorted(gt[:, 0], gt[-1, 0] - W)
        w = gt[i:]
        if len(w) < 5 or w[-1, 0] - w[0, 0] < 0.8 * W:
            return None
        psi = float(np.mean(w[:, 4]))
        return float(((w[-1, 1] - w[0, 1]) * math.cos(psi) + (w[-1, 2] - w[0, 2]) * math.sin(psi)) / (w[-1, 0] - w[0, 0]))

    def send(vx=0.0, vy=0.0, wz=0.0):
        t = n.now()
        if vx == 0.0 and vy == 0.0 and wz == 0.0:
            st.update(ref=None, I=0.0, t=None); return raw()
        if st['ref'] != vx:
            st.update(ref=vx, I=0.0, t=t)                      # new step: start from the feed-forward, integrator cleared
        dt = min(t - st['t'], 0.2); st['t'] = t
        ff = float(np.interp(vx, vs, cs))
        v = measure(t); e = 0.0 if v is None else vx - v
        if not ffonly:
            st['I'] = float(np.clip(st['I'] + ki * e * dt, -0.1, 0.1))     # anti-windup: the correction never exceeds 0.1 m/s
        u = float(np.clip(ff + (0.0 if ffonly else kp * e + st['I']), 0.0, 0.3))   # CHAMP clips at max_linear_velocity_x = 0.3
        st['log'].append((t, vx, u, v if v is not None else float('nan')))
        raw(u, 0.0, 0.0)
    n.send = send
    return raw, st


def sweep(R, name, table, kp=KP, ki=KI, ffonly=False):
    n = R.node()
    raw, st = controller(n, table, kp, ki, ffonly)
    try:
        run = R.drive(name, [(6.0, v, 0, 0) for v in SWEEP])
    finally:
        n.send = raw
    run['ctl'] = np.array(st['log']); np.savez_compressed(R.RES / f'{name}.npz', **{k: v for k, v in run.items()})
    return run


def score_sweeps(runs):
    rows = []
    for k, vc in enumerate(SWEEP):
        sp, hd = [], []
        for run in runs:
            ta, tb = run['pre'] + 6.0 * k + 2.0, run['pre'] + 6.0 * (k + 1)
            i, j = np.searchsorted(run['t'], [ta, tb])
            v, psi = g.heading_speed(run['t'][i:j], run['x'][i:j], run['y'][i:j], run['yaw'][i:j])
            sp.append(v); hd.append(math.degrees(psi))
        err = [100 * (v - vc) / vc for v in sp]
        rows.append(dict(cmd=vc, speed=sp, error_pct=err, mean_heading_deg=hd, speed_mean=float(np.mean(sp)), error_mean_pct=float(np.mean(err)),
                         error_min_pct=min(err), error_max_pct=max(err)))
    return rows


def main():
    import run as R
    RES = R.RES
    a = sys.argv
    kp = float(a[a.index('--kp') + 1]) if '--kp' in a else KP
    ki = float(a[a.index('--ki') + 1]) if '--ki' in a else KI
    ffonly, tag = '--ffonly' in a, (a[a.index('--tag') + 1] if '--tag' in a else 'fix')
    nrun = int(a[2]) if len(a) > 2 and a[2].isdigit() else 3
    if '--up' in a:
        R.bring_up()
    else:
        R.STATE['gait'] = 'default'
    if PARAMS.exists() and '--refit' not in a:
        table = json.loads(PARAMS.read_text())
    else:
        table = dict(cmd=SWEEP, speed=open_loop_table([R.load(n) for n in R.rep_names('4.14')]), source='mean speed of the 3 open-loop sweeps results/4.14*.npz (before the fix)')
        PARAMS.write_text(json.dumps(table, indent=1) + '\n')
    print('table', [round(v, 4) for v in table['speed']], flush=True)
    runs = []
    for k in range(nrun):
        runs.append(sweep(R, f'4.14_{tag}_r{k}', table, kp, ki, ffonly))
        rows = score_sweeps(runs[-1:])
        print(f'run {k}', [round(r['error_pct'][0], 1) for r in rows], flush=True)
    rows = score_sweeps(runs)
    met = dict(steps=rows, max_tracking_error_pct=max(abs(e) for r in rows for e in r['error_pct']), runs=len(runs), kp=kp, ki=ki, window_s=W,
               feedforward=table, feedback='PI on the speed over the last 0.6 s' if not ffonly else 'none (feed-forward only)',
               speed='signed displacement along the mean heading of the window over its duration')
    checks = {}
    for k, r in R.ACC['4.14']['checks'].items():
        txt, f = R.rule(k, r); checks[k] = dict(value=met[k], rule=txt, passed=bool(f(met[k])))
    res = dict(id='4.14', title='Different speeds', status='verified' if all(c['passed'] for c in checks.values()) else 'failed', metrics=met,
               checks=checks, command=f'python3 fix_4_14.py run {nrun}', gait='default')
    (RES / f'4.14_{tag}.json').write_text(json.dumps(res, indent=2, default=float) + '\n')
    print(res['status'], round(met['max_tracking_error_pct'], 1), [[round(e, 1) for e in r['error_pct']] for r in rows], flush=True)
    n = R.node(); n.send(); R.EXEC.shutdown(); R.SPIN[0].join(timeout=10); R.NODE.destroy_node(); R.rclpy.try_shutdown()


if __name__ == '__main__':
    main()
