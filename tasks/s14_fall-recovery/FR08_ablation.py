"""FR08 ablations on the tuning seeds 0 to 2 (not the held-out seeds): gains, keyframes, speed, and a no-motion control; plus the
roll dynamics of seed 0 (whole-body centre of mass in the body frame, roll rate). Writes results/FR08_ablation.json.
usage: python FR08_ablation.py   (no rendering)"""
import copy
import json
import pathlib
import sys

import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR08 as T  # noqa: E402
import scenes as S  # noqa: E402

ACC = json.loads((HERE / 'acceptance.json').read_text())['FR08']
L0, U0 = copy.deepcopy(T.LOWER), copy.deepcopy(T.UPPER)


def trial(**kw):
    out = []
    for s in ACC['tuning_seeds']:
        T.LOWER, T.UPPER = copy.deepcopy(L0), copy.deepcopy(U0)
        if kw.get('f2only'):
            T.LOWER['f1'], T.UPPER['f1'] = T.LOWER['f2'], T.UPPER['f2']
        if kw.get('f1only'):
            T.LOWER['f2'], T.UPPER['f2'] = T.LOWER['f1'], T.UPPER['f1']
        if kw.get('control'):
            q = np.asarray(S.Q_LIE).reshape(4, 3)
            T.LOWER = dict(f1=tuple(q[0]), f2=tuple(q[0])); T.UPPER = dict(f1=tuple(q[1]), f2=tuple(q[1]))
        T.KP_ROLL, T.KD_ROLL, T.T_KEY = kw.get('kp', 100.0), kw.get('kd', 3.0), kw.get('T', (0.7, 0.7))
        r = T.one(s, ACC['conditions']); mt = r['metrics'] or {}
        out.append(dict(seed=s, status=r['status'], recovery_s=mt.get('recovery_s'), max_tilt_deg=mt.get('max_tilt_deg'),
                        drift_m=mt.get('drift_m')))
    return out


def dynamics(seed=0):
    rows = []

    def fac(m, st):
        base = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'base')

        def f(m, d):
            if not rows:
                rows.append(d.time)
            R = d.xmat[base].reshape(3, 3)
            rows.append((d.time - rows[0], float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))), float(np.degrees(d.qvel[3])),
                         (R.T @ (d.subtree_com[base] - d.xpos[base])).tolist()))
        return f
    T.LOWER, T.UPPER, T.KP_ROLL, T.KD_ROLL, T.T_KEY = L0, U0, 100.0, 3.0, (0.7, 0.7)
    T.one(seed, ACC['conditions'], rec_factory=fac)
    r = rows[1:]
    pk = max(r, key=lambda x: x[1])
    roll = [x for x in r if x[0] < 1.4]
    return dict(peak_tilt_deg=pk[1], t_peak_tilt_s=pk[0], max_abs_roll_rate_deg_s=max(abs(x[2]) for x in r),
                com_body_z_max_m=max(x[3][2] for x in roll), com_body_z_min_during_roll_m=min(x[3][2] for x in roll))


if __name__ == '__main__':
    res = dict(baseline=trial(), kp40=trial(kp=40.0, kd=1.5), kp60=trial(kp=60.0, kd=2.0), f2_only=trial(f2only=True),
               f1_only=trial(f1only=True), slow_1p4s=trial(T=(1.4, 1.4)), fast_0p35s=trial(T=(0.35, 0.35)),
               control_no_roll=trial(control=True), dynamics_seed0=dynamics())
    (HERE / 'results' / 'FR08_ablation.json').write_text(json.dumps(res, indent=1, default=float) + '\n')
    for k, v in res.items():
        print(k, v if k.startswith('dyn') else [(x['status'], x['recovery_s'] and round(x['recovery_s'], 2),
                                                 x['max_tilt_deg'] and round(x['max_tilt_deg'])) for x in v])
