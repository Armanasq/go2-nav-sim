#!/usr/bin/env python3
"""Break-it experiment for module 07: two sign errors that every beginner makes once, each with its prediction.
  gravity_sign: the welded FL leg holds the standing pose under PD - g(q) instead of PD + g(q) (gains A, friction loss off, 2 s).
      Predicted steady state: kp (q_d - q) = 2 g(q), i.e. gravity_offset with kp / 2: twice the sag of PD alone, not zero.
  jtf_sign: the standing robot holds still under PD 60 / 2 plus static torques with the contact term flipped,
      tau = r_j + J_j^T f instead of r_j - J_j^T f (friction loss off, 2 s). Predicted: the PD must now supply -2 J_j^T f
      instead of r_j - J_j^T f, so |2 J^T f| / |r_j - J^T f| times the joint error of PD alone (2.22 at Q_STAND,
      jtf_sign_split), if the stance stays in its linear range.
Adds the key 'break_it' to results.json and changes no other key.
usage: python break_it.py [--split-only]
  --split-only adds only jtf_sign_split (the r_j and J^T f terms at Q_STAND) to the existing break_it key."""
import importlib.util, json, pathlib, sys, time
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
_spec = importlib.util.spec_from_file_location('m07_validate_break', HERE / 'validate.py')   # by path: another module's validate.py may be cached
V = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V)      # imports sim first, which sets MUJOCO_GL
import mujoco  # noqa: E402
import control as ctl  # noqa: E402


def gravity_sign(duration=2.0):
    m = V.welded_model(False); T = V.Tree(m); kp, kd = np.full(12, V.GAINS_A['kp']), np.full(12, V.GAINS_A['kd'])
    out = {}
    for name, sgn in (('pd_minus_g', -1.0), ('pd_plus_g', 1.0)):
        d = mujoco.MjData(m); d.qpos[:] = V.STAND; mujoco.mj_forward(m, d)
        law = lambda m, d, s=sgn: ctl.pd(d.qpos, d.qvel, V.STAND, 0 * V.STAND, kp, kd) + s * T.gravity_torque(d.qpos.copy())  # noqa: E731
        V.run(m, d, law, duration, lambda m, d: None)
        out[f'{name}_offset_rad'] = (d.qpos[:3] - V.STAND[:3]).tolist()
    pred = ctl.gravity_offset(T, V.STAND, kp / 2) - V.STAND           # kp (q_d - q) = 2 g(q)
    out['pd_minus_g_predicted_offset_rad'] = pred[:3].tolist()
    out['pd_minus_g_pred_err_max_rad'] = float(np.abs(np.array(out['pd_minus_g_offset_rad']) - pred[:3]).max())
    pd_alone = np.array(json.loads((HERE / 'results.json').read_text())['fundamental']['gravity']['pd_offset_rad'][:3])
    out['pd_minus_g_over_pd_alone'] = (np.array(out['pd_minus_g_offset_rad']) / pd_alone).tolist()
    return out


def jtf_sign(duration=2.0):
    orig = ctl.static_torques

    def flipped(T, q, feet):
        tau, f = orig(T, q, feet); J = ctl.contact_jacobian(T, q, feet)
        return tau + 2 * J[:, 6:].T @ f.ravel(), f                  # r_j - J^T f  ->  r_j + J^T f
    ctl.static_torques = flipped
    try:
        _, bad = V.stance('pdg', False, duration=duration, move=False)
    finally:
        ctl.static_torques = orig
    keep = ('base_rms_mm', 'base_z_rms_mm', 'orient_rms_deg', 'joint_rms_rad', 'min_normal_force_N', 'torque_max_Nm')
    out = {f'flipped_{k}': bad[k] for k in keep}
    ref = json.loads((HERE / 'results.json').read_text())['advanced']['hold']
    out['flipped_over_pd_alone_joint_rms'] = bad['joint_rms_rad'] / ref['pd']['joint_rms_rad']
    out['flipped_over_pd_alone_base_z_rms'] = bad['base_z_rms_mm'] / ref['pd']['base_z_rms_mm']
    return out


def jtf_sign_split():
    """Linear prediction for jtf_sign at Q_STAND on the ground: with no feed-forward the PD supplies r_j - J^T f, with the
    flipped term it supplies -2 J^T f; with equal kp on every joint the joint error scales with that torque."""
    m, d = V.sim.load(); idx = V.sim.index(m); T = V.Tree(m)
    V.sim.place_on_ground(m, d, V.sim.Q_STAND); mujoco.mj_forward(m, d); q = d.qpos.copy(); feet = V.feet_points(m, d, idx)
    tau, f = ctl.static_torques(T, q, feet); JTf = ctl.contact_jacobian(T, q, feet)[:, 6:].T @ f.ravel()
    return dict(r_j_Nm=(tau + JTf).tolist(), JTf_Nm=JTf.tolist(), static_torques_Nm=tau.tolist(),
                flipped_over_pd_alone_torque_per_joint=(np.abs(2 * JTf) / np.abs(tau)).tolist(),
                flipped_over_pd_alone_torque_norm=float(np.linalg.norm(2 * JTf) / np.linalg.norm(tau)))


def main():
    if '--split-only' in sys.argv:                   # adds break_it.jtf_sign_split, keeps every other key
        path = HERE / 'results.json'; R = json.loads(path.read_text()); R['break_it']['jtf_sign_split'] = jtf_sign_split()
        path.write_text(json.dumps(R, indent=1, default=float)); print(json.dumps(R['break_it']['jtf_sign_split'], indent=1)); return
    t0 = time.time()
    res = dict(gravity_sign=gravity_sign(), jtf_sign=jtf_sign(), jtf_sign_split=jtf_sign_split())
    res['wall_time_s'] = time.time() - t0
    path = HERE / 'results.json'; R = json.loads(path.read_text()); R['break_it'] = res
    path.write_text(json.dumps(R, indent=1, default=float))
    print(json.dumps(res, indent=1, default=float))


if __name__ == '__main__':
    main()
