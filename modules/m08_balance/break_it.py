#!/usr/bin/env python3
"""Break-it experiment for module 08: the sign of the attitude error.
  steps_rerun: the CoM and pitch step sequence of validate.intermediate, rerun with the same start, logging both the base roll
      angle that the balance_steps figure plots, rot_log(R R0^T), and the controller's error rot_log(R_d R^T). Records the roll
      during the lateral CoM step and confirms that the error's roll component is minus the plotted roll angle.
  flipped_sign: the same start, then the 5 deg pitch step with the attitude error written the wrong way round,
      rot_log(R R_d^T) = -rot_log(R_d R^T). The tilt loop becomes theta'' + 2 zeta w_r theta' - w_r^2 theta = 0 about the target,
      with one unstable pole at w_r (sqrt(zeta^2 + 1) - zeta) = 6.21 1/s for w_r = 15, zeta = 1. Measured: the growth rate of
      the pitch error from a log-linear fit, and the time to the first base, hip or thigh floor contact. Run three times: as built,
      with the MJCF joint damping (2 N m s/rad) set to zero, and with joint damping and friction loss both zero, because the
      controller compensates neither and the first run grows at less than half the predicted rate.
Adds the key 'break_it' to results.json and changes no other key.
usage: python break_it.py"""
import importlib.util, json, pathlib, sys, time
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
_spec = importlib.util.spec_from_file_location('m08_validate_break', HERE / 'validate.py')   # by path: another module's validate.py may be cached
V = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V)      # imports sim first, which sets MUJOCO_GL
import mujoco  # noqa: E402
import balance as B  # noqa: E402
sim = V.sim


def start(hold=False, damping=True, frictionloss=True):
    """The state before the steps in validate.intermediate (hold=True: its stiffer attitude gains, GAINS_HOLD): stand 0.5 s, then 2 s under the balance controller, clock reset."""
    m, d = sim.load()
    if not damping:
        m.dof_damping[6:] = 0
    if not frictionloss:
        m.dof_frictionloss[:] = 0
    sim.stand(m, d, 0.5); ctl = V.controller(m, 'qp', hold=hold); sim.run(m, d, ctl, 2.0); d.time = 0.0
    return m, d, ctl


def steps_rerun():
    m, d, ctl = start(hold=True); c0, R0 = ctl.c_d.copy(), ctl.R_d.copy(); L = []
    on = lambda m, d: L.append(np.r_[d.time, np.degrees(B.rot_log(B.quat_to_R(d.qpos[3:7]) @ R0.T))])  # noqa: E731
    sim.run(m, d, ctl, 0.5, on_step=on)
    ctl.c_d = c0 + [0, 0.02, 0]; sim.run(m, d, ctl, 1.5, on_step=on)
    ctl.c_d = c0; ctl.R_d = B.axis_angle_R([0, 1, 0], np.radians(5)) @ R0; sim.run(m, d, ctl, 1.5, on_step=on)
    R = B.quat_to_R(d.qpos[3:7]); err = np.degrees(B.rot_log(ctl.R_d @ R.T)); ang = np.degrees(B.rot_log(R @ R0.T))
    A = np.array(L); w = (A[:, 0] >= 1.0) & (A[:, 0] <= 2.0); roll = A[w, 1]
    pos = A[(A[:, 0] > 1.9) & (A[:, 1] > 0), 0]
    return dict(roll_1_to_2s_deg=dict(min=float(roll.min()), max=float(roll.max()), mean=float(roll.mean())),
                roll_first_positive_s=float(pos[0]) if len(pos) else None,
                final_error_rpy_deg=err.tolist(), final_angle_rpy_deg=ang.tolist(),
                final_error_roll_plus_angle_roll_deg=float(err[0] + ang[0]))


def flipped_sign(duration=1.5, **model):
    m, d, ctl = start(**model); idx = sim.index(m); R0 = ctl.R_d.copy(); th_d = np.radians(5)
    ok = {g for g in range(m.ngeom) if mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]).endswith('calf')} | set(idx.feet)
    orig = B.rot_log
    B.rot_log = lambda R: -orig(R)                     # the bug: log(R R_d^T) where log(R_d R^T) is meant
    ctl.R_d = B.axis_angle_R([0, 1, 0], th_d) @ R0
    L, fell = [], []

    def on(m, d):
        L.append(np.r_[d.time, np.degrees(orig(B.quat_to_R(d.qpos[3:7]) @ R0.T))])
        if not fell and any((c.geom1 == 0 and c.geom2 not in ok) or (c.geom2 == 0 and c.geom1 not in ok) for c in map(d.contact.__getitem__, range(d.ncon))):
            fell.append(d.time)
    try:
        sim.run(m, d, ctl, duration, on_step=on)
    except Exception as e:                             # the QP may fail once the robot is on its side; the log so far is kept
        fail = repr(e)
    else:
        fail = None
    finally:
        B.rot_log = orig
    A = np.array(L); t, pitch = A[:, 0], A[:, 2]
    e = np.abs(pitch - np.degrees(th_d))               # distance from the (unstable) equilibrium at the target
    fit = (e > 6.0) & (e < 20.0) & (t < (fell[0] if fell else t[-1]))
    rate = float(np.polyfit(t[fit], np.log(e[fit]), 1)[0]) if fit.sum() > 5 else None
    wr, z = V.GAINS['wn_r'], V.GAINS['zeta_r']
    first = lambda thr: float(t[np.argmax(np.abs(pitch) > thr)]) if (np.abs(pitch) > thr).any() else None  # noqa: E731
    return dict(predicted_rate_per_s=wr * (np.sqrt(z ** 2 + 1) - z), measured_rate_per_s=rate,
                fit_window_deg_from_target=[6.0, 20.0], fit_samples=int(fit.sum()),
                pitch_sign_at_first_10deg=float(np.sign(pitch[np.argmax(np.abs(pitch) > 10)])) if (np.abs(pitch) > 10).any() else None,
                t_abs_pitch_gt_10deg_s=first(10.0), t_abs_pitch_gt_30deg_s=first(30.0),
                t_first_fall_contact_s=fell[0] if fell else None, max_abs_pitch_deg=float(np.abs(pitch).max()),
                max_abs_roll_deg=float(np.abs(A[:, 1]).max()), sim_error=fail, simulated_s=float(t[-1]))


def reflected_damping():
    """The joint damping b seen by a base rotation about the CoM with the feet fixed: the joints must move at
    dq/dtheta = -J_j^-1 J_b nu_b for a unit rotation rate, so they dissipate b |dq/dtheta|^2 theta'^2 and the tilt loop carries an
    extra damping D = b |dq/dtheta|^2 that the controller does not know about. Returns D, and the unstable rate of the flipped
    loop I s^2 + (2 zeta w_r I + D) s - w_r^2 I = 0 with it, at the start state of the steps."""
    m, d, ctl = start(); T, q = ctl.T, d.qpos.copy(); R = B.quat_to_R(q[3:7]); A, c = B.centroidal_map(T, q); Ic = A[3:, 3:6] @ R.T
    feet = [(m.geom_bodyid[g] - 1, p) for g, p in zip(ctl.idx.feet, d.geom_xpos[ctl.idx.feet].copy())]
    J = B.contact_jacobian(T, q, feet); b = float(m.dof_damping[6]); wr, z = V.GAINS['wn_r'], V.GAINS['zeta_r']; out = dict(b=b)
    for k, ax in enumerate(('roll', 'pitch')):
        w = np.eye(3)[k]; nu_b = np.r_[R.T @ np.cross(w, q[:3] - c), R.T @ w]           # module 05 order: base-frame v, omega
        dq = -np.linalg.solve(J[:, 6:], J[:, :6] @ nu_b); D = b * float(dq @ dq); I = float(Ic[k, k])
        out[ax] = dict(dq_dtheta=dq.tolist(), D_Nms_per_rad=D, I_kgm2=I, designed_damping_Nms_per_rad=2 * z * wr * I,
                       effective_zeta=(2 * z * wr * I + D) / (2 * wr * I),
                       flipped_rate_with_D_per_s=float(np.roots([I, 2 * z * wr * I + D, -wr ** 2 * I]).max()))
    return out


def main():
    t0 = time.time()
    res = dict(steps_rerun=steps_rerun(), flipped_sign=flipped_sign(),
               flipped_sign_no_joint_damping=flipped_sign(damping=False),
               flipped_sign_no_damping_no_frictionloss=flipped_sign(damping=False, frictionloss=False),
               reflected_damping=reflected_damping())
    res['wall_time_s'] = time.time() - t0
    path = HERE / 'results.json'; R = json.loads(path.read_text()); R['break_it'] = res
    path.write_text(json.dumps(R, indent=1, default=float))
    print(json.dumps(res, indent=1, default=float))


if __name__ == '__main__':
    main()
