#!/usr/bin/env python3
"""Experiment for module 07, all three levels.
  fundamental: joint PD step responses of the FL leg (base welded) against the second-order prediction from the joint inertia,
      and against the coupled linear model as MuJoCo's integrator steps it; gravity compensation from module 05's RNEA.
  intermediate: Cartesian impedance of the FL foot (static stiffness under applied forces); PD, PD + gravity, impedance and
      computed torque tracking the same foot circle, all designed for the same poles at the standing pose.
  advanced: the standing robot: contact-consistent gravity compensation, and PD, PD + gravity and computed torque tracking a
      base height, pitch and roll motion with the feet on the ground.
Writes results.json, figures/ (PNG + SVG) and media/ (MP4 + PNG).
usage: python validate.py [--no-media]"""
import argparse, json, os, pathlib, sys, time
from typing import Any
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
import sim  # noqa: E402  (first: sets MUJOCO_GL before mujoco is imported)
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import mujoco  # noqa: E402
from scipy import signal  # noqa: E402
from common import G, JOINTS, LEGS, SCENE_XML, quat_to_R  # noqa: E402
import control as ctl  # noqa: E402
from control import Leg, Tree, from_mj_vel  # noqa: E402

C = fs.C
FIG, MEDIA = HERE / 'figures', HERE / 'media'
STAND = np.tile([0.0, 0.9, -1.8], 4)
B_JOINT = 2.0                                # N m s/rad, MJCF joint damping (go2.xml default class)
F_LOSS = 0.2                                 # N m, MJCF friction loss
STEP = 0.2                                   # rad, step size of the step-response tests
GAINS_A = dict(kp=40.0, kd=1.0)              # hand-set gains, the same on every joint
DESIGN_B = dict(wn=30.0, zeta=0.3)           # pole placement from the joint inertia
DESIGN_T = dict(wn=30.0, zeta=1.0)           # poles shared by the four tracking controllers
CIRCLE = dict(r=0.05, f=1.5)                 # m, Hz: foot circle in the sagittal plane
K_IMP, F_TEST = 400.0, 10.0                  # N/m isotropic impedance stiffness, N applied force (static test)
STANCE_PD = dict(kp=60.0, kd=2.0)            # sim.stand's gains
STANCE_CT = dict(wn=20.0, zeta=1.0)

# Acceptance thresholds, fixed before the full run (MODULE_SPEC.md). key: (op, threshold). Units in the key.
ACCEPT = {
    # fundamental
    'overshoot_formula_vs_scipy_max': ('<', 1e-4),
    'gravity_torque_vs_mujoco_max_Nm': ('<', 1e-9),
    'stepB_zeta_rel_err_max': ('<', 0.10),            # measured (from overshoot) vs predicted from M_ii, friction loss off
    'stepB_overshoot_abs_err_max': ('<', 0.05),
    'step_rise_rel_err_max': ('<', 0.10),              # designs A and B, friction loss off
    'step_settling_rel_err_max': ('<', 0.30),          # measured vs the coupled discrete model (the scalar model: step_settling_scalar_rel_err_max, 0.41)
    'step_discrete_model_max_err_rad': ('<', 2e-3),    # coupled discrete linear model vs MuJoCo, whole response
    'step_friction_final_over_deadband_max': ('<=', 1.0),  # friction loss on: |e_ss| kp / f_loss
    'gravity_offset_pred_err_max_rad': ('<', 1e-4),    # PD without gravity: predicted steady offset vs measured
    'gravity_comp_offset_max_rad': ('<', 1e-4),        # PD + g(q): steady offset, friction loss off
    # intermediate
    'imp_stiffness_rel_err_max': ('<', 0.01),          # friction loss off
    'track_ct_rms_mm_nofriction': ('<', 1.0),
    'track_pdg_over_ct_nofriction': ('>=', 3.0),
    'track_ct_rms_mm_friction': ('<', 5.0),
    'track_pdg_over_ct_friction': ('>=', 2.0),
    # advanced
    'stance_static_kkt_acc_max': ('<', 1e-9),          # static torques fed to module 05's KKT solve: accelerations
    'stance_static_kkt_force_err_max_N': ('<', 1e-8),  # and contact forces equal the min-norm forces
    'stance_hold_pd_over_pdg': ('>=', 5.0),            # steady joint error, PD alone vs PD + static torques
    'stance_ct_base_rms_mm': ('<', 5.0),
    'stance_pd_over_ct_base_rms': ('>=', 3.0),
    'stance_ct_foot_slip_max_mm': ('<', 5.0),
    'stance_ct_min_normal_force_N': ('>', 0.0),
}


def check(key, val):
    op, thr = ACCEPT[key]
    return bool({'<': val < thr, '<=': val <= thr, '>=': val >= thr, '>': val > thr}[op])


GL: dict[str, Any] = dict(ok=True, written=[])


def recorder(m, mp4, **kw):
    """sim.Recorder, or None without mp4 or after a failed Recorder (a second GL context after a failed one aborts the process)."""
    if not (mp4 and GL['ok']):
        return None
    rec = sim.Recorder(m, mp4, **kw); GL['ok'] = rec.ok
    if rec.ok and rec.mp4:
        GL['written'].append(rec.mp4)
    return rec if rec.ok else None


def run(m, d, ctrl, duration, on_step, rec=None, still=None):
    def step(m, d):
        on_step(m, d)
        if rec is not None:
            rec(m, d)
    if rec is None:
        sim.run(m, d, ctrl, duration, on_step=step); return
    with rec:
        sim.run(m, d, ctrl, duration, on_step=step); rec.close()
        if still:
            rec.still(d, still)


def welded_model(friction=True, base_z=0.6, path=()):
    """Go2 with the free joint removed, base welded at base_z; optional amber dots along a reference path (base frame)."""
    s = mujoco.MjSpec.from_file(str(SCENE_XML))
    for k in list(s.keys):
        s.delete(k)
    b = s.body('base')
    for j in list(b.joints):
        s.delete(j)
    b.pos = [0, 0, base_z]
    for p in path:
        s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.003, 0, 0], pos=np.asarray(p) + [0, 0, base_z],
                             rgba=[0.79, 0.52, 0.06, 1], contype=0, conaffinity=0)
    m = s.compile(); m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    if not friction:
        m.dof_frictionloss[:] = 0
    return m


# ---- fundamental: joint PD, step response, gravity compensation ----------------------------------------------------------------

def scalar_prediction(I, b, kp, kd, t):
    """Step response of I e'' + (kd + b) e' + kp e = kp u from scipy.signal, and its metrics."""
    _, y = signal.step(signal.lti([kp], [I, kd + b, kp]), T=t)
    return y, ctl.step_metrics(t, y, 0.0, 1.0)


def step_test(j, kp, kd, friction, duration=1.0):
    """Joint j of FL steps by STEP from the standing pose under PD + g(q); every joint has the same law (gains per joint)."""
    m = welded_model(friction); d = mujoco.MjData(m); T = Tree(m)
    d.qpos[:] = STAND; mujoco.mj_forward(m, d)
    q_d = STAND.copy(); q_d[j] += STEP; log = [(0.0, *d.qpos)]
    ctrl = lambda m, d: ctl.pd_gravity(T, d.qpos.copy(), d.qvel.copy(), q_d, np.zeros(12), kp, kd)  # noqa: E731
    run(m, d, ctrl, duration, lambda m, d: log.append((d.time, *d.qpos)))
    A = np.array(log)
    return A, ctl.step_metrics(A[:, 0], A[:, 1 + j], STAND[j], q_d[j])


def fundamental(duration=1.0, n_scipy=300001):
    m = welded_model(False); d = mujoco.MjData(m); T = Tree(m)
    out = {}
    # closed-form overshoot against scipy's step response
    t = np.linspace(0, 3, n_scipy)
    out['overshoot_formula_vs_scipy_max'] = float(max(abs(ctl.overshoot(z) - (signal.step(signal.lti([1], [1, 2 * z, 1]), T=t * 10)[1].max() - 1))
                                                      for z in (0.1, 0.3, 0.5, 0.7, 0.9)))
    # gravity torque against MuJoCo's bias force at zero velocity, 200 random poses
    rng = np.random.default_rng(7); err = 0.0
    for _ in range(200):
        d.qpos[:] = STAND + rng.uniform(-0.5, 0.5, 12); d.qvel[:] = 0; mujoco.mj_forward(m, d)
        err = max(err, np.abs(T.gravity_torque(d.qpos.copy()) - d.qfrc_bias).max())
    out['gravity_torque_vs_mujoco_max_Nm'] = float(err)

    M = T.crba(STAND); I = np.diag(M); Iinv = 1 / np.diag(np.linalg.inv(M))
    out['inertia'] = dict(M_ii=I[:3].tolist(), one_over_Minv_ii=Iinv[:3].tolist(), M_FL=M[:3, :3].tolist())
    kpB, kdB = ctl.pd_gains(I, B_JOINT, **DESIGN_B)
    designs = dict(A=(np.full(12, GAINS_A['kp']), np.full(12, GAINS_A['kd'])), B=(kpB, kdB))
    out['gains'] = {k: dict(kp=kp[:3].tolist(), kd=kd[:3].tolist()) for k, (kp, kd) in designs.items()}
    tt = np.arange(0, duration + 1e-9, 0.002); n = len(tt) - 1; steps, logs = {}, {}
    for name, (kp, kd) in designs.items():
        for j in range(3):
            wn, zeta = ctl.second_order(I[j], B_JOINT, kp[j], kd[j])
            yp, mp = scalar_prediction(I[j], B_JOINT, kp[j], kd[j], tt)
            e0 = np.zeros(12); e0[j] = -STEP
            Mq = T.crba(STAND + np.eye(12)[j] * STEP); Bm, Kp, Kd = np.diag(np.full(12, B_JOINT)), np.diag(kp), np.diag(kd)
            ed = ctl.discrete_step(Mq, Bm, Kp, Kd, e0, m.opt.timestep, n)
            ed_diag = ctl.discrete_step(np.diag(np.diag(Mq)), Bm, Kp, Kd, e0, m.opt.timestep, n)   # coupling removed
            row = dict(joint=JOINTS[j], kp=float(kp[j]), kd=float(kd[j]), wn_pred=float(wn), zeta_pred=float(zeta), pred=mp)
            for fr in (False, True):
                A, met = step_test(j, kp, kd, fr, duration)
                r: dict[str, Any] = dict(met)
                if met['overshoot'] > 0.01:
                    r['zeta_from_overshoot'] = float(ctl.zeta_from_overshoot(met['overshoot']))
                if not fr:
                    r['discrete_model_max_err_rad'] = float(np.abs((A[1:, 1 + j] - STAND[j] - STEP) - ed[:, j]).max())
                    r['discrete_model_metrics'] = ctl.step_metrics(tt, np.r_[0, ed[:, j] + STEP] / STEP, 0.0, 1.0)
                    r['discrete_decoupled_metrics'] = ctl.step_metrics(tt, np.r_[0, ed_diag[:, j] + STEP] / STEP, 0.0, 1.0)
                else:
                    r['final_over_deadband'] = float(abs(A[-1, 1 + j] - STAND[j] - STEP) * kp[j] / F_LOSS)
                row['friction' if fr else 'nofriction'] = r
                logs[(name, j, fr)] = A[:, [0, 1 + j]]
            logs[(name, j, 'pred')] = np.c_[tt, STAND[j] + STEP * yp]
            logs[(name, j, 'disc')] = np.c_[tt, STAND[j] + STEP + np.r_[-STEP, ed[:, j]]]
            steps[f'{name}_{JOINTS[j]}'] = row
    out['steps'] = steps
    rel = lambda a, b: abs(a - b) / abs(b)  # noqa: E731
    B_rows = [steps[f'B_{n}'] for n in JOINTS]; all_rows = list(steps.values())
    out['stepB_zeta_rel_err_max'] = float(max(rel(r['nofriction']['zeta_from_overshoot'], r['zeta_pred']) for r in B_rows))
    out['stepB_overshoot_abs_err_max'] = float(max(abs(r['nofriction']['overshoot'] - r['pred']['overshoot']) for r in B_rows))
    out['step_rise_rel_err_max'] = float(max(rel(r['nofriction']['rise_s'], r['pred']['rise_s']) for r in all_rows))
    # settling time is predicted by the model that contains what MuJoCo's step does (coupled mass matrix, implicit joint damping);
    # the scalar model, which leaves both out, keeps its number under step_settling_scalar_rel_err_max (README, Failure analysis)
    out['step_settling_rel_err_max'] = float(max(rel(r['nofriction']['settling_s'], r['nofriction']['discrete_model_metrics']['settling_s'])
                                                 for r in all_rows))
    out['step_settling_scalar_rel_err_max'] = float(max(rel(r['nofriction']['settling_s'], r['pred']['settling_s']) for r in all_rows))
    out['step_discrete_model_max_err_rad'] = float(max(r['nofriction']['discrete_model_max_err_rad'] for r in all_rows))
    out['step_friction_final_over_deadband_max'] = float(max(r['friction']['final_over_deadband'] for r in all_rows))

    # gravity: PD alone sags to the fixed point kp (q_d - q) = g(q); PD + g(q) does not. Gains A, friction loss off, 2 s.
    kp, kd = designs['A']; q_ss = ctl.gravity_offset(T, STAND, kp); grav = {}
    for name, law in (('pd', lambda q, dq: ctl.pd(q, dq, STAND, 0 * q, kp, kd)),
                      ('pdg', lambda q, dq: ctl.pd_gravity(T, q, dq, STAND, 0 * q, kp, kd))):
        m = welded_model(False); d = mujoco.MjData(m); d.qpos[:] = STAND; mujoco.mj_forward(m, d)
        run(m, d, lambda m, d: law(d.qpos.copy(), d.qvel.copy()), 2.0, lambda m, d: None)
        grav[name] = (d.qpos - STAND).tolist()
    out['gravity'] = dict(pd_offset_rad=grav['pd'], pd_predicted_offset_rad=(q_ss - STAND).tolist(), pdg_offset_rad=grav['pdg'],
                          g_stand_Nm=T.gravity_torque(STAND)[:3].tolist())
    out['gravity_offset_pred_err_max_rad'] = float(np.abs(np.array(grav['pd']) - (q_ss - STAND)).max())
    out['gravity_comp_offset_max_rad'] = float(np.abs(grav['pdg']).max())
    return out, logs


# ---- intermediate: impedance and tracking --------------------------------------------------------------------------------------

def apply_at_foot(m, d, calf, foot_geom, F):
    """External force F (world) at the foot centre, as MuJoCo's xfrc_applied (force at the body COM plus the moment arm)."""
    d.xfrc_applied[calf, :3] = F; d.xfrc_applied[calf, 3:] = np.cross(d.geom_xpos[foot_geom] - d.xipos[calf], F)


def stiffness_test(friction, mp4=None, still=None, hold=0.8):
    """FL foot under isotropic impedance K_IMP holds its standing position; +-F_TEST along x, y, z in turn, `hold` s each.
    Compliance from the six end displacements, by least squares; returns the stiffness matrix and the time log."""
    m = welded_model(friction); d = mujoco.MjData(m); T = Tree(m); idx = sim.index(m)
    legs = [Leg(m, l) for l in LEGS]; d.qpos[:] = STAND; mujoco.mj_forward(m, d)
    p0 = np.array([legs[k].fk(STAND[3 * k:3 * k + 3]) for k in range(4)])
    K, D = np.eye(3) * K_IMP, np.eye(3) * 2 * np.sqrt(K_IMP * 1.0)       # D for a nominal 1 kg foot mass, zeta = 1
    forces = [s * F_TEST * e for e in np.eye(3) for s in (1, -1)]
    fl = idx.legs['FL']; calf, foot = fl['calf'], fl['foot']; base = d.xpos[idx.base].copy(); log = []

    def ctrl(m, d):
        k = min(int(d.time / hold) - 1, len(forces) - 1)
        apply_at_foot(m, d, calf, foot, forces[k] if d.time >= hold else np.zeros(3))
        q, dq = d.qpos.copy(), d.qvel.copy(); tau = T.gravity_torque(q) + B_JOINT * dq
        for i, L in enumerate(legs):
            s = slice(3 * i, 3 * i + 3); J = L.jacobian(q[s])
            tau[s] += J.T @ (K @ (p0[i] - L.fk(q[s])) - D @ (J @ dq[s]))
        return tau
    rec = recorder(m, mp4, distance=0.9, azimuth=-110, elevation=-10)
    if rec is not None:
        rec.cam.type = mujoco.mjtCamera.mjCAMERA_FREE; rec.cam.lookat[:] = base + p0[0] + [0, 0, 0.1]
        rec.opt.flags[mujoco.mjtVisFlag.mjVIS_PERTFORCE] = 1
    run(m, d, ctrl, hold * (len(forces) + 1), lambda m, d: log.append((d.time, *(d.geom_xpos[foot] - base - p0[0]), *d.xfrc_applied[calf, :3])),
        rec, still)
    A = np.array(log); X, F = [], []
    for k, f in enumerate(forces):
        sel = (A[:, 0] > hold * (k + 2) - 0.1) & (A[:, 0] <= hold * (k + 2))
        X.append(A[sel, 1:4].mean(0)); F.append(f)
    X, F = np.array(X), np.array(F)
    Cm = np.linalg.lstsq(F, X, rcond=None)[0].T                            # x = C F
    Km = np.linalg.inv(Cm)
    return A, dict(K_measured_N_per_m=Km.tolist(), rel_err_max=float(np.abs(Km - K).max() / K_IMP),
                   displacement_mm=(X * 1e3).tolist(), force_N=F.tolist())


def circle_ref(p0, r, f, ramp=1.0):
    """Foot circle in the x-z plane about p0 (base frame), radius ramped by a minimum-jerk profile over `ramp` s.
    Returns p(t), v(t), a(t) by central differences of p (h = 1e-4 s)."""
    w = 2 * np.pi * f
    def p(t):
        s = np.clip(t / ramp, 0, 1); a = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
        return p0 + a * r * np.array([np.sin(w * t), 0.0, 1 - np.cos(w * t)])
    h = 1e-4
    return p, (lambda t: (p(t + h) - p(t - h)) / (2 * h)), (lambda t: (p(t + h) - 2 * p(t) + p(t - h)) / h ** 2)


def ik_ref(L, p, q_near):
    """Joint reference from module 04's closed-form IK: the solution nearest q_near."""
    sols = L.ik_closed_form(p)
    return sols[np.argmin(np.linalg.norm(sols - q_near, axis=1))]


def tracking(mode, friction, duration=4.0, mp4=None, still=None):
    """FL foot tracks the circle; the other legs hold STAND. All four laws place the poles of the nominal (standing-pose)
    linearisation at DESIGN_T: PD and PD + g per joint from M_ii, impedance from the foot's operational-space inertia,
    computed torque with kp = wn^2, kd = 2 zeta wn. Error = MuJoCo foot centre vs reference, after the 1 s ramp."""
    L0 = Leg(welded_model(), 'FL'); p0 = L0.fk(STAND[:3]); pr, vr, ar = circle_ref(p0, **CIRCLE)
    m = welded_model(friction, path=[pr(t) for t in np.linspace(1.0, 1.0 + 1 / CIRCLE['f'], 80)])
    d = mujoco.MjData(m); T = Tree(m); idx = sim.index(m); L = Leg(m, 'FL'); dt = m.opt.timestep
    d.qpos[:] = STAND; mujoco.mj_forward(m, d); base = d.xpos[idx.base].copy(); foot = idx.legs['FL']['foot']
    wn, zeta = DESIGN_T['wn'], DESIGN_T['zeta']; I = np.diag(T.crba(STAND)); kp, kd = ctl.pd_gains(I, B_JOINT, wn, zeta)
    Lam = ctl.opspace_inertia(T, L, 0, STAND); K, D = Lam * wn ** 2, Lam * 2 * zeta * wn
    qref = dict(t=None)
    def refs(t):                                         # joint position, velocity, acceleration by central differences
        h = 1e-4; qs = [ik_ref(L, pr(t + s * h), STAND[:3]) for s in (-1, 0, 1)]
        q_d, v_d, a_d = STAND.copy(), np.zeros(12), np.zeros(12)
        q_d[:3], v_d[:3], a_d[:3] = qs[1], (qs[2] - qs[0]) / (2 * h), (qs[2] - 2 * qs[1] + qs[0]) / h ** 2
        return q_d, v_d, a_d
    log = []

    def ctrl(m, d):
        q, dq = d.qpos.copy(), d.qvel.copy(); q_d, v_d, a_d = refs(d.time)
        if mode == 'pd':
            return ctl.pd(q, dq, q_d, v_d, kp, kd)
        if mode == 'pdg':
            return ctl.pd_gravity(T, q, dq, q_d, v_d, kp, kd)
        if mode == 'pdgb':                               # PD + g + the joint damping cancelled: kd + b on the error, b dq added
            return ctl.pd_gravity(T, q, dq, q_d, v_d, kp, kd + B_JOINT) + B_JOINT * dq
        if mode == 'imp':
            tau = ctl.impedance(T, L, 0, q, dq, pr(d.time), vr(d.time), K, D, B_JOINT)
            tau[3:] += ctl.pd(q[3:], dq[3:], STAND[3:], 0, kp[3:], kd[3:] + B_JOINT)   # other legs: PD + g (already in tau) + b dq
            return tau
        return ctl.computed_torque(T, q, dq, q_d, v_d, a_d, wn ** 2, 2 * zeta * wn, B_JOINT, dt)

    rec = recorder(m, mp4, distance=0.8, azimuth=-105, elevation=-8)
    if rec is not None:
        rec.cam.type = mujoco.mjtCamera.mjCAMERA_FREE; rec.cam.lookat[:] = base + p0 + [-0.03, 0, 0.1]
    run(m, d, ctrl, duration, lambda m, d: log.append((d.time, *(d.geom_xpos[foot] - base), *pr(d.time), *d.actuator_force[:3])), rec, still)
    A = np.array(log); err = np.linalg.norm(A[:, 1:4] - A[:, 4:7], axis=1); after = A[:, 0] > 1.0
    return A, dict(rms_mm=float(np.sqrt(np.mean(err[after] ** 2)) * 1e3), max_mm=float(err[after].max() * 1e3),
                   torque_max_Nm=float(np.abs(A[:, 7:10]).max()))


def intermediate(media):
    out, logs = {}, {}
    for fr in (False, True):
        logs[('stiff', fr)], out[f'stiffness_{"friction" if fr else "nofriction"}'] = stiffness_test(
            fr, mp4=MEDIA / 'impedance_push.mp4' if (media and fr) else None, still=MEDIA / 'impedance_push.png')
    out['imp_stiffness_rel_err_max'] = out['stiffness_nofriction']['rel_err_max']
    T = Tree(welded_model()); L = Leg(welded_model(), 'FL'); Lam = ctl.opspace_inertia(T, L, 0, STAND)
    out['opspace_inertia_kg'] = Lam.tolist()
    # friction loss as a foot force: worst case of J^-T tau_f per axis, tau_f = +-F_LOSS on each of the three joints
    out['friction_foot_force_pred_N'] = (np.abs(np.linalg.inv(L.jacobian(STAND[:3]).T)).sum(1) * F_LOSS).tolist()
    tr = {}
    for fr in (False, True):
        for mode in ('pd', 'pdg', 'pdgb', 'imp', 'ct'):
            vid = media and fr and mode == 'ct'
            logs[(mode, fr)], tr[f'{mode}_{"friction" if fr else "nofriction"}'] = tracking(
                mode, fr, mp4=MEDIA / 'leg_tracking.mp4' if vid else None, still=MEDIA / 'leg_tracking.png')
    out['tracking'] = tr
    out['track_ct_rms_mm_nofriction'] = tr['ct_nofriction']['rms_mm']
    out['track_ct_rms_mm_friction'] = tr['ct_friction']['rms_mm']
    out['track_pdg_over_ct_nofriction'] = tr['pdg_nofriction']['rms_mm'] / tr['ct_nofriction']['rms_mm']
    out['track_pdg_over_ct_friction'] = tr['pdg_friction']['rms_mm'] / tr['ct_friction']['rms_mm']
    return out, logs


# ---- advanced: the standing robot ------------------------------------------------------------------------------------------------

def feet_points(m, d, idx):
    """[(tree body of the calf, foot sphere centre in world)] for the four feet, LEGS order (module 05's tree numbering)."""
    return [(m.geom_bodyid[g] - 1, d.geom_xpos[g].copy()) for g in idx.feet]


def rot_xy(roll, pitch):
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    return np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])


BASE_MOTION = dict(z=(0.04, 1.0), pitch=(0.12, 0.7), roll=(0.08, 0.5))     # (amplitude m or rad, frequency Hz)


def stance(mode, friction, duration=5.0, settle=0.5, move=True, mp4=None, still=None, wn_move=None, foot_radius=None):
    """Start: sim.place_on_ground(Q_STAND), then `settle` s of stance computed torque holding Q_STAND (the same for every run).
    Then the feet stay where they are and the base follows BASE_MOTION (ramped over 1 s, or held when move is False); the joint
    reference is module 04's closed-form IK of each foot in the moving base frame. mode: 'pd' (STANCE_PD), 'pdg' (PD + static
    contact-consistent torques at the measured state), 'ct' (stance computed torque, STANCE_CT). Ground truth state is used.
    foot_radius: shrink the foot collision spheres (same centres) to test how much of the error the rolling causes."""
    m, d = sim.load(); idx = sim.index(m); T = Tree(m); dt = m.opt.timestep
    if not friction:
        m.dof_frictionloss[:] = 0
    r_foot = foot_radius or sim.FOOT_RADIUS
    m.geom_size[idx.feet, 0] = r_foot
    legs = [Leg(m, l) for l in LEGS]; wn, zeta = STANCE_CT['wn'], STANCE_CT['zeta']
    sim.place_on_ground(m, d, sim.Q_STAND, clearance=r_foot - sim.FOOT_RADIUS); mujoco.mj_forward(m, d)
    hold = lambda m, d: ctl.stance_computed_torque(T, d.qpos.copy(), from_mj_vel(d.qpos, d.qvel), STAND, np.zeros(12), np.zeros(12),  # noqa: E731
                                                   wn ** 2, 2 * zeta * wn, feet_points(m, d, idx), B_JOINT, dt)[0]
    sim.run(m, d, hold, settle)
    t0 = d.time; pf = sim.foot_positions(m, d).copy(); pb0, _, Rb0 = sim.base_pose(d); pb0, Rb0 = pb0.copy(), Rb0.copy()
    wn = wn_move or wn
    calf = [idx.legs[l]['calf'] for l in LEGS]
    pitch_y = lambda d: np.array([np.arctan2(d.xmat[b].reshape(3, 3)[0, 2], d.xmat[b].reshape(3, 3)[2, 2]) for b in calf])  # noqa: E731
    th0 = pitch_y(d)
    ramp = lambda tau: (lambda s: 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)(np.clip(tau, 0, 1)) if move else 0.0  # noqa: E731
    (Az, fz), (Ap, fp), (Ar, fr) = BASE_MOTION['z'], BASE_MOTION['pitch'], BASE_MOTION['roll']

    def base_ref(tau):
        s = ramp(tau)
        return (pb0 + [0, 0, -s * Az * 0.5 * (1 - np.cos(2 * np.pi * fz * tau))],
                Rb0 @ rot_xy(s * Ar * np.sin(2 * np.pi * fr * tau), s * Ap * np.sin(2 * np.pi * fp * tau)))

    def q_ref(tau):
        p, R = base_ref(tau)
        return np.concatenate([ik_ref(L, R.T @ (pf[k] - p), STAND[3 * k:3 * k + 3]) for k, L in enumerate(legs)])
    if not move:                                           # held base: the reference is constant, so compute the IK once
        q_hold = q_ref(0.0); q_ref = lambda tau: q_hold  # noqa: E731

    def refs(tau, h=1e-3):
        qm, q0, qp = q_ref(tau - h), q_ref(tau), q_ref(tau + h)
        return q0, (qp - qm) / (2 * h), (qp - 2 * q0 + qm) / h ** 2
    log = []

    def ctrl(m, d):
        q, v = d.qpos.copy(), from_mj_vel(d.qpos, d.qvel); q_d, v_d, a_d = refs(d.time - t0); feet = feet_points(m, d, idx)
        if mode == 'ct':
            tau, f = ctl.stance_computed_torque(T, q, v, q_d, v_d, a_d, wn ** 2, 2 * zeta * wn, feet, B_JOINT, dt)
            return tau
        tau = ctl.pd(q[7:], v[6:], q_d, v_d, STANCE_PD['kp'], STANCE_PD['kd'])
        return tau + (ctl.static_torques(T, q, feet)[0] if mode == 'pdg' else 0)

    def on_step(m, d):
        tau = d.time - t0; p, R = base_ref(tau); pb, _, Rb = sim.base_pose(d)
        ang = np.arccos(np.clip((np.trace(R.T @ Rb) - 1) / 2, -1, 1))
        F = sim.foot_forces(m, d); fp_ = sim.foot_positions(m, d)
        log.append(np.concatenate([[tau], pb - p, [ang], pb, p, F.ravel(), np.linalg.norm((fp_ - pf)[:, :2], axis=1),
                                   d.qpos[7:] - q_ref(tau), d.actuator_force, r_foot * (pitch_y(d) - th0),
                                   (fp_ - pf)[:, 0]]))
    rec = recorder(m, mp4, contacts=True, distance=1.25, azimuth=145, elevation=-14)
    if rec is not None:
        rec.n = int(np.ceil(t0 * rec.fps))                 # the Recorder counts frames from sim time zero
    run(m, d, ctrl, duration, on_step, rec, still)
    A = np.array(log); after = A[:, 0] > 1.0
    e_p = np.linalg.norm(A[:, 1:4], axis=1); F = A[:, 11:23].reshape(-1, 4, 3); ej = A[:, 27:39]
    return A, dict(base_rms_mm=float(np.sqrt(np.mean(e_p[after] ** 2)) * 1e3), base_max_mm=float(e_p[after].max() * 1e3),
                   base_z_rms_mm=float(np.sqrt(np.mean(A[after, 3] ** 2)) * 1e3),
                   base_xy_rms_mm=float(np.sqrt(np.mean(np.sum(A[after, 1:3] ** 2, axis=1))) * 1e3),
                   orient_rms_deg=float(np.degrees(np.sqrt(np.mean(A[after, 4] ** 2)))),
                   joint_rms_rad=float(np.sqrt(np.mean(ej[after] ** 2))), foot_slip_max_mm=float(A[:, 23:27].max() * 1e3),
                   min_normal_force_N=float(F[:, :, 2].min()),
                   max_tangential_over_normal=float((np.linalg.norm(F[:, :, :2], axis=2) / np.maximum(F[:, :, 2], 1e-9)).max()),
                   torque_max_Nm=float(np.abs(A[:, 39:51]).max()), settle_base_z_m=float(pb0[2]),
                   rolling_pred_max_mm=float(np.abs(A[:, 51:55]).max() * 1e3), foot_x_slip_max_mm=float(np.abs(A[:, 55:59]).max() * 1e3),
                   foot_x_minus_rolling_max_mm=float(np.abs(A[:, 55:59] - A[:, 51:55]).max() * 1e3))


def static_check():
    """Static torques at a settled stance, fed to module 05's KKT contact solve with zero velocity: the accelerations should be
    zero and the KKT contact forces equal the min-norm forces chosen here."""
    m, d = sim.load(); idx = sim.index(m); T = Tree(m); m.dof_frictionloss[:] = 0
    sim.stand(m, d, settle=1.0); mujoco.mj_forward(m, d)
    q = d.qpos.copy(); feet = feet_points(m, d, idx)
    tau, f = ctl.static_torques(T, q, feet); gen = np.r_[np.zeros(6), tau]
    a, lam, _ = T.contact_kkt(q, np.zeros(18), gen, feet)
    mg = m.body_subtreemass[1] * G
    return dict(stance_static_kkt_acc_max=float(np.abs(a).max()), stance_static_kkt_force_err_max_N=float(np.abs(lam - f).max()),
                static_forces_N=f.tolist(), static_torques_Nm=tau.tolist(), weight_ratio=float(f[:, 2].sum() / mg),
                mujoco_forces_N=sim.foot_forces(m, d).tolist(), mujoco_torques_Nm=d.actuator_force.tolist())


def advanced(media):
    out: dict[str, Any] = static_check(); logs = {}
    hold = {}
    for mode in ('pd', 'pdg'):
        _, hold[mode] = stance(mode, False, duration=2.0, move=False)
    out['hold'] = hold
    out['stance_hold_pd_over_pdg'] = hold['pd']['joint_rms_rad'] / hold['pdg']['joint_rms_rad']
    tr = {}
    for mode in ('pd', 'pdg', 'ct'):
        logs[mode], tr[mode] = stance(mode, True, mp4=MEDIA / 'stance_ct.mp4' if (media and mode == 'ct') else None,
                                      still=MEDIA / 'stance_ct.png')
    _, tr['ct_nofriction'] = stance('ct', False)          # failure analysis: what friction loss costs
    _, tr['ct_wn40'] = stance('ct', True, wn_move=40.0)    # and whether it scales as 1 / wn^2
    _, tr['ct_point_foot'] = stance('ct', True, foot_radius=0.002)   # foot spheres 22 -> 2 mm: how much error the rolling causes
    out['tracking'] = tr
    out['stance_ct_base_rms_mm'] = tr['ct']['base_rms_mm']
    out['stance_pd_over_ct_base_rms'] = tr['pd']['base_rms_mm'] / tr['ct']['base_rms_mm']
    out['stance_ct_foot_slip_max_mm'] = tr['ct']['foot_slip_max_mm']
    out['stance_ct_min_normal_force_N'] = tr['ct']['min_normal_force_N']
    return out, logs



# ---- figures ---------------------------------------------------------------------------------------------------------------

STY = dict(pd=(C['muted'], ':', 'PD'), pdg=(C['muted'], '--', 'PD + gravity'), pdgb=(C['muted'], '-.', 'PD + gravity + damping'),
           imp=(C['est2'], '-', 'impedance'), ct=(C['est'], '-', 'computed torque'))


def fig_block():
    fig, ax = fs.diagram(7.6, 3.3, (0, 1.9), (0, 0.82))
    fs.box(ax, (0.02, 0.50), 0.26, 0.20, 'reference\n$q_d,\\ \\dot q_d,\\ \\ddot q_d$', color=C['plan'], fontsize=8)
    fs.box(ax, (0.40, 0.50), 0.36, 0.20, '$a_c = \\ddot q_d + K_p e + K_d \\dot e$', fontsize=8)
    fs.box(ax, (0.88, 0.50), 0.42, 0.20, 'RNEA (module 05)\n$\\tau = M(q)\\,a_c + h(q,\\dot q) + B\\dot q$', fontsize=8)
    fs.box(ax, (1.44, 0.50), 0.40, 0.20, 'robot (MuJoCo)\n$M\\ddot q + h + B\\dot q = \\tau$', color=C['gt'], fontsize=8)
    fs.arrow(ax, (0.28, 0.60), (0.40, 0.60)); fs.arrow(ax, (0.76, 0.60), (0.88, 0.60), '$a_c$')
    fs.arrow(ax, (1.30, 0.60), (1.44, 0.60), '$\\tau$')
    ax.plot([1.84, 1.88, 1.88, 0.58], [0.60, 0.60, 0.38, 0.38], color=C['ink'], lw=1.2)
    fs.arrow(ax, (0.58, 0.38), (0.58, 0.50), None); ax.text(1.23, 0.34, 'measured $q,\\ \\dot q$', ha='center', va='top', fontsize=8)
    ax.plot([1.09, 1.09], [0.38, 0.50], color=C['ink'], lw=1.2); fs.arrow(ax, (1.09, 0.38), (1.09, 0.50))
    ax.text(0.95, 0.78, 'Computed torque: the model cancels $M$, $h$ and $B$, leaving $\\ddot e + K_d \\dot e + K_p e = 0$ for every joint',
            ha='center', fontsize=8.5)
    rows = ['PD:  $\\tau = K_p e + K_d \\dot e$', 'PD + gravity:  $\\tau = K_p e + K_d \\dot e + g(q)$',
            'Impedance:  $\\tau = J^T\\,[K(p_d - p) + D(\\dot p_d - J\\dot q)] + g(q) + B\\dot q$',
            'Standing robot:  RNEA split into $\\tau$ and foot forces $f$ with $J_{c,b}^T f$ = base rows']
    for k, r in enumerate(rows):
        ax.text(0.04, 0.24 - 0.065 * k, r, fontsize=8, color=C['ink'])
    fs.save(fig, FIG / 'control_laws')


def fig_steps(F, logs):
    """Rows A, B: MuJoCo (ground truth, grey) against the scalar model (blue) and the coupled Euler-step model (violet markers,
    drawn on top). Row 3: MuJoCo minus the coupled model, friction loss off, which the curves above cannot show."""
    fig, axs = plt.subplots(3, 3, figsize=(8.6, 7.4), sharex=True, gridspec_kw=dict(height_ratios=[1, 1, 0.7]))
    for r, name in enumerate('AB'):
        for j, jn in enumerate(JOINTS):
            ax = axs[r, j]; row = F['steps'][f'{name}_{jn}']
            p = logs[(name, j, 'pred')]; dsc = logs[(name, j, 'disc')]
            for fr, ls in ((False, '-'), (True, ':')):
                A = logs[(name, j, fr)]
                ax.plot(A[:, 0], A[:, 1], color=C['gt'], ls=ls, lw=1.6 if not fr else 1.2, label=f'MuJoCo, friction loss {"on" if fr else "off"}')
            ax.plot(p[:, 0], p[:, 1], color=C['est'], lw=1.0, label='second order, $M_{ii}$')
            ax.plot(dsc[::8, 0], dsc[::8, 1], 'o', color=C['est2'], ms=2.6, mfc='none', mew=0.7, zorder=3,
                    label='coupled model, Euler step')
            zm = row['nofriction'].get('zeta_from_overshoot')
            ax.set_title(f'{name}: FL {jn}, $k_p$ {row["kp"]:.1f}, $k_d$ {row["kd"]:.2f}\n$\\zeta$ pred {row["zeta_pred"]:.2f}' +
                         (f', meas {zm:.3f}' if zm else ''), fontsize=8)
            if j == 0:
                ax.set_ylabel('joint angle [rad]')
            A = logs[(name, j, False)]; n = min(len(A), len(dsc))
            axs[2, j].plot(A[:n, 0], (A[:n, 1] - dsc[:n, 1]) * 1e3, color=C['est2'], ls='-' if name == 'A' else '--', lw=0.9,
                           label=f'design {name}')
    for j in range(3):
        axs[2, j].axhline(0, color=C['ink'], lw=0.5); axs[2, j].set_xlabel('time [s]'); axs[2, j].set_xlim(0, 0.6)
    axs[2, 0].set_ylabel('MuJoCo - coupled\nmodel [mrad]'); axs[2, 0].legend(fontsize=6.5)
    axs[0, 0].legend(fontsize=6.5, loc='lower right')
    fig.suptitle('Joint steps of 0.2 rad, PD + g(q), base welded (A: kp 40, kd 1; B: placed at wn 30 rad/s, zeta 0.3)', fontsize=9)
    fs.save(fig, FIG / 'step_response')


def fig_gravity(F):
    g = F['gravity']; x = np.arange(3); w = 0.26
    fig, ax = plt.subplots(figsize=(5.6, 3.2))
    ax.bar(x - w, np.array(g['pd_predicted_offset_rad'][:3]) * 1e3, w, color=C['plan'], label='PD, predicted: $k_p(q_d - q) = g(q)$')
    ax.bar(x, np.array(g['pd_offset_rad'][:3]) * 1e3, w, color=C['bad'], label='PD, MuJoCo')
    ax.bar(x + w, np.array(g['pdg_offset_rad'][:3]) * 1e3, w, color=C['good'], label='PD + g(q), MuJoCo')
    ax.axhline(0, color=C['ink'], lw=0.6)
    ax.set_xticks(x); ax.set_xticklabels([f'FL {n}' for n in JOINTS])
    ax.set(ylabel='steady offset $q - q_d$ [mrad]', title='Holding the standing pose, base welded, kp 40, friction loss off')
    ax.legend(fontsize=7)
    fs.save(fig, FIG / 'gravity_offset')


def fig_stiffness(I, logs):
    fig, axs = plt.subplots(1, 2, figsize=(8.4, 3.3))
    ax = axs[0]
    for fr, col, mk in ((False, C['est'], 'o'), (True, C['est2'], 's')):
        r = I[f'stiffness_{"friction" if fr else "nofriction"}']; X, Fo = np.array(r['displacement_mm']), np.array(r['force_N'])
        for k in range(6):
            a = k // 2
            ax.plot(Fo[k, a], X[k, a], mk, color=col, ms=5, mfc='none' if fr else col,
                    label=(f'MuJoCo, friction loss {"on" if fr else "off"}' if k == 0 else None))
    f = np.linspace(-F_TEST, F_TEST, 3); ax.plot(f, f / K_IMP * 1e3, color=C['plan'], lw=1.2, label=f'$F/K$, K = {K_IMP:.0f} N/m')
    ax.set(xlabel='applied force along x, y or z [N]', ylabel='foot displacement along it [mm]', title='Static stiffness of the FL foot')
    ax.legend(fontsize=7)
    ax = axs[1]; A = logs[('stiff', True)]
    for a, ls in zip(range(3), ('-', '--', ':')):
        ax.plot(A[:, 0], A[:, 1 + a] * 1e3, color=C['est2'], ls=ls, lw=0.9, label='xyz'[a])
    ax2 = ax.twinx(); ax2.plot(A[:, 0], np.linalg.norm(A[:, 4:7], axis=1), color=C['gt'], lw=0.8); ax2.set_ylabel('|F| [N]', color=C['gt'])
    ax.set(xlabel='time [s]', ylabel='foot displacement [mm]', title='Friction loss on: +-10 N along x, y, z'); ax.legend(fontsize=7, ncol=3)
    fs.save(fig, FIG / 'impedance_stiffness')


def fig_tracking(I, logs):
    fig = plt.figure(figsize=(8.6, 6.0)); gs = fig.add_gridspec(2, 2)
    a0, a1, a2 = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, :])
    sel = None
    for mode, (col, ls, name) in STY.items():
        A = logs[(mode, False)]; sel = (A[:, 0] > 1.0 + 2 / CIRCLE['f']) & (A[:, 0] <= 1.0 + 3 / CIRCLE['f'])
        a0.plot(A[sel, 1] * 1e3, A[sel, 3] * 1e3, color=col, ls=ls, lw=1.0, label=name)
        err = np.linalg.norm(A[:, 1:4] - A[:, 4:7], axis=1)
        a2.semilogy(A[:, 0], err * 1e3 + 1e-6, color=col, ls=ls, lw=0.9, label=name)
    assert sel is not None                                          # the last mode's one-cycle window
    A = logs[('ct', False)]; a0.plot(A[sel, 4] * 1e3, A[sel, 6] * 1e3, color=C['plan'], lw=2.2, alpha=0.5, zorder=0, label='reference')
    a0.set(xlabel='foot x, base frame [mm]', ylabel='foot z [mm]', title='One cycle, friction loss off'); a0.set_aspect('equal', 'datalim')
    a0.legend(fontsize=6.5, loc='upper right')
    modes = list(STY); x = np.arange(len(modes)); tr = I['tracking']
    a1.bar(x - 0.2, [tr[f'{k}_nofriction']['rms_mm'] for k in modes], 0.4, color=C['est'], label='friction loss off')
    a1.bar(x + 0.2, [tr[f'{k}_friction']['rms_mm'] for k in modes], 0.4, color=C['est2'], label='friction loss on')
    a1.set_yscale('log'); a1.set_xticks(x); a1.set_xticklabels(['PD', 'PD+g', 'PD+g+B', 'imp.', 'CT'], fontsize=7.5)
    a1.set(ylabel='foot RMS error, t > 1 s [mm]', title='Same poles: wn 30 rad/s, zeta 1'); a1.legend(fontsize=7)
    a2.set(xlabel='time [s]', ylabel='foot position error [mm]', ylim=(0.05, 200), title='Error along the run, friction loss off (radius ramps up over the first 1 s)')
    a2.legend(fontsize=7, ncol=5, loc='upper center')
    fs.save(fig, FIG / 'foot_tracking')


def fig_stance(Ad, logs):
    fig, axs = plt.subplots(2, 2, figsize=(8.6, 5.8))
    sty = dict(pd=(C['muted'], ':', 'PD 60 / 2'), pdg=(C['muted'], '--', 'PD + static torques'), ct=(C['est'], '-', 'computed torque, wn 20'))
    for mode, (col, ls, name) in sty.items():
        A = logs[mode]
        axs[0, 0].plot(A[:, 0], A[:, 3] * 1e3, color=col, ls=ls, lw=0.9, label=name)
        axs[0, 1].plot(A[:, 0], np.degrees(A[:, 4]), color=col, ls=ls, lw=0.9, label=name)
    A = logs['ct']
    axs[0, 0].plot(A[:, 0], (A[:, 10] - A[0, 10]) * 1e3 * 0.25, color=C['plan'], lw=1.0, label='reference height / 4 (shape)')
    axs[0, 0].set(xlabel='time after settling [s]', ylabel='base height error [mm]', title='Base height: measured - reference'); axs[0, 0].legend(fontsize=6.5)
    tr = Ad['tracking']
    axs[0, 1].set(xlabel='time after settling [s]', ylabel='base attitude error [deg]',
                  title=f'Attitude error; CT wn 40: {tr["ct_wn40"]["orient_rms_deg"]:.2f} deg RMS, no friction loss: {tr["ct_nofriction"]["orient_rms_deg"]:.2f}')
    axs[0, 1].title.set_fontsize(8)
    F = A[:, 11:23].reshape(-1, 4, 3)
    for k, l in enumerate(LEGS):
        axs[1, 0].plot(A[:, 0], F[:, k, 2], color=fs.LEGS[l], lw=0.9, label=l)
    axs[1, 0].set(xlabel='time after settling [s]', ylabel='normal force [N]', title='Computed torque: foot normal forces (MuJoCo)'); axs[1, 0].legend(fontsize=7, ncol=4)
    for k, l in enumerate(LEGS):
        axs[1, 1].plot(A[:, 0], A[:, 55 + k] * 1e3, color=fs.LEGS[l], lw=0.9, label=f'{l} measured')
        axs[1, 1].plot(A[:, 0], A[:, 51 + k] * 1e3, color=fs.LEGS[l], lw=0.9, ls='--')
    axs[1, 1].set(xlabel='time after settling [s]', ylabel='foot centre x shift [mm]',
                  title='Failure: the feet roll; dashed = r x calf pitch change'); axs[1, 1].legend(fontsize=6.5, ncol=2)
    fs.save(fig, FIG / 'stance_tracking')


# ---- main --------------------------------------------------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--no-media', action='store_true')
    ap.add_argument('--json', default=str(HERE / 'results.json')); a = ap.parse_args(); t0 = time.time(); media = not a.no_media
    res: dict[str, Any] = dict(load_average_start=os.getloadavg())
    print('fundamental ...'); res['fundamental'], Lf = fundamental()
    print('intermediate ...'); res['intermediate'], Li = intermediate(media)
    print('advanced ...'); res['advanced'], La = advanced(media)
    fig_block(); fig_steps(res['fundamental'], Lf); fig_gravity(res['fundamental']); fig_stiffness(res['intermediate'], Li)
    fig_tracking(res['intermediate'], Li); fig_stance(res['advanced'], La)
    flat = {k: v for sec in ('fundamental', 'intermediate', 'advanced') for k, v in res[sec].items()}
    res['checks'] = {k: dict(value=flat[k], op=op, threshold=thr, passed=check(k, flat[k])) for k, (op, thr) in ACCEPT.items()}
    res['passed'] = sum(c['passed'] for c in res['checks'].values()); res['n_checks'] = len(ACCEPT)
    res['media'] = {p.name: p.stat().st_size for p in map(pathlib.Path, GL['written']) if p.exists()}
    res['wall_time_s'] = time.time() - t0; res['load_average_end'] = os.getloadavg()
    pathlib.Path(a.json).write_text(json.dumps(res, indent=1, default=float))
    for k, c in res['checks'].items():
        print(f'{"PASS" if c["passed"] else "MISS"}  {k:42s} {c["value"]:.4g} {c["op"]} {c["threshold"]}')
    print(f'{res["passed"]} of {res["n_checks"]} checks pass, {res["wall_time_s"]:.0f} s')


if __name__ == '__main__':
    main()
