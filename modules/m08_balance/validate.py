#!/usr/bin/env python3
"""Experiment for module 08, all three levels.
  fundamental: centre of mass against MuJoCo and Pinocchio, support polygon against scipy, static margin against a brute-force
      distance, static foot loads against MuJoCo, and a lateral CoM sweep under the balance controller up to the polygon edge.
  intermediate: the GRF QP against scipy SLSQP and module 04's solver on random instances, its torque-limit and friction cases,
      and the standing balance controller: commanded against measured forces, CoM and attitude steps.
  advanced: centroidal momentum against Pinocchio and MuJoCo, the whole-body Newton-Euler balance during a push, and push
      recovery: impulses of increasing size on the base, balance controller against joint PD, against the LIP bound.
Writes results.json, figures/ (PNG + SVG) and media/ (MP4 + PNG).
usage: python validate.py [--no-media]"""
import argparse, json, os, pathlib, sys, time
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
import sim  # noqa: E402  (first: sets MUJOCO_GL before mujoco is imported)
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import mujoco  # noqa: E402
import pinocchio as pin  # noqa: E402
from scipy.optimize import minimize  # noqa: E402
from scipy.spatial import ConvexHull  # noqa: E402
from common import G, GO2_XML, LEGS  # noqa: E402
import balance as B  # noqa: E402
from dynamics import from_mj_vel, to_pin_q  # noqa: E402
from diffik import qp_active_set  # noqa: E402

C = fs.C
FIG, MEDIA = HERE / 'figures', HERE / 'media'
GAINS = dict(wn=12.0, zeta=1.0, wn_r=15.0, zeta_r=1.0)      # balance controller used for the sweep, the pushes and the break-it runs
GAINS_HOLD = dict(GAINS, wn_r=30.0)                          # attitude loop twice as stiff, for standing and the steps (Failure analysis: friction loss)
PUSH = dict(dt=0.1, pre=0.3, after=2.0)                       # s: push duration, hold before, observation after
RECOVERED = dict(tilt_deg=5.0, dz=0.03, speed=0.05, slip=0.05)  # end-of-trial limits, fixed before the bisection run
DIRS = dict(fwd=(1.0, 0.0), lat=(0.0, 1.0), back=(-1.0, 0.0))
SCAN = np.arange(4.0, 41.0, 4.0)                              # N s, coarse scan shown in the figure
J_HI, J_TOL = 48.0, 0.5                                       # N s, bisection bracket and resolution
SHIFTS = np.arange(0.0, 0.161, 0.02)                          # m, lateral CoM targets; 0.16 lies outside the polygon

# Acceptance thresholds. Set after a coarse prototype (4 N s push steps, gains 8 and 12 rad/s) and before the full run.
ACCEPT = {
    # fundamental
    'com_vs_mujoco_max_m': ('<', 1e-12),             # 200 random configurations
    'com_vs_pinocchio_max_m': ('<', 1e-12),
    'hull_area_vs_scipy_max_rel': ('<', 1e-12),       # 200 random point sets
    'margin_vs_bruteforce_max_m': ('<', 1e-12),       # 2000 random points inside
    'static_forces_vs_mujoco_max_N': ('<', 1.0),      # standing under joint PD (sim.stand)
    'com_shift_force_err_max_N': ('<', 3.0),          # balance controller, every shift with margin > 0
    # intermediate
    'qp_vs_slsqp_force_max_N': ('<', 1e-3),           # 300 random instances
    'qp_vs_slsqp_cost_excess_max_rel': ('<=', 1e-9),  # own QP never worse than SLSQP
    'qp_constraint_violation_max': ('<', 1e-9),
    'qp_kkt_stationarity_max': ('<', 1e-6),
    'qp_vs_m04_force_max_N': ('<', 1e-6),             # where module 04's solver converges
    'qp_torque_case_excess_max_Nm': ('<=', 1e-9),     # knee limit cut below the standing knee torque
    'qp_friction_case_ratio_excess_max': ('<=', 1e-9),  # |f_t| / f_z - mu with a lateral demand of 0.8 m g
    'stand_cmd_vs_measured_rms_N': ('<', 0.5),        # balance controller standing still, all 12 force components
    'stand_internal_lateral_max_N': ('<', 0.5),       # measured |f_y| per foot (joint PD stand: about 7 to 10 N)
    'com_step_final_err_mm': ('<', 5.0),              # 2 cm lateral CoM step, 1.5 s after it
    'attitude_step_final_err_deg': ('<', 0.5),        # |log(R_d R^T)| 1.5 s after the 5 deg pitch step (roll included)
    # advanced
    'ag_vs_pinocchio_max': ('<', 1e-9),               # 100 random floating-base states, units of momentum
    'hg_vs_mujoco_max': ('<', 1e-9),
    'ic_vs_pinocchio_max_kgm2': ('<', 1e-9),
    'newton_euler_lin_rel_rms': ('<', 0.05),          # dh/dt against the external wrench, lateral push
    'newton_euler_ang_rel_rms': ('<', 0.05),
    'push_qp_over_pd_min': ('>=', 1.0),               # min over directions of J_max(QP) / J_max(PD)
    'push_qp_over_lip_max': ('<=', 1.1),              # max over directions of J_max(QP) / LIP bound
}


def check(key, val):
    op, thr = ACCEPT[key]
    return bool({'<': val < thr, '<=': val <= thr, '>=': val >= thr, '>': val > thr}[op])


GL = dict(ok=True, written=[])


class BalanceRecorder(sim.Recorder):
    """sim.Recorder plus overlays drawn into the scene: support polygon on the floor, CoM ground projection (green inside,
    red outside), and the push force as an arrow at the base."""
    push = None

    def render(self, d):
        if not self.ok:
            return None
        self.renderer.update_scene(d, camera=self.cam, scene_option=self.opt)
        scn = self.renderer.scene
        P = d.geom_xpos[sim.index(self.m).feet].copy(); P[:, 2] = 0.003
        V = B.hull(P); c = d.subtree_com[1].copy()
        inside = B.margin(c, V) > 0

        def add(kind, a, b, width, rgba):
            if scn.ngeom >= scn.maxgeom:
                return
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, kind, np.zeros(3), np.zeros(3), np.zeros(9), np.array(rgba, np.float32))
            mujoco.mjv_connector(g, kind, width, np.asarray(a, float), np.asarray(b, float))
            scn.ngeom += 1
        for i in range(len(V)):
            a, b = V[i], V[(i + 1) % len(V)]
            add(mujoco.mjtGeom.mjGEOM_CAPSULE, [*a, 0.003], [*b, 0.003], 0.005, (0.92, 0.93, 0.95, 1))
        col = (0.11, 0.50, 0.28, 1) if inside else (0.75, 0.15, 0.15, 1)
        add(mujoco.mjtGeom.mjGEOM_CAPSULE, [c[0], c[1], 0.003], [c[0], c[1], 0.004], 0.012, col)
        add(mujoco.mjtGeom.mjGEOM_LINE, [c[0], c[1], 0.004], c, 2, col)
        if self.push is not None:
            p = d.xipos[sim.index(self.m).base]; u = self.push / np.linalg.norm(self.push)
            add(mujoco.mjtGeom.mjGEOM_ARROW, p - 0.35 * u, p - 0.06 * u, 0.015, (0.79, 0.52, 0.06, 1))
        return self.renderer.render()


def recorder(m, mp4, **kw):
    if not (mp4 and GL['ok']):
        return None
    m.mat_reflectance[:] = 0.0                                     # display only: no floor mirror image under the overlay
    rec = BalanceRecorder(m, mp4, **kw); GL['ok'] = rec.ok
    if rec.ok and rec.mp4:
        GL['written'].append(rec.mp4)
    return rec if rec.ok else None


def controller(m, kind, hold=False):
    return B.Balance(m, **(GAINS_HOLD if hold else GAINS)) if kind == 'qp' else sim.joint_pd(m, sim.Q_STAND)


def ground_feet(m, d):
    P = sim.foot_positions(m, d); P[:, 2] = 0.0
    return P


# ---- fundamental ---------------------------------------------------------------------------------------------------------

def random_joints(m, rng):
    idx = sim.index(m)
    lo, hi = m.jnt_range[m.dof_jntid[idx.qvel]].T
    return rng.uniform(lo, hi)


def random_state(m, rng):
    qpos = np.zeros(19); qpos[:3] = rng.normal(0, 0.5, 3); u = rng.normal(size=4); qpos[3:7] = u / np.linalg.norm(u)
    qpos[7:] = random_joints(m, rng)
    return qpos, rng.normal(0, 1, 18)


def hull_margin_errors(rng, n):
    """Hull area against scipy (relative; 1 if the hull is not counter-clockwise) and margin against the brute-force distance
    to every edge segment, over n random point sets with 10 interior points each. Returns the two maxima."""
    e_area = e_marg = 0.0
    for _ in range(n):
        P = rng.normal(0, 0.2, (rng.integers(3, 9), 2))
        V = B.hull(P); H = ConvexHull(P)
        x, y = V[:, 0], V[:, 1]
        area = 0.5 * np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)       # shoelace; positive means CCW
        e_area = max(e_area, abs(area - H.volume) / H.volume, 0.0 if area > 0 else 1.0)
        for _ in range(10):
            w = rng.dirichlet(np.ones(len(V))); q = w @ V                      # a point inside
            seg = []
            for a, b in zip(V, np.roll(V, -1, axis=0)):
                t = np.clip((q - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1); seg.append(np.linalg.norm(q - a - t * (b - a)))
            e_marg = max(e_marg, abs(B.margin(q, V) - min(seg)))
    return e_area, e_marg


def fundamental(media, n=200):
    out, logs = {}, {}
    rng = np.random.default_rng(0)
    m, d = sim.load(); T = B.Tree(m)
    pm = pin.buildModelFromMJCF(str(GO2_XML)); pdat = pm.createData()
    e_mj = e_pin = 0.0
    for _ in range(n):
        qpos, _ = random_state(m, rng)
        d.qpos[:] = qpos; mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
        c = B.com(T, qpos)
        e_mj = max(e_mj, np.abs(c - d.subtree_com[1]).max())
        e_pin = max(e_pin, np.abs(c - pin.centerOfMass(pm, pdat, to_pin_q(qpos))).max())
    out['com_vs_mujoco_max_m'], out['com_vs_pinocchio_max_m'] = e_mj, e_pin

    out['hull_area_vs_scipy_max_rel'], out['margin_vs_bruteforce_max_m'] = hull_margin_errors(rng, n)

    # standing under joint PD: static loads, margin, tripod margins, LIP numbers
    z = sim.stand(m, d); mass = float(m.body_subtreemass[1])
    mujoco.mj_forward(m, d)
    c = B.com(T, d.qpos); P = ground_feet(m, d); V = B.hull(P)
    fz_pred = B.static_forces(P, c, mass); F = sim.foot_forces(m, d)
    out['stand'] = dict(base_z_m=z, com_m=c, feet_m=P[:, :2], margin_m=B.margin(c, V), fz_pred_N=fz_pred,
                        fz_mujoco_N=F[:, 2], fy_mujoco_N=F[:, 1], mass_kg=mass)
    out['static_forces_vs_mujoco_max_N'] = float(np.abs(fz_pred - F[:, 2]).max())
    out['tripod_margin_m'] = {l: B.margin(c, B.hull(np.delete(P, k, 0))) for k, l in enumerate(LEGS)}

    # lateral CoM sweep under the balance controller
    sim.stand(m, d, 0.5); ctl = controller(m, 'qp'); sim.run(m, d, ctl, 0.3); c0 = ctl.c_d.copy()
    d.time = 0.0                                  # Recorder counts frames from t = 0: video time = simulated time
    rec = recorder(m, MEDIA / 'com_shift.mp4' if media else None, azimuth=200.0, elevation=-30.0, distance=1.4)
    rows, t_off = [], d.time
    for dy in SHIFTS:
        ctl.c_d = c0 + [0, dy, 0]
        sim.run(m, d, ctl, 1.0, on_step=rec)
        cc = B.com(T, d.qpos); P = ground_feet(m, d); V = B.hull(P); F = sim.foot_forces(m, d)
        rows.append(dict(target_dy_m=dy, com_dy_m=cc[1] - c0[1], com_err_mm=(cc - ctl.c_d) * 1e3, margin_m=B.margin(cc, V),
                         target_margin_m=B.margin(ctl.c_d, V), fz_N=F[:, 2], fz_pred_N=B.static_forces(P, cc, mass),
                         fz_cmd_N=ctl.f.reshape(4, 3)[:, 2], tilt_deg=np.degrees(np.arccos(sim.base_pose(d)[2][2, 2])),
                         wrench_err=np.linalg.norm(B.wrench_matrix(P, cc) @ ctl.f - ctl.log[-1]['w_d'])))
        if rec is not None and dy == SHIFTS[-2]:
            rec.still(d, MEDIA / 'com_shift.png')
    if rec is not None:
        rec.close(); rec.__exit__()
    inside = [r for r in rows if r['margin_m'] > 0 and r['target_margin_m'] > 0]
    out['com_shift'] = rows
    out['com_shift_force_err_max_N'] = float(max(np.abs(r['fz_N'] - r['fz_pred_N']).max() for r in inside))
    out['com_shift_max_reached_m'] = float(max(r['com_dy_m'] for r in inside))
    logs['t_shift'] = d.time - t_off
    return out, logs


# ---- intermediate --------------------------------------------------------------------------------------------------------

def qp_instance(m, d, T, rng, idx):
    """Random GRF problem around the standing pose: perturbed joints, random wrench demand, random torque-limit scale."""
    d.qpos[:] = QSTAND0; d.qpos[idx.qpos] += rng.normal(0, 0.08, 12); mujoco.mj_kinematics(m, d)
    q = d.qpos.copy(); P = d.geom_xpos[idx.feet].copy(); P[:, 2] = P[:, 2].min()
    c = B.com(T, q); mass = float(m.body_subtreemass[1])
    feet = [(m.geom_bodyid[g] - 1, p) for g, p in zip(idx.feet, P)]
    J = B.contact_jacobian(T, q, feet); g = T.gravity_torque(q)
    w = np.r_[mass * G * np.array([0, 0, 1]) + rng.normal(0, [40, 40, 60]), rng.normal(0, 8, 3)]
    tau_max = B.TAU_MAX * rng.uniform(0.25, 1.0)
    Ai, bi = B.friction_rows(4); At, bt = B.torque_rows(J[:, 6:], g[6:], tau_max)
    S = np.diag([1, 1, 1, 20, 20, 10.0]); alpha = 1e-3
    return B.wrench_matrix(P, c), w, np.vstack([Ai, At]), np.r_[bi, bt], S, alpha, J, g, tau_max


def limit_cases(m, d, T, idx):
    """The two hand-made QP cases at the standing pose QSTAND0: knee torque limit 5 N m and a lateral demand of 0.8 m g."""
    # torque-limit case: knee limit 5 N m, below the 5.8 to 7.2 N m the standing knees need
    d.qpos[:] = QSTAND0; mujoco.mj_kinematics(m, d); q = d.qpos.copy(); mass = float(m.body_subtreemass[1])
    P = d.geom_xpos[idx.feet].copy(); P[:, 2] = 0.0; c = B.com(T, q)
    feet = [(m.geom_bodyid[g] - 1, p) for g, p in zip(idx.feet, P)]
    J = B.contact_jacobian(T, q, feet); g = T.gravity_torque(q); Aw = B.wrench_matrix(P, c)
    w = np.r_[0, 0, mass * G, 0, 0, 0]; S = np.diag([1, 1, 1, 20, 20, 10.0])
    Ai, bi = B.friction_rows(4)
    f_free = B.solve_grf(Aw, w, Ai, bi, S)[0]
    lim = B.TAU_MAX.copy(); lim[2::3] = 5.0
    At, bt = B.torque_rows(J[:, 6:], g[6:], lim)
    f_lim, y, *_ = B.solve_grf(Aw, w, np.vstack([Ai, At]), np.r_[bi, bt], S)
    tau_free, tau_lim = g[6:] - J[:, 6:].T @ f_free, g[6:] - J[:, 6:].T @ f_lim
    out = {}
    out['torque_case'] = dict(knee_limit_Nm=5.0, tau_free_Nm=tau_free, tau_lim_Nm=tau_lim, f_free_N=f_free.reshape(4, 3),
                              f_lim_N=f_lim.reshape(4, 3), wrench_err_free=np.abs(Aw @ f_free - w).max(),
                              wrench_err_lim=np.abs(Aw @ f_lim - w).max(), torque_rows_active=int((y[24:] > 1e-9).sum()))
    out['qp_torque_case_excess_max_Nm'] = float(max((np.abs(tau_lim) - lim).max(), 0.0))
    out['torque_case_free_knee_max_Nm'] = float(np.abs(tau_free[2::3]).max())
    # friction case: lateral demand 0.8 m g, more than the pyramid allows (mu = 0.566)
    w2 = np.r_[0, 0.8 * mass * G, mass * G, 0, 0, 0]
    f2 = B.solve_grf(Aw, w2, Ai, bi, S)[0].reshape(4, 3)
    loaded = f2[:, 2] > 1e-6                              # an unloaded foot (|f| ~ 1e-13 N, rounding) has no meaningful |f_t|/f_z
    ratio = np.abs(f2[loaded, :2]).max(1) / f2[loaded, 2]
    out['friction_case'] = dict(demand_fy_N=w2[1], achieved_fy_N=f2[:, 1].sum(), max_ratio=ratio.max(), mu=B.MU, loaded_feet=int(loaded.sum()))
    out['qp_friction_case_ratio_excess_max'] = float(max(ratio.max() - B.MU, 0.0))
    return out


def frictionloss_bound(m, d, ctl):
    """Largest wrench error that joint friction loss can cause on the standing robot, and the attitude and CoM offsets it gives
    at the controller's stiffness. Static legs with feet fixed: g_j - J_j^T f_act = tau_cmd + tau_fl, so the contact forces
    change by df = -J_j^-T tau_fl, and the net wrench by A_w df. With |tau_fl,k| <= frictionloss_k, each wrench component is
    at most sum_k |(A_w J_j^-T)_ik| frictionloss_k (every joint at its limit, signs chosen for the worst case)."""
    T, idx = ctl.T, sim.index(m); q = d.qpos.copy()
    A, c = B.centroidal_map(T, q); Ic = A[3:, 3:6] @ B.quat_to_R(q[3:7]).T
    P = ground_feet(m, d); feet = [(m.geom_bodyid[g] - 1, p) for g, p in zip(idx.feet, P)]
    Jj = B.contact_jacobian(T, q, feet)[:, 6:]
    w_max = np.abs(B.wrench_matrix(P, c) @ np.linalg.inv(Jj.T)) @ m.dof_frictionloss[6:]
    k_att = np.diag(Ic) * ctl.kr
    return dict(Ic_diag_kgm2=np.diag(Ic), attitude_stiffness_Nm_per_rad=k_att, wrench_max=w_max,
                roll_max_deg=float(np.degrees(w_max[3] / k_att[0])), pitch_max_deg=float(np.degrees(w_max[4] / k_att[1])),
                com_max_mm=1e3 * w_max[:3] / (ctl.mass * ctl.kp))


def intermediate(media, n=300):
    out, logs = {}, {}
    rng = np.random.default_rng(1)
    m, d = sim.load(); T = B.Tree(m); idx = sim.index(m)
    global QSTAND0
    sim.stand(m, d); QSTAND0 = d.qpos.copy()
    e = dict(df=0.0, df_raw=0.0, df_scaled=0.0, cond=0.0, cost=0.0, viol=0.0, kkt=0.0, m04=0.0, compl=0.0, dw=0.0, slsqp_kkt=0.0)
    n_active, n_fric, n_tq, n_m04_fail, its, times = [], 0, 0, 0, [], []
    for k in range(n):
        Aw, w, A, b, S, alpha, *_ = qp_instance(m, d, T, rng, idx)
        H = 2 * (Aw.T @ S @ Aw + alpha * np.eye(12)); gq = -2 * Aw.T @ S @ w
        t0 = time.perf_counter(); f, y, it, start = B.solve_grf(Aw, w, A, b, S, alpha); times.append(time.perf_counter() - t0)
        its.append(it)
        cost = lambda x: 0.5 * x @ H @ x + gq @ x  # noqa: E731
        r0 = minimize(cost, np.zeros(12), jac=lambda x: H @ x + gq, method='SLSQP', options=dict(ftol=1e-14, maxiter=1000),
                      constraints=[dict(type='ineq', fun=lambda x: b - A @ x, jac=lambda x: -A)])
        e['df_raw'] = max(e['df_raw'], np.abs(f - r0.x).max())                # SLSQP on the raw variables (H has cond ~1e4)
        s_ = np.abs(H).max(); e['cond'] = max(e['cond'], np.linalg.cond(H))
        r1 = minimize(lambda x: cost(x) / s_, np.zeros(12), jac=lambda x: (H @ x + gq) / s_, method='SLSQP',   # cost scaled only
                      options=dict(ftol=1e-20, maxiter=2000), constraints=[dict(type='ineq', fun=lambda x: b - A @ x, jac=lambda x: -A)])
        e['df_scaled'] = max(e['df_scaled'], np.abs(f - r1.x).max())
        W = np.linalg.inv(np.linalg.cholesky(H)).T                            # x = W y whitens the Hessian: W^T H W = I
        # reference: SLSQP on y, cost scaled to O(1)
        ry = minimize(lambda y: cost(W @ y) / s_, np.zeros(12), jac=lambda y: W.T @ (H @ (W @ y) + gq) / s_, method='SLSQP',
                      options=dict(ftol=1e-20, maxiter=2000), constraints=[dict(type='ineq', fun=lambda y: b - A @ W @ y, jac=lambda y: -A @ W)])
        r = type('R', (), dict(x=W @ ry.x))
        e['df'] = max(e['df'], np.abs(f - r.x).max())
        e['dw'] = max(e['dw'], np.abs(Aw @ (f - r.x)).max())                  # same net wrench: differ in internal forces only
        act_s = A @ r.x > b - 1e-7                                            # SLSQP's active rows, multipliers by least squares
        ys = np.linalg.lstsq(A[act_s].T, -(H @ r.x + gq), rcond=None)[0] if act_s.any() else np.zeros(0)
        e['slsqp_kkt'] = max(e['slsqp_kkt'], np.abs(H @ r.x + gq + A[act_s].T @ ys).max())
        e['cost'] = max(e['cost'], (cost(f) - cost(r.x)) / abs(cost(r.x)))
        e['viol'] = max(e['viol'], (A @ f - b).max())
        e['kkt'] = max(e['kkt'], np.abs(H @ f + gq + A.T @ y).max())
        e['compl'] = max(e['compl'], np.abs(y * (b - A @ f)).max())
        act = y > 1e-9; n_active.append(int(act.sum())); n_fric += bool(act[:24].any()); n_tq += bool(act[24:].any())
        try:
            x4 = qp_active_set(H, gq, A, b, np.zeros(12), max_iter=300)[0]; e['m04'] = max(e['m04'], np.abs(f - x4).max())
        except (RuntimeError, np.linalg.LinAlgError):
            n_m04_fail += 1
    out.update(qp_vs_slsqp_force_max_N=e['df'], qp_vs_slsqp_raw_force_max_N=e['df_raw'], qp_vs_slsqp_scaled_force_max_N=e['df_scaled'], qp_hessian_cond_max=e['cond'], qp_vs_slsqp_cost_excess_max_rel=max(e['cost'], 0.0),
               qp_constraint_violation_max=max(e['viol'], 0.0), qp_kkt_stationarity_max=e['kkt'],
               qp_complementarity_max=e['compl'], qp_vs_slsqp_wrench_max=e['dw'], slsqp_stationarity_max=e['slsqp_kkt'], qp_vs_m04_force_max_N=e['m04'], qp_m04_failures=n_m04_fail,
               qp_instances=n, qp_with_friction_active=n_fric, qp_with_torque_active=n_tq,
               qp_active_median=float(np.median(n_active)), qp_iterations_median=float(np.median(its)),
               qp_iterations_max=int(max(its)), qp_time_median_ms=1e3 * float(np.median(times)),
               qp_time_p95_ms=1e3 * float(np.percentile(times, 95)), load_average=os.getloadavg()[0])
    logs['qp_active'] = np.array(n_active)

    out.update(limit_cases(m, d, T, idx))

    # standing balance: commanded against measured forces
    sim.stand(m, d, 0.5); ctl = controller(m, 'qp', hold=True)
    cmd, meas, ticks = [], [], []

    def timed(m, d):                              # wall time of one controller call (QP, dynamics, torque map)
        t_ = time.perf_counter(); tau = ctl(m, d); ticks.append(time.perf_counter() - t_)
        return tau
    sim.run(m, d, timed, 2.0, on_step=lambda m, d: (cmd.append(ctl.f.copy()), meas.append(sim.foot_forces(m, d).ravel())) and None)
    cmd, meas = np.array(cmd[-500:]), np.array(meas[-500:])               # last 1 s
    out['stand_cmd_vs_measured_rms_N'] = float(np.sqrt(np.mean((cmd - meas) ** 2)))
    out['stand_internal_lateral_max_N'] = float(np.abs(meas[-1].reshape(4, 3)[:, 1]).max())
    out['stand_ctl_tick_median_ms'] = 1e3 * float(np.median(ticks)); out['stand_ctl_tick_p95_ms'] = 1e3 * float(np.percentile(ticks, 95))
    out['frictionloss_bound'] = frictionloss_bound(m, d, ctl)
    out['stand_qp'] = dict(f_cmd_N=cmd[-1].reshape(4, 3), f_meas_N=meas[-1].reshape(4, 3))

    # CoM and pitch steps
    rec = recorder(m, MEDIA / 'balance_steps.mp4' if media else None, azimuth=150.0)
    d.time = 0.0                                  # Recorder counts frames from t = 0: video time = simulated time
    c0, R0 = ctl.c_d.copy(), ctl.R_d.copy(); t0 = d.time; L = []
    on = lambda m, d: L.append(np.r_[d.time - t0, B.com(ctl.T, d.qpos) - c0, np.degrees(B.rot_log(B.quat_to_R(d.qpos[3:7]) @ R0.T))]) or (rec and rec(m, d))  # noqa: E731
    sim.run(m, d, ctl, 0.5, on_step=on)
    ctl.c_d = c0 + [0, 0.02, 0]; sim.run(m, d, ctl, 1.5, on_step=on)
    out['com_step_final_err_mm'] = float(np.linalg.norm(B.com(ctl.T, d.qpos) - ctl.c_d) * 1e3)
    ctl.c_d = c0; ctl.R_d = B.axis_angle_R([0, 1, 0], np.radians(5)) @ R0; sim.run(m, d, ctl, 1.5, on_step=on)
    e = np.degrees(B.rot_log(ctl.R_d @ B.quat_to_R(d.qpos[3:7]).T))          # world frame: x roll, y pitch, z yaw
    out['attitude_step_final_err_deg'] = float(np.linalg.norm(e)); out['attitude_step_final_err_rpy_deg'] = e
    ctl.R_d = R0; sim.run(m, d, ctl, 1.0, on_step=on)
    if rec is not None:
        rec.close(); rec.still(d, MEDIA / 'balance_steps.png'); rec.__exit__()
    logs['steps'] = np.array(L)
    # the steady CoM offset with friction loss switched off (failure analysis)
    m2, d2 = sim.load(); m2.dof_frictionloss[:] = 0; sim.stand(m2, d2, 0.5); c2 = B.Balance(m2, **GAINS_HOLD); sim.run(m2, d2, c2, 0.3)
    c0, R0 = c2.c_d.copy(), c2.R_d.copy()
    c2.c_d = c0 + [0, 0.02, 0]; sim.run(m2, d2, c2, 1.5)
    out['com_step_final_err_mm_no_frictionloss'] = float(np.linalg.norm(B.com(c2.T, d2.qpos) - c2.c_d) * 1e3)
    c2.c_d = c0; c2.R_d = B.axis_angle_R([0, 1, 0], np.radians(5)) @ R0; sim.run(m2, d2, c2, 1.5)
    e = np.degrees(B.rot_log(c2.R_d @ B.quat_to_R(d2.qpos[3:7]).T))
    out['attitude_step_final_err_deg_no_frictionloss'] = float(np.linalg.norm(e))
    out['attitude_step_final_err_rpy_deg_no_frictionloss'] = e
    return out, logs


# ---- advanced ------------------------------------------------------------------------------------------------------------

def centroidal_checks(n=100):
    rng = np.random.default_rng(2)
    m, d = sim.load(scene=False); T = B.Tree(m)
    pm = pin.buildModelFromMJCF(str(GO2_XML)); pdat = pm.createData()
    e = dict(pin=0.0, mj=0.0, ic=0.0)
    for _ in range(n):
        qpos, qvel = random_state(m, rng)
        v = from_mj_vel(qpos, qvel)
        A, c = B.centroidal_map(T, qpos)
        Ap = pin.computeCentroidalMap(pm, pdat, to_pin_q(qpos))
        e['pin'] = max(e['pin'], np.abs(A - Ap).max())
        pin.ccrba(pm, pdat, to_pin_q(qpos), v)
        e['ic'] = max(e['ic'], np.abs(B.composite_inertia(T, qpos) - pdat.Ig.inertia).max())
        d.qpos[:], d.qvel[:] = qpos, qvel; mujoco.mj_forward(m, d); mujoco.mj_subtreeVel(m, d)
        h = A @ v
        e['mj'] = max(e['mj'], np.abs(h - np.r_[m.body_subtreemass[1] * d.subtree_linvel[1], d.subtree_angmom[1]]).max())
    return dict(ag_vs_pinocchio_max=e['pin'], hg_vs_mujoco_max=e['mj'], ic_vs_pinocchio_max_kgm2=e['ic'], n_states=n)


def external_wrench(m, d, c, push_force):
    """Net external force and moment about c (world) from gravity, the push at the base COM and every floor contact, with the
    contact torques of condim 6. MuJoCo's contact data after mj_step belong to the state before the step."""
    f6 = np.zeros(6); F = np.array([0, 0, -m.body_subtreemass[1] * G]) + push_force
    Mo = np.cross(d.xipos[1] - c, push_force)
    for i in range(d.ncon):
        con = d.contact[i]
        if 0 not in (con.geom1, con.geom2):                          # self-contacts are internal
            continue
        mujoco.mj_contactForce(m, d, i, f6); Rf = con.frame.reshape(3, 3).T
        s = 1.0 if con.geom1 == 0 else -1.0                         # force on the robot geom (geom2 when the floor is geom1)
        f, tq = s * Rf @ f6[:3], s * Rf @ f6[3:]
        F = F + f; Mo = Mo + np.cross(con.pos - c, f) + tq
    return np.r_[F, Mo]


NOFALL = None


class _Fell(Exception):
    pass


def trial(m, d, kind, J, u, log=False, rec=None, t_start=None, stop_on_fall=False):
    """One push: stand, hold PUSH['pre'] s under the controller, push the base COM with impulse J [N s] along u for
    PUSH['dt'] s, observe PUSH['after'] s. Returns dict with 'recovered' and the measured reasons.
    stop_on_fall ends the trial at the first fall contact: the verdict is the same (a fall is never recovered), but the
    end-of-trial fields are left out. test_balance.py uses it; the bisection here does not, so ms_per_tick stays a
    per-step cost over full trials."""
    global NOFALL
    if NOFALL is None:                                              # floor contact with these geoms is not a fall
        NOFALL = {g for g in range(m.ngeom) if mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]).endswith('calf')}
    idx = sim.index(m)
    sim.stand(m, d, settle=0.5); z0 = float(d.qpos[2])
    if t_start is not None:
        d.time = t_start
    ctl = controller(m, kind); T = ctl.T if kind == 'qp' else None
    sim.run(m, d, ctl, PUSH['pre'], on_step=rec)
    P0 = sim.foot_positions(m, d); t0 = d.time
    st = dict(fell=False, tilt=0.0, shin=False, L=[])
    F_push = np.r_[u, 0.0] * J / PUSH['dt']

    def on(m, d):
        for i in range(d.ncon):
            con = d.contact[i]
            other = con.geom2 if con.geom1 == 0 else con.geom1 if con.geom2 == 0 else None
            if other is not None and other not in idx.feet:
                st['shin'] |= other in NOFALL
                st['fell'] |= other not in NOFALL
        if stop_on_fall and st['fell']:
            raise _Fell
        R = sim.base_pose(d)[2]; st['tilt'] = max(st['tilt'], np.degrees(np.arccos(np.clip(R[2, 2], -1, 1))))
        if log:
            c = B.com(T, d.qpos) if T is not None else d.subtree_com[1].copy()
            P = ground_feet(m, d); Fm = sim.foot_forces(m, d)
            st['L'].append(np.r_[d.time - t0, c, B.margin(c, B.hull(P)), (ctl.f if kind == 'qp' else np.zeros(12)), Fm.ravel(),
                                 np.linalg.norm(d.xfrc_applied[idx.base, :3]), (Fm[:, 2] > 1).sum()])
        if rec is not None:
            rec(m, d)
    if rec is not None:
        rec.push = F_push
    d.xfrc_applied[idx.base, :3] = F_push
    try:
        sim.run(m, d, ctl, PUSH['dt'], on_step=on)
        d.xfrc_applied[:] = 0
        if rec is not None:
            rec.push = None
        sim.run(m, d, ctl, PUSH['after'], on_step=on)
    except _Fell:
        d.xfrc_applied[:] = 0
        return dict(J=J, fell=True, shin=st['shin'], tilt_max_deg=st['tilt'], stopped_at_s=float(d.time - t0), recovered=False)
    R = sim.base_pose(d)[2]; v, _ = sim.base_velocity(d)
    slip = float(np.linalg.norm((sim.foot_positions(m, d) - P0)[:, :2], axis=1).max())
    tilt_end = float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1))))
    r = dict(J=J, fell=st['fell'], shin=st['shin'], tilt_max_deg=st['tilt'], tilt_end_deg=tilt_end,
             dz_end_m=float(d.qpos[2] - z0), speed_end=float(np.linalg.norm(v)), slip_m=slip)
    r['recovered'] = bool(not st['fell'] and tilt_end < RECOVERED['tilt_deg'] and abs(r['dz_end_m']) < RECOVERED['dz']
                          and r['speed_end'] < RECOVERED['speed'] and slip < RECOVERED['slip'])
    if log:
        r['log'] = np.array(st['L'])
        if kind == 'qp':
            r['qp_log'] = ctl.log
    return r


def max_impulse(m, d, kind, u):
    lo, hi, n = 0.0, J_HI, 0
    assert not trial(m, d, kind, hi, u)['recovered'], 'bisection bracket too small'
    while hi - lo > J_TOL:
        mid = 0.5 * (lo + hi); n += 1
        if trial(m, d, kind, mid, u)['recovered']:
            lo = mid
        else:
            hi = mid
    return lo, hi, n


def newton_euler(m, d):
    """Lateral push of 10 N s under the balance controller; per step dh_G/dt (forward difference) against the wrench."""
    idx = sim.index(m); T = B.Tree(m)
    sim.stand(m, d, 0.5); ctl = controller(m, 'qp'); sim.run(m, d, ctl, 0.3)
    F_push = np.array([0, 100.0, 0]); rows = []
    prev = dict(q=d.qpos.copy(), h=B.centroidal_map(T, d.qpos)[0] @ from_mj_vel(d.qpos, d.qvel))

    def on(m, d):
        A, _ = B.centroidal_map(T, d.qpos); h = A @ from_mj_vel(d.qpos, d.qvel)
        c_prev = B.com(T, prev['q'])
        W = external_wrench(m, d, c_prev, d.xfrc_applied[idx.base, :3].copy())
        rows.append(np.r_[d.time, (h - prev['h']) / m.opt.timestep, W])
        prev['q'], prev['h'] = d.qpos.copy(), h
    sim.run(m, d, ctl, 0.2, on_step=on)
    d.xfrc_applied[idx.base, :3] = F_push; sim.run(m, d, ctl, 0.1, on_step=on); d.xfrc_applied[:] = 0
    sim.run(m, d, ctl, 0.7, on_step=on)
    R = np.array(rows); hd, W = R[:, 1:7], R[:, 7:13]
    rel = lambda a, b: float(np.sqrt(np.mean(np.sum((a - b) ** 2, 1))) / np.sqrt(np.mean(np.sum(b ** 2, 1))))  # noqa: E731
    Wl = W[:, :3]
    return dict(newton_euler_lin_rel_rms=rel(hd[:, :3], Wl), newton_euler_ang_rel_rms=rel(hd[:, 3:], W[:, 3:]),
                newton_euler_lin_rms_N=float(np.sqrt(np.mean(np.sum((hd[:, :3] - Wl) ** 2, 1)))),
                newton_euler_ang_rms_Nm=float(np.sqrt(np.mean(np.sum((hd[:, 3:] - W[:, 3:]) ** 2, 1))))), R


def advanced(media):
    out, logs = {}, {}
    out.update(centroidal_checks())
    m, d = sim.load()
    ne, logs['ne'] = newton_euler(m, d); out.update(ne)

    sim.stand(m, d); mujoco.mj_forward(m, d); T = B.Tree(m)
    c = B.com(T, d.qpos); P = ground_feet(m, d); V = B.hull(P); mass = float(m.body_subtreemass[1])
    lip = {k: dict(zip(('J0', 'e'), B.capture_impulse(V, c, c[2], mass, u))) | {'J_dt': B.capture_impulse(V, c, c[2], mass, u, PUSH['dt'])[0]}
           for k, u in DIRS.items()}
    out['lip'] = lip; out['lip_omega0'] = float(np.sqrt(G / c[2]))
    scan, best = {}, {}
    for kind in ('qp', 'pd'):
        for name, u in DIRS.items():
            t0 = time.time()
            scan[f'{kind}_{name}'] = [{k: v for k, v in trial(m, d, kind, J, np.array(u)).items()} for J in SCAN]
            lo, hi, n = max_impulse(m, d, kind, np.array(u))
            wall = time.time() - t0; ticks = (len(SCAN) + n + 1) * round(sum(PUSH.values()) / m.opt.timestep)
            best[f'{kind}_{name}'] = dict(J_max=lo, J_fail=hi, trials=n + 1, wall_s=wall, ms_per_tick=1e3 * wall / ticks)
            print(f'  {kind} {name}: J_max {lo:.2f} N s ({time.time() - t0:.0f} s)', flush=True)
    out['push_scan'], out['push_max'] = scan, best
    out['push_qp_over_pd_min'] = float(min(best[f'qp_{k}']['J_max'] / best[f'pd_{k}']['J_max'] for k in DIRS))
    out['push_qp_over_lip_max'] = float(max(best[f'qp_{k}']['J_max'] / lip[k]['J_dt'] for k in DIRS))
    out['push_qp_over_lip'] = {k: best[f'qp_{k}']['J_max'] / lip[k]['J_dt'] for k in DIRS}

    # logged trials for the figures: lateral push just below and above the measured limit, and the forward limit
    Jl = best['qp_lat']['J_max']
    logs['lat_ok'] = trial(m, d, 'qp', 0.9 * Jl, np.array(DIRS['lat']), log=True)
    logs['lat_fail'] = trial(m, d, 'qp', 1.2 * Jl, np.array(DIRS['lat']), log=True)
    logs['fwd_ok'] = trial(m, d, 'qp', 0.9 * best['qp_fwd']['J_max'], np.array(DIRS['fwd']), log=True)
    for k in ('lat_ok', 'lat_fail', 'fwd_ok'):
        L = logs[k]['log']; Fm = L[:, 17:29].reshape(-1, 4, 3); Fc = L[:, 5:17].reshape(-1, 4, 3)
        ld = Fm[:, :, 2] > 5
        ratio = np.where(ld, np.linalg.norm(Fm[:, :, :2], axis=2) / np.maximum(Fm[:, :, 2], 1e-9), 0)
        t = L[:, 0]; xi = L[:, 1:3] + np.gradient(L[:, 1:3], t, axis=0) / out['lip_omega0']   # capture point
        mx = np.array([B.margin(x, V) for x in xi]); k_end = np.searchsorted(t, PUSH['dt'])
        neg = lambda s_: float(t[np.argmax(s_ < 0)]) if (s_ < 0).any() else None  # noqa: E731
        out[f'trial_{k}'] = {kk: v for kk, v in logs[k].items() if kk not in ('log', 'qp_log')} | dict(
            cp_margin_min_m=float(mx.min()), cp_margin_push_end_m=float(mx[k_end]), cp_margin_negative_from_s=neg(mx),
            com_margin_negative_from_s=neg(L[:, 4]),
            margin_min_m=float(L[:, 4].min()), ft_over_fz_max=float(ratio.max()),
            cmd_vs_meas_fz_rms_N=float(np.sqrt(np.mean((Fc[:, :, 2] - Fm[:, :, 2]) ** 2))),
            qp_active_max=int(max(r['active'] for r in logs[k]['qp_log'])))

    if media:                                   # one video: forward, lateral and backward at 0.9 J_max, lateral at 1.2 J_max
        rec = recorder(m, MEDIA / 'push_recovery.mp4', distance=1.6, azimuth=150.0, elevation=-20.0)
        if rec is not None:
            t = 0.0; plan = [('fwd', 0.9), ('lat', 0.9), ('back', 0.9), ('lat', 1.2)]
            for k, (name, s) in enumerate(plan):
                r = trial(m, d, 'qp', s * best[f'qp_{name}']['J_max'], np.array(DIRS[name]), rec=rec, t_start=t)
                t = d.time
                if k == 1:
                    rec.still(d, MEDIA / 'push_recovery.png')
                print(f'  video {name} x{s}: recovered {r["recovered"]}')
            rec.close()
            d.time = 0.0
            rec.__exit__()
    return out, logs


# ---- figures -------------------------------------------------------------------------------------------------------------

def fig_diagram(Fd):
    st = Fd['stand']; P = np.asarray(st['feet_m']); c = np.asarray(st['com_m'])
    fig, (a, b) = plt.subplots(1, 2, figsize=(8.6, 3.9), gridspec_kw=dict(width_ratios=[1.35, 1]))
    V = B.hull(P); Vc = np.vstack([V, V[:1]])
    a.fill(V[:, 0], V[:, 1], color=C['fill'], zorder=0); a.plot(Vc[:, 0], Vc[:, 1], color=C['gt'], lw=1.2, label='support polygon')
    T3 = B.hull(np.delete(P, 1, 0)); T3c = np.vstack([T3, T3[:1]])
    a.plot(T3c[:, 0], T3c[:, 1], color=C['plan'], ls='--', lw=1.0, label='FR lifted: support triangle')
    for k, l in enumerate(LEGS):
        a.plot(*P[k], 'o', color=fs.LEGS[l], ms=7); a.annotate(l, P[k], xytext=(6, 4), textcoords='offset points', fontsize=8)
    a.plot(*c[:2], 'o', color=C['good'], ms=7, label='CoM ground projection')
    s = st['margin_m']; a.annotate('', (c[0], c[1] - s), c[:2], arrowprops=dict(arrowstyle='<->', color=C['good'], lw=1))
    a.text(c[0] + 0.01, c[1] - s / 2, f's = {s * 100:.1f} cm', color=C['good'], fontsize=8)
    tm = Fd['tripod_margin_m']
    a.text(0.0, 0.205, f'FR lifted: s = {tm["FR"] * 100:.1f} cm;  RR lifted: s = {tm["RR"] * 100:.1f} cm (outside, tips)',
           color=C['plan'], fontsize=8, ha='center')
    xi = c[:2] + np.array([0, 0.11])
    a.annotate('', xi, c[:2], arrowprops=dict(arrowstyle='-|>', color=C['est'], lw=1.2))
    a.plot(*xi, 'x', color=C['est'], ms=7); a.text(xi[0] + 0.01, xi[1], r'capture point $\xi = c + \dot c/\omega_0$', color=C['est'], fontsize=8)
    a.set(xlabel='x [m]', ylabel='y [m]', aspect='equal', xlim=(-0.3, 0.3), ylim=(-0.2, 0.23),
          title='Top view: support polygon and static margin s')
    a.legend(fontsize=7, loc='lower center', ncol=2)
    b.set(xlim=(-1.1, 1.1), ylim=(-0.25, 1.25), aspect='equal'); b.axis('off')
    mu, muc = B.MU, B.MU_FOOT
    b.fill([0, -mu, mu], [0, 1, 1], color=C['fill']); b.plot([-mu, 0, mu], [1, 0, 1], color=C['gt'], lw=1.2)
    b.plot([-muc, 0, muc], [1, 0, 1], color=C['gt'], lw=0.8, ls=':')
    b.plot([-1.0, 1.0], [0, 0], color=C['ink'], lw=1.5)
    fs.arrow(b, (0, 0), (0.42, 0.92), None, color=C['est'])
    b.text(0.47, 0.88, '$f_i$', color=C['est']); b.text(-0.95, 1.06, f'pyramid |f_t| <= {mu:.3f} f_z', fontsize=8, color=C['gt'])
    b.text(0.25, 1.17, f'MJCF cone mu = {muc}', fontsize=8, color=C['gt'])
    b.text(-1.05, -0.2, r'QP: min $\|A f - w_d\|_S^2 + \alpha\|f\|^2$' '\n' r's.t. pyramid, $0 \leq f_z \leq f_{max}$, $|g_j - J_j^T f| \leq \tau_{max}$',
           fontsize=8, va='top')
    b.set_title('Side view at a foot: friction pyramid', loc='left')
    fs.save(fig, FIG / 'balance_diagram')


def fig_com_shift(Fd):
    R = Fd['com_shift']; dy = np.array([r['com_dy_m'] for r in R]) * 100
    fz, pr = np.array([r['fz_N'] for r in R]), np.array([r['fz_pred_N'] for r in R])
    fig, (a, b) = plt.subplots(1, 2, figsize=(8.6, 3.4))
    for k, l in enumerate(LEGS):
        a.plot(dy, pr[:, k], color=fs.LEGS[l], lw=1.0); a.plot(dy, fz[:, k], 'o', color=fs.LEGS[l], ms=4, label=f'{l} MuJoCo')
    a.set(xlabel='CoM lateral shift reached [cm]', ylabel='foot normal force [N]', title='Foot loads: MuJoCo (dots), statics (lines)')
    a.legend(fontsize=7, ncol=2)
    tgt = np.array([r['target_margin_m'] for r in R]) * 100; mg = np.array([r['margin_m'] for r in R]) * 100
    b.plot(np.array([r['target_dy_m'] for r in R]) * 100, tgt, 's--', color=C['plan'], ms=4, label='target CoM')
    b.plot(np.array([r['target_dy_m'] for r in R]) * 100, mg, 'o-', color=C['est'], ms=4, label='measured CoM')
    b.axhline(0, color=C['bad'], lw=0.8)
    b.set(xlabel='CoM lateral target [cm]', ylabel='static margin [cm]', title='Margin; target beyond the edge at 16 cm')
    b.legend(fontsize=7)
    fs.save(fig, FIG / 'com_shift')


def fig_grf(Fi, Li):
    fig, axs = plt.subplots(1, 3, figsize=(10.0, 3.3))
    s = Fi['stand_qp']; x = np.arange(4)
    a = axs[0]
    a.bar(x - 0.2, np.asarray(s['f_cmd_N'])[:, 2], 0.4, color=C['plan'], label='QP command')
    a.bar(x + 0.2, np.asarray(s['f_meas_N'])[:, 2], 0.4, color=C['gt'], label='MuJoCo')
    a.set(xticks=x, xticklabels=LEGS, ylabel='normal force [N]', title='Standing: f_z command vs measured'); a.legend(fontsize=7)
    tc = Fi['torque_case']; a = axs[1]
    a.bar(x - 0.2, np.abs(np.asarray(tc['tau_free_Nm'])[2::3]), 0.4, color=C['bad'], label='no torque rows')
    a.bar(x + 0.2, np.abs(np.asarray(tc['tau_lim_Nm'])[2::3]), 0.4, color=C['good'], label='with torque rows')
    a.axhline(tc['knee_limit_Nm'], color=C['ink'], lw=0.8, ls='--'); a.text(-0.4, tc['knee_limit_Nm'] + 0.15, 'knee limit 5 N m', fontsize=7)
    a.set(xticks=x, xticklabels=LEGS, ylabel='|knee torque| [N m]', ylim=(0, 9.5), title='Torque-limited QP (knee limit cut)'); a.legend(fontsize=7, loc='upper right', ncol=2)
    a = axs[2]
    h = np.bincount(Li['qp_active'])
    a.bar(np.arange(len(h)), h, color=C['est'])
    a.set(xlabel='active inequality constraints', ylabel='instances', title=f'{Fi["qp_instances"]} random GRF QPs')
    fs.save(fig, FIG / 'grf_qp')


def fig_steps(Li):
    S = Li['steps']; fig, (a, b) = plt.subplots(1, 2, figsize=(8.6, 3.0))
    a.plot(S[:, 0], S[:, 2] * 1e3, color=C['est'], label='CoM y')
    a.plot([0, 0.5, 0.5, 2.0, 2.0, S[-1, 0]], [0, 0, 20, 20, 0, 0], color=C['plan'], ls='--', label='target')
    a.set(xlabel='time [s]', ylabel='CoM y offset [mm]', title='Balance controller: CoM step 2 cm'); a.legend(fontsize=7)
    b.plot(S[:, 0], S[:, 5], color=C['est'], label='pitch')
    b.plot(S[:, 0], S[:, 4], color=C['est'], ls=':', label='roll')
    b.plot([0, 2.0, 2.0, 3.5, 3.5, S[-1, 0]], [0, 0, 5, 5, 0, 0], color=C['plan'], ls='--', label='target')
    b.set(xlabel='time [s]', ylabel='base roll, pitch [deg]', title='Attitude step 5 deg'); b.legend(fontsize=7)
    fs.save(fig, FIG / 'balance_steps')


def fig_push_support(Fd, La):
    P = np.asarray(Fd['stand']['feet_m']); V = B.hull(P); Vc = np.vstack([V, V[:1]])
    w0 = np.sqrt(G / Fd['stand']['com_m'][2])
    fig, (a, b) = plt.subplots(1, 2, figsize=(9.0, 3.8), gridspec_kw=dict(width_ratios=[1, 1.3]))
    a.fill(V[:, 0], V[:, 1], color=C['fill']); a.plot(Vc[:, 0], Vc[:, 1], color=C['gt'], lw=1.0)
    for k, col, name in (('lat_ok', C['good'], 'lateral, recovered'), ('lat_fail', C['bad'], 'lateral, fell'),
                         ('fwd_ok', C['est'], 'forward, recovered')):
        L = La[k]['log']; n = len(L) if k != 'lat_fail' else np.searchsorted(L[:, 0], 0.6)
        t, c = L[:n, 0], L[:n, 1:3]
        xi = c + np.gradient(c, t, axis=0) / w0                       # capture point from the logged CoM
        a.plot(c[:, 0], c[:, 1], color=col, lw=1.2, label=f'{name}, {La[k]["J"]:.1f} N s')
        a.plot(xi[:, 0], xi[:, 1], color=col, lw=0.8, ls='--')
        b.plot(t, L[:n, 4] * 100, color=col, lw=1.2, label=f'{name}: CoM')
        b.plot(t, [B.margin(x, V) * 100 for x in xi], color=col, lw=0.8, ls='--', label=f'{name}: capture point')
    a.set(xlabel='x [m]', ylabel='y [m]', aspect='equal', title='CoM (solid) and capture point (dashed)', xlim=(-0.25, 0.3),
          ylim=(-0.2, 0.32))
    a.legend(fontsize=6.5, loc='upper left')
    b.axhline(0, color=C['ink'], lw=0.7); b.axvspan(0, PUSH['dt'], color=C['plan'], alpha=0.15, lw=0)
    b.set(xlabel='time after push start [s]', ylabel='margin to the polygon edge [cm]', xlim=(-0.05, 1.5),
          title='Static margin of the CoM vs margin of the capture point')
    b.legend(fontsize=6.5, ncol=2, loc='lower right')
    fs.save(fig, FIG / 'push_support')


def fig_push_grf(La):
    L = La['lat_ok']['log']; t = L[:, 0]; Fc = L[:, 5:17].reshape(-1, 4, 3); Fm = L[:, 17:29].reshape(-1, 4, 3)
    fig, (a, b) = plt.subplots(1, 2, figsize=(9.0, 3.3))
    for k, l in enumerate(LEGS):
        a.plot(t, Fm[:, k, 2], color=fs.LEGS[l], lw=1.0, label=f'{l} MuJoCo'); a.plot(t, Fc[:, k, 2], color=fs.LEGS[l], lw=0.8, ls='--')
    a.axvspan(0, PUSH['dt'], color=C['plan'], alpha=0.15, lw=0)
    a.set(xlabel='time after push start [s]', ylabel='normal force [N]', xlim=(-0.05, 1.0),
          title=f'Lateral push {La["lat_ok"]["J"]:.1f} N s: QP (dashed) vs MuJoCo'); a.legend(fontsize=7, ncol=2)
    ld = Fm[:, :, 2] > 5
    for k, l in enumerate(LEGS):
        r = np.where(ld[:, k], np.linalg.norm(Fm[:, k, :2], axis=1) / np.maximum(Fm[:, k, 2], 1e-9), np.nan)
        b.plot(t, r, color=fs.LEGS[l], lw=1.0, label=l)
    b.axhline(B.MU, color=C['plan'], ls='--', lw=0.8); b.text(0.6, B.MU + 0.02, 'QP pyramid 0.566', fontsize=7, color=C['plan'])
    b.axhline(B.MU_FOOT, color=C['bad'], ls=':', lw=0.8); b.text(0.6, B.MU_FOOT + 0.02, 'MJCF cone 0.8', fontsize=7, color=C['bad'])
    b.set(xlabel='time after push start [s]', ylabel='|f_t| / f_z (MuJoCo, f_z > 5 N)', xlim=(-0.05, 1.0), ylim=(0, 1.0),
          title='Friction use per foot'); b.legend(fontsize=7, ncol=4)
    fs.save(fig, FIG / 'push_grf')


def fig_push_recovery(Fa):
    fig, ax = plt.subplots(figsize=(8.6, 3.4))
    rows = [(f'{kind}_{name}', f'{"balance QP" if kind == "qp" else "joint PD"}, {name}') for name in DIRS for kind in ('qp', 'pd')]
    for k, (key, lab) in enumerate(rows):
        for r in Fa['push_scan'][key]:
            ax.plot(r['J'], k, 'o' if r['recovered'] else 'x', color=C['good'] if r['recovered'] else C['bad'], ms=5)
        jm = Fa['push_max'][key]['J_max']; ax.plot([jm, jm], [k - 0.3, k + 0.3], color=C['ink'], lw=1.5)
        ax.text(jm + 0.4, k + 0.12, f'{jm:.1f}', fontsize=7)
        name = key.split('_')[1]
        if key.startswith('qp'):
            jl = Fa['lip'][name]['J_dt']; ax.plot([jl, jl], [k - 0.4, k + 1.4], color=C['plan'], ls='--', lw=1.0)
            ax.text(jl + 0.3, k + 1.25, f'LIP {jl:.1f}', fontsize=7, color=C['plan'])
    ax.set(yticks=range(len(rows)), yticklabels=[r[1] for r in rows], xlabel='push impulse [N s] (0.1 s push on the base)',
           title='Push recovery: o recovered, x not; bar = bisection limit; dashed = LIP capture bound', xlim=(0, 46))
    ax.title.set_fontsize(9)
    fs.save(fig, FIG / 'push_recovery')


def fig_centroidal(Fa, La):
    R = La['ne']; t = R[:, 0] - R[0, 0]; hd, W = R[:, 1:7], R[:, 7:13]
    fig, (a, b, c) = plt.subplots(1, 3, figsize=(10.0, 3.2), gridspec_kw=dict(width_ratios=[1, 1.2, 1.2]))
    keys = [('ag_vs_pinocchio_max', 'A_G vs\nPinocchio'), ('hg_vs_mujoco_max', 'h_G vs\nMuJoCo'), ('ic_vs_pinocchio_max_kgm2', 'I_c vs\nPinocchio')]
    a.bar(range(3), [max(Fa[k], 1e-17) for k, _ in keys], color=C['est']); a.set_yscale('log')
    a.set(xticks=range(3), xticklabels=[k[1] for k in keys], ylabel='max abs difference', title='Centroidal checks (100 states)')
    a.axhline(1e-9, color=C['ink'], ls='--', lw=0.8)
    b.plot(t, W[:, 1], color=C['gt'], lw=2.2, label='external force, y'); b.plot(t, hd[:, 1], color=C['est'], lw=0.9, label='d(m c_dot_y)/dt')
    b.set(xlabel='time [s]', ylabel='[N]', title='Lateral push 10 N s: linear'); b.legend(fontsize=7)
    c.plot(t, W[:, 3], color=C['gt'], lw=2.2, label='external moment, x'); c.plot(t, hd[:, 3], color=C['est'], lw=0.9, label='dL_x/dt')
    c.set(xlabel='time [s]', ylabel='[N m]', title='angular, about the CoM'); c.legend(fontsize=7)
    fs.save(fig, FIG / 'centroidal')


# ---- main --------------------------------------------------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--no-media', action='store_true')
    ap.add_argument('--json', default=str(HERE / 'results.json')); a = ap.parse_args(); t0 = time.time(); media = not a.no_media
    res = dict(load_average_start=os.getloadavg(), gains=GAINS, gains_hold=GAINS_HOLD, push=PUSH, recovered_if=RECOVERED)
    print('fundamental ...'); res['fundamental'], Lf = fundamental(media)
    print('intermediate ...'); res['intermediate'], Li = intermediate(media)
    print('advanced ...'); res['advanced'], La = advanced(media)
    fig_diagram(res['fundamental']); fig_com_shift(res['fundamental']); fig_grf(res['intermediate'], Li); fig_steps(Li)
    fig_push_support(res['fundamental'], La); fig_push_grf(La); fig_push_recovery(res['advanced']); fig_centroidal(res['advanced'], La)
    flat = {k: v for sec in ('fundamental', 'intermediate', 'advanced') for k, v in res[sec].items()}
    res['checks'] = {k: dict(value=flat[k], op=op, threshold=thr, passed=check(k, flat[k])) for k, (op, thr) in ACCEPT.items()}
    res['passed'] = sum(c['passed'] for c in res['checks'].values()); res['n_checks'] = len(ACCEPT)
    res['media'] = {p.name: p.stat().st_size for p in map(pathlib.Path, GL['written']) if p.exists()}
    res['wall_time_s'] = time.time() - t0; res['load_average_end'] = os.getloadavg()
    pathlib.Path(a.json).write_text(json.dumps(res, indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else float(o)))
    for k, c in res['checks'].items():
        print(f'{"PASS" if c["passed"] else "MISS"}  {k:42s} {c["value"]:.4g} {c["op"]} {c["threshold"]}')
    print(f'{res["passed"]} of {res["n_checks"]} checks pass, {res["wall_time_s"]:.0f} s')


if __name__ == '__main__':
    main()
