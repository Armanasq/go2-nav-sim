#!/usr/bin/env python3
"""Experiment for module 10, all three levels.
  fundamental: zero-order hold against scipy expm, condensing against the step-by-step rollout, the ADMM QP solver against
      module 08's active set and scipy SLSQP on MPC problems recorded in a trot, the equivalent PD gains of the MPC, the
      single-rigid-body model against MuJoCo's momentum (linear exact, angular approximate), standing and a standing push.
  intermediate: the MPC replaces module 09's stance QP: trot in place and at 0.5 m/s, force tracking, solve time; velocity
      staircases and lateral pushes during a 0.5 m/s trot, both controllers on the same commands and pushes; where the
      body height goes at speed and why; the touchdown force spike against the measured contact time and foot speed.
  advanced: horizon length and discretisation against tracking, roll and solve time; trajectory optimisation of a fast
      sideways body shift (sequential convex programming) against the friction and tipping bounds, checked against a
      nonlinear SRB rollout, then executed in MuJoCo against a minimum-jerk reference; the weight-tuning record; a
      whole-body QP below the MPC (module 05's mass matrix) checked against module 05's forward dynamics and MuJoCo's
      mj_inverse, then run against the static torque map at 0.5, 1.0 and 1.5 m/s.
Writes results.json, figures/ (PNG + SVG) and media/ (MP4 + PNG).
usage: python validate.py [--no-media]"""
import os
os.environ.setdefault('OMP_NUM_THREADS', '1')          # one BLAS thread: with the default, p95 solve time was 80 ms at load 56
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import argparse, importlib.util, json, pathlib, pickle, sys, time, types
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
import sim  # noqa: E402  (first: sets MUJOCO_GL before mujoco is imported)
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import mujoco  # noqa: E402
from scipy.linalg import expm  # noqa: E402
from scipy.integrate import solve_ivp  # noqa: E402
from scipy.optimize import minimize  # noqa: E402
from common import G, LEGS, quat_to_R  # noqa: E402
import mpc as M  # noqa: E402
L9, B8 = M.L9, M.B8
_spec = importlib.util.spec_from_file_location('m09_validate', HERE.parent / 'm09_locomotion' / 'validate.py')
V9 = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V9)          # module 09's experiment helpers

C = fs.C
FIG, MEDIA = HERE / 'figures', HERE / 'media'
CTRL_DT, SETTLE = V9.CTRL_DT, V9.SETTLE           # 4 ms control, 0.5 s stand before each trial (as module 09)
LEVEL, WINDOW = V9.LEVEL, V9.WINDOW               # 2.5 s per staircase level, last 1.5 s measured
TRACK_TOL = V9.TRACK_TOL
VX_LEVELS, OTHER_LEVELS = V9.VX_LEVELS, V9.OTHER_LEVELS
PUSH_T, PUSH_DUR, PUSH_V = 1.5, 0.1, 0.5           # s into the trot, s, trot speed (m/s)
PUSH_LEVELS = [10, 18, 26, 30, 34, 38, 42, 46, 50]  # N s, sideways (+y)
PUSH_SHOW = 30.0                                   # N s, the push in the figures and videos
SHIFT_D = 0.06                                     # m, sideways body shift of the trajectory optimisation
SHIFT_T = [0.40, 0.30, 0.25, 0.22, 0.20, 0.18, 0.16, 0.15, 0.14]   # s, move times of the sweep
SHIFT_RUN_T = 0.20                                 # s, the move executed in MuJoCo
Z_BAND = (-0.05, 0.03)                             # m, CoM height band of the optimisation, about the standing height
HORIZONS = [(1, 0.04, 'zoh'), (2, 0.04, 'zoh'), (5, 0.04, 'zoh'), (10, 0.04, 'zoh'), (20, 0.02, 'zoh'), (20, 0.04, 'zoh'),
            (10, 0.04, 'euler')]
ABL_V = 0.6                                        # m/s, speed of the horizon ablation

# Acceptance thresholds. Set after prototypes of each experiment (trot at 0.5 and 1.0 m/s, 0.3 m/s sideways, pushes of 6 to
# 60 N s on both controllers, the body shift at 0.2 and 0.25 s, the move-time sweep) and before this full run. Not moved.
ACCEPT = {
    # fundamental
    'zoh_vs_expm_max': ('<', 1e-12),                  # 3 dt x 10 random lever-arm sets, A_d and B_d entries
    'euler_vs_zoh_Bd_max_dt0.04': ('>', 1e-4),        # the dt^2/2 term Euler drops is not negligible at 40 ms
    'condense_vs_rollout_max': ('<', 1e-10),
    'qp_admm_vs_aset_obj_rel_max': ('<', 1e-6),       # 20 MPC QPs recorded in a 0.5 m/s trot
    'qp_admm_viol_max_N': ('<', 1e-6),
    'qp_scipy_vs_aset_obj_rel_max': ('<', 1e-5),      # SLSQP agrees with the active set
    'gain_fd_vs_closed_rel': ('<', 1e-6),             # finite difference of the solver against -H^-1 G
    # CoM velocity change over 0.1 s from measured foot forces. First set to 1e-6 (I expected Newton to hold exactly); the
    # prototype gave 1.3e-3 m/s and halving the physics step halved it: MuJoCo's semi-implicit step, not the bookkeeping
    # (README, Failure analysis). Changed before the full run to the two checks below.
    'srb_linear_dv_err_max_mps': ('<', 5e-3),
    'srb_linear_err_dt_ratio_dev': ('<', 0.15),       # |err(1 ms) / err(2 ms) - 0.5|: first order in the time step
    'srb_dw_yaw_err_rel': ('<', 0.3),                 # SRB yaw-rate change against MuJoCo in the trot
    'centroidal_dk_err_rel': ('<', 0.05),             # dk = int (p_c - c) x f + contact torques, relative RMS
    'stand_height_err_m': ('<', 0.005),
    'stand_tilt_max_deg': ('<', 0.5),
    'stand_push_return_err_m': ('<', 0.01),           # 8 N s sideways, standing: back on target 2 s later
    # intermediate
    'trot_place_drift_m': ('<', 0.05),                # module 09's thresholds
    'trot_place_height_std_m': ('<', 0.005),
    'trot_place_tilt_std_deg': ('<', 1.0),
    'trot_speed_err_mps': ('<', 0.05),
    'trot_roll_ptp_ratio_mpc_over_m09': ('<', 0.5),   # 0.5 m/s, same process
    'solve_ms_median': ('<', 4.0),                    # one 4 ms control period
    'solve_ms_p95': ('<', 20.0),                      # the MPC period (5 ticks)
    'sweep_vx_max_excess_upto_0.8_mps': ('<=', 0.0),  # module 09's band 0.05 + 0.1 |v|
    'sweep_vy_max_excess_mps': ('<=', 0.0),
    'sweep_wz_max_err_radps': ('<', 0.10),
    'sweep_roll_ptp_ratio_0.6': ('<', 0.5),           # MPC over module 09 at 0.6 m/s
    'push_max_survived_ratio': ('>=', 1.25),          # largest survived sideways impulse, MPC over module 09
    'push_tilt_ratio_18': ('<', 0.5),                 # peak tilt at 18 N s, MPC over module 09
    # advanced
    'horizon_roll_ratio_N10_over_N1': ('<', 0.5),
    'to_unconverged_feasible': ('<=', 0),             # move times >= T_impulse whose SCP did not converge in 15 iterations
    'to_friction_viol_max_N': ('<', 1e-6),
    'to_reached_below_flat_bound': ('>=', 1),         # a move time < T_flat reached within 1 mm (vertical pumping)
    'to_reached_below_impulse_bound': ('<=', 0),      # no move time < T_impulse reached within 1 mm (the bound holds)
    'to_nonlinear_defect_m': ('<', 1e-9),             # CoM path against the nonlinear SRB, same forces, T = 0.2 s
    'to_nonlinear_roll_defect_deg': ('<', 3.0),       # attitude: lever arms frozen per 10 ms knot (first order in dt)
    'shift_settle_ratio_to_over_minjerk': ('<', 0.8), # MuJoCo, MPC tracking: time to stay within 5 mm
    # whole-body control. Added in a second pass, after prototypes of the WBC at 0.5, 1.0 and 1.5 m/s with trunk weights
    # 0, 10, 30, 100 and 1000, and before this full run. The roll row encodes what a WBC must not do (make attitude worse);
    # the prototype already missed it (README, Failure analysis), and it stays in the table.
    'wbc_closure_fd_max': ('<', 1e-9),                # module 05 forward dynamics with the WBC's tau and f returns its a
    'wbc_vs_mj_inverse_max': ('<', 1e-8),             # MuJoCo mj_inverse at (q, v, a) equals S^T tau + J_c^T f (N, N m)
    'wbc_task_acc_err_max': ('<', 1e-9),              # stance feet do not accelerate, swing feet follow the task (m/s^2)
    'wbc_fz_rms_mid_ratio_0.5': ('<', 0.7),           # mid-stance f_z tracking, WBC over the static map, 0.5 m/s
    'wbc_speed_err_1.0_mps': ('<', 0.02),             # the static map runs 0.04 m/s slow at 1.0 m/s
    'wbc_height_err_1.5_m': ('<', 0.01),              # mean base height against the target at 1.5 m/s
    'wbc_pred_ratio_roll_0.5': ('<', 1.0),            # one-step SRB roll prediction RMS over a "no change" predictor
    'wbc_pred_ratio_pitch_0.5': ('<', 1.0),
    'wbc_roll_ptp_ratio_0.5': ('<=', 1.0),            # WBC over the static map, roll peak-to-peak at 0.5 m/s
}


def check(key, val):
    op, thr = ACCEPT[key]
    return bool({'<': val < thr, '<=': val <= thr, '>=': val >= thr, '>': val > thr}[op])


GL = dict(ok=True, written=[], media=True)


class SlowRecorder(V9.GaitRecorder):
    """Module 09's overlay recorder, plus slow motion: frames every 1 / (fps * slow) s of simulated time, played at fps.
    Time counts from the first call (module 09's counts from t = 0, which repeats the first frame after a settle)."""
    slow, t_first = 1.0, None

    def __call__(self, m, d):
        if self.t_first is None:
            self.t_first = d.time
        if not (self.ok and self.mp4) or (d.time - self.t_first) * self.slow + 1e-9 < self.n / self.fps:
            return None
        if self.n >= sim.MAX_SECONDS * self.fps:
            return None
        if self.proc is None:                           # same encoder settings as sim.Recorder
            import subprocess
            self.mp4.parent.mkdir(parents=True, exist_ok=True)
            self.proc = subprocess.Popen(
                ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{self.w}x{self.h}',
                 '-r', str(self.fps), '-i', '-', '-c:v', 'libx264', '-preset', 'medium', '-crf', '23', '-pix_fmt', 'yuv420p',
                 '-movflags', '+faststart', str(self.mp4)], stdin=subprocess.PIPE)
        self.proc.stdin.write(self.render(d).tobytes()); self.n += 1
        return None


def recorder(m, mp4, ctrl, slow=1.0, **kw):
    if not (GL['media'] and GL['ok']):
        return None
    m.mat_reflectance[:] = 0.0
    rec = SlowRecorder(m, mp4, **kw); rec.ctrl = ctrl; rec.slow = slow
    GL['ok'] = rec.ok
    return rec if rec.ok else None


# ---- one trial --------------------------------------------------------------------------------------------------------------

def make(kind, m, **kw):
    cls = {'m09': L9.Locomotion, 'mpc': M.MPCLocomotion, 'wbc': M.WBCLocomotion}[kind]
    return cls(m, L9.gaits()['stand'], **kw)


def trial(kind, gait, cmd, dur, kw=None, push=None, mp4=None, still=None, still_at=None, rec_kw=None, hook=None,
          physics_log=False, slow=1.0, ts=None, torque_push=None):
    """Stand SETTLE s, then run `gait` for dur s with command cmd(t). push = (t, duration, force (3,)) on the base, world
    frame. Logs every control tick; a fall (exception, base below 0.15 m or tilt above 60 degrees) ends nothing but is
    flagged. Returns a dict of arrays (times relative to the gait start)."""
    m, d = sim.load()
    if ts:
        m.opt.timestep = ts
    sim.place_on_ground(m, d)
    c = make(kind, m, **(kw or {}))
    sim.run(m, d, c, SETTLE, CTRL_DT)
    t0 = d.time
    c.gait = V9.shifted(gait, t0)
    base = sim.index(m).base
    rows, phys = [], []

    def ctrl(m, d):
        t = d.time - t0
        c.cmd[:] = cmd(t)
        d.xfrc_applied[base] = 0.0
        if push is not None and push[0] <= t < push[0] + push[1]:
            d.xfrc_applied[base, :3] = push[2]
        if torque_push is not None and torque_push[0] <= t < torque_push[0] + torque_push[1]:
            d.xfrc_applied[base, 3:] = torque_push[2]
        if hook:
            hook(c, t, d)
        tau = c(m, d)
        rows.append(np.concatenate([[t], d.qpos, d.qvel, c.stance, c.f.ravel(), sim.foot_forces(m, d).ravel(), c.cmd,
                                    c.p_d, B8.com(c.T, d.qpos), sim.foot_positions(m, d).ravel()]))
        return tau
    rec = recorder(m, mp4, c, slow, **(rec_kw or {})) if mp4 else None
    taken = []

    def on_step(m, d):
        if physics_log:
            phys.append(physics_row(m, d, t0))
        if rec:
            rec(m, d)
            if still and still_at is not None and not taken and d.time - t0 >= still_at:
                rec.still(d, still); taken.append(1)
    fell, wall = False, time.perf_counter()
    try:
        if rec:
            with V9.render_lock():
                sim.run(m, d, ctrl, dur, CTRL_DT, on_step)
                rec.close()
                if still and not taken:
                    rec.still(d, still)
                rec.__exit__()
            GL['written'].append(str(mp4))
        else:
            sim.run(m, d, ctrl, dur, CTRL_DT, on_step if physics_log else None)
    except (ValueError, np.linalg.LinAlgError, RuntimeError):
        fell = True
    wall = time.perf_counter() - wall
    a = np.array(rows)
    k, out = 0, {}
    for name, n in (('t', 1), ('qpos', 19), ('qvel', 18), ('stance', 4), ('f_cmd', 12), ('f_meas', 12), ('cmd', 3),
                    ('p_d', 3), ('com', 3), ('p_feet', 12)):
        out[name] = a[:, k] if n == 1 else a[:, k:k + n]; k += n
    out['stance'] = out['stance'].astype(bool)
    for key in ('f_cmd', 'f_meas', 'p_feet'):
        out[key] = out[key].reshape(-1, 4, 3)
    R = np.array([quat_to_R(q[3:7]) for q in out['qpos']])
    out['rpy'] = np.degrees(np.c_[np.arctan2(R[:, 2, 1], R[:, 2, 2]), -np.arcsin(np.clip(R[:, 2, 0], -1, 1)),
                                  np.unwrap(np.arctan2(R[:, 1, 0], R[:, 0, 0]))])
    out['tilt'] = np.degrees(np.arccos(np.clip(R[:, 2, 2], -1, 1)))
    yaw = np.radians(out['rpy'][:, 2]); v = out['qvel'][:, :3]
    out['v_h'] = np.c_[np.cos(yaw) * v[:, 0] + np.sin(yaw) * v[:, 1], -np.sin(yaw) * v[:, 0] + np.cos(yaw) * v[:, 1]]
    out['wz'] = np.einsum('kij,kj->ki', R, out['qvel'][:, 3:6])[:, 2]
    out['fell'] = bool(fell or out['qpos'][:, 2].min() < 0.15 or out['tilt'].max() > 60.0)
    out['solve'] = np.array(getattr(c, 'solve_log', [])) if kind != 'm09' else None
    out.update(ctrl=c, wall=wall, height=c.height, mass=c.mass, phys=np.array(phys) if phys else None, m=m, t0=t0)
    return out


def window(r, t1, t2):
    return (r['t'] >= t1) & (r['t'] < t2)


def metrics(r, t1, t2):
    w = window(r, t1, t2)
    return dict(vx=float(r['v_h'][w, 0].mean()), vy=float(r['v_h'][w, 1].mean()), wz=float(r['wz'][w].mean()),
                z_mean=float(r['qpos'][w, 2].mean()), z_std=float(r['qpos'][w, 2].std()),
                z_ptp=float(np.ptp(r['qpos'][w, 2])), roll_ptp=float(np.ptp(r['rpy'][w, 0])),
                pitch_ptp=float(np.ptp(r['rpy'][w, 1])), roll_std=float(r['rpy'][w, 0].std()),
                pitch_std=float(r['rpy'][w, 1].std()))


def solve_stats(r, t1=0.0):
    s = r['solve']; s = s[s[:, 0] - (s[0, 0]) >= 0]
    return dict(n_solves=int(len(s)), solve_ms_median=float(1e3 * np.median(s[:, 2])),
                solve_ms_p95=float(1e3 * np.percentile(s[:, 2], 95)), solve_ms_max=float(1e3 * s[:, 2].max()),
                build_ms_median=float(1e3 * np.median(s[:, 1])), n_vars_median=float(np.median(s[:, 3])),
                iters_median=float(np.median(s[:, 4])), iters_p95=float(np.percentile(s[:, 4], 95)),
                polished_frac=float(s[:, 5].mean()))


def load_avg():
    try:
        return float(os.getloadavg()[0])
    except OSError:
        return float('nan')


# ---- fundamental ------------------------------------------------------------------------------------------------------------

def nominal():
    """Standing pose: mass, locked inertia, CoM, foot contact points (z = 0), the standing state x0."""
    m, d = sim.load()
    c = M.MPCLocomotion(m, L9.gaits()['stand'])
    d0 = mujoco.MjData(m); sim.place_on_ground(m, d0); q0 = d0.qpos.copy()
    com0 = B8.com(c.T, q0)
    feet = np.array([q0[:3] + Lg.fk(q0[7 + 3 * i:10 + 3 * i]) for i, Lg in enumerate(c.legs)]); feet[:, 2] = 0.0
    x0 = np.r_[0, 0, 0, com0, 0, 0, 0, 0, 0, 0, G]
    return dict(m=m, c=c, q0=q0, com0=com0, feet=feet, x0=x0, mass=c.mass, I_b=c.I_b)


def discretisation_checks(nom, rng):
    err, eul = 0.0, {}
    for dt in (0.01, 0.04, 0.1):
        for _ in range(10):
            r = rng.normal(size=(int(rng.integers(1, 5)), 3)) * 0.2
            A, Bc = M.srb_continuous(rng.uniform(-np.pi, np.pi), r, nom['I_b'], nom['mass'])
            Ad, Bd = M.discretise(A, Bc, dt)
            n, k = A.shape[0], Bc.shape[1]
            Mx = np.zeros((n + k, n + k)); Mx[:n, :n] = A; Mx[:n, n:] = Bc
            E = expm(Mx * dt)
            err = max(err, np.abs(E[:n, :n] - Ad).max(), np.abs(E[:n, n:] - Bd).max())
        Ae, Be = M.discretise(A, Bc, dt, 'euler')
        eul[dt] = float(np.abs(Be - Bd).max())
        Mx3 = np.linalg.matrix_power(Mx, 3)
    return dict(zoh_vs_expm_max=float(err), euler_vs_zoh_Bd_max=eul, **{'euler_vs_zoh_Bd_max_dt0.04': eul[0.04]},
                M_cubed_max=float(np.abs(Mx3).max()))


def record_qps(n=20):
    """MPC problems as the controller builds them in a 0.5 m/s trot (one every 5th solve after 1 s)."""
    qps = []

    def hook(c, t, d):
        if t > 1.0 and c.mpc.last is not None and len(qps) < n and len(c.solve_log) % 5 == 0:
            q = c.mpc.last['qp']
            if not qps or qps[-1]['g'] is not q['g']:
                qps.append(q)
    trial('mpc', L9.gaits()['trot'], V9.profile([(3.0, (0.5, 0, 0))]), 3.0, hook=hook)
    return qps[:n]


def solver_checks(qps):
    obj_rel, viol, x_err, sc_rel, t_admm, t_aset, t_sc, iters, pol = [], [], [], [], [], [], [], [], []
    for k, qp in enumerate(qps):
        H, g, A, b = qp['H'], qp['g'], qp['A'], qp['b']
        f = lambda x: 0.5 * x @ H @ x + g @ x
        t = time.perf_counter(); xa, _, info = M.qp_admm(H, g, A, b); t_admm.append(time.perf_counter() - t)
        t = time.perf_counter(); xs = B8.active_set_qp(H, g, A, b, np.zeros(len(g)))[0]; t_aset.append(time.perf_counter() - t)
        obj_rel.append(abs(f(xa) - f(xs)) / abs(f(xs))); viol.append(max(0.0, (A @ xa - b).max()))
        x_err.append(np.abs(xa - xs).max()); iters.append(info['iters']); pol.append(info['polished'])
        if k < 8:                                       # SLSQP is ~100 times slower: 8 problems
            t = time.perf_counter()
            res = minimize(f, np.zeros(len(g)), jac=lambda x: H @ x + g, method='SLSQP', options=dict(ftol=1e-12, maxiter=1000),
                           constraints=[dict(type='ineq', fun=lambda x: b - A @ x, jac=lambda x: -A)])
            t_sc.append(time.perf_counter() - t); sc_rel.append(abs(f(res.x) - f(xs)) / abs(f(xs)))
    return dict(n_qps=len(qps), n_vars=[int(q['H'].shape[0]) for q in qps], n_rows=[int(len(q['b'])) for q in qps],
                qp_admm_vs_aset_obj_rel_max=float(max(obj_rel)), qp_admm_viol_max_N=float(max(viol)),
                qp_admm_vs_aset_x_max_N=float(max(x_err)), qp_scipy_vs_aset_obj_rel_max=float(max(sc_rel)),
                admm_ms_median=1e3 * float(np.median(t_admm)), aset_ms_median=1e3 * float(np.median(t_aset)),
                slsqp_ms_median=1e3 * float(np.median(t_sc)), admm_iters_median=float(np.median(iters)),
                admm_polished_frac=float(np.mean(pol)))


def equivalent_gains(nom, mask_kind='stand'):
    """Unconstrained MPC: U* = -H^-1 g(x0) is linear in x0, so the first force is u_0 = -K (x0 - x_ref) (README). Sum K over
    the feet for the net force and moment; read off stiffness (N/m), damping (N s/m) and the equivalent omega_n, zeta.
    Checked by a finite difference of the solver itself (constraints inactive: the standing state)."""
    c = nom['c']; mpc_ = c.mpc
    N = mpc_.N
    mask = np.ones((N, 4), bool) if mask_kind == 'stand' else np.tile([True, False, False, True], (N, 1))
    feet = np.tile(nom['feet'], (N, 1, 1))
    x0 = nom['x0'].copy()
    Xref = np.tile(x0, (N, 1)); psi = np.zeros(N)
    qp = mpc_.build(x0, Xref, feet, mask, psi)
    Hinv = np.linalg.inv(qp['H'])
    BL = qp['Bqp'].T * np.tile(mpc_.Q, N)
    K = (-Hinv @ (2 * BL @ qp['Aqp']))[:3 * mask[0].sum()]        # d u_0 / d x0
    nf = int(mask[0].sum())
    Kf = sum(K[3 * i:3 * i + 3] for i in range(nf))                # d (net force) / d x0
    # finite difference of the constrained solver (module 08's active set, exact) with the matrices held fixed. A full
    # re-build would also move the step-0 lever arms with the CoM: the MPC is not exactly linear in x0 (1.2% here).
    h = 1e-4; x1 = x0.copy(); x1[4] += h
    sol = lambda x: B8.active_set_qp(qp['H'], 2 * BL @ (qp['Aqp'] @ x - Xref.ravel()), qp['A'], qp['b'],
                                     np.zeros(len(qp['g'])))[0][:3 * nf].reshape(-1, 3).sum(0)
    fd = (sol(x1) - sol(x0)) / h
    F0 = mpc_.solve(x0, Xref, feet, mask, psi)[0]; F1 = mpc_.solve(x1, Xref, feet, mask, psi)[0]
    rebuild = (F1[mask[0]].sum(0) - F0[mask[0]].sum(0)) / h
    m_ = nom['mass']
    out = {}
    for ax, (ip, iv) in zip('xyz', ((3, 9), (4, 10), (5, 11))):
        kp, kd = -Kf[ax_index(ax), ip], -Kf[ax_index(ax), iv]
        wn = np.sqrt(max(kp, 0) / m_)
        out[ax] = dict(kp_N_per_m=float(kp), kd_Ns_per_m=float(kd), wn_radps=float(wn), zeta=float(kd / (2 * m_ * wn)))
    # the controller as built: central differences of +-1 mm in the CoM through MPCProblem.solve (lever arms rebuilt)
    Fnet = lambda x: mpc_.solve(x, Xref, feet, mask, psi)[0][mask[0]].sum(0)
    Kr = np.zeros((3, 3)); hc = 1e-3
    for j in range(3):
        xp, xm = x0.copy(), x0.copy(); xp[3 + j] += hc; xm[3 + j] -= hc
        Kr[:, j] = -(Fnet(xp) - Fnet(xm)) / (2 * hc)
    ev, evec = np.linalg.eigh(0.5 * (Kr[:2, :2] + Kr[:2, :2].T))
    st0 = np.flatnonzero(mask[0]); line = nom['feet'][st0[-1], :2] - nom['feet'][st0[0], :2]
    out['K_rebuilt_N_per_m'] = Kr.tolist()
    out['K_rebuilt_xy_eig_N_per_m'] = ev.tolist(); out['K_rebuilt_xy_eigvec'] = evec.T.tolist()
    out['support_line_dir'] = (line / np.linalg.norm(line)).tolist() if len(st0) == 2 else None
    out['mg_over_h_N_per_m'] = float(nom['mass'] * G / nom['com0'][2])
    out['gain_fd_vs_closed_rel'] = float(np.abs(fd - Kf[:, 4]).max() / np.abs(Kf[:, 4]).max())
    out['gain_rebuild_vs_closed_rel'] = float(np.abs(rebuild - Kf[:, 4]).max() / np.abs(Kf[:, 4]).max())
    out['m09_kp_xy_N_per_m'] = float(m_ * 36.0); out['m09_kd_xy_Ns_per_m'] = float(m_ * 12.0)
    return out


def ax_index(ax):
    return 'xyz'.index(ax)


def physics_row(m, d, t0):
    """After mj_step: the contact forces, points and torques used in that step, then the new CoM, CoM velocity and
    angular momentum about the CoM (MuJoCo's subtree quantities, recomputed by mj_forward at the new state)."""
    feet = list(sim.index(m).feet)
    F, Pc, Tq, f6 = np.zeros((4, 3)), np.zeros((4, 3)), np.zeros((4, 3)), np.zeros(6)
    for i in range(d.ncon):
        con = d.contact[i]
        for gid, sign in ((con.geom2, 1.0), (con.geom1, -1.0)):
            if gid in feet:
                j = feet.index(gid)
                mujoco.mj_contactForce(m, d, i, f6)
                fr = con.frame.reshape(3, 3).T
                F[j] += sign * fr @ f6[:3]; Tq[j] += sign * fr @ f6[3:]; Pc[j] = con.pos
    mujoco.mj_forward(m, d)
    mujoco.mj_subtreeVel(m, d)
    b = sim.index(m).base
    R = quat_to_R(d.qpos[3:7])
    return np.concatenate([[d.time - t0], F.ravel(), Pc.ravel(), Tq.ravel(), d.subtree_com[b], d.subtree_linvel[b],
                           d.subtree_angmom[b], R @ d.qvel[3:6], d.qpos[3:7]])


def srb_model_check(nom, kind='trot', ts=None, dur=2.0):
    """Over 0.1 s windows of a 0.5 m/s MPC trot, predict from MuJoCo's own contact forces (a) the CoM velocity change
    (Newton for the whole robot: exact), (b) the change of the angular momentum about the CoM (exact, with contact points and
    contact torques), (c) the change of the base angular velocity the SRB predicts, I_w^-1 int (p - c) x f (approximate)."""
    if kind == 'trot':
        r = trial('mpc', L9.gaits()['trot'], V9.profile([(dur, (0.5, 0, 0))]), dur, physics_log=True, ts=ts)
    else:                                               # standing, pushed sideways and in yaw: no leg swings
        r = trial('mpc', L9.gaits()['stand'], V9.profile([]), 2.0, physics_log=True, ts=ts,
                  push=(0.6, 0.1, np.array([0, 60.0, 0])), torque_push=(1.2, 0.1, np.array([3.0, 0, 3.0])))
    P = r['phys']; dt = r['m'].opt.timestep; mass = nom['mass']
    t = P[:, 0]; F = P[:, 1:13].reshape(-1, 4, 3); Pc = P[:, 13:25].reshape(-1, 4, 3); Tq = P[:, 25:37].reshape(-1, 4, 3)
    c, v, k, w, qu = P[:, 37:40], P[:, 40:43], P[:, 43:46], P[:, 46:49], P[:, 49:53]
    win = int(round(0.1 / dt)); starts = np.arange(np.searchsorted(t, 0.5), len(t) - win - 1, int(round(0.05 / dt)))
    e_lin, dk_e, dk_m, dw_e, dw_m, dw_e_k = [], [], [], [], [], []
    excl = [] if kind == 'trot' else [(0.6, 0.7), (1.2, 1.3)]       # pushes: not in the prediction, windows skipped
    starts = [s for s in starts if not any(t[s] < b_ + dt and t[s] + 0.1 > a_ - dt for a_, b_ in excl)]
    for s in starts:
        sl = slice(s + 1, s + 1 + win)                      # forces of steps s+1..s+win carry the state from s to s+win
        dv_pred = dt * (F[sl].sum(1) / mass - [0, 0, G]).sum(0)
        e_lin.append(np.abs(dv_pred - (v[s + win] - v[s])).max())
        cc = c[s:s + win]                                   # CoM at the start of each step
        mom = (np.cross(Pc[sl] - cc[:, None], F[sl]) + Tq[sl]).sum(1)
        dk_pred = dt * mom.sum(0); dk_meas = k[s + win] - k[s]
        dk_e.append(dk_pred - dk_meas); dk_m.append(dk_meas)
        R = quat_to_R(qu[s]); Iw = R @ nom['I_b'] @ R.T
        dw_pred = np.linalg.solve(Iw, dk_pred)              # SRB: k = I_w omega
        dw_e.append(dw_pred - (w[s + win] - w[s])); dw_m.append(w[s + win] - w[s])
        dw_e_k.append(np.linalg.solve(Iw, dk_meas) - (w[s + win] - w[s]))
    rms = lambda a: float(np.sqrt(np.mean(np.sum(np.square(a), 1))))
    rms_ax = lambda a: np.sqrt(np.mean(np.square(a), 0))
    dw_e, dw_m = np.array(dw_e), np.array(dw_m)
    k_lock = np.array([quat_to_R(q) @ nom['I_b'] @ quat_to_R(q).T @ wi for q, wi in zip(qu, w)])
    sel = t > 0.5
    return dict(n_windows=int(len(starts)), srb_linear_dv_err_max_mps=float(max(e_lin)),
                centroidal_dk_err_rel=rms(dk_e) / rms(dk_m), centroidal_dk_rms_Nms=rms(dk_m),
                srb_dw_err_rel=rms(dw_e) / rms(dw_m), srb_dw_rms_radps=rms(dw_m),
                srb_dw_err_rel_from_measured_dk=rms(dw_e_k) / rms(dw_m),
                srb_dw_err_rel_axes=(rms_ax(dw_e) / rms_ax(dw_m)).tolist(), srb_dw_rms_axes=rms_ax(dw_m).tolist(),
                k_minus_Iw_rms_Nms=rms(k[sel] - k_lock[sel]), k_rms_Nms=rms(k[sel]),
                k_minus_Iw_rms_axes=rms_ax(k[sel] - k_lock[sel]).tolist(), k_rms_axes=rms_ax(k[sel]).tolist()), r


def stand_trials():
    r = trial('mpc', L9.gaits()['stand'], V9.profile([]), 2.0)
    w = window(r, 0.5, 2.0)
    out = dict(stand_height_err_m=float(abs(r['qpos'][w, 2].mean() - r['height'])), stand_tilt_max_deg=float(r['tilt'][w].max()))
    pushes = {}
    for kind in ('m09', 'mpc'):
        p = trial(kind, L9.gaits()['stand'], V9.profile([]), 3.0, push=(0.5, 0.1, np.array([0, 80.0, 0])))
        y = p['qpos'][:, 1] - p['p_d'][0, 1]
        pushes[kind] = dict(peak_m=float(np.abs(y).max()), final_err_m=float(abs(y[-1])), tilt_max_deg=float(p['tilt'].max()),
                            t=p['t'][::5].tolist(), y=y[::5].tolist())
    out['stand_push'] = pushes
    out['stand_push_return_err_m'] = pushes['mpc']['final_err_m']
    return out


# ---- intermediate -----------------------------------------------------------------------------------------------------------

def trot_place():
    r = trial('mpc', L9.gaits()['trot'], V9.profile([(4.0, (0, 0, 0))]), 4.0)
    w = window(r, 1.0, 4.0); mt = metrics(r, 1.0, 4.0)
    return dict(trot_place_drift_m=float(np.linalg.norm(r['qpos'][-1, :2] - r['qpos'][0, :2])),
                trot_place_height_std_m=mt['z_std'], trot_place_tilt_std_deg=max(mt['roll_std'], mt['pitch_std']))


def trot_compare(media=True):
    """Both controllers, trot at 0.5 m/s for 6 s, measured over 2 to 6 s; the MPC run is the video."""
    out, runs = {}, {}
    snap = {}

    def hook(c, t, d):                              # one MPC plan for the horizon figure, at t = 3.0 s
        if 'F' not in snap and t >= 3.0 and getattr(c, 'mpc', None) is not None and c.mpc.last is not None:
            lst = c.mpc.last
            snap.update(F=lst['F'].copy(), Xpred=lst['Xpred'].copy(), mask=lst['qp']['mask'].copy(), t=t,
                        dt=c.mpc.dt, x0=c.state(d.qpos, d.qvel[:3], quat_to_R(d.qpos[3:7]) @ d.qvel[3:6],
                                                 quat_to_R(d.qpos[3:7]), B8.com(c.T, d.qpos)))
    for kind in ('m09', 'mpc'):
        mp4 = MEDIA / 'mpc_trot.mp4' if (media and kind == 'mpc') else None
        r = trial(kind, L9.gaits()['trot'], V9.profile([(6.0, (PUSH_V, 0, 0))]), 6.0, mp4=mp4,
                  still=MEDIA / 'mpc_trot.png' if mp4 else None, still_at=3.0, hook=hook if kind == 'mpc' else None)
        mt = metrics(r, 2.0, 6.0); fe = V9.force_errors(r, 2.0, 6.0)
        out[kind] = dict(**mt, speed_err_mps=abs(mt['vx'] - PUSH_V), fz_rms_mid=fe['fz_rms_mid'], fz_rms_all=fe['fz_rms_all'],
                         contact_agreement=fe['contact_agreement'], wall_s=r['wall'])
        runs[kind] = r
    out['mpc'].update(solve_stats(runs['mpc']))
    out['trot_speed_err_mps'] = out['mpc']['speed_err_mps']
    out['trot_roll_ptp_ratio_mpc_over_m09'] = out['mpc']['roll_ptp'] / out['m09']['roll_ptp']
    out['solve_ms_median'] = out['mpc']['solve_ms_median']; out['solve_ms_p95'] = out['mpc']['solve_ms_p95']
    return out, runs, snap


def staircase_rows(r, lv):
    rows = []
    for k, c in enumerate(lv):
        t2 = (k + 1) * LEVEL; t1 = t2 - WINDOW
        mt = metrics(r, t1, t2); mt['cmd'] = list(map(float, c)); rows.append(mt)
    return rows


def sweeps():
    """Module 09's forward staircase and its other levels, both controllers, same command profile."""
    out, traces = {}, {}
    lv_x = [np.array([v, 0, 0.0]) for v in VX_LEVELS]; lv_o = [np.array(x, float) for x in OTHER_LEVELS]
    for kind in ('m09', 'mpc'):
        rx = trial(kind, L9.gaits()['trot'], V9.staircase(lv_x, LEVEL), LEVEL * len(lv_x))
        ro = trial(kind, L9.gaits()['trot'], V9.staircase(lv_o, LEVEL), LEVEL * len(lv_o))
        rows = staircase_rows(rx, lv_x) + staircase_rows(ro, lv_o)
        ex_x = [V9.band_excess(r_['cmd'][0], r_['vx']) for r_ in rows if r_['cmd'][1] == 0 and r_['cmd'][2] == 0
                and abs(r_['cmd'][0]) <= 0.8]
        ex_y = [V9.band_excess(r_['cmd'][1], r_['vy']) for r_ in rows if r_['cmd'][1] != 0]
        e_w = [abs(r_['wz'] - r_['cmd'][2]) for r_ in rows if r_['cmd'][2] != 0]
        out[kind] = dict(rows=rows, vx_max_excess_upto_0p8=float(max(ex_x)), vy_max_excess=float(max(ex_y)),
                         wz_max_err=float(max(e_w)), wall_s=rx['wall'] + ro['wall'])
        if kind == 'mpc':
            out[kind].update(solve_stats(rx))
        traces[kind] = dict(t=rx['t'][::5], vx=rx['v_h'][::5, 0], cmd=rx['cmd'][::5, 0])
    rl = {k: [r_ for r_ in out[k]['rows'] if r_['cmd'] == [0.6, 0.0, 0.0]][0]['roll_ptp'] for k in ('m09', 'mpc')}
    out['sweep_vx_max_excess_upto_0.8_mps'] = out['mpc']['vx_max_excess_upto_0p8']
    out['sweep_vy_max_excess_mps'] = out['mpc']['vy_max_excess']
    out['sweep_wz_max_err_radps'] = out['mpc']['wz_max_err']
    out['sweep_roll_ptp_ratio_0.6'] = rl['mpc'] / rl['m09']
    return out, traces


def push_metrics(r, J):
    t = r['t']; after = t >= PUSH_T
    vy = r['v_h'][:, 1]
    n = int(round(0.4 / CTRL_DT))                  # one trot cycle: the step-frequency sway averages out
    vy_avg = np.convolve(vy, np.ones(n) / n, mode='same')
    fast = np.flatnonzero(after & (np.abs(vy_avg) > 0.1) & (t < t[-1] - 0.2))
    return dict(J=J, fell=r['fell'], tilt_max_deg=float(r['tilt'][after].max()), vy_peak_mps=float(np.abs(vy[after]).max()),
                y_dev_max_m=float(np.abs(r['qpos'][after, 1] - r['qpos'][np.searchsorted(t, PUSH_T), 1]).max()),
                recover_s=float(t[fast[-1]] - PUSH_T) if len(fast) and not r['fell'] else float('nan'),
                z_min_m=float(r['qpos'][:, 2].min()))


GAIN_SCAN_LEVELS = [30, 34, 37, 38, 42, 46]            # N s
GAIN_SCAN = {'full gain, no damper': dict(k_scale=1.0, d_st=0.0), 'full gain, damper 90': dict(k_scale=1.0, d_st=90.0),
             'gain x 0.9': dict(k_scale=0.9, d_st=0.0), 'gain x 0.8 (chosen)': dict(k_scale=0.8, d_st=0.0),
             'gain x 0.7': dict(k_scale=0.7, d_st=0.0), 'gain x 0.6': dict(k_scale=0.6, d_st=0.0)}


def push_gain_scan():
    """Why the MPC takes a foothold gain of 0.8 (README, Failure analysis, "The push limit moved with module 09's touchdown
    work"): the push sweep above the module-09 limit for the Raibert gain scale and the stance foot damper (`d_st`, N s/m
    vertical), the roll peak-to-peak of the 0.6 m/s trot with and without the damper, and, at 37 N s, the first touchdowns
    after the push (foot y minus CoM y) with the sideways speed that follows."""
    out = dict(levels=GAIN_SCAN_LEVELS, variants={}, overshoot_37={}, damper_roll_ptp={})
    for name, kw in GAIN_SCAN.items():
        rows = []
        for J in GAIN_SCAN_LEVELS:
            r = trial('mpc', L9.gaits()['trot'], V9.profile([(4.0, (PUSH_V, 0, 0))]), 4.0,
                      kw=dict(k_scale=kw['k_scale'], d_st=(0, 0, kw['d_st'])), push=(PUSH_T, PUSH_DUR, np.array([0, J / PUSH_DUR, 0])))
            pm = push_metrics(r, J); rows.append(dict(J=J, fell=pm['fell'], tilt_max_deg=pm['tilt_max_deg']))
            if J == 37 and name in ('full gain, no damper', 'gain x 0.8 (chosen)'):
                t, st, vy = r['t'], r['stance'], r['v_h'][:, 1]; ev = []
                for i in range(4):
                    for k in np.flatnonzero((~st[:-1, i]) & st[1:, i]):
                        if t[k + 1] >= PUSH_T + 0.25:
                            ev.append((float(t[k + 1]), i, float(r['p_feet'][k + 1, i, 1] - r['com'][k + 1, 1]), float(vy[k + 1])))
                ev.sort()
                after = t >= PUSH_T
                out['overshoot_37'][name] = dict(touchdowns=ev[:5], vy_peak=float(vy[after][np.argmax(np.abs(vy[after]))]),
                                                 roll_peak_deg=float(r['rpy'][after, 0][np.argmax(np.abs(r['rpy'][after, 0]))]),
                                                 t_roll_peak=float(t[after][np.argmax(np.abs(r['rpy'][after, 0]))]), fell=pm['fell'])
        out['variants'][name] = rows
    for d in (0.0, 90.0):
        r = trial('mpc', L9.gaits()['trot'], V9.profile([(6.0, (0.6, 0, 0))]), 6.0, kw=dict(d_st=(0, 0, d)))
        out['damper_roll_ptp'][f'd_st {d:g}'] = metrics(r, 2.0, 6.0)['roll_ptp']
    return out


def pushes(media=True):
    """Sideways push (+y) on the base for 0.1 s, 1.5 s into a 0.5 m/s trot, increasing impulse until two falls in a row."""
    out, traces = {}, {}
    for kind in ('m09', 'mpc'):
        rows, falls = [], 0
        for J in PUSH_LEVELS:
            show = media and J == PUSH_SHOW
            r = trial(kind, L9.gaits()['trot'], V9.profile([(4.0, (PUSH_V, 0, 0))]), 4.0,
                      push=(PUSH_T, PUSH_DUR, np.array([0, J / PUSH_DUR, 0])),
                      mp4=MEDIA / f'push_{kind}.mp4' if show else None, still=MEDIA / f'push_{kind}.png' if show else None,
                      still_at=PUSH_T + 0.35, rec_kw=dict(azimuth=180.0, elevation=-12.0, distance=1.6))
            pm = push_metrics(r, J); rows.append(pm)
            if J in (18, PUSH_SHOW):
                traces[(kind, J)] = dict(t=r['t'][::2], vy=r['v_h'][::2, 1], tilt=r['tilt'][::2], roll=r['rpy'][::2, 0])
            falls = falls + 1 if pm['fell'] else 0
            if falls >= 2:
                break
        surv = [p['J'] for p in rows if not p['fell']]
        first_fall = next((p['J'] for p in rows if p['fell']), None)
        max_ok = max([J for J in surv if first_fall is None or J < first_fall], default=0)
        out[kind] = dict(rows=rows, max_survived_Ns=max_ok, first_fall_Ns=first_fall)
    out['gain_scan'] = push_gain_scan()
    out['push_max_survived_ratio'] = out['mpc']['max_survived_Ns'] / max(out['m09']['max_survived_Ns'], 1e-9)
    t18 = {k: [p for p in out[k]['rows'] if p['J'] == 18][0]['tilt_max_deg'] for k in ('m09', 'mpc')}
    out['push_tilt_ratio_18'] = t18['mpc'] / t18['m09']
    return out, traces


# ---- advanced ---------------------------------------------------------------------------------------------------------------

def horizon_ablation():
    rows = []
    r9 = trial('m09', L9.gaits()['trot'], V9.profile([(4.0, (ABL_V, 0, 0))]), 4.0)
    rows.append(dict(name='module 09', **metrics(r9, 2.0, 4.0)))
    for N, dt, method in HORIZONS:
        r = trial('mpc', L9.gaits()['trot'], V9.profile([(4.0, (ABL_V, 0, 0))]), 4.0,
                  kw=dict(N=N, dt_mpc=dt, method=method))
        rows.append(dict(name=f'N = {N}, dt = {dt * 1e3:.0f} ms, {method}', N=N, dt=dt, method=method, fell=r['fell'],
                         **metrics(r, 2.0, 4.0), **solve_stats(r)))
    g = {(x.get('N'), x.get('dt'), x.get('method')): x for x in rows}
    return dict(rows=rows, horizon_roll_ratio_N10_over_N1=g[(10, 0.04, 'zoh')]['roll_ptp'] / g[(1, 0.04, 'zoh')]['roll_ptp'])


def shift_bounds(nom):
    """Fastest rest-to-rest sideways shift D with the feet fixed (README, Theory). Friction bounds the net sideways force,
    |F_y| <= mu sum f_z, and sum f_z = m (g + a_z). Level body (a_z = 0): |a_y| <= mu g, bang-bang is optimal, T >= 2 sqrt(D /
    (mu g)). Vertical motion allowed: rest to rest the time integral of sum f_z is still m g T, so the sideways impulse budget
    is mu m g T and T >= sqrt(2 D / (mu g)). Both are necessary conditions. Tipping adds |F_y| h <= d sum f_z, d the distance
    from the CoM to the unloading foot line; at the nominal pose d / h = 0.142 / 0.267, but d shrinks on the braking side as
    the CoM moves, so the tipping values are reported as an approximation only."""
    h = nom['com0'][2]; w2 = float(np.abs(nom['feet'][:, 1]).mean())
    mu = B8.MU; k_tip = w2 / h
    return dict(mu=mu, k_tip_nominal=k_tip, h_m=float(h), half_width_m=w2,
                T_flat_s=float(2 * np.sqrt(SHIFT_D / (mu * G))), T_impulse_s=float(np.sqrt(2 * SHIFT_D / (mu * G))),
                T_flat_tip_nominal_s=float(2 * np.sqrt(SHIFT_D / (min(mu, k_tip) * G))),
                k_tip_brake_end=float((w2 - SHIFT_D) / h), a_flat_mps2=float(mu * G),
                minjerk_peak_acc_mps2=float(5.7735 * SHIFT_D / SHIFT_RUN_T ** 2))


def optimise_shift(nom, T):
    x0 = nom['x0']; xg = x0.copy(); xg[4] += SHIFT_D
    z0 = nom['com0'][2]
    return M.optimise_body_motion(nom['mass'], nom['I_b'], nom['feet'], x0, xg, T, 0.2, alpha=1e-5,
                                  z_band=(z0 + Z_BAND[0], z0 + Z_BAND[1]), iters=15, tol=1e-6)


def to_metrics(nom, res, T):
    x0 = nom['x0']; X, F = res['X'], res['F']; k = res['N_move']
    mu = B8.MU
    viol = max(0.0, float(np.max(np.abs(F[..., :2]) - mu * F[..., 2:3])), float(np.max(-F[..., 2])))
    ay = np.diff(X[:, 10]) / res['dt']; az = np.diff(X[:, 11]) / res['dt']
    return dict(T=T, err_mm=float(1e3 * np.abs(X[k, 3:6] - (x0[3:6] + [0, SHIFT_D, 0])).max()), iters=res['iters'],
                steps_um=[h['step_m'] * 1e6 for h in res['history']], friction_viol_N=viol,
                fz_min_N=float(F[..., 2].min()), dz_mm=[float(1e3 * (X[:, 5] - x0[5]).min()), float(1e3 * (X[:, 5] - x0[5]).max())],
                ay_peak_mps2=float(np.abs(ay).max()), az_peak_mps2=float(az.max()), roll_max_deg=float(np.degrees(np.abs(X[:, 0]).max())))


def nonlinear_defect(nom, res):
    """Integrate the full SRB (rotation matrix, gyroscopic term, lever arms from the integrated CoM) with the plan's forces,
    zero-order hold, scipy solve_ivp (rtol 1e-10), and compare with the plan at every knot."""
    X, F, dt = res['X'], res['F'], res['dt']
    feet = nom['feet']
    y = np.r_[X[0, 3:6], X[0, 9:12], np.eye(3).ravel(), X[0, 6:9]]
    dp, dth = [0.0], [np.zeros(3)]
    for k in range(len(F)):
        rhs = M.srb_nonlinear_rhs(nom['mass'], nom['I_b'], feet, lambda t, k=k: F[k])
        y = solve_ivp(rhs, (0, dt), y, rtol=1e-10, atol=1e-12).y[:, -1]
        dp.append(float(np.abs(y[:3] - X[k + 1, 3:6]).max()))
        dth.append(np.abs(M.rpy_of(y[6:15].reshape(3, 3)) - X[k + 1, 0:3]))
    dth = np.degrees(np.max(dth, 0))
    return dict(to_nonlinear_defect_m=float(max(dp)), to_nonlinear_roll_defect_deg=float(dth[0]),
                to_nonlinear_defect_axes_deg=dth.tolist(), dp=dp)


def to_sweep(nom):
    rows, plans = [], {}
    for T in SHIFT_T:
        t = time.perf_counter(); res = optimise_shift(nom, T); w = time.perf_counter() - t
        rows.append(dict(**to_metrics(nom, res, T), wall_s=w)); plans[T] = res
    b = shift_bounds(nom)
    reached = [r_['T'] for r_ in rows if r_['err_mm'] < 1.0]
    for r_ in rows:
        r_['converged'] = bool(r_['steps_um'][-1] < 1.0)                  # last CoM-path change below 1 micrometre
    return dict(rows=rows, bounds=b, to_unconverged_feasible=int(sum(not r_['converged'] for r_ in rows
                                                                     if r_['T'] >= b['T_impulse_s'])),
                to_friction_viol_max_N=max(r_['friction_viol_N'] for r_ in rows),
                to_reached_below_flat_bound=int(sum(T < b['T_flat_s'] for T in reached)),
                to_reached_below_impulse_bound=int(sum(T < b['T_impulse_s'] for T in reached)),
                fastest_reached_s=min(reached)), plans


def minjerk(s):
    s = np.clip(s, 0, 1); return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


def minjerk_d(s):
    s = np.clip(s, 0, 1); return 30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4


def shift_execution(nom, plan, media=True, kinds=('m09', 'mpc_minjerk', 'mpc_to'), dur=2.0):
    """The sideways shift in MuJoCo, standing, all feet down: module 09 (target offset by a minimum-jerk curve; its 5 cm
    position clip removed, or it never arrives), the MPC tracking the minimum-jerk curve, the MPC tracking the optimised plan.
    The move starts 1.0 s after the settle; 2 s are logged."""
    T, x_plan0, t_start = SHIFT_RUN_T, nom['x0'], 1.0
    out, traces = {}, {}

    def ref_to(t, c):
        N, dt = c.mpc.N, c.mpc.dt
        ts = t - c._t0 - t_start + (np.arange(N) + 1) * dt
        X = np.array([np.interp(ts, plan['t'], plan['X'][:, j]) for j in range(13)]).T
        X[:, 3:6] += c._c0 - x_plan0[3:6]; X[:, 2] += c.yaw_d
        return X

    def ref_mj(t, c):
        N, dt = c.mpc.N, c.mpc.dt
        ts = t - c._t0 - t_start + (np.arange(N) + 1) * dt
        X = np.tile(np.r_[0, 0, c.yaw_d, c._c0, 0, 0, 0, 0, 0, 0, G], (N, 1))
        X[:, 4] += SHIFT_D * minjerk(ts / T); X[:, 10] = SHIFT_D * minjerk_d(ts / T) / T * ((ts > 0) & (ts < T))
        return X
    for kind in kinds:
        def hook(c, t, d, kind=kind):
            if not hasattr(c, '_t0'):
                c._t0 = d.time - t; c._c0 = B8.com(c.T, d.qpos)     # ref_fn gets MuJoCo's absolute time
                if kind != 'm09':
                    c.ref_fn = ref_to if kind == 'mpc_to' else ref_mj
            if kind == 'm09':
                c.xy_offset[:] = [0, SHIFT_D * minjerk((t - t_start) / T)]
        mp4 = MEDIA / f'shift_{kind}.mp4' if (media and kind != 'm09') else None
        r = trial('m09' if kind == 'm09' else 'mpc', L9.gaits()['stand'], V9.profile([]), dur,
                  kw=dict(e_max=1e9) if kind == 'm09' else None, hook=hook, mp4=mp4, slow=5.0,
                  still=MEDIA / f'shift_{kind}.png' if mp4 else None, still_at=t_start + T,
                  rec_kw=dict(azimuth=180.0, elevation=-10.0, distance=1.2))
        t = r['t'] - t_start
        y = r['com'][:, 1] - r['com'][np.searchsorted(t, 0.0), 1]
        z = r['com'][:, 2] - r['com'][np.searchsorted(t, 0.0), 2]
        bad = np.flatnonzero((np.abs(y - SHIFT_D) >= 0.005) & (t > 0))
        settle = float(t[bad[-1] + 1]) if len(bad) and bad[-1] + 1 < len(t) else float('nan')
        mv = (t > 0) & (t < T + 0.3)
        slip = float(np.abs(r['p_feet'][:, :, :2] - r['p_feet'][np.searchsorted(t, 0.0), :, :2]).max())
        out[kind] = dict(y_at_T_mm=float(1e3 * y[np.searchsorted(t, T)]), y_final_mm=float(1e3 * y[-1]),
                         settle_5mm_s=settle, roll_max_deg=float(np.abs(r['rpy'][mv, 0]).max()),
                         fz_min_N=float(r['f_meas'][mv, :, 2].min()), foot_centre_move_mm=1e3 * slip,
                         dz_max_mm=float(1e3 * z[mv].max()), dz_min_mm=float(1e3 * z[mv].min()))
        traces[kind] = dict(t=t, y=y, z=z, fz=r['f_meas'][:, :, 2])
    if 'mpc_to' in out and 'mpc_minjerk' in out:
        out['shift_settle_ratio_to_over_minjerk'] = out['mpc_to']['settle_5mm_s'] / out['mpc_minjerk']['settle_5mm_s']
    return out, traces


def tuning_record():
    Q0 = M.FIRST_Q

    def Qv(**k):
        Q = Q0.copy()
        for key, val in k.items():
            Q[dict(yaw=[2], xy=[3, 4], om=[6, 7, 8], v=[9, 10, 11])[key]] *= val
        return Q
    variants = {'first guess': Q0, 'position x 3': Qv(xy=3), 'velocity x 5': Qv(v=5), 'chosen (position x 3, yaw x 4, omega x 10)': M.DEFAULT_Q}
    rows = []
    for name, Q in variants.items():
        row = dict(name=name)
        for cm in [(0, 0.3, 0), (1.0, 0, 0)]:
            r = trial('mpc', L9.gaits()['trot'], V9.profile([(4.0, cm)]), 4.0, kw=dict(Q=Q))
            mt = metrics(r, 2.5, 4.0)
            row[str(cm)] = dict(vx=mt['vx'], vy=mt['vy'], wz=mt['wz'], roll_ptp=mt['roll_ptp'])
        rows.append(row)
    return rows


# ---- touchdown, body height, yaw transient ---------------------------------------------------------------------------------

def touchdown_stats(r, leg=1, t1=2.0, t2=6.0):
    """Per scheduled touchdown of `leg` (FR) in [t1, t2): first control tick with MuJoCo f_z > 1 N, relative to the
    schedule; the foot centre's vertical speed just before (central difference of the logged positions, 4 ms); the
    force peak, its time and the force commanded then. Ticks are 4 ms, so times are quantised to 4 ms."""
    t, st, fz = r['t'], r['stance'][:, leg], r['f_meas'][:, leg, 2]
    z = r['p_feet'][:, leg, 2]; vz = np.gradient(z, t)
    rows = []
    for k in np.flatnonzero(st[1:] & ~st[:-1]) + 1:
        if not (t1 <= t[k] < t2):
            continue
        lo = k - 15
        j = lo + int(np.flatnonzero(fz[lo:k + 10] > 1.0)[0])
        pk = j + int(np.argmax(fz[j:j + 10]))
        rows.append(dict(contact_minus_sched_ms=1e3 * (t[j] - t[k]), vz_contact_mps=float(vz[j - 1]), z_contact_m=float(z[j]),
                         peak_N=float(fz[pk]), peak_minus_sched_ms=1e3 * (t[pk] - t[k]), f_cmd_at_peak_N=float(r['f_cmd'][pk, leg, 2])))
    keys = rows[0].keys()
    return dict(n=len(rows), **{k_: float(np.mean([x[k_] for x in rows])) for k_ in keys},
                **{k_ + '_range': [float(min(x[k_] for x in rows)), float(max(x[k_] for x in rows))] for k_ in keys})


def swing_ref_speed(r, leg=1, t1=2.0):
    """Vertical speed of module 09's Bezier reference at the swing progress where the foot touched (README)."""
    td = touchdown_stats(r, leg, t1)
    s = 1 + td['contact_minus_sched_ms'] / 1e3 / (0.5 * L9.gaits()['trot'].period)
    p0, pf = np.array([0, 0, 0.009]), np.array([0.1, 0, r['ctrl'].z_td])
    return dict(s_contact=float(s), vz_ref_mps=float(L9.swing_ref(p0, pf, r['ctrl'].h_sw, s, 0.2)[1][2]))


def touchdown_study(runs):
    """FR touchdowns in the 0.5 m/s trot of both controllers, and the MPC with the touchdown aimed at the resting height."""
    out = {k: dict(**touchdown_stats(runs[k]), **swing_ref_speed(runs[k])) for k in ('m09', 'mpc')}
    r = trial('mpc', L9.gaits()['trot'], V9.profile([(6.0, (PUSH_V, 0, 0))]), 6.0, kw=dict(z_td=0.009))
    fe = V9.force_errors(r, 2.0, 6.0); mt = metrics(r, 2.0, 6.0)
    out['mpc_ztd_0.009'] = dict(**touchdown_stats(r), **swing_ref_speed(r), fz_rms_mid=fe['fz_rms_mid'],
                                fz_rms_all=fe['fz_rms_all'], roll_ptp=mt['roll_ptp'])
    return out


def record_problems(kind, cmd, dur, t1, kw=None, physics_log=False):
    """Every MPC problem solved after t1 in one run, with its step-0 forces (for re-solves)."""
    log = []

    def hook(c, t, d):
        lst = c.mpc.last
        if lst is not None and t > t1 and (not log or log[-1][0] is not lst):
            log.append((lst, lst['F'][0].copy()))
    r = trial(kind, L9.gaits()['trot'], V9.profile([(dur, cmd)]), dur, kw=kw, hook=hook, physics_log=physics_log)
    return r, [(lst['inputs'], F0) for lst, F0 in log]


def fz_attribution(c, probs):
    """Re-solve recorded problems with one group of state errors set to zero; the change of the planned net f_z of step 0
    is that group's contribution (README, Failure analysis). Errors are against the reference at the solve time,
    2 Xref[0] - Xref[1] (Xref[0] is one step ahead). 'all' zeroes every group at once: the single-group numbers do not add
    up to it, because the step-0 lever arms are built from x0 and the constraints can bind. y_by_diagonal splits the
    sideways contribution by which diagonal is in stance (FR-RL or FL-RR) at step 0."""
    groups = dict(attitude=[0, 1, 2], x=[3], y=[4], z=[5], omega=[6, 7, 8], v_xy=[9, 10], v_z=[11], all=list(range(12)))
    out = dict(mean_error={}, contribution_N={})
    base = [F0[inp[3][0]][:, 2].sum() for inp, F0 in probs]
    names = ['roll', 'pitch', 'yaw', 'x', 'y', 'z', 'wx', 'wy', 'wz', 'vx', 'vy', 'vz']
    E = np.array([inp[0][:12] - (2 * inp[1][0] - inp[1][1])[:12] for inp, _ in probs])
    out['mean_error'] = {n: float(e) for n, e in zip(names, E.mean(0))}
    out['std_error'] = {n: float(e) for n, e in zip(names, E.std(0))}
    sub = probs[::3]
    fr = np.array([mask[0][1] for (_, _, _, mask, _, _), _ in sub])
    for gname, idx in groups.items():
        dl, hz = [], []
        for (x0, Xref, feet, mask, psi, tq), F0 in sub:
            x1 = x0.copy(); x1[idx] = (2 * Xref[0] - Xref[1])[idx]
            F = c.mpc.solve(x1, Xref, feet, mask, psi, tq)
            dl.append(F0[mask[0]][:, 2].sum() - F[0][mask[0]][:, 2].sum()); hz.append(F[:, :, 2].sum(1).mean())
        out['contribution_N'][gname] = float(np.mean(dl))
        if gname == 'all':
            out['zero_error_horizon_mean_fz_N'] = float(np.mean(hz))
        if gname == 'y':
            ey = E[::3, 4]; dl = np.array(dl)
            out['y_by_diagonal'] = {k: dict(mean_error_mm=float(1e3 * ey[s].mean()), contribution_N=float(dl[s].mean()))
                                    for k, s in (('FR-RL', fr), ('FL-RR', ~fr))}
    out['planned_sum_fz_N'] = float(np.mean(base)); out['mg_N'] = float(c.mass * G)
    out['planned_sum_fz_sub_N'] = float(np.mean([F0[inp[3][0]][:, 2].sum() for inp, F0 in sub]))
    out['zero_error_step0_fz_N'] = out['planned_sum_fz_sub_N'] - out['contribution_N']['all']
    out['planned_horizon_mean_fz_sub_N'] = float(np.mean([c.mpc.solve(*inp)[:, :, 2].sum(1).mean() for inp, _ in sub]))
    return out


def ground_force(r, t1, t2):
    """Net vertical ground force from the physics log (every 2 ms step), against momentum. The control-tick log samples
    only the step that ends on a tick, the second of the two steps under each held torque; 'tick' reproduces that
    sampling. 'cycles' averages every step over the whole gait cycles that end at t2, where the momentum balance gives
    m g up to the change of v_z."""
    P = r['phys']; t = P[:, 0]; fz = P[:, 1:13].reshape(-1, 4, 3)[:, :, 2].sum(1); vz = P[:, 42]   # subtree_linvel z
    tick = np.abs(t / CTRL_DT - np.round(t / CTRL_DT)) < 1e-6
    per = r['ctrl'].gait.period
    t1c = t2 - np.floor((t2 - t1) / per + 1e-9) * per
    out = {}
    for name, a in (('window', t1), ('cycles', t1c)):
        w = (t > a + 1e-9) & (t <= t2 + 1e-9); k = np.flatnonzero(w)
        out[name] = dict(t1=float(a), t2=float(t2), all_steps_N=float(fz[w].mean()), tick_steps_N=float(fz[w & tick].mean()),
                         other_steps_N=float(fz[w & ~tick].mean()),
                         momentum_N=float(r['mass'] * (G + (vz[k[-1]] - vz[k[0] - 1]) / (t2 - a))))
    return out


def height_study():
    """Mean base height in 3 s trots (last 1.5 s): the MPC at 1.0 m/s with one change at a time, the height weight x 10 at
    1.0, 1.5 m/s and 0.3 m/s sideways, and the attribution of the planned vertical force to the state errors."""
    Qz = M.DEFAULT_Q.copy(); Qz[5] *= 10
    cases = [('MPC, 0.5 m/s', (0.5, 0, 0), None), ('MPC, 1.0 m/s', (1.0, 0, 0), None), ('torque rows off, 1.0 m/s', (1.0, 0, 0), dict(torque_rows=False)),
             ('pyramid mu 1.5, 1.0 m/s', (1.0, 0, 0), dict(mu=1.5)), ('f_z cap 400 N, 1.0 m/s', (1.0, 0, 0), dict(fz_max=400.0)),
             ('Q_z x 10, 1.0 m/s', (1.0, 0, 0), dict(Q=Qz)), ('MPC, 1.5 m/s', (1.5, 0, 0), None),
             ('Q_z x 10, 1.5 m/s', (1.5, 0, 0), dict(Q=Qz)), ('MPC, 0.3 m/s sideways', (0, 0.3, 0), None),
             ('Q_z x 10, 0.3 m/s sideways', (0, 0.3, 0), dict(Q=Qz))]
    rows, attr = [], {}
    for name, cmd, kw in cases:
        # physics_log: the measured ground force from every physics step (ground_force). Its mj_forward between steps
        # changes no state; it does change what the control-tick f_meas log reads, so that log is not used here.
        r, probs = record_problems('mpc', cmd, 3.0, 1.5, kw, physics_log=True)
        w = window(r, 1.5, 3.0); mt = metrics(r, 1.5, 3.0)
        rows.append(dict(name=name, cmd=list(cmd), z_mean=mt['z_mean'], z_target=r['height'], vx=mt['vx'], vy=mt['vy'],
                         fz_cmd_sum_N=float(r['f_cmd'][w, :, 2].sum(1).mean()), fz_meas=ground_force(r, 1.5, 3.0)))
        if kw is None and cmd[1] == 0 and cmd[0] in (0.5, 1.0):
            attr[f'{cmd[0]:.1f}'] = fz_attribution(r['ctrl'], probs)
    return dict(rows=rows, attribution=attr)


def yaw_isolated():
    """The -0.5 rad/s level of the staircase follows +1.5 rad/s. Both directions from a standstill, and the reversal."""
    out = {}
    for kind in ('m09', 'mpc'):
        o = {}
        for name, segs, t1, t2 in (('-0.5 alone', [(2.5, (0, 0, -0.5))], 1.0, 2.5), ('+0.5 alone', [(2.5, (0, 0, 0.5))], 1.0, 2.5),
                                   ('-0.5 after +1.5', [(2.5, (0, 0, 1.5)), (2.5, (0, 0, -0.5))], 3.5, 5.0)):
            r = trial(kind, L9.gaits()['trot'], V9.profile(segs), sum(x[0] for x in segs))
            o[name] = float(r['wz'][window(r, t1, t2)].mean())
            if name == '-0.5 after +1.5':
                o['wz_trace_after_switch'] = {f'{tt:.1f}': float(r['wz'][(r['t'] > tt - 0.04) & (r['t'] < tt + 0.04)].mean())
                                              for tt in (2.6, 3.0, 3.5, 4.0, 4.5, 4.9)}
        out[kind] = o
    return out


# ---- whole-body control ---------------------------------------------------------------------------------------------------

WBC_SPEEDS = (0.5, 1.0, 1.5)


def wbc_closure(states, T):
    """Independent checks of recorded WBC solutions: module 05's forward dynamics (Cholesky of the CRBA matrix) with the
    WBC's torques and contact forces must return the WBC's accelerations; the feet must do what the tasks say; MuJoCo's
    mj_inverse (rigid-body terms only, no floor) at (q, v, a) must equal S^T tau + J_c^T f."""
    from dynamics import to_mj_acc, to_mj_force
    from common import GO2_XML
    mm = mujoco.MjModel.from_xml_path(str(GO2_XML))
    mm.dof_damping[:] = 0; mm.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    dd = mujoco.MjData(mm)
    e = dict(fd=0.0, task=0.0, mj=0.0, wdot=0.0, df=[])
    for q, v, P, stance, a_feet, f_ref, wdot, tau, f, a in states:
        M_ = T.crba(q); h = T.bias(q, v)
        st = np.flatnonzero(stance)
        Js = [T.point_jacobian(q, b_, P[i]) for i, b_ in enumerate(states_calf(T))]
        Jc = np.vstack([Js[i] for i in st])
        gen = np.r_[np.zeros(6), tau] + Jc.T @ f[st].ravel()
        e['fd'] = max(e['fd'], float(np.abs(T.fd(q, v, gen) - a).max()))
        for i in range(4):
            acc = Js[i] @ a + T.point_bias_acceleration(q, v, states_calf(T)[i], P[i])
            e['task'] = max(e['task'], float(np.abs(acc - (0 if stance[i] else a_feet[i])).max()))
        R = quat_to_R(q[3:7]); qvel = v.copy(); qvel[:3] = R @ v[:3]
        dd.qpos[:], dd.qvel[:], dd.qacc[:] = q, qvel, to_mj_acc(q, v, a); mujoco.mj_inverse(mm, dd)
        e['mj'] = max(e['mj'], float(np.abs(to_mj_force(q, gen) - dd.qfrc_inverse).max()))
        e['wdot'] = max(e['wdot'], float(np.abs(a[3:6] - wdot).max()))
        e['df'].append(float(np.abs(f - f_ref * stance[:, None]).max()))
    return dict(n_states=len(states), wbc_closure_fd_max=e['fd'], wbc_task_acc_err_max=e['task'],
                wbc_vs_mj_inverse_max=e['mj'], trunk_wdot_residual_max_radps2=e['wdot'],
                force_change_median_N=float(np.median(e['df'])), force_change_p95_N=float(np.percentile(e['df'], 95)))


def states_calf(T):
    m = T.m
    return [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f'{leg}_calf') - 1 for leg in LEGS]


def wbc_unit_response():
    """Worked example of README, Theory: trunk acceleration per newton of vertical force at FL, standing pose, zero velocity,
    every foot held to zero acceleration by its task, from the WBC's own G matrix; against the SRB's I_b^-1 (r x e_z), 1/m."""
    c, q = NOM['c'], NOM['q0']
    P = np.array([q[:3] + Lg.fk(q[7 + 3 * i:10 + 3 * i]) for i, Lg in enumerate(c.legs)])
    acc = []
    for fz in (0.0, 1.0):
        fr = np.zeros((4, 3)); fr[0, 2] = fz
        acc.append(M.wbc_solve(c.T, q, np.zeros(c.T.nv), P, states_calf(c.T), np.array([1, 0, 0, 1], bool), np.zeros((4, 3)),
                               fr, np.zeros(3), w_w=0.0)[2])
    da = acc[1] - acc[0]; r = NOM['feet'][0] - NOM['com0']
    srb = np.linalg.solve(NOM['I_b'], np.cross(r, [0, 0, 1.0]))
    return dict(wbc_wdot_per_N=da[3:6].tolist(), wbc_vdot_per_N=da[:3].tolist(), srb_wdot_per_N=srb.tolist(),
                srb_vdot_z_per_N=1.0 / NOM['mass'], roll_inertia_effective_kgm2=float(r[1] / da[3]))


def prediction_errors(r, log, t1):
    """One-step attitude prediction of the SRB plan against what happened 40 ms later, against "no change"."""
    ts = np.array([x[0] for x in log]); sel = ts > t1
    pred = np.array([x[1][:2] for x in log])[sel]; now = np.array([x[2][:2] for x in log])[sel]
    meas = np.radians(np.c_[np.interp(ts[sel] + 0.04, r['t'], r['rpy'][:, 0]), np.interp(ts[sel] + 0.04, r['t'], r['rpy'][:, 1])])
    e_p = np.sqrt(np.mean((pred - meas) ** 2, 0)); e_h = np.sqrt(np.mean((now - meas) ** 2, 0))
    return dict(pred_rms_deg=np.degrees(e_p).tolist(), hold_rms_deg=np.degrees(e_h).tolist(), ratio=(e_p / e_h).tolist(),
                planned_roll_ptp_deg=float(np.degrees(np.ptp(pred[:, 0]))))


def wbc_study(media=True):
    """Static map against the WBC on 4 s trots at 0.5, 1.0 and 1.5 m/s (last 2 s), the WBC without its trunk task at 0.5
    and 1.5 m/s, closure checks on 30 WBC states and the one-step prediction errors at 0.5 m/s."""
    out, runs, states = dict(rows=[]), {}, []
    for v in WBC_SPEEDS:
        for kind, kw, name in (('mpc', None, 'static map'), ('wbc', None, 'WBC'), ('wbc', dict(w_w=0.0), 'WBC, no trunk task'),
                               ('wbc', dict(kp_att=(0.0, 0.0), kd_att=(0.0, 0.0)), 'WBC, no roll loop')):
            if name in ('WBC, no trunk task', 'WBC, no roll loop') and v == 1.0:
                continue
            log = []

            def hook(c, t, d, log=log):
                lst = c.mpc.last
                if lst is not None and (not log or log[-1][3] is not lst):
                    log.append((c.t_plan - d.time + t, lst['Xpred'][0].copy(), lst['inputs'][0].copy(), lst))
                if getattr(c, 'wbc_last', None) is not None and t > 1.0 and len(states) < 30 and name == 'WBC' and v == 0.5 \
                        and int(round(t / CTRL_DT)) % 9 == 0:
                    states.append(c.wbc_last)
            show = media and name == 'WBC' and v == 1.5
            r = trial(kind, L9.gaits()['trot'], V9.profile([(4.0, (v, 0, 0))]), 4.0, kw=kw, hook=hook,
                      mp4=MEDIA / 'wbc_trot_1p5.mp4' if show else None, still=MEDIA / 'wbc_trot_1p5.png' if show else None,
                      still_at=3.0)
            mt = metrics(r, 2.0, 4.0); fe = V9.force_errors(r, 2.0, 4.0)
            row = dict(name=name, v=v, fell=r['fell'], **mt, height_target=r['height'], fz_rms_mid=fe['fz_rms_mid'],
                       fz_rms_all=fe['fz_rms_all'], wall_s=r['wall'], **prediction_errors(r, log, 2.0))
            out['rows'].append(row); runs[(name, v)] = r
    out['roll_loop_sweep'] = []           # roll gain at 0.5 m/s, kd = 2 sqrt(kp) (critical damping), kp = 0 is "no roll loop"
    for kp in (400.0, 1000.0, 6000.0):
        r = trial('wbc', L9.gaits()['trot'], V9.profile([(4.0, (0.5, 0, 0))]), 4.0,
                  kw=dict(kp_att=(kp, 0.0), kd_att=(2 * np.sqrt(kp), 0.0)))
        mt = metrics(r, 2.0, 4.0)
        out['roll_loop_sweep'].append(dict(kp=kp, kd=float(2 * np.sqrt(kp)), roll_ptp=mt['roll_ptp'], pitch_ptp=mt['pitch_ptp'],
                                           vx=mt['vx'], z_mean=mt['z_mean'], fell=r['fell']))
    out['closure'] = wbc_closure(states, runs[('WBC', 0.5)]['ctrl'].T)
    out['unit_response'] = wbc_unit_response()
    g = {(x['name'], x['v']): x for x in out['rows']}
    out['wbc_fz_rms_mid_ratio_0.5'] = g[('WBC', 0.5)]['fz_rms_mid'] / g[('static map', 0.5)]['fz_rms_mid']
    out['wbc_speed_err_1.0_mps'] = abs(g[('WBC', 1.0)]['vx'] - 1.0)
    out['wbc_height_err_1.5_m'] = abs(g[('WBC', 1.5)]['z_mean'] - g[('WBC', 1.5)]['height_target'])
    out['wbc_pred_ratio_roll_0.5'], out['wbc_pred_ratio_pitch_0.5'] = g[('WBC', 0.5)]['ratio']
    out['wbc_roll_ptp_ratio_0.5'] = g[('WBC', 0.5)]['roll_ptp'] / g[('static map', 0.5)]['roll_ptp']
    traces = {k: dict(t=runs[k]['t'], f_meas=runs[k]['f_meas'][:, 1, 2], f_cmd=runs[k]['f_cmd'][:, 1, 2])
              for k in (('static map', 1.5), ('WBC', 1.5))}
    return out, traces


# ---- figures ----------------------------------------------------------------------------------------------------------------

def fig_block(snap):
    fig = plt.figure(figsize=(13.5, 4.8))
    ax = fig.add_axes([0.0, 0.0, 0.52, 1.0]); ax.set_xlim(0, 11); ax.set_ylim(0, 7); ax.axis('off')
    W, Hb = 2.8, 1.2
    boxes = {'cmd': (0.1, 5.6, 'command\n(vx, vy, wz)'), 'sched': (0.1, 3.6, 'gait schedule\n(module 09)'),
             'hor': (3.6, 5.6, 'horizon: contact mask,\nfootholds, reference'),
             'qp': (7.6, 5.6, 'condensed QP, ADMM\nN x (stance feet x 3)'),
             'srb': (3.6, 3.6, 'SRB model\nA_k, B_k (exact ZOH)'),
             'tau': (7.6, 2.4, 'static: g - J^T f + b dq\nor WBC (full M, h)'),
             'sim': (3.6, 0.4, 'MuJoCo (state q, dq)')}
    for k, (x, y, t) in boxes.items():
        fs.box(ax, (x, y), W, Hb, t)
    fs.arrow(ax, (2.9, 6.2), (3.6, 6.2)); fs.arrow(ax, (2.9, 4.2), (3.6, 5.8)); fs.arrow(ax, (6.4, 6.2), (7.6, 6.2))
    fs.arrow(ax, (5.0, 5.6), (5.0, 4.8)); fs.arrow(ax, (6.4, 4.2), (7.9, 5.6))
    fs.arrow(ax, (9.0, 5.6), (9.0, 3.6)); ax.text(9.15, 4.6, 'f of the plan step\ncontaining t', fontsize=8, va='center')
    fs.arrow(ax, (9.0, 2.4), (6.4, 1.0)); ax.text(8.0, 1.4, 'tau (12)', fontsize=8)
    fs.arrow(ax, (3.6, 1.0), (1.5, 1.0)); fs.arrow(ax, (1.5, 1.0), (1.5, 3.6))
    ax.text(1.65, 1.6, 'state every 4 ms;\nre-solve every 5 ticks\nand when the mask changes', fontsize=8)
    ax2 = fig.add_axes([0.58, 0.56, 0.41, 0.36]); ax3 = fig.add_axes([0.58, 0.11, 0.41, 0.33])
    F, mask, dt = snap['F'], snap['mask'], snap['dt']
    tk = np.arange(len(F)) * dt
    for i, leg in enumerate(LEGS):
        ax2.step(np.r_[tk, tk[-1] + dt], np.r_[F[:, i, 2], F[-1, i, 2]], where='post', color=fs.LEGS[leg], label=leg)
    ax2.set_ylabel('planned f_z (N)'); ax2.legend(ncol=4, fontsize=8, loc='upper right'); ax2.set_xticklabels([])
    ax2.set_title(f'one MPC plan in the 0.5 m/s trot (t = {snap["t"]:.2f} s): forces of the 10 steps', fontsize=10)
    Xp = snap['Xpred']; t1 = (np.arange(len(Xp)) + 1) * dt
    ax3.plot(np.r_[0, t1], np.degrees(np.r_[snap['x0'][0], Xp[:, 0]]), color=C['est'], label='predicted roll')
    ax3.plot(np.r_[0, t1], np.degrees(np.r_[snap['x0'][1], Xp[:, 1]]), color=C['est2'], label='predicted pitch')
    ax3.axhline(0, color=C['plan'], lw=1, label='reference')
    ax3.set_xlabel('time into the horizon (s)'); ax3.set_ylabel('angle (deg)'); ax3.legend(fontsize=8, ncol=3)
    fs.save(fig, FIG / 'block_diagram')


def fig_tracking(sw, traces):
    fig, axs = plt.subplots(1, 4, figsize=(15, 3.8))
    ax = axs[0]
    for kind, col in (('m09', C['est2']), ('mpc', C['est'])):
        tr = traces[kind]; ax.plot(tr['t'], tr['vx'], color=col, lw=0.6, label='module 09' if kind == 'm09' else 'MPC')
    ax.plot(traces['mpc']['t'], traces['mpc']['cmd'], color=C['plan'], lw=1.5, label='command')
    ax.set_xlabel('t (s)'); ax.set_ylabel('forward speed (m/s)'); ax.legend(fontsize=8); ax.set_title('forward staircase')
    for ax, idx, name in ((axs[1], 0, 'vx'), (axs[2], 1, 'vy'), (axs[3], 2, 'wz')):
        for kind, col, mk in (('m09', C['est2'], 's'), ('mpc', C['est'], 'o')):
            rows = [r_ for r_ in sw[kind]['rows'] if r_['cmd'][idx] != 0 and sum(abs(x) for j, x in enumerate(r_['cmd']) if j != idx) == 0]
            cmd = np.array([r_['cmd'][idx] for r_ in rows]); got = np.array([r_[name] for r_ in rows])
            ax.plot(cmd, got, mk, color=col, mfc='none' if kind == 'm09' else col, label='module 09' if kind == 'm09' else 'MPC')
        lim = np.array(ax.get_xlim())
        xs = np.linspace(*lim, 50)
        if idx < 2:
            ax.fill_between(xs, xs - (TRACK_TOL[0] + TRACK_TOL[1] * np.abs(xs)), xs + (TRACK_TOL[0] + TRACK_TOL[1] * np.abs(xs)),
                            color=C['fill'], label='acceptance band')
        else:
            ax.fill_between(xs, xs - 0.1, xs + 0.1, color=C['fill'], label='acceptance band')
        ax.plot(xs, xs, color=C['plan'], lw=1)
        unit = 'rad/s' if idx == 2 else 'm/s'
        ax.set_xlabel(f'commanded {name} ({unit})'); ax.set_ylabel(f'achieved {name} ({unit})'); ax.legend(fontsize=8)
    fs.save(fig, FIG / 'velocity_tracking')


def fig_roll(sw, abl):
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.8))
    ax = axs[0]
    for kind, col, mk in (('m09', C['est2'], 's'), ('mpc', C['est'], 'o')):
        rows = sorted([r_ for r_ in sw[kind]['rows'] if r_['cmd'][1] == 0 and r_['cmd'][2] == 0], key=lambda r_: r_['cmd'][0])
        ax.plot([r_['cmd'][0] for r_ in rows], [r_['roll_ptp'] for r_ in rows], mk + '-', color=col,
                mfc='none' if kind == 'm09' else col, label='module 09' if kind == 'm09' else 'MPC')
    ax.set_xlabel('commanded forward speed (m/s)'); ax.set_ylabel('roll peak-to-peak (deg)'); ax.legend()
    ax.set_title('roll over the last 1.5 s of each level')
    ax = axs[1]
    rows = [r_ for r_ in abl['rows'] if r_.get('method') == 'zoh' and r_.get('dt') == 0.04]
    Ns = [r_['N'] for r_ in rows]
    ax.plot(Ns, [r_['roll_ptp'] for r_ in rows], 'o-', color=C['est'], label='MPC roll peak-to-peak')
    ax.axhline(abl['rows'][0]['roll_ptp'], color=C['est2'], ls='--', label='module 09')
    ax.set_xscale('log'); ax.set_xticks(Ns); ax.set_xticklabels(Ns)
    ax.set_xlabel('horizon N (steps of 40 ms)'); ax.set_ylabel('roll peak-to-peak (deg)')
    ax2 = ax.twinx(); ax2.plot(Ns, [r_['solve_ms_median'] for r_ in rows], 's--', color=C['plan'], label='median solve time')
    ax2.set_ylabel('median solve time (ms)', color=C['plan'])
    ax.legend(loc='center right', fontsize=8); ax.set_title(f'trot at {ABL_V} m/s, horizon length')
    fs.save(fig, FIG / 'roll_and_horizon')


def fig_grf(runs):
    fig, axs = plt.subplots(1, 2, figsize=(12, 3.6), sharey=True)
    for ax, kind in zip(axs, ('m09', 'mpc')):
        r = runs[kind]; w = window(r, 3.0, 4.2); i = 1
        ax.plot(r['t'][w], r['f_meas'][w, i, 2], color=C['gt'], label='MuJoCo')
        ax.plot(r['t'][w], r['f_cmd'][w, i, 2], color=C['plan'], label='commanded')
        fe = V9.force_errors(r, 2.0, 6.0)
        ax.set_title(f"{'module 09' if kind == 'm09' else 'MPC'}: FR normal force, 0.5 m/s "
                     f"(RMS all {fe['fz_rms_all']:.1f} N, mid {fe['fz_rms_mid']:.1f} N)", fontsize=10)
        ax.set_xlabel('t (s)')
    axs[0].set_ylabel('f_z (N)'); axs[0].legend()
    fs.save(fig, FIG / 'grf')


def fig_solve(runs, sv, abl):
    s = runs['mpc']['solve']
    fig, axs = plt.subplots(1, 3, figsize=(14, 3.6))
    ax = axs[0]; ax.hist(1e3 * s[:, 2], bins=40, color=C['est']); ax.axvline(4.0, color=C['bad'], ls='--', label='4 ms control period')
    ax.set_xlabel('ADMM solve time (ms)'); ax.set_ylabel('solves'); ax.legend(); ax.set_title(f'0.5 m/s trot, {len(s)} solves')
    ax = axs[1]; ax.hist(s[:, 4], bins=30, color=C['est']); ax.set_xlabel('ADMM iterations'); ax.set_ylabel('solves')
    ax.set_title(f"polished {100 * s[:, 5].mean():.1f}% of solves")
    ax = axs[2]
    names = ['ADMM (this module)', 'active set (module 08)', 'SciPy SLSQP']
    vals = [sv['admm_ms_median'], sv['aset_ms_median'], sv['slsqp_ms_median']]
    ax.barh(names, vals, color=[C['est'], C['est2'], C['gt']]); ax.set_xscale('log')
    for k, v in enumerate(vals):
        ax.text(v, k, f' {v:.1f} ms', va='center')
    ax.set_xlabel('median time on 20 recorded MPC QPs (ms)')
    fs.save(fig, FIG / 'solve_time')


def fig_push(pu, traces):
    fig, axs = plt.subplots(1, 3, figsize=(15, 3.8))
    for kind, col in (('m09', C['est2']), ('mpc', C['est'])):
        tr = traces.get((kind, PUSH_SHOW))
        if tr is None:
            continue
        lab = 'module 09' if kind == 'm09' else 'MPC'
        axs[0].plot(tr['t'], tr['vy'], color=col, label=lab); axs[1].plot(tr['t'], tr['roll'], color=col, label=lab)
    for ax in axs[:2]:
        ax.axvspan(PUSH_T, PUSH_T + PUSH_DUR, color=C['fill']); ax.set_xlabel('t (s)'); ax.legend(fontsize=8)
    axs[0].set_ylabel('sideways speed (m/s)'); axs[1].set_ylabel('roll (deg)')
    axs[0].set_title(f'{PUSH_SHOW:.0f} N s sideways push at 0.5 m/s')
    ax = axs[2]
    for kind, col, mk in (('m09', C['est2'], 's'), ('mpc', C['est'], 'o')):
        rows = pu[kind]['rows']
        ok = [p for p in rows if not p['fell']]; bad = [p for p in rows if p['fell']]
        ax.plot([p['J'] for p in ok], [p['tilt_max_deg'] for p in ok], mk + '-', color=col,
                label=('module 09' if kind == 'm09' else 'MPC'))
        ax.plot([p['J'] for p in bad], [min(p['tilt_max_deg'], 90) for p in bad], mk, color=C['bad'], ms=9, mfc='none',
                mew=1.6, label=('module 09' if kind == 'm09' else 'MPC') + ' fall')
    ax.axhline(60, color=C['bad'], ls=':', lw=1); ax.text(PUSH_LEVELS[0], 62, 'fall: tilt > 60 deg', fontsize=8)
    ax.set_xlabel('impulse (N s)'); ax.set_ylabel('peak tilt (deg)'); ax.legend(fontsize=8); ax.set_ylim(0, 95)
    fs.save(fig, FIG / 'push_recovery')


def fig_to(ts, plans, nlin, ex, ex_tr):
    b = ts['bounds']; res = plans[SHIFT_RUN_T]
    X, F, t = res['X'], res['F'], res['t']
    fig, axs = plt.subplots(1, 4, figsize=(17, 3.8))
    ax = axs[0]
    ax.plot(t, 1e3 * (X[:, 4] - X[0, 4]), color=C['plan'], label='y (plan)')
    ax.plot(t, 1e3 * (X[:, 5] - X[0, 5]) * 3, color=C['est2'], label='z x 3 (plan)')
    tt = np.linspace(0, SHIFT_RUN_T + 0.2, 200)
    ax.plot(tt, 1e3 * SHIFT_D * minjerk(tt / SHIFT_RUN_T), color=C['gt'], ls='--', label='minimum jerk y')
    ax.axvline(SHIFT_RUN_T, color=C['muted'], lw=0.8)
    ax.set_xlabel('t (s)'); ax.set_ylabel('CoM displacement (mm)'); ax.legend(fontsize=8)
    ax.set_title(f'optimised {SHIFT_D * 100:.0f} cm shift in {SHIFT_RUN_T} s')
    ax = axs[1]
    tk = t[:-1]; Fy, Fz = F[:, :, 1].sum(1), F[:, :, 2].sum(1)
    ax.step(tk, np.abs(Fy), where='post', color=C['plan'], label='|sum f_y| (plan)')
    ax.step(tk, b['mu'] * Fz, where='post', color=C['bad'], label=f"friction limit {b['mu']:.3f} sum f_z")
    ax.axhline(b['mu'] * NOM['mass'] * G, color=C['gt'], ls='--', label='friction limit, level body')
    ax.set_xlabel('t (s)'); ax.set_ylabel('force (N)'); ax.legend(fontsize=8); ax.set_title('sideways force against its limit')
    ax = axs[2]
    rows = ts['rows']
    ax.semilogy([r_['T'] for r_ in rows], [max(r_['err_mm'], 1e-4) for r_ in rows], 'o-', color=C['est'])
    ax.axhline(1.0, color=C['muted'], ls=':', lw=1)
    ax.axvline(b['T_flat_s'], color=C['gt'], ls='--', label=f"level-body bound {b['T_flat_s']:.3f} s")
    ax.axvline(b['T_impulse_s'], color=C['bad'], ls='--', label=f"impulse bound {b['T_impulse_s']:.3f} s")
    ax.set_xlabel('move time T (s)'); ax.set_ylabel('goal error at T (mm)'); ax.legend(fontsize=8)
    ax.set_title('move-time sweep (1 mm = reached)')
    ax = axs[3]
    for kind, col, lab in (('m09', C['est2'], 'module 09 (no clip)'), ('mpc_minjerk', C['gt'], 'MPC, minimum-jerk ref.'),
                           ('mpc_to', C['est'], 'MPC, optimised ref.')):
        tr = ex_tr[kind]; ax.plot(tr['t'], 1e3 * tr['y'], color=col, label=lab)
    ax.axhspan(1e3 * SHIFT_D - 5, 1e3 * SHIFT_D + 5, color=C['fill'])
    ax.set_xlim(-0.1, 1.0); ax.set_xlabel('t (s)'); ax.set_ylabel('CoM y in MuJoCo (mm)'); ax.legend(fontsize=8)
    ax.set_title('executed in MuJoCo (band: 5 mm)')
    fs.save(fig, FIG / 'trajectory_optimisation')


def fig_wbc(wb, tr, sw):
    rows = wb['rows']
    fig, axs = plt.subplots(1, 3, figsize=(16, 3.8))
    ax = axs[0]
    for key, col, lab in ((('static map', 1.5), C['est2'], 'commanded, static map'), (('WBC', 1.5), C['est'], 'commanded, WBC')):
        t = tr[key]['t']; w = (t >= 3.0) & (t < 3.8)
        ax.plot(t[w], tr[key]['f_cmd'][w], color=col, lw=1.2, label=lab)
        ax.plot(t[w], tr[key]['f_meas'][w], color=col, lw=0.8, ls=':', label=lab.replace('commanded', 'MuJoCo'))
    ax.set_xlabel('t (s)'); ax.set_ylabel('FR f_z (N)'); ax.legend(fontsize=7, ncol=2); ax.set_title('1.5 m/s: commanded and delivered')
    for ax, key, ylab in ((axs[1], 'vx', 'achieved forward speed (m/s)'), (axs[2], 'z_mean', 'mean base height (m)')):
        for name, col, mk in (('static map', C['est2'], 's'), ('WBC', C['est'], 'o'), ('WBC, no trunk task', C['gt'], '^')):
            by_v = {x['v']: x[key] for x in rows if x['name'] == name}     # NaN breaks the line where a variant was not run
            ax.plot(WBC_SPEEDS, [by_v.get(v, np.nan) for v in WBC_SPEEDS], mk + '-', color=col, label='MPC + ' + name)
        if key == 'vx':
            xs = np.array(WBC_SPEEDS); ax.plot(xs, xs, color=C['plan'], lw=1, label='command')
        else:
            m9 = sorted([x for x in sw['m09']['rows'] if x['cmd'][1] == 0 and x['cmd'][2] == 0 and x['cmd'][0] > 0],
                        key=lambda x: x['cmd'][0])
            ax.plot([x['cmd'][0] for x in m9], [x['z_mean'] for x in m9], 'x--', color=C['muted'], label='module 09 (staircase)')
            ax.axhline(rows[0]['height_target'], color=C['plan'], lw=1, label='target')
        ax.set_xlabel('commanded forward speed (m/s)'); ax.set_ylabel(ylab); ax.legend(fontsize=7)
    axs[1].set_title('speed, 4 s trots (last 2 s)'); axs[2].set_title('body height')
    fs.save(fig, FIG / 'wbc')


def fig_model(srb_trot):
    s, r = srb_trot
    P = r['phys']; t = P[:, 0]; k = P[:, 43:46]; w = P[:, 46:49]; qu = P[:, 49:53]
    k_lock = np.array([quat_to_R(q) @ NOM['I_b'] @ quat_to_R(q).T @ wi for q, wi in zip(qu, w)])
    sel = (t > 1.0) & (t < 1.8)
    fig, axs = plt.subplots(1, 2, figsize=(12, 3.6))
    for ax, j, name in ((axs[0], 1, 'pitch (y)'), (axs[1], 0, 'roll (x)')):
        ax.plot(t[sel], k[sel, j], color=C['gt'], label='MuJoCo: angular momentum about the CoM')
        ax.plot(t[sel], k_lock[sel, j], color=C['est'], label='SRB: I_w omega_base')
        ax.set_xlabel('t (s)'); ax.set_ylabel(f'{name} component (N m s)'); ax.legend(fontsize=8)
    axs[0].set_title('0.5 m/s MPC trot: the legs carry the pitch momentum', fontsize=10)
    fs.save(fig, FIG / 'srb_model_check')


# ---- main -------------------------------------------------------------------------------------------------------------------

NOM = None


def main():
    global NOM
    ap = argparse.ArgumentParser(); ap.add_argument('--no-media', action='store_true')
    ap.add_argument('--figdata', help='pickle the figure inputs here'); ap.add_argument('--figures-only', metavar='PICKLE')
    a = ap.parse_args()
    GL['media'] = not a.no_media
    if a.figures_only:
        NOM = nominal()
        with open(a.figures_only, 'rb') as fh:
            figures(pickle.load(fh))
        return
    t_start = time.time(); res = dict(load_average_start=load_avg())
    NOM = nom = nominal()
    rng = np.random.default_rng(0)
    print('fundamental ...', flush=True)
    fund = dict(nominal=dict(mass_kg=nom['mass'], I_b_diag=np.diag(nom['I_b']).tolist(), com=nom['com0'].tolist(),
                             feet=nom['feet'].tolist()))
    fund.update(discretisation_checks(nom, rng))
    qps = record_qps()
    fund['solver'] = solver_checks(qps)
    fund['gains_stand'] = equivalent_gains(nom, 'stand'); fund['gains_trot'] = equivalent_gains(nom, 'trot')
    srb_trot = srb_model_check(nom, 'trot')
    srb_trot_1ms = srb_model_check(nom, 'trot', ts=0.001)[0]
    srb_stand = srb_model_check(nom, 'stand')[0]
    fund['srb_trot'] = srb_trot[0]; fund['srb_trot_1ms'] = srb_trot_1ms; fund['srb_stand'] = srb_stand
    fund['stand'] = stand_trials()
    print('intermediate ...', flush=True)
    inter = dict(trot_place=trot_place())
    tc, runs, snap = trot_compare(GL['media']); inter['trot'] = tc
    sw, sw_tr = sweeps(); inter['sweeps'] = sw
    pu, pu_tr = pushes(GL['media']); inter['pushes'] = pu
    inter['touchdown'] = touchdown_study(runs)
    inter['height'] = height_study()
    inter['yaw_isolated'] = yaw_isolated()
    print('advanced ...', flush=True)
    adv = dict(horizon=horizon_ablation())
    ts, plans = to_sweep(nom); adv['to_sweep'] = ts
    nl = nonlinear_defect(nom, plans[SHIFT_RUN_T]); adv['to_nonlinear'] = {k: v for k, v in nl.items() if k != 'dp'}
    ex, ex_tr = shift_execution(nom, plans[SHIFT_RUN_T], GL['media']); adv['shift_execution'] = ex
    adv['tuning'] = tuning_record()
    wb, wb_tr = wbc_study(GL['media']); adv['wbc'] = wb
    checks = {
        'zoh_vs_expm_max': fund['zoh_vs_expm_max'], 'euler_vs_zoh_Bd_max_dt0.04': fund['euler_vs_zoh_Bd_max_dt0.04'],
        'condense_vs_rollout_max': condense_check(qps),
        'qp_admm_vs_aset_obj_rel_max': fund['solver']['qp_admm_vs_aset_obj_rel_max'],
        'qp_admm_viol_max_N': fund['solver']['qp_admm_viol_max_N'],
        'qp_scipy_vs_aset_obj_rel_max': fund['solver']['qp_scipy_vs_aset_obj_rel_max'],
        'gain_fd_vs_closed_rel': fund['gains_stand']['gain_fd_vs_closed_rel'],
        'srb_linear_dv_err_max_mps': fund['srb_trot']['srb_linear_dv_err_max_mps'],
        'srb_linear_err_dt_ratio_dev': abs(srb_trot_1ms['srb_linear_dv_err_max_mps'] /
                                           fund['srb_trot']['srb_linear_dv_err_max_mps'] - 0.5),
        'centroidal_dk_err_rel': fund['srb_trot']['centroidal_dk_err_rel'],
        'srb_dw_yaw_err_rel': fund['srb_trot']['srb_dw_err_rel_axes'][2],
        'stand_height_err_m': fund['stand']['stand_height_err_m'], 'stand_tilt_max_deg': fund['stand']['stand_tilt_max_deg'],
        'stand_push_return_err_m': fund['stand']['stand_push_return_err_m'],
        **{k: inter['trot_place'][k] for k in ('trot_place_drift_m', 'trot_place_height_std_m', 'trot_place_tilt_std_deg')},
        **{k: tc[k] for k in ('trot_speed_err_mps', 'trot_roll_ptp_ratio_mpc_over_m09', 'solve_ms_median', 'solve_ms_p95')},
        **{k: sw[k] for k in ('sweep_vx_max_excess_upto_0.8_mps', 'sweep_vy_max_excess_mps', 'sweep_wz_max_err_radps',
                              'sweep_roll_ptp_ratio_0.6')},
        **{k: pu[k] for k in ('push_max_survived_ratio', 'push_tilt_ratio_18')},
        'horizon_roll_ratio_N10_over_N1': adv['horizon']['horizon_roll_ratio_N10_over_N1'],
        **{k: ts[k] for k in ('to_unconverged_feasible', 'to_friction_viol_max_N', 'to_reached_below_flat_bound',
                              'to_reached_below_impulse_bound')},
        'to_nonlinear_defect_m': nl['to_nonlinear_defect_m'],
        'to_nonlinear_roll_defect_deg': nl['to_nonlinear_roll_defect_deg'],
        'shift_settle_ratio_to_over_minjerk': ex['shift_settle_ratio_to_over_minjerk'],
        **{k: wb['closure'][k] for k in ('wbc_closure_fd_max', 'wbc_vs_mj_inverse_max', 'wbc_task_acc_err_max')},
        **{k: wb[k] for k in ('wbc_fz_rms_mid_ratio_0.5', 'wbc_speed_err_1.0_mps', 'wbc_height_err_1.5_m',
                              'wbc_pred_ratio_roll_0.5', 'wbc_pred_ratio_pitch_0.5', 'wbc_roll_ptp_ratio_0.5')},
    }
    res.update(fundamental=fund, intermediate=inter, advanced=adv,
               checks={k: dict(value=float(v), op=ACCEPT[k][0], threshold=ACCEPT[k][1], passed=check(k, v))
                       for k, v in checks.items()},
               media=GL['written'], rendering=GL['ok'] and GL['media'], wall_time_s=time.time() - t_start,
               load_average_end=load_avg())
    (HERE / 'results.json').write_text(json.dumps(res, indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o)))
    for k, v in res['checks'].items():
        print(f"{'pass' if v['passed'] else 'MISS'}  {k}: {v['value']:.4g} ({v['op']} {v['threshold']})")
    print(f"wall {res['wall_time_s']:.0f} s, media {GL['written']}")
    print('figures ...', flush=True)
    lite = lambda r: dict(t=r['t'], f_meas=r['f_meas'], f_cmd=r['f_cmd'], stance=r['stance'], t0=r['t0'], solve=r['solve'],
                          ctrl=types.SimpleNamespace(gait=r['ctrl'].gait))
    figdata = dict(snap=snap, sw=sw, sw_tr=sw_tr, abl=adv['horizon'], runs={k: lite(v) for k, v in runs.items()},
                   solver=fund['solver'], pu=pu, pu_tr=pu_tr, ts=ts, plans=plans, nl=nl, ex=ex, ex_tr=ex_tr,
                   srb=(srb_trot[0], dict(phys=srb_trot[1]['phys'])), wb=wb, wb_tr=wb_tr)
    if a.figdata:
        with open(a.figdata, 'wb') as fh:
            pickle.dump(figdata, fh)
    figures(figdata)


def figures(f):
    fig_block(f['snap']); fig_tracking(f['sw'], f['sw_tr']); fig_roll(f['sw'], f['abl']); fig_grf(f['runs'])
    fig_solve(f['runs'], f['solver'], f['abl']); fig_push(f['pu'], f['pu_tr'])
    fig_to(f['ts'], f['plans'], f['nl'], f['ex'], f['ex_tr']); fig_model(f['srb']); fig_wbc(f['wb'], f['wb_tr'], f['sw'])


def condense_check(qps):
    rng = np.random.default_rng(3); err = 0.0
    for qp in qps[:5]:
        U = rng.normal(size=qp['Bqp'].shape[1]) * 50; x0 = rng.normal(size=13)
        X = (qp['Aqp'] @ x0 + qp['Bqp'] @ U).reshape(-1, 13)
        err = max(err, float(np.abs(X - M.rollout(qp['As'], qp['Bs'], x0, U)).max() / (1 + np.abs(X).max())))
    return err


if __name__ == '__main__':
    main()
