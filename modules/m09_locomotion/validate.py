#!/usr/bin/env python3
"""Experiment for module 09, all three levels.
  fundamental: gait scheduler (duty, phase pairs, feet down), Bezier swing against scipy BPoly and the minimum-jerk
      polynomial, the LIP step-to-step map against scipy solve_ivp, the swing foot's operational-space inertia and a 1-DOF
      model of the swing PD, standing, and lifting one foot after a CoM shift.
  intermediate: the walk (duty 0.75) and the trot in place and at 0.5 m/s: velocity, height and attitude, commanded against
      measured foot forces, scheduled against measured contact, the work-energy budget, 250 Hz against 500 Hz control.
  advanced: velocity tracking over forward, backward, lateral and yaw-rate staircases, base oscillation and cost of
      transport per speed, a 90 degree turn and an arc, ablations (Raibert gain, swing stroke, damping compensation,
      position feedback, position clip), a windup staircase with three clip settings, and touchdown variants in place and
      at 0.5 m/s.
Writes results.json, figures/ (PNG + SVG) and media/ (MP4 + PNG).
usage: python validate.py [--no-media]"""
import argparse, contextlib, fcntl, json, os, pathlib, sys, time
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
import sim  # noqa: E402  (first: sets MUJOCO_GL before mujoco is imported)
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import mujoco  # noqa: E402
from scipy.integrate import solve_ivp  # noqa: E402
from scipy.interpolate import BPoly  # noqa: E402
from common import G, LEGS, quat_to_R  # noqa: E402
import locomotion as L  # noqa: E402
B = L.B                                                        # module 08

C = fs.C
FIG, MEDIA = HERE / 'figures', HERE / 'media'
CTRL_DT = 0.004          # s, 250 Hz control for every run except the 500 Hz comparison
SETTLE = 0.5             # s under the stand gait before each trial
ACC = np.array([1.0, 1.0, 2.0])   # command rate limits: m/s^2, m/s^2, rad/s^2
LEVEL, WINDOW = 2.5, 1.5           # s per staircase level, last WINDOW seconds measured
VX_LEVELS = [0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.5]
OTHER_LEVELS = [(-0.2, 0, 0), (-0.4, 0, 0), (0, 0.2, 0), (0, 0.3, 0), (0, -0.2, 0), (0, -0.3, 0),
                (0, 0, 0.5), (0, 0, 1.0), (0, 0, 1.5), (0, 0, -0.5), (0, 0, -1.0), (0, 0, -1.5)]
TRACK_TOL = (0.05, 0.10)           # |v_achieved - v_cmd| <= 0.05 m/s + 0.10 |v_cmd|, the tracking band
LIFT = dict(leg=0, h=0.08, t_shift=1.0, t_lift=1.5, T_sw=1.5, shift=0.06, z_td=0.009)  # FL; CoM 6 cm toward the tripod
OLD_TD = dict(d_st=0.0, a_lo=0.0)                # the controller registered before the touchdown work (README, Failure analysis)
ABLATIONS = {'default': {}, 'k = 0': dict(k_raibert=0.0), 'k x 3': dict(k_raibert=0.495), 'stroke = 0': dict(stroke=0.0),
             'b = 0': dict(b=0.0), 'b = 1': dict(b=1.0), 'b hips only': dict(b=np.tile([2.0, 0, 0], 4)),
             'no position term': dict(pos_xy=False), 'e_max = inf (no clip)': dict(e_max=1e9),
             'e_max = 5 cm + 0.05 s |v|': dict(e_max_v=0.05)}
TOUCHDOWN = {'soft swing, z_td = 0': dict(kp_sw=500.0, kd_sw=12.0, z_td=0.0, **OLD_TD), 'z_td = +9 mm': dict(z_td=0.009, **OLD_TD),
             'z_td = 0': dict(z_td=0.0, **OLD_TD), 'z_td = -10 mm (previous default)': dict(**OLD_TD),
             'z_td = -20 mm': dict(z_td=-0.02, **OLD_TD),
             'z_td = -10 mm, ramp 0.15': dict(ramp=0.15, **OLD_TD), 'stiff swing (2000, 28), z_td = +9 mm':
             dict(kp_sw=2000.0, kd_sw=28.0, z_td=0.009, **OLD_TD),
             # added after the pre-registered run, to see whether the ramp breaks the aim trade-off (exploration only)
             'z_td = 0, ramp 0.15': dict(z_td=0.0, ramp=0.15, **OLD_TD), 'z_td = -10 mm, ramp 0.3': dict(ramp=0.3, **OLD_TD),
             # the two changes of the final controller, each alone and together (README, Failure analysis)
             'foot damper only': dict(a_lo=0.0), 'initial rise only': dict(d_st=0.0), 'z_td = -10 mm (default)': {}}
TOUCHDOWN_SPEEDS = (0.0, 0.5)      # m/s; trot in place and at the speed of the intermediate trot
WINDUP_LEVELS = [0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.5, 0.4]   # m/s, staircase for the position-clip (anti-windup) trial
WINDUP = {'e_max = 5 cm (default)': {}, 'e_max = inf (no clip)': dict(e_max=1e9),
          'e_max = 5 cm + 0.05 s |v|': dict(e_max_v=0.05)}
SWING_GAINS = {'soft (500, 12)': (500.0, 12.0), 'default (1000, 20)': (1000.0, 20.0), 'stiff (2000, 28)': (2000.0, 28.0)}

# Acceptance thresholds. Set after a prototype of the controller (trot in place and at 0.4 to 2.0 m/s, the walk at
# 0.15 m/s, ablations at 0.6 and 1.0 m/s, touchdown variants in place) and before this full run. Not moved afterwards.
ACCEPT = {
    # fundamental
    'gait_duty_err_max': ('<', 1e-4),                 # 200000 samples per leg and gait
    'trot_pair_violations': ('<=', 0),                # FL == RR and FR == RL and FL != FR at every sample
    'walk_min_feet_down': ('>=', 3),
    'bezier_vs_scipy_max_m': ('<', 1e-12),            # 1000 random curves, degree 3 to 7
    'bezier_deriv_vs_scipy_max': ('<', 1e-10),        # dB/ds, m per unit s
    'swing_xy_vs_minjerk_max_m': ('<', 1e-12),
    'swing_end_speed_max_mps': ('<', 1e-12),
    'swing_apex_err_m': ('<', 1e-12),
    'lip_closed_vs_ivp_max_m': ('<', 1e-8),
    'lip_neutral_speed_change_max': ('<', 1e-12),     # m/s, exact neutral offset: v_end = v_start
    'lip_deadbeat_residual_max': ('<', 1e-12),        # m/s, deadbeat gain: v_end = v_d
    'stand_height_err_m': ('<', 0.005),               # |mean z - target|, 1.5 s
    'stand_tilt_max_deg': ('<', 0.5),
    'lift_height_err_m': ('<', 0.01),                 # peak foot rise against the commanded apex 0.08 m
    'lift_tilt_max_deg': ('<', 3.0),
    'lift_margin_min_m': ('>', 0.02),                 # CoM margin in the tripod, every tick with the foot up
    'lift_swing_force_max_N': ('<', 1.0),             # lifted foot, middle 80% of the swing
    # intermediate
    'walk_speed_err_rel': ('<', 0.10),                # 0.15 m/s
    'walk_three_down_frac': ('>', 0.90),              # measured contacts, fraction of ticks with >= 3 feet loaded
    'trot_place_drift_m': ('<', 0.05),                # 4 s in place
    'trot_place_height_std_m': ('<', 0.005),
    'trot_place_tilt_std_deg': ('<', 1.0),            # max of roll and pitch standard deviations
    'trot_speed_err_mps': ('<', 0.05),                # 0.5 m/s
    'trot_force_mid_rms_N': ('<', 5.0),               # fz, middle half of stance, commanded against MuJoCo
    'trot_force_all_rms_N': ('<', 15.0),              # fz, whole stance
    'trot_contact_agreement': ('>', 0.90),            # scheduled against measured contact, all feet and ticks
    'rate_250_vs_500_speed_diff_mps': ('<', 0.02),
    # advanced
    'sweep_vx_max_excess_upto_0.8_mps': ('<=', 0.0),  # max over |v| <= 0.8 of (error - band); <= 0 is inside the band
    'sweep_vy_max_excess_mps': ('<=', 0.0),           # same band, |vy| <= 0.3
    'sweep_wz_max_err_radps': ('<', 0.10),            # |wz| <= 1.5 rad/s
    'osc_height_ptp_0.6_m': ('<', 0.02),              # at 0.6 m/s
    'osc_roll_ptp_0.6_deg': ('<', 8.0),
    'osc_pitch_ptp_0.6_deg': ('<', 3.0),
    'power_own_vs_mujoco_max_rel': ('<', 1e-9),       # sum tau dq against actuator_force . actuator_velocity
    'cot_0.6': ('<', 2.0),                            # positive work of the net joint torque (tau - b_mjcf dq) / (m g distance); the actuator-work version is cot_0.6_actuator
    'turn90_final_err_deg': ('<', 5.0),
    'arc_radius_err_rel': ('<', 0.10),                # fitted radius against v / wz
    'ablation_damping_force_ratio': ('>', 2.0),       # fx RMS error with b = 0 over b = 2, at 0.8 m/s
    'ablation_velocity_only_shortfall_mps': ('>', 0.05),  # no position term: v_cmd - v at 0.8 m/s
}


def check(key, val):
    op, thr = ACCEPT[key]
    return bool({'<': val < thr, '<=': val <= thr, '>=': val >= thr, '>': val > thr}[op])


GL = dict(ok=True, written=[])


@contextlib.contextmanager
def render_lock():
    """Renders on this machine run one at a time (shared X server)."""
    with open('/tmp/go2_render.lock', 'w') as fh:
        fcntl.flock(fh, fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(fh, fcntl.LOCK_UN)


class GaitRecorder(sim.Recorder):
    """sim.Recorder plus overlays: Raibert targets of swing feet (amber discs), stance feet (green discs), commanded
    velocity (amber arrow) and MuJoCo's base velocity (grey arrow) above the base."""
    ctrl = None

    def render(self, d):
        if not self.ok:
            return None
        self.renderer.update_scene(d, camera=self.cam, scene_option=self.opt)
        scn, c = self.renderer.scene, self.ctrl

        def add(kind, a, b, width, rgba):
            if scn.ngeom >= scn.maxgeom:
                return
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, kind, np.zeros(3), np.zeros(3), np.zeros(9), np.array(rgba, np.float32))
            mujoco.mjv_connector(g, kind, width, np.asarray(a, float), np.asarray(b, float))
            scn.ngeom += 1
        if c is not None and c.p_d is not None:
            for i in range(4):
                p = (c.p_feet[i] if c.stance[i] else c.p_target[i]).copy(); p[2] = 0.002
                col = (0.11, 0.50, 0.28, 0.9) if c.stance[i] else (0.79, 0.52, 0.06, 0.9)
                add(mujoco.mjtGeom.mjGEOM_CYLINDER, p, p + [0, 0, 0.002], 0.02, col)
            base = d.qpos[:3] + [0, 0, 0.12]
            v_d = L.rotz(c.yaw_d) @ np.r_[c.cmd[:2], 0]
            if np.linalg.norm(v_d) > 0.02:
                add(mujoco.mjtGeom.mjGEOM_ARROW, base, base + 0.5 * v_d, 0.012, (0.79, 0.52, 0.06, 1))
            v = d.qvel[:3].copy(); v[2] = 0
            if np.linalg.norm(v) > 0.02:
                b2 = base + [0, 0, 0.04]
                add(mujoco.mjtGeom.mjGEOM_ARROW, b2, b2 + 0.5 * v, 0.012, (0.48, 0.51, 0.57, 1))     # C['gt']
        return self.renderer.render()


# ---- one trial ---------------------------------------------------------------------------------------------------------------

def shifted(gait, t0):
    """Copy of gait whose cycle starts at t0."""
    return L.Gait(gait.name, gait.period, gait.duty, gait.offsets - t0 / gait.period)


def profile(segments):
    """Command function from [(duration, (vx, vy, wz)), ...], zero after the last segment, rate limited by ACC."""
    ends = np.cumsum([dur for dur, _ in segments])
    levels = np.array([lv for _, lv in segments], float)
    state = dict(t=0.0, u=np.zeros(3))

    def cmd(t):
        k = int(np.searchsorted(ends, t, side='right'))
        target = levels[k] if k < len(levels) else np.zeros(3)
        dt = max(t - state['t'], 0.0); state['t'] = t
        state['u'] = state['u'] + np.clip(target - state['u'], -ACC * dt, ACC * dt)
        return state['u'].copy()
    return cmd


def staircase(levels, level=LEVEL):
    return profile([(level, np.broadcast_to(np.asarray(lv, float), (3,)) if np.ndim(lv) else (lv, 0, 0)) for lv in levels])


def trial(gait, cmd, dur, kw=None, ctrl_dt=CTRL_DT, mp4=None, still=None, hook=None, rec_kw=None, still_at=None,
          model_hook=None):
    """Stand SETTLE s under the stand gait, then run `gait` for `dur` s with command cmd(t - t0). Logs at every control tick
    the state, schedule, commanded and measured foot forces; at every physics step the joint power (own and MuJoCo's), the
    joint-damping dissipation and the mechanical energy. Returns a dict of arrays, times relative to t0."""
    m, d = sim.load()
    m.opt.enableflags |= mujoco.mjtEnableBit.mjENBL_ENERGY
    if model_hook:
        model_hook(m)
    sim.place_on_ground(m, d)
    c = L.Locomotion(m, L.gaits()['stand'], **(kw or {}))
    sim.run(m, d, c, SETTLE, ctrl_dt)
    t0 = d.time
    c.gait = shifted(gait, t0)
    b_mj = m.dof_damping[6:].copy()
    rows, steps = [], []
    # cumulative (J): positive work, |work|, MuJoCo work, damping loss, constraint work (contacts + friction loss), Euler
    # dissipation 1/2 dv^T M dv, signed work with dq_{k+1}, signed work with dq_k, positive work net of the MJCF damper
    acc = np.zeros(9)
    dq_prev = [d.qvel[6:].copy()]; v_prev = [d.qvel.copy()]
    M_k = np.zeros((m.nv, m.nv))

    def ctrl(m, d):
        t = d.time - t0
        c.cmd[:] = cmd(t)
        if hook:
            hook(c, t)
        tau = c(m, d)
        rows.append(np.concatenate([[t], d.qpos, d.qvel, c.stance, c.f.ravel(), sim.foot_forces(m, d).ravel(),
                                    tau, c.p_feet.ravel(), c.p_target.ravel(), c.cmd, [c.yaw_d], c.p_d]))
        return tau
    rec = None
    if mp4 and GL['ok']:
        m.mat_reflectance[:] = 0.0                                 # display only: no mirror image under the overlays
        rec = GaitRecorder(m, mp4, **(rec_kw or {})); rec.ctrl = c; GL['ok'] = rec.ok
        if not rec.ok:
            rec = None

    def on_step(m, d):
        # work in one semi-implicit Euler step is tau . dq_{k+1} dt (q_{k+1} = q_k + dt dq_{k+1}); MuJoCo's actuator power
        # uses the velocity at the start of the step, so the like-for-like check is tau . dq_k
        dq = d.qvel[6:]
        p_own = float(d.ctrl @ dq)
        p_own_k = float(d.ctrl @ dq_prev[0]); dq_prev[0] = dq.copy()
        p_mj = float(d.actuator_force @ d.actuator_velocity)
        mujoco.mj_fullM(m, d, M_k)                                  # d.qM is still the mass matrix at the start of the step
        dv = d.qvel - v_prev[0]; v_prev[0] = d.qvel.copy()
        acc[:] += m.opt.timestep * np.array([max(p_own, 0.0), abs(p_own), p_mj, float(b_mj @ dq ** 2),
                                             float(d.qfrc_constraint @ d.qvel), 0.5 * float(dv @ M_k @ dv) / m.opt.timestep,
                                             p_own, p_own_k, max(p_own - float(b_mj @ dq ** 2), 0.0)])
        steps.append([d.time - t0, *acc[:4], d.energy[0] + d.energy[1], p_own_k, p_mj, d.qpos[0], d.qpos[1], p_own,
                      *acc[4:]])
        if rec:
            rec(m, d)
            if still and still_at is not None and not taken and d.time - t0 >= still_at:
                rec.still(d, still); taken.append(1)
    taken = []
    if rec:
        with render_lock():
            sim.run(m, d, ctrl, dur, ctrl_dt, on_step)
            rec.close()
            if still and not taken:
                rec.still(d, still)
            rec.__exit__()
        GL['written'].append(str(mp4))
    else:
        sim.run(m, d, ctrl, dur, ctrl_dt, on_step)
    a = np.array(rows); s = np.array(steps)
    k, out = 0, {}
    for name, n in (('t', 1), ('qpos', 19), ('qvel', 18), ('stance', 4), ('f_cmd', 12), ('f_meas', 12), ('tau', 12),
                    ('p_feet', 12), ('p_target', 12), ('cmd', 3), ('yaw_d', 1), ('p_d', 3)):
        out[name] = a[:, k] if n == 1 else a[:, k:k + n]; k += n
    out['stance'] = out['stance'].astype(bool)
    for key in ('f_cmd', 'f_meas', 'p_feet', 'p_target'):
        out[key] = out[key].reshape(-1, 4, 3)
    R = np.array([quat_to_R(q[3:7]) for q in out['qpos']])
    out['rpy'] = np.degrees(np.c_[np.arctan2(R[:, 2, 1], R[:, 2, 2]), -np.arcsin(np.clip(R[:, 2, 0], -1, 1)),
                                  np.unwrap(np.arctan2(R[:, 1, 0], R[:, 0, 0]))])
    yaw = np.radians(out['rpy'][:, 2])
    v = out['qvel'][:, :3]
    out['v_h'] = np.c_[np.cos(yaw) * v[:, 0] + np.sin(yaw) * v[:, 1], -np.sin(yaw) * v[:, 0] + np.cos(yaw) * v[:, 1]]
    out['wz'] = np.einsum('kij,kj->ki', R, out['qvel'][:, 3:6])[:, 2]
    out['steps'] = s
    out.update(height=c.height, mass=c.mass, ctrl=c, t0=t0)
    return out


run = trial


def window(r, t1, t2):
    return (r['t'] >= t1) & (r['t'] < t2)


def metrics(r, t1, t2):
    """Means and oscillation of the base over [t1, t2): heading-frame velocity, yaw rate, height, roll, pitch; work and cost
    of transport from the physics-step energy integrals."""
    w = window(r, t1, t2)
    s = r['steps']; ws = (s[:, 0] >= t1) & (s[:, 0] < t2)
    i0, i1 = np.flatnonzero(ws)[[0, -1]]
    dist = float(np.hypot(s[i1, 8] - s[i0, 8], s[i1, 9] - s[i0, 9]))
    W = s[i1, 1:5] - s[i0, 1:5]
    mg = r['mass'] * G
    z, rp = r['qpos'][w, 2], r['rpy'][w]
    out = dict(vx=float(r['v_h'][w, 0].mean()), vy=float(r['v_h'][w, 1].mean()), wz=float(r['wz'][w].mean()),
               z_mean=float(z.mean()), z_std=float(z.std()), z_ptp=float(np.ptp(z)),
               roll_std=float(rp[:, 0].std()), pitch_std=float(rp[:, 1].std()),
               roll_ptp=float(np.ptp(rp[:, 0])), pitch_ptp=float(np.ptp(rp[:, 1])),
               dist=dist, work_pos=float(W[0]), work_abs=float(W[1]), work_mj=float(W[2]), damping_loss=float(W[3]),
               energy_change=float(s[i1, 5] - s[i0, 5]), duration=float(s[i1, 0] - s[i0, 0]),
               tau_sat_frac=float(np.mean(np.abs(r['tau'][w]) >= np.tile([23.7, 23.7, 45.43], 4) - 1e-9)))
    out['work_net'] = float(s[i1, 15] - s[i0, 15])          # positive part of (tau - b_mjcf dq) . dq, summed over joints
    out['cot_pos'] = out['work_pos'] / (mg * dist) if dist > 0.05 else None
    out['cot_net'] = out['work_net'] / (mg * dist) if dist > 0.05 else None
    out['cot_abs'] = out['work_abs'] / (mg * dist) if dist > 0.05 else None
    out['power_pos_W'] = out['work_pos'] / out['duration']
    out['damping_W'] = out['damping_loss'] / out['duration']
    return out


def force_errors(r, t1, t2):
    """Stance-foot forces, commanded against MuJoCo's: fz RMS over the whole stance and over its middle half, fx and fy RMS;
    scheduled against measured contact (fz > 1 N); mean fz on feet the schedule calls swing; peak measured fz."""
    w = window(r, t1, t2)
    st, fc, fm = r['stance'][w], r['f_cmd'][w], r['f_meas'][w]
    sched = [r['ctrl'].gait.state(t + r['t0']) for t in r['t'][w]]
    s_st = np.array([x[1] for x in sched]); s_sw = np.array([x[2] for x in sched])
    e = (fc - fm)[st]
    mid = st & (s_st > 0.25) & (s_st < 0.75)
    loaded = fm[:, :, 2] > 1.0
    deciles = [float(loaded[~st & (s_sw >= a) & (s_sw < a + 0.1)].mean()) if np.any(~st & (s_sw >= a) & (s_sw < a + 0.1))
               else None for a in np.arange(0, 1, 0.1)]
    return dict(swing_loaded_by_decile=deciles, stance_unloaded_frac_per_leg=[float(np.mean(~loaded[st[:, i], i]))
                                                                              for i in range(4)],
                net_fx_cmd_N=float(fc[:, :, 0].sum(1).mean()), net_fx_meas_N=float(fm[:, :, 0].sum(1).mean()),
                stance_fx_meas_N=float((fm[:, :, 0] * st).sum(1).mean()), swing_fx_meas_N=float((fm[:, :, 0] * ~st).sum(1).mean()),
                swing_fz_meas_sum_N=float((fm[:, :, 2] * ~st).sum(1).mean()),fz_rms_all=float(np.sqrt(np.mean(e[:, 2] ** 2))), fx_rms_all=float(np.sqrt(np.mean(e[:, 0] ** 2))),
                fy_rms_all=float(np.sqrt(np.mean(e[:, 1] ** 2))),
                fz_rms_mid=float(np.sqrt(np.mean(((fc - fm)[mid][:, 2]) ** 2))),
                contact_agreement=float(np.mean(st == (fm[:, :, 2] > 1.0))),
                swing_fz_mean=float(fm[~st][:, 2].mean()) if np.any(~st) else 0.0,
                fz_peak_meas=float(fm[:, :, 2].max()), fz_peak_cmd=float(fc[:, :, 2].max()))


def energy_budget(r, t1, t2):
    """Work-energy balance over [t1, t2) of the physics steps. In a semi-implicit Euler step every force F held over the step
    does work F . v_{k+1} dt, and the kinetic energy changes by v_bar^T M dv = F . v_{k+1} dt - 1/2 dv^T M dv, so
        W_motors(dq_{k+1}) = dE + damping loss + constraint loss + 1/2 sum dv^T M dv + residual.
    The residual tests the work integral that the CoT uses; the same balance with tau . dq_k shows what the wrong instant
    costs."""
    s = r['steps']; ws = np.flatnonzero((s[:, 0] >= t1) & (s[:, 0] < t2)); i0, i1 = ws[0], ws[-1]
    d_ = s[i1] - s[i0]
    W1, W0, dE, D, Cw, N = d_[13], d_[14], d_[5], d_[4], d_[11], d_[12]
    return dict(work_dq_next_J=float(W1), work_dq_start_J=float(W0), energy_change_J=float(dE), damping_loss_J=float(D),
                constraint_loss_J=float(-Cw), euler_dissipation_J=float(N),
                residual_dq_next_J=float(W1 - dE - D + Cw - N), residual_dq_start_J=float(W0 - dE - D + Cw - N),
                residual_dq_next_rel=float((W1 - dE - D + Cw - N) / W1), residual_dq_start_rel=float((W0 - dE - D + Cw - N) / W0))


def touchdown_timing(r, t1, leg=1):
    """Per scheduled touchdown of `leg` after t1: measured contact onset (fz > 1 N) relative to the schedule (positive =
    early), and the foot-centre height and vertical speed (FK, finite difference) at the last swing tick."""
    st, fz, t, pz = r['stance'][:, leg], r['f_meas'][:, leg, 2], r['t'], r['p_feet'][:, leg, 2]
    lead, z, vz = [], [], []
    for k in np.flatnonzero(~st[:-1] & st[1:]) + 1:
        if t[k] < t1 or k < 15 or k + 15 >= len(t):
            continue
        w = np.arange(k - 15, k + 15); on = w[fz[w] > 1.0]
        if len(on):
            lead.append(t[k] - t[on[0]])
        z.append(pz[k - 1]); vz.append((pz[k - 1] - pz[k - 2]) / (t[k - 1] - t[k - 2]))
    return dict(contact_lead_ms=1e3 * float(np.mean(lead)), foot_z_at_td_mm=1e3 * float(np.mean(z)),
                foot_vz_at_td_mps=float(np.mean(vz)), touchdowns=len(z))


def touchdown_trace(r, leg=1, ticks=range(-10, 40, 2)):
    """Average over the touchdowns of `leg` after 2 s of the tick-by-tick commanded and measured normal force of that foot,
    the foot height (FK point) and the base height, at `ticks` control ticks relative to the scheduled touchdown."""
    st, t = r['stance'][:, leg], r['t']
    ks = [k for k in np.flatnonzero(~st[:-1] & st[1:]) + 1 if t[k] > 2.0 and k + 40 < len(t) and k > 10]
    row = lambda a: [float(np.mean([a[k + j] for k in ks])) for j in ticks]
    return dict(tick=list(ticks), n=len(ks), ms_per_tick=1e3 * float(t[1] - t[0]), fz_cmd_N=row(r['f_cmd'][:, leg, 2]),
                fz_meas_N=row(r['f_meas'][:, leg, 2]), foot_z_mm=[1e3 * x for x in row(r['p_feet'][:, leg, 2])],
                base_z_mm=[1e3 * x for x in row(r['qpos'][:, 2])])


# ---- fundamental --------------------------------------------------------------------------------------------------------------

def scheduler_checks():
    G_ = L.gaits(); t = np.linspace(0, 12, 200001)[:-1]          # 10 walk and 30 trot cycles
    out, errs = {}, []
    for name in ('walk', 'trot'):
        g = G_[name]; S = g.state(t[:, None])[0]                         # (samples, 4), vectorised over time
        errs.append(np.abs(S.mean(0) - g.duty).max())
        out[f'{name}_feet_down_min'] = int(S.sum(1).min()); out[f'{name}_feet_down_max'] = int(S.sum(1).max())
        if name == 'trot':
            out['trot_pair_violations'] = int(np.sum((S[:, 0] != S[:, 3]) | (S[:, 1] != S[:, 2]) | (S[:, 0] == S[:, 1])))
        else:
            lift = [float(t[np.flatnonzero(np.diff(S[:, i].astype(int)) == -1)[0] + 1]) for i in range(4)]
            out['walk_liftoff_order'] = [LEGS[i] for i in np.argsort(lift)]
            out['walk_liftoff_times_s'] = lift
    out['gait_duty_err_max'] = float(max(errs))
    out['walk_min_feet_down'] = out['walk_feet_down_min']
    return out


def bezier_checks(rng, n=1000):
    e0 = e1 = 0.0
    s = np.linspace(0, 1, 101)
    for _ in range(n):
        deg = rng.integers(3, 8); P = rng.normal(size=(deg + 1, 3))
        ref = BPoly(P[:, None, :], [0, 1])
        e0 = max(e0, np.abs(L.bezier(P, s) - ref(s)).max())
        e1 = max(e1, np.abs(L.bezier(L.bezier_derivative(P), s) - ref.derivative()(s)).max())
    p0, pf, h, T = np.array([0.1, 0.15, 0.009]), np.array([0.25, 0.12, -0.01]), 0.07, 0.2
    P = L.swing_points(p0, pf, h)
    xy = L.bezier(P, s)[:, :2]
    mj = sim.min_jerk(p0[:2], pf[:2], 1.0)
    e_mj = np.abs(xy - np.array([mj(si) for si in s])).max()
    v_end = max(np.linalg.norm(L.swing_ref(p0, pf, h, x, T)[1]) for x in (0.0, 1.0))
    apex = L.bezier(P, 0.5)[0, 2] - (0.5 * (p0[2] + pf[2]) + h)
    sf = np.linspace(0, 1, 2001); zz = L.bezier(P, sf)[:, 2]; vv = L.bezier(L.bezier_derivative(P), sf) / T
    sp = np.linalg.norm(vv, axis=1)
    return dict(bezier_vs_scipy_max_m=float(e0), bezier_deriv_vs_scipy_max=float(e1), swing_xy_vs_minjerk_max_m=float(e_mj),
                swing_end_speed_max_mps=float(v_end), swing_apex_err_m=float(abs(apex)),
                example=dict(p0=p0.tolist(), pf=pf.tolist(), h=h, T_sw=T, z_max=float(zz.max()), s_at_z_max=float(sf[zz.argmax()]),
                             speed_max_mps=float(sp.max()), s_speed_max=float(sf[sp.argmax()])))


def lip_checks(h, T):
    w = L.lip_omega(h)
    errs = []
    for x0, v0, p in ((0.0, 0.5, 0.06), (0.02, -0.3, -0.01), (-0.05, 1.0, 0.1)):
        sol = solve_ivp(lambda t, y: [y[1], w ** 2 * (y[0] - p)], (0, T), [x0, v0], rtol=1e-12, atol=1e-14)
        xe, ve = L.lip_stance(x0, v0, p, h, T)
        errs.append(max(abs(sol.y[0, -1] - xe), abs(sol.y[1, -1] - ve)))
    n = L.lip_neutral_offset(h, T); K = L.lip_deadbeat_gain(h, T)
    neutral = max(abs(L.lip_stance(0.0, v, n * v, h, T)[1] - v) for v in (0.2, 0.5, 1.0))
    dead = max(abs(L.lip_stance(0.0, v, n * v + K * (v - vd), h, T)[1] - vd) for v, vd in ((0.5, 0.3), (0.2, 0.6), (1.0, 1.0)))
    k_r = 1 / w
    return dict(lip_closed_vs_ivp_max_m=float(max(errs)), lip_neutral_speed_change_max=float(neutral),
                lip_deadbeat_residual_max=float(dead), h=h, T_st=T, omega=float(w), neutral_offset_s=float(n),
                raibert_half_stance_s=T / 2, half_vs_neutral_rel=float((T / 2 - n) / n), deadbeat_gain_s=float(K),
                raibert_gain_s=float(k_r), factor_at_raibert_gain=float(1 - k_r * w * np.sinh(w * T)),
                stable_gain_max_s=float(2 * K))


def swing_bandwidth(c, m, d):
    """Effective mass of the FR foot, Lambda = (J M_leg^-1 J^T)^-1 from module 05's CRBA (armature included) and module 04's
    Jacobian, at the standing pose and 7 cm higher; checked against mj_fullM. Then omega = sqrt(K / m_z), zeta and a 1-DOF
    simulation of the PD foot following the Bezier z reference (4 ms zero-order hold), for each SWING_GAINS entry."""
    sim.place_on_ground(m, d); q = d.qpos.copy(); i, sl = 1, slice(9, 12)
    mujoco.mj_forward(m, d); M_mj = np.zeros((m.nv, m.nv)); mujoco.mj_fullM(m, d, M_mj)
    out = dict(crba_vs_mj_fullM_max=float(np.abs(c.T.crba(q) - M_mj).max()), armature_kgm2=float(c.T.armature[9]))
    leg = c.legs[i]
    for name, dz in (('stand', 0.0), ('raised_7cm', 0.07)):
        qq = q.copy()
        if dz:
            qq[7 + 3 * i: 10 + 3 * i] = leg.ik_closed_form(leg.fk(q[7 + 3 * i: 10 + 3 * i]) + [0, 0, dz])[0]
        Ml = c.T.crba(qq)[sl, sl]; J = leg.jacobian(qq[7 + 3 * i: 10 + 3 * i])
        Lam = np.linalg.inv(J @ np.linalg.solve(Ml, J.T))
        Lam0 = np.linalg.inv(J @ np.linalg.solve(Ml - out['armature_kgm2'] * np.eye(3), J.T))
        out[name] = dict(q=qq[10:13].tolist(), M_leg_diag=np.diag(Ml).tolist(), Lambda=Lam.tolist(),
                         Lambda_eig_kg=np.linalg.eigvalsh(Lam).tolist(), m_z_kg=float(1 / np.linalg.inv(Lam)[2, 2]),
                         m_z_no_armature_kg=float(1 / np.linalg.inv(Lam0)[2, 2]))
    mz = out['stand']['m_z_kg']
    T_sw, z0 = L.gaits()['trot'].period * 0.5, 0.009
    gains = {}
    for name, (K, D) in SWING_GAINS.items():
        w = np.sqrt(K / mz); ze = D / (2 * np.sqrt(K * mz)); g = dict(K=K, D=D, omega=float(w), zeta=float(ze),
                                                                      tau_decay_ms=1e3 / (ze * w))
        for z_td in (0.009, 0.0, -0.01):
            z, v, t, F, tc, vc, dt = z0, 0.0, 0.0, 0.0, None, None, 2e-4
            p0, pf = np.array([0, 0, z0]), np.array([0, 0, z_td])
            for k in range(round(T_sw / dt)):
                if k % round(CTRL_DT / dt) == 0:
                    pr, vr = L.swing_ref(p0, pf, 0.07, t / T_sw, T_sw); F = K * (pr[2] - z) + D * (vr[2] - v)
                v += F / mz * dt; z += v * dt; t += dt
                if tc is None and t > 0.5 * T_sw and z <= 0.022:               # foot sphere radius: first contact
                    tc, vc = t, v
            g[f'z_td {1e3 * z_td:+.0f} mm'] = dict(contact_lead_ms=1e3 * (T_sw - tc), vz_at_contact_mps=float(vc),
                                                  z_end_mm=1e3 * z, vz_end_mps=float(v))
        gains[name] = g
    out['gains'] = gains
    return out


def stand_trial():
    r = run(L.gaits()['stand'], lambda t: np.zeros(3), 2.0)
    w = window(r, 0.5, 2.0)
    tilt = np.hypot(r['rpy'][w, 0], r['rpy'][w, 1]).max()
    return dict(stand_height_err_m=float(abs(r['qpos'][w, 2].mean() - r['height'])), stand_tilt_max_deg=float(tilt),
                height_target_m=r['height'], height_mean_m=float(r['qpos'][w, 2].mean()),
                foot_z_mean_m=float(r['p_feet'][w, :, 2].mean()))


def lift_gait():
    """FL swings once for T_sw seconds starting at t_lift; the other legs stay down. The period is long enough that the
    swing does not repeat within the trial."""
    P = 20.0
    duty = np.ones(4); duty[LIFT['leg']] = 1 - LIFT['T_sw'] / P
    off = np.zeros(4); off[LIFT['leg']] = duty[LIFT['leg']] - LIFT['t_lift'] / P
    return L.Gait('lift', P, duty, off)


def lift_trial(mp4=None, still=None):
    """Shift the CoM toward the centroid of the other three feet, lift FL to 8 cm on a Bezier swing, put it down, shift
    back."""
    others = [k for k in range(4) if k != LIFT['leg']]
    shift = {}

    def hook(c, t):
        if 'xy' not in shift:
            centroid = c.r_nom[others, :2].mean(0)
            shift['xy'] = LIFT['shift'] * centroid / np.linalg.norm(centroid)
        t_back = LIFT['t_lift'] + LIFT['T_sw'] + 0.3
        s = np.clip(t / LIFT['t_shift'], 0, 1) - np.clip((t - t_back) / LIFT['t_shift'], 0, 1)
        c.xy_offset = (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5) * shift['xy']
        c.h_sw = LIFT['h']
    dur = LIFT['t_lift'] + LIFT['T_sw'] + 0.3 + LIFT['t_shift'] + 0.5
    r = run(lift_gait(), lambda t: np.zeros(3), dur, kw=dict(z_td=LIFT['z_td']), hook=hook, mp4=mp4, still=still,
            rec_kw=dict(distance=1.1, azimuth=150, elevation=-15), still_at=LIFT['t_lift'] + 0.5 * LIFT['T_sw'])
    i = LIFT['leg']
    sw = ~r['stance'][:, i]
    k_sw = np.flatnonzero(sw)
    z0 = r['p_feet'][k_sw[0] - 1, i, 2]
    apex = 0.5 * (z0 + r['ctrl'].z_td) + LIFT['h']                  # swing_points: apex h above the mean end height
    z_peak = float(r['p_feet'][sw, i, 2].max()); rise = z_peak - float(z0)
    ts = r['t'][sw]
    mid = sw & (r['t'] > ts[0] + 0.1 * LIFT['T_sw']) & (r['t'] < ts[-1] - 0.1 * LIFT['T_sw'])
    T = r['ctrl'].T
    marg = [B.margin(B.com(T, r['qpos'][k]), B.hull(r['p_feet'][k, others])) for k in k_sw]
    marg_before = B.margin(B.com(T, r['qpos'][0]), B.hull(r['p_feet'][0, others]))
    w0 = r['t'] < LIFT['t_lift']
    r['margin'] = (r['t'][k_sw], np.array(marg))
    out = dict(lift_height_err_m=abs(z_peak - apex), lift_peak_z_m=z_peak, lift_apex_ref_m=apex, lift_rise_m=rise, lift_margin_min_m=float(min(marg)),
               lift_margin_unshifted_m=float(marg_before),
               lift_tilt_max_deg=float(np.hypot(r['rpy'][:, 0], r['rpy'][:, 1]).max()),
               lift_swing_force_max_N=float(np.linalg.norm(r['f_meas'][mid, i], axis=1).max()),
               lift_loads_before_N=r['f_meas'][w0][-1, :, 2].tolist(),
               lift_loads_up_N=r['f_meas'][mid][len(r['t'][mid]) // 2, :, 2].tolist(),
               lift_place_err_m=float(np.linalg.norm(r['p_feet'][k_sw[-1] + 5, i, :2] - r['p_target'][k_sw[-1], i, :2])))
    return out, r


# ---- intermediate -------------------------------------------------------------------------------------------------------------

def walk_trial(mp4=None, still=None, dur=7.0, kw=None):
    r = run(L.gaits()['walk'], staircase([0.15], level=dur), dur, kw=kw, mp4=mp4, still=still, still_at=4.45)
    m = metrics(r, 2.0, dur)
    w = window(r, 2.0, dur)
    down = (r['f_meas'][w, :, 2] > 1.0).sum(1)
    return dict(walk_speed_err_rel=abs(m['vx'] - 0.15) / 0.15, walk_three_down_frac=float(np.mean(down >= 3)),
                walk_metrics=m, walk_forces=force_errors(r, 2.0, dur)), r


def trot_place_trial():
    r = run(L.gaits()['trot'], lambda t: np.zeros(3), 4.0)
    m = metrics(r, 0.5, 4.0)
    drift = float(np.linalg.norm(r['qpos'][-1, :2] - r['qpos'][0, :2]))
    return dict(trot_place_drift_m=drift, trot_place_height_std_m=m['z_std'],
                trot_place_tilt_std_deg=max(m['roll_std'], m['pitch_std']), trot_place_metrics=m,
                trot_place_forces=force_errors(r, 0.5, 4.0)), r


def trot_trial(mp4=None, still=None, ctrl_dt=CTRL_DT, dur=8.0, kw=None):
    r = run(L.gaits()['trot'], staircase([0.5], level=dur), dur, kw=kw, ctrl_dt=ctrl_dt, mp4=mp4, still=still, still_at=5.1)
    return r


# ---- advanced ----------------------------------------------------------------------------------------------------------------

def band_excess(cmd, got):
    return abs(got - cmd) - (TRACK_TOL[0] + TRACK_TOL[1] * abs(cmd))


def sweep(levels, mp4=None, level=LEVEL, win=WINDOW):
    lv = [np.broadcast_to(np.asarray(x, float), (3,)) if np.ndim(x) else np.array([x, 0, 0.0]) for x in levels]
    r = run(L.gaits()['trot'], staircase(lv, level), level * len(lv), mp4=mp4)
    rows = []
    for k, c in enumerate(lv):
        t2 = (k + 1) * level; t1 = t2 - win
        m = metrics(r, t1, t2)
        w = window(r, t1, t2)
        e_xy = np.linalg.norm(r['p_d'][w, :2] - r['qpos'][w, :2], axis=1)
        m['pos_clamp_frac'] = float(np.mean(e_xy >= r['ctrl'].e_max - 1e-6))
        m['cmd'] = c.tolist()
        m['forces'] = force_errors(r, t1, t2)
        rows.append(m)
    return rows, r


def turn_trial(mp4=None, still=None, arc=8.0):
    """In-place 90 degree turn at 0.8 rad/s, 1.5 s still, then an arc at 0.4 m/s and 0.5 rad/s (radius 0.8 m) for `arc` s,
    the circle fitted from 2 s into the arc to its end."""
    T_turn = np.pi / 2 / 0.8
    segs = [(T_turn, (0, 0, 0.8)), (1.5, (0, 0, 0)), (arc, (0.4, 0, 0.5)), (1.0, (0, 0, 0))]
    dur = sum(s_[0] for s_ in segs)
    r = run(L.gaits()['trot'], profile(segs), dur, mp4=mp4, still=still,
            rec_kw=dict(distance=2.2, azimuth=90, elevation=-50))
    k = np.flatnonzero(r['t'] < T_turn + 1.5)[-1]
    yaw_end = r['rpy'][k, 2]
    t1, t2 = T_turn + 1.5 + 2.0, T_turn + 1.5 + arc
    w = window(r, t1, t2)
    x, y = r['qpos'][w, 0], r['qpos'][w, 1]
    A = np.c_[2 * x, 2 * y, np.ones_like(x)]                       # Kasa circle fit: x^2 + y^2 = 2 a x + 2 b y + c
    a_, b_, c_ = np.linalg.lstsq(A, x ** 2 + y ** 2, rcond=None)[0]
    radius = float(np.sqrt(c_ + a_ ** 2 + b_ ** 2))
    m = metrics(r, t1, t2)
    r['circle'] = (a_, b_, radius)
    return dict(turn90_final_err_deg=float(abs(yaw_end - 90.0)), turn90_yaw_end_deg=float(yaw_end),
                turn90_yaw_d_end_deg=float(np.degrees(r['yaw_d'][k])), arc_radius_m=radius, arc_radius_ref_m=0.4 / 0.5,
                arc_radius_err_rel=abs(radius - 0.8) / 0.8, arc_metrics=m), r


def ablations():
    out = {}
    for name, kw in ABLATIONS.items():
        r = run(L.gaits()['trot'], staircase([0.8], level=5.0), 5.0, kw=kw)
        m = metrics(r, 2.0, 5.0); m['forces'] = force_errors(r, 2.0, 5.0)
        stp = r['p_feet'][window(r, 2.0, 5.0)]
        base = r['qpos'][window(r, 2.0, 5.0), :3]
        st = r['stance'][window(r, 2.0, 5.0)]
        yaw = np.radians(r['rpy'][window(r, 2.0, 5.0), 2])
        rel = stp[:, :, 0] - base[:, None, 0]                       # foot x relative to the base (heading ~ 0)
        m['stance_foot_x_range_m'] = [float(rel[st].min()), float(rel[st].max())]
        m['yaw_drift_deg'] = float(np.degrees(yaw[-1] - yaw[0]))
        out[name] = m
        print(f'  ablation {name}: vx {m["vx"]:.3f}, roll ptp {m["roll_ptp"]:.2f} deg, fx rms {m["forces"]["fx_rms_all"]:.1f} N')
    return out


def windup_trials(names=None):
    """Forward staircase WINDUP_LEVELS (2.5 s per level, last 1.5 s measured) with each position-clip setting (all of
    WINDUP, or the ones named): speed, mean and max |p_d - p| (horizontal), the slope of |p_d - p| over the window
    (growing = windup), roll, torque saturation."""
    out = {}
    for name, kw in WINDUP.items():
        if names is not None and name not in names:
            continue
        qp = []                                  # (time of the tick, QP inputs) logged by the hook one tick later

        def hook(c, t, qp=qp):
            if hasattr(c, 'qp') and c.t_last is not None:
                qp.append((c.t_last, (c.qp, c.stance.copy())))
        r = run(L.gaits()['trot'], staircase(WINDUP_LEVELS), LEVEL * len(WINDUP_LEVELS), kw=kw, hook=hook)
        rows = []
        for k, v in enumerate(WINDUP_LEVELS):
            t2 = (k + 1) * LEVEL; t1 = t2 - WINDOW; w = window(r, t1, t2)
            d_xy = r['p_d'][w, :2] - r['qpos'][w, :2]
            e = np.linalg.norm(d_xy, axis=1); mm = metrics(r, t1, t2)
            yd = r['yaw_d'][w]                   # position error along the commanded heading
            e_fwd = np.cos(yd) * d_xy[:, 0] + np.sin(yd) * d_xy[:, 1]
            row = dict(cmd=v, vx=mm['vx'], err_mean_m=float(e.mean()), err_max_m=float(e.max()),
                       err_slope_mps=float(np.polyfit(r['t'][w], e, 1)[0]), roll_ptp=mm['roll_ptp'],
                       tau_sat_frac=mm['tau_sat_frac'], pos_term_fx_N=float(r['mass'] * r['ctrl'].kp[0] * e_fwd.mean()),
                       forces=force_errors(r, t1, t2))
            if abs(v - 0.6) < 1e-9 and k == 2:
                row['qp_budget'] = qp_force_budget([x for tq, x in qp if t1 <= tq - r['t0'] < t2], r['ctrl'])
            rows.append(row)
        out[name] = rows
        print('  windup ' + name + ': ' + ', '.join(f"{x['cmd']}->{x['vx']:.3f}" for x in rows))
    return out


D_FX = 3.0                         # N, request step for the marginal gain of the stance QP


def nominal_feet(c):
    """Feet (ground level) and CoM at the standing pose of the controller's model."""
    m, d = sim.load(); sim.place_on_ground(m, d)
    P = d.qpos[:3] + c.r_nom; P[:, 2] = 0.0
    return P, B.com(c.T, d.qpos)


def qp_force_budget(log, c):
    """Where the forward force goes inside the stance QP. For each logged tick (Aw, w, Aineq, bineq) the QP is re-solved
    with: the logged inputs (must equal the run); friction rows only (torque limits off); the moment request set to zero;
    moment and lateral force set to zero; and the same reduced wrench on the nominal-pose feet of that diagonal. Means of the
    asked F_x and of the net fx of each solution, in the window. The steps are taken in this order and are order dependent.
    Marginal gain: the QP as run and the moment-free QP re-solved with the asked F_x raised by D_FX; the slope
    (mean fx(w + D_FX) - mean fx(w)) / D_FX is what one more newton of request buys, against the average ratio fx / F_x."""
    P0, c0 = nominal_feet(c)
    fx = lambda f: float(f.reshape(-1, 3)[:, 0].sum())
    keys = ('asked_Fx_N', 'asked_My_Nm', 'qp_N', 'friction_only_N', 'moment_zero_N', 'moment_lateral_zero_N',
            'nominal_feet_N', 'line_offset_m', 'n_feet', 'qp_plus_dF_N', 'moment_zero_plus_dF_N')
    e0 = np.eye(6)[0] * D_FX
    acc = {k: [] for k in keys}
    for (Aw, w, A, b), stance in log:
        st = np.flatnonzero(stance); n = len(st)
        Af, bf = B.friction_rows(n, c.mu, c.fz_max)
        sol = lambda Aw_, w_, A_=Af, b_=bf: fx(B.solve_grf(Aw_, w_, A_, b_, c.S, c.alpha)[0])
        w0 = w.copy(); w0[3:] = 0.0                        # no moment request
        w1 = w0.copy(); w1[1] = 0.0                        # and no lateral force request
        acc['asked_Fx_N'].append(w[0]); acc['asked_My_Nm'].append(w[4]); acc['n_feet'].append(n)
        acc['qp_N'].append(sol(Aw, w, A, b)); acc['friction_only_N'].append(sol(Aw, w))
        acc['moment_zero_N'].append(sol(Aw, w0, A, b)); acc['moment_lateral_zero_N'].append(sol(Aw, w1, A, b))
        acc['nominal_feet_N'].append(sol(B.wrench_matrix(P0[st], c0), w1))
        acc['qp_plus_dF_N'].append(sol(Aw, w + e0, A, b)); acc['moment_zero_plus_dF_N'].append(sol(Aw, w0 + e0, A, b))
        if n == 2:                                         # distance of the CoM from the line through the two feet
            r = np.array([[Aw[5, 3 * j + 1], -Aw[5, 3 * j]] for j in range(2)])   # foot - CoM (xy) from the skew rows
            u = (r[1] - r[0]) / np.linalg.norm(r[1] - r[0])
            acc['line_offset_m'].append(abs(u[0] * r[0, 1] - u[1] * r[0, 0]))
    out = {k: float(np.mean(v)) for k, v in acc.items()}
    out['ticks'] = len(log); out['dF_N'] = D_FX
    out['marginal_N_per_N'] = (out['qp_plus_dF_N'] - out['qp_N']) / D_FX
    out['marginal_moment_zero_N_per_N'] = (out['moment_zero_plus_dF_N'] - out['moment_zero_N']) / D_FX
    out['fixed_offset_N'] = out['marginal_N_per_N'] * out['asked_Fx_N'] - out['qp_N']   # the part that does not scale
    return out


def diagonal_qp_check(Fx):
    """Module 08's QP (the controller's weights, friction rows) on the nominal-pose feet, asked for F_x forward plus the
    weight and no moment: one diagonal pair, the other, and all four feet. With two feet the QP cannot make the moment
    about their line, so it gives up forward force; Theory derives the ratio 1 - s h^2 u_y^2 / (1 + s h^2)."""
    m, d = sim.load(); c = L.Locomotion(m, L.gaits()['trot'])
    P0, c0 = nominal_feet(c)
    out = dict(asked_Fx_N=float(Fx), h_m=float(c0[2]), s_moment=float(c.S[3, 3]))
    for name, st in (('FL-RR', [0, 3]), ('FR-RL', [1, 2]), ('four feet', [0, 1, 2, 3])):
        Aw = B.wrench_matrix(P0[st], c0); w = np.r_[Fx, 0.0, c.mass * G, 0.0, 0.0, 0.0]
        Ai, bi = B.friction_rows(len(st), c.mu, c.fz_max)
        f = B.solve_grf(Aw, w, Ai, bi, c.S, c.alpha)[0]
        row = dict(fx_N=float(f.reshape(-1, 3)[:, 0].sum()), fy_N=float(f.reshape(-1, 3)[:, 1].sum()),
                   moment_residual_Nm=(Aw @ f - w)[3:].tolist())
        row['ratio'] = row['fx_N'] / Fx
        if len(st) == 2:
            u = (P0[st[1], :2] - P0[st[0], :2]); u = u / np.linalg.norm(u); h, s = c0[2], c.S[3, 3]
            row.update(u=u.tolist(), ratio_closed_form=float(1 - s * h ** 2 * u[1] ** 2 / (1 + s * h ** 2)))
            # the closed form assumes the CoM on the foot line and no regularisation: remove the two one at a time
            c_line = np.r_[0.5 * (P0[st[0], :2] + P0[st[1], :2]), c0[2]]
            for key, cc, al in (('ratio_com_on_line', c_line, c.alpha), ('ratio_alpha_0', c0, 0.0),
                                ('ratio_com_on_line_alpha_0', c_line, 0.0)):
                f_ = B.solve_grf(B.wrench_matrix(P0[st], cc), w, Ai, bi, c.S, al)[0]
                row[key] = float(f_.reshape(-1, 3)[:, 0].sum() / Fx)
        out[name] = row
    return out


def point_feet(m):
    """Feet as point contacts: condim 3 (normal + 2 tangential) instead of the MJCF's 6 (adds torsional and rolling
    friction, 0.02 and 0.01 m), so a foot can no longer carry a moment."""
    m.geom_condim[sim.index(m).feet] = 3


def contact_model_trials():
    """Trot in place and at 0.6 m/s with the MJCF feet (condim 6) and with point feet (condim 3)."""
    out = {}
    for name, hook in (('condim 6 (MJCF)', None), ('condim 3 (point)', point_feet)):
        for v in (0.0, 0.6):
            r = run(L.gaits()['trot'], staircase([v], level=4.5), 4.5, model_hook=hook)
            m = metrics(r, 1.5, 4.5); m['forces'] = force_errors(r, 1.5, 4.5)
            out[f'{name}, {v} m/s'] = m
            print(f'  {name} {v} m/s: roll ptp {m["roll_ptp"]:.2f} deg, pitch ptp {m["pitch_ptp"]:.2f}, vx {m["vx"]:.3f}')
    return out


def touchdown_sweep():
    """Each TOUCHDOWN variant trotting in place and at 0.5 m/s, 3.5 s, measured over [1, 3.5) s. Returns
    {speed: {variant: metrics}} and the FR normal-force traces of the in-place runs."""
    out, traces = {}, {}
    for v in TOUCHDOWN_SPEEDS:
        key = f'{v} m/s'; out[key] = {}
        for name, kw in TOUCHDOWN.items():
            r = run(L.gaits()['trot'], staircase([v], level=3.5) if v else (lambda t: np.zeros(3)), 3.5, kw=kw)
            f = force_errors(r, 1.0, 3.5); m = metrics(r, 1.0, 3.5)
            f.update(z_mean=m['z_mean'], height_target=r['height'], roll_std=m['roll_std'], vx=m['vx'],
                     **touchdown_timing(r, 1.0))
            out[key][name] = f
            if not v:
                w = window(r, 2.0, 3.2)
                traces[name] = (r['t'][w], r['f_cmd'][w, 1, 2], r['f_meas'][w, 1, 2], r['stance'][w, 1])
            print(f'  touchdown {key} {name}: fz rms {f["fz_rms_all"]:.1f} N, mid {f["fz_rms_mid"]:.1f} N, '
                  f'agreement {f["contact_agreement"]:.3f}, contact lead {f["contact_lead_ms"]:.1f} ms')
    return out, traces


# ---- figures -----------------------------------------------------------------------------------------------------------------

def fig_block():
    fig, ax = fs.diagram(7.8, 3.6, (0, 10.2), (0, 4.7))
    fs.box(ax, (0.1, 3.2), 1.7, 0.8, 'command\n$v_x, v_y, \\omega_z$', color=C['plan'])
    fs.box(ax, (2.4, 3.2), 2.0, 0.8, 'gait scheduler\n$\\phi_i, \\beta$, stance mask')
    fs.box(ax, (2.4, 1.8), 2.0, 0.9, 'body PD (wrench)\n$F, M$ on the CoM')
    fs.box(ax, (5.0, 3.2), 2.2, 0.8, 'Raibert foothold\n+ Bezier swing')
    fs.box(ax, (5.0, 1.8), 2.2, 0.9, 'GRF QP (module 08)\nfriction, torque limits')
    fs.box(ax, (7.8, 3.2), 2.35, 0.8, 'swing legs\n$g_j + J^T(K_{sw} e + D_{sw} \\dot e) + b\\dot q$', fontsize=7.5)
    fs.box(ax, (7.8, 1.8), 2.35, 0.9, 'stance legs\n$g_j - J^T f + b\\dot q$', fontsize=7.5)
    fs.box(ax, (5.0, 0.2), 5.15, 0.8, 'MuJoCo Go2: 12 torques, 2 ms step   →   state $(q, \\dot q)$', color=C['gt'])
    fs.arrow(ax, (1.8, 3.6), (2.4, 3.6)); fs.arrow(ax, (1.0, 3.2), (2.4, 2.25))
    fs.arrow(ax, (4.4, 3.6), (5.0, 3.6), '$s_{sw}$', offset=(0, 2), fontsize=8)
    fs.arrow(ax, (4.1, 3.2), (5.6, 2.7), 'mask', offset=(10, -2), fontsize=8)     # which feet the QP may use
    ax.plot([3.4, 3.4, 8.97], [4.0, 4.4, 4.4], color=C['ink'], lw=1.2)              # which legs swing
    fs.arrow(ax, (8.97, 4.4), (8.97, 4.0)); ax.text(6.2, 4.47, 'mask', fontsize=8, ha='center')
    fs.arrow(ax, (4.4, 2.25), (5.0, 2.25)); fs.arrow(ax, (7.2, 3.6), (7.8, 3.6)); fs.arrow(ax, (7.2, 2.25), (7.8, 2.25))
    fs.arrow(ax, (8.97, 3.2), (8.97, 2.7), color=C['muted']); fs.arrow(ax, (8.97, 1.8), (8.97, 1.0))
    fs.arrow(ax, (5.0, 0.6), (3.4, 0.6), color=C['gt']); fs.arrow(ax, (3.4, 0.6), (3.4, 1.8), color=C['gt'])
    ax.text(3.5, 1.2, 'state read from\nthe simulator\n(module 11: estimate)', color=C['muted'], fontsize=8)
    ax.text(9.07, 2.95, 'sum', color=C['muted'], fontsize=8)
    fs.save(fig, FIG / 'block_diagram')


def fig_gait(walk, trot):
    G_ = L.gaits()
    fig, axs = plt.subplots(2, 1, figsize=(7.4, 4.6))
    for ax, name, r in ((axs[0], 'walk', walk), (axs[1], 'trot', trot)):
        g = G_[name]; T2 = 2 * g.period
        t = np.linspace(0, T2, 2001)
        S = np.array([g.state(ti)[0] for ti in t])
        t_s = np.ceil(3.0 / g.period) * g.period            # a cycle start of the trial's shifted gait (phase = plan at 0)
        w = (r['t'] >= t_s - 1e-9) & (r['t'] < t_s + T2)
        tm = r['t'][w] - t_s
        Mz = r['f_meas'][w, :, 2] > 1.0
        for i, leg in enumerate(LEGS):
            y = 3 - i
            for mask, tt, y0, col in ((S[:, i], t, y + 0.08, C['plan']), (Mz[:, i], tm, y - 0.44, C['gt'])):
                on = np.flatnonzero(np.diff(np.r_[0, mask.astype(int), 0]))
                for a_, b_ in zip(on[::2], on[1::2]):
                    ax.add_patch(plt.Rectangle((tt[a_], y0), tt[min(b_, len(tt) - 1)] - tt[a_], 0.36, fc=col, ec='none'))
        ax.set_yticks([3, 2, 1, 0]); ax.set_yticklabels(LEGS); ax.set_xlim(0, T2); ax.set_ylim(-0.6, 3.6)
        ax.grid(axis='y', visible=False)
        where = 'at 0.15 m/s' if name == 'walk' else 'in place'
        ax.set_title(f'{name} {where}: period {g.period:.1f} s, duty {g.duty[0]:.2f}; amber = scheduled stance, '
                     'grey = MuJoCo contact (fz > 1 N)', fontsize=8.5)
    axs[1].set_xlabel('time in cycle (s)')
    fs.save(fig, FIG / 'gait_diagram')


def fig_swing_lip(bz, lip):
    ex = bz['example']
    P = L.swing_points(np.array(ex['p0']), np.array(ex['pf']), ex['h'])
    s = np.linspace(0, 1, 201); X = L.bezier(P, s); V = L.bezier(L.bezier_derivative(P), s) / ex['T_sw']
    fig, axs = plt.subplots(1, 3, figsize=(9.6, 3.2))
    ax = axs[0]
    ax.plot(P[:, 0], P[:, 2], 'o--', color=C['muted'], lw=0.8, label='control points')
    ax.plot(X[:, 0], X[:, 2], color=C['plan'], label='swing reference')
    ax.axhline(0, color=C['gt'], lw=0.8)
    ax.set_xlabel('x (m)'); ax.set_ylabel('z (m)'); ax.set_title('degree-5 swing curve'); ax.legend(loc='upper left')
    ax = axs[1]
    ax.plot(s, V[:, 0], color=C['plan'], label='$\\dot x$'); ax.plot(s, V[:, 2], color=C['plan'], ls='--', label='$\\dot z$')
    ax.set_xlabel('swing progress s'); ax.set_ylabel('velocity (m/s)'); ax.set_title(f'speeds, $T_{{sw}}$ = {ex["T_sw"]} s')
    ax.legend()
    ax = axs[2]
    K = np.linspace(0, 0.25, 300); w, T = lip['omega'], lip['T_st']
    ax.plot(K, 1 - K * w * np.sinh(w * T), color=C['ink'])                    # model, not a measurement
    ax.axhline(1, color=C['grid']); ax.axhline(-1, color=C['bad'], lw=0.8); ax.axhline(0, color=C['muted'], lw=0.6)
    for k_, txt, col in ((lip['deadbeat_gain_s'], 'deadbeat', C['good']), (lip['raibert_gain_s'], '$\\sqrt{h/g}$', C['plan']),
                         (lip['stable_gain_max_s'], 'unstable beyond', C['bad'])):
        ax.axvline(k_, color=col, lw=0.8, ls='--'); ax.text(k_, -1.3, txt + ' ', color=col, fontsize=8, rotation=90, va='bottom', ha='right')
    ax.set_xlabel('foothold gain K (s)'); ax.set_ylabel('error after one stance / before')
    ax.set_title(f'LIP step map, h = {lip["h"]:.3f} m, T = {T} s')
    fs.save(fig, FIG / 'swing_and_lip')


def fig_tracking(rows_vx, r_vx, rows_o):
    fig, axs = plt.subplots(1, 3, figsize=(10.4, 3.3), gridspec_kw=dict(width_ratios=[1.6, 1, 1]))
    ax = axs[0]
    ax.plot(r_vx['t'], r_vx['cmd'][:, 0], color=C['plan'], label='commanded')
    ax.plot(r_vx['t'], r_vx['v_h'][:, 0], color=C['gt'], lw=0.7, label='MuJoCo base speed')
    for k in range(len(VX_LEVELS)):
        ax.axvspan((k + 1) * LEVEL - WINDOW, (k + 1) * LEVEL, color=C['fill'], zorder=0)
    ax.set_xlabel('time (s)'); ax.set_ylabel('forward speed (m/s)'); ax.set_title('forward staircase, grey = averaging window')
    ax.legend(loc='upper left')
    ax = axs[1]
    cmd = np.array([r['cmd'] for r in rows_vx + rows_o]); got = np.array([[r['vx'], r['vy'], r['wz']] for r in rows_vx + rows_o])
    lin = np.linspace(-0.5, 1.6, 10)
    ax.fill_between(lin, lin - TRACK_TOL[0] - TRACK_TOL[1] * abs(lin), lin + TRACK_TOL[0] + TRACK_TOL[1] * abs(lin),
                    color=C['fill'], label='acceptance band')
    ax.plot(lin, lin, color=C['plan'], lw=0.8)
    sel = np.abs(cmd[:, 0]) > 0
    ax.plot(cmd[sel, 0], got[sel, 0], 'o', color=C['gt'], label='$v_x$')
    sel = np.abs(cmd[:, 1]) > 0
    ax.plot(cmd[sel, 1], got[sel, 1], 's', mfc='none', color=C['gt'], label='$v_y$')
    ax.set_xlabel('commanded (m/s)'); ax.set_ylabel('achieved (m/s)'); ax.set_title('linear velocity'); ax.legend(loc='upper left')
    ax = axs[2]
    sel = np.abs(cmd[:, 2]) > 0
    lin = np.linspace(-1.7, 1.7, 10)
    ax.fill_between(lin, lin - 0.1, lin + 0.1, color=C['fill'], label='±0.1 rad/s')
    ax.plot(lin, lin, color=C['plan'], lw=0.8); ax.plot(cmd[sel, 2], got[sel, 2], 'o', color=C['gt'])
    ax.set_xlabel('commanded (rad/s)'); ax.set_ylabel('achieved (rad/s)'); ax.set_title('yaw rate'); ax.legend(loc='upper left')
    fs.save(fig, FIG / 'velocity_tracking')


def fig_osc_cot(rows_vx):
    v = np.array([r['vx'] for r in rows_vx])
    fig, axs = plt.subplots(1, 3, figsize=(10.0, 3.1))
    axs[0].plot(v, [1e3 * r['z_ptp'] for r in rows_vx], 'o-', color=C['gt'])
    axs[0].set_xlabel('achieved speed (m/s)'); axs[0].set_ylabel('peak-to-peak (mm)'); axs[0].set_title('base height')
    axs[1].plot(v, [r['roll_ptp'] for r in rows_vx], 'o-', color=C['gt'], label='roll')
    axs[1].plot(v, [r['pitch_ptp'] for r in rows_vx], 's--', mfc='none', color=C['gt'], label='pitch')
    axs[1].set_xlabel('achieved speed (m/s)'); axs[1].set_ylabel('peak-to-peak (deg)'); axs[1].set_title('attitude'); axs[1].legend()
    mg = rows_vx[0]['_mg']
    cot = np.array([r['cot_pos'] for r in rows_vx]); dmp = np.array([r['damping_loss'] / (mg * r['dist']) for r in rows_vx])
    net = np.array([r['cot_net'] for r in rows_vx])
    axs[2].plot(v, net, 'o-', color=C['gt'], label='net of the MJCF damper (checked)')
    axs[2].plot(v, cot, 's-', mfc='none', color=C['gt'], label='actuator work, damper cancelled')
    axs[2].plot(v, dmp, '^--', color=C['muted'], label='of which joint damping')
    axs[2].set_xlabel('achieved speed (m/s)'); axs[2].set_ylabel('cost of transport (-)'); axs[2].set_title('energy per weight and distance')
    axs[2].set_ylim(bottom=0); axs[2].legend()
    fs.save(fig, FIG / 'oscillation_cot')


def fig_forces(td, traces):
    fig, axs = plt.subplots(1, 4, figsize=(13.6, 3.3), gridspec_kw=dict(width_ratios=[1.2, 1.2, 1.2, 1]))
    place = td['0.0 m/s']
    for ax, name in ((axs[0], 'soft swing, z_td = 0'), (axs[1], 'z_td = -10 mm (previous default)'), (axs[2], 'z_td = -10 mm (default)')):
        t, fc, fm, st = traces[name]
        ax.plot(t, fc, color=C['plan'], label='commanded (QP)'); ax.plot(t, fm, color=C['gt'], lw=0.9, label='MuJoCo contact')
        ax.set_xlabel('time (s)'); ax.set_ylabel('FR normal force (N)'); ax.set_ylim(-5, 300)
        ax.set_title(f'trot in place, {name}\nfz RMS {place[name]["fz_rms_all"]:.1f} N, peak {place[name]["fz_peak_meas"]:.0f} N',
                     fontsize=8.5)
    axs[0].legend(loc='upper right', fontsize=7.5)
    ax = axs[3]; mv = td['0.5 m/s']
    ax.fill_between([0, 15.0], 0.90, 1.0, color=C['fill'], zorder=0); ax.text(6.4, 0.928, 'pass', fontsize=7.5, color=C['muted'])
    ax.axhline(0.90, color=C['bad'], lw=0.8); ax.axvline(15.0, color=C['bad'], lw=0.8)
    labels = {'z_td = +9 mm': ('aim +9 mm', (-50, -3)),
              'z_td = 0': ('aim 0', (6, -8)), 'z_td = -10 mm (previous default)': ('aim -10 mm (previous default)', (-40, -14)),
              'foot damper only': ('damper only', (4, -9)), 'initial rise only': ('rise only', (4, 2)),
              'z_td = -10 mm (default)': ('default: damper + rise', (4, -3)),
              'z_td = -20 mm': ('aim -20 mm', (7, -3)), 'stiff swing (2000, 28), z_td = +9 mm': ('K 2000, aim +9 mm', (-82, -2)),
              'z_td = -10 mm, ramp 0.15': ('aim -10 mm, ramp 0.15', (-104, 4)),
              'z_td = 0, ramp 0.15': ('aim 0, ramp 0.15', (6, 2)), 'z_td = -10 mm, ramp 0.3': ('aim -10 mm, ramp 0.3', (-8, 9))}
    aim = ['z_td = +9 mm', 'z_td = 0', 'z_td = -10 mm (previous default)', 'z_td = -20 mm']
    ax.plot([mv[n]['fz_rms_all'] for n in aim], [mv[n]['contact_agreement'] for n in aim], color=C['gt'], lw=0.6, zorder=1)
    for name, (lab, off) in labels.items():
        f = mv[name]; col = C['plan'] if name.endswith('(default)') else C['gt']
        ax.plot(f['fz_rms_all'], f['contact_agreement'], 's' if 'ramp' in name else 'o', color=col,
                mfc='none' if 'ramp' in name else col)
        ax.annotate(lab, (f['fz_rms_all'], f['contact_agreement']), xytext=off, textcoords='offset points', fontsize=7)
    a, b = mv['z_td = -10 mm (previous default)'], mv['z_td = -10 mm, ramp 0.15']
    ax.annotate('', (b['fz_rms_all'], b['contact_agreement']), (a['fz_rms_all'], a['contact_agreement']),
                arrowprops=dict(arrowstyle='->', color=C['muted'], lw=0.8))
    f = mv['soft swing, z_td = 0']
    ax.text(23.7, 0.867, f'K 500, aim 0: {f["fz_rms_all"]:.1f} N, {f["contact_agreement"]:.3f}\n(off scale) $\\rightarrow$',
            fontsize=7, ha='right', va='bottom', color=C['muted'])
    ax.set_xlim(6, 24); ax.set_ylim(0.865, 0.94)
    ax.set_xlabel('fz RMS, whole stance (N)'); ax.set_ylabel('scheduled = measured contact')
    ax.set_title('0.5 m/s: pass needs > 0.90 and < 15 N', fontsize=8.5)
    fs.save(fig, FIG / 'force_tracking')


def fig_ablations(ab):
    names = list(ab)
    y = np.arange(len(names))
    fig, axs = plt.subplots(1, 3, figsize=(10.2, 3.3), sharey=True)
    axs[0].barh(y, [ab[n]['vx'] for n in names], color=C['gt']); axs[0].axvline(0.8, color=C['plan'], lw=1)
    axs[0].set_xlabel('mean speed (m/s), command 0.8'); axs[0].set_title('speed')
    axs[1].barh(y, [ab[n]['roll_ptp'] for n in names], color=C['gt']); axs[1].set_xlabel('roll peak-to-peak (deg)')
    axs[1].set_title('roll')
    axs[2].barh(y, [ab[n]['forces']['fx_rms_all'] for n in names], color=C['gt'])
    axs[2].set_xlabel('fx commanded vs measured RMS (N)'); axs[2].set_title('force tracking')
    axs[0].set_yticks(y); axs[0].set_yticklabels(names); axs[0].invert_yaxis()
    fs.save(fig, FIG / 'ablations')


def fig_lift(r, res):
    i = LIFT['leg']; others = [k for k in range(4) if k != i]
    fig, axs = plt.subplots(1, 2, figsize=(9.0, 3.3), gridspec_kw=dict(width_ratios=[1.5, 1]))
    ax = axs[0]
    ax.plot(r['t'], 1e3 * r['p_feet'][:, i, 2], color=C['gt'], label='FL foot centre z (FK)')
    tm, mg = r['margin']
    ax2 = ax.twinx(); ax2.grid(False); ax2.spines['right'].set_visible(True)
    ax2.plot(tm, 1e3 * mg, color=C['good'], lw=1.0, label='CoM margin in tripod')
    ax2.set_ylabel('margin (mm)', color=C['good'])
    ax.axhline(1e3 * res['lift_apex_ref_m'], color=C['plan'], lw=0.8, ls='--', label='commanded apex')
    ax.set_xlabel('time (s)'); ax.set_ylabel('foot height (mm)'); ax.set_title('lift one foot'); ax.legend(loc='upper left')
    ax = axs[1]
    k = np.flatnonzero(~r['stance'][:, i])[len(tm) // 2]
    P = r['p_feet'][k, others, :2]; V = B.hull(P)
    ax.fill(V[:, 0], V[:, 1], color=C['fill'], ec=C['muted'])
    cpath = np.array([B.com(r['ctrl'].T, q)[:2] for q in r['qpos'][::10]])
    ax.plot(cpath[:, 0], cpath[:, 1], color=C['gt'], label='CoM ground projection')
    for j, leg in enumerate(LEGS):
        ax.plot(*r['p_feet'][0, j, :2], 'o', color=fs.LEGS[leg]); ax.text(*r['p_feet'][0, j, :2], ' ' + leg, fontsize=8)
    ax.set_aspect('equal'); ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.set_title('tripod while FL is up')
    ax.legend(loc='upper center', fontsize=7.5)
    fs.save(fig, FIG / 'lift_one_foot')


def fig_turn(r):
    a_, b_, rad = r['circle']
    fig, axs = plt.subplots(1, 2, figsize=(8.6, 3.4))
    ax = axs[0]
    ax.plot(r['qpos'][:, 0], r['qpos'][:, 1], color=C['gt'], label='base path (MuJoCo)')
    th = np.linspace(0, 2 * np.pi, 200)
    ax.plot(a_ + rad * np.cos(th), b_ + rad * np.sin(th), color=C['est'], lw=0.8, ls='--', label=f'fitted circle, r = {rad:.3f} m')
    ax.set_aspect('equal'); ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.set_title('turn in place, then arc'); ax.legend(fontsize=7.5)
    ax = axs[1]
    ax.plot(r['t'], np.degrees(r['yaw_d']), color=C['plan'], label='integrated command')
    ax.plot(r['t'], r['rpy'][:, 2], color=C['gt'], lw=0.9, label='MuJoCo yaw')
    ax.set_xlabel('time (s)'); ax.set_ylabel('yaw (deg)'); ax.set_title('heading'); ax.legend()
    fs.save(fig, FIG / 'turning')


# ---- main --------------------------------------------------------------------------------------------------------------------

def marginal_only(path):
    """--marginal: rerun only the no-clip windup trial, require the recorded qp_budget keys at 0.6 m/s to come out equal,
    and add the marginal-gain keys to that qp_budget in results.json. No recorded key is changed."""
    t0 = time.time(); name = 'e_max = inf (no clip)'
    new = windup_trials([name])[name][2]['qp_budget']
    res = json.loads(pathlib.Path(path).read_text()); old = res['advanced']['windup'][name][2]['qp_budget']
    keys = [k for k in old if k in new and not k.endswith('_wall_s')]        # timings are not results; only this mode writes them
    bad = {k: (old[k], new[k]) for k in keys if old[k] != new[k]}
    print('reproduced:', sorted(set(keys) - set(bad)), 'differ:', bad)
    if bad:
        raise SystemExit('the rerun does not reproduce the recorded qp_budget; results.json left unchanged')
    add = {k: v for k, v in new.items() if k not in old}
    if not add:
        print(f'nothing to add: all {len(keys)} non-timing qp_budget keys reproduced ({time.time() - t0:.1f} s); results.json unchanged')
        return
    add['marginal_rerun_wall_s'] = time.time() - t0
    old.update(add); pathlib.Path(path).write_text(json.dumps(res, indent=1))
    print('added', add)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--no-media', action='store_true')
    ap.add_argument('--json', default=str(HERE / 'results.json'))
    ap.add_argument('--marginal', action='store_true', help='rerun the no-clip windup trial only and add the marginal gain '
                    'of the stance QP to results.json (about 11 s)')
    a = ap.parse_args()
    if a.marginal:
        return marginal_only(a.json)
    media = not a.no_media
    mp4 = (lambda n: MEDIA / f'{n}.mp4') if media else (lambda n: None)
    png = (lambda n: MEDIA / f'{n}.png') if media else (lambda n: None)
    t_start = time.time()
    res = dict(load_average_start=os.getloadavg(), ctrl_dt=CTRL_DT, settle=SETTLE, track_tol=TRACK_TOL, lift=LIFT,
               controller_defaults=dict(wn=(6.0, 6.0, 12.0), zeta=1.0, wn_r=15.0, kp_sw=1000.0, kd_sw=20.0, h_sw=0.07,
                                        z_td=-0.01, b=2.0, e_max=0.05, stroke=0.5, d_st=(0.0, 0.0, 90.0), a_lo=0.02))
    print('fundamental'); fund = {}
    fund.update(scheduler_checks()); bz = bezier_checks(np.random.default_rng(0)); fund.update(bz)
    m_, d_ = sim.load(); c_ = L.Locomotion(m_, L.gaits()['trot'])
    lip = lip_checks(c_.h_com, L.gaits()['trot'].period * 0.5); fund['lip'] = lip
    fund.update({k: lip[k] for k in ('lip_closed_vs_ivp_max_m', 'lip_neutral_speed_change_max', 'lip_deadbeat_residual_max')})
    sim.place_on_ground(m_, d_)
    com0 = B.com(c_.T, d_.qpos); feet0 = d_.qpos[:3] + c_.r_nom
    diag = {}
    for a_, b_ in ((0, 3), (1, 2)):                                   # FL-RR and FR-RL: CoM offset from the support line
        u = (feet0[b_, :2] - feet0[a_, :2]); u = u / np.linalg.norm(u); w_ = com0[:2] - feet0[a_, :2]
        off = float(u[0] * w_[1] - u[1] * w_[0])
        I_u = float(np.r_[u, 0] @ c_.I_b @ np.r_[u, 0])
        diag[f'{LEGS[a_]}-{LEGS[b_]}'] = dict(com_offset_m=off, gravity_moment_Nm=c_.mass * G * off, inertia_kgm2=I_u)
    fund['nominal'] = dict(mass_kg=c_.mass, h_com_m=c_.h_com, height_m=c_.height, k_raibert_s=c_.k_raibert,
                           I_b=c_.I_b.tolist(), r_nom=c_.r_nom.tolist(), com_m=com0.tolist(), diagonals=diag,
                           leg_mass_kg=float(c_.mass - m_.body_mass[1]))
    fund['swing_bandwidth'] = swing_bandwidth(c_, m_, d_)
    fund.update(stand_trial())
    lift, r_lift = lift_trial(mp4('lift_one_foot'), png('lift_one_foot')); fund.update(lift)
    res['fundamental'] = fund
    print('intermediate'); inter = {}
    w_, r_walk = walk_trial(mp4('walk'), png('walk')); inter.update(w_)
    for name, kw in (('previous_controller', OLD_TD), ('damper_only', dict(a_lo=0.0)), ('rise_only', dict(d_st=0.0))):
        wp, _ = walk_trial(kw=kw); inter[f'walk_{name}'] = dict(
            walk_speed_err_rel=wp['walk_speed_err_rel'], walk_three_down_frac=wp['walk_three_down_frac'],
            stance_unloaded_frac_per_leg=wp['walk_forces']['stance_unloaded_frac_per_leg'])
    tp, r_place = trot_place_trial(); inter.update(tp)
    r_trot = trot_trial(mp4('trot'), png('trot'))
    mt = metrics(r_trot, 2.0, 8.0); ft = force_errors(r_trot, 2.0, 8.0)
    inter.update(trot_speed_err_mps=abs(mt['vx'] - 0.5), trot_force_mid_rms_N=ft['fz_rms_mid'],
                 trot_force_all_rms_N=ft['fz_rms_all'], trot_contact_agreement=ft['contact_agreement'],
                 trot_metrics=mt, trot_forces=ft)
    s = r_trot['steps']
    inter['power_own_vs_mujoco_max_rel'] = float(np.max(np.abs(s[:, 6] - s[:, 7]) / np.maximum(np.abs(s[:, 7]), 1.0)))
    inter['work_end_vs_start_velocity_rel'] = float((s[-1, 3] - np.sum(s[:, 10]) * 0.002) / s[-1, 3])
    inter['energy_budget'] = energy_budget(r_trot, 2.0, 8.0)
    load_rate = os.getloadavg()[0]
    t_w = time.time(); r500 = trot_trial(ctrl_dt=0.002, dur=5.0); t500 = time.time() - t_w
    t_w = time.time(); r250 = trot_trial(dur=5.0); t250 = time.time() - t_w
    m500, m250 = metrics(r500, 2.0, 5.0), metrics(r250, 2.0, 5.0)
    inter.update(rate_250_vs_500_speed_diff_mps=abs(m500['vx'] - m250['vx']), rate_500=m500, rate_250=m250,
                 rate_wall_ratio_500_over_250=t500 / t250, rate_load_average=load_rate,
                 rate_forces_500=force_errors(r500, 2.0, 5.0),
                 rate_forces_250=force_errors(r250, 2.0, 5.0))
    r_prev = trot_trial(dur=8.0, kw=OLD_TD)               # the controller before the touchdown work, for the before/after numbers
    m_p, f_p = metrics(r_prev, 2.0, 8.0), force_errors(r_prev, 2.0, 8.0)
    inter['trot_previous_controller'] = dict(vx=m_p['vx'], fz_rms_all=f_p['fz_rms_all'], fz_rms_mid=f_p['fz_rms_mid'],
                                             contact_agreement=f_p['contact_agreement'], fz_peak_meas=f_p['fz_peak_meas'],
                                             roll_ptp=m_p['roll_ptp'], touchdown=touchdown_timing(r_prev, 2.0))
    inter['trot_touchdown'] = touchdown_timing(r_trot, 2.0)
    inter['trot_touchdown_trace'] = dict(default=touchdown_trace(r_trot), previous=touchdown_trace(r_prev))
    r_ramp = trot_trial(dur=8.0, kw=dict(ramp=0.15, **OLD_TD))      # exploration after the pre-registered run, not a check
    m_r, f_r = metrics(r_ramp, 2.0, 8.0), force_errors(r_ramp, 2.0, 8.0)
    inter['trot_ramp_0.15'] = dict(vx=m_r['vx'], fz_rms_all=f_r['fz_rms_all'], fz_rms_mid=f_r['fz_rms_mid'],
                                   contact_agreement=f_r['contact_agreement'], fz_peak_meas=f_r['fz_peak_meas'])
    res['intermediate'] = inter
    print('advanced'); adv = {}
    rows_vx, r_vx = sweep(VX_LEVELS); rows_o, _ = sweep(OTHER_LEVELS)
    mg = r_vx['mass'] * G
    for rr in rows_vx:
        rr['_mg'] = mg
    adv['sweep_vx'] = rows_vx; adv['sweep_other'] = rows_o
    adv['sweep_vx_max_excess_upto_0.8_mps'] = float(max(band_excess(r['cmd'][0], r['vx']) for r in rows_vx + rows_o
                                                     if r['cmd'][0] != 0 and abs(r['cmd'][0]) <= 0.8 + 1e-9))
    adv['sweep_vy_max_excess_mps'] = float(max(band_excess(r['cmd'][1], r['vy']) for r in rows_o if r['cmd'][1] != 0))
    adv['sweep_wz_max_err_radps'] = float(max(abs(r['wz'] - r['cmd'][2]) for r in rows_o if r['cmd'][2] != 0))
    adv['sweep_vx_first_outside_band_mps'] = next((r['cmd'][0] for r in rows_vx if band_excess(r['cmd'][0], r['vx']) > 0), None)
    l06 = next(r for r in rows_vx if abs(r['cmd'][0] - 0.6) < 1e-9)
    adv.update({'osc_height_ptp_0.6_m': l06['z_ptp'], 'osc_roll_ptp_0.6_deg': l06['roll_ptp'],
                'osc_pitch_ptp_0.6_deg': l06['pitch_ptp'], 'cot_0.6': l06['cot_net'], 'cot_0.6_actuator': l06['cot_pos']})
    adv['power_own_vs_mujoco_max_rel'] = inter.pop('power_own_vs_mujoco_max_rel')
    tr, r_turn = turn_trial(mp4('turn'), png('turn')); adv.update(tr)
    print('ablations'); ab = ablations(); adv['ablations'] = ab
    adv['ablation_damping_force_ratio'] = ab['b = 0']['forces']['fx_rms_all'] / ab['default']['forces']['fx_rms_all']
    adv['ablation_velocity_only_shortfall_mps'] = 0.8 - ab['no position term']['vx']
    adv['ablation_no_clip_vx_0.8'] = ab['e_max = inf (no clip)']['vx']
    print('windup'); adv['windup'] = windup_trials()
    b06 = adv['windup']['e_max = inf (no clip)'][2]['qp_budget']
    adv['diagonal_qp_check'] = diagonal_qp_check(b06['asked_Fx_N'])
    print('touchdown'); td, traces = touchdown_sweep(); adv['touchdown'] = td
    print('contact model'); adv['contact_model'] = contact_model_trials()
    res['advanced'] = adv
    print('figures')
    fig_block(); fig_gait(r_walk, r_place); fig_swing_lip(bz, lip); fig_tracking(rows_vx, r_vx, rows_o)
    fig_osc_cot(rows_vx); fig_forces(td, traces); fig_ablations(ab); fig_lift(r_lift, fund); fig_turn(r_turn)
    flat = {**fund, **inter, **adv}
    res['checks'] = {k: dict(value=flat[k], op=ACCEPT[k][0], threshold=ACCEPT[k][1], ok=check(k, flat[k])) for k in ACCEPT}
    res['passed'] = sum(v['ok'] for v in res['checks'].values()); res['total'] = len(ACCEPT)
    res['media'] = GL['written']
    res['wall_time_s'] = time.time() - t_start; res['load_average_end'] = os.getloadavg()
    pathlib.Path(a.json).write_text(json.dumps(res, indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else float(o)))
    for k, v in res['checks'].items():
        print(f"{'ok  ' if v['ok'] else 'MISS'} {k}: {v['value']:.4g} ({v['op']} {v['threshold']})")
    print(f"{res['passed']} of {res['total']} checks pass; wall {res['wall_time_s']:.0f} s")


if __name__ == '__main__':
    main()
