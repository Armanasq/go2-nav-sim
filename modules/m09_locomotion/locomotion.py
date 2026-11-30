"""Locomotion of the Go2 from first principles: a gait scheduler (phase, duty factor, phase offsets), Bezier swing-foot
trajectories, the Raibert foothold heuristic with its linear-inverted-pendulum (LIP) derivation, and a controller that runs
module 08's ground-reaction-force QP on the stance feet and Cartesian PD on the swing feet.

Reused, not rewritten: module 04 `Leg` (foot forward kinematics and Jacobian in the base frame), module 05 `Tree` (gravity
torques, CoM through module 08), module 08 `solve_grf`, `friction_rows`, `torque_rows`, `wrench_matrix`, `com`,
`composite_inertia`, `rot_log`. MuJoCo is used only to read model parameters and, in the controller, the simulated state
(qpos, qvel): this is a controller, not an estimator (module 11 replaces the state with an estimate).

Conventions: world z up; joint vectors FL, FR, RL, RR x hip, thigh, calf; forces are what the ground applies to the feet,
world frame. Velocity commands (vx, vy, wz) are in the heading frame (body frame yawed, roll and pitch removed)."""
import pathlib, sys
from math import comb
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
for p in (HERE.parent, HERE.parent / 'm04_kinematics', HERE.parent / 'm08_balance'):
    sys.path.insert(0, str(p))
from common import G, LEGS, quat_to_R  # noqa: E402
from kinematics import Leg  # noqa: E402                                   (module 04)
import balance as B  # noqa: E402                                          (module 08)


# ---- gait scheduler ----------------------------------------------------------------------------------------------------------

class Gait:
    """Periodic contact schedule. Leg i has phase phi_i(t) = (t / period + offset_i) mod 1 and is in stance while
    phi_i < duty_i. Stance lasts duty * period, swing (1 - duty) * period. Per-leg duty allows one leg to swing alone."""

    def __init__(self, name, period, duty, offsets):
        self.name, self.period = name, float(period)
        self.duty = np.broadcast_to(np.asarray(duty, float), (4,)).copy()
        self.offsets = np.asarray(offsets, float)

    def phase(self, t):
        return np.mod(t / self.period + self.offsets, 1.0)

    def state(self, t):
        """(stance mask (4,), stance progress in [0, 1), swing progress in [0, 1), stance time, swing time)."""
        ph = self.phase(t)
        stance = ph < self.duty
        s_st = np.where(stance, ph / np.maximum(self.duty, 1e-12), 0.0)
        s_sw = np.where(stance, 0.0, (ph - self.duty) / np.maximum(1 - self.duty, 1e-12))
        return stance, s_st, s_sw, self.duty * self.period, (1 - self.duty) * self.period


def gaits(period_walk=1.2, period_trot=0.4):
    """The three gaits of this module. Offsets put the lift-off of leg i at phase duty_i - offset_i of the cycle.
    walk: lateral sequence RL, FL, RR, FR, a quarter cycle apart, duty 0.75 (three feet down at all times).
    trot: diagonal pairs (FL, RR) and (FR, RL) half a cycle apart, duty 0.5."""
    return {'stand': Gait('stand', 1.0, 1.0, np.zeros(4)),
            'walk': Gait('walk', period_walk, 0.75, [0.5, 0.0, 0.75, 0.25]),
            'trot': Gait('trot', period_trot, 0.5, [0.0, 0.5, 0.5, 0.0])}


# ---- Bezier swing trajectory -------------------------------------------------------------------------------------------------

def bezier(P, s):
    """Bezier curve sum_i C(n, i) s^i (1 - s)^(n - i) P_i. P: (n + 1, d) control points, s scalar or (k,). Returns (k, d)."""
    P = np.asarray(P, float).reshape(len(P), -1); n = len(P) - 1
    s = np.atleast_1d(np.asarray(s, float))[:, None]
    W = np.hstack([comb(n, i) * s ** i * (1 - s) ** (n - i) for i in range(n + 1)])
    return W @ P


def bezier_derivative(P):
    """Control points of dB/ds: n (P_{i+1} - P_i), a curve of degree n - 1."""
    P = np.asarray(P, float).reshape(len(P), -1)
    return (len(P) - 1) * np.diff(P, axis=0)


def swing_points(p0, pf, h, a_lo=0.0, a_td=0.0):
    """Degree-5 control points of the swing foot (3, world). x, y: [p0, p0, p0, pf, pf, pf], which is the minimum-jerk
    polynomial 10 s^3 - 15 s^4 + 6 s^5 with zero velocity and acceleration at both ends (README). z: [z0, z0, c, c, zf, zf]
    with c = (z0 + zf) / 2 + 1.6 h, which puts the curve at (z0 + zf) / 2 + h at s = 1/2 with zero vertical speed at both
    ends. Optional vertical end speeds (README, touchdown): a_lo raises the second control point and a_td the fifth, so the
    foot leaves the ground with dz/dt = 5 a_lo / T_sw and arrives with dz/dt = -5 a_td / T_sw; the centre c is lowered by
    (a_lo + a_td) / 4 so the apex stays (z0 + zf) / 2 + h. a_lo = a_td = 0 is the curve above."""
    p0, pf = np.asarray(p0, float), np.asarray(pf, float)
    P = np.array([p0, p0, p0, pf, pf, pf])
    c = 0.5 * (p0[2] + pf[2]) + 1.6 * h - 0.25 * (a_lo + a_td)
    P[:, 2] = [p0[2], p0[2] + a_lo, c, c, pf[2] + a_td, pf[2]]
    return P


def swing_ref(p0, pf, h, s, T_sw, a_lo=0.0, a_td=0.0):
    """Swing foot position and velocity (world) at progress s of a swing lasting T_sw seconds."""
    P = swing_points(p0, pf, h, a_lo, a_td)
    return bezier(P, s)[0], bezier(bezier_derivative(P), s)[0] / T_sw


# ---- Raibert foothold and the LIP step-to-step map --------------------------------------------------------------------------

def lip_omega(h):
    return np.sqrt(G / h)


def lip_stance(x0, v0, p, h, T):
    """Closed-form LIP stance: x'' = omega^2 (x - p) for T seconds from (x0, v0). Returns (x(T), v(T))."""
    w = lip_omega(h); c, s = np.cosh(w * T), np.sinh(w * T)
    return p + (x0 - p) * c + v0 / w * s, (x0 - p) * w * s + v0 * c


def lip_neutral_offset(h, T):
    """Foot ahead of the CoM, per unit speed, that makes a LIP stance of duration T symmetric: tanh(omega T / 2) / omega.
    Raibert's T / 2 is its first-order term."""
    w = lip_omega(h)
    return np.tanh(w * T / 2) / w


def lip_deadbeat_gain(h, T):
    """Foothold gain K on the velocity error that cancels it in one LIP stance: K = 1 / (omega sinh(omega T))."""
    w = lip_omega(h)
    return 1.0 / (w * np.sinh(w * T))


def raibert_foothold(p_hip_td, v, v_d, wz_d, T_st, k, h, stroke=0.5):
    """Touchdown point on the ground (x, y): hip position predicted at touchdown, plus half the commanded stance stroke,
    plus the velocity-error feedback k (v - v_d), plus the turning term (h / g) v x w that puts the foot outward so the
    stance can push the CoM inward (README, Theory). v, v_d world-frame horizontal velocities."""
    v, v_d = np.asarray(v, float)[:2], np.asarray(v_d, float)[:2]
    turn = h / G * np.array([v[1] * wz_d, -v[0] * wz_d])
    return np.asarray(p_hip_td, float)[:2] + stroke * T_st * v_d + k * (v - v_d) + turn


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def yaw_of(R):
    return np.arctan2(R[1, 0], R[0, 0])


# ---- controller --------------------------------------------------------------------------------------------------------------

class Locomotion:
    """Gait scheduler + Raibert footholds + Bezier swing + stance GRF QP (module 08). Each control tick:
        desired body motion   p_d += v_d dt,  yaw_d += wz_d dt                          (command integrated)
        wrench on the CoM     F = m [Kp (p_d - p) + Kd (v_d - v) + g e_z],  M = I (Kr log(R_d R^T) + Kw (w_d - w))
        stance feet           f = GRF QP(F, M; friction pyramid, torque limits),   tau = g_j - J^T f + b dq
        swing feet            tau = g_j + J^T [Kp_sw (p_ref - p) + Kd_sw (v_ref - v)] + b dq,  p_ref on the Bezier curve
                              (a_lo: the foot leaves the floor already rising, 0.5 m/s at 20 mm)
        stance foot damper    f <- f + D_st v_foot (D_st = 90 N s/m vertical: critical for the foot on the soft floor, README)
    Contact is taken from the schedule, not sensed. `b dq` cancels the MJCF joint damping (2 N m s/rad); set b=0 to see it."""

    def __init__(self, m, gait, wn=(6.0, 6.0, 12.0), zeta=1.0, wn_r=15.0, zeta_r=1.0, S=(1, 1, 1, 20, 20, 10),
                 alpha=1e-3, kp_sw=1000.0, kd_sw=20.0, h_sw=0.07, k_raibert=None, height=None, b=2.0, e_max=0.05,
                 e_max_v=0.0,
                 z_td=-0.01, ramp=0.0, d_st=(0.0, 0.0, 90.0), a_lo=0.02, a_td=0.0, stroke=0.5, pos_xy=True, mu=B.MU, fz_max=B.FZ_MAX, torque_limits=True):
        import mujoco, sim
        self.T, self.idx = B.CachedTree(m), sim.index(m)
        self.legs = [Leg(m, l) for l in LEGS]
        self.mass = float(m.body_subtreemass[1])
        self.gait = gait
        wn = np.asarray(wn, float)
        self.kp, self.kd = wn ** 2, 2 * zeta * wn
        self.kr, self.kw = wn_r ** 2, 2 * zeta_r * wn_r
        self.S, self.alpha, self.mu, self.fz_max, self.torque_limits = np.diag(S).astype(float), alpha, mu, fz_max, torque_limits
        self.kp_sw, self.kd_sw, self.h_sw, self.b, self.z_td = kp_sw, kd_sw, h_sw, b, z_td
        self.e_max, self.e_max_v = e_max, e_max_v          # clip e_max + e_max_v |v_d| (m, s): README, anti-windup
        self.ramp, self.stroke, self.a_lo, self.a_td = ramp, stroke, a_lo, a_td
        self.d_st = np.broadcast_to(np.asarray(d_st, float), (3,)).copy()     # N s/m on the stance foot, world x, y, z
        self.b = np.broadcast_to(np.asarray(b, float), (12,)).copy()      # per joint, N m s/rad
        if not pos_xy:
            self.kp[:2] = 0.0                       # velocity feedback only: no integral of the velocity error
        # nominal geometry at the standing pose: foot offsets in the base frame, CoM height, locked inertia
        d0 = mujoco.MjData(m); sim.place_on_ground(m, d0)
        q0 = d0.qpos.copy()
        self.r_nom = np.array([L.fk(q0[7 + 3 * i: 10 + 3 * i]) for i, L in enumerate(self.legs)])
        self.h_com = float(B.com(self.T, q0)[2])
        self.I_b = B.composite_inertia(self.T, q0)
        self.height = float(q0[2]) if height is None else height
        self.k_raibert = np.sqrt(self.h_com / G) if k_raibert is None else k_raibert
        self.cmd = np.zeros(3)                         # vx, vy (heading frame), wz
        self.p_d = self.yaw_d = None
        self.xy_offset = np.zeros(2)                   # extra CoM shift (body heading frame), used for the one-leg lift
        self.prev_stance = np.ones(4, bool)
        self.p_lift = np.zeros((4, 3)); self.p_target = np.zeros((4, 3))
        self.t_last = None; self.f = np.zeros((4, 3)); self.stance = np.ones(4, bool)

    def reset_target(self, d):
        R = quat_to_R(d.qpos[3:7])
        self.p_d = d.qpos[:3].copy(); self.p_d[2] = self.height; self.yaw_d = yaw_of(R)

    # feet from module 04's FK: world position, world Jacobian w.r.t. that leg's joints, world velocity
    def feet(self, q, v_w, w_w, R):
        P, J, V = np.zeros((4, 3)), np.zeros((4, 3, 3)), np.zeros((4, 3))
        for i, L in enumerate(self.legs):
            qi, dqi = q[7 + 3 * i: 10 + 3 * i], self._dq[3 * i: 3 * i + 3]
            r = L.fk(qi); Ji = R @ L.jacobian(qi)
            P[i] = q[:3] + R @ r; J[i] = Ji
            V[i] = v_w + np.cross(w_w, R @ r) + Ji @ dqi
        return P, J, V

    def __call__(self, m, d):
        q, t = d.qpos.copy(), d.time
        self._dq = d.qvel[6:].copy()
        if self.p_d is None:
            self.reset_target(d)
        dt = 0.0 if self.t_last is None else t - self.t_last
        self.t_last = t
        R = quat_to_R(q[3:7]); yaw = yaw_of(R)
        v_w, w_w = d.qvel[:3].copy(), R @ d.qvel[3:6]
        # integrate the command into a moving target (the target turns with the commanded yaw)
        Rd = rotz(self.yaw_d)
        v_d = Rd @ np.array([self.cmd[0], self.cmd[1], 0.0])
        self.p_d[:2] += v_d[:2] * dt; self.yaw_d += self.cmd[2] * dt
        Rd = rotz(self.yaw_d)
        p_goal = self.p_d.copy(); p_goal[:2] += (Rd @ np.r_[self.xy_offset, 0])[:2]
        e = p_goal - q[:3]
        e_cap = self.e_max + self.e_max_v * np.hypot(*v_d[:2])
        e_xy = np.clip(e[:2], -e_cap, e_cap)            # cap the position error, and drag the target back with it
        self.p_d[:2] -= e[:2] - e_xy; e[:2] = e_xy       # (anti-windup: a slow robot must not leave its target metres ahead)
        F = self.mass * (self.kp * e + self.kd * (v_d - v_w) + np.array([0, 0, G]))
        I_w = R @ self.I_b @ R.T
        M = I_w @ (self.kr * B.rot_log(Rd @ R.T) + self.kw * (np.array([0, 0, self.cmd[2]]) - w_w))
        # schedule
        stance, s_st, s_sw, T_st, T_sw = self.gait.state(t)
        P, J, Vf = self.feet(q, v_w, w_w, R)
        g = self.T.gravity_torque(q)[6:]
        c = B.com(self.T, q)
        tau = np.zeros(12)
        # swing legs: lift-off bookkeeping, Raibert target, Bezier reference, Cartesian PD
        for i in range(4):
            if stance[i]:
                continue
            if self.prev_stance[i]:
                self.p_lift[i] = P[i].copy()
            t_rem = (1 - s_sw[i]) * T_sw[i]
            r_td = rotz(yaw + self.cmd[2] * t_rem) @ self.r_nom[i]
            hip_td = q[:3] + v_w * t_rem + r_td
            xy = raibert_foothold(hip_td, v_w, v_d, self.cmd[2], T_st[i], self.k_raibert, self.h_com, self.stroke)
            self.p_target[i] = np.r_[xy, self.z_td]
            p_ref, v_ref = swing_ref(self.p_lift[i], self.p_target[i], self.h_sw, s_sw[i], T_sw[i], self.a_lo, self.a_td)
            Fi = self.kp_sw * (p_ref - P[i]) + self.kd_sw * (v_ref - Vf[i])
            sl = slice(3 * i, 3 * i + 3)
            tau[sl] = g[sl] + J[i].T @ Fi + self.b[sl] * self._dq[sl]
        self.prev_stance = stance.copy()
        # stance legs: GRF QP of module 08 on the stance feet only
        st = np.flatnonzero(stance)
        f = np.zeros((4, 3))
        if len(st):
            Pc = P[st].copy(); Pc[:, 2] = 0.0
            Ai, bi = B.friction_rows(len(st), self.mu, self.fz_max)
            if self.ramp > 0:                  # cap fz near touchdown and lift-off: load moves on and off a foot gradually
                s_ = s_st[st]
                cap = np.clip(np.minimum(s_, 1 - s_) / self.ramp, 0.05, 1.0) * self.fz_max
                bi = bi.copy(); bi[5::6] = cap
            Ain, bin_ = Ai, bi
            if self.torque_limits:
                Jj = np.zeros((3 * len(st), 3 * len(st)))
                for k, i in enumerate(st):
                    Jj[3 * k:3 * k + 3, 3 * k:3 * k + 3] = J[i]
                gs = np.concatenate([g[3 * i:3 * i + 3] + self.b[3 * i:3 * i + 3] * self._dq[3 * i:3 * i + 3] for i in st])
                At, bt = B.torque_rows(Jj, gs, np.concatenate([B.TAU_MAX[3 * i:3 * i + 3] for i in st]))
                Ain, bin_ = np.vstack([Ai, At]), np.r_[bi, bt]
            Aw = B.wrench_matrix(Pc, c)
            self.qp = (Aw, np.r_[F, M], Ain, bin_)          # kept for offline re-solves (validate.py force budget)
            fs = B.solve_grf(Aw, np.r_[F, M], Ain, bin_, self.S, self.alpha)[0]
            f[st] = fs.reshape(-1, 3)
            for i in st:
                sl = slice(3 * i, 3 * i + 3)
                f[i] = f[i] + self.d_st * Vf[i]
                tau[sl] = g[sl] - J[i].T @ f[i] + self.b[sl] * self._dq[sl]
        self.f, self.stance, self.w_d, self.p_feet = f, stance, np.r_[F, M], P
        return tau
