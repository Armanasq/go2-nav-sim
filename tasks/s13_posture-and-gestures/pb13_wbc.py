"""PB13 helpers: the rear-supported posture and its whole-body controller.

Pose. The Go2 cannot put a foot ahead of its hip near the floor: the knee bends backwards, so the knee falls on the side of the
hip-to-foot line that is below it. The hind legs therefore fold into a kneel, thigh almost vertical, calf lying flat on the floor with
the foot in front, and the trunk pitched nose up by ALPHA. The support patch is the calf, 0.21 m long, and the centre of mass sits
inside it. `design_pose` returns the joint angles and the base pose; `posture_check` lists the checks.

Controller. `RearSupport` is module 08's Balance with the contact set read from the simulator: every floor contact of the base and
of the hind legs (and of the front feet while they are planned to be down) becomes a point of the GRF QP (friction pyramid, torque
rows), and the joints get tau = g_j - J_j^T f + PD(q_ref). The QP residual is logged."""
import pathlib
import sys

import mujoco
import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules')]
import motionlab as ml  # noqa: E402,F401  (puts the module directories on sys.path)
import balance as B  # noqa: E402
import sim  # noqa: E402
from common import quat_to_R  # noqa: E402
from dynamics import from_mj_vel  # noqa: E402
from scipy.spatial.transform import Rotation as Ro  # noqa: E402

ALPHA_DEG = 25.0                         # nose-up pitch of the held posture
REAR = (0.05, -1.25)                     # rear thigh, calf (rad): thigh almost vertical, calf flat on the floor
FRONT = (3.0, -2.7)                      # front thigh, calf (rad): legs folded up and back beside the trunk
Q_HOLD = np.array([0, *FRONT, 0, *FRONT, 0, *REAR, 0, *REAR], float)
FRONT_BODIES = ('FL', 'FR')


def pose_qpos(m, d, alpha_deg, qj):
    """Set d to the base pitched nose up by alpha, joints qj, base height such that the lowest collision geom touches z = 0.
    Returns nothing; velocities zero."""
    R = Ro.from_euler('y', -np.radians(alpha_deg)).as_matrix(); q = Ro.from_matrix(R).as_quat()
    mujoco.mj_resetData(m, d)
    d.qpos[:3] = (0, 0, 1.0); d.qpos[3:7] = (q[3], q[0], q[1], q[2]); d.qpos[7:] = qj
    mujoco.mj_forward(m, d)
    d.qpos[2] -= lowest_z(m, d).min(); mujoco.mj_forward(m, d)


def lowest_z(m, d, gs=None):
    """Lowest world z of each colliding geom (sphere, cylinder, box)."""
    gs = [g for g in range(1, m.ngeom) if m.geom_contype[g]] if gs is None else gs
    out = []
    for g in gs:
        p, R, s, t = d.geom_xpos[g], d.geom_xmat[g].reshape(3, 3), m.geom_size[g], m.geom_type[g]
        if t == mujoco.mjtGeom.mjGEOM_SPHERE:
            out.append(p[2] - s[0])
        elif t == mujoco.mjtGeom.mjGEOM_CYLINDER:
            ax = R[:, 2]; out.append(p[2] - abs(ax[2]) * s[1] - np.sqrt(max(0.0, 1 - ax[2] ** 2)) * s[0])
        else:
            out.append(p[2] - (np.abs(R[2, :]) * s).sum())
    return np.array(out)


class RearSupport:
    """Whole-body controller for the contact set the simulator reports. ref(t) -> (q_d, v_d, u), u the allowed share of the front feet's load.
    tau = g_j(q) - J_j^T f + kp (q_d - q) + kd (v_d - dq), f = argmin of module 08's GRF QP over all contact points.
    The desired wrench is the weight (CoM held where it was at the first call, with the soft gains wn, zeta) and zero net moment."""

    def __init__(self, m, ref, kp=80.0, kd=3.0, wn=6.0, zeta=1.0, mu=0.3, S=(1, 1, 1, 20, 20, 10), alpha=1e-3, dist=0.004):
        self.T, self.idx, self.mass = B.CachedTree(m), sim.index(m), float(m.body_subtreemass[1])
        self.ref, self.kp, self.kd, self.mu, self.alpha, self.dist = ref, kp, kd, mu, alpha, dist
        self.k1, self.k2 = wn ** 2, 2 * zeta * wn
        self.S = np.diag(S).astype(float)
        self.c_d = None; self.f_prev = None; self.log = []
        feet = list(self.idx.feet)
        self.front_geoms = {g for g in range(1, m.ngeom) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or '')[:2] in FRONT_BODIES}
        self.rear_geoms = {g for g in range(1, m.ngeom) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or '')[:2] not in FRONT_BODIES}

    def points(self, m, d):
        """Floor contacts on any geom: [(tree body, world point on the floor, on a front leg)]."""
        pts = []
        for i in range(d.ncon):
            c = d.contact[i]
            if c.dist > self.dist or 0 not in (c.geom1, c.geom2):
                continue
            g = int(c.geom2 if c.geom1 == 0 else c.geom1)
            p = c.pos.copy(); p[2] = 0.0
            pts.append((int(m.geom_bodyid[g]) - 1, p, g in self.front_geoms))
        return pts

    def __call__(self, m, d):
        T, q = self.T, d.qpos.copy()
        q_d, v_d, u = self.ref(d.time)
        v = from_mj_vel(q, d.qvel)
        A, c = B.centroidal_map(T, q)
        w = np.r_[0, 0, self.mass * B.G, 0, 0, 0]          # carry the weight, no net moment: the posture itself is set by the joints
        pts = self.points(m, d)
        tau_pd = self.kp * (q_d - d.qpos[7:]) + self.kd * (v_d - d.qvel[6:])
        if not pts:
            self.log.append(dict(t=d.time, res=1.0, n=0)); return tau_pd
        P = np.array([p for _, p, _ in pts])
        cp = [(b, p) for b, p, _ in pts]
        J = B.contact_jacobian(T, q, cp)
        g = T.gravity_torque(q)
        Ai, bi = B.friction_rows(len(pts), self.mu, B.FZ_MAX)
        for k, (_, _, fr) in enumerate(pts):
            if fr:
                bi[6 * k + 5] = B.FZ_MAX * u                  # fz <= share of the front feet's load
        At, bt = B.torque_rows(J[:, 6:], g[6:], B.TAU_MAX)
        Aw = B.wrench_matrix(P, c)
        f, y, it, start = B.solve_grf(Aw, w, np.vstack([Ai, At]), np.r_[bi, bt], self.S, self.alpha, 0.0, None)
        res = np.linalg.norm(Aw @ f - w) / (self.mass * B.G)
        self.log.append(dict(t=d.time, res=float(res), n=len(pts), f=f.copy(), fz_front=float(sum(f[3 * k + 2] for k, (_, _, fr) in enumerate(pts) if fr))))
        return g[6:] - J[:, 6:].T @ f + tau_pd


def hold_test(alpha=ALPHA_DEG, q=Q_HOLD, T_=3.0, kp=80.0, kd=3.0):
    """Start at the designed pose and hold it under RearSupport; returns (m, d, controller, final pitch, contact bodies)."""
    m, d = sim.load()
    pose_qpos(m, d, alpha, q)
    ctrl = RearSupport(m, lambda t: (q, np.zeros(12), 0.0), kp=kp, kd=kd)
    sim.run(m, d, ctrl, T_)
    return m, d, ctrl


# ---- plan ---------------------------------------------------------------------------------------------------------------------

def settled_hold(alpha=ALPHA_DEG, q=Q_HOLD, T_=2.0):
    """The posture's equilibrium: base position/orientation and rear foot centres after T_ s of RearSupport from the designed pose."""
    m, d, _ = hold_test(alpha, q, T_)
    p, _, R = sim.base_pose(d)
    return dict(p=p, R=R, feet=sim.foot_positions(m, d), q=d.qpos[7:].copy(), pitch=float(np.arcsin(-R[2, 0])))


def ik_leg(L, i, p_b, R_b, foot_w, q_prev):
    """Joint angles of leg i that put the foot centre at foot_w for the base pose (p_b, R_b); branch nearest q_prev. None if unreachable."""
    sols = L[i].ik_closed_form(R_b.T @ (np.asarray(foot_w) - p_b))
    if len(sols) == 0:
        return None
    return sols[np.argmin(np.linalg.norm(sols - q_prev, axis=1))]


def quintic(s):
    return s ** 3 * (10 - 15 * s + 6 * s * s)


T_SIT, T_RAISE, T_HOLD, T_LOWER, T_STAND = 2.0, 2.0, 5.0, 2.0, 2.5
T_UP = T_SIT + T_RAISE                                           # 4.0 s from standing to the held posture
T_PLAN = T_UP + T_HOLD + T_LOWER + T_STAND                       # 13.5 s
DIP = 0.04                                                       # m, extra base lowering mid-sit that lets the calves reach the floor before the CoM passes the rear feet
# sit variable s(t) on [0, T_UP] (0 stand, 1 held posture): the integral of a piecewise-linear speed profile, so it is monotone and starts
# and ends at rest. The speed dips to a crawl while s passes 0.78 to 0.85: the centre of mass crosses the rear feet there and the front
# feet unload.
V_NODES = np.array([[0.0, 0.0], [0.5, 0.55], [1.0, 0.7], [1.5, 0.35], [2.2, 0.06], [3.0, 0.15], [3.6, 0.08], [T_UP, 0.0]])
T_LIFT, T_VERT, H_VERT = 2.2, 0.6, 0.06                           # s, the front feet start to rise; vertical rise of H_VERT m takes T_VERT s; then they fold up
U_NODES = np.array([[0.0, 1.0], [1.6, 1.0], [2.2, 0.0]])         # allowed share of the front feet's load


def sit_variable(tu):
    tt = np.arange(0, T_UP + 1e-9, 0.001); v = np.interp(tt, V_NODES[:, 0], V_NODES[:, 1])
    c = np.r_[0, np.cumsum((v[1:] + v[:-1]) / 2)]; c /= c[-1]
    return np.interp(tu, tt, c)


class Plan:
    """Joint reference of the whole sequence for one start state. The four feet stay planted at their measured positions while the
    base moves back and pitches up (s from 0 to 1; the rear legs end in the kneel); the front legs leave the floor at T_LIFT and fold
    up. Phases: up 4 s (sit 2 + raise 2), hold 5 s, down 4.5 s (lower 2 + stand 2.5, the up path reversed).
    __call__(t) -> (q_d, v_d, u): u is the share of the front feet's load the QP may use (1 down, 0 raised)."""

    def __init__(self, m, d, hold, dt=0.002):
        self.L = ml.legs(m); self.dt = dt
        p0, _, R0 = sim.base_pose(d)
        self.q0 = d.qpos[7:].copy()
        self.feet = sim.foot_positions(m, d)                             # planted world positions (foot centres)
        yaw0 = float(np.arctan2(R0[1, 0], R0[0, 0]))
        v = self.feet[2, :2] - self.feet[3, :2]                          # right rear foot -> left rear foot, along the base's y axis
        yaw1 = float(np.arctan2(-v[0], v[1]))                            # heading that centres the base between the rear feet
        self.mid = self.feet[2:].mean(0)
        ex0, ey0 = np.array([np.cos(yaw0), np.sin(yaw0), 0]), np.array([-np.sin(yaw0), np.cos(yaw0), 0])
        # pose = (x ahead of the rear feet, y left of them, base z, pitch, yaw): x, y along the final heading
        self.pose0 = np.array([float((p0 - self.mid) @ ex0), float((p0 - self.mid) @ ey0), p0[2], float(np.arcsin(-R0[2, 0])), yaw0])
        self.pose1 = np.array([float((hold['p'] - hold['feet'][2:].mean(0))[0]), 0.0, hold['p'][2], hold['pitch'], yaw1])
        self.reach_fail = None
        tu = np.arange(0, T_UP + dt / 2, dt)
        s = sit_variable(tu)
        q = np.zeros((len(tu), 12)); qp = self.q0.copy()
        for k, (sk, tk) in enumerate(zip(s, tu)):
            lift = H_VERT * quintic(np.clip((tk - T_LIFT) / T_VERT, 0, 1))
            qk = self.ik_all(self.pose_at(sk), qp, lift)
            q[k] = qk; qp = qk
        q += (1 - np.clip(s / 0.3, 0, 1) ** 2 * (3 - 2 * np.clip(s / 0.3, 0, 1)))[:, None] * (self.q0 - q[0])     # start exactly at q0
        # after the vertical rise the front legs fold up in joint space (quintic)
        t1 = T_LIFT + T_VERT; kl = int(round(t1 / dt)); qf0 = q[kl, :6].copy()
        w = quintic(np.clip((tu - t1) / (T_UP - t1), 0, 1))[:, None]
        q[:, :6] = np.where(tu[:, None] >= t1, qf0 + w * (Q_HOLD[:6] - qf0), q[:, :6])
        # in the last tenth of the sit the hind thigh and calf go to the nominal kneel (the same for both legs, calves flat), so that a
        # few millimetres of foot-height or spacing noise at the start cannot lift one calf off the floor; the hip angles stay with the IK
        wr = (3 * np.clip((s - 0.9) / 0.1, 0, 1) ** 2 - 2 * np.clip((s - 0.9) / 0.1, 0, 1) ** 3)[:, None]
        for i in (2, 3):
            q[:, 3 * i + 1:3 * i + 3] = (1 - wr) * q[:, 3 * i + 1:3 * i + 3] + wr * np.array(REAR)
        self.q_up = q
        self.u_up = np.interp(tu, U_NODES[:, 0], U_NODES[:, 1])
        n_hold, n_down = round(T_HOLD / dt), round((T_LOWER + T_STAND) / dt)
        td = np.arange(1, n_down + 1) * dt / (T_LOWER + T_STAND) * T_UP        # reverse, slower: 4.0 s of path in 4.5 s
        idx = np.clip(np.round((T_UP - td) / dt).astype(int), 0, len(tu) - 1)
        self.q = np.vstack([q, np.tile(q[-1], (n_hold, 1)), q[idx]])
        self.u = np.r_[self.u_up, np.zeros(n_hold), self.u_up[idx]]
        self.v = np.gradient(self.q, dt, axis=0)
        self.t_hold = (T_UP, T_UP + T_HOLD)

    def pose_at(self, s):
        """(x, y, base z, pitch, yaw) at sit variable s: linear, with a dip in z."""
        p = self.pose0 + (self.pose1 - self.pose0) * s
        p[2] -= DIP * 4 * s * (1 - s)
        return p

    def ik_all(self, pose, q_prev, lift=0.0):
        x, y, z, a, yaw = pose
        Rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
        R = Rz @ np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])   # Rz(yaw) Ry(pitch), pitch = asin(-R[2,0])
        p = self.mid + x * Rz[:, 0] + y * Rz[:, 1]; p[2] = z
        q = np.zeros(12)
        for i in range(4):
            sl = slice(3 * i, 3 * i + 3)
            s_ = ik_leg(self.L, i, p, R, self.feet[i] + (0, 0, lift if i < 2 else 0.0), q_prev[sl])
            if s_ is None:
                self.reach_fail = self.reach_fail or (i, pose.tolist()); s_ = q_prev[sl]
            q[sl] = s_
        return q

    def __call__(self, t):
        k = min(int(round(t / self.dt)), len(self.q) - 1)
        return self.q[k], self.v[k], self.u[k]
