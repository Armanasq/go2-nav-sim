"""PB14 helpers: the rear-supported kneel (hind calves on the floor, trunk pitched up, both front legs folded up), the plan that
reaches it from standing, the contact-aware controller and the contact bookkeeping.

The kneel, its sit path (rear_pose, sit_path) and the controller (contact_pdg) are a snapshot of task_PB12.py as it stood when PB14
was tuned (same geometry, same gains), copied so that PB14 does not change when PB12 is edited. PB14 replaces PB12's 2 s hold by the
mirrored swing of the two front feet."""
import pathlib
import sys

import mujoco
import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules')]
import motionlab as ml  # noqa: E402
import balance as B  # noqa: E402
import sim  # noqa: E402
from common import G, axis_angle_R, quat_to_R  # noqa: E402
from control import contact_jacobian  # noqa: E402
from dynamics import Tree  # noqa: E402
from motionlab.trajectory import interpolate, legs  # noqa: E402

# ---- snapshot of task_PB12.py constants ---------------------------------------------------------------------------------------
ALPHA = np.radians(10.0)                     # rad, nose-up pitch of the sat-back posture
REAR_THIGH, DEPTH = -0.40, 0.003            # rad, m: rear thigh in the sat-back posture; calf pressed this far into the floor in the plan
RAISE = (2.6, -2.7)                         # front thigh and calf of the raised posture (legs folded up and back)
T_SIT, T_RAISE, T_STAND, T_CALF = 2.0, 2.0, 2.5, 0.8   # s
LIFT, BACK, S_LIFT = 0.05, 0.08, 0.75       # m, m, share of the sit path after which the front feet leave the floor
KP, KD, CTRL_DT, NEAR = 240.0, 4.5, 0.004, 0.004   # N m/rad, N m s/rad, s, m (a geom this close to the floor is a contact)
FRONT, REAR_LEGS = (0, 1), (2, 3)

# ---- PB14 ---------------------------------------------------------------------------------------------------------------------
AMP, FREQ, N_CYCLES = 0.05, 1.0, 2          # m, Hz, outward-inward swings of the mirrored motion
T_SWING = N_CYCLES / FREQ                   # s
REAR_STANCE = (False, False, True, True)


def Ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def sym_feet(F):
    """Rear feet at the same x (their mean). The start differs by up to 3 cm between the two rear feet (joint offsets), and with
    unequal feet one calf lies on the floor while the other hovers (three rear contacts, margin about zero)."""
    F = F.copy()
    F[2:, 0] = F[2:, 0].mean()
    return F


def level_pitch(R0, alpha):
    """Rotation of the sat-back posture: the measured heading, no roll, nose up `alpha`. The start is tilted by the joint offsets
    (up to about 1 deg); keeping that roll would put one rear calf 2 to 3 mm above the floor and leave three rear contacts."""
    yaw = np.arctan2(R0[1, 0], R0[0, 0])
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ Ry(-alpha)


def slerp(R0, R1, s):
    """R0 -> R1 along the geodesic, s in [0, 1]."""
    w = B.rot_log(R0.T @ R1)
    n = np.linalg.norm(w)
    return R0 if n < 1e-12 else R0 @ axis_angle_R(w, n * s)


def rear_pose(m, d, alpha, thigh, depth=DEPTH):
    """Calf angle c for which the rear calves just lie on the floor in the sat-back posture: with the rear feet at their measured
    places, base pitched `alpha`, rear thigh `thigh` (hip at its measured angle), take the largest c (least folded) at which the
    knee-side calf cylinder is `depth` below the floor, so the plan carries a contact there (mj_geomDistance, kinematics only).
    Returns (c, p1, R1)."""
    L, q0 = legs(m), d.qpos[7:].copy()
    p0, _, R0 = sim.base_pose(d)
    F0, R1 = sym_feet(sim.foot_positions(m, d)), level_pitch(R0, alpha)
    d2, ft = mujoco.MjData(m), np.zeros(6)
    cyl = [g for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER and
           mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) in ('RL_calf', 'RR_calf')]

    def base(c):
        p1 = np.mean([F0[i] - R1 @ L[i].fk(np.array([q0[3 * i], thigh, c])) for i in REAR_LEGS], axis=0)
        p1[1] = p0[1]
        return p1

    def dist(c):
        q = q0.copy()
        for i in REAR_LEGS:
            q[3 * i + 1:3 * i + 3] = (thigh, c)
        d2.qpos[:] = np.r_[base(c), mat2quat(R1), q]; mujoco.mj_fwdPosition(m, d2)
        return min(mujoco.mj_geomDistance(m, d2, 0, g, 0.1, ft) for g in cyl)
    cs = np.linspace(-1.0, -2.0, 101)
    for c in cs:                                                   # fold the calf until its knee end reaches the floor
        if dist(c) <= -depth:
            return float(c), base(c), R1
    raise ValueError('no calf angle puts the rear calves on the floor')


def sit_path(m, d, alpha=ALPHA, thigh=REAR_THIGH, back=BACK, s_lift=S_LIFT):
    """Phase 1 as a base-pose path with the four feet planted at their measured places: R(s) = R0 Ry(-s alpha), the base
    position follows linearly to p1 (rear_pose). Returns (curves {leg: fn(s)}, p1, R1, planted world feet, pose(s) -> base
    positions and rotations)."""
    p0, _, R0 = sim.base_pose(d)
    F0, Fs = sim.foot_positions(m, d), sym_feet(sim.foot_positions(m, d))
    c_rear, p1, R1 = rear_pose(m, d, alpha, thigh)

    def pose(s):
        s = np.asarray(s, float)[:, None]
        return p0 + s * (p1 - p0), [slerp(R0, R1, float(x)) for x in s[:, 0]]

    def target(i, s):
        """World foot target: planted at its measured place; a front foot, once the CoM is behind the rear feet (s > s_lift),
        rises LIFT and moves `back` toward the body, on a quintic; a rear foot slides to its symmetric place."""
        if i not in FRONT:
            return F0[i] + ml.scaling('quintic', s)[0] * (Fs[i] - F0[i])      # the rear feet slide into line (up to 3 cm)
        u = ml.scaling('quintic', np.clip((s - s_lift) / (1.0 - s_lift), 0, 1))[0]
        return F0[i] + u * np.array([-back, 0.0, LIFT])

    def curve(i):
        def fn(s):
            p, R = pose(s)
            return np.array([Rk.T @ (target(i, float(sk)) - pk) for sk, pk, Rk in zip(np.asarray(s, float), p, R)])
        return fn
    return {l: curve(i) for i, l in enumerate(ml.trajectory.LEGS)}, p1, R1, F0, pose


def contact_pdg(kp=KP, kd=KD, ctrl_dt=CTRL_DT, feedforward=True):
    """tau = kp (q_d - q) + kd (v_d - v) + g_j - J_j^T f. f is the module 08 GRF QP over the contact points: for every collision
    geom within NEAR of the floor, the closest point (mujoco.mj_geomDistance), so feet, calves, thighs and rump corners count. The
    QP balances the weight about the CoM with the friction pyramid and the torque limits."""
    def make(m, ref):
        T, idx, mass = B.CachedTree(m), sim.index(m), float(m.body_subtreemass[1])
        geoms = [g for g in range(1, m.ngeom) if m.geom_contype[g] or m.geom_conaffinity[g]]
        lim = ml.Limits.from_model(m)
        ft = np.zeros(6)

        def points(d):
            out = []
            for g in geoms:
                if mujoco.mj_geomDistance(m, d, 0, g, 0.02, ft) < NEAR:
                    out.append((int(m.geom_bodyid[g]) - 1, ft[3:].copy()))
            return out

        def ctrl(m, d):
            q_d, v_d, _, _ = ref(d)
            q = d.qpos.copy()
            tau = kp * (q_d - q[7:]) + kd * (v_d - d.qvel[6:])
            P = points(d)
            g = T.gravity_torque(q)
            if not feedforward:
                return tau
            if not P:
                return tau + g[6:]
            c = B.com(T, q)
            xyz = np.array([p for _, p in P])
            J = contact_jacobian(T, q, P)
            Ai, bi = B.friction_rows(len(P), lim.mu)
            At, bt = B.torque_rows(J[:, 6:], g[6:], lim.tau_max * lim.torque_frac)
            f = B.solve_grf(B.wrench_matrix(xyz, c), np.r_[0, 0, mass * G, 0, 0, 0], np.vstack([Ai, At]), np.r_[bi, bt],
                            np.diag([1, 1, 1, 20, 20, 10.0]))[0]
            return tau + g[6:] - J[:, 6:].T @ f
        ctrl.dt = ctrl_dt
        return ctrl
    return make


def mat2quat(R):
    q = np.empty(4); mujoco.mju_mat2Quat(q, np.ascontiguousarray(R).ravel()); return q


def symmetric_rear(q):
    """Rear joints (6) with the left-right difference removed: the mean of the left leg and the mirrored right leg (hip sign flipped)."""
    S = np.array([-1.0, 1.0, 1.0])
    mean = 0.5 * (q[6:9] + q[9:12] * S)
    return np.r_[mean, mean * S]


# ---- contacts ---------------------------------------------------------------------------------------------------------------

def attitude(qpos):
    """(roll, pitch) deg of the base about its own x and y (pitch negative = nose up)."""
    R = quat_to_R(qpos[3:7])
    return float(np.degrees(np.arctan2(R[2, 1], R[2, 2]))), float(np.degrees(np.arcsin(np.clip(-R[2, 0], -1, 1))))


def floor_contacts(m, d):
    """[(geom, point (3,), normal force)] of every contact with the floor (geom 0) that carries force."""
    out, f6 = [], np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        if 0 not in (c.geom1, c.geom2):
            continue
        mujoco.mj_contactForce(m, d, i, f6)
        if f6[0] > 0:
            out.append((int(c.geom2 if c.geom1 == 0 else c.geom1), c.pos.copy(), float(f6[0])))
    return out


def classify(m, d, g, p):
    """'front' (front leg or foot), 'rear' (rear leg or foot), 'rump' (trunk box behind the base origin) or 'chest' (the rest of the
    trunk: box in front of the origin, head, chin)."""
    name = m.body(m.geom_bodyid[g]).name
    if name[:2] in ('FL', 'FR'):
        return 'front'
    if name[:2] in ('RL', 'RR'):
        return 'rear'
    return 'rump' if g == 6 and (quat_to_R(d.qpos[3:7]).T @ (p - d.qpos[:3]))[0] < 0 else 'chest'


def support_margin(m, d, T, fc=None):
    """Module 08 static margin of the true CoM over the hull of the force-carrying floor contacts of the rear legs and the rump
    (nan with fewer than three non-collinear points)."""
    fc = floor_contacts(m, d) if fc is None else fc
    P = [p[:2] for g, p, fn in fc if fn > 0.05 and classify(m, d, g, p) in ('rear', 'rump')]
    if len(P) < 3:
        return float('nan')
    H = B.hull(np.array(P))
    return B.margin(B.com(T, d.qpos.copy()), H) if len(H) >= 3 else float('nan')


# ---- the plan ---------------------------------------------------------------------------------------------------------------

def lateral(s):
    """m outward of the raised posture: 0 -> AMP -> 0, N_CYCLES times; starts and ends at rest (a cosine moved a quarter period)."""
    return AMP * 0.5 * (1.0 - np.cos(2 * np.pi * N_CYCLES * np.asarray(s, float)))


def plan(m, d):
    """PB12's movement with the hold replaced by the swing: sit back onto the rear calves with the feet planted (T_SIT), fold both
    front legs up (T_RAISE), swing them outward and inward together (T_SWING, FL along c, FR along mirror_curve(c)), unfold,
    stand (T_STAND). One Traj of the twelve joints. While the legs fold, the rear pair moves to identical joint angles
    (symmetric_rear): a left-right difference of the rear legs rolls the trunk (2.2 deg on seed 21 of the robustness probe, 3 of 20
    seeds above 2 deg without it). Returns (Traj, info)."""
    q0 = d.qpos[7:].copy()
    curves, p1, R1, F0, pose = sit_path(m, d)
    sit = ml.foot_paths(m, q0, curves, T_SIT, stance=(True,) * 4)          # stance flags only feed the checks
    q1 = sit.q[-1]
    up = q1.copy()
    for i in FRONT:
        up[3 * i + 1:3 * i + 3] = RAISE
    up[0], up[3] = 0.0, 0.0                                                # exactly mirrored front legs for the mirrored curves
    up[6:] = symmetric_rear(q1)                                            # identical rear legs: both calves lie at the same height
    mid = q1.copy()                                                        # calves folded first: the feet rise while the thighs are forward
    for i in FRONT:
        mid[3 * i + 2] = RAISE[1]
    mid[6:] = up[6:]
    fold = interpolate(q1, mid, T_CALF, stance=REAR_STANCE).then(interpolate(mid, up, T_RAISE - T_CALF, stance=REAR_STANCE))
    tL = legs(m)[0].fk(up[:3])
    cL = ml.parametric(lambda s: tL + np.outer(lateral(s), [0, 1, 0]))
    swing = ml.foot_paths(m, up, {'FL': cL, 'FR': ml.mirror_curve(cL)}, T_SWING, 'linear', stance=REAR_STANCE)
    mid2 = mid.copy()                                                      # back to the planted rear legs while the calves unfold
    mid2[6:] = q1[6:]
    unfold = interpolate(up, mid2, T_RAISE - T_CALF, stance=REAR_STANCE).then(interpolate(mid2, q1, T_CALF, stance=REAR_STANCE))
    stand = ml.foot_paths(m, q1, {l: (lambda c: lambda s: c(1.0 - s))(c) for l, c in curves.items()}, T_STAND, stance=(True,) * 4)
    tr = sit.then(fold).then(swing).then(unfold).then(stand)
    t = np.cumsum([0, T_SIT, T_RAISE, T_SWING, T_RAISE, T_STAND])
    return tr, dict(t_raised=t[2], t_swing0=t[2], t_swing1=t[3], t_unfolded=t[4], t_end=t[5], q_up=up, foot_left=tL.tolist())
