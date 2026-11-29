"""Balance of the standing Go2 from first principles: centre of mass, support polygon and static stability margin, ground
reaction force (GRF) distribution as a quadratic program with friction-pyramid and joint-torque constraints, a standing
balance controller built on it, the capture-point bound on a push, and the centroidal momentum matrix.

Dynamics come from module 05 (`dynamics.Tree`), the contact Jacobian from module 07 (`control.contact_jacobian`). The QP is
solved by `active_set_qp` below (primal active set). MuJoCo is used only to read model parameters; nothing here calls a MuJoCo
or Pinocchio function that computes a quantity this module teaches.

Conventions: q is MuJoCo's qpos (19), v is module 05's native velocity [v_base (body), omega_base (body), dq] (18). Contact
forces are what the ground applies to the feet, world frame, stacked FL, FR, RL, RR (12)."""
import pathlib, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
for p in (HERE.parent, HERE.parent / 'm04_kinematics', HERE.parent / 'm05_dynamics', HERE.parent / 'm07_control'):
    sys.path.insert(0, str(p))
from common import G, axis_angle_R, quat_to_R  # noqa: E402,F401
from dynamics import Tree, from_mj_vel, plucker, skew  # noqa: E402,F401  (module 05)
from control import contact_jacobian  # noqa: E402                    (module 07)

MU_FOOT = 0.8                       # MJCF foot friction (go2.xml, class "foot"); MuJoCo uses an elliptic cone (option cone=)
MU = MU_FOOT / np.sqrt(2)           # inscribed pyramid: |fx|, |fy| <= MU fz keeps |f_t| <= MU_FOOT fz in every direction
TAU_MAX = np.tile([23.7, 23.7, 45.43], 4)   # N m, MJCF actuator ctrlrange (hip, thigh, knee)
FZ_MAX = 150.0                      # N per foot, a cap that keeps the QP bounded; about 4 x the standing load


# ---- fundamental: centre of mass, support polygon, static margin ------------------------------------------------------------

def com(T, q):
    """Whole-body centre of mass (world) from the tree's forward kinematics and each body's mass and COM offset."""
    _, Rw, pw = T.kinematics(q)
    mass, c = T.m.body_mass[1:], T.m.body_ipos[1:]
    return mass @ np.array([p + R @ ci for R, p, ci in zip(Rw, pw, c)]) / mass.sum()


def hull(P):
    """Convex hull of 2-D points, counter-clockwise, no repeated first vertex (Andrew's monotone chain)."""
    P = sorted(map(tuple, np.asarray(P, float)[:, :2]))
    if len(P) < 3:
        return np.array(P)
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])  # noqa: E731

    def half(pts):
        h = []
        for p in pts:
            while len(h) >= 2 and cross(h[-2], h[-1], p) <= 0:
                h.pop()
            h.append(p)
        return h[:-1]
    return np.array(half(P) + half(P[::-1]))


def margin(c, V):
    """Static stability margin: signed distance from the ground projection of c to the nearest edge line of the CCW polygon V.
    Positive inside. Outside it is negative but is the distance to an edge line, not to the polygon (enough for the sign)."""
    c = np.asarray(c, float)[:2]
    E = np.roll(V, -1, axis=0) - V
    return float(np.min((E[:, 0] * (c[1] - V[:, 1]) - E[:, 1] * (c[0] - V[:, 0])) / np.linalg.norm(E, axis=1)))


def static_forces(P, c, mass):
    """Vertical foot loads that hold the robot still with no friction used: sum fz = m g and zero moment about the CoM
    projection (3 equations). With four feet the system is underdetermined by one; the minimum-norm solution is returned."""
    A = np.vstack([np.ones(len(P)), P[:, 0] - c[0], P[:, 1] - c[1]])
    return np.linalg.pinv(A) @ np.array([mass * G, 0.0, 0.0])


# ---- intermediate: GRF distribution QP --------------------------------------------------------------------------------------

def active_set_qp(H, g, A, b, x0, max_iter=300):
    """min 1/2 x^T H x + g^T x  s.t.  A x <= b, H positive definite, x0 feasible. Primal active set (Nocedal and Wright,
    Numerical Optimization, 2nd ed., algorithm 16.3). Module 04's qp_active_set is the same method; this one differs where the
    GRF problem needs it: a constraint blocks only if a_i p > 1e-10 |a_i| |p| (a row dependent on the working set gives
    a_i p = 0 up to rounding and must not enter, or the KKT matrix becomes singular), tied blocking constraints go to the lowest
    index (after Bland's rule; the leaving constraint is the most negative multiplier, so not Bland's rule in full), and
    stationarity is |p| < 1e-9 (1 + |x|) instead of 1e-12, because with all 12 forces pinned rounding leaves |p| ~ 1e-12 N
    when H ~ 1e3. Returns (x, multipliers (m,), iterations)."""
    x = np.array(x0, float); n, m = len(x), len(b)
    assert np.all(A @ x <= b + 1e-9), 'x0 must be feasible'
    an = np.linalg.norm(A, axis=1)
    W = []
    for it in range(1, max_iter + 1):
        Aw = A[W]
        K = np.block([[H, Aw.T], [Aw, np.zeros((len(W), len(W)))]])
        sol = np.linalg.lstsq(K, np.r_[-(H @ x + g), np.zeros(len(W))], rcond=None)[0]
        p, lam = sol[:n], sol[n:]
        pn = np.linalg.norm(p)
        if pn < 1e-9 * (1 + np.linalg.norm(x)):            # forces in N: a step below a nanonewton is a stationary point
            if len(W) == 0 or lam.min() >= -1e-10:
                y = np.zeros(m); y[W] = np.maximum(lam, 0)
                return x, y, it
            W.pop(int(np.argmin(lam)))
            continue
        Ap = A @ p
        cand = np.flatnonzero((Ap > 1e-10 * an * pn) & ~np.isin(np.arange(m), W))
        alpha, block = 1.0, None
        if len(cand):
            steps = np.maximum((b[cand] - A[cand] @ x) / Ap[cand], 0.0)
            k = int(np.argmin(steps))                     # argmin returns the first, i.e. lowest index, of ties
            if steps[k] < 1.0:
                alpha, block = steps[k], int(cand[k])
        x = x + alpha * p
        if block is not None:
            W.append(block)
    raise RuntimeError('active set did not converge')


def wrench_matrix(P, c):
    """6 x 3n map from foot forces to the net force and the moment about c: [sum f; sum (p_i - c) x f_i]."""
    return np.vstack([np.hstack([np.eye(3)] * len(P)), np.hstack([skew(p - c) for p in P])])


def friction_rows(n, mu=MU, fz_max=FZ_MAX, fz_min=0.0):
    """A f <= b for n feet: four pyramid faces |fx|, |fy| <= mu fz, and fz_min <= fz <= fz_max. 6 rows per foot."""
    face = np.array([[1, 0, -mu], [-1, 0, -mu], [0, 1, -mu], [0, -1, -mu], [0, 0, -1], [0, 0, 1]], float)
    A = np.kron(np.eye(n), face)
    b = np.tile([0, 0, 0, 0, -fz_min, fz_max], n).astype(float)
    return A, b


def torque_rows(Jj, g_j, tau_max=TAU_MAX):
    """Joint torques of the static stance model tau = g_j - Jj^T f (Jj: 12 x 12 joint columns of the contact Jacobian, g_j:
    joint gravity torques) kept within +-tau_max, as A f <= b. 24 rows."""
    return np.vstack([-Jj.T, Jj.T]), np.concatenate([tau_max - g_j, tau_max + g_j])


def solve_grf(Aw, w, Aineq, bineq, S=None, alpha=1e-3, beta=0.0, f_prev=None):
    """GRF QP: min (Aw f - w)^T S (Aw f - w) + alpha ||f||^2 + beta ||f - f_prev||^2  s.t.  Aineq f <= bineq.
    Returns (f, multipliers, iterations, start) where start names the feasible point the active set began from."""
    n = Aw.shape[1]
    S = np.eye(len(w)) if S is None else S
    f_prev = np.zeros(n) if f_prev is None else f_prev
    H = 2 * (Aw.T @ S @ Aw + (alpha + beta) * np.eye(n))
    g = -2 * (Aw.T @ S @ w + beta * f_prev)
    # feasible start: last solution, else equal vertical loads, else zero force (feasible whenever |g_j| <= tau_max)
    starts = [('prev', f_prev), ('even', np.tile([0, 0, max(w[2], 0) / (n // 3)], n // 3)), ('zero', np.zeros(n))]
    for name, x0 in starts:
        if np.all(Aineq @ x0 <= bineq + 1e-9):
            f, y, it = active_set_qp(H, g, Aineq, bineq, x0)
            return f, y, it, name
    raise ValueError('no feasible start: the joint gravity torques alone exceed the torque limits')


# ---- advanced: centroidal momentum -------------------------------------------------------------------------------------------

def centroidal_map(T, q):
    """Centroidal momentum matrix A_G (6 x nv) with h_G = A_G v = [linear momentum; angular momentum about the CoM], both in
    world axes. Per body, the spatial momentum I_i J_i v (body coordinates) is carried to the frame G at the CoM with world
    axes by the force transform X_G^T, then summed. Returns (A_G, CoM)."""
    J, Rw, pw = T.body_jacobians(q)
    c = com(T, q)
    A = np.zeros((6, T.nv))
    for i in range(T.nb):
        # ^iX_G maps motion vectors from G to body i; its transpose maps body-i forces (momenta) to G
        Xi = plucker(Rw[i], pw[i] - c)
        A += Xi.T @ T.I[i] @ J[i]
    return np.vstack([A[3:], A[:3]]), c          # Featherstone [n; f] -> [linear; angular]


def composite_inertia(T, q):
    """Locked whole-body rotational inertia about the CoM, world axes: d(angular momentum)/d(omega_world) with joints still."""
    A, _ = centroidal_map(T, q)
    R = quat_to_R(q[3:7])
    return A[3:, 3:6] @ R.T                      # native omega is body-frame: omega_b = R^T omega_w


# ---- capture point ----------------------------------------------------------------------------------------------------------

def capture_impulse(V, c, z, mass, direction, dt=0.0):
    """Linear inverted pendulum (LIP) bound on a push along `direction`, no stepping, CoP anywhere in the support polygon V.
    The robot can stop iff the capture point xi = c + c_dot / omega0 (omega0 = sqrt(g / z)) ends the push inside V. With the
    CoP held at the far edge, distance e along the ray, during a constant push of duration dt, the largest impulse is
        J = m omega0 e                                        (dt -> 0)
        J = m omega0^2 e dt exp(omega0 dt) / (exp(omega0 dt) - 1)      (dt > 0; README, Theory)
    Returns (J, e)."""
    u = np.asarray(direction, float)[:2]; u = u / np.linalg.norm(u)
    E = np.roll(V, -1, axis=0) - V
    e = np.inf
    for v0, ed in zip(V, E):                     # ray c + s u meets edge v0 + t ed
        M = np.array([u, -ed]).T
        if abs(np.linalg.det(M)) < 1e-12:
            continue
        s, t = np.linalg.solve(M, v0 - c[:2])
        if s > 0 and -1e-12 <= t <= 1 + 1e-12:
            e = min(e, s)
    w0 = np.sqrt(G / z)
    if dt == 0:
        return mass * w0 * e, e
    x = w0 * dt
    return mass * w0 * e * x * np.exp(x) / np.expm1(x), e


# ---- the standing balance controller -----------------------------------------------------------------------------------------

def rot_log(R):
    """Axis-angle vector of R (angle < pi)."""
    th = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2
    return w if th < 1e-9 else w * th / np.sin(th)


class CachedTree(Tree):
    """Module 05's Tree with a one-entry cache of the forward kinematics and body Jacobians, keyed on the bytes of q. One
    controller tick asks for the kinematics four times and the Jacobians twice at the same q; the cache returns the same
    arrays, so results are bit-identical. Callers must not modify the returned lists in place (none here or in module 05/07
    does)."""

    def kinematics(self, q):
        k = np.asarray(q, float).tobytes()
        if getattr(self, '_kin_q', None) != k:
            self._kin_q, self._kin = k, super().kinematics(q)
        return self._kin

    def body_jacobians(self, q):
        k = np.asarray(q, float).tobytes()
        if getattr(self, '_jac_q', None) != k:
            self._jac_q, self._jac = k, super().body_jacobians(q)
        return self._jac


class Balance:
    """Standing balance by GRF distribution (Bledt et al. 2018; Focchi et al. 2017). Each tick:
        F_d   = m (Kp (c_d - c) - Kd c_dot) + m g e_z                         desired net force on the CoM
        tau_d = I_c (Kr log(R_d R^T) - Kw omega)                              desired moment about the CoM
        f     = argmin GRF QP (wrench S-weighted, friction pyramid, torque limits)
        tau   = g_j(q) - J_j^T f                                              joint torques that make the feet push with f
    State is read from MuJoCo (qpos, qvel): this is a controller, not an estimator. Foot contact points are taken on the
    floor (z = 0) under each foot sphere centre. Gains are natural frequency and damping ratio of the CoM and of the tilt."""

    def __init__(self, m, wn=8.0, zeta=1.0, wn_r=10.0, zeta_r=1.0, S=(1, 1, 1, 20, 20, 10), alpha=1e-3, beta=0.0,
                 mu=MU, tau_max=TAU_MAX, fz_max=FZ_MAX):
        import sim
        self.T, self.idx, self.mass = CachedTree(m), sim.index(m), float(m.body_subtreemass[1])
        self.kp, self.kd, self.kr, self.kw = wn ** 2, 2 * zeta * wn, wn_r ** 2, 2 * zeta_r * wn_r
        self.S, self.alpha, self.beta = np.diag(S).astype(float), alpha, beta
        self.mu, self.tau_max, self.fz_max = mu, tau_max, fz_max
        self.c_d = self.R_d = None
        self.f, self.log = None, []

    def set_target(self, m, d):
        """Hold the current CoM and base orientation."""
        self.c_d = com(self.T, d.qpos); self.R_d = quat_to_R(d.qpos[3:7])

    def __call__(self, m, d):
        T, q = self.T, d.qpos.copy()
        v = from_mj_vel(q, d.qvel)
        if self.c_d is None:
            self.set_target(m, d)
        A, c = centroidal_map(T, q)
        R = quat_to_R(q[3:7])
        cdot = A[:3] @ v / self.mass
        Ic = A[3:, 3:6] @ R.T
        w_world = R @ v[3:6]
        F = self.mass * (self.kp * (self.c_d - c) - self.kd * cdot + np.array([0, 0, G]))
        M = Ic @ (self.kr * rot_log(self.R_d @ R.T) - self.kw * w_world)
        P = d.geom_xpos[self.idx.feet].copy(); P[:, 2] = 0.0
        feet = [(m.geom_bodyid[g] - 1, p) for g, p in zip(self.idx.feet, P)]
        J = contact_jacobian(T, q, feet)
        g = T.gravity_torque(q)
        Ai, bi = friction_rows(4, self.mu, self.fz_max)
        At, bt = torque_rows(J[:, 6:], g[6:], self.tau_max)
        f, y, it, start = solve_grf(wrench_matrix(P, c), np.r_[F, M], np.vstack([Ai, At]), np.r_[bi, bt], self.S,
                                    self.alpha, self.beta, self.f)
        self.f = f
        tau = g[6:] - J[:, 6:].T @ f
        self.log.append(dict(t=d.time, f=f.reshape(4, 3), w_d=np.r_[F, M], tau=tau, it=it, start=start,
                             active=int(np.sum(y > 1e-9))))
        return tau
