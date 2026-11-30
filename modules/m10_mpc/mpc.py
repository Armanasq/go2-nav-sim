"""Convex model-predictive control (MPC) of the Go2 on a single-rigid-body (SRB) model, after Di Carlo et al. (IROS 2018),
from first principles: the SRB model and its exact zero-order-hold discretisation, the condensed QP over a horizon of
ground-reaction forces with the friction pyramid, an ADMM QP solver written here (OSQP's splitting, with polishing), the MPC
stance controller that replaces module 09's one-step force QP, a whole-body QP below it that maps the planned forces to
joint torques with module 05's mass matrix, and a trajectory optimiser for a short body motion (sequential convex
programming on the same model, checked against a nonlinear SRB rollout).

Reused, not rewritten: module 09 `Locomotion` (gait scheduler, Raibert footholds, Bezier swing, command integration with the
anti-windup clip), module 08 `friction_rows`, `torque_rows`, `active_set_qp` (the exact reference solver), `com`,
`composite_inertia`. MuJoCo is used only to read model parameters and, in the controller, the simulated state.

State x = [Theta (roll, pitch, yaw ZYX), p (CoM, world), omega (world), v (CoM, world), g] (13); input u = stacked ground
forces on the stance feet (world frame, what the ground applies to the foot). Units: rad, m, rad/s, m/s, m/s^2, N."""
import pathlib, sys, time
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
for p in (HERE.parent, HERE.parent / 'm09_locomotion'):
    sys.path.insert(0, str(p))
from common import G, quat_to_R  # noqa: E402
import locomotion as L9  # noqa: E402                                     (module 09)
from dynamics import from_mj_vel  # noqa: E402                            (module 05, on the path via module 08)
B8 = L9.B                                                             # module 08
skew = B8.skew

NX = 13
TH, POS, OM, VEL, GR = slice(0, 3), slice(3, 6), slice(6, 9), slice(9, 12), 12


def rotz(a):
    return L9.rotz(a)


def rpy_of(R):
    """ZYX Euler angles (roll, pitch, yaw) of R = Rz(yaw) Ry(pitch) Rx(roll)."""
    return np.array([np.arctan2(R[2, 1], R[2, 2]), -np.arcsin(np.clip(R[2, 0], -1, 1)), np.arctan2(R[1, 0], R[0, 0])])


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# ---- the single-rigid-body model ---------------------------------------------------------------------------------------------

def srb_continuous(psi, r, I_b, mass):
    """x_dot = A_c x + B_c u, linearised at roll = pitch = 0 and yaw psi (README, Theory). r: (n, 3) lever arms p_i - c of
    the n stance feet (world). I_b: inertia about the CoM in the yaw-aligned frame. Returns A_c (13, 13), B_c (13, 3n)."""
    Rz = rotz(psi)
    Iw_inv = np.linalg.inv(Rz @ I_b @ Rz.T)
    A = np.zeros((NX, NX))
    A[TH, OM] = Rz.T                       # Theta_dot = Rz(psi)^T omega   (small roll and pitch)
    A[POS, VEL] = np.eye(3)                # p_dot = v
    A[11, GR] = -1.0                       # v_z_dot = -g + sum f_z / m
    n = len(r)
    Bc = np.zeros((NX, 3 * n))
    for i in range(n):
        Bc[OM, 3 * i:3 * i + 3] = Iw_inv @ skew(r[i])     # omega_dot = I_w^-1 sum r_i x f_i (gyroscopic term dropped)
        Bc[VEL, 3 * i:3 * i + 3] = np.eye(3) / mass       # v_dot = sum f_i / m - g e_z
    return A, Bc


def discretise(A, Bc, dt, method='zoh'):
    """Zero-order hold: exp([[A, B], [0, 0]] dt) = I + M dt + M^2 dt^2 / 2 exactly, because M^3 = 0 for this model
    (README). method='euler' keeps only the first-order term."""
    if method == 'euler':
        return np.eye(len(A)) + A * dt, Bc * dt
    return np.eye(len(A)) + A * dt + A @ A * dt ** 2 / 2, Bc * dt + A @ Bc * dt ** 2 / 2


def condense(As, Bs):
    """Stack x_{k+1} = A_k x_k + B_k u_k, k = 0..N-1, into X = Aqp x_0 + Bqp U with X = [x_1; ...; x_N] and
    U = [u_0; ...; u_{N-1}] (u_k may have a different length per step). Returns Aqp (13N, 13), Bqp (13N, sum n_k)."""
    N = len(As); widths = [b.shape[1] for b in Bs]; offs = np.r_[0, np.cumsum(widths)]
    Aqp = np.zeros((NX * N, NX)); Bqp = np.zeros((NX * N, offs[-1]))
    Phi = np.eye(NX); prev = None
    for k in range(N):
        Phi = As[k] @ Phi
        Aqp[NX * k:NX * k + NX] = Phi
        row = np.zeros((NX, offs[-1]))
        if prev is not None:
            row[:, :offs[k]] = As[k] @ prev[:, :offs[k]]
        row[:, offs[k]:offs[k + 1]] = Bs[k]
        Bqp[NX * k:NX * k + NX] = row; prev = row
    return Aqp, Bqp


def rollout(As, Bs, x0, U):
    """Step-by-step prediction, the definition that `condense` must reproduce."""
    X, x, o = [], np.asarray(x0, float), 0
    for A, Bk in zip(As, Bs):
        x = A @ x + Bk @ U[o:o + Bk.shape[1]]; o += Bk.shape[1]; X.append(x)
    return np.array(X)


def srb_nonlinear_rhs(mass, I_b, feet, force_fn):
    """Full SRB: R_dot = [omega]x R, d/dt (I_w omega) = sum r_i x f_i, p_ddot = sum f / m - g. State y = [p, v, R (9), omega]
    with I_w = R I_b R^T; used only to check the linearised model (scipy solve_ivp integrates it)."""
    I_inv = np.linalg.inv(I_b)

    def rhs(t, y):
        p, v, R, w = y[:3], y[3:6], y[6:15].reshape(3, 3), y[15:18]
        f = force_fn(t)                                   # (n, 3)
        Iw = R @ I_b @ R.T
        M = sum(np.cross(feet[i] - p, f[i]) for i in range(len(f)))
        w_dot = R @ I_inv @ R.T @ (M - np.cross(w, Iw @ w))
        return np.r_[v, f.sum(0) / mass - [0, 0, G], (skew(w) @ R).ravel(), w_dot]
    return rhs


# ---- a QP solver: ADMM with OSQP's splitting, plus active-set polishing --------------------------------------------------------

def qp_admm(P, q, A, b, x0=None, y0=None, rho=None, sigma=1e-6, alpha=1.6, eps_abs=1e-4, eps_rel=1e-5, max_iter=4000,
            adapt_every=25, polish=True):
    """min 1/2 x^T P x + q^T x  s.t.  A x <= b.  Splitting of Stellato et al. (2020): z = A x, z <= b, iterate
        (P + sigma I + rho A^T A) x~ = sigma x - q + A^T (rho z - y)            (one cached Cholesky factor)
        z~ = A x~;   x <- a x~ + (1 - a) x;   z+ = min(a z~ + (1 - a) z + y / rho, b);   y <- y + rho (a z~ + (1 - a) z - z+)
    stop when ||A x - z||inf and ||P x + q + A^T y||inf are below eps_abs + eps_rel * scale; rho adapted from the ratio of
    the two residuals (refactor only when it changes by > 5x). Polishing solves the equality-constrained KKT system on the
    rows with y > 0 or on their bound (adding rows it violates, up to 5 rounds) and keeps the result if it is feasible and
    has non-negative multipliers or is no worse (exact solution when the active set is right).
    Returns (x, y, info) with info = dict(iters, polished, refactors, r_prim, r_dual)."""
    n, mrow = P.shape[0], A.shape[0]
    x = np.zeros(n) if x0 is None else np.array(x0, float)
    y = np.zeros(mrow) if y0 is None else np.array(y0, float)
    z = np.minimum(A @ x, b)
    AtA = A.T @ A
    refactors = 0
    if rho is None:                       # scale rho to the problem: 0.002 tr(P) / tr(A^T A) (README, solver tuning)
        rho = 2e-3 * np.trace(P) / max(np.trace(AtA), 1e-12)

    def factor(rho):
        # ponytail: explicit inverse of the n x n (n <= ~500) system, one matrix-vector product per iteration in numpy;
        # a sparse LDL^T (OSQP's choice) is the upgrade when n grows
        Lc = np.linalg.cholesky(P + sigma * np.eye(n) + rho * AtA)
        Li = np.linalg.inv(Lc)
        return Li.T @ Li

    def solve(Ki, r):
        return Ki @ r
    Lc = factor(rho); refactors += 1
    r_p = r_d = np.inf
    for it in range(1, max_iter + 1):
        xt = solve(Lc, sigma * x - q + A.T @ (rho * z - y))
        zt = A @ xt
        x = alpha * xt + (1 - alpha) * x
        zr = alpha * zt + (1 - alpha) * z
        z_new = np.minimum(zr + y / rho, b)
        y = y + rho * (zr - z_new); z = z_new
        if it % 5 == 0 or it == max_iter:
            Ax, Px, Aty = A @ x, P @ x, A.T @ y
            r_p = np.abs(Ax - z).max(); r_d = np.abs(Px + q + Aty).max()
            sp = max(np.abs(Ax).max(), np.abs(z).max()); sd = max(np.abs(Px).max(), np.abs(Aty).max(), np.abs(q).max())
            if r_p <= eps_abs + eps_rel * sp and r_d <= eps_abs + eps_rel * sd:
                break
            if it % adapt_every == 0:
                ratio = np.sqrt((r_p / (sp + 1e-12)) / (r_d / (sd + 1e-12) + 1e-12))
                rho_new = float(np.clip(rho * ratio, 1e-6, 1e6))
                if rho_new > 5 * rho or rho_new < rho / 5:
                    rho = rho_new; Lc = factor(rho); refactors += 1
    info = dict(iters=it, polished=False, refactors=refactors, r_prim=float(r_p), r_dual=float(r_d), rho=rho)
    if polish:
        # rows with y > 0, or on their bound, are the guessed active set. At a foot with f = 0, f_z >= 0 and all four pyramid faces are active
        # on 3 variables: the KKT matrix is singular. Least squares gives a solution of the consistent system; it is kept
        # when it is feasible and its objective is no worse than the ADMM iterate's (then it is at least as good a solution).
        act = np.flatnonzero((y > 1e-9 * max(1.0, np.abs(y).max())) | (A @ x > b - 1e-7 * (1 + np.abs(b))))
        obj = lambda v: 0.5 * v @ P @ v + q @ v
        tol_b = 1e-9 * (1 + np.abs(b))
        for rnd in range(5):                  # rows the polished point violates were active too: add them, re-solve
            Aa = A[act]
            K = np.block([[P, Aa.T], [Aa, np.zeros((len(act), len(act)))]])
            sol = np.linalg.lstsq(K, np.r_[-q, b[act]], rcond=None)[0]
            xp, la = sol[:n], sol[n:]
            bad = np.flatnonzero(A @ xp > b + tol_b)
            if len(bad) == 0:
                break
            act = np.union1d(act, bad)
        viol_p = float(np.max(A @ xp - b - tol_b)); d_obj = float(obj(xp) - obj(x))
        info.update(polish_viol=viol_p, polish_dobj=d_obj, n_active=int(len(act)), polish_rounds=rnd + 1)
        # feasible and y >= 0 is the KKT certificate of optimality; the objective test covers degenerate active sets, whose
        # least-squares multipliers are not unique. Comparing objectives alone fails: the ADMM iterate is ~1e-3 N
        # infeasible and so can undercut the true optimum (10% of trot solves were rejected that way)
        dual_ok = len(la) == 0 or la.min() >= -1e-8 * (1 + np.abs(la).max())
        if viol_p <= 0 and (dual_ok or d_obj <= 1e-12 * (1 + abs(obj(x)))):
            x = xp; y = np.zeros(mrow); y[act] = np.maximum(la, 0); info['polished'] = True
    return x, y, info


# ---- the MPC problem ------------------------------------------------------------------------------------------------------------

class MPCProblem:
    """Builds and solves the condensed QP over N steps of dt seconds:
        min_U  sum_k ||x_{k+1} - x_ref,k+1||_Q^2 + alpha ||u_k||^2     s.t.  friction pyramid and fz bounds on each stance
               force, joint-torque limits on the first step, swing-foot forces absent (columns removed).
    Q: 13 diagonal weights. Returns per-step forces (N, 4, 3) and diagnostics."""

    def __init__(self, mass, I_b, N=10, dt=0.04, Q=None, alpha=1e-5, mu=B8.MU, fz_max=B8.FZ_MAX, fz_min=0.0,
                 method='zoh', solver='admm'):
        self.mass, self.I_b, self.N, self.dt = mass, I_b, int(N), float(dt)
        self.Q = np.asarray(Q if Q is not None else DEFAULT_Q, float)
        self.alpha, self.mu, self.fz_max, self.fz_min, self.method, self.solver = alpha, mu, fz_max, fz_min, method, solver
        self.U_prev = None; self.y_prev = None; self.last = None

    def build(self, x0, Xref, feet, mask, psi_lin, torque=None):
        """feet (N, 4, 3) contact points (world), mask (N, 4) stance, psi_lin (N,) yaw of the linearisation, Xref (N, 13).
        torque: optional (Jj, g_j, tau_max) for the stance feet of step 0, as in module 08's torque_rows.
        Returns H, g, Aineq, bineq, and the bookkeeping to expand U."""
        As, Bs = [], []
        for k in range(self.N):
            st = np.flatnonzero(mask[k])
            p_ref = x0[POS] if k == 0 else Xref[k - 1, POS]              # CoM at the start of step k (reference)
            r = feet[k, st] - p_ref
            A, Bc = srb_continuous(psi_lin[k], r, self.I_b, self.mass)
            Ad, Bd = discretise(A, Bc, self.dt, self.method)
            As.append(Ad); Bs.append(Bd)
        Aqp, Bqp = condense(As, Bs)
        Lw = np.tile(self.Q, self.N)
        BL = Bqp.T * Lw
        nU = Bqp.shape[1]
        H = 2 * (BL @ Bqp + self.alpha * np.eye(nU))
        g = 2 * BL @ (Aqp @ x0 - Xref.ravel())
        counts = mask.sum(1).astype(int)
        Af, bf = B8.friction_rows(int(counts.sum()), self.mu, self.fz_max, self.fz_min)
        if torque is not None and counts[0] > 0:
            Jj, gj, tmax = torque
            At, bt = B8.torque_rows(Jj, gj, tmax)
            At_full = np.zeros((len(At), nU)); At_full[:, :3 * counts[0]] = At
            Af, bf = np.vstack([Af, At_full]), np.r_[bf, bt]
        return dict(H=H, g=g, A=Af, b=bf, Aqp=Aqp, Bqp=Bqp, As=As, Bs=Bs, counts=counts, mask=mask)

    def solve(self, x0, Xref, feet, mask, psi_lin, torque=None, warm=None):
        t0 = time.perf_counter()
        qp = self.build(x0, Xref, feet, mask, psi_lin, torque)
        t1 = time.perf_counter()
        nU = qp['H'].shape[0]
        if self.solver == 'active_set':
            U = B8.active_set_qp(qp['H'], qp['g'], qp['A'], qp['b'], np.zeros(nU))[0]
            info = dict(iters=0, polished=True)
        else:
            x_w = warm if warm is not None and len(warm) == nU else None
            U, y, info = qp_admm(qp['H'], qp['g'], qp['A'], qp['b'], x0=x_w)
        t2 = time.perf_counter()
        F = np.zeros((self.N, 4, 3)); o = 0
        for k in range(self.N):
            st = np.flatnonzero(mask[k]); F[k, st] = U[o:o + 3 * len(st)].reshape(-1, 3); o += 3 * len(st)
        Xpred = (qp['Aqp'] @ x0 + qp['Bqp'] @ U).reshape(self.N, NX)
        self.last = dict(qp=qp, U=U, F=F, Xpred=Xpred, t_build=t1 - t0, t_solve=t2 - t1, n=nU, m=len(qp['b']),
                         info=info, inputs=(x0, Xref, feet, mask, psi_lin, torque))
        return F


# Weights on Theta (roll, pitch, yaw; rad^-2), p (x, y, z; m^-2), omega (s^2/rad^2), v (s^2/m^2), g (unused); alpha = 1e-5
# N^-2 on the forces. FIRST_Q was the first guess; DEFAULT_Q came out of one tuning pass (position x 3, yaw x 4, omega x 10)
# on the trot in place, 0.3 m/s sideways and 1.0 m/s forward, frozen before the comparison runs (README, Implementation).
FIRST_Q = np.array([200, 200, 50, 300, 300, 1000, 1, 1, 1, 20, 20, 20, 0], float)
DEFAULT_Q = np.array([200, 200, 200, 900, 900, 1000, 10, 10, 10, 20, 20, 20, 0], float)


# ---- the controller: module 09 with the stance QP replaced by the MPC ---------------------------------------------------------

class MPCLocomotion(L9.Locomotion):
    """Module 09's controller (scheduler, Raibert footholds, swing PD, command integration and its anti-windup clip) with the
    stance forces taken from the MPC plan instead of module 08's one-step QP. The MPC is re-solved every `every` control
    ticks and whenever the stance mask changes; between solves the force of the plan step that contains the current time is
    applied. Swing torques are module 09's, unchanged. `ref_fn(t) -> (Xref (N, 13))` overrides the command reference (used
    to track an optimised body trajectory).
    Two defaults differ from module 09 (README, Failure analysis, "The push limit moved with module 09's touchdown work"):
    `d_st` = 0, because the stance foot damper added on top of the plan raised the 0.6 m/s roll peak-to-peak from 0.69 to
    1.45 deg (module 09's own damper never reaches the MPC, whose stance torques replace module 09's), and the foothold
    gain is scaled by `k_scale` = 0.8, because the plan already decelerates the body during the swing, so the full
    capture-point step of module 09 overshoots after a hard push."""

    def __init__(self, m, gait, N=10, dt_mpc=0.04, every=5, Q=None, alpha=1e-5, method='zoh', solver='admm',
                 torque_rows=True, d_st=(0.0, 0.0, 0.0), k_scale=0.8, **kw):
        super().__init__(m, gait, d_st=d_st, **kw)
        if 'k_raibert' not in kw:
            self.k_raibert *= k_scale
        # ponytail: module 09's own stance QP still runs inside super().__call__ and its forces are discarded; without its
        # torque rows it always has the feasible start f = 0, so it cannot raise while the robot falls (it did, at 35 N s).
        # Skipping it needs an edit to module 09; the MPC enforces the torque limits itself (step 0 rows below).
        self.torque_limits = False
        self.mpc = MPCProblem(self.mass, self.I_b, N, dt_mpc, Q, alpha, self.mu, self.fz_max, method=method,
                              solver=solver)
        self.every, self.use_torque_rows = int(every), torque_rows
        self.tick = 0; self.plan = None; self.t_plan = 0.0; self.mask_plan = None
        self.ref_fn = None; self.solve_log = []; self.f_mpc = np.zeros((4, 3)); self._mask_full = None

    # predicted touchdown point of leg i at time t_td for a leg that is not swinging now (module 09's Raibert rule on the
    # reference: the hip where the reference puts it, plus half the stance stroke)
    def _foothold(self, i, p_base_ref, yaw_ref, v_d):
        hip = p_base_ref + rotz(yaw_ref) @ self.r_nom[i]
        T_st = self.gait.duty[i] * self.gait.period
        xy = L9.raibert_foothold(hip, v_d[:2], v_d[:2], self.cmd[2], T_st, self.k_raibert, self.h_com, self.stroke)
        return np.r_[xy, 0.0]

    def horizon(self, t, q, P, stance):
        """Contact schedule, contact points and reference over the horizon starting at t (README, Implementation)."""
        N, dt = self.mpc.N, self.mpc.dt
        c = B8.com(self.T, q)
        off = c - q[:3]                                                   # CoM offset from the base origin, world
        mask = np.array([self.gait.state(t + k * dt + 1e-9)[0] for k in range(N)])
        mask[0] = stance
        feet = np.zeros((N, 4, 3)); cur = P.copy(); cur[:, 2] = 0.0
        touched = np.zeros(4, bool); prev = stance.copy()
        Xref = np.zeros((N, NX)); psi = np.zeros(N)
        p_b = self.p_d + rotz(self.yaw_d) @ np.r_[self.xy_offset, 0]
        yaw = self.yaw_d
        for k in range(N):
            v_d = rotz(yaw) @ np.r_[self.cmd[:2], 0]
            for i in range(4):
                if mask[k, i] and not prev[i]:                            # touchdown during the horizon
                    if not stance[i] and not touched[i]:
                        cur[i] = np.r_[self.p_target[i, :2], 0.0]          # the swing foot's current Raibert target
                    else:
                        cur[i] = self._foothold(i, p_b, yaw, v_d)
                    touched[i] = True
            prev = mask[k].copy()
            feet[k] = cur; psi[k] = yaw
            p_b = p_b + v_d * dt; yaw = yaw + self.cmd[2] * dt
            Xref[k, TH] = [0, 0, yaw]; Xref[k, POS] = np.r_[p_b[:2], self.height] + off
            Xref[k, OM] = [0, 0, self.cmd[2]]; Xref[k, VEL] = rotz(yaw) @ np.r_[self.cmd[:2], 0]; Xref[k, GR] = G
        return mask, feet, Xref, psi, c

    def state(self, q, v_w, w_w, R, c):
        rpy = rpy_of(R); rpy[2] = self.yaw_d + wrap(rpy[2] - self.yaw_d)
        return np.r_[rpy, c, w_w, v_w + np.cross(w_w, c - q[:3]), G]

    def __call__(self, m, d):
        tau = super().__call__(m, d)                    # swing legs, command integration; its stance torques are replaced
        q, t = d.qpos.copy(), d.time
        R = quat_to_R(q[3:7]); v_w, w_w = d.qvel[:3].copy(), R @ d.qvel[3:6]
        stance = self.stance
        st = np.flatnonzero(stance)
        P, J, Vf = self.feet(q, v_w, w_w, R)
        changed = self.mask_plan is None or not np.array_equal(stance, self.mask_plan)
        if self.plan is None or changed or self.tick % self.every == 0:
            mask, feet, Xref, psi, c = self.horizon(t, q, P, stance)
            if self.ref_fn is not None:
                Xref = self.ref_fn(t, self)
            x0 = self.state(q, v_w, w_w, R, c)
            torque = None
            if self.use_torque_rows and len(st):
                g = self.T.gravity_torque(q)[6:]
                Jj = np.zeros((3 * len(st), 3 * len(st)))
                for k, i in enumerate(st):
                    Jj[3 * k:3 * k + 3, 3 * k:3 * k + 3] = J[i]
                gs = np.concatenate([g[3 * i:3 * i + 3] + self.b[3 * i:3 * i + 3] * self._dq[3 * i:3 * i + 3] for i in st])
                torque = (Jj, gs, np.concatenate([B8.TAU_MAX[3 * i:3 * i + 3] for i in st]))
            warm = None
            if self.plan is not None and np.array_equal(mask, self._mask_full):
                warm = self.mpc.last['U']
            self.plan = self.mpc.solve(x0, Xref, feet, mask, psi, torque, warm)
            self._mask_full = mask
            self.t_plan, self.mask_plan = t, stance.copy()
            lst = self.mpc.last
            self.solve_log.append((t, lst['t_build'], lst['t_solve'], lst['n'], lst['info']['iters'],
                                   lst['info']['polished']))
        self.tick += 1
        k = min(int((t - self.t_plan) / self.mpc.dt + 1e-9), self.mpc.N - 1)
        f = self.plan[k] * stance[:, None]
        if len(st):
            g = self.T.gravity_torque(q)[6:]
            for i in st:
                sl = slice(3 * i, 3 * i + 3)
                f[i] = f[i] + self.d_st * Vf[i]                  # module 09's stance foot damper, on top of the plan
                tau[sl] = g[sl] - J[i].T @ f[i] + self.b[sl] * self._dq[sl]
        self.f = f; self.f_mpc = f
        return tau


# ---- trajectory optimisation of a short body motion ------------------------------------------------------------------------------

def optimise_body_motion(mass, I_b, feet, x0, x_goal, T_move, T_hold, dt=0.01, w_run=None, w_goal=None, alpha=1e-6,
                         mu=B8.MU, fz_max=B8.FZ_MAX, z_band=None, iters=10, tol=1e-6):
    """Body motion with all four feet fixed at `feet` (4, 3): reach x_goal at T_move and hold it until T_move + T_hold, with
    the friction pyramid and fz bounds on every force and optionally a CoM height band z_band = (z_lo, z_hi) at every knot.
    Cost: sum_k ||x_{k+1} - x_goal||^2_{W_k} + alpha ||u_k||^2 with W_k = w_run before T_move (attitude and height only: the
    path is free) and w_goal from T_move on. Sequential convex programming: the lever arms r_i = p_i - c_k and the yaw of the
    linearisation come from the previous iterate, the QP is re-solved, until the CoM path moves less than tol (m).
    Returns dict(X (N + 1, 13), F (N, 4, 3), t (N + 1,), iters, history, N_move, dt)."""
    N_move, N = int(round(T_move / dt)), int(round((T_move + T_hold) / dt))
    w_run = np.asarray(w_run if w_run is not None else [10, 10, 10, 0, 0, 10, 0.1, 0.1, 0.1, 0, 0, 0, 0], float)
    w_goal = np.asarray(w_goal if w_goal is not None else [1e3, 1e3, 1e3, 1e5, 1e5, 1e5, 10, 10, 10, 1e3, 1e3, 1e3, 0], float)
    W = np.array([w_run if k + 1 < N_move else w_goal for k in range(N)])
    Xref = np.tile(x_goal, (N, 1))
    Xprev = np.tile(x0, (N, 1))
    hist, U, nU = [], None, 12 * N
    Af, bf = B8.friction_rows(4 * N, mu, fz_max)
    for it in range(1, iters + 1):
        As, Bs = [], []
        for k in range(N):
            xs = x0 if k == 0 else Xprev[k - 1]
            A, Bc = srb_continuous(xs[2], feet - xs[POS], I_b, mass)
            Ad, Bd = discretise(A, Bc, dt)
            As.append(Ad); Bs.append(Bd)
        Aqp, Bqp = condense(As, Bs)
        BL = Bqp.T * W.ravel()
        H = 2 * (BL @ Bqp + alpha * np.eye(nU)); g = 2 * BL @ (Aqp @ x0 - Xref.ravel())
        A_, b_ = Af, bf
        if z_band is not None:
            rows = Bqp[POS.start + 2::NX]; base = (Aqp @ x0)[POS.start + 2::NX]
            A_ = np.vstack([Af, rows, -rows]); b_ = np.r_[bf, z_band[1] - base, base - z_band[0]]
        U, _, info = qp_admm(H, g, A_, b_, x0=U, eps_abs=1e-6, eps_rel=1e-7, max_iter=20000)
        X = (Aqp @ x0 + Bqp @ U).reshape(N, NX)
        step = np.abs(X[:, POS] - Xprev[:, POS]).max()
        hist.append(dict(iter=it, step_m=float(step), qp_iters=info['iters'], polished=info['polished'],
                         polish_viol=info.get('polish_viol'), polish_dobj=info.get('polish_dobj'), r_prim=info['r_prim']))
        Xprev = X
        if step < tol:
            break
    return dict(X=np.vstack([x0, X]), F=U.reshape(N, 4, 3), t=np.arange(N + 1) * dt, iters=it, history=hist,
                N_move=N_move, dt=dt, As=As, Bs=Bs)


# ---- whole-body control below the MPC ---------------------------------------------------------------------------------------------

SWING_MASS = 0.536        # kg, vertical operational mass of a Go2 foot (module 09, Theory, swing-leg bandwidth)


def wbc_solve(T, q, v, pts, bodies, stance, a_feet, f_ref, wdot_des, w_f=1.0, w_w=100.0, mu=B8.MU, fz_max=B8.FZ_MAX):
    """Whole-body inverse dynamics with the full mass matrix of module 05 (README, Theory, "Whole-body control"):
        M(q) a + h(q, v) = S^T tau + J_c^T f                       floating-base dynamics, native coordinates
        J_i a + Jdot_i v = a_i                                     every foot: 0 in stance, the swing task otherwise
    Each leg has 3 joints and 3 foot rows, so the joint accelerations follow from the base acceleration a_b:
        a = T_m a_b + t_0,   leg i: qdd_i = J_ij^-1 (a_i - Jdot_i v - J_ib a_b)
    and the 6 unactuated rows give a_b as an affine function of the stance forces:
        (M_b T_m) a_b = J_cb^T f - h_b - M_b t_0   =>   a_b = G f + a_0.
    The forces solve  min w_f |f - f_ref|^2 + w_w |omega_dot_b(f) - wdot_des|^2  s.t. friction pyramid  (module 08's active
    set), then tau = (M a + h - J_c^T f)[6:]. pts: (4, 3) foot sphere centres (world); bodies: tree index of each calf;
    a_feet: (4, 3) desired foot accelerations (world); f_ref: (4, 3) MPC forces; wdot_des: trunk angular acceleration (base
    frame) the SRB predicts for f_ref. Returns (tau (12,), f (4, 3), a (18,), parts dict)."""
    M = T.crba(q); h = T.bias(q, v)
    Js = [T.point_jacobian(q, bodies[i], pts[i]) for i in range(4)]
    gam = [T.point_bias_acceleration(q, v, bodies[i], pts[i]) for i in range(4)]
    Tm = np.zeros((T.nv, 6)); Tm[:6] = np.eye(6); t0 = np.zeros(T.nv)
    for i in range(4):
        d = slice(6 + 3 * i, 9 + 3 * i)
        Jl = Js[i][:, d]                                  # 3 x 3 leg block: invertible away from the knee singularity
        Tm[d] = -np.linalg.solve(Jl, Js[i][:, :6]); t0[d] = np.linalg.solve(Jl, a_feet[i] - gam[i])
    st = np.flatnonzero(stance); n = len(st)
    Jc = np.vstack([Js[i] for i in st]) if n else np.zeros((0, T.nv))
    Lam = M[:6] @ Tm                                      # trunk inertia seen through the leg constraints (6 x 6)
    Gf = np.linalg.solve(Lam, Jc[:, :6].T); a0 = np.linalg.solve(Lam, -h[:6] - M[:6] @ t0)
    fs = np.zeros(0)
    if n:
        Gw, aw = Gf[3:], a0[3:]                           # native base acceleration: [v_dot_b; omega_dot_b]
        H = 2 * (w_f * np.eye(3 * n) + w_w * Gw.T @ Gw)
        g = 2 * (-w_f * f_ref[st].ravel() + w_w * Gw.T @ (aw - wdot_des))
        A, b = B8.friction_rows(n, mu, fz_max)
        fs = B8.active_set_qp(H, g, A, b, np.zeros(3 * n))[0]   # f = 0 is a feasible start
    a = Tm @ (Gf @ fs + a0) + t0
    tau = (M @ a + h - Jc.T @ fs)[6:]
    f = np.zeros((4, 3)); f[st] = fs.reshape(-1, 3)
    return tau, f, a, dict(M=M, h=h, Jc=Jc, Js=Js, gam=gam)


class WBCLocomotion(MPCLocomotion):
    """The MPC of `MPCLocomotion` with its stance forces and module 09's swing targets passed through `wbc_solve` instead
    of the static map tau = g - J^T f (stance) and the Cartesian PD tau = g + J^T F (swing). Swing feet track the same Bezier
    curve with its feed-forward acceleration and module 09's gains per unit of foot mass, so the swing closed loop keeps
    module 09's 43 rad/s. w_w = 0 keeps f equal to the MPC's (inverse dynamics only); w_w > 0 also makes the trunk turn the
    way the SRB plan predicted. kp_att, kd_att (rad/s^2 per rad, per rad/s; roll, pitch) add an attitude loop to that trunk
    acceleration target at the control rate; the defaults close the roll loop only (critically damped, 8 Hz)."""

    def __init__(self, m, gait, w_f=1.0, w_w=100.0, kp_att=(2500.0, 0.0), kd_att=(100.0, 0.0), **kw):
        super().__init__(m, gait, **kw)
        self.kp_att, self.kd_att = np.r_[kp_att, 0.0], np.r_[kd_att, 0.0]     # (roll, pitch) gains; yaw has none
        import mujoco
        self.calf = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f'{leg}_calf') - 1 for leg in ('FL', 'FR', 'RL', 'RR')]
        self.w_f, self.w_w = w_f, w_w
        self.wbc_last = None

    def swing_accelerations(self, t, P, Vf):
        _, _, s_sw, _, T_sw = self.gait.state(t)
        a = np.zeros((4, 3))
        for i in np.flatnonzero(~self.stance):
            Pc = L9.swing_points(self.p_lift[i], self.p_target[i], self.h_sw)
            D1 = L9.bezier_derivative(Pc); D2 = L9.bezier_derivative(D1); s, Ts = s_sw[i], T_sw[i]
            p_ref, v_ref, a_ref = L9.bezier(Pc, s)[0], L9.bezier(D1, s)[0] / Ts, L9.bezier(D2, s)[0] / Ts ** 2
            a[i] = a_ref + (self.kp_sw * (p_ref - P[i]) + self.kd_sw * (v_ref - Vf[i])) / SWING_MASS
        return a

    def __call__(self, m, d):
        super().__call__(m, d)                            # MPC plan and the force of the current step in self.f
        q = d.qpos.copy(); v = from_mj_vel(q, d.qvel)
        R = quat_to_R(q[3:7]); w_w = R @ d.qvel[3:6]
        P, _, Vf = self.feet(q, d.qvel[:3].copy(), w_w, R)
        a_feet = self.swing_accelerations(d.time, P, Vf)
        # trunk angular acceleration the SRB predicts for the MPC forces (lever arms to the floor points, as in the plan)
        c = B8.com(self.T, q); Pf = P.copy(); Pf[:, 2] = 0.0
        mom = sum((np.cross(Pf[i] - c, self.f[i]) for i in np.flatnonzero(self.stance)), np.zeros(3))
        wdot_b = R.T @ np.linalg.solve(R @ self.I_b @ R.T, mom)
        if self.kp_att.any() or self.kd_att.any():        # attitude loop at the control rate on roll and pitch (not yaw)
            e = np.r_[rpy_of(R)[:2], 0.0]
            wdot_b = wdot_b + R.T @ (-self.kp_att * e - self.kd_att * np.r_[w_w[:2], 0.0])
        tau, f, a, _ = wbc_solve(self.T, q, v, P, self.calf, self.stance, a_feet, self.f, wdot_b, self.w_f, self.w_w,
                                 self.mu, self.fz_max)
        self.wbc_last = (q, v, P, self.stance.copy(), a_feet, self.f.copy(), wdot_b, tau, f, a)
        self.f = f
        return tau + self.b * self._dq                    # cancel the MJCF joint damping, as module 09 does
