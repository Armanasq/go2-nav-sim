"""Low-level control of the Go2 from first principles: joint PD, gravity compensation, Cartesian impedance of a foot, computed
torque for a fixed base, and contact-consistent inverse dynamics for the standing robot.

The dynamics come from module 05 (`dynamics.Tree`: RNEA, CRBA, point Jacobians), the leg kinematics from module 04 (`Leg`:
FK and Jacobian in the base frame). Nothing here calls a MuJoCo or Pinocchio function that computes a controlled quantity.

Conventions: joint vectors are the 12 joints in FL, FR, RL, RR x hip, thigh, calf order. For the floating base the generalised
velocity is module 05's native one, v = [v_base (body), omega_base (body), dq]; contact forces are world-frame 3-vectors."""
import pathlib, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
for p in (HERE.parent, HERE.parent / 'm04_kinematics', HERE.parent / 'm05_dynamics'):
    sys.path.insert(0, str(p))
from dynamics import Tree, crm, from_mj_vel, skew  # noqa: E402,F401  (module 05)
from kinematics import Leg  # noqa: E402,F401              (module 04)


# ---- second-order joint model ----------------------------------------------------------------------------------------------

def second_order(I, b, kp, kd):
    """Closed loop I e'' + (kd + b) e' + kp e = 0: natural frequency [rad/s] and damping ratio."""
    wn = np.sqrt(kp / I)
    return wn, (kd + b) / (2 * np.sqrt(kp * I))


def pd_gains(I, b, wn, zeta):
    """Joint gains that place the poles of I e'' + (kd + b) e' + kp e = 0 at (wn, zeta). The joint damping b is part of the loop."""
    return I * wn ** 2, 2 * zeta * wn * I - b


def overshoot(zeta):
    """Fractional overshoot of the unit step of an underdamped second-order system."""
    zeta = np.asarray(zeta, float)
    return np.where(zeta < 1, np.exp(-np.pi * zeta / np.sqrt(np.maximum(1 - zeta ** 2, 1e-300))), 0.0)


def zeta_from_overshoot(os):
    """Inverse of overshoot(): the damping ratio that produces fractional overshoot os > 0."""
    L = np.log(os)
    return -L / np.sqrt(np.pi ** 2 + L ** 2)


def step_response(wn, zeta, t):
    """Unit step response of wn^2 / (s^2 + 2 zeta wn s + wn^2), closed form, 0 < zeta < 1."""
    wd = wn * np.sqrt(1 - zeta ** 2)
    return 1 - np.exp(-zeta * wn * t) * (np.cos(wd * t) + zeta / np.sqrt(1 - zeta ** 2) * np.sin(wd * t))


def step_metrics(t, y, y0, y1, band=0.02):
    """Rise time (10 to 90 %), fractional overshoot, settling time (last exit from the +-band x |y1 - y0| tube around y1) and
    final error, of a response y(t) that steps from y0 to y1 at t = 0. Linear interpolation between samples for the rise."""
    s = (np.asarray(y) - y0) / (y1 - y0)                     # normalised: 0 -> 1
    def cross(level):
        k = int(np.argmax(s >= level))
        return t[k - 1] + (level - s[k - 1]) / (s[k] - s[k - 1]) * (t[k] - t[k - 1]) if k > 0 else t[0]
    out = np.nonzero(np.abs(s - 1) > band)[0]
    ts = t[0] if len(out) == 0 else (t[out[-1] + 1] if out[-1] + 1 < len(t) else np.nan)   # nan: never settled
    return dict(rise_s=float(cross(0.9) - cross(0.1)), overshoot=float(max(s.max() - 1, 0.0)), settling_s=float(ts),
                final_error=float(s[-1] - 1))


def discrete_step(M, B, Kp, Kd, e0, dt, n):
    """Joint error of the linearised closed loop M e'' = -Kp e - Kd e' - B e' as MuJoCo's Euler step integrates it: the PD
    force is explicit, the joint damping B implicit, (M + dt B)(v+ - v) = dt (-Kp e - Kd v - B v), then e+ = e + dt v+.
    M is the full joint-space mass matrix, so the coupling between joints is kept. Returns e at steps 1..n, shape (n, nv)."""
    A = np.linalg.inv(M + dt * B); e, v = np.array(e0, float), np.zeros(len(e0)); out = np.empty((n, len(e0)))
    for k in range(n):
        v = v + dt * A @ (-Kp @ e - Kd @ v - B @ v); e = e + dt * v; out[k] = e
    return out


def gravity_offset(T, q_des, kp, iters=50):
    """Steady state of PD without gravity compensation: kp (q_des - q) = g(q), solved by fixed-point iteration (a contraction
    while kp exceeds the gravity stiffness dg/dq)."""
    q = q_des.copy()
    for _ in range(iters):
        q = q_des - T.gravity_torque(q) / kp
    return q


# ---- fixed-base controllers (welded base: T is the 12-dof tree) ------------------------------------------------------------

def pd(q, dq, q_d, v_d, kp, kd):
    return kp * (q_d - q) + kd * (v_d - dq)


def pd_gravity(T, q, dq, q_d, v_d, kp, kd):
    """PD + g(q): the steady state is q = q_d whatever the load of gravity."""
    return pd(q, dq, q_d, v_d, kp, kd) + T.gravity_torque(q)


def impedance(T, leg, k, q, dq, p_d, v_d, K, D, b):
    """Cartesian impedance of foot k (module 04's Leg, base frame = world orientation for the welded base):
    tau_leg = J^T (K (p_d - p) + D (v_d - J dq)) + g(q) + b dq. Returns 12 torques; only leg k's rows carry the spring."""
    s = slice(3 * k, 3 * k + 3); J = leg.jacobian(q[s])
    tau = T.gravity_torque(q) + b * dq
    tau[s] += J.T @ (K @ (p_d - leg.fk(q[s])) + D @ (v_d - J @ dq[s]))
    return tau


def opspace_inertia(T, leg, k, q):
    """Lambda = (J M^-1 J^T)^-1: the mass the foot of leg k presents to a force at the foot."""
    s = slice(3 * k, 3 * k + 3); J = leg.jacobian(q[s])
    Minv = np.linalg.inv(T.crba(q))[s, s]
    return np.linalg.inv(J @ Minv @ J.T)


def computed_torque(T, q, dq, q_d, v_d, a_d, kp, kd, b, dt=0.0):
    """tau = M(q) a_c + h(q, dq) + b dq (+ dt b a_c), a_c = a_d + kp e + kd de, evaluated by one RNEA call. The dt b a_c term
    cancels the implicit damping of MuJoCo's Euler step (module 05, README); dt = 0 gives the textbook law."""
    a_c = a_d + kp * (q_d - q) + kd * (v_d - dq)
    return T.rnea(q, dq, a_c) + b * dq + dt * b * a_c


# ---- floating base in four-point contact -------------------------------------------------------------------------------------

def contact_jacobian(T, q, feet):
    """Stacked 12 x 18 Jacobian of the world-frame velocities of the contact points feet = [(tree body, p_world)]."""
    J, Rw, pw = T.body_jacobians(q)                        # once, not once per foot as Tree.point_jacobian would
    rows = []
    for bdy, p in feet:
        r = Rw[bdy].T @ (p - pw[bdy])
        rows.append(Rw[bdy] @ (J[bdy][3:] - skew(r) @ J[bdy][:3]))
    return np.vstack(rows)


def contact_bias(T, q, v, feet):
    """Stacked J_dot v (12) of the contact points: Tree.point_bias_acceleration with one forward pass for all four feet
    instead of one per foot. Zero at rest without any pass."""
    if not np.any(v):
        return np.zeros(3 * len(feet))
    X, Rw, pw = T.kinematics(q); V, A = [None] * T.nb, [None] * T.nb
    for i in range(T.nb):
        vJ = T.S(i) @ v[T.dofs[i]]; lam = T.parent[i]
        vp, ap = (np.zeros(6), np.zeros(6)) if lam < 0 else (V[lam], A[lam])
        V[i] = X[i] @ vp + vJ; A[i] = X[i] @ ap + crm(V[i]) @ vJ
    out = []
    for bdy, p in feet:
        r = Rw[bdy].T @ (p - pw[bdy]); w, vo = V[bdy][:3], V[bdy][3:]
        out.append(Rw[bdy] @ (A[bdy][3:] + np.cross(A[bdy][:3], r) + np.cross(w, vo + np.cross(w, r))))
    return np.concatenate(out)


def contact_consistent_id(T, q, v, a_j, feet):
    """Inverse dynamics of the standing robot with all four feet held: given joint accelerations a_j (12), pick the base
    acceleration that best keeps the feet still, J_b a_b = -(Jdot v) - J_j a_j (least squares, 12 equations, 6 unknowns), then
    split M a + h = S^T tau + J^T f: the 6 base rows fix f up to the 6-dim null space of J_b^T, take its min-norm member, and
    the 12 joint rows give tau. Returns (tau (12), f (4, 3) world frame, a (18)). Friction cones are not imposed."""
    J = contact_jacobian(T, q, feet)
    gam = contact_bias(T, q, v, feet)
    a_b = np.linalg.lstsq(J[:, :6], -gam - J[:, 6:] @ a_j, rcond=None)[0]
    a = np.concatenate([a_b, a_j])
    r = T.rnea(q, v, a)                                    # M a + h
    f = np.linalg.pinv(J[:, :6].T) @ r[:6]                 # min-norm solution of J_b^T f = r_b
    return r[6:] - J[:, 6:].T @ f, f.reshape(-1, 3), a


def static_torques(T, q, feet):
    """Gravity compensation of the standing robot: contact_consistent_id at rest (v = 0, a = 0)."""
    tau, f, _ = contact_consistent_id(T, q, np.zeros(T.nv), np.zeros(12), feet)
    return tau, f


def stance_computed_torque(T, q, v, q_d, v_d, a_d, kp, kd, feet, b, dt=0.0):
    """Joint-space computed torque on the standing robot: a_j = a_d + kp e + kd de, then contact_consistent_id, plus the
    joint-damping and implicit-damping terms of the fixed-base law."""
    a_j = a_d + kp * (q_d - q[7:]) + kd * (v_d - v[6:])
    tau, f, a = contact_consistent_id(T, q, v, a_j, feet)
    return tau + b * v[6:] + dt * b * a_j, f
