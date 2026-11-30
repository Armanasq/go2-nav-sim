"""Module 11: proprioceptive state estimation for the Go2, from first principles.

Legs         foot positions, Jacobians and calf angular velocities relative to the IMU frame, from module 04's `Leg`.
leg_velocity stance-foot velocity model  v = -w x f(q) - J(q) dq  (+ optional rolling-foot term), per foot and averaged.
LegOdometry  dead reckoning: gyro attitude, leg velocity, integrated position.
QEKF         error-state EKF in the style of Bloesch et al. (RSS 2012): state (p, v, R, d_1..d_4, b_g, b_a), right
             (body-frame) attitude error, measurement f_i(q) = R^T (d_i - p).
InEKF        contact-aided right-invariant EKF in the style of Hartley et al. (IJRR 2020, arXiv:1904.09251): X in SE_6(3)
             holding (R, v, p, d_1..d_4), biases appended ("imperfect" InEKF), the same measurement in left-invariant form.
slip_test    chi-square test on the world-frame velocity of each stance foot.
umeyama, ate, rpe   trajectory alignment and error metrics.

Frames: world z up, gravity g = (0, 0, -9.81). The estimator's body frame is the IMU frame (site `imu` of go2.xml, rotation
identity relative to the base, offset R_IMU). Foot positions are sphere centres. Derivations are in README.md.
MuJoCo is used only to read model parameters (via module 04's Leg); nothing here calls a MuJoCo or Pinocchio function."""
import pathlib, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path += [str(HERE.parent / 'm00_math'), str(HERE.parent / 'm04_kinematics')]   # appended: their validate.py must not shadow
from common import G, LEGS  # noqa: E402
from rotations import exp_so3, log_so3, skew  # noqa: E402            (module 00)
from lie import jl_so3, jl_inv_so3, jr_so3  # noqa: E402              (module 00)
from kinematics import Leg  # noqa: E402                               (module 04)

GVEC = np.array([0.0, 0.0, -G])
EZ = np.array([0.0, 0.0, 1.0])
NS = 27                                      # error-state size: 9 base + 12 contacts + 6 biases (both filters)
IP, IV, IR, ID, IBG, IBA = (slice(0, 3), slice(3, 6), slice(6, 9), slice(9, 21), slice(21, 24), slice(24, 27))   # QEKF
JR, JV, JP = slice(0, 3), slice(3, 6), slice(6, 9)                                                                  # InEKF


def dslot(i):
    return slice(9 + 3 * i, 12 + 3 * i)


# ---- kinematics relative to the IMU -----------------------------------------------------------------------------------------

class Legs:
    """Four module-04 legs, expressed relative to the IMU site: f_i(q) = fk_i(q) - r_imu (body frame, IMU rotation = base)."""

    def __init__(self, m):
        import mujoco
        self.legs = [Leg(m, l) for l in LEGS]
        s = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, 'imu')
        assert np.allclose(m.site_quat[s], [1, 0, 0, 0]), 'IMU site expected aligned with the base'
        self.r_imu = m.site_pos[s].copy()

    def __call__(self, q):
        """q (12,) -> f (4, 3) foot centres in the IMU frame, J (4, 3, 3) d f / d q_leg, Z (4, 3, 3) joint axes (columns)."""
        F, J, Z = np.zeros((4, 3)), np.zeros((4, 3, 3)), np.zeros((4, 3, 3))
        for i, L in enumerate(self.legs):
            o, z, f = L.frames(q[3 * i:3 * i + 3])
            F[i] = f - self.r_imu
            J[i] = np.stack([np.cross(z[k], f - o[k]) for k in range(3)], 1)
            Z[i] = z.T
        return F, J, Z


def rolling_velocity(r, w_body, Z, dq_leg, n_body):
    """Velocity (body frame) of the centre of a foot sphere that rolls without slipping on a plane with unit normal n:
    v_c = r (Omega x n), Omega = w + sum_j z_j dq_j the calf's angular velocity (README, rolling foot)."""
    return r * np.cross(w_body + Z @ dq_leg, n_body)


def leg_velocity(w, f, J, dq, Z=None, r_roll=0.0, n_body=EZ):
    """Base (IMU-frame) velocity in body coordinates implied by each foot if that foot's sphere centre does not move:
    v_i = -w x f_i - J_i dq_i, plus the rolling term v_c when r_roll > 0. Returns (4, 3)."""
    V = np.zeros((4, 3))
    for i in range(4):
        dqi = dq[3 * i:3 * i + 3]
        V[i] = -np.cross(w, f[i]) - J[i] @ dqi
        if r_roll:
            V[i] += rolling_velocity(r_roll, w, Z[i], dqi, n_body)
    return V


class LegOdometry:
    """Dead reckoning: R_{k+1} = R_k Exp((w~ - b) dt), p_{k+1} = p_k + R_k v_legs dt with v_legs the mean over stance feet.
    The simplest proprioceptive estimator; no filter, no bias estimation. With no foot in stance the horizontal velocity is
    held and the vertical one is set to zero (a held vertical velocity runs on through a flight phase in which gravity has
    reversed it; README, height drift). kappa (m/N) is the foot's compliance: the sphere centre sits kappa * Fz lower
    under load Fz, so each foot's centre rises at -kappa dFz/dt, which is subtracted from the body velocity it implies
    (needs the measured foot forces fz, shape (4,), every step)."""

    def __init__(self, legs, R0, p0, r_roll=0.0, b_g=np.zeros(3), kappa=0.0):
        self.legs, self.R, self.p, self.r_roll, self.b_g, self.kappa = legs, R0.copy(), p0.copy(), r_roll, b_g, kappa
        self.v_body = np.zeros(3); self._fz = None

    def step(self, gyro, q, dq, contact, dt, fz=None):
        w = gyro - self.b_g
        nb = self.R.T @ EZ
        if contact.any():
            f, J, Z = self.legs(q)
            V = leg_velocity(w, f, J, dq, Z, self.r_roll, nb)
            if self.kappa and self._fz is not None:
                V = V - (self.kappa * (fz - self._fz) / dt)[:, None] * nb         # centre velocity -kappa dFz/dt along n
            self.v_body = V[contact].mean(0)
        else:
            self.v_body = self.v_body - nb * (nb @ self.v_body)
        if fz is not None:
            self._fz = np.asarray(fz, float).copy()
        self.p = self.p + self.R @ self.v_body * dt
        self.R = self.R @ exp_so3(w * dt)
        return self.p, self.R


# ---- SE_K(3) -----------------------------------------------------------------------------------------------------------------
# X holds R (3, 3) and K columns c_k (v, p, d_1..d_4). As a matrix it is [[R, C], [0, I]]; X1 X2 = (R1 R2, R1 C2 + C1).

def sek_exp(xi):
    """xi = (phi, rho_1..rho_K) -> (R, C): R = Exp(phi), c_k = Jl(phi) rho_k (Barfoot, Solà)."""
    phi = xi[:3]; Jl = jl_so3(phi)
    return exp_so3(phi), (Jl @ xi[3:].reshape(-1, 3).T).T


def sek_log(R, C):
    phi = log_so3(R)
    return np.r_[phi, (jl_inv_so3(phi) @ C.T).T.ravel()]


def sek_mul(A, B):
    (Ra, Ca), (Rb, Cb) = A, B
    return Ra @ Rb, (Ra @ Cb.T).T + Ca


def sek_inv(A):
    R, C = A
    return R.T, -(R.T @ C.T).T


def sek_adjoint(R, C):
    """Ad_X for xi = (phi, rho_1..rho_K):  phi' = R phi,  rho_k' = [c_k]x R phi + R rho_k."""
    K = len(C); A = np.zeros((3 + 3 * K, 3 + 3 * K))
    A[:3, :3] = R
    for k in range(K):
        A[3 + 3 * k:6 + 3 * k, :3] = skew(C[k]) @ R
        A[3 + 3 * k:6 + 3 * k, 3 + 3 * k:6 + 3 * k] = R
    return A


# ---- noise configuration ----------------------------------------------------------------------------------------------------

class Noise:
    """Continuous-time densities (per sqrt(Hz)) and measurement sd. Gyro/accelerometer defaults are module 06's configured
    MEMS values. Contact velocity noise and the kinematic sd are tuning values for the soft MuJoCo foot (README, tuning)."""

    def __init__(self, gyro=1.0e-4, acc=1.0e-3, gyro_rw=2.0e-5, acc_rw=1.0e-4, contact=0.03, fk=0.004, enc=None,
                 gyro_inflate=1.0, acc_inflate=1.0):
        self.gyro, self.acc = gyro * gyro_inflate, acc * acc_inflate
        self.gyro_rw, self.acc_rw, self.contact, self.fk = gyro_rw, acc_rw, contact, fk
        self.enc = enc                           # encoder angle sd (rad); None: quantisation of module 06 (2 pi / 2^14 / sqrt 12)
        if self.enc is None:
            self.enc = 2 * np.pi / 2 ** 14 / np.sqrt(12)

    def Qc(self):
        """Diagonal of the continuous noise density squared for w = (n_g, n_a, n_d x 4, n_bg, n_ba)."""
        return np.r_[np.full(3, self.gyro ** 2), np.full(3, self.acc ** 2), np.full(12, self.contact ** 2),
                     np.full(3, self.gyro_rw ** 2), np.full(3, self.acc_rw ** 2)]

    def fk_cov(self, J):
        return self.enc ** 2 * J @ J.T + self.fk ** 2 * np.eye(3)


# ---- common filter plumbing -------------------------------------------------------------------------------------------------

class _Filter:
    """Shared bookkeeping: contact slots, Joseph-form update, slip handling. Subclasses define predict, the measurement
    (residual, H) and the touchdown initialisation."""

    def __init__(self, legs, noise, R0, v0, p0, P0, bg0=np.zeros(3), ba0=np.zeros(3), r_roll=0.0, slip_chi2=None):
        self.legs, self.n, self.r_roll, self.slip_chi2 = legs, noise, r_roll, slip_chi2
        self.R, self.v, self.p = R0.copy(), v0.copy(), p0.copy()
        self.d = np.zeros((4, 3)); self.bg, self.ba = bg0.copy(), ba0.copy()
        self.P = P0.copy()
        self.active = np.zeros(4, bool)            # contact slot i holds a stance foot
        self.slip = np.zeros(4, bool)              # last slip decision per foot
        self.nis = np.full(4, np.nan)
        self._w = np.zeros(3); self._u_d = np.zeros((4, 3))

    def contact_inputs(self, q, dq, w):
        """Rolling-foot velocities (body) of each contact point, from the current kinematics (zero for point feet)."""
        if not self.r_roll:
            return np.zeros((4, 3))
        f, J, Z = self.legs(q)
        nb = self.R.T @ EZ
        return np.array([rolling_velocity(self.r_roll, w, Z[i], dq[3 * i:3 * i + 3], nb) for i in range(4)])

    def step(self, gyro, acc, q, dq, contact, dt):
        """One IMU sample: predict, then contacts (touchdown, lift-off, slip test) and the kinematic update."""
        self._u_d = self.contact_inputs(q, dq, gyro - self.bg)
        self.predict(gyro, acc, dt)
        f, J, Z = self.legs(q)
        w = gyro - self.bg
        for i in range(4):
            if not contact[i]:
                self.active[i] = False; self.slip[i] = False
                continue
            if self.slip_chi2 is not None:
                self.slip[i] = slip_test(self, i, w, f[i], J[i], Z[i], dq[3 * i:3 * i + 3]) > self.slip_chi2
                if self.slip[i]:                        # moving foot: do not use it, re-anchor it when it stops
                    self.active[i] = False
                    continue
            if not self.active[i]:
                self.touchdown(i, f[i], self.n.fk_cov(J[i])); self.active[i] = True
        idx = np.flatnonzero(self.active)
        if len(idx):
            self.update(idx, f, J)

    def joseph(self, H, r, Rm):
        S = H @ self.P @ H.T + Rm
        K = np.linalg.solve(S, H @ self.P).T
        I_KH = np.eye(NS) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ Rm @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return K @ r, S

    def update(self, idx, f, J):
        rs, Hs, Rs = [], [], []
        for i in idx:
            r, H, Rm = self.measurement(i, f[i], self.n.fk_cov(J[i]))
            rs.append(r); Hs.append(H); Rs.append(Rm)
        r, H = np.concatenate(rs), np.vstack(Hs)
        Rm = np.zeros((len(r), len(r)))
        for k, Rk in enumerate(Rs):
            Rm[3 * k:3 * k + 3, 3 * k:3 * k + 3] = Rk
        dx, S = self.joseph(H, r, Rm)
        Si = np.linalg.inv(S)
        for k, i in enumerate(idx):
            sl = slice(3 * k, 3 * k + 3)
            self.nis[i] = float(r[sl] @ np.linalg.solve(S[sl, sl], r[sl]))
        self.correct(dx)
        return Si


def slip_test(flt, i, w, f, J, Z, dq):
    """World velocity of foot i predicted from the filter state and the leg, v_f = v + R (w x f + J dq - v_roll), and the
    squared Mahalanobis distance of its horizontal part from zero (2 dof: slip is horizontal motion; the vertical part is the
    soft foot's rebound and is not evidence of slip, README, slip detection). Covariance: the velocity block of P plus joint-rate and gyro noise mapped
    through the leg, plus a fixed floor slip_sd_v (0.014 m/s, sigma_s in the README) for unmodelled creep (README, slip
    detection)."""
    nb = flt.R.T @ EZ
    vr = rolling_velocity(flt.r_roll, w, Z, dq, nb) if flt.r_roll else 0.0
    vf = flt.v + flt.R @ (np.cross(w, f) + J @ dq - vr)
    Pv = flt.velocity_cov()
    S = Pv + flt.R @ (flt.slip_sd_dq ** 2 * J @ J.T + flt.slip_sd_w ** 2 * skew(f) @ skew(f).T) @ flt.R.T \
        + flt.slip_sd_v ** 2 * np.eye(3)
    return float(vf[:2] @ np.linalg.solve(S[:2, :2], vf[:2]))


# ---- error-state EKF (Bloesch et al. 2012 style) ---------------------------------------------------------------------------

class QEKF(_Filter):
    """Error state x = (dp, dv, dtheta, dd_1..dd_4, db_g, db_a), true = estimate (+) error with R = R_hat Exp(dtheta)
    (body-frame attitude error) and plain addition for the rest."""
    slip_sd_dq, slip_sd_w, slip_sd_v = 0.074, 1e-3, 0.014     # rad/s, rad/s, m/s (README, slip detection)

    def predict(self, gyro, acc, dt):
        w, a = gyro - self.bg, acc - self.ba
        R, v = self.R, self.v
        Ra = R @ a
        F = np.eye(NS)
        F[IP, IV] = np.eye(3) * dt
        F[IP, IR] = -0.5 * R @ skew(a) * dt ** 2
        F[IP, IBA] = -0.5 * R * dt ** 2
        F[IV, IR] = -R @ skew(a) * dt
        F[IV, IBA] = -R * dt
        F[IR, IR] = exp_so3(-w * dt)
        F[IR, IBG] = -jr_so3(w * dt) * dt
        Gn = np.zeros((NS, 24))                       # noise input (n_g, n_a, n_d x 4, n_bg, n_ba)
        Gn[IR, 0:3] = -jr_so3(w * dt) * dt
        Gn[IV, 3:6] = -R * dt
        for i in range(4):
            Gn[dslot(i), 6 + 3 * i:9 + 3 * i] = R * dt
        Gn[IBG, 18:21] = np.eye(3) * dt; Gn[IBA, 21:24] = np.eye(3) * dt
        Qd = np.diag(self.n.Qc() / dt)                # white density -> per-sample variance N^2 / dt
        self.P = F @ self.P @ F.T + Gn @ Qd @ Gn.T
        # mean
        self.p = self.p + v * dt + 0.5 * (Ra + GVEC) * dt ** 2
        self.v = v + (Ra + GVEC) * dt
        self.d = self.d + (R @ self._u_d.T).T * dt
        self.R = R @ exp_so3(w * dt)
        self._F = F

    def measurement(self, i, f, Rf):
        """r = f_meas - R^T (d_i - p);  H: dp -> -R^T, dd_i -> R^T, dtheta -> [h]x."""
        h = self.R.T @ (self.d[i] - self.p)
        H = np.zeros((3, NS))
        H[:, IP] = -self.R.T; H[:, dslot(i)] = self.R.T; H[:, IR] = skew(h)
        return f - h, H, Rf

    def touchdown(self, i, f, Rf):
        """d_i = p + R f;  dd_i = dp - R [f]x dtheta + R n  (rows of P built from that map)."""
        self.d[i] = self.p + self.R @ f
        A = np.zeros((3, NS)); A[:, IP] = np.eye(3); A[:, IR] = -self.R @ skew(f)
        sl = dslot(i)
        row = A @ self.P
        self.P[sl, :] = row; self.P[:, sl] = row.T
        self.P[sl, sl] = A @ self.P @ A.T + self.R @ Rf @ self.R.T

    def correct(self, dx):
        self.p = self.p + dx[IP]; self.v = self.v + dx[IV]
        self.R = self.R @ exp_so3(dx[IR])
        self.d = self.d + dx[ID].reshape(4, 3)
        self.bg = self.bg + dx[IBG]; self.ba = self.ba + dx[IBA]

    def velocity_cov(self):
        return self.P[IV, IV]

    # errors against ground truth in this filter's coordinates (for NEES); attitude error in the body frame
    def error(self, R, v, p, d, bg, ba):
        e = np.zeros(NS)
        e[IP] = p - self.p; e[IV] = v - self.v; e[IR] = log_so3(self.R.T @ R)
        e[ID] = (d - self.d).ravel(); e[IBG] = bg - self.bg; e[IBA] = ba - self.ba
        return e

    def blocks(self):
        return dict(p=IP, v=IV, att=IR, bg=IBG, ba=IBA)


# ---- contact-aided invariant EKF (Hartley et al. 2020 style) ---------------------------------------------------------------

class InEKF(_Filter):
    """X = (R, [v, p, d_1..d_4]) in SE_6(3). Right-invariant error eta = X_hat X^-1 = Exp(xi), xi = (xi_R, xi_v, xi_p,
    xi_d1..xi_d4); bias errors db = b_hat - b appended. Propagation X+ = G Phi(X) U (README): the error of (R, v, p, d)
    evolves linearly and independently of the estimate except through the bias terms."""
    slip_sd_dq, slip_sd_w, slip_sd_v = QEKF.slip_sd_dq, QEKF.slip_sd_w, QEKF.slip_sd_v

    @property
    def C(self):
        return np.vstack([self.v, self.p, self.d])

    def set_X(self, R, C):
        self.R, self.v, self.p, self.d = R, C[0].copy(), C[1].copy(), C[2:6].copy()

    @staticmethod
    def phi_matrix(dt):
        """Linear map of Phi on the Lie algebra (xi_p += xi_v dt), followed by Ad_G for G = (I, [g dt, g dt^2/2, 0])."""
        M = np.eye(21); M[JP, JV] = np.eye(3) * dt
        AdG = np.eye(21); AdG[JV, JR] = skew(GVEC * dt); AdG[JP, JR] = skew(0.5 * GVEC * dt ** 2)
        return AdG @ M

    def predict(self, gyro, acc, dt):
        w, a = gyro - self.bg, acc - self.ba
        R, C = self.R, self.C
        # Phi(X): p += v dt;  then X U with U = (Exp(w dt), [a dt, a dt^2/2, u_d dt]);  then G X
        C1 = C.copy(); C1[1] = C[1] + C[0] * dt
        U = (exp_so3(w * dt), np.vstack([a * dt, 0.5 * a * dt ** 2, self._u_d * dt]))
        Rn, Cn = sek_mul((R, C1), U)
        Cn[0] += GVEC * dt; Cn[1] += 0.5 * GVEC * dt ** 2
        # error transition: xi+ = Ad_G M xi - Ad_{G Phi(X_hat)} (db_g, db_a, 0) dt - (same map) noise dt
        F = np.eye(NS)
        AdGM = self.phi_matrix(dt)
        F[:21, :21] = AdGM
        RG, CG = sek_mul((np.eye(3), np.vstack([GVEC * dt, 0.5 * GVEC * dt ** 2, np.zeros((4, 3))])), (R, C1))
        Ad = sek_adjoint(RG, CG)
        F[:21, IBG] = -Ad[:, 0:3] * dt
        F[:21, IBA] = -Ad[:, 3:6] * dt
        Gn = np.zeros((NS, 24))
        Gn[:21, 0:3] = -Ad[:, 0:3] * dt; Gn[:21, 3:6] = -Ad[:, 3:6] * dt
        for i in range(4):
            Gn[:21, 6 + 3 * i:9 + 3 * i] = -Ad[:, 9 + 3 * i:12 + 3 * i] * dt
        Gn[IBG, 18:21] = np.eye(3) * dt; Gn[IBA, 21:24] = np.eye(3) * dt
        Qd = np.diag(self.n.Qc() / dt)
        self.P = F @ self.P @ F.T + Gn @ Qd @ Gn.T
        self.set_X(Rn, Cn)
        self._F = F

    def measurement(self, i, f, Rf):
        """Left-invariant observation Y = X^-1 b + V gives z = R_hat f + p_hat - d_hat_i = xi_p - xi_di + R_hat n:
        H constant, noise rotated to the world frame."""
        z = self.R @ f + self.p - self.d[i]
        H = np.zeros((3, NS)); H[:, JP] = np.eye(3); H[:, dslot(i)] = -np.eye(3)
        return z, H, self.R @ Rf @ self.R.T

    def touchdown(self, i, f, Rf):
        """d_i = p + R f;  xi_di = xi_p + R n: copy the p rows and add the rotated kinematic noise."""
        self.d[i] = self.p + self.R @ f
        sl = dslot(i)
        self.P[sl, :] = self.P[JP, :]; self.P[:, sl] = self.P[:, JP]
        self.P[sl, sl] = self.P[JP, JP] + self.R @ Rf @ self.R.T

    def correct(self, dx):
        """Errors are estimate minus truth: X_hat <- Exp(-xi_hat) X_hat, b_hat <- b_hat - db_hat."""
        self.set_X(*sek_mul(sek_exp(-dx[:21]), (self.R, self.C)))
        self.bg = self.bg - dx[IBG]; self.ba = self.ba - dx[IBA]

    def velocity_cov(self):
        """Covariance of the world-velocity error. X_hat = Exp(xi) X gives v_hat = Exp(xi_R) v + J_l(xi_R) xi_v, so to first
        order v_hat - v = xi_v + [xi_R]x v = xi_v - [v]x xi_R."""
        A = np.zeros((3, NS)); A[:, JV] = np.eye(3); A[:, JR] = -skew(self.v)
        return A @ self.P @ A.T

    def error(self, R, v, p, d, bg, ba):
        e = np.zeros(NS)
        Ct = np.vstack([v, p, d])
        e[:21] = sek_log(*sek_mul((self.R, self.C), sek_inv((R, Ct))))
        e[IBG] = self.bg - bg; e[IBA] = self.ba - ba
        return e

    def blocks(self):
        return dict(p=JP, v=JV, att=JR, bg=IBG, ba=IBA)


def make_P0(kind, sd_att=np.deg2rad([2, 2, 2]), sd_v=0.1, sd_p=1e-3, sd_bg=5e-3, sd_ba=0.1, sd_d=1.0):
    """Diagonal initial covariance in the filter's own error coordinates (attitude: body frame for QEKF, world for InEKF;
    the two coincide at the start when sd_att is isotropic about each axis and small)."""
    P = np.zeros(NS)
    if kind == 'qekf':
        P[IP], P[IV], P[IR] = sd_p ** 2, sd_v ** 2, np.asarray(sd_att) ** 2
    else:
        P[JR], P[JV], P[JP] = np.asarray(sd_att) ** 2, sd_v ** 2, sd_p ** 2
    P[ID] = sd_d ** 2; P[IBG] = sd_bg ** 2; P[IBA] = sd_ba ** 2
    return np.diag(P)


# ---- trajectory metrics -----------------------------------------------------------------------------------------------------

def umeyama(X, Y, scale=False):
    """(s, R, t) minimising sum |Y_k - (s R X_k + t)|^2 (Umeyama 1991). X, Y: (n, 3). SVD of the cross-covariance with the
    reflection guard S = diag(1, 1, det(U V^T))."""
    mx, my = X.mean(0), Y.mean(0)
    Xc, Yc = X - mx, Y - my
    Sxy = Yc.T @ Xc / len(X)
    U, D, Vt = np.linalg.svd(Sxy)
    S = np.eye(3); S[2, 2] = np.sign(np.linalg.det(U @ Vt)) or 1.0
    R = U @ S @ Vt
    s = float(np.trace(np.diag(D) @ S) / (Xc ** 2).sum(1).mean()) if scale else 1.0
    return s, R, my - s * R @ mx


def ate(p_est, p_gt, scale=False):
    """Absolute trajectory error: RMS position error after Umeyama alignment of the estimate onto the truth."""
    s, R, t = umeyama(p_est, p_gt, scale)
    e = p_gt - (s * (R @ p_est.T).T + t)
    return float(np.sqrt((e ** 2).sum(1).mean())), e


def rpe(R_est, p_est, R_gt, p_gt, lag):
    """Relative pose error over `lag` samples (Sturm et al. 2012): E_k = (T_gt,k^-1 T_gt,k+lag)^-1 (T_est,k^-1 T_est,k+lag).
    Returns (RMS translation, RMS rotation angle in rad)."""
    tr, rot = [], []
    for k in range(len(p_est) - lag):
        dRg = R_gt[k].T @ R_gt[k + lag]; dpg = R_gt[k].T @ (p_gt[k + lag] - p_gt[k])
        dRe = R_est[k].T @ R_est[k + lag]; dpe = R_est[k].T @ (p_est[k + lag] - p_est[k])
        tr.append(np.linalg.norm(dRg.T @ (dpe - dpg)))
        rot.append(np.linalg.norm(log_so3(dRg.T @ dRe)))
    return float(np.sqrt(np.mean(np.square(tr)))), float(np.sqrt(np.mean(np.square(rot))))


def nees(e, P):
    return float(e @ np.linalg.solve(P, e))
