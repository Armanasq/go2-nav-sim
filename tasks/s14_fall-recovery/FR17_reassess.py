"""FR17 reassessment pieces: a 2-D lidar scan of the box world, a MAP scan-to-map match against the known box outline, and the
attitude propagated from the gyro through the fall. The scan model and the matcher are the stage's scan-to-map design (module 13
ideas: point-to-outline residual, Geman-McClure weights, a prior from the dead-reckoned pose); they are copied here so that this task
does not depend on a file another task is still editing."""
import sys, pathlib
import numpy as np, mujoco
HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills')); sys.path.insert(0, str(HERE))
import motionlab as ml  # noqa: E402,F401
import scenes as S  # noqa: E402

BOX = S.NAV['world'].boxes[0]              # (cx, cy, sx, sy, h)
N_BEAMS, R_MIN, R_MAX, SIGMA_R = 1080, 0.2, 8.0, 0.01

def lidar(m, d, rng, site='imu'):
    """Horizontal 2-D scan in the BODY frame (the plane of the base x and y axes), N_BEAMS over 360 deg, range noise SIGMA_R.
    Returns Nx2... points in the body frame (3-D) of the box hits."""
    sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, site)
    o = d.site_xpos[sid].copy(); R = d.site_xmat[sid].reshape(3, 3)
    a = -np.pi + np.arange(N_BEAMS) * 2 * np.pi / N_BEAMS
    ub = np.c_[np.cos(a), np.sin(a), np.zeros(N_BEAMS)]
    uw = ub @ R.T
    gid = np.zeros(N_BEAMS, np.int32); dist = np.zeros(N_BEAMS)
    grp = np.zeros(6, np.uint8); grp[0] = 1
    mujoco.mj_multiRay(m, d, o, uw.ravel().copy(), grp, 1, -1, gid, dist, None, N_BEAMS, 50.0)
    hit = (dist >= 0) & (m.geom_type[np.maximum(gid, 0)] != mujoco.mjtGeom.mjGEOM_PLANE)
    r = dist + SIGMA_R * rng.standard_normal(N_BEAMS)
    hit &= (r > R_MIN) & (r < R_MAX)
    return ub[hit] * r[hit, None]

def boundary(p, box=BOX, origin=None):
    """Closest point on the outline of the box to each row of p (n, 2), and the distance. With `origin` (same shape as p, the sensor
    position of the candidate pose) a third result says whether the face the point lies on faces the sensor: a beam from the sensor
    to a point on a face turned away from it would have crossed the box first (free-space consistency; a 0.4 m wide box has two
    parallel faces that a single face of points fits equally well)."""
    cx, cy, sx, sy, _ = box
    q = p - [cx, cy]; hx, hy = sx / 2, sy / 2
    c = np.clip(q, [-hx, -hy], [hx, hy])          # closest point of the filled box (== q when inside)
    inside = (np.abs(q[:, 0]) < hx) & (np.abs(q[:, 1]) < hy)
    out = c.copy()
    if inside.any():
        qi = q[inside]; dx = hx - np.abs(qi[:, 0]); dy = hy - np.abs(qi[:, 1])
        ci = qi.copy(); fx = dx < dy
        ci[fx, 0] = np.sign(qi[fx, 0]) * hx; ci[~fx, 1] = np.sign(qi[~fx, 1]) * hy
        out[inside] = ci
    out = out + [cx, cy]
    dist = np.linalg.norm(p - out, axis=1)
    if origin is None:
        return out, dist
    ex, ey = np.abs(q[:, 0]) - hx, np.abs(q[:, 1]) - hy      # > 0 outside along that axis; the larger one names the nearest face
    fx = ex > ey
    nrm = np.zeros_like(p); nrm[fx, 0] = np.sign(q[fx, 0]); nrm[~fx, 1] = np.sign(q[~fx, 1])
    vis = np.einsum('ij,ij->i', nrm, origin - out) > 0.0
    return out, dist, vis


def rot(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, -s], [s, c]])

def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi

def match(src, x0, P0, sigma=0.03, step=0.05, dstep=np.radians(1.5), n_sigma=3.0, max_pos=1.5, max_yaw=np.radians(60), tau=0.2, iters=20):
    """MAP scan-to-map match of src (n, 2, leveled body frame) to the box outline. Prior N(x0, P0) over (x, y, yaw).
    Coarse grid search over +-n_sigma of the prior (capped), then Gauss-Newton on the point-to-point residual with
    Geman-McClure weights. Returns (x, cov 3x3, info dict)."""
    Pi = np.linalg.inv(P0)
    sx = min(n_sigma * np.sqrt(P0[0, 0]), max_pos); sy = min(n_sigma * np.sqrt(P0[1, 1]), max_pos); sa = min(n_sigma * np.sqrt(P0[2, 2]), max_yaw)
    gx = x0[0] + np.arange(-sx, sx + 1e-9, step); gy = x0[1] + np.arange(-sy, sy + 1e-9, step); ga = x0[2] + np.arange(-sa, sa + 1e-9, dstep)
    best = (np.inf, None)
    for a in ga:
        P = src @ rot(a).T                                   # (n, 2)
        # all (x, y) at once for this yaw: (nx*ny, n, 2)
        X, Y = np.meshgrid(gx, gy, indexing='ij'); T = np.c_[X.ravel(), Y.ravel()]
        Q = P[None, :, :] + T[:, None, :]
        O = np.broadcast_to(T[:, None, :], Q.shape)
        _, dist, vis = boundary(Q.reshape(-1, 2), origin=O.reshape(-1, 2)); dist = np.where(vis, dist, tau).reshape(len(T), -1)
        cost = np.minimum(dist, tau) ** 2 / sigma ** 2
        c = cost.sum(1)
        dp = np.c_[T, np.full(len(T), a)] - x0
        c = c + np.einsum('ij,jk,ik->i', dp * [1, 1, 1], Pi, dp)
        k = int(np.argmin(c))
        if c[k] < best[0]:
            best = (c[k], np.array([T[k, 0], T[k, 1], a]))
    x = best[1].copy()
    for it in range(iters):
        Rm = rot(x[2]); q = src @ Rm.T + x[:2]
        c, dist, vis = boundary(q, origin=np.broadcast_to(x[:2], q.shape)); r = q - c
        w = (sigma ** 2 / (sigma ** 2 + dist ** 2)) ** 2 * vis
        perp = np.c_[-(q[:, 1] - x[1]), q[:, 0] - x[0]]
        J = np.zeros((2 * len(q), 3)); J[0::2, 0] = 1; J[1::2, 1] = 1; J[0::2, 2] = perp[:, 0]; J[1::2, 2] = perp[:, 1]
        W = np.repeat(w, 2)
        H = J.T @ (J * W[:, None]) / sigma ** 2 + Pi
        dx = x - x0; dx[2] = wrap(dx[2])
        g = J.T @ (W * r.ravel()) / sigma ** 2 + Pi @ dx
        step_ = -np.linalg.solve(H, g)
        x = x + step_; x[2] = wrap(x[2])
        if np.linalg.norm(step_[:2]) < 1e-5 and abs(step_[2]) < 1e-5:
            break
    Rm = rot(x[2]); q = src @ Rm.T + x[:2]; _, dist, vis = boundary(q, origin=np.broadcast_to(x[:2], q.shape)); dist = np.where(vis, dist, tau)
    rms = float(np.sqrt(np.mean(np.minimum(dist, tau) ** 2)))
    return x, np.linalg.inv(H), dict(n=len(src), rms=rms, n_in=int((dist < 3 * sigma).sum()), cost=float(best[0]))


# ---- attitude through the fall ---------------------------------------------------------------------------------------------

def expm_so3(w):
    th = np.linalg.norm(w)
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    if th < 1e-9:
        return np.eye(3) + K
    return np.eye(3) + np.sin(th) / th * K + (1 - np.cos(th)) / th ** 2 * (K @ K)


class GyroAttitude:
    """R (world <- body) propagated from the bias-corrected gyro, R <- R exp([(w - bg) dt]x). The filter's attitude at the takeover
    is the start; nothing corrects it afterwards except level() at rest."""

    def __init__(self, R0, bg, dt):
        self.R, self.bg, self.dt = np.array(R0, float), np.array(bg, float), dt

    def update(self, gyro):
        self.R = self.R @ expm_so3((np.asarray(gyro) - self.bg) * self.dt)
        u, _, vt = np.linalg.svd(self.R); self.R = u @ vt


def level_R(g_body, yaw):
    """R (world <- body) whose third row is g_body (the unit specific force at rest = world up in the body frame) and whose heading
    (yaw of the body x axis) is `yaw`."""
    g = np.asarray(g_body, float) / np.linalg.norm(g_body)
    ez = np.array([0, 0, 1.0]); v = np.cross(g, ez); s = np.linalg.norm(v); c = float(g @ ez)
    if s < 1e-9:
        Rg = np.eye(3)
    else:
        K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        Rg = np.eye(3) + K + K @ K * ((1 - c) / s ** 2)      # rotation that takes g to e_z (Rodrigues)
    psi = np.arctan2(Rg[1, 0], Rg[0, 0])
    Rz = np.array([[np.cos(yaw - psi), -np.sin(yaw - psi), 0], [np.sin(yaw - psi), np.cos(yaw - psi), 0], [0, 0, 1]])
    return Rz @ Rg


def yaw_of(R):
    return float(np.arctan2(R[1, 0], R[0, 0]))
