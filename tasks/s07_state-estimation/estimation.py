"""Stage 7 logic with no ROS in it, so tests/ can run it anywhere. run.py records the data and calls these functions.
Poses are planar rows (t, x, y, yaw); angles in radians."""
import importlib.util
import math
import pathlib

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[2]
import sys  # noqa: E402
sys.path.insert(0, str(ROOT / 'src/go2_nav_sim/scripts'))
from registration import GyroYaw, LineMap, register, rot, voxel_downsample, wrap  # noqa: E402,F401  (re-exported for run.py)

# lidar_odom.py crop and voxel (its parameter defaults), so scans here are the ones the stack registers
MIN_H, MAX_H, MIN_R, MAX_R, VOXEL = 0.30, 1.0, 0.5, 12.0, 0.15


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    return m


def legs():
    """The leg model of chapter 9, Task 1 (docs/img/c09-leg-odometry.py): leg_chains(urdf), foot_and_jacobian(chain, q).
    Its bag-reading imports are only needed by its main(), so they are stubbed when ROS is not sourced (tests)."""
    import types
    for mod in ('rosbag2_py', 'rclpy', 'rclpy.serialization', 'rosidl_runtime_py', 'rosidl_runtime_py.utilities'):
        try:
            importlib.import_module(mod)
        except ImportError:
            stub = types.ModuleType(mod); stub.deserialize_message = stub.get_message = None; sys.modules[mod] = stub
    return _load('c09_legs', ROOT / 'docs/img/c09-leg-odometry.py')


# ---- integration ---------------------------------------------------------------------------------------------------------
def integrate(t, w):
    """Cumulative trapezoid integral of w(t), starting at 0."""
    t, w = np.asarray(t, float), np.asarray(w, float)
    return np.concatenate([[0.0], np.cumsum(0.5 * (w[1:] + w[:-1]) * np.diff(t))])


def dead_reckon(cmds, t_end, pose0=(0.0, 0.0, 0.0), dt=0.005):
    """Unicycle integration of commands (t, vx, wz), each held until the next (zero-order hold, as CHAMP holds the last
    command). Returns rows (t, x, y, yaw) from the first command to t_end."""
    c = np.asarray(cmds, float)
    x, y, a = pose0
    out = [(c[0, 0], x, y, a)]
    t = c[0, 0]
    while t < t_end:
        i = np.searchsorted(c[:, 0], t, side='right') - 1
        vx, wz = c[i, 1], c[i, 2]
        x += vx * math.cos(a + 0.5 * wz * dt) * dt; y += vx * math.sin(a + 0.5 * wz * dt) * dt; a += wz * dt   # midpoint
        t += dt; out.append((t, x, y, a))
    return np.array(out)


# ---- poses ---------------------------------------------------------------------------------------------------------------
def interp_pose(rows, t):
    """Rows (t, x, y, yaw, ...) interpolated at times t (yaw unwrapped first)."""
    r = np.asarray(rows, float); t = np.atleast_1d(t)
    yaw = np.unwrap(r[:, 3])
    return np.stack([t, np.interp(t, r[:, 0], r[:, 1]), np.interp(t, r[:, 0], r[:, 2]), np.interp(t, r[:, 0], yaw)], 1)


def relative(p1, p2):
    """Pose of p2 in the frame of p1, both (x, y, yaw)."""
    d = rot(-p1[2]) @ (np.asarray(p2[:2], float) - np.asarray(p1[:2], float))
    return np.array([d[0], d[1], wrap(p2[2] - p1[2])])


def anchored(est, gt):
    """Estimate rows (t, x, y, yaw) moved so that its first pose equals ground truth at that time; returns
    (aligned estimate, ground truth at the estimate stamps), both (N, 4). Keeps all drift (no best-fit alignment)."""
    e = np.asarray(est, float); g = interp_pose(gt, e[:, 0])
    th = g[0, 3] - e[0, 3]
    xy = (e[:, 1:3] - e[0, 1:3]) @ rot(th).T + g[0, 1:3]
    return np.column_stack([e[:, 0], xy, np.unwrap(e[:, 3]) + th]), g


def path_length(xy):
    return float(np.sum(np.linalg.norm(np.diff(np.asarray(xy, float), axis=0), axis=1)))


# ---- scans ---------------------------------------------------------------------------------------------------------------
def crop(P):
    """Nx3 points in base_footprint -> Nx2, the height band, range band and voxel grid of lidar_odom.py."""
    r = np.hypot(P[:, 0], P[:, 1])
    keep = (P[:, 2] > MIN_H) & (P[:, 2] < MAX_H) & (r > MIN_R) & (r < MAX_R)
    return voxel_downsample(P[keep][:, :2], VOXEL)


def info_per_point(src, lmap, pose, sigma=0.12, gate=0.25):
    """Eigenvalues (ascending) and eigenvectors of the translation information sum w n n^T at pose, divided by the number
    of matches: the quantity registration.py compares with deg_eig = 0.02."""
    q = src @ rot(pose[2]).T + pose[:2]
    d, j = lmap.tree.query(q, distance_upper_bound=gate)
    ok = np.isfinite(d)
    n = lmap.nrm[j[ok]]
    res = np.einsum('ij,ij->i', n, q[ok] - lmap.pts[j[ok]])
    w = lmap.wgt[j[ok]] * (sigma ** 2 / (sigma ** 2 + res ** 2)) ** 2
    ev, V = np.linalg.eigh((n * w[:, None]).T @ n)
    return ev / max(int(ok.sum()), 1), V


def level(P, roll, pitch):
    """base_link points -> a frame with the same origin and yaw but gravity-aligned (R = Ry(pitch) Rx(roll))."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    R = np.array([[cp, sp * sr, sp * cr], [0, cr, -sr], [-sp, cp * sr, cp * cr]])
    return P @ R.T


def front_distance(P, roll, pitch, half_width=0.15, zmin=-0.1, zmax=0.4):
    """Distance to the surface straight ahead from base_link points: levelled with the IMU roll and pitch, kept within
    half_width of the forward axis and between zmin and zmax relative to base_link (about 0.12 to 0.62 m above the
    floor at the 0.216 m standing height), median of x. NaN when nothing is there."""
    L = level(P, roll, pitch)
    k = (L[:, 0] > 0.5) & (np.abs(L[:, 1]) < half_width) & (L[:, 2] > zmin) & (L[:, 2] < zmax)
    return float(np.median(L[k, 0])) if k.any() else float('nan')


# ---- legs ----------------------------------------------------------------------------------------------------------------
def leg_velocity(t, P, w):
    """Base velocity in base_link from the stance feet. P: (N, 4, 3) foot positions lf, rf, lh, rh; w: (N, 3) gyro.
    Each foot gives v = -w x p_f - dp_f/dt; stance = the trot diagonal (lf+rh or rf+lh) whose feet are lower.
    Returns (v (N, 3), stance mask (N, 4))."""
    Pdot = np.gradient(P, t, axis=0)
    vfeet = -np.cross(w[:, None, :], P) - Pdot
    first = (P[:, 0, 2] + P[:, 3, 2]) < (P[:, 1, 2] + P[:, 2, 2])
    v = np.where(first[:, None], vfeet[:, [0, 3]].mean(1), vfeet[:, [1, 2]].mean(1))
    stance = np.stack([first, ~first, ~first, first], 1)
    return v, stance


def bin_mean(t, v, edges):
    """Mean of v in each [edges[k], edges[k+1]) bin (NaN where empty)."""
    idx = np.digitize(t, edges)
    return np.array([v[idx == k].mean() if np.any(idx == k) else np.nan for k in range(1, len(edges))])


# ---- Kalman filter -------------------------------------------------------------------------------------------------------
class KF1D:
    """Constant-velocity Kalman filter on s = [p, v]. Process noise: white acceleration of spectral density q [m^2/s^3];
    measurement z = p + noise of variance r [m^2]."""

    def __init__(self, p0, v0, P0, q, r):
        self.s = np.array([p0, v0], float); self.P = np.array(P0, float); self.q, self.r = q, r
        self.H = np.array([[1.0, 0.0]])

    def predict(self, dt):
        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = self.q * np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])
        self.s = F @ self.s; self.P = F @ self.P @ F.T + Q

    def update(self, z):
        """Returns the normalised innovation squared (NIS), chi-square with 1 degree of freedom if the filter is consistent."""
        y = z - (self.H @ self.s)[0]
        S = (self.H @ self.P @ self.H.T)[0, 0] + self.r
        K = (self.P @ self.H.T)[:, 0] / S
        self.s = self.s + K * y
        self.P = (np.eye(2) - np.outer(K, self.H[0])) @ self.P
        return y * y / S


    def nis(self, z):
        y = z - (self.H @ self.s)[0]
        return y * y / ((self.H @ self.P @ self.H.T)[0, 0] + self.r)


def run_kf(t, z, v0, q, r, gate=None, p0_var=1e-4, v0_var=0.01):
    """Filter the measurement series z(t); returns (N, 2) states, (N, 2) standard deviations, NIS, and a mask of the
    measurements used. With gate, a measurement whose NIS exceeds it is skipped (prediction only)."""
    kf = KF1D(z[0], v0, np.diag([p0_var, v0_var]), q, r)
    S, D, nis, used = [kf.s.copy()], [np.sqrt(np.diag(kf.P))], [0.0], [True]
    for k in range(1, len(t)):
        kf.predict(t[k] - t[k - 1])
        e = kf.nis(z[k]); nis.append(e); used.append(gate is None or e <= gate)
        if used[-1]:
            kf.update(z[k])
        S.append(kf.s.copy()); D.append(np.sqrt(np.diag(kf.P)))
    return np.array(S), np.array(D), np.array(nis), np.array(used)
