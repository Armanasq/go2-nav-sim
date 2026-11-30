"""7.10 support: a wall measurement that does not depend on what is straight ahead, and a Kalman filter driven by the accelerometer.
Pure numpy (estimation.py is shared with the other tasks of this stage and is not changed)."""
import math

import numpy as np

import estimation as es

GATE = 25.0   # NIS gate of the 7.10 filter (5 sigma). 9 (3 sigma) cut good readings: R comes from 20 standing scans, see README 7.10


def wall_distance(P, roll, pitch, guess=None, window=0.3, ymax=3.0, inlier=0.03):
    """Perpendicular distance from base_link to the wall ahead, from the levelled /lidar/points (Nx3, base_link).
    Fits the line x = a + b y to the points that lie within `window` of `guess` (the previous distance; without one, within
    0.5 m of the far end of the scan) and returns a / sqrt(1 + b^2): the distance along the wall normal, which does not change
    when the trunk yaws. Points outside the window (the box, the pallet) never enter the fit. NaN when too few points."""
    L = es.level(P, roll, pitch)
    k = (L[:, 0] > 0.5) & (np.abs(L[:, 1]) < ymax) & (L[:, 2] > -0.1) & (L[:, 2] < 0.4)
    x, y = L[k, 0], L[k, 1]
    if len(x) < 10:
        return float('nan')
    near = np.abs(x - (np.percentile(x, 98) - 0.15 if guess is None else guess)) < (0.5 if guess is None else window)
    if near.sum() < 10:
        return float('nan')
    a, b = float(np.median(x[near])), 0.0
    for _ in range(4):
        w = np.abs(x - a - b * y) < inlier
        if w.sum() < 8:
            return float('nan')
        a, b = np.linalg.lstsq(np.stack([np.ones(w.sum()), y[w]], 1), x[w], rcond=None)[0]
    return float(a / math.sqrt(1 + b * b))


def forward_accel(A, roll, pitch):
    """Forward (gravity-levelled) acceleration from raw accelerometer rows A (N, 3) at the given roll and pitch: the first row of
    the rotation of estimation.level, so the part of gravity that leaks into the body x axis when the trunk pitches is removed."""
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    return cp * A[:, 0] + sp * sr * A[:, 1] + sp * cr * A[:, 2]


class INSKF:
    """s = (p, v, b): position, speed and accelerometer bias along the walk. The levelled accelerometer a drives the prediction,
    u = a - b: p += v dt + u dt^2/2, v += u dt. White acceleration error of spectral density qa (m^2/s^3), bias random walk qb.
    The scan z = p + noise of variance r updates it."""

    def __init__(self, p0, v0, qa, qb, r, b0=0.0, p0_var=1e-4, v0_var=0.01, b0_var=0.05 ** 2):
        self.s = np.array([p0, v0, b0]); self.P = np.diag([p0_var, v0_var, b0_var]); self.qa, self.qb, self.r = qa, qb, r
        self.H = np.array([1.0, 0.0, 0.0])

    def predict(self, a, dt):
        u = a - self.s[2]
        F = np.array([[1, dt, -dt * dt / 2], [0, 1, -dt], [0, 0, 1.0]])
        self.s = np.array([self.s[0] + self.s[1] * dt + u * dt * dt / 2, self.s[1] + u * dt, self.s[2]])
        Q = np.zeros((3, 3)); Q[:2, :2] = self.qa * np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]]); Q[2, 2] = self.qb * dt
        self.P = F @ self.P @ F.T + Q

    def nis(self, z):
        return (z - self.H @ self.s) ** 2 / (self.H @ self.P @ self.H + self.r)

    def update(self, z):
        S = self.H @ self.P @ self.H + self.r; K = self.P @ self.H / S
        self.s = self.s + K * (z - self.H @ self.s); self.P = (np.eye(3) - np.outer(K, self.H)) @ self.P


def run_ins_kf(t, z, ta, a, v0, qa, qb, r, gate=None, **kw):
    """Filter the scan series z(t) with the accelerometer stream a(ta) between scans. Returns (N, 3) states, (N, 3) standard
    deviations, NIS, and the mask of the scans used (a scan whose NIS exceeds gate is skipped)."""
    kf = INSKF(z[0], v0, qa, qb, r, **kw); S, D, nis, used = [kf.s.copy()], [np.sqrt(np.diag(kf.P))], [0.0], [True]
    for k in range(1, len(t)):
        ev = np.concatenate([[t[k - 1]], ta[(ta > t[k - 1]) & (ta < t[k])], [t[k]]])
        for i in range(len(ev) - 1):
            kf.predict(a[max(np.searchsorted(ta, ev[i], side='right') - 1, 0)], ev[i + 1] - ev[i])
        e = kf.nis(z[k]); nis.append(e); used.append(gate is None or e <= gate)
        if used[-1]:
            kf.update(z[k])
        S.append(kf.s.copy()); D.append(np.sqrt(np.diag(kf.P)))
    return np.array(S), np.array(D), np.array(nis), np.array(used)
