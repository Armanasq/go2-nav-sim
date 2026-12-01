"""FR16 Reassess localisation after recovery (estimator consistency).

Pipeline of one seed (the module 15 box world, start (0, 0), goal (4, 0)):
  walk     module 15 run_mission: A*, DWA, trot on the module 11 InEKF estimate. A horizontal shove on the base (300 N for 0.2 s, azimuth random, onset random in
           3 to 6 s of the walk, repeated every 2 s at 1.5 times the force until the robot is down) topples the robot;
  fall     the filter keeps running on the real sensors (IMU, encoders, foot force); a shadow copy of it, fed the same samples and never corrected, is the
           naive filter;
  recover  the FR11 selector (observe, classify from the accelerometer, flip / half turn / roll / get-up, check, retry), each retry from the folded posture,
           a back-down robot alternating the FR11 flip, the FR10 half turn and the mirrored flip; budget 40 s;
  balance  the FR15 gate: module 09 stand gait until four feet carry load, tilt < 5 deg, base still and above 0.26 m for 0.3 s; then, still standing, 10 lidar scans 0.05 s apart;
  reassess orientation from gravity, position and yaw prior = the filter's dead-reckoned pose with sigma = 1 m + 0.5 m/s x (time since the topple), position and
           yaw fixed by a MAP scan-to-map match (graduated Gauss-Newton) of the mean of the 10 scans against the known box (point sigma 1 cm, weight 10), the filter
           re-initialised (state, covariance, bridge height offset);
  window   10 s after the fix: a new module 09 controller on the reassessed estimate (command rate-limited from zero as in FR15), a fresh module 15 Navigator; the filter
           gets a foot-height observation (stance feet on the flat floor of the map) at 5 Hz.
Truth (MuJoCo) is read for scoring and by the recovery and balance phases only; nothing in `reassess` or in the window controller reads it.
run(args) is called by run.py (motionlab.stage_main)."""
import copy
import importlib.util
import json
import pathlib
import sys
import time

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills')); sys.path.insert(0, str(HERE))
import motionlab as ml  # noqa: E402
import mujoco  # noqa: E402
import sim  # noqa: E402
import scenes as S  # noqa: E402
import navigation as N  # noqa: E402
import estimation as E11  # noqa: E402
import locomotion as L9  # noqa: E402
import FR11_recover as R11  # noqa: E402

MEASURED = {
    "ate_post_m": "ATE (translation, no alignment) of the estimate against MuJoCo truth over the 10 s after the reassessment, m; maximum over seeds",
    "yaw_error_post_deg": "absolute yaw error at the end of that window, degrees",
    "nees_pos_mean": "mean of e^T P^-1 e for the 3-D position error over that window; maximum over seeds",
    "nees_over_bound_frac": "fraction of window samples with NEES above 7.81 (95 % chi-square, 3 dof)",
    "naive_nees_pos_mean": "the same mean NEES for the run without reassessment, averaged over seeds (the ensemble mean NEES); the smallest seed value is reported beside it",
    "relocalised_all": "the reassessment produced a pose fix in every seed",
    "reassess_time_max_s": "time from the standing predicate to the pose fix, s; maximum"
}

CTRL_DT, NAV_DT = 0.004, 0.1
ACC = np.array([1.0, 1.0, 2.0])                        # command rate limits m/s^2, m/s^2, rad/s^2 (FR15)
import os  # noqa: E402
SHOVE_N, SHOVE_S, SHOVE_WINDOW = 300.0, 0.2, (3.0, 6.0)     # force on the base, duration, onset uniform in this window of the walk (s from the start)
SHOVE_GAP, SHOVE_GROWTH, SHOVE_MAX = 2.0, 1.5, 4
T_WINDOW = 10.0                                            # s scored after the fix
CHI2_95_3 = 7.81


def _load(name):
    sp = importlib.util.spec_from_file_location(f'fr16_ref_{name}', HERE / f'task_{name}.py')
    mod = importlib.util.module_from_spec(sp); sp.loader.exec_module(mod)
    return mod


F7, F8, F10 = _load('FR07'), _load('FR08'), _load('FR10')
import FR14_exec as FR14  # noqa: E402
imu_sid = lambda m: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, 'imu')


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def yaw_of(R):
    return float(np.arctan2(R[1, 0], R[0, 0]))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# ---- 2-D lidar and the scan-to-map match -----------------------------------------------------------------------------------------

BOX = S.NAV['world'].boxes[0]              # (cx, cy, sx, sy, h)
N_BEAMS, R_MIN, R_MAX, SIGMA_R = 1080, 0.2, 8.0, 0.01

def lidar(m, d, rng, site='imu'):
    """Horizontal 2-D scan in the BODY frame (the plane of the base x and y axes), N_BEAMS over 360 deg, range noise SIGMA_R.
    Returns (unit directions in the body frame, ranges with inf for no return)."""
    sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, site)
    o = d.site_xpos[sid].copy(); R = d.site_xmat[sid].reshape(3, 3)
    a = -np.pi + np.arange(N_BEAMS) * 2 * np.pi / N_BEAMS
    ub = np.c_[np.cos(a), np.sin(a), np.zeros(N_BEAMS)]
    uw = ub @ R.T
    gid = np.zeros(N_BEAMS, np.int32); dist = np.zeros(N_BEAMS)
    grp = np.zeros(6, np.uint8); grp[0] = 1
    mujoco.mj_multiRay(m, d, o, uw.ravel().copy(), grp, 1, -1, gid, dist, None, N_BEAMS, 50.0)
    hit = (dist >= 0) & (m.geom_type[np.maximum(gid, 0)] != mujoco.mjtGeom.mjGEOM_PLANE)
    r = np.where(hit, dist + SIGMA_R * rng.standard_normal(N_BEAMS), np.inf)
    r[(r < R_MIN) | (r > R_MAX)] = np.inf
    return ub, r                                   # unit beam directions (body frame) and ranges, inf where there is no return


def leveled(ub, r, Rl):
    """Hits as points and every beam as a direction in the leveled frame (xy of R_lev u): src (n, 2), dirs (M, 2) unit, rng (M)."""
    u = ub @ Rl.T
    ok = np.isfinite(r)
    pts = (u[ok] * r[ok, None])[:, :2]
    nxy = np.linalg.norm(u[:, :2], axis=1)
    rr = np.where(ok, r * nxy, R_MAX)
    return pts, u[:, :2] / nxy[:, None], rr


def box_entry(o, dirs, box=BOX):
    """Distance along each ray (origin o, unit directions dirs (M, 2)) to the box, inf if the ray misses it; 0 if o is inside."""
    cx, cy, sx, sy, _ = box
    lo = np.array([cx - sx / 2, cy - sy / 2]) - o; hi = np.array([cx + sx / 2, cy + sy / 2]) - o
    with np.errstate(divide='ignore', invalid='ignore'):
        t1, t2 = lo / dirs, hi / dirs
    tmin = np.nanmax(np.minimum(t1, t2), axis=1); tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    return np.where(tmax >= np.maximum(tmin, 0.0), np.maximum(tmin, 0.0), np.inf)


def boundary(p, box=BOX):
    """Closest point on the outline of the box to each row of p (n, 2), and the distance."""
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
    return out, np.linalg.norm(p - out, axis=1)

def rot(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, -s], [s, c]])

def free_cost(x, dirs, rr, sigma, tau, margin=0.05, k=1.0):
    """Free-space term: a beam whose line to its end (R_MAX for a beam without return) enters the box earlier than margin before the end
    cannot have been measured from this pose; each such beam costs tau^2 / sigma^2."""
    t = box_entry(x[:2], dirs @ rot(x[2]).T)
    return k * float(np.sum(t < rr - margin)) * tau ** 2 / sigma ** 2


def _gn(src, x, x0, Pi, sigma, tau, iters, k=1.0):
    """Gauss-Newton on the point-to-point residual with Geman-McClure weights plus the Gaussian prior. Returns x, H, cost."""
    for _ in range(iters):
        q = src @ rot(x[2]).T + x[:2]
        c, dist = boundary(q); r = q - c
        w = (sigma ** 2 / (sigma ** 2 + dist ** 2)) ** 2
        perp = np.c_[-(q[:, 1] - x[1]), q[:, 0] - x[0]]
        J = np.zeros((2 * len(q), 3)); J[0::2, 0] = 1; J[1::2, 1] = 1; J[0::2, 2] = perp[:, 0]; J[1::2, 2] = perp[:, 1]
        W = np.repeat(w, 2)
        H = k * J.T @ (J * W[:, None]) / sigma ** 2 + Pi
        dx = x - x0; dx[2] = wrap(dx[2])
        step_ = -np.linalg.solve(H, k * J.T @ (W * r.ravel()) / sigma ** 2 + Pi @ dx)
        x = x + step_; x[2] = wrap(x[2])
        if np.linalg.norm(step_[:2]) < 1e-5 and abs(step_[2]) < 1e-5:
            break
    q = src @ rot(x[2]).T + x[:2]; _, dist = boundary(q)
    dx = x - x0; dx[2] = wrap(dx[2])
    return x, H, float(k * np.sum(np.minimum(dist, tau) ** 2) / sigma ** 2 + dx @ Pi @ dx), dist


def _local(srcc, c, x0, Pi, sigma, tau, step, dstep, k=1.0, n=3):
    """Best cell of a (2n+1)^3 grid of step/4 in x, y and dstep/3 in yaw around the coarse cell c (the same truncated cost as the coarse grid)."""
    g = np.arange(-n, n + 1)
    X, Y = np.meshgrid(c[0] + g * step / 4, c[1] + g * step / 4, indexing='ij'); T = np.c_[X.ravel(), Y.ravel()]
    best = (np.inf, c)
    for a in c[2] + g * dstep / 3:
        _, dist = boundary(((srcc @ rot(a).T)[None, :, :] + T[:, None, :]).reshape(-1, 2)); dist = dist.reshape(len(T), -1)
        dp = np.c_[T - x0[:2], np.full(len(T), wrap(a - x0[2]))]
        cost = k * (np.minimum(dist, 4 * tau) ** 2).sum(1) / sigma ** 2 + np.einsum('ij,jk,ik->i', dp, Pi, dp)
        k = int(np.argmin(cost))
        if cost[k] < best[0]:
            best = (cost[k], np.r_[T[k], a])
    return best[1].copy()


def match(src, dirs, rr, x0, P0, sigma=0.03, nk=1.0, step=0.10, dstep=np.radians(3.0), n_sigma=3.0, max_pos=7.0, max_yaw=np.radians(60), tau=0.2, iters=100, k_best=12):
    """MAP scan-to-map match of src (n, 2, leveled body frame) to the box outline, prior N(x0, P0) over (x, y, yaw): coarse grid
    over +-n_sigma of the prior (capped), the k_best cheapest separated cells refined by Gauss-Newton, the cheapest result kept.
    Returns (x, covariance 3x3 = inverse Gauss-Newton Hessian incl. the prior, info)."""
    Pi = np.linalg.inv(P0)
    sx = min(n_sigma * np.sqrt(P0[0, 0]), max_pos); sy = min(n_sigma * np.sqrt(P0[1, 1]), max_pos); sa = min(n_sigma * np.sqrt(P0[2, 2]), max_yaw)
    step = step if max(sx, sy) <= 2.5 else 2 * step                  # a wide search (a long fall) uses a coarser grid; Gauss-Newton refines
    srcc = src[::max(1, len(src) // 100)]
    gx = x0[0] + np.arange(-sx, sx + 1e-9, step); gy = x0[1] + np.arange(-sy, sy + 1e-9, step); ga = x0[2] + np.arange(-sa, sa + 1e-9, dstep)
    X, Y = np.meshgrid(gx, gy, indexing='ij'); T = np.c_[X.ravel(), Y.ravel()]
    cells, costs = [], []
    for a in ga:
        Q = (srcc @ rot(a).T)[None, :, :] + T[:, None, :]
        _, dist = boundary(Q.reshape(-1, 2)); dist = dist.reshape(len(T), -1)
        c = nk * (np.minimum(dist, 4 * tau) ** 2).sum(1) * (len(src) / len(srcc)) / sigma ** 2                      # wide capture range for the coarse grid
        dp = np.c_[T - x0[:2], np.full(len(T), wrap(a - x0[2]))]
        c = c + np.einsum('ij,jk,ik->i', dp, Pi, dp)
        cells.append(np.c_[T, np.full(len(T), a)]); costs.append(c)
    cells, costs = np.vstack(cells), np.concatenate(costs)
    order = np.argsort(costs); picked = []
    for k in order:
        if all(np.hypot(*(cells[k, :2] - cells[j, :2])) > 2 * step or abs(wrap(cells[k, 2] - cells[j, 2])) > 2 * dstep for j in picked):
            picked.append(k)
        if len(picked) >= k_best:
            break
    best = None
    for k in picked:
        x = _local(srcc, cells[k], x0, Pi, sigma, tau, step, dstep, nk)          # the coarse cell is as wide as the box: look around it on a finer grid first
        for sg in (max(sigma, 0.10), max(sigma, 0.05)):               # graduated: wide Geman-McClure scale first, so a cell off by several sigma is still pulled in
            if sg > sigma:
                x = _gn(src, x, x0, Pi, sg, tau, 10, nk)[0]
        x, H, c, dist = _gn(src, x, x0, Pi, sigma, tau, iters, nk)
        c += free_cost(x, dirs, rr, sigma, tau, k=nk)
        if best is None or c < best[0]:
            best = (c, x, H, dist)
    c, x, H, dist = best
    return x, np.linalg.inv(H), dict(n=len(src), rms=float(np.sqrt(np.mean(np.minimum(dist, tau) ** 2))), n_in=int((dist < 0.09).sum()), cost=float(c))


# ---- estimator bookkeeping -----------------------------------------------------------------------------------------------------

def pos_cov(flt):
    """Covariance of the world position error p_hat - p of the IMU point. The InEKF error is eta = X_hat X^-1, so
    p_hat - p = xi_p - [p]x xi_R to first order: Sigma = P_pp - S P_Rp - P_pR S^T + S P_RR S^T, S = skew(p_hat)."""
    S_ = skew(flt.p); P = flt.P; JR, JP = E11.JR, E11.JP
    return P[JP, JP] - S_ @ P[JR, JP] - P[JP, JR] @ S_.T + S_ @ P[JR, JR] @ S_.T


class Tee:
    """The sensor object the Bridge reads. read() returns the real sample and steps the shadow filter with the same sample;
    the last 0.5 s of accelerometer and gyro samples are kept for the reassessment."""
    def __init__(self, sens, shadow):
        self.sens, self.shadow = sens, shadow
        self.hist = []

    def read(self):
        gy, ac, q, dq, contact = self.sens.read()
        if gy is not None:
            if self.shadow is not None:
                self.shadow.step(gy, ac, q, dq, contact, CTRL_DT)
            self.hist.append((gy.copy(), ac.copy())); self.hist = self.hist[-125:]
        return gy, ac, q, dq, contact

    def __getattr__(self, k):
        return getattr(self.sens, k)


class SimReset(RuntimeError):
    pass


class Rig:
    """Per-step hook: sensors, filter ticks (when no controller ticks them), truth tracker, 20 Hz log of both filters against truth."""
    COLS = ['t', 'phase', 'pt', 'Rt', 'p', 'R', 'S', 'pn', 'Rn', 'Sn']

    def __init__(self, m, br, tee):
        self.m, self.br, self.tee, self.sens = m, br, tee, tee.sens
        self.sid = imu_sid(m); self.k = 0; self.tick = True; self.phase = 'fall'
        self.tr = F7.Tracker(); self.rows = []; self.t_log = -1.0; self.t_prev = -1.0
        self.shadow = tee.shadow; self.film = None

    def __call__(self, m, d):
        if d.time < self.t_prev - 1e-9:                      # MuJoCo resets the state after an unstable step (Nan in QACC)
            raise SimReset(f'simulation reset at t={self.t_prev:.2f}')
        self.t_prev = d.time
        self.sens.physics_step(m, d)
        self.k += 1
        if self.tick and self.k % 2 == 0:
            self.br.tick(d)
        self.tr(m, d)
        if d.time - self.t_log >= 0.05 - 1e-9:
            self.t_log = d.time
            R = d.site_xmat[self.sid].reshape(3, 3)
            f, n = self.br.flt, self.shadow
            self.rows.append(dict(t=d.time, phase=self.phase, pt=d.site_xpos[self.sid].copy(), Rt=R.copy(), p=f.p.copy(), R=f.R.copy(), S=pos_cov(f),
                                  pn=n.p.copy(), Rn=n.R.copy(), Sn=pos_cov(n), tilt=S.true_tilt_deg(d)))
            if self.film is not None:
                self.film.err = (float(np.linalg.norm(f.p - d.site_xpos[self.sid])), float(np.linalg.norm(n.p - d.site_xpos[self.sid])))
        if self.film is not None:
            self.film(m, d, self.phase, getattr(self.film, 'err', None))


def nees_series(rows, key='p', cov='S'):
    e = np.array([r[key] - r['pt'] for r in rows])
    return np.array([x @ np.linalg.solve(r[cov], x) for x, r in zip(e, rows)]), np.linalg.norm(e, axis=1)


# ---- one episode: walk, fall, recover ----------------------------------------------------------------------------------------

def build(seed, conditions=None):
    c = {**S.CONDITIONS, **(conditions or {})}
    m, d = N.build_model(S.NAV['world'])
    rng = np.random.default_rng(seed)
    k, pay = rng.uniform(*c['friction_scale']), rng.uniform(*c['payload_kg'])
    m.geom_friction[:, 0] *= k; m.body_mass[sim.index(m).base] += pay
    mujoco.mj_setConst(m, d)
    return m, d, dict(friction_scale=float(k), payload_kg=float(pay))


def walk_and_fall(seed, entry, force=SHOVE_N, t_fix=None, az_fix=None, t_max=40.0, film=None):
    m, d, cond = build(seed, entry.get('conditions'))
    idx = sim.index(m)
    rng = np.random.default_rng([seed, 16])
    t_shove = float(rng.uniform(*SHOVE_WINDOW)); az = float(rng.uniform(0, 2 * np.pi))
    t_shove = t_shove if t_fix is None else t_fix; az = az if az_fix is None else az_fix
    f = force * np.array([np.cos(az), np.sin(az), 0.0])
    occ, org = N.occupancy(S.NAV['world'], 0.05, (-1, 5.5), (-3, 3))
    nav = N.Navigator(occ, 0.05, org, S.NAV['goal'])
    miss = N.Mission(S.NAV['start'], S.NAV['goal'], t_max=t_max, seed=seed)
    st = {}

    def rec(m, d):
        t = d.time - st.get('t0', 1e9)
        k = int((t - t_shove) // SHOVE_GAP)                           # the shove is repeated every SHOVE_GAP s, 1.5 times harder each time, until the robot is down
        d.xfrc_applied[idx.base, :3] = f * SHOVE_GROWTH ** k if 0 <= k < SHOVE_MAX and t - t_shove - k * SHOVE_GAP < SHOVE_S else 0.0
        if film is not None and 't0' in st:
            film.t_from = min(film.t_from, st['t0'] + t_shove - 1.0); film(m, d, 'walk')

    trace = []

    def on_nav(m, d, br, nav, state):                                  # what the robot knows: the estimate, its tilt and covariance, 10 Hz
        if 't0' not in st:
            st['t0'] = state['t_start']
        st['br'] = br
        f = br.flt
        trace.append(dict(t=d.time, p=f.p.copy(), yaw=yaw_of(f.R), tilt=float(np.degrees(np.arccos(np.clip(f.R[2, 2], -1, 1)))), S=pos_cov(f)))
    out = N.run_mission(m, d, miss, nav, on_nav=on_nav, rec=rec, stop_on_collision=False)
    d.xfrc_applied[:] = 0.0                                          # the shove may still be on when the mission loop stops
    return m, d, cond, out, st['br'], dict(t_shove=t_shove, az_deg=float(np.degrees(az)), t_walk0=st['t0']), trace


R11.BUDGET_S = 40.0                      # the FR11 budget is 19 s from a resting start; a tumble can need a second round of primitives (this process only)


class Runner(R11.Runner):
    """The FR11 selector with one change: a back-down robot is flipped (FR11) on the first and every second attempt and turned on its side by the
    FR10 half turn (then rolled by FR08/FR09 as the label says) in between, so a stall of one primitive does not repeat it."""
    n_inv = n_obs = 0

    def observe(self, max_s=2.0):
        """As FR11, but every retry starts from the folded lying posture (the common start of the FR07 to FR10 primitives, as in the FR14 retry)."""
        self.n_obs += 1
        if self.n_obs > 1:
            self.mark('FOLD')
            self.advance(self.pd(F10.Q_LIE, 60.0, 3.0), 1.5)
        return super().observe(max_s)

    def flip(self):
        self.n_inv += 1
        if self.n_inv % 4 == 3:
            return self.flip_mirrored()
        if self.n_inv % 2 == 1:
            return super().flip()
        self.mark('HALF_TURN')
        sk = FR14.half_skill(); ctrl = sk.controller(self.m, None)
        self.advance(ctrl, F10.T_HALF + F10.WAIT_MAX_S, stop=lambda: sk.done(self.m, self.d, None))


def _flip_mirrored(self):
    """FR11's flip with the left and right legs exchanged (hip angle negated): the same motion towards the other side."""
    saved = R11.FLIP
    p = np.array(saved['p'], float); q = p.copy(); sg = np.array([-1.0, 1.0, 1.0])
    q[0:3], q[3:6], q[6:9], q[9:12] = p[3:6] * sg, p[0:3] * sg, p[9:12] * sg, p[6:9] * sg
    R11.FLIP = dict(saved, p=q.tolist())
    try:
        R11.Runner.flip(self)
    finally:
        R11.FLIP = saved


Runner.flip_mirrored = _flip_mirrored


def recover(m, d, rig, seed):
    """From the topple to the standing predicate: the FR11 selector (observe, classify, act, check, retry), driven by its own noisy IMU and encoders."""
    r = Runner(m, d, seed, rec=rig)
    ok = r.run()
    return dict(attempts=[dict(label=lab, true=tru, t=t, status='') for t, lab, tru in r.attempts], stood=bool(ok), phases=[(round(t, 2), n) for t, n, _ in r.phases])


# ---- reassessment -------------------------------------------------------------------------------------------------------------

PARAMS = dict(sig_p=1.0, v_dr=0.5, sig_yaw=np.radians(5.0), sigma=0.01, n_scans=10, scan_dt=0.05, floor_p=0.03, floor_yaw=np.radians(1.0), sig_tilt=np.radians(0.6),
              sig_z=0.005, sig_v=0.03, min_inliers=15, tilt_trusted_deg=8.0)


def Rx(a):
    c, s_ = np.cos(a), np.sin(a); return np.array([[1, 0, 0], [0, c, -s_], [0, s_, c]])


def Ry(a):
    c, s_ = np.cos(a), np.sin(a); return np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]])


def Rz(a):
    c, s_ = np.cos(a), np.sin(a); return np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])


def reassess(rig, m, d, rng, trace, t_lost, P=PARAMS):
    """Re-initialise rig.br.flt. Inputs: the last 0.5 s of IMU samples, the encoders, one lidar scan, the estimate before the topple
    (trace), the known box. Returns a dict (ok, fix, covariance, tilt, ...); no truth is read."""
    t_cpu = time.process_time()
    br = rig.br; f = br.flt
    hist = rig.tee.hist[-125:]
    gy = np.mean([h[0] for h in hist], 0); ac = np.mean([h[1] for h in hist], 0)
    zb = ac / np.linalg.norm(ac)                                      # the world up direction in the body frame (specific force at rest)
    th, ph = -np.arcsin(np.clip(zb[0], -1, 1)), np.arctan2(zb[1], zb[2])
    Rl = Ry(th) @ Rx(ph)                                               # R = Rz(yaw) Rl
    scans = getattr(rig, 'scans', None) or [lidar(m, d, rng)]          # the burst taken while the balance controller held the stand (settle_gate)
    r_bar = np.mean([r for _, r in scans], 0)                          # the robot stands still, the beams are the same in every scan (hit or miss is geometry, the noise is added to the range):
    src, dirs, rr = leveled(scans[0][0], r_bar, Rl)                    # the mean range of a beam has the standard deviation sigma_r / sqrt(n_scans); the match weights it n_scans times
    Sf = pos_cov(f)                                                    # the prior is the filter's own dead-reckoned pose, its covariance inflated
    x0 = np.array([f.p[0], f.p[1], yaw_of(f.R)])
    sg = P['sig_p'] + P['v_dr'] * (d.time - t_lost)                   # dead-reckoning growth over the fall: sigma = sigma_0 + v_dr T_f
    P0 = np.diag([sg ** 2 + Sf[0, 0], sg ** 2 + Sf[1, 1], P['sig_yaw'] ** 2])
    out = dict(x0=x0.tolist(), n_points=len(src), n_scans=len(scans))
    if len(src) < P['min_inliers']:
        out.update(ok=False, why='box not in view'); return out
    x, cov, info = match(src, dirs[::3], rr[::3], x0, P0, sigma=P['sigma'], nk=len(scans))
    cov = cov + np.diag([P['floor_p'] ** 2, P['floor_p'] ** 2, P['floor_yaw'] ** 2])
    out.update(info, x=x.tolist(), cov=cov.tolist())
    if info['n_in'] < P['min_inliers']:
        out.update(ok=False, why='too few inliers'); return out
    # the filter's new state
    R_new = Rz(x[2]) @ Rl
    Fk, _, _ = br.legs(rig.sens.q)                                      # feet relative to the IMU, body frame
    z = N.FOOT_Z - np.mean((Fk @ R_new.T)[:, 2])
    p_new = np.array([x[0], x[1], z])
    # covariance in the filter's coordinates: error vector (e_p, xi_R); xi_p = e_p + S xi_R, S = skew(p_new)
    Sg = skew(p_new)
    S_RR = np.diag([P['sig_tilt'] ** 2, P['sig_tilt'] ** 2, cov[2, 2]])
    S_ee = np.zeros((3, 3)); S_ee[:2, :2] = cov[:2, :2]; S_ee[2, 2] = P['sig_z'] ** 2
    S_eR = np.zeros((3, 3)); S_eR[:2, 2] = cov[:2, 2]
    Pn = f.P.copy()
    reset = np.r_[0:24]
    Pn[reset, :] = 0.0; Pn[:, reset] = 0.0
    Pn[E11.JR, E11.JR] = S_RR
    Pn[E11.JP, E11.JR] = S_eR + Sg @ S_RR; Pn[E11.JR, E11.JP] = Pn[E11.JP, E11.JR].T
    Pn[E11.JP, E11.JP] = S_ee + S_eR @ Sg.T + Sg @ S_eR.T + Sg @ S_RR @ Sg.T
    Pn[E11.JV, E11.JV] = np.eye(3) * P['sig_v'] ** 2
    Pn[E11.ID, E11.ID] = np.eye(12) * 1.0                              # overwritten by the touchdown of each foot
    Pn[E11.IBG, E11.IBG] = np.eye(3) * ((N.GYRO['N'] / np.sqrt(len(hist) * CTRL_DT)) ** 2 + N.BIAS_LEAK_SD ** 2)
    f.R, f.p, f.v, f.d = R_new, p_new, np.zeros(3), np.zeros((4, 3))
    f.bg = gy.copy(); f.P = 0.5 * (Pn + Pn.T)
    f.active[:] = False; f.slip[:] = False
    br.z_off = 0.0                                                      # the bridge's height offset belongs to the old (drifted) z; the first foot touchdown sets it again
    out.update(ok=True, tilt_est_deg=float(np.degrees(np.arccos(np.clip(R_new[2, 2], -1, 1)))), cpu_s=time.process_time() - t_cpu)
    return out


def height_update(f, sd=0.01, floor=0.02):
    """The map is a flat floor: a stance foot's centre is FOOT_Z above it. Scalar update per active foot on the world z of its anchor d_i,
    r = d_z - FOOT_Z; with d_hat - d = xi_d - [d_hat]x xi_R (the right-invariant error, as for the position) the row of H is xi_di,z - ([d_hat]x)[2] xi_R."""
    idx = np.flatnonzero(f.active)
    if len(idx) < 2:
        return
    H = np.zeros((len(idx), E11.NS)); r = np.zeros(len(idx))
    for k, i in enumerate(idx):
        r[k] = f.d[i][2] - N.FOOT_Z
        H[k, E11.JR] = -skew(f.d[i])[2]; H[k, E11.dslot(i)][2] = 1.0
    dx, _ = f.joseph(H, r, np.eye(len(idx)) * sd ** 2)
    f.correct(dx)
    u = np.zeros(E11.NS); u[E11.JP.start + 2] = 1.0                    # the part of the foot-height error that repeats (soft-contact sag, kinematic offsets) does not average away:
    for i in range(4):
        u[E11.dslot(i).start + 2] = 1.0                                # a common shift of the height of the body and of the four anchors, which the foot updates cannot remove
    f.P += max(0.0, floor ** 2 - pos_cov(f)[2, 2]) * np.outer(u, u)    # keeps the claimed standard deviation of the height at `floor`


class Gate:
    """FR15 gate: module 09 may start walking when the robot is standing (four feet above 12 N, tilt below 5 deg, base still), the base is at
    least 0.26 m high, continuously for 0.3 s."""
    def __init__(self):
        self.since = None

    def __call__(self, m, d):
        ok = ml.standing(m, d)[0] and d.qpos[2] >= 0.26
        self.since = (d.time if self.since is None else self.since) if ok else None
        return self.since is not None and d.time - self.since >= 0.3


class _Open(Exception):
    pass


def settle_gate(m, d, rig, rng, max_s=3.0, P=PARAMS):
    """FR15 balance phase: the module 09 stand gait (GRF QP) holds the body until the gate opens, then, still standing, the lidar takes
    P['n_scans'] scans P['scan_dt'] apart (rig.scans). Returns whether the gate opened and the scans were taken."""
    loc = L9.Locomotion(m, L9.gaits()['stand']); gate = Gate(); t0 = d.time; st = dict(t_open=None); rig.scans = []

    def ctrl(m, d):                                                    # the simulator state, as in the recovery skills; the filter keeps running through the rig
        if st['t_open'] is None and gate(m, d) and d.time - t0 >= 0.6:
            st['t_open'] = d.time
        if st['t_open'] is not None:
            if len(rig.scans) <= int((d.time - st['t_open']) / P['scan_dt'] + 1e-9):
                rig.scans.append(lidar(m, d, rng))
            if len(rig.scans) >= P['n_scans']:
                raise _Open
        return loc(m, d)
    try:
        sim.run(m, d, ctrl, max_s + P['n_scans'] * P['scan_dt'], CTRL_DT, on_step=rig)
    except _Open:
        return True
    return False


# ---- the window: walk on the reassessed estimate ------------------------------------------------------------------------------

P_H = 0.01                                                         # m, standard deviation of the foot-height observation (the claimed height keeps a floor of twice that)


def window(m, d, rig, T=T_WINDOW):
    br = rig.br; idx = sim.index(m)
    occ, org = N.occupancy(S.NAV['world'], 0.05, (-1, 5.5), (-3, 3))
    nav = N.Navigator(occ, 0.05, org, S.NAV['goal'])
    c = N.make_controller(m); c.gait = N.shifted(L9.gaits()['trot'], d.time)
    st = dict(t_nav=-1.0, cmd=np.zeros(3), u=np.zeros(3), fault=None); t_w0 = float(d.time)
    rig.tick = False; rig.phase = 'window'

    def ctrl(m, d):
        es = br.tick(d)
        st['k'] = st.get('k', 0) + 1
        if st['k'] % 50 == 0:                                          # 5 Hz: the foot-height observation is as good as the floor is flat, and each sample shares the anchor
            height_update(br.flt, P_H)
        if d.time - st['t_nav'] >= NAV_DT - 1e-9:
            st['t_nav'] = d.time
            if not nav.done:
                try:
                    v, w, _ = nav.step(br.pose2d()); st['cmd'] = np.array([v, 0.0, w])
                except IndexError:                                      # the estimate is outside the module 15 planning grid (x in -1 to 5.5 m, y in -3 to 3 m): stand and be scored
                    st['cmd'] = np.zeros(3); st['off_map'] = True
            else:
                st['cmd'] = np.zeros(3)
        st['u'] = st['u'] + np.clip(st['cmd'] - st['u'], -ACC * CTRL_DT, ACC * CTRL_DT)       # rate limit from zero (FR15, module 09 validate.py)
        c.cmd[:] = st['u']
        try:
            return c(m, es)
        except ValueError as e:
            st['fault'] = str(e); st['t_fault'] = float(d.time); st['tilt'] = S.true_tilt_deg(d); st['dq'] = float(np.abs(d.qpos[7:] - sim.Q_STAND).max()); st['z'] = float(d.qpos[2]); raise
    try:
        sim.run(m, d, ctrl, T, CTRL_DT, on_step=rig)
    except ValueError:
        pass
    return dict(fault=st['fault'], nav_done=nav.done, off_map=bool(st.get('off_map')), **{k: st[k] for k in ('t_fault', 'tilt', 'dq', 'z') if k in st}, t_window0=t_w0)


def episode(seed, entry, P=PARAMS, with_window=True, film=None):
    try:
        return _episode(seed, entry, P, with_window, film)
    except SimReset as e:
        return dict(seed=int(seed), status='sim unstable: ' + str(e)), None


def _episode(seed, entry, P=PARAMS, with_window=True, film=None):
    t0 = time.time()
    m, d, cond, out, br, info, trace = walk_and_fall(seed, entry, film=film)
    lost = bool(out['fell'] or out['fault'])                    # tilt beyond 50 deg, or module 08's QP has no feasible start (the controller is lost)
    res = dict(seed=int(seed), cond=cond, info=info, fell=bool(out['fell']), fault=out['fault'], reached=bool(out['reached']), t_lost=float(d.time))
    if not lost:
        res['status'] = 'not toppled'; return res, None
    shadow = copy.deepcopy(br.flt)
    tee = Tee(br.sens, shadow); br.sens = tee
    rig = Rig(m, br, tee); rig.film = film
    res['rec'] = recover(m, d, rig, seed)
    res['rec']['t_end'] = float(d.time)
    if not res['rec']['stood']:
        res['status'] = 'not recovered'; res['rows'] = rig.rows; return res, (m, d, rig)
    t_stand = float(rig.tr.since)
    rng = np.random.default_rng([seed, 17])
    gate = settle_gate(m, d, rig, rng, P=P)
    pre = rig.rows[-1]
    rig.phase = 'reassess'
    fix = reassess(rig, m, d, rng, trace, res['t_lost'], P)
    fix['t_stand'] = t_stand; fix['t_fix'] = float(d.time)
    fix['err_before_p'] = float(np.linalg.norm(pre['p'] - pre['pt'])); fix['err_before_yaw_deg'] = float(np.degrees(wrap(yaw_of(pre['R']) - yaw_of(pre['Rt']))))
    res['fix'] = fix
    if not fix['ok']:
        res['status'] = 'no fix'; res['rows'] = rig.rows; return res, (m, d, rig)
    k_fix = len(rig.rows)
    res['window'] = window(m, d, rig) if with_window else None
    res['rows'] = rig.rows; res['k_fix'] = k_fix; res['status'] = 'ok'; res['wall_s'] = time.time() - t0
    return res, (m, d, rig)


def seed_metrics(res):
    """Per-seed numbers of the window; None where the seed produced no fix or no window."""
    if res.get('status') != 'ok' or not res['window'] or res['window']['fault']:
        return None
    W = [r for r in res['rows'] if r['phase'] == 'window']
    n, e = nees_series(W, 'p', 'S'); nn, en = nees_series(W, 'pn', 'Sn')
    yaw = abs(np.degrees(wrap(yaw_of(W[-1]['R']) - yaw_of(W[-1]['Rt']))))
    fix = res['fix']
    return dict(ate=float(np.sqrt(np.mean(e ** 2))), yaw_end=float(yaw), nees=float(n.mean()), over=float((n > CHI2_95_3).sum()), n=int(len(n)),
                naive_nees=float(nn.mean()), naive_ate=float(np.sqrt(np.mean(en ** 2))), t_fix=float(fix['t_fix'] - fix['t_stand'] + fix['cpu_s']),
                err_end=float(e[-1]), max_tilt_window=float(max(r['tilt'] for r in W)))


# ---- acceptance run ----------------------------------------------------------------------------------------------------------

def _worker(seed):
    entry = json.loads((HERE / 'acceptance.json').read_text())['FR16']
    res, aux = episode(seed, entry)
    rows = res.pop('rows', None) or []
    res['series'] = [dict(t=r['t'], phase=r['phase'], tilt=r['tilt'], pt=r['pt'], p=r['p'], pn=r['pn'], S=r['S'], Sn=r['Sn']) for r in rows[::2]]
    res['metrics'] = seed_metrics(dict(res, rows=rows)) if rows and res.get('status') == 'ok' else None
    return res


def figure(r, path, seed):
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rows = r['series']; t = np.array([x['t'] for x in rows])
    ph = np.array([x['phase'] for x in rows])
    e = np.array([x['p'] - x['pt'] for x in rows]); en = np.array([x['pn'] - x['pt'] for x in rows])
    nees = np.array([v @ np.linalg.solve(x['S'], v) for v, x in zip(e, rows)]); neesn = np.array([v @ np.linalg.solve(x['Sn'], v) for v, x in zip(en, rows)])
    sd = np.sqrt([np.trace(x['S']) for x in rows]); sdn = np.sqrt([np.trace(x['Sn']) for x in rows])
    t_fix = r['fix']['t_fix']; t_lost = r['t_lost']
    fig, ax = plt.subplots(1, 3, figsize=(13.5, 3.9), gridspec_kw=dict(width_ratios=[1.25, 1.25, 1.0]))
    for a in ax[:2]:
        a.axvspan(t_lost, r['fix']['t_stand'], color='0.9', label='fall and recovery'); a.axvline(t_fix, color='k', lw=1, ls=':')
        a.set_xlabel('time (s)')
    ax[0].semilogy(t, np.maximum(neesn, 1e-2), c='tab:red', label='no reassessment'); ax[0].semilogy(t, np.maximum(nees, 1e-2), c='tab:blue', label='reassessed')
    ax[0].axhline(CHI2_95_3, c='k', lw=0.8, ls='--'); ax[0].text(t[-1], CHI2_95_3 * 1.15, '7.81 (95 %, 3 dof)', fontsize=8, ha='right'); ax[0].set_ylim(1e-2, 1e3)
    ax[0].set_ylabel('NEES of the position'); ax[0].legend(fontsize=8, loc='upper left'); ax[0].set_title('consistency (seed %d)' % seed, fontsize=10)
    ax[1].plot(t, np.linalg.norm(en, axis=1), c='tab:red', label='error, no reassessment'); ax[1].plot(t, np.linalg.norm(e, axis=1), c='tab:blue', label='error, reassessed')
    ax[1].plot(t, 3 * sdn / np.sqrt(3), c='tab:red', lw=0.8, ls='--', label='3 sigma per axis, no reassessment'); ax[1].plot(t, 3 * sd / np.sqrt(3), c='tab:blue', lw=0.8, ls='--', label='3 sigma per axis, reassessed')
    ax[1].set_ylim(0, 3.0); ax[1].set_ylabel('position error (m)'); ax[1].legend(fontsize=7, loc='upper left'); ax[1].set_title('error against the filter\'s own claim', fontsize=10)
    pt = np.array([x['pt'][:2] for x in rows]); p = np.array([x['p'][:2] for x in rows]); pn = np.array([x['pn'][:2] for x in rows])
    cx, cy, sx, sy, _ = BOX
    ax[2].add_patch(plt.Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, color='0.7')); ax[2].plot(*pt.T, c='k', lw=1.2, label='truth'); ax[2].plot(*pn.T, c='tab:red', lw=0.9, label='no reassessment')
    ax[2].plot(*p.T, c='tab:blue', lw=0.9, label='reassessed'); ax[2].plot(*S.NAV['goal'], 'g*', ms=10); ax[2].set_aspect('equal'); ax[2].set_xlabel('x (m)'); ax[2].set_ylabel('y (m)')
    ax[2].legend(fontsize=7); ax[2].set_title('top view', fontsize=10)
    fig.tight_layout(); path = pathlib.Path(path); path.parent.mkdir(parents=True, exist_ok=True); fig.savefig(path, dpi=100); plt.close(fig)


class Film:
    """Time-lapse recorder: one frame per FRAME_DT of simulation time from t_from, encoded at 30 fps (a speed-up of 30 * FRAME_DT), with the phase and
    the position error of both filters written on the frame. Owns the ffmpeg pipe; close() writes the last frame as a PNG."""
    FRAME_DT, MAX_FRAMES = 0.06, 580

    def __init__(self, mp4, png):
        self.mp4, self.png = pathlib.Path(mp4), pathlib.Path(png)
        self.rec = None; self.proc = None; self.n = 0; self.t_next = 0.0; self.t_from = np.inf; self.last = None

    def __call__(self, m, d, phase, err=None):
        if d.time < self.t_from or d.time + 1e-9 < self.t_next or self.n >= self.MAX_FRAMES:
            return
        import subprocess
        from PIL import Image, ImageDraw
        if self.rec is None:
            self.rec = sim.Recorder(m, None, width=960, height=540, distance=2.6, azimuth=150, elevation=-22, contacts=True)
            if not self.rec.ok:
                self.n = self.MAX_FRAMES; return
        self.t_next = d.time + self.FRAME_DT
        im = Image.fromarray(self.rec.render(d)); dr = ImageDraw.Draw(im)
        dr.text((10, 8), 'phase: %s     t = %.1f s' % (phase, d.time), fill=(255, 255, 255))
        if err is not None:
            dr.text((10, 24), 'position error   filter %.2f m   filter left running %.2f m' % err, fill=(255, 255, 255))
        if self.proc is None:
            self.mp4.parent.mkdir(parents=True, exist_ok=True)
            self.proc = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', '960x540', '-r', '30', '-i', '-',
                                          '-c:v', 'libx264', '-preset', 'medium', '-crf', '24', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(self.mp4)], stdin=subprocess.PIPE)
        a = np.asarray(im); self.proc.stdin.write(a.tobytes()); self.n += 1; self.last = a

    def close(self):
        if self.proc is not None:
            self.proc.stdin.close(); self.proc.wait()
            import matplotlib.image
            matplotlib.image.imsave(self.png, self.last)
        return self.n


def run(args):
    import pickle, subprocess, tempfile
    entry = args.entry; seeds = entry[f'{args.split}_seeds']
    workers = int(os.environ.get('FR16_WORKERS', 4))
    tmp = pathlib.Path(tempfile.mkdtemp(prefix='fr16_'))
    todo, procs, res = list(seeds), [], {}
    while todo or procs:                                                 # one process per seed, at most `workers` at a time
        while todo and len(procs) < workers:
            s_ = todo.pop(0); procs.append((s_, subprocess.Popen([sys.executable, str(HERE / 'task_FR16.py'), '--worker', str(s_), str(tmp / f'{s_}.pkl')])))
        time.sleep(2.0)
        for s_, p_ in list(procs):
            if p_.poll() is not None:
                procs.remove((s_, p_)); res[s_] = pickle.loads((tmp / f'{s_}.pkl').read_bytes()) if (tmp / f'{s_}.pkl').exists() else dict(seed=s_, status='worker crashed')
    res = [res[s_] for s_ in seeds]
    ok = [r for r in res if r.get('metrics')]
    k = [r['metrics'] for r in ok]
    n_all = sum(x['n'] for x in k)
    measured = dict(ate_post_m=float(max(x['ate'] for x in k)), yaw_error_post_deg=float(max(x['yaw_end'] for x in k)),
                    nees_pos_mean=float(max(x['nees'] for x in k)), nees_over_bound_frac=float(sum(x['over'] for x in k) / n_all),
                    naive_nees_pos_mean=float(np.mean([x['naive_nees'] for x in k])), naive_nees_min_seed=float(min(x['naive_nees'] for x in k)),
                    naive_seeds_over_20=int(sum(x['naive_nees'] >= 20 for x in k)), n_seeds_scored=len(k),
                    relocalised_all=bool(len(ok) == len(seeds) and all(r['fix']['ok'] for r in ok)),
                    reassess_time_max_s=float(max(x['t_fix'] for x in k)))
    per_seed = [dict(seed=int(r['seed']), status=r.get('status'), cond=r.get('cond'), info=r.get('info'), fell=r.get('fell'), fault=r.get('fault'),
                     attempts=[dict(label=a['label'], true=a['true'], t=round(a['t'], 2)) for a in r.get('rec', {}).get('attempts', [])],
                     fix={x: r['fix'][x] for x in ('err_before_p', 'err_before_yaw_deg', 'tilt_est_deg', 'n_in', 'rms') if x in r.get('fix', {})},
                     metrics=r.get('metrics')) for r in res]
    name = 'FR16_nees' + ('' if args.split == 'heldout' else '_tuning'); outputs = []
    if ok:
        figure(ok[0], args.figures / (name + '.png'), ok[0]['seed']); outputs.append(f'figures/{name}.png')
    if args.video and ok:
        fm = Film(args.media / 'FR16_reassess.mp4', args.media / 'FR16_reassess.png'); episode(ok[0]['seed'], entry, film=fm)
        if fm.close():
            outputs += ['media/FR16_reassess.mp4', 'media/FR16_reassess.png']
    return dict(measured=measured, per_seed=per_seed, outputs=outputs)


if __name__ == '__main__' and sys.argv[1] == '--worker':
    import pickle
    pathlib.Path(sys.argv[3]).write_bytes(pickle.dumps(_worker(int(sys.argv[2]))))
elif __name__ == '__main__':
    seed = int(sys.argv[1])
    entry = json.loads((HERE / 'acceptance.json').read_text())['FR16']
    res, aux = episode(seed, entry)
    print({k: v for k, v in res.items() if k not in ('rows',)})
    print('METRICS', seed_metrics(res))
    if res.get('rows'):
        rows = res['rows']
        for r in rows[::20]:
            e = r['p'] - r['pt']; en = r['pn'] - r['pt']
            print('%6.2f %-8s tilt %5.1f  naive %.3f  est %.3f  yaw_e %.1f' % (r['t'], r['phase'], r['tilt'], np.linalg.norm(en), np.linalg.norm(e), np.degrees(wrap(yaw_of(r['R']) - yaw_of(r['Rt'])))))
