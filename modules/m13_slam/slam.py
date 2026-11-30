"""2-D lidar SLAM from first principles: SE(2) algebra, scan-matching odometry with keyframes, loop closures found by scan
matching, a pose graph solved by Gauss-Newton with robust kernels (IRLS), a log-odds occupancy grid, and the metrics (ATE after
SE(2) alignment, occupied-cell IoU). Scan registration itself is reused from src/go2_nav_sim/scripts/registration.py.
No plotting, no MuJoCo; numpy and scipy.sparse only."""
import math, pathlib, sys
import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla
from scipy import ndimage

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/go2_nav_sim/scripts'))
from registration import LineMap, register, voxel_downsample, wrap  # noqa: E402

MAP_RES, MAP_ORIGIN = 0.05, (-6.5, -5.5)          # arena.yaml
START_A = np.array([-4.5, -3.5])                   # make_arena.py: marker A, the spawn point; map frame = world (/odom_gt) + A


# ---------------------------------------------------------------- SE(2)
def v2t(p):
    """[x, y, th] -> 3x3 homogeneous matrix."""
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.array([[c, -s, p[0]], [s, c, p[1]], [0, 0, 1.0]])


def t2v(T):
    return np.array([T[0, 2], T[1, 2], math.atan2(T[1, 0], T[0, 0])])


def between(pi, pj):
    """Pose of j in the frame of i: t2v(X_i^-1 X_j)."""
    c, s = math.cos(pi[2]), math.sin(pi[2]); dx, dy = pj[0] - pi[0], pj[1] - pi[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(pj[2] - pi[2])])


def compose(pi, z):
    """X_i Z as a vector."""
    c, s = math.cos(pi[2]), math.sin(pi[2])
    return np.array([pi[0] + c * z[0] - s * z[1], pi[1] + s * z[0] + c * z[1], wrap(pi[2] + z[2])])


def edge_error(pi, pj, z):
    """e_ij = t2v(Z^-1 X_i^-1 X_j) written out (README eq. error), and its Jacobians A = de/dx_i, B = de/dx_j."""
    Rz, Ri = v2t([0, 0, z[2]])[:2, :2], v2t([0, 0, pi[2]])[:2, :2]
    dRi = np.array([[-math.sin(pi[2]), -math.cos(pi[2])], [math.cos(pi[2]), -math.sin(pi[2])]])   # dR_i/dth_i
    dt = np.asarray(pj[:2]) - np.asarray(pi[:2])
    e = np.r_[Rz.T @ (Ri.T @ dt - z[:2]), wrap(pj[2] - pi[2] - z[2])]
    A = np.zeros((3, 3)); B = np.zeros((3, 3))
    A[:2, :2] = -Rz.T @ Ri.T; A[:2, 2] = Rz.T @ dRi.T @ dt; A[2, 2] = -1
    B[:2, :2] = Rz.T @ Ri.T; B[2, 2] = 1
    return e, A, B


# ---------------------------------------------------------------- pose graph
class PoseGraph:
    """Nodes x (N x 3); edges (i, j, z, Omega, kind). kind 'odom' edges are always least squares; the robust kernel
    (IRLS weight on the squared Mahalanobis error s = e^T Omega e) applies to the kinds 'loop' and 'local'."""

    def __init__(self):
        self.x = np.zeros((0, 3)); self.edges = []

    def add_node(self, p):
        self.x = np.vstack([self.x, p]); return len(self.x) - 1

    def add_edge(self, i, j, z, info, kind='odom'):
        self.edges.append((i, j, np.asarray(z, float), np.asarray(info, float), kind))

    def _arrays(self):
        I = np.array([e[0] for e in self.edges]); J = np.array([e[1] for e in self.edges])
        Z = np.array([e[2] for e in self.edges]); Om = np.array([e[3] for e in self.edges])
        loop = np.array([e[4] != 'odom' for e in self.edges])      # 'loop' and 'local': matches against older scans, robustified
        return I, J, Z, Om, loop

    @staticmethod
    def _errors(x, I, J, Z):
        """edge_error for all edges at once: e (m, 3), A and B (m, 3, 3). Same equations, vectorised."""
        ci, si, cz, sz = np.cos(x[I, 2]), np.sin(x[I, 2]), np.cos(Z[:, 2]), np.sin(Z[:, 2])
        d = x[J, :2] - x[I, :2]
        RiT_d = np.c_[ci * d[:, 0] + si * d[:, 1], -si * d[:, 0] + ci * d[:, 1]]           # R_i^T (t_j - t_i)
        dRiT_d = np.c_[-si * d[:, 0] + ci * d[:, 1], -ci * d[:, 0] - si * d[:, 1]]         # dR_i^T/dth_i (t_j - t_i)
        RzT = np.stack([np.c_[cz, sz], np.c_[-sz, cz]], 1)                                  # (m, 2, 2)
        RzRiT = np.einsum('mab,mbc->mac', RzT, np.stack([np.c_[ci, si], np.c_[-si, ci]], 1))
        m = len(I); A = np.zeros((m, 3, 3)); B = np.zeros((m, 3, 3))
        e = np.c_[np.einsum('mab,mb->ma', RzT, RiT_d - Z[:, :2]), wrap(x[J, 2] - x[I, 2] - Z[:, 2])]
        A[:, :2, :2] = -RzRiT; A[:, :2, 2] = np.einsum('mab,mb->ma', RzT, dRiT_d); A[:, 2, 2] = -1
        B[:, :2, :2] = RzRiT; B[:, 2, 2] = 1
        return e, A, B

    @staticmethod
    def _rho(s, loop, kernel, k):
        """Per-edge cost rho(s)/2 and IRLS weight rho'(s); odometry edges stay least squares."""
        c, w = 0.5 * s, np.ones_like(s)
        if kernel == 'huber':
            big = loop & (s > k * k); c[big] = k * np.sqrt(s[big]) - 0.5 * k * k; w[big] = k / np.sqrt(s[big])
        elif kernel == 'cauchy':
            c[loop] = 0.5 * k * k * np.log1p(s[loop] / (k * k)); w[loop] = 1.0 / (1.0 + s[loop] / (k * k))
        return c, w

    def cost(self, x=None, kernel='l2', k=1.0):
        """Sum of rho(s)/2 over the edges (0.5 sum s for l2), s = e^T Omega e."""
        I, J, Z, Om, loop = self._arrays(); e, _, _ = self._errors(self.x if x is None else x, I, J, Z)
        return float(self._rho(np.einsum('ma,mab,mb->m', e, Om, e), loop, kernel, k)[0].sum())

    def optimize(self, iters=20, kernel='l2', k=1.0, tol=1e-9, anchor=1e9, graduate=64.0, gate=None, gate_tol=(0.05, math.radians(1.0))):
        """Gauss-Newton with node 0 held by a prior of weight `anchor` (the gauge). The normal equations H dx = -b are
        assembled sparse from 3x3 blocks and solved with a sparse LU; IRLS recomputes the robust weights every iteration.
        A robust kernel starts wide and narrows: iteration t uses width k * max(1, graduate * 2^-t), so the first steps are nearly
        least squares and the last ones the kernel proper (graduated non-convexity, Yang et al. 2020; README, advanced level).
        gate (robust kernels only, closure verification): a loop or local edge whose translation covariance, the 2x2 block of
        Omega^-1, has an eigenvalue ratio above `gate` is switched off (weight 0). Its match is degenerate along one direction (a wall
        seen without a corner), so the Hessian is not a measurement along that direction. The graph is solved without it; a switched-off
        edge is switched back on, with its kernel weight, only if the solution already predicts it to within gate_tol (metres, rad):
        consistent with the verified constraints, then harmless.
        Returns the cost before each step plus the final cost, and the final loop-edge weights."""
        I, J, Z, Om, loop = self._arrays()
        off = loop & (self.degeneracy(Om) > gate) if (gate and kernel != 'l2') else np.zeros(len(I), bool)
        hist, w = self._irls(iters, kernel, k, tol, anchor, graduate, off)
        if off.any():
            e, _, _ = self._errors(self.x, I, J, Z)
            back = off & (np.hypot(e[:, 0], e[:, 1]) < gate_tol[0]) & (np.abs(e[:, 2]) < gate_tol[1])
            if back.any():
                hist, w = self._irls(iters, kernel, k, tol, anchor, 1.0, off & ~back)
        return hist, w[np.array([e_[4] == 'loop' for e_ in self.edges])]

    def _irls(self, iters, kernel, k, tol, anchor, graduate, off):
        n = len(self.x); I, J, Z, Om, loop = self._arrays(); hist = []
        bi = (3 * I[:, None] + np.arange(3)); bj = (3 * J[:, None] + np.arange(3))
        for it in range(iters):
            e, A, B = self._errors(self.x, I, J, Z); kt = k * max(1.0, graduate * 0.5 ** it) if kernel != 'l2' else k
            c, w = self._rho(np.einsum('ma,mab,mb->m', e, Om, e), loop, kernel, kt); w[off] = 0.0; c[off] = 0.0; hist.append(float(c.sum()))
            Ow = w[:, None, None] * Om
            b = np.zeros(3 * n)
            np.add.at(b, bi, np.einsum('mba,mbc,mc->ma', A, Ow, e)); np.add.at(b, bj, np.einsum('mba,mbc,mc->ma', B, Ow, e))
            rows, cols, vals = [np.arange(3)], [np.arange(3)], [np.full(3, anchor)]
            for (ra, Ja) in ((bi, A), (bj, B)):
                for (rc, Jc) in ((bi, A), (bj, B)):
                    rows.append(np.repeat(ra, 3, 1).ravel()); cols.append(np.tile(rc, 3).ravel())
                    vals.append(np.einsum('mba,mbc,mcd->mad', Ja, Ow, Jc).ravel())
            H = sp.csc_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(3 * n, 3 * n))
            dx = spla.spsolve(H, -b).reshape(n, 3)
            self.x = self.x + dx; self.x[:, 2] = wrap(self.x[:, 2])
            if np.abs(dx).max() < tol and kt == k:
                break
        e, _, _ = self._errors(self.x, I, J, Z)
        c, w = self._rho(np.einsum('ma,mab,mb->m', e, Om, e), loop, kernel, k); w[off] = 0.0; c[off] = 0.0; hist.append(float(c.sum()))
        return hist, w

    @staticmethod
    def degeneracy(Om):
        """Per edge: ratio of the largest to the smallest eigenvalue of the translation covariance (Omega^-1)[:2, :2]. About 1 to 60
        for a match that sees a corner, thousands for a match that sees one wall. A ratio, not a length, so it does not depend on the
        information scale of the sensor."""
        ev = np.linalg.eigvalsh(np.linalg.inv(Om)[:, :2, :2])
        return ev[:, 1] / np.maximum(ev[:, 0], 1e-30)

    def hessian(self):
        """Dense H at the current estimate (l2, no anchor): for the sparsity figure."""
        n = len(self.x); I, J, Z, Om, _ = self._arrays(); _, A, B = self._errors(self.x, I, J, Z); H = np.zeros((3 * n, 3 * n))
        for m_, (i, j) in enumerate(zip(I, J)):
            for a, Ja in ((i, A[m_]), (j, B[m_])):
                for c_, Jc in ((i, A[m_]), (j, B[m_])):
                    H[3 * a:3 * a + 3, 3 * c_:3 * c_ + 3] += Ja.T @ Om[m_] @ Jc
        return H


# ---------------------------------------------------------------- scans
def scan_points(ranges, meta, rmax=None, stride=1):
    """LaserScan ranges -> Nx2 points in the scan frame (base_footprint for the bags). meta = [angle_min, inc, rmin, rmax]."""
    a0, da, rmin, rmx = meta; rmax = rmx if rmax is None else min(rmax, rmx)
    a = a0 + da * np.arange(len(ranges)); ok = np.isfinite(ranges) & (ranges > rmin) & (ranges < rmax)
    ok[np.arange(len(ok)) % stride != 0] = False
    return np.c_[ranges[ok] * np.cos(a[ok]), ranges[ok] * np.sin(a[ok])]


def transform(p, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return p @ np.array([[c, s], [-s, c]]) + pose[:2]


def match_information(src, lmap, x, sigma=0.12, gate=0.25, sigma_r=None):
    """Information matrix (3x3) of a converged scan match x (pose of src in lmap's frame): the Gauss-Newton Hessian of the
    point-to-line cost, J^T W J / sigma_r^2, with the same residuals, Jacobians and Geman-McClure weights as register() at its
    final gate. sigma_r defaults to the match's own weighted residual rms. Like every Hessian covariance, it ignores
    association errors, so it is optimistic (README, intermediate level, NEES check)."""
    c, s_ = math.cos(x[2]), math.sin(x[2]); q = src @ np.array([[c, s_], [-s_, c]]) + x[:2]
    d, j = lmap.tree.query(q, distance_upper_bound=gate); ok = np.isfinite(d)
    n = lmap.nrm[j[ok]]; res = np.einsum('ij,ij->i', n, q[ok] - lmap.pts[j[ok]])
    w = lmap.wgt[j[ok]] * (sigma ** 2 / (sigma ** 2 + res ** 2)) ** 2
    perp = np.stack([-(q[ok][:, 1] - x[1]), q[ok][:, 0] - x[0]], 1)
    J = np.column_stack([n[:, 0], n[:, 1], np.einsum('ij,ij->i', n, perp)])
    s2 = float(np.sum(w * res ** 2) / np.sum(w)) if sigma_r is None else sigma_r ** 2
    return J.T @ (J * w[:, None]) / max(s2, 1e-8)


# ---------------------------------------------------------------- front end
class Slam:
    """Keyframe front end. Every scan is registered against the last keyframe's scan (scan-to-keyframe odometry), seeded by
    either an odometry increment (`prior_inc`) or a constant-velocity prediction. A keyframe is made after `kf_dist` m or
    `kf_ang` rad; each keyframe gets an odometry edge to the previous one and loop-closure edges from `detect_loops`.
    Several sessions can share one graph (new_session): a session's first keyframe has no odometry edge and is tied to the
    graph only by the closures found for it, so the caller must check that it got at least one."""

    def __init__(self, voxel=0.1, kf_dist=0.25, kf_ang=math.radians(10), sigma=0.12, odo_sigma=(0.02, 0.02, math.radians(0.5)),
                 loop_sigma=(0.03, 0.03, math.radians(1.0)), loop_radius=2.5, loop_min_sep=40, loop_min_frac=0.6,
                 loop_max_rms=0.05, match_odometry=True, start=(0.0, 0.0, 0.0), info='hessian', submap=1, trans_prior=0.0, info_scale=1.0, local_lags=(2, 3, 4),
                 deg_cond=None, search_win=2.0, search_step=0.5):
        self.voxel, self.kf_dist, self.kf_ang, self.sigma = voxel, kf_dist, kf_ang, sigma
        self.odo_info = np.diag(1.0 / np.square(odo_sigma)); self.loop_info = np.diag(1.0 / np.square(loop_sigma))
        self.loop_radius, self.loop_min_sep, self.loop_min_frac, self.loop_max_rms = loop_radius, loop_min_sep, loop_min_frac, loop_max_rms
        self.match_odometry = match_odometry; self.submap, self.trans_prior = submap, trans_prior
        self.sub_maps = []                             # front-end reference per keyframe: its own and the previous submap-1 keyframes' points, in its frame
        self.deg_cond, self.search_win, self.search_step = deg_cond, search_win, search_step
        self.local_lags = tuple(local_lags); self.info_scale = info_scale; self.info = info                               # 'hessian': match_information per edge; 'fixed': the sigmas above
        self.g = PoseGraph(); self.kf_pts, self.kf_maps, self.kf_stamp, self.sess = [], [], [], []
        self.raw = []                                  # every scan's front-end pose (odometry frame of its session)
        self.loops_tried = 0; self.session = -1
        self.new_session(start)

    def new_session(self, start):
        """Restart the front end; the session's first keyframe is placed at `start` (map frame): the known start pose for the
        first session (the gauge), a guess to be corrected by closures for the others."""
        self.session += 1; self.start = np.asarray(start, float)
        self.pose = None; self.prev = None; self.kf_pose = None

    def add_scan(self, pts, stamp, prior_inc=None):
        """pts: Nx2 scan points (robot frame). prior_inc: odometry increment since the previous scan, robot frame, or None.
        Returns True when a keyframe was made."""
        pts = voxel_downsample(pts, self.voxel)
        if self.pose is None:
            self.pose = np.zeros(3); self.prev = np.zeros(3); self._keyframe(pts, stamp, None); self.raw.append(self.pose.copy())
            return True
        inc = between(self.prev, self.pose) if prior_inc is None else np.asarray(prior_inc)  # constant velocity or odometry
        guess = compose(self.pose, inc); self.prev = self.pose.copy()
        if self.match_odometry:
            rel_guess = between(self.kf_pose, guess)
            x, _, _, ok, _ = register(pts, self.sub_maps[-1], rel_guess, self.sigma, self.trans_prior, fix_yaw=False)
            self.pose = compose(self.kf_pose, x) if ok else guess
        else:
            self.pose = guess; ok = False
        self.matched = ok
        self.raw.append(self.pose.copy())
        d = between(self.kf_pose, self.pose)
        if math.hypot(d[0], d[1]) > self.kf_dist or abs(d[2]) > self.kf_ang:
            self._keyframe(pts, stamp, d); return True
        return False

    def _keyframe(self, pts, stamp, z):
        i = self.g.add_node(self.start.copy() if z is None else compose(self.g.x[-1], z))
        self.kf_pts.append(pts); self.kf_maps.append(LineMap(pts)); self.kf_stamp.append(stamp); self.kf_pose = self.pose.copy()
        self.sess.append(self.session)
        k = i
        while k > 0 and i - k + 1 < self.submap and self.sess[k - 1] == self.session:
            k -= 1
        ref = np.vstack([transform(self.kf_pts[m], between(self.g.x[i], self.g.x[m])) for m in range(k, i + 1)]) if i > k else pts
        self.sub_maps.append(LineMap(voxel_downsample(ref, self.voxel)) if i > k else self.kf_maps[-1])
        if z is not None:
            info = match_information(pts, self.sub_maps[-2], z, self.sigma) / self.info_scale if (self.info == 'hessian' and self.matched) else self.odo_info
            self.g.add_edge(i - 1, i, z, info, 'odom')

    def detect_loops(self, i, max_candidates=3):
        """Register keyframe i against the max_candidates nearest keyframes (current estimates, within loop_radius) that are
        either from an earlier session or at least loop_min_sep keyframes older; the initial guess is their relative pose in the
        current estimate. Accept a match when at least loop_min_frac of the scan points are associated in the final iteration
        and the point-to-line rms is below loop_max_rms. Returns accepted (j, z, info), z = pose of i in the frame of j."""
        x = self.g.x; acc = []; sess = np.array(self.sess)
        ok = (np.arange(len(x)) <= i - self.loop_min_sep) | (sess != sess[i]); ok[i:] = False
        cand = np.flatnonzero(ok)
        if not len(cand):
            return acc
        d = np.hypot(*(x[cand, :2] - x[i, :2]).T)
        for j in cand[np.argsort(d)[:max_candidates]]:
            if math.hypot(*(x[j, :2] - x[i, :2])) > self.loop_radius:
                break
            self.loops_tried += 1
            g0 = between(x[j], x[i]); hit = self._match(i, j, g0)
            if self.deg_cond and self.info == 'hessian' and (hit is None or PoseGraph.degeneracy(hit[1][None])[0] > self.deg_cond):
                found = self._search(i, j, g0)           # the local match is missing or degenerate: look for a verified one nearby
                hit = found if found is not None else hit
            if hit is not None:
                acc.append((int(j), *hit))
        return acc

    def _match(self, i, j, guess):
        """Register keyframe i against j from `guess`; (z, information) when it passes the acceptance test, else None."""
        z, n, rms, good, _ = register(self.kf_pts[i], self.kf_maps[j], guess, self.sigma, 0.0, fix_yaw=False)
        if good and n >= self.loop_min_frac * len(self.kf_pts[i]) and rms < self.loop_max_rms:
            info = match_information(self.kf_pts[i], self.kf_maps[j], z, self.sigma) / self.info_scale if self.info == 'hessian' else self.loop_info
            return z, info
        return None

    def _search(self, i, j, g0):
        """Multi-start verification of a closure: register from a grid of translations around the guess (search_win, search_step,
        yaw as guessed). Accept only when exactly one non-degenerate solution exists (solutions closer than 5 cm are one): a scan that
        sees one wall converges wherever it starts, so it never has a unique answer, and a corner gives the same answer from every
        start. Returns (z, information) or None."""
        g = np.arange(-self.search_win, self.search_win + 1e-9, self.search_step); sols = []
        for a in g:
            for b in g:
                hit = self._match(i, j, g0 + [a, b, 0.0])
                if hit is not None and PoseGraph.degeneracy(hit[1][None])[0] <= self.deg_cond \
                        and not any(np.hypot(*(hit[0][:2] - s_[0][:2])) < 0.05 for s_ in sols):
                    sols.append(hit)
        return sols[0] if len(sols) == 1 else None

    def local_edges(self, i):
        """Extra constraints between keyframe i and the keyframes i - lag (lag in local_lags) of the same session, which
        detect_loops skips as too recent: the scan is registered against each, from the current estimates, with the same acceptance
        test. They use the scan data the odometry edge already used, so their errors are not independent of it."""
        out = []
        for lag in self.local_lags:
            j = i - lag
            if j < 0 or self.sess[j] != self.sess[i]:
                continue
            z, n, rms, good, _ = register(self.kf_pts[i], self.kf_maps[j], between(self.g.x[j], self.g.x[i]), self.sigma, 0.0, fix_yaw=False)
            if good and n >= self.loop_min_frac * len(self.kf_pts[i]) and rms < self.loop_max_rms:
                info = match_information(self.kf_pts[i], self.kf_maps[j], z, self.sigma) / self.info_scale if self.info == 'hessian' else self.loop_info
                if self.deg_cond and self.info == 'hessian' and PoseGraph.degeneracy(info[None])[0] > self.deg_cond:
                    continue                                 # a degenerate local match would add an unverified, unrepeatable constraint
                out.append((j, z, info))
        return out


def run(scans, stamps, inc=None, loops=True, kernel='l2', k=1.0, opt_iters=10, sl=None, **kw):
    """The whole pipeline on one sequence. scans: list of Nx2 point arrays (robot frame); inc: odometry increments between
    consecutive scans (robot frame) or None for constant velocity; kw go to Slam. After each keyframe, detect_loops; every
    accepted closure becomes a 'loop' edge (j -> i) and the graph is re-optimised (Gauss-Newton, `kernel`) so the next candidate
    search uses corrected poses. Pass an existing Slam (after sl.new_session(guess)) as `sl` to add a session to its graph; the
    session's first keyframe must then find a closure, else RuntimeError. Returns the Slam; sl.kf_idx[s] are the scan indices
    of session s's keyframes."""
    if sl is None:
        sl = Slam(**kw); sl.kf_idx = []; sl.loop_events = []; sl.history = []
    sl.kf_idx.append([]); first = True
    for t, pts in enumerate(scans):
        if sl.add_scan(pts, stamps[t], None if (inc is None or t == 0) else inc[t - 1]):
            sl.kf_idx[-1].append(t); i = len(sl.g.x) - 1
            acc = sl.detect_loops(i) if loops else []
            if first and sl.session > 0 and not acc:
                raise RuntimeError(f'session {sl.session}: first keyframe found no closure, the graph would be disconnected')
            first = False
            for j, z, info in acc:
                sl.g.add_edge(j, i, z, info, 'loop')
            loc = sl.local_edges(i) if loops else []
            for j, z, info in loc:
                sl.g.add_edge(j, i, z, info, 'local')
            if acc:
                sl.loop_events.append((sl.session, t, i, [a[0] for a in acc]))
            if acc or loc:
                sl.g.optimize(iters=opt_iters, kernel=kernel, k=k, gate=sl.deg_cond)
            sl.history.append((sl.session, t, sl.g.x.copy()))       # estimate after this keyframe (for the video)
    return sl


# ---------------------------------------------------------------- occupancy grid
def _scan_updates(scans, poses, shape, res, origin, push):
    """Per scan: (free, hit) on the grid. free[r, c] = number of rays through the cell (each cell once per ray, sampled at res/3,
    stopping one cell short of the surface), hit[r, c] = True where a return ends. The hit is moved `push` (default res/2)
    further along its ray before it is binned: a return lies on the obstacle's surface, which is a cell boundary in a map whose
    walls are aligned with the grid, so without the push half the hits fall in the last free cell (README, tips). Rays at rmax
    (no return) are not passed in: only real returns update the grid."""
    H, W = shape; push = 0.5 * res if push is None else push
    for pts, p in zip(scans, poses):
        rr = np.linalg.norm(pts, axis=1, keepdims=True)
        q = transform(pts * (1 + push / rr), p); o = np.asarray(p[:2])
        r = np.linalg.norm(q - o, axis=1); n = int(np.ceil(r.max() / (res / 3))) + 1
        t = np.linspace(0, 1, n)[None, :, None] * (q - o)[:, None, :] + o            # (rays, samples, 2)
        keep = (np.linspace(0, 1, n)[None, :] * r[:, None]) < (r[:, None] - res - push)  # stop one cell short of the surface
        ij = np.floor((t - origin) / res).astype(int)
        inb = keep & (ij[..., 0] >= 0) & (ij[..., 0] < W) & (ij[..., 1] >= 0) & (ij[..., 1] < H)
        ray = np.broadcast_to(np.arange(len(q))[:, None], keep.shape)
        flat = np.unique(ray[inb].astype(np.int64) * H * W + ij[..., 1][inb] * W + ij[..., 0][inb]) % (H * W)
        free = np.bincount(flat, minlength=H * W).reshape(H, W)
        e = np.floor((q - origin) / res).astype(int); ok = (e[:, 0] >= 0) & (e[:, 0] < W) & (e[:, 1] >= 0) & (e[:, 1] < H)
        hit = np.bincount(e[ok, 1] * W + e[ok, 0], minlength=H * W).reshape(H, W) > 0
        yield free, hit


def occupancy_grid(scans, poses, shape, res=MAP_RES, origin=MAP_ORIGIN, l_occ=0.85, l_free=-0.4, clamp=5.0, push=None):
    """Log-odds grid (rows = y up from origin, cols = x). scans: list of Nx2 points in their robot frame, rays from the robot
    origin; poses: map-frame poses. Cells along a ray get l_free per ray, a cell with a return l_occ once per scan. Threshold it
    with classify(). Kept as the baseline of the hit/miss grid below (README, failure analysis)."""
    L = np.zeros(shape)
    for free, hit in _scan_updates(scans, poses, shape, res, origin, push):
        L += l_free * free + l_occ * hit
        np.clip(L, -clamp, clamp, out=L)
    return L


def hit_miss_grid(scans, poses, shape, res=MAP_RES, origin=MAP_ORIGIN, push=None):
    """Per cell, the number of scans in which a return ended in it (hits) and in which at least one ray crossed it (misses). The
    same rays and the same push as occupancy_grid, but counts instead of a clipped sum: a cell's evidence is the fraction of the
    scans that saw it that ended in it, so a pose error of a centimetre, which moves a few percent of the hits of a wall into
    the next cell, cannot outvote the scans that pass through that cell."""
    Hc, Fc = np.zeros(shape), np.zeros(shape)
    for free, hit in _scan_updates(scans, poses, shape, res, origin, push):
        Hc += hit; Fc += free > 0
    return Hc, Fc


def classify_counts(Hc, Fc, occ_thr=0.75, prior=2.0):
    """-1 unknown, 0 free, 1 occupied. Occupied when the posterior mean of the hit fraction, (hits + prior) / (hits + misses + 2 prior)
    (a Beta(prior, prior) prior), reaches occ_thr; observed cells below it are free."""
    c = np.full(Hc.shape, -1, int); c[Hc + Fc > 0] = 0
    c[(Hc + prior) / (Hc + Fc + 2 * prior) >= occ_thr] = 1
    return c


def classify(L, occ_thr=0.62, free_thr=-1.1):
    """-1 unknown, 0 free, 1 occupied. Thresholds are the log-odds of p = 0.65 and p = 0.25 (arena.yaml)."""
    c = np.full(L.shape, -1, int); c[L > occ_thr] = 1; c[L < free_thr] = 0
    return c


def load_pgm(path):
    """Trinary PGM (P5) -> bool occupied grid with row 0 = lowest y (flipped from the file's top-row-first order)."""
    raw = pathlib.Path(path).read_bytes(); parts = raw.split(maxsplit=4)
    assert parts[0] == b'P5'; w, h = int(parts[1]), int(parts[2])
    img = np.frombuffer(parts[4][-w * h:], np.uint8).reshape(h, w)
    return (img < 128)[::-1]


def visible_truth(occ, start_xy, res=MAP_RES, origin=MAP_ORIGIN):
    """Occupied cells a horizontal lidar inside the arena can see: those 4-adjacent to the free region connected to start."""
    lab, _ = ndimage.label(~occ)
    c = np.floor((np.asarray(start_xy) - origin) / res).astype(int)
    inside = lab == lab[c[1], c[0]]
    return occ & ndimage.binary_dilation(inside, structure=ndimage.generate_binary_structure(2, 1))


def map_scores(cls, occ, vis):
    """Occupied IoU against the visible truth, and the same with a one-cell tolerance: precision = predicted occupied cells
    within one cell (8-neighbourhood) of any true occupied cell, recall = visible true cells within one cell of a predicted one."""
    pred = cls == 1; k = ndimage.generate_binary_structure(2, 2)
    iou = (pred & vis).sum() / max((pred | vis).sum(), 1)
    prec = (pred & ndimage.binary_dilation(occ, k)).sum() / max(pred.sum(), 1)
    rec = (vis & ndimage.binary_dilation(pred, k)).sum() / max(vis.sum(), 1)
    return dict(iou=float(iou), prec_tol1=float(prec), rec_tol1=float(rec), n_pred=int(pred.sum()), n_vis=int(vis.sum()))


# ---------------------------------------------------------------- metrics
def align_se2(P, Q):
    """Rotation R and translation t minimising sum |R p + t - q|^2 (Umeyama without scale, 2-D closed form)."""
    mp, mq = P.mean(0), Q.mean(0); A, B = P - mp, Q - mq
    th = math.atan2(np.sum(A[:, 0] * B[:, 1] - A[:, 1] * B[:, 0]), np.sum(A[:, 0] * B[:, 0] + A[:, 1] * B[:, 1]))
    R = v2t([0, 0, th])[:2, :2]
    return R, mq - R @ mp


def ate(est, gt, align=True):
    """RMS position error; with align=True after the best SE(2) alignment of est onto gt (Sturm et al. 2012)."""
    est, gt = np.asarray(est)[:, :2], np.asarray(gt)[:, :2]
    if align:
        R, t = align_se2(est, gt); est = est @ R.T + t
    return float(np.sqrt(np.mean(np.sum((est - gt) ** 2, 1))))


def interp_pose(t, traj):
    """Ground-truth (t, x, y, yaw) rows interpolated at times t (yaw unwrapped first)."""
    return np.c_[np.interp(t, traj[:, 0], traj[:, 1]), np.interp(t, traj[:, 0], traj[:, 2]),
                 wrap(np.interp(t, traj[:, 0], np.unwrap(traj[:, 3])))]
