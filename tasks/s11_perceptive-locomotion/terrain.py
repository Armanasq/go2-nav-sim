"""Stage 11 terrain perception and decisions, plain numpy (no ROS, no simulator), tested by tests/test_terrain.py.

Frames. Every function works in a gravity-aligned frame F whose origin is on the floor under the robot: base_footprint in
this stack (trunk_tf.py puts it on the floor under base_link with roll and pitch removed), x forward, y left, z up. A world
point follows from the planar pose (x, y, yaw) of base_footprint.

detect_step()      floor = the plane the feet stand on, step = the dominant other height level, riser = the points between
                   them; the edge is a line fitted to the riser (or to the near boundary of the top when no riser is seen).
classify()         traversable when the step, plus two standard deviations of its estimate, is below a measured limit.
foothold_region()  the top surface shrunk by an edge margin, on a 2.5D grid scored by module 14's foothold_cost().
approach_pose()    the base pose that puts the front feet a chosen distance before the edge, facing it.
height_grid()      2.5D grid (max and mean height per cell) from points in the world frame.
step_cost()        per-cell cost from the local step height and slope for A*, inf above the limit.
"""
import math
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(ROOT / 'tasks/s06_sensors-and-perception'), str(ROOT / 'modules/m14_planning')]
import perception as pc  # noqa: E402  (stage 6: backproject, fit_plane, ransac_plane, cluster)
try:
    import planning as pl    # noqa: E402  (module 14: astar, foothold_cost, plane_fit, cell_of, centre_of)
except ModuleNotFoundError as e:   # planning.py imports module 08 (MuJoCo) for its crawl planner; the ROS Python has no MuJoCo
    if e.name != 'mujoco':
        raise
    import types
    sys.modules['balance'] = types.SimpleNamespace(solve_grf=None)   # none of the functions used here call solve_grf
    sys.modules.pop('dynamics', None)
    import planning as pl    # noqa: E402

FOOT_X = 0.203     # m, front foot centre ahead of base_link standing under CHAMP (link states at A; the hip is at 0.1934)
FOOT_R = 0.022     # m, foot sphere radius (go2_description)


def quat_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def depth_to_F(D, K, q, t, zmax=4.0):
    """Depth image (optical frame, metres) -> points in F, with the camera pose (q, t) of the optical frame in F."""
    fx, fy, cx, cy = K
    return pc.backproject(D, fx, fy, cx, cy, zmax=zmax) @ quat_R(q).T + np.asarray(t, float)


def drop_mixed(D, rel=0.05):
    """Depth image with its mixed pixels set to nan: a pixel whose depth differs from one of its four neighbours by more than
    `rel` times its own depth. Gazebo's depth image interpolates across an occlusion edge: the edge holds one pixel at the
    mean of the near and the far depth, a point in mid-air on the ray through the edge, in the shadow behind it (11.10). A
    level floor seen from H = 0.245 m changes by d / (H f) per row, f = 320 / tan(0.6) = 468 px: 2.2 % at 2.5 m, and 5 % only
    beyond 5.5 m, so 5 % keeps it (README 11.10, Failure analysis 5)."""
    Dp = np.pad(D, 1, constant_values=np.nan)
    with np.errstate(invalid='ignore'):
        jump = np.zeros(D.shape, bool)
        for di, dj in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            jump |= np.abs(Dp[1 + di:1 + di + D.shape[0], 1 + dj:1 + dj + D.shape[1]] - D) > rel * D
    return np.where(jump, np.nan, D)


def to_world(P, pose):
    """Points in F -> world, pose = (x, y, yaw) of F."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack([x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1], P[:, 2]])


def detect_step(P, roi=((0.25, 3.0), (-1.2, 1.2)), z_floor=0.0, stand_tol=0.008, thresh=0.012, h_range=(0.015, 0.5), min_top=200,
                min_face=20, bin_w=0.005, down=False, cluster_r=0.15, line_tol=0.015, max_yaw=math.radians(50)):
    """Find one step in points P (n, 3) of F.
    1. Floor: plane fitted to the points within stand_tol of z_floor, the height of the floor in F measured on flat ground
       (calibrate_floor; 15 mm in this stack, not 0). The largest plane in view is often the step top, not the floor (the first
       version fitted the top as the floor at 0.08 m and found no step); the plane the robot stands on is known.
    2. Height of every point above that plane, h = n . p + d. Top = the most populated height bin in h_range, refined by a
       plane fit and kept to its largest connected patch (stage 6 platform_from_points, same steps).
    3. Riser = points with 0.2 H < h < 0.8 H that are not top. A line through them (principal axis in x, y) is the edge.
       If fewer than min_face riser points: the near boundary of the top, the closest top point in each 5 cm strip along y.
    cluster_r: neighbour radius of the top patch; 0.15 m for depth, larger for the lidar, whose rings on the top of a step
    1.6 m away are 0.6 m apart (a 0.15 m radius splits them and the riser is then searched behind the wrong ring).
    line_tol, max_yaw: the edge points go through a RANSAC line fit first (ransac_line): inliers within line_tol of a line whose
    normal is within max_yaw of the robot's x axis. With the robot to one side of a box, its side face is in view too, and a
    plain fit through both faces gave a normal 40 deg off (11.04, first run).
    down=True looks for a drop instead (the robot stands on the top): the other level is below, its riser faces away and is
    never seen, so the edge is the far boundary of the support plane, the farthest support point per 5 cm strip in y.
    Returns dict: detected, height (negative for a drop), sigma_h (std of top heights / sqrt(n), m), floor (n, d), top_mask, face_mask, normal (unit
    x-y vector from the robot into the step), offset (signed distance of the edge line from the origin of F along normal),
    yaw (of normal), edge_src ('riser' or 'top'), n_top, n_face, rms_line (m)."""
    (x0, x1), (y0, y1) = roi
    keep = (P[:, 0] > x0) & (P[:, 0] < x1) & (P[:, 1] > y0) & (P[:, 1] < y1)
    P = P[keep]
    out = dict(detected=False, height=float('nan'), sigma_h=float('nan'), n_top=0, n_face=0, edge_src=None, n_points=len(P))
    stand = np.abs(P[:, 2] - z_floor) < stand_tol
    if stand.sum() < 50:
        return out
    nf, df, fl = pc.ransac_plane(P[stand], thresh / 2, axis=np.array([0.0, 0.0, 1.0]))
    if nf is None:
        return out
    if nf[2] < 0:
        nf, df = -nf, -df
    h = P @ nf + df
    sgn = -1.0 if down else 1.0
    h = sgn * h                                          # a drop is found as a step in the flipped heights
    cand = (h > h_range[0]) & (h < h_range[1])
    out.update(floor=(nf, df))
    if cand.sum() < min_top:
        return out
    counts, edges = np.histogram(h[cand], bins=np.arange(h_range[0], h_range[1] + bin_w, bin_w))
    k = int(np.argmax(counts))
    top = cand & (np.abs(h - (edges[k] + edges[k + 1]) / 2) < thresh)
    nt, dt = pc.fit_plane(P[top])
    if nt[2] < 0:
        nt, dt = -nt, -dt
    top = cand & (np.abs(P @ nt + dt) < thresh)
    lab = pc.cluster(P[top, :2], cluster_r, min(min_top, 30))
    if lab.max() < 0:
        return out
    idx = np.flatnonzero(top)
    top = np.zeros(len(P), bool)
    top[idx[lab == np.argmax(np.bincount(lab[lab >= 0]))]] = True
    if top.sum() < min_top:
        return out
    H = float(np.median(h[top]))
    face = (h > 0.2 * H) & (h < 0.8 * H) & ~top
    tx, ty = P[top, 0], P[top, 1]
    if down:
        face[:] = False
        sup = (np.abs(h) < thresh) & (P[:, 1] > ty.min()) & (P[:, 1] < ty.max()) & (P[:, 0] < tx.max())
        E, pick, src = P[sup], np.argmax, 'support'
    else:                                                # riser points near the top patch only (no other objects)
        face &= (P[:, 1] > ty.min() - 0.05) & (P[:, 1] < ty.max() + 0.05) & (P[:, 0] > tx.min() - 0.15) & (P[:, 0] < tx.max())
        E, pick, src = P[top], np.argmin, 'top'
    if face.sum() >= min_face:
        xy, src = P[face, :2], 'riser'
    else:                                                # near boundary of the top (far boundary of the support for a drop)
        strips = np.floor(E[:, 1] / 0.05).astype(int)
        xy = np.array([E[strips == k][pick(E[strips == k, 0])][:2] for k in np.unique(strips)])
    xy = xy[ransac_line(xy, line_tol, max_yaw)]           # the face towards the robot only, not a side face of the box
    m = xy.mean(0)
    _, s, vt = np.linalg.svd(xy - m, full_matrices=False)
    nrm = vt[1] if vt[1] @ m > 0 else -vt[1]             # normal pointing from the robot into the step
    out.update(detected=True, height=sgn * H, sigma_h=float(np.std(h[top]) / math.sqrt(top.sum())), top_mask=top, face_mask=face,
               normal=nrm, offset=float(m @ nrm), yaw=math.atan2(nrm[1], nrm[0]), edge_src=src, n_top=int(top.sum()),
               n_face=int(face.sum()), rms_line=float(s[1] / math.sqrt(len(xy))), points=P)
    return out


def ransac_line(xy, tol, max_yaw, iters=200, seed=0):
    """Inlier mask of the best 2D line through points xy whose normal is within max_yaw of +-x (a face that looks at the
    robot); all points when there are fewer than 3."""
    if len(xy) < 3:
        return np.ones(len(xy), bool)
    rng = np.random.default_rng(seed)
    best, best_n = np.ones(len(xy), bool), -1
    for _ in range(iters):
        a, b = xy[rng.choice(len(xy), 2, replace=False)]
        d = b - a
        if np.hypot(*d) < 1e-6:
            continue
        nrm = np.array([-d[1], d[0]]) / np.hypot(*d)
        if abs(nrm[0]) < math.cos(max_yaw):
            continue
        inl = np.abs((xy - a) @ nrm) < tol
        if inl.sum() > best_n:
            best, best_n = inl, int(inl.sum())
    return best


def calibrate_floor(P, x=(0.9, 2.5), half_w=0.5, tol=0.05):
    """Height of the floor in F from points of flat ground ahead: the median z of the points in the box, within tol of 0."""
    m = (P[:, 0] > x[0]) & (P[:, 0] < x[1]) & (np.abs(P[:, 1]) < half_w) & (np.abs(P[:, 2]) < tol)
    return float(np.median(P[m, 2])), int(m.sum())


def true_edge(step, pose):
    """True edge of a spawned box step (cx, cy, sx, sy, h, psi) seen from pose (x, y, yaw): (offset along normal, yaw of
    normal in F). The near face is the -x face of the box."""
    cx, cy, sx, _, _, psi = step
    x, y, yaw = pose
    nd = np.array([math.cos(psi), math.sin(psi)])
    return float((np.array([cx, cy]) - [x, y]) @ nd - sx / 2), wrap(psi - yaw)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def classify(h, sigma_h, limit, k=2.0):
    """'traversable' if h + k sigma_h <= limit, 'not traversable' otherwise; 'unknown' when there is no limit."""
    if limit is None or not np.isfinite(limit):
        return 'unknown'
    return 'traversable' if h + k * sigma_h <= limit else 'not traversable'


def clopper_pearson(k, n, conf=0.95):
    """Exact two-sided interval for a success probability after k successes in n trials: the lower bound is the p at which
    P(X >= k) = (1 - conf) / 2, the upper bound the p at which P(X <= k) = (1 - conf) / 2, X ~ Binomial(n, p). Both tails are
    monotonic in p, so bisection finds them (stdlib only)."""
    a = (1 - conf) / 2
    pmf = lambda p, j: math.comb(n, j) * p ** j * (1 - p) ** (n - j)  # noqa: E731

    def bisect(f):                                       # the root of f, which increases with p
        lo, hi = 0.0, 1.0
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if f(mid) < 0 else (lo, mid)
        return (lo + hi) / 2
    lower = 0.0 if k == 0 else bisect(lambda p: sum(pmf(p, j) for j in range(k, n + 1)) - a)
    upper = 1.0 if k == n else bisect(lambda p: a - sum(pmf(p, j) for j in range(k + 1)))
    return lower, upper


def rate_limit(rows, min_success=9):
    """Highest height h whose row and every lower row have at least min_success successes; None if the lowest fails.
    rows: [(h, n_success), ...] in increasing h."""
    lim = None
    for h, k in rows:
        if k < min_success:
            break
        lim = h
    return lim


def approach_pose(offset, yaw, d_stop):
    """Pose (x, y, yaw) in F of the base that faces the edge with the front foot centres d_stop before it: the base sits
    FOOT_X + d_stop before the edge line, on the perpendicular from the origin of F."""
    n = np.array([math.cos(yaw), math.sin(yaw)])
    p = (offset - FOOT_X - d_stop) * n
    return float(p[0]), float(p[1]), float(yaw)


def height_grid(Pw, res, xr, yr, stat='max'):
    """2.5D grid of world points: per cell the max (or mean) height, nan where no point fell. Shape (nx, ny), x index first,
    cell (i, j) centred at (xr[0] + (i + 0.5) res, yr[0] + (j + 0.5) res); origin = (xr[0], yr[0]) as module 14 expects."""
    nx, ny = int(round((xr[1] - xr[0]) / res)), int(round((yr[1] - yr[0]) / res))
    i = np.floor((Pw[:, 0] - xr[0]) / res).astype(int)
    j = np.floor((Pw[:, 1] - yr[0]) / res).astype(int)
    ok = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
    i, j, z = i[ok], j[ok], Pw[ok, 2]
    flat = i * ny + j
    if stat == 'max':
        H = np.full(nx * ny, -np.inf)
        np.maximum.at(H, flat, z)
        H[~np.isfinite(H)] = np.nan
    else:
        s = np.bincount(flat, z, nx * ny)
        c = np.bincount(flat, None, nx * ny)
        H = np.where(c > 0, s / np.maximum(c, 1), np.nan)
    return H.reshape(nx, ny)


FOOTHOLD = dict(slope=math.radians(20.0), rough=0.02, edge_thr=0.02, r_min=0.03, d_safe=0.08, w=(1.0, 1.0, 1.0))   # 11.03 basis


def foothold_region(H, res, origin, prm=FOOTHOLD):
    """Valid foothold cells on a 2.5D grid: module 14 foothold_cost (slope, roughness of a local plane fit and the distance
    to the nearest height jump), finite = valid. The parameters are passed explicitly (module 14's own defaults have changed
    while this stage was written). Returns (cost, valid mask, features)."""
    c, f = pl.foothold_cost(H, res, prm)
    return c, np.isfinite(c), f


def local_step(H, r=1):
    """Largest height difference between each cell and its neighbours within r cells (unknown neighbours ignored)."""
    nx, ny = H.shape
    Hp = np.pad(H, r, constant_values=np.nan)
    S = np.zeros(H.shape)
    for di in range(-r, r + 1):
        for dj in range(-r, r + 1):
            if di or dj:
                d = np.abs(Hp[r + di:r + di + nx, r + dj:r + dj + ny] - H)
                S = np.fmax(S, d)
    return S


def step_cost(H, res, limit, w_step=4.0, w_slope=1.0, slope_crit=math.radians(25), unknown=np.inf, r=1):
    """Per-cell A* cost: w_step (s / limit)^2 + w_slope (slope / slope_crit), with s the local step (local_step) and the
    slope from central differences of the grid; inf where s > limit, slope > slope_crit, or the cell is unknown (`unknown`).
    A cost c makes a move through the cell (1 + c) times as long as on flat ground (module 14 edge_cost)."""
    s = local_step(H, r)
    gx, gy = np.gradient(H, res)                         # central differences; nan next to unknown cells -> slope 0 there
    slope = np.nan_to_num(np.arctan(np.hypot(gx, gy)))
    c = w_step * (s / limit) ** 2 + w_slope * slope / slope_crit
    c[(s > limit) | (slope > slope_crit)] = np.inf
    c[~np.isfinite(H)] = unknown
    return c, s, slope


# ---- 2.5D map, true terrain and route ------------------------------------------------------------------------------------------
class HeightMap:
    """Running 2.5D map in the odom frame: per cell the number of points and the sum of their heights above the floor; the
    height is their mean. A cell straddling a riser holds a mixture of floor, face and top points; local_step(r=2) compares
    cells two apart, so the jump across it is still seen whole."""

    def __init__(self, res, xr, yr):
        self.res, self.xr, self.yr = res, xr, yr
        self.nx, self.ny = int(round((xr[1] - xr[0]) / res)), int(round((yr[1] - yr[0]) / res))
        self.s = np.zeros((self.nx, self.ny))
        self.c = np.zeros((self.nx, self.ny))
        self.q = np.zeros((self.nx, self.ny))            # sum of squared heights: the spread of a cell (diagnosis)

    @property
    def origin(self):
        return np.array([self.xr[0], self.yr[0]])

    def add(self, Pm):
        i = np.floor((Pm[:, 0] - self.xr[0]) / self.res).astype(int)
        j = np.floor((Pm[:, 1] - self.yr[0]) / self.res).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        f = i[ok] * self.ny + j[ok]
        self.s += np.bincount(f, Pm[ok, 2], self.nx * self.ny).reshape(self.nx, self.ny)
        self.c += np.bincount(f, None, self.nx * self.ny).reshape(self.nx, self.ny)
        self.q += np.bincount(f, Pm[ok, 2] ** 2, self.nx * self.ny).reshape(self.nx, self.ny)

    def H(self, min_count=2):
        return np.where(self.c >= min_count, self.s / np.maximum(self.c, 1), np.nan)

    def cell(self, xy):
        return pl.cell_of(np.asarray(xy, float), self.res, self.origin)

    def centre(self, ij):
        return pl.centre_of(np.asarray(ij), self.res, self.origin)


INSCRIBED, CIRCUMSCRIBED = 0.25, 0.40   # m: half the trunk width (0.155) plus feet and margin; trunk corner sqrt(0.35^2 + 0.155^2) = 0.38


def nav_cost(H, res, limit, inflate=INSCRIBED, outer=CIRCUMSCRIBED, w_out=3.0, unknown=0.5, r=2):
    """A* cost on a 2.5D grid: step_cost (local step and slope), unknown cells finite (`unknown`: the map has holes behind every
    obstacle and under the robot), every cell closer than `inflate` to a lethal cell lethal too, and a cost falling linearly from
    w_out to 0 between `inflate` and `outer`. The robot is planned as a point: the lethal band covers its half width, the
    sloped band its corners, which sweep out to 0.38 m when it turns. The first version had the lethal band only, and the trunk
    corner crossed the end of the 10 cm bar by 2.8 cm (11.07, results/11.07_corner_v2.json)."""
    c, s, slope = step_cost(H, res, limit, unknown=unknown, r=r)
    # an edge not seen yet is still an edge: a known cell more than `limit` above the floor (height 0) whose neighbours within
    # r cells are unknown is lethal too. Without this, the shadowed far side of the 8 cm slab of 11.09 was no step at all, a
    # replan led over it, and the trunk touched the slab while the robot turned (results/11.09_unseen_edge_v1.json).
    s_unseen = local_step(np.where(np.isfinite(H), H, 0.0), r)
    c[np.isfinite(H) & (s_unseen > limit)] = np.inf
    lethal = ~np.isfinite(c)
    if lethal.any():
        d = pl.edt(lethal, res)
        c = c + w_out * np.clip((outer - d) / (outer - inflate), 0.0, 1.0)
        c = np.where(d < inflate, np.inf, c)
    return c, s, lethal


def plan(cost, res, origin, start_xy, goal_xy):
    """Module 14 A* on the cost grid from start to goal (world or odom coordinates, same frame as origin). The start cell
    is made traversable (the robot stands on it, and a stale lethal cell under it would block every plan). Returns (n, 2)
    cell-centre points or None."""
    s, g = pl.cell_of(np.asarray(start_xy, float), res, origin), pl.cell_of(np.asarray(goal_xy, float), res, origin)
    nx, ny = cost.shape
    if not (0 <= s[0] < nx and 0 <= s[1] < ny and 0 <= g[0] < nx and 0 <= g[1] < ny):
        return None
    c = cost.copy()
    sl = (slice(max(0, s[0] - 2), s[0] + 3), slice(max(0, s[1] - 2), s[1] + 3))
    c[sl] = np.where(np.isfinite(c[sl]), c[sl], 1.0)
    r = pl.astar(c, tuple(s), tuple(g), res=res, alpha=1.0)
    return None if r['path'] is None else pl.centre_of(r['path'], res, origin)


def carrot(path, xy, lookahead):
    """Point on the path `lookahead` beyond the path point nearest to xy (pure pursuit target)."""
    k = int(np.argmin(np.hypot(*(path - xy).T)))
    d = np.r_[0, np.cumsum(np.hypot(*np.diff(path[k:], axis=0).T))]
    j = int(np.searchsorted(d, lookahead))
    return path[min(k + j, len(path) - 1)]


def boxes_height(boxes, xy):
    """True terrain height at points xy (n, 2) for boxes (cx, cy, sx, sy, h, psi) on the floor: the highest box containing
    the point, 0 elsewhere."""
    xy = np.atleast_2d(xy)
    z = np.zeros(len(xy))
    for cx, cy, sx, sy, h, psi in boxes:
        c, s = math.cos(psi), math.sin(psi)
        u = (xy[:, 0] - cx) * c + (xy[:, 1] - cy) * s
        v = -(xy[:, 0] - cx) * s + (xy[:, 1] - cy) * c
        z = np.where((np.abs(u) <= sx / 2) & (np.abs(v) <= sy / 2), np.maximum(z, h), z)
    return z


def inside_box(box, xy, margin=0.0):
    cx, cy, sx, sy, _, psi = box
    c, s = math.cos(psi), math.sin(psi)
    xy = np.atleast_2d(xy)
    u = (xy[:, 0] - cx) * c + (xy[:, 1] - cy) * s
    v = -(xy[:, 0] - cx) * s + (xy[:, 1] - cy) * c
    return (np.abs(u) <= sx / 2 + margin) & (np.abs(v) <= sy / 2 + margin)


def trunk_points(x, y, yaw, half=(0.35, 0.155), n=(8, 4)):
    """Sample points of the trunk footprint rectangle (0.70 x 0.31 m) at a planar pose, for contact checks."""
    u, v = np.meshgrid(np.linspace(-half[0], half[0], n[0]), np.linspace(-half[1], half[1], n[1]))
    u, v = u.ravel(), v.ravel()
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack([x + c * u - s * v, y + s * u + c * v])


def fill_holes(H, iters=2, max_range=0.01):
    """Fill unknown cells that lie between known cells of one flat surface: a nan cell with known cells on two opposite sides
    within 2 cells (left-right, up-down or a diagonal pair) gets the median of its known 8 neighbours, if those differ by less
    than max_range; repeated iters times. Seen at a grazing angle, image rows land several centimetres apart on a surface
    (11.03 Theory) and leave stripes of empty 2 cm cells, which the foothold test would count as edges. The opposite-pair rule
    keeps the occlusion shadow behind an edge unknown: its cells have known neighbours on one side only (the first version,
    which asked for any 3 known neighbours, grew the step top into its own shadow, 11.03 Failure analysis)."""
    H = H.copy()
    nx, ny = H.shape
    for _ in range(iters):
        Hp = np.pad(H, 2, constant_values=np.nan)
        sh = lambda di, dj: Hp[2 + di:2 + di + nx, 2 + dj:2 + dj + ny]  # noqa: E731
        k = lambda *c: np.logical_or.reduce([np.isfinite(sh(*d)) for d in c])  # noqa: E731   known within 2 cells that way
        pair = (k((-1, 0), (-2, 0)) & k((1, 0), (2, 0))) | (k((0, -1), (0, -2)) & k((0, 1), (0, 2))) | \
               (k((-1, -1), (-2, -2)) & k((1, 1), (2, 2))) | (k((-1, 1), (-2, 2)) & k((1, -1), (2, -2)))
        N = np.stack([sh(di, dj) for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj])
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')
            rng = np.nanmax(N, 0) - np.nanmin(N, 0)
            med = np.nanmedian(N, 0)
        fill = ~np.isfinite(H) & pair & (rng < max_range)
        if not fill.any():
            break
        H[fill] = med[fill]
    return H


def level(P, z_floor, tol=0.008, coarse=0.03, r_max=2.0):
    """Heights above the floor plane of this view instead of z - z_floor: removes the tilt of F (trunk_tf.py takes roll and
    pitch from the IMU while the trunk rocks; 0.5 deg of tilt is 1.7 cm of height at 2 m). Two passes: RANSAC on the points
    within `coarse` of z_floor and closer than r_max (a tilted view pushes the far floor out of a tight window), then a least
    squares refit on the points within tol of that plane. Returns (P with z replaced by the height, tilt removed in degrees);
    only the offset is removed when the view holds too little floor."""
    Q = P.copy()
    m = (np.abs(P[:, 2] - z_floor) < coarse) & (np.hypot(P[:, 0], P[:, 1]) < r_max)
    nf = None
    if m.sum() >= 200:
        nf, df, _ = pc.ransac_plane(P[m], tol / 2, axis=np.array([0.0, 0.0, 1.0]))
    if nf is not None:
        if nf[2] < 0:
            nf, df = -nf, -df
        inl = np.abs(P @ nf + df) < tol
        if inl.sum() >= 200:
            nf, df = pc.fit_plane(P[inl])
            if nf[2] < 0:
                nf, df = -nf, -df
    if nf is None:
        Q[:, 2] -= z_floor
        return Q, float('nan')
    Q[:, 2] = P @ nf + df
    return Q, math.degrees(math.acos(min(1.0, nf[2])))
