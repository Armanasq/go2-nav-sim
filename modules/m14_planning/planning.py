"""Module 14: motion planning for the Go2, from first principles.

read_pgm(), read_map()   ROS map_server occupancy map (PGM + YAML) -> boolean grid, x index first.
edt()                    exact Euclidean distance transform (Felzenszwalb-Huttenlocher lower envelope of parabolas).
costmap()                inflation: lethal inside r_lethal, exponential cost decay out to the inflation radius.
astar()                  A* on the 8-connected grid; w = 0 is Dijkstra, w > 1 weighted A*. grid_edges() is the same graph as a
                         sparse edge list, for checking against scipy.sparse.csgraph.
DWA, dwa(), drive()      dynamic window local planner for a unicycle base with a rectangular footprint, collision checked on a
                         clearance field; pure_pursuit() as a baseline without collision checking; drive() closes the loop at
                         10 Hz with a back-up recovery and global replanning when stuck.
project_polygon()        closest point of a convex polygon shrunk by a margin (2-D QP solved by enumerating active sets).
surface_fit(), edge_distance(), foothold_cost(), select_foothold()
                         foothold scoring on a 2.5-D elevation map (module 12): slope and roughness of the surface under the
                         foot, distance to the nearest edge, thresholds from the foot radius.
crawl_plan(), Plan       statically stable crawl: footholds, body shifts into the support triangle, body height searched for
                         reachability (module 04 closed-form IK), swing trajectories over a max-filtered map.
contact_lp(), check_plan()
                         kinodynamic feasibility of a footstep sequence: reach, centroidal Newton-Euler with friction pyramids
                         and joint torque limits (LP margin s*, then module 08's GRF QP for the forces to command), swing
                         clearance.
plan_until_feasible()    the loop from the check back into the crawl planner: on a failure, change the parameter that it
                         names and replan.
Nothing here calls MuJoCo; the CoM function passed to check_plan() is the caller's choice (validate.py uses module 08's)."""
import heapq
import time
import math
import pathlib
import sys
from dataclasses import dataclass

import numpy as np
from scipy.optimize import linprog

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'm08_balance'))
from balance import solve_grf  # noqa: E402  (module 08: GRF QP by an own active-set solver)

# ---------------------------------------------------------------------------------------------------------------- maps

def read_pgm(path):
    """Binary PGM (P5) -> (rows, cols) array. Header tokens may be separated by any whitespace and '#' comments."""
    b = pathlib.Path(path).read_bytes(); tok, i = [], 0
    while len(tok) < 4:
        while b[i:i + 1].isspace():
            i += 1
        if b[i:i + 1] == b'#':
            i = b.index(b'\n', i); continue
        j = i
        while not b[j:j + 1].isspace():
            j += 1
        tok.append(b[i:j]); i = j
    assert tok[0] == b'P5', 'only binary PGM'
    w, h, mx = map(int, tok[1:])
    return np.frombuffer(b, np.uint8 if mx < 256 else '>u2', w * h, i + 1).reshape(h, w)


def read_map(yaml_path):
    """map_server YAML (trinary mode) -> occ (nx, ny) bool, x index first, unknown counted as occupied; res; origin (x, y) of
    cell (0, 0)'s corner. Occupancy probability p = (255 - v) / 255 (negate 0); occupied if p > occupied_thresh, free if
    p < free_thresh."""
    yaml_path = pathlib.Path(yaml_path)
    cfg = dict(l.split(':', 1) for l in yaml_path.read_text().splitlines() if ':' in l)
    cfg = {k.strip(): v.strip() for k, v in cfg.items()}
    img = read_pgm(yaml_path.parent / cfg['image']).astype(float)
    p = img / 255 if int(cfg.get('negate', 0)) else (255 - img) / 255
    free = p < float(cfg['free_thresh'])
    origin = np.array([float(v) for v in cfg['origin'].strip('[]').split(',')][:2])
    return (~free)[::-1].T.copy(), float(cfg['resolution']), origin


def cell_of(xy, res, origin):
    return np.floor((np.asarray(xy, float) - origin) / res).astype(int)


def centre_of(ij, res, origin):
    return origin + (np.asarray(ij, float) + 0.5) * res


def _edt1d(f):
    """D(p) = min_q (p - q)^2 + f(q) for a sampled f (inf allowed): lower envelope of the parabolas rooted at the finite q."""
    n = len(f); q_ok = np.flatnonzero(np.isfinite(f))
    if len(q_ok) == 0:
        return np.full(n, np.inf)
    v = np.zeros(n, int); z = np.empty(n + 1); k = 0
    v[0] = q_ok[0]; z[0], z[1] = -np.inf, np.inf
    for q in q_ok[1:]:
        while True:
            s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k])   # intersection with parabola v[k]
            if s <= z[k]:
                k -= 1
            else:
                break
        k += 1; v[k] = q; z[k] = s; z[k + 1] = np.inf
    d = np.empty(n); k = 0
    for p in range(n):
        while z[k + 1] < p:
            k += 1
        d[p] = (p - v[k]) ** 2 + f[v[k]]
    return d


def edt(mask, res=1.0):
    """Distance from each cell centre to the nearest True cell centre (0 on True cells). Separable: columns, then rows."""
    f = np.where(mask, 0.0, np.inf)
    f = np.stack([_edt1d(c) for c in f.T], 1)          # along axis 0
    f = np.stack([_edt1d(r) for r in f], 0)            # along axis 1
    return np.sqrt(f) * res


def clearance_field(occ, res):
    """Approximate distance from a point at a cell centre to the occupied region's boundary: EDT minus half a cell,
    negative inside obstacles."""
    return np.where(occ, -res / 2, edt(occ, res) - res / 2)


def costmap(clear, r_lethal, r_inflate, decay=3.0):
    """Cost per cell from the clearance field: inf if clear <= r_lethal, exp(-decay (clear - r_lethal)) up to r_inflate, else 0."""
    c = np.where(clear < r_inflate, np.exp(-decay * (clear - r_lethal)), 0.0)
    c[clear <= r_lethal] = np.inf
    return c


# ---------------------------------------------------------------------------------------------------------- grid search

_NB = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
       (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]


def edge_cost(l, cu, cv, res, alpha):
    """Cost of a move of length l cells between cells of cost cu, cv: res l (1 + alpha (cu + cv) / 2)."""
    return res * l * (1.0 + alpha * 0.5 * (cu + cv))


def astar(cost, start, goal, res=1.0, alpha=1.0, w=1.0):
    """Shortest path on the 8-connected grid. cost: (nx, ny), inf = lethal. Diagonal moves need both side cells free (no
    corner cutting). Heuristic w * octile distance * res: admissible for w <= 1 because every edge costs at least res * l.
    Returns dict(path (n, 2) int or None, cost, expanded, closed (nx, ny) bool)."""
    nx, ny = cost.shape; C = cost.ravel(); s = start[0] * ny + start[1]; gi, gj = goal; gidx = gi * ny + gj
    if not (np.isfinite(C[s]) and np.isfinite(C[gidx])):
        return dict(path=None, cost=np.inf, expanded=0)
    g = np.full(nx * ny, np.inf); parent = np.full(nx * ny, -1); closed = np.zeros(nx * ny, bool)
    r2 = math.sqrt(2) - 1

    def h(i, j):
        di, dj = abs(i - gi), abs(j - gj)
        return w * res * (max(di, dj) + r2 * min(di, dj))
    g[s] = 0.0; heap = [(h(*start), 0.0, s)]; n_exp = 0
    while heap:
        f, _, u = heapq.heappop(heap)
        if closed[u]:
            continue
        closed[u] = True; n_exp += 1
        if u == gidx:
            break
        i, j = divmod(u, ny); cu = C[u]; gu = g[u]
        for di, dj, l in _NB:
            a, b = i + di, j + dj
            if not (0 <= a < nx and 0 <= b < ny):
                continue
            v = a * ny + b; cv = C[v]
            if closed[v] or cv == np.inf:
                continue
            if di and dj and (C[i * ny + b] == np.inf or C[a * ny + j] == np.inf):
                continue
            gv = gu + res * l * (1.0 + alpha * 0.5 * (cu + cv))
            if gv < g[v]:
                g[v] = gv; parent[v] = u; hv = h(a, b)
                heapq.heappush(heap, (gv + hv, hv, v))
    if not closed[gidx]:
        return dict(path=None, cost=np.inf, expanded=n_exp, closed=closed.reshape(nx, ny))
    path = [gidx]
    while path[-1] != s:
        path.append(parent[path[-1]])
    path = np.array([divmod(p, ny) for p in path[::-1]])
    return dict(path=path, cost=float(g[gidx]), expanded=n_exp, closed=closed.reshape(nx, ny))


def grid_edges(cost, res=1.0, alpha=1.0):
    """The graph astar() searches, as (rows, cols, weights) of directed edges between flat cell indices."""
    nx, ny = cost.shape; I, J = np.meshgrid(np.arange(nx), np.arange(ny), indexing='ij'); out = []
    fin = np.isfinite(cost)
    for di, dj, l in _NB:
        a, b = I + di, J + dj
        ok = (a >= 0) & (a < nx) & (b >= 0) & (b < ny)
        a, b, i, j = a[ok], b[ok], I[ok], J[ok]
        ok = fin[i, j] & fin[a, b]
        if di and dj:
            ok &= fin[i, b] & fin[a, j]
        i, j, a, b = i[ok], j[ok], a[ok], b[ok]
        out.append((i * ny + j, a * ny + b, edge_cost(l, cost[i, j], cost[a, b], res, alpha)))
    return [np.concatenate(x) for x in zip(*out)]


def path_cost(path, cost, res=1.0, alpha=1.0):
    d = np.diff(path, axis=0); l = np.hypot(d[:, 0], d[:, 1])
    return float(edge_cost(l, cost[path[:-1, 0], path[:-1, 1]], cost[path[1:, 0], path[1:, 1]], res, alpha).sum())


# --------------------------------------------------------------------------------------------------------- local planner

@dataclass
class DWA:
    v_max: float = 0.6       # m/s
    v_min: float = -0.15     # m/s, reverse allowed: the way out of a dead end where turning in place sweeps the corners
    w_max: float = 1.2       # rad/s
    a_v: float = 0.8         # m/s^2, also the braking deceleration
    a_w: float = 2.5         # rad/s^2
    dt: float = 0.1          # s, control period = rollout step
    T: float = 2.0           # s, rollout horizon
    nv: int = 9
    nw: int = 21
    L: float = 0.70          # m, footprint length (set from the model in validate.py)
    W: float = 0.36          # m, footprint width
    margin: float = 0.05     # m, minimum footprint clearance of an admissible trajectory
    c_sat: float = 0.6       # m, clearance above which the clearance term saturates
    weights: tuple = (0.2, 0.4, 0.6, 1.0)   # heading, clearance, velocity, progress to the carrot
    lookahead: float = 1.5   # m, carrot distance along the global path
    brake: bool = False      # admissible = can brake to rest without contact (Fox 1997); False: whole T-rollout must be clear
    backup_t: float = 1.5    # s of reversing at v_min when stuck (recovery, as Nav2's back-up behaviour), then replan

    def footprint(self, step=0.10):
        """Points on the footprint rectangle boundary, body frame."""
        nx, ny = int(np.ceil(self.L / step)), int(np.ceil(self.W / step))
        xs, ys = np.linspace(-self.L / 2, self.L / 2, nx + 1), np.linspace(-self.W / 2, self.W / 2, ny + 1)
        return np.unique(np.r_[np.c_[xs, np.full_like(xs, -self.W / 2)], np.c_[xs, np.full_like(xs, self.W / 2)],
                               np.c_[np.full_like(ys, -self.L / 2), ys], np.c_[np.full_like(ys, self.L / 2), ys]], axis=0)


def unicycle(pose, v, w, t):
    """Exact pose after time(s) t at constant (v, w); broadcasts over v, w (shape s) and t (shape k) -> (s..., k, 3)."""
    v, w = np.asarray(v, float)[..., None], np.asarray(w, float)[..., None]; x, y, th = pose
    small = np.abs(w) < 1e-9; ws = np.where(small, 1.0, w); thn = th + w * t
    X = np.where(small, x + v * t * np.cos(th), x + v / ws * (np.sin(thn) - np.sin(th)))
    Y = np.where(small, y + v * t * np.sin(th), y - v / ws * (np.cos(thn) - np.cos(th)))
    return np.stack(np.broadcast_arrays(X, Y, thn), -1)


def lookup(F, origin, res, xy, outside=-1.0):
    """Bilinear interpolation of a cell-centred field F at world points xy (..., 2); `outside` beyond the grid."""
    u = (xy - origin) / res - 0.5; i0 = np.floor(u).astype(int); a = u - i0
    nx, ny = F.shape; i, j = i0[..., 0], i0[..., 1]
    ok = (i >= 0) & (i < nx - 1) & (j >= 0) & (j < ny - 1); i, j = np.clip(i, 0, nx - 2), np.clip(j, 0, ny - 2)
    ax, ay = a[..., 0], a[..., 1]
    val = (F[i, j] * (1 - ax) * (1 - ay) + F[i + 1, j] * ax * (1 - ay) + F[i, j + 1] * (1 - ax) * ay + F[i + 1, j + 1] * ax * ay)
    return np.where(ok, val, outside)


def footprint_clearance(poses, fp, F, origin, res):
    """Minimum clearance of the footprint points fp (m, 2) over poses (..., 3)."""
    c, s = np.cos(poses[..., 2:3]), np.sin(poses[..., 2:3])
    X = poses[..., None, 0] + c * fp[:, 0] - s * fp[:, 1]; Y = poses[..., None, 1] + s * fp[:, 0] + c * fp[:, 1]
    return lookup(F, origin, res, np.stack([X, Y], -1)).min(-1)


def brake_rollout(pose, V, Wg, p: DWA, h=0.02):
    """Poses (n, k, 3) of each candidate held for one period dt and then braked to rest at a_v, a_w (midpoint integration, step h).
    This is the path Fox et al. (1997) call admissible when it is collision free: the robot can still stop on it."""
    Tb = p.dt + max(np.abs(V).max() / p.a_v, np.abs(Wg).max() / p.a_w)
    t = np.arange(0.0, Tb + h, h) + h / 2
    br = np.clip(t - p.dt, 0, None)
    v = np.sign(V)[:, None] * np.clip(np.abs(V)[:, None] - p.a_v * br, 0, None)
    w = np.sign(Wg)[:, None] * np.clip(np.abs(Wg)[:, None] - p.a_w * br, 0, None)
    th = pose[2] + np.cumsum(w * h, 1); thm = th - w * h / 2
    return np.stack([pose[0] + np.cumsum(v * np.cos(thm) * h, 1), pose[1] + np.cumsum(v * np.sin(thm) * h, 1), th], -1)


def dwa(pose, vel, carrot, F, origin, res, p: DWA, fp=None):
    """One DWA decision (Fox et al. 1997). Velocities reachable within one period form the window. A candidate (v, w) is
    admissible if the footprint keeps clearance > margin along its whole constant-velocity rollout over T (p.brake False, the
    default), or, with p.brake True, while it is held for one period and then braked to rest (brake_rollout, Fox's
    definition). It is scored on its constant-velocity rollout over T: weighted heading to the carrot, clearance (saturated at
    c_sat), speed and progress. Returns (v, w, info) and (0, 0) when nothing is admissible."""
    fp = p.footprint() if fp is None else fp
    v0, w0 = vel
    V = np.linspace(max(p.v_min, v0 - p.a_v * p.dt), min(p.v_max, v0 + p.a_v * p.dt), p.nv)
    Wg = np.linspace(max(-p.w_max, w0 - p.a_w * p.dt), min(p.w_max, w0 + p.a_w * p.dt), p.nw)
    V, Wg = [a.ravel() for a in np.meshgrid(V, Wg, indexing='ij')]
    t = np.arange(1, round(p.T / p.dt) + 1) * p.dt
    R = unicycle(pose, V, Wg, t)                                      # (n, k, 3)
    clr = footprint_clearance(R, fp, F, origin, res).min(1)
    ok = (footprint_clearance(brake_rollout(pose, V, Wg, p), fp, F, origin, res).min(1) if p.brake else clr) > p.margin
    end = R[:, -1]; d = carrot - end[:, :2]
    head = 1 - np.abs(np.angle(np.exp(1j * (np.arctan2(d[:, 1], d[:, 0]) - end[:, 2])))) / np.pi
    prog = 1 - np.hypot(d[:, 0], d[:, 1]) / (np.hypot(*(carrot - pose[:2])) + 1e-9)
    a, b, c, e = p.weights
    G = a * head + b * np.clip(clr, 0, p.c_sat) / p.c_sat + c * V / p.v_max + e * prog
    G[~ok] = -np.inf
    if not ok.any():
        return 0.0, 0.0, dict(admissible=0, traj=None, n=len(V))
    k = int(np.argmax(G))
    return float(V[k]), float(Wg[k]), dict(admissible=int(ok.sum()), traj=R[k], n=len(V))


def pure_pursuit(pose, carrot, v, w_max):
    """Arc through the carrot (Coulter 1992): carrot at (x_b, y_b) in the body frame, distance l; the circle tangent to the heading
    through it has curvature kappa = 2 y_b / l^2, so w = v kappa (clipped to w_max). No collision checking."""
    c, s = np.cos(pose[2]), np.sin(pose[2]); dx, dy = carrot - pose[:2]
    xb, yb = c * dx + s * dy, -s * dx + c * dy
    kappa = 2 * yb / max(xb * xb + yb * yb, 1e-9)
    return v, float(np.clip(v * kappa, -w_max, w_max))


def carrot_on(path_xy, pose, i_prev, lookahead):
    """Nearest path index at or after i_prev (monotone), and the point lookahead metres further along the path."""
    seg = np.hypot(*np.diff(path_xy, axis=0).T); s = np.r_[0, np.cumsum(seg)]
    w = slice(i_prev, min(len(path_xy), i_prev + 60))
    i = i_prev + int(np.argmin(np.hypot(*(path_xy[w] - pose[:2]).T)))
    j = int(np.searchsorted(s, s[i] + lookahead)); j = min(j, len(path_xy) - 1)
    return i, path_xy[j]


def drive(pose, goal, path_xy, F, origin, res, p: DWA, t_max=60.0, tol=0.15, replan=None, stuck_t=3.0, stuck_d=0.10, ctrl='dwa',
          F_true=None, clear_true=None):
    """Closed loop at 1/dt Hz: ctrl 'dwa' (on clearance field F) or 'pp' (pure pursuit at v_max, F unused), exact unicycle
    integration of the chosen command. When replan is given and the robot moved less than stuck_d in the last stuck_t seconds,
    it reverses at v_min for backup_t (only while that keeps clearance > margin on F), then path_xy = replan(pose).
    The world the robot really drives in is clear_true(poses (k, 3)) -> footprint clearance (k,), by default the footprint
    lookup on F_true (default F); the run stops at the first contact (clearance <= 0). Returns a dict of logs, with the carrot
    of every step (nan while backing up)."""
    F_true = F if F_true is None else F_true
    fp = p.footprint()
    clear_true = clear_true or (lambda q: footprint_clearance(q, fp, F_true, origin, res))
    pose = np.array(pose, float); vel = (0.0, 0.0); i = 0
    X, U, Tc, replans, n_stop, k_last, collided, back, Cr = [pose.copy()], [], [], 0, 0, 0, False, 0, []
    n_back = round(stuck_t / p.dt)
    for k in range(int(t_max / p.dt)):
        if np.hypot(*(goal - pose[:2])) < tol:
            break
        t0 = time.perf_counter()
        c = np.full(2, np.nan)
        if back > 0:
            back -= 1; v, w = p.v_min, 0.0
            nxt = unicycle(pose, v, w, np.array([p.dt]))[0]
            if footprint_clearance(nxt, fp, F, origin, res) <= p.margin:
                back, v = 0, 0.0
            if back == 0:
                new = replan(pose)
                if new is not None:
                    path_xy, i, replans = new, 0, replans + 1
        else:
            i, c = carrot_on(path_xy, pose, i, p.lookahead)
            if np.hypot(*(goal - pose[:2])) < p.lookahead:
                c = goal
            if ctrl == 'dwa':
                v, w, info = dwa(pose, vel, c, F, origin, res, p, fp)
            else:
                (v, w), info = pure_pursuit(pose, c, p.v_max, p.w_max), dict(admissible=1)
            n_stop += info['admissible'] == 0
        Tc.append(time.perf_counter() - t0)
        pose = unicycle(pose, v, w, np.array([p.dt]))[0]; vel = (v, w)
        X.append(pose.copy()); U.append((v, w)); Cr.append(c)
        if clear_true(pose[None])[0] <= 0:
            collided = True; break
        if replan is not None and back == 0 and k - k_last > n_back and np.hypot(*(X[-1][:2] - X[-1 - n_back][:2])) < stuck_d:
            back, k_last = max(1, round(p.backup_t / p.dt)), k
    X = np.array(X)
    return dict(X=X, U=np.array(U), t=p.dt * (len(X) - 1), reached=bool(np.hypot(*(goal - X[-1, :2])) < tol),
                compute_s=np.array(Tc), replans=replans, no_admissible=int(n_stop), path=path_xy, collided=collided,
                clearance=clear_true(X), carrot=np.array(Cr))


# ------------------------------------------------------------------------------------------------------------ footholds

def project_polygon(p, V, margin=0.0):
    """Closest point to p (2,) in the convex polygon V (n, 2, CCW) shrunk inward by margin; None if the shrunk polygon is empty.
    min |x - p|^2 s.t. a_i . x <= b_i - margin |a_i|: in 2-D the optimum has 0, 1 or 2 active constraints, so the candidates
    are p, its projections on each line and the pairwise line intersections; the feasible one nearest p is optimal."""
    E = np.roll(V, -1, 0) - V; A = np.c_[E[:, 1], -E[:, 0]]                 # outward normals for CCW vertices
    A = A / np.linalg.norm(A, axis=1, keepdims=True); b = (A * V).sum(1) - margin
    feas = lambda x: np.all(A @ x <= b + 1e-12)
    cand = [np.asarray(p, float)] + [p - (A[i] @ p - b[i]) * A[i] for i in range(len(A))]
    for i in range(len(A)):
        for j in range(i + 1, len(A)):
            M = np.array([A[i], A[j]])
            if abs(np.linalg.det(M)) > 1e-12:
                cand.append(np.linalg.solve(M, [b[i], b[j]]))
    cand = [x for x in cand if feas(x)]
    return min(cand, key=lambda x: np.sum((x - p) ** 2)) if cand else None


def support_margin(c, V):
    """Signed distance from c to the boundary of the convex polygon V (CCW), positive inside."""
    E = np.roll(V, -1, 0) - V; A = np.c_[E[:, 1], -E[:, 0]]; A = A / np.linalg.norm(A, axis=1, keepdims=True)
    return float(np.min((A * V).sum(1) - A @ c))


def ccw(V):
    """Vertices of a convex polygon sorted counter-clockwise around their mean."""
    m = V.mean(0); return V[np.argsort(np.arctan2(V[:, 1] - m[1], V[:, 0] - m[0]))]


def edge_distance(H, res, thr=0.02, R=0.15):
    """Distance from each cell centre to the nearest point of a cell whose height differs by more than thr (unknown cells count
    as such), searched within R; R where there is none."""
    k = int(round(R / res)); nx, ny = H.shape; Hp = np.pad(H, k, constant_values=np.nan); D = np.full(H.shape, R)
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if di == 0 and dj == 0:
                continue
            S = Hp[k + di:k + di + nx, k + dj:k + dj + ny]
            jump = ~(np.abs(S - H) <= thr)                                 # nan -> jump
            dist = res * math.hypot(max(abs(di) - 0.5, 0), max(abs(dj) - 0.5, 0))
            D = np.where(jump, np.minimum(D, dist), D)
    return D


def surface_fit(H, res, thr, k=3):
    """Least-squares plane h = a dx + b dy + c over the cells of each k x k window whose height is within thr of the centre
    cell's (the surface the foot would stand on; the other cells belong to the edge term). Returns a, b and the rms residual;
    nan where the centre is unknown or fewer than 3 cells (or only collinear ones) qualify."""
    from numpy.lib.stride_tricks import sliding_window_view
    o = (np.arange(k) - (k - 1) / 2) * res; dx, dy = np.meshgrid(o, o, indexing='ij')
    A = np.c_[dx.ravel(), dy.ravel(), np.ones(k * k)]; r = k // 2
    Wn = sliding_window_view(np.pad(H, r, constant_values=np.nan), (k, k)).reshape(H.shape + (k * k,))
    with np.errstate(invalid='ignore'):
        w = (np.abs(Wn - H[..., None]) <= thr).astype(float)                  # nan compares False: unknown cells drop out
    z = np.nan_to_num(Wn)
    N = np.einsum('...k,ki,kj->...ij', w, A, A); rhs = np.einsum('...k,ki,...k->...i', w, A, z)
    ok = (w.sum(-1) >= 3) & (np.abs(np.linalg.det(N)) > 1e-12 * res ** 4)
    coef = np.full(H.shape + (3,), np.nan); coef[ok] = np.linalg.solve(N[ok], rhs[ok][..., None])[..., 0]
    e = (z - coef @ A.T) * w
    with np.errstate(invalid='ignore'):
        rough = np.sqrt((e ** 2).sum(-1) / np.maximum(w.sum(-1) - 3, 1))
    return coef[..., 0], coef[..., 1], np.where(ok, rough, np.nan)


FH = dict(slope=np.radians(20.0), rough=0.02, edge_thr=0.022, r_min=0.022, d_safe=0.08, w=(1.0, 1.0, 1.0))


def foothold_cost(H, res, prm=FH):
    """Per-cell foothold cost w_s s/s_c + w_r r/r_c + w_e clip((d_safe - d_e)/(d_safe - r_min), 0, 1) on the slope s and
    (slope s, roughness r of the surface under the foot, surface_fit) and the edge distance d_e; inf where unknown, s >= s_c,
    r >= r_c or d_e < r_min. info['nx'], info['ny'] are the first two components of the unnormalised surface normal (-a, -b, 1)."""
    a, b, rough = surface_fit(H, res, prm['edge_thr']); slope = np.arctan(np.hypot(a, b))
    de = edge_distance(H, res, prm['edge_thr'], max(prm['d_safe'], prm['r_min']) + res)
    ws, wr, we = prm['w']
    c = ws * slope / prm['slope'] + wr * rough / prm['rough'] + we * np.clip((prm['d_safe'] - de) / (prm['d_safe'] - prm['r_min']), 0, 1)
    bad = ~np.isfinite(c) | (slope >= prm['slope']) | (rough >= prm['rough']) | (de < prm['r_min'])
    c[bad] = np.inf
    return c, dict(slope=slope, rough=rough, edge=de, nx=-a, ny=-b)


def select_foothold(cost, res, origin, nominal_xy, r_search=0.08, w_dist=0.5):
    """Cell centre minimising cost + w_dist |p - nominal| / r_search over cells within r_search of the nominal; None if none."""
    i0, j0 = cell_of(nominal_xy, res, origin); k = int(np.ceil(r_search / res)) + 1
    I, J = np.meshgrid(np.arange(i0 - k, i0 + k + 1), np.arange(j0 - k, j0 + k + 1), indexing='ij')
    ok = (I >= 0) & (I < cost.shape[0]) & (J >= 0) & (J < cost.shape[1]); I, J = I[ok], J[ok]
    P = centre_of(np.c_[I, J], res, origin); dist = np.hypot(*(P - nominal_xy).T)
    tot = np.where(dist <= r_search, cost[I, J] + w_dist * dist / r_search, np.inf)
    if not np.isfinite(tot).any():
        return None
    k = int(np.argmin(tot)); return P[k], (I[k], J[k])


# ------------------------------------------------------------------------------------------------------------ crawl gait

def rot_y(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def min_jerk(tau):
    """s, ds/dtau, d2s/dtau2 of the quintic 10 t^3 - 15 t^4 + 6 t^5 on tau in [0, 1]."""
    t = np.clip(tau, 0, 1)
    return 10 * t**3 - 15 * t**4 + 6 * t**5, 30 * t**2 - 60 * t**3 + 30 * t**4, 60 * t - 180 * t**2 + 120 * t**3


ORDER = (2, 0, 3, 1)                       # RL, FL, RR, FR: hind leg first, then the front leg on the same side


@dataclass
class Plan:
    phases: list                           # dicts: kind, T, t0, base0, base1 ((t, pitch)), feet0, feet1 (4, 3), leg, apex
    footholds: list                        # (leg, xyz, nominal_xyz, cell)
    failed: str = ''

    @property
    def duration(self):
        return self.phases[-1]['t0'] + self.phases[-1]['T'] if self.phases else 0.0

    def state(self, t):
        """Base position, pitch, base acceleration, feet (4, 3), stance mask (4,), swing leg or -1 at time t."""
        assert self.phases, 'empty plan'
        k = 0
        while k + 1 < len(self.phases) and t >= self.phases[k + 1]['t0']:
            k += 1
        P = self.phases[k]; tau = (t - P['t0']) / P['T']; s, _, dds = min_jerk(tau)
        (t0, p0), (t1, p1) = P['base0'], P['base1']
        base = t0 + s * (t1 - t0); pitch = p0 + s * (p1 - p0); acc = dds / P['T'] ** 2 * (t1 - t0)
        feet = P['feet0'].copy(); stance = np.ones(4, bool); leg = -1
        if P['kind'] == 'swing':
            leg = P['leg']; stance[leg] = False; feet[leg] = swing_point(P['feet0'][leg], P['feet1'][leg], P['apex'], tau)
        return base, pitch, acc, feet, stance, leg


def swing_point(p0, p1, apex, tau):
    """Lift to apex (first quarter), move across at apex (half), lower (last quarter); min-jerk in each part."""
    if tau < 0.25:
        s = min_jerk(tau / 0.25)[0]; return np.r_[p0[:2], p0[2] + s * (apex - p0[2])]
    if tau < 0.75:
        s = min_jerk((tau - 0.25) / 0.5)[0]; return np.r_[p0[:2] + s * (p1[:2] - p0[:2]), apex]
    s = min_jerk((tau - 0.75) / 0.25)[0]; return np.r_[p1[:2], apex + s * (p1[2] - apex)]


def height_at(H, res, origin, xy):
    i, j = cell_of(xy, res, origin)
    if not (0 <= i < H.shape[0] and 0 <= j < H.shape[1]):
        return np.nan
    return H[i, j]


def max_filter(H):
    """Largest known height in the 3 x 3 neighbourhood of each cell (nan only where all nine are unknown)."""
    Hp = np.pad(H, 1, constant_values=np.nan); nx, ny = H.shape
    with np.errstate(all='ignore'):
        return np.nanmax(np.stack([Hp[1 + a:1 + a + nx, 1 + b:1 + b + ny] for a in (-1, 0, 1) for b in (-1, 0, 1)]), 0)


def reachable(legs, base, pitch, pts):
    """True if every (leg, world point) in pts has a closed-form IK solution within the joint limits (module 04)."""
    R = rot_y(pitch)
    return all(len(legs[i].ik_closed_form(R.T @ (p - base))) for i, p in pts)


def crawl_plan(H, res, origin, nominal, x0, x1, step=0.16, select=True, cost=None, com_b=np.zeros(3), z_off=0.022,
               margin=0.03, clr=0.05, T_shift=0.5, T_swing=0.5, r_search=0.08, y0=0.0, feet0=None, pitch_gain=0.5,
               legs=None, dz_range=(-0.08, 0.10), Hswing=None):
    """Crawl along +x from base x0 to x1 on the elevation map H. nominal: (4, 3) stand foot positions in the base frame.
    feet0: (4, 3) start feet (from leg kinematics: the map is blind under the robot); default: nominal on H.
    Per leg, in ORDER: (1) foothold: the nominal one (base x + its offset + step/2) or, with select, the best cell of `cost`
    within r_search; (2) swing apex = highest point of Hswing (default max_filter(H)) along the straight line + z_off + clr;
    (3) body shift: CoM projection to the point of the support triangle shrunk by `margin` nearest the nominal CoM, pitch =
    pitch_gain times the terrain pitch between front and rear feet, height = nominal height plus the smallest |dz| in
    dz_range for which the stance feet and the swing leg's lift-off, six points along the transfer at apex height and touch-down are all reachable (needs legs;
    without legs dz = 0). Returns a Plan; Plan.failed names the first step that could not be planned."""
    Hs = max_filter(H) if Hswing is None else Hswing
    if feet0 is None:
        feet = np.c_[np.array([x0, y0]) + nominal[:, :2], np.zeros(4)]
        for i in range(4):
            feet[i, 2] = height_at(H, res, origin, feet[i, :2]) + z_off
    else:
        feet = np.array(feet0, float)
    if not np.all(np.isfinite(feet)):
        return Plan([], [], 'start footholds unknown')
    dxn = nominal[:2, 0].mean() - nominal[2:, 0].mean()
    DZ = np.arange(dz_range[0], dz_range[1] + 1e-9, 0.0025); DZ = DZ[np.argsort(np.abs(DZ))]

    def body(feet, cxy, pts=()):
        pitch = -pitch_gain * np.arctan((feet[:2, 2].mean() - feet[2:, 2].mean()) / dxn); R = rot_y(pitch)
        b = np.r_[cxy - (R @ com_b)[:2], feet[:, 2].mean() - (R @ nominal.mean(0))[2]]
        if legs is None:
            return b, pitch
        for dz in DZ:
            if reachable(legs, b + [0, 0, dz], pitch, pts):
                return b + [0, 0, dz], pitch
        return None, pitch
    base = body(feet, np.array([x0, y0]) + com_b[:2]); phases, holds = [], []; t = 0.0; xb = x0
    while xb < x1 - 1e-9:
        for leg in ORDER:
            xb += step / 4
            nom = np.array([xb, y0]) + nominal[leg, :2] + np.array([step / 2, 0])
            if select:
                r = select_foothold(cost, res, origin, nom, r_search)
                if r is None:
                    return Plan(phases, holds, f'no valid foothold for leg {leg} near x = {nom[0]:.2f}')
                xy, cell = r
            else:
                xy, cell = nom, tuple(cell_of(nom, res, origin))
            z = height_at(H, res, origin, xy) + z_off
            if not np.isfinite(z):
                return Plan(phases, holds, f'unknown height under leg {leg} at x = {xy[0]:.2f}')
            new = feet.copy(); new[leg] = np.r_[xy, z]
            line = feet[leg, :2] + np.linspace(0, 1, 15)[:, None] * (xy - feet[leg, :2])
            with np.errstate(all='ignore'):
                hmax = np.nanmax([height_at(Hs, res, origin, q) for q in line]) + z_off
            apex = np.nanmax([hmax, feet[leg, 2], z]) + clr
            stance = [i for i in range(4) if i != leg]
            com_nom = np.array([xb, y0]) + (rot_y(base[1]) @ com_b)[:2]
            cxy = project_polygon(com_nom, ccw(feet[stance, :2]), margin)
            if cxy is None:
                return Plan(phases, holds, f'empty support triangle at x = {xb:.2f}')
            pts = [(i, feet[i]) for i in stance] + [(leg, feet[leg]), (leg, new[leg])] + \
                  [(leg, np.r_[feet[leg, :2] + a * (xy - feet[leg, :2]), apex]) for a in np.linspace(0, 1, 6)]
            nb = body(feet, cxy, pts)
            if nb[0] is None:
                return Plan(phases, holds, f'no reachable body height for leg {leg} at x = {xb:.2f}')
            phases.append(dict(kind='shift', T=T_shift, t0=t, base0=base, base1=nb, feet0=feet.copy(), feet1=feet.copy(), leg=leg))
            t += T_shift; base = nb
            phases.append(dict(kind='swing', T=T_swing, t0=t, base0=base, base1=base, feet0=feet.copy(), feet1=new, leg=leg,
                               apex=apex))
            t += T_swing; feet = new
            holds.append((leg, new[leg].copy(), np.r_[nom, height_at(H, res, origin, nom) + z_off], cell))
    return Plan(phases, holds)


# ------------------------------------------------------------------------------------------------ kinodynamic feasibility

def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def tangents(n):
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    t1 = a - (a @ n) * n; t1 /= np.linalg.norm(t1); return t1, np.cross(n, t1)


STAGE2_FAIL = []


def contact_lp(P, N, c, acc, mass, mu, g=9.81, JT=None, tau_max=None, stage2=True):
    """Contact forces for the centroidal Newton-Euler equations with zero angular momentum rate:
        sum f_i = m (acc + g e_z),   sum (p_i - c) x f_i = 0,
    inner friction pyramid |t_k . f_i| <= mu / sqrt(2) n_i . f_i, optional joint torque limits |JT_i f_i| <= tau_max, where
    JT_i maps the world contact force on foot i to the leg's joint torques.
    Stage 1 (feasibility margin): maximise s with n_i . f_i >= s for all i. Feasible with positive normal forces iff s* > 0.
    Stage 2 (the forces to command): an LP optimum sits on a vertex, and a vertex of the pyramid is a corner of the friction cone,
    so the stage-1 forces push feet at the friction limit. Stage 2 is module 08's GRF QP (minimum-norm forces that reproduce the
    wrench, weight 1e4 against 1e-3) under the same inequalities. Returns (s*, f (n, 3) of stage 2,
    mu_used = max_i |f_t,i| / f_n,i); (-inf, None, inf) if infeasible. stage2=False returns the stage-1 forces."""
    n = len(P); nf = 3 * n
    Aeq = np.zeros((6, nf)); beq = np.r_[mass * (np.asarray(acc) + [0, 0, g]), 0, 0, 0]
    Ab, bb, Nrow, T = [], [], np.zeros((n, nf)), []; mup = mu / np.sqrt(2)
    for i in range(n):
        sl = slice(3 * i, 3 * i + 3)
        Aeq[:3, sl] = np.eye(3); Aeq[3:, sl] = skew(P[i] - c); Nrow[i, sl] = N[i]
        t1, t2 = tangents(N[i]); T += [(i, t1), (i, t2)]
        for t in (t1, -t1, t2, -t2):
            r = np.zeros(nf); r[sl] = t - mup * N[i]; Ab.append(r); bb.append(0.0)
        if JT is not None:
            for sgn in (1, -1):
                r = np.zeros((3, nf)); r[:, sl] = sgn * JT[i]; Ab += list(r); bb += list(tau_max)
    Ab, bb = np.array(Ab), np.array(bb)
    # stage 1: x = [f, s], max s  s.t. s - n_i.f_i <= 0
    A1 = np.vstack([np.c_[Ab, np.zeros(len(Ab))], np.c_[-Nrow, np.ones(n)]]); b1 = np.r_[bb, np.zeros(n)]
    r1 = linprog(np.r_[np.zeros(nf), -1.0], A1, b1, np.c_[Aeq, np.zeros(6)], beq,
                 bounds=[(None, None)] * nf + [(None, mass * g)], method='highs')
    if r1.status != 0:
        return -np.inf, None, np.inf
    s_star = float(r1.x[-1]); f = r1.x[:nf]
    if s_star > 0 and stage2:
        # stage 2: module 08's GRF QP, min |A f - w|^2 + alpha |f|^2 under the same inequalities, started from the stage-1 forces
        A = np.vstack([np.hstack([np.eye(3)] * n), np.hstack([skew(p - c) for p in P])])
        try:
            f = solve_grf(A, beq, Ab, bb, S=1e4 * np.eye(6), alpha=1e-3, f_prev=f)[0]
        except RuntimeError:
            STAGE2_FAIL.append((P.copy(), N.copy(), c.copy()))
    F = f.reshape(n, 3); fn = (F * N).sum(1); ft = np.linalg.norm(F - fn[:, None] * N, axis=1)
    return s_star, F, float(np.max(ft / np.maximum(fn, 1e-9)))


def check_plan(plan, legs, q_ref, com_fn, normal_fn, mass, mu, tau_max, H, res, origin, z_off, dt=0.05, g=9.81, stage2=True):
    """Sample the plan every dt. At each sample: closed-form IK for all four feet (module 04, solution nearest q_ref), the LP of
    contact_lp() with torque limits for the stance feet, the CoM from com_fn(qpos), the swing foot's clearance above the map H during the transfer (tau in [0.25, 0.75]).
    Returns a list of dicts (t, ok, reason, s, margin, q, f, ...) and the first failure reason ('' if none)."""
    out, first = [], ''
    for t in np.arange(0.0, plan.duration + 1e-9, dt):
        base, pitch, acc, feet, stance, leg = plan.state(t); R = rot_y(pitch)
        q = np.zeros(12); reason = ''
        for i, L in enumerate(legs):
            sols = L.ik_closed_form(R.T @ (feet[i] - base))
            if len(sols) == 0:
                reason = reason or f'reach leg {i}'; q[3 * i:3 * i + 3] = q_ref[3 * i:3 * i + 3]; continue
            q[3 * i:3 * i + 3] = sols[np.argmin(np.abs(sols - q_ref[3 * i:3 * i + 3]).sum(1))]
        quat = np.r_[np.cos(pitch / 2), 0, np.sin(pitch / 2), 0]
        c = com_fn(np.r_[base, quat, q]); idx = np.flatnonzero(stance)
        Pc = feet[idx] - np.array([0, 0, z_off]); Nc = np.array([normal_fn(p) for p in feet[idx]])
        JT = [-(legs[i].jacobian(q[3 * i:3 * i + 3]).T @ R.T) for i in idx]
        s, f, mu_used = contact_lp(Pc, Nc, c, acc, mass, mu, g, JT, tau_max, stage2)
        if not s > 0:
            reason = reason or 'contact forces'
        clr_sw = np.nan
        Ph = [p_ for p_ in plan.phases if p_['t0'] <= t + 1e-9][-1]; tau = (t - Ph['t0']) / Ph['T']
        if leg >= 0 and 0.25 <= tau <= 0.75:                               # transfer at apex height: a toe stub if below the map
            clr_sw = feet[leg, 2] - z_off - height_at(H, res, origin, feet[leg, :2])
            if clr_sw < -1e-6:
                reason = reason or 'swing clearance'
        V = ccw(feet[idx, :2]) if len(idx) >= 3 else None
        out.append(dict(t=float(t), ok=not reason, reason=reason, s=s, f=f, mu_used=mu_used, q=q, base=base, pitch=pitch, com=c, stance=stance,
                        leg=leg, margin=support_margin(c[:2], V), clr_swing=clr_sw, tau=None if f is None else
                        np.concatenate([JT[k] @ f[k] for k in range(len(idx))])))
        if reason and not first:
            first = f'{reason} at t = {t:.2f} s'
    return out, first


def plan_until_feasible(plan_fn, check_fn, prm, max_iter=8):
    """The feedback from the kinodynamic check into the crawl planner: plan, check, change the parameter that the first
    failure names, plan again. prm: dict(margin, pitch_gain, search, clr) for plan_fn(**prm) -> Plan (search: the body-height
    search for reachability on or off); check_fn(plan) -> (out, first failure) as check_plan.
    'contact forces' (no forces exist: the CoM is too near a support edge) -> shift margin + 1 cm; 'reach' (also the planner's
    'no reachable body height') -> turn the body-height search on, or, when it is on, halve the pitch gain; 'swing clearance'
    -> swing clearance + 2 cm. Any other failure (no valid foothold, unknown height, an empty support triangle) stops the loop:
    no crawl parameter repairs a gap in the map. Returns (plan, out, log); log rows are dict(**prm, failure), and the last
    row's failure is '' when the plan passed."""
    prm, log = dict(prm), []
    for _ in range(max_iter):
        plan = plan_fn(**prm)
        out, first = ([], plan.failed) if plan.failed else check_fn(plan)
        log.append(dict(prm, failure=first))
        if not first:
            break
        if 'contact' in first:
            prm['margin'] = round(prm['margin'] + 0.01, 4)
        elif 'reach' in first:
            if prm['search']:
                prm['pitch_gain'] *= 0.5
            else:
                prm['search'] = True
        elif 'swing' in first:
            prm['clr'] += 0.02
        else:
            break
    return plan, out, log
