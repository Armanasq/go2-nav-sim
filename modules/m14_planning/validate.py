"""Module 14 experiment: global search, local planning and footstep planning on the Go2, checked against scipy and MuJoCo.

Fundamental   the arena occupancy map (src/go2_nav_sim/maps/arena.yaml) read by own code and compared with the generator; EDT
              against scipy.ndimage; Dijkstra, A* and weighted A* against scipy.sparse.csgraph.dijkstra on the same graph;
              cost, expansions and time on 20 random start-goal pairs; the inflation weight against path length and clearance.
Intermediate  unicycle rollouts against scipy solve_ivp; the clearance-field lookup against exact footprint distances; DWA and
              pure pursuit in closed loop from A to B, with an unknown box and with an unknown wall across the route.
Advanced      foothold cost on module 12's fused elevation map and on the true height grid; a statically stable crawl over the
              course (block field, three stairs, platform, 12 degree slope); footholds scored against the true terrain; the
              kinodynamic check (reach, contact LP, swing clearance); the plans executed in MuJoCo with the terrain collidable.
Writes results.json, figures/ and media/.  --no-media skips the videos."""
import argparse
import contextlib
import fcntl
import importlib.util
import json
import os
import pathlib
import sys
import time
import warnings

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
for p in (HERE.parent, HERE, HERE.parent / 'm04_kinematics', HERE.parent / 'm08_balance', HERE.parent / 'm12_perception',
          ROOT / 'src' / 'go2_nav_sim' / 'scripts'):
    sys.path.insert(0, str(p))
import sim  # noqa: E402  (sets MUJOCO_GL)
import mujoco  # noqa: E402
import figstyle  # noqa: E402
from figstyle import C  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from scipy import ndimage, sparse  # noqa: E402
from scipy.integrate import solve_ivp  # noqa: E402
from scipy.sparse.csgraph import dijkstra  # noqa: E402
from common import LEGS, require_model  # noqa: E402
from kinematics import Leg  # noqa: E402
import balance as B  # noqa: E402               module 08: CoM, friction and torque limits
import perception as P12  # noqa: E402          module 12: course, true height
import make_arena  # noqa: E402                 the generator of arena.pgm / arena.world
import planning as P  # noqa: E402

FIG, MEDIA = HERE / 'figures', HERE / 'media'
MAP_YAML = ROOT / 'src' / 'go2_nav_sim' / 'maps' / 'arena.yaml'
A_XY, B_XY = np.array(make_arena.A, float), np.array(make_arena.B, float)
SEED_PAIRS = 0
N_PAIRS = 20
FOOT_R = sim.FOOT_RADIUS
# footprint: collision geoms of the standing Go2 span x in [-0.371, 0.340] m, y in [-0.164, 0.164] m (base frame, measured with
# geom_aabb after sim.place_on_ground); the rectangle is made symmetric about the base origin, so 2 x 0.371 long
FP_L, FP_W = 0.742, 0.328
MARGIN = 0.05                                    # m, true footprint clearance required of the local planner (acceptance)
LOOKUP_PAD = 0.02                                # m, the clearance lookup was optimistic by up to 18.3 mm in the run before
                                                 # (lookup_err_max_m); rounded up and added to the margin the planner keeps
DWA_MARGIN = MARGIN + LOOKUP_PAD                 # m, margin on the looked-up clearance inside dwa()
R_LETHAL = FP_W / 2 + DWA_MARGIN                 # m, a centre closer than this breaks the local margin at every heading
R_INFLATE, DECAY, ALPHA = 0.75, 4.0, 1.0         # inflation radius and decay as in config/nav2_params.yaml; cost weight
X0_CRAWL, X1_CRAWL, STEP = 0.6, 5.0, 0.20        # crawl from base x 0.6 m (first scan sees x >= 0.47 m) to 5.0 m
KP, KD = 80.0, 2.0                               # joint PD of the replay

# thresholds written before the final run; 'note' marks the ones set after a prototype run (README, Validation)
ACCEPT = {
    'map_vs_generator_mismatch_cells': ('<=', 0),
    'edt_vs_scipy_max_m': ('<=', 1e-12),
    'astar_vs_scipy_cost_rel_max': ('<=', 1e-9),
    'dijkstra_vs_scipy_cost_rel_max': ('<=', 1e-9),
    'wastar2_cost_over_w_max': ('<=', 1.0),
    'astar_over_dijkstra_expanded_median': ('<=', 0.5),
    'unicycle_vs_ivp_max_m': ('<=', 1e-6),
    'lookup_err_max_over_bound': ('<=', 1.0),
    'lookup_err_max_m': ('<=', LOOKUP_PAD),
    'dwa_free_reached': ('>=', 1),
    'dwa_min_clearance_all_m': ('>=', MARGIN - 1e-9),
    'pp_box_collided': ('>=', 1),
    'dwa_replan_reached_all': ('>=', 1),
    'dwa_decision_ms_p95': ('<=', 100.0),
    'lp_vs_polygon_agree': ('>=', 1.0),
    'lp_wrench_residual_max_N': ('<=', 1e-3),
    'check_infeasible_true': ('<=', 0),
    'check_infeasible_est': ('<=', 0),
    'replan_loop_feasible': ('>=', 1),
    'foot_on_edge_frac_selected_true': ('<=', 0.02),
    'foot_on_edge_frac_selected_est': ('<=', 0.05),
    'touchdown_err_p95_est_m': ('<=', 0.02),
    'touchdown_err_max_est_m': ('<=', 0.03),
    'checker_vs_physics_agree': ('>=', 1.0),
    'replay_true_ok': ('>=', 1),
    'replay_est_ok': ('>=', 1),
    'replay_true_xy_err_max_m': ('<=', 0.10),
}


@contextlib.contextmanager
def render_lock(path='/tmp/go2_render.lock'):
    """Renders on this shared machine run one at a time: hold the common flock while a video is recorded."""
    with open(path, 'a') as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(f, fcntl.LOCK_UN)


def check(key, val):
    op, thr = ACCEPT[key]
    return bool({'<': val < thr, '<=': val <= thr, '>=': val >= thr}[op])


# ---- fundamental ----------------------------------------------------------------------------------------------------------

def world_xy(occ, res, org):
    return np.meshgrid(org[0] + (np.arange(occ.shape[0]) + 0.5) * res, org[1] + (np.arange(occ.shape[1]) + 0.5) * res, indexing='ij')


def grid_search(cost, res, s, g, method, w=1.0):
    """Own search with timing: 'dijkstra' (w = 0), 'astar' (w = 1), 'wastar' (w > 1)."""
    t0 = time.perf_counter(); r = P.astar(cost, s, g, res, ALPHA, {'dijkstra': 0.0, 'astar': 1.0}.get(method, w))
    r['time_s'] = time.perf_counter() - t0
    return r


def fundamental():
    r = {}
    occ, res, org = P.read_map(MAP_YAML)
    img, (x0, y0) = make_arena.occupancy(res)                     # generator: PGM rows top = max y
    occ_gen = (img == 0)[::-1].T
    r['map_shape'] = list(occ.shape); r['map_res_m'] = res; r['map_origin'] = org.tolist()
    r['map_vs_generator_mismatch_cells'] = int((occ != occ_gen).sum()) + int(abs(x0 - org[0]) > 1e-12) + int(abs(y0 - org[1]) > 1e-12)
    r['map_occupied_frac'] = float(occ.mean())
    t0 = time.perf_counter(); E = P.edt(occ, res); r['edt_own_s'] = time.perf_counter() - t0
    t0 = time.perf_counter(); Es = ndimage.distance_transform_edt(~occ) * res; r['edt_scipy_s'] = time.perf_counter() - t0
    r['edt_vs_scipy_max_m'] = float(np.abs(E - Es).max())
    clr = P.clearance_field(occ, res); cost = P.costmap(clr, R_LETHAL, R_INFLATE, DECAY)
    r['costmap_lethal_frac'] = float(np.isinf(cost).mean())
    rows, cols, wts = P.grid_edges(cost, res, ALPHA); N = cost.size
    G = sparse.csr_matrix((wts, (rows, cols)), shape=(N, N))
    r['graph_nodes'] = int(np.isfinite(cost).sum()); r['graph_edges'] = int(len(wts))
    # A -> B with every method
    s, g = tuple(P.cell_of(A_XY, res, org)), tuple(P.cell_of(B_XY, res, org))
    runs = {}
    for name, w in (('dijkstra', 0), ('astar', 1), ('wastar1.5', 1.5), ('wastar2', 2), ('wastar5', 5)):
        runs[name] = grid_search(cost, res, s, g, name.rstrip('0123456789.'), w)
    t0 = time.perf_counter(); D = dijkstra(G, indices=s[0] * cost.shape[1] + s[1]); t_sc = time.perf_counter() - t0
    ref = D[g[0] * cost.shape[1] + g[1]]
    r['AB'] = {k: dict(cost=v['cost'], expanded=v['expanded'], time_s=v['time_s'], cells=len(v['path']),
                       length_m=float(np.hypot(*np.diff(v['path'], axis=0).T).sum() * res)) for k, v in runs.items()}
    r['AB']['scipy'] = dict(cost=float(ref), time_s=t_sc)
    # 20 random free start-goal pairs, seed 0
    # pairs inside the walls (the map's outer strip is free but not connected) that scipy can connect, > 3 m apart
    X, Y = world_xy(occ, res, org); reach = np.isfinite(D.reshape(cost.shape))
    rng = np.random.default_rng(SEED_PAIRS); free = np.argwhere(reach & (np.abs(X) < 5.9) & (np.abs(Y) < 4.9)); pairs = []
    while len(pairs) < N_PAIRS:
        a, b = free[rng.integers(len(free), size=2)]
        if np.hypot(*(a - b)) * res > 3.0:
            pairs.append((tuple(a), tuple(b)))
    stats = {k: [] for k in ('dijkstra', 'astar', 'wastar2')}; rel_a, rel_d, wr, tsc = [], [], [], []
    for a, b in pairs:
        t0 = time.perf_counter(); Dp = dijkstra(G, indices=a[0] * cost.shape[1] + a[1]); tsc.append(time.perf_counter() - t0)
        ref = Dp[b[0] * cost.shape[1] + b[1]]; assert np.isfinite(ref)
        for k in stats:
            stats[k].append(grid_search(cost, res, a, b, k.rstrip('0123456789.'), 2.0))
        rel_d.append(abs(stats['dijkstra'][-1]['cost'] - ref) / ref); rel_a.append(abs(stats['astar'][-1]['cost'] - ref) / ref)
        wr.append(stats['wastar2'][-1]['cost'] / ref / 2.0)
    r['pairs'] = N_PAIRS
    r['dijkstra_vs_scipy_cost_rel_max'] = float(max(rel_d)); r['astar_vs_scipy_cost_rel_max'] = float(max(rel_a))
    r['wastar2_cost_over_w_max'] = float(max(wr)); r['wastar2_cost_ratio_max'] = float(max(wr) * 2)
    r['wastar2_cost_ratio_median'] = float(np.median(wr) * 2)
    exp = {k: np.array([x['expanded'] for x in v]) for k, v in stats.items()}
    tm = {k: np.array([x['time_s'] for x in v]) for k, v in stats.items()}
    r['astar_over_dijkstra_expanded_median'] = float(np.median(exp['astar'] / exp['dijkstra']))
    r['wastar2_over_dijkstra_expanded_median'] = float(np.median(exp['wastar2'] / exp['dijkstra']))
    r['time_median_ms'] = {k: float(np.median(v) * 1e3) for k, v in tm.items()} | {'scipy_dijkstra_all': float(np.median(tsc) * 1e3)}
    r['astar_over_dijkstra_time_median'] = float(np.median(tm['astar'] / tm['dijkstra']))
    # inflation weight: path length and the smallest centre clearance along the A -> B path
    sweep = {}
    for al in (0.0, 1.0, 5.0):
        q = P.astar(cost, s, g, res, al, 1.0); xy = P.centre_of(q['path'], res, org)
        sweep[str(al)] = dict(length_m=float(np.hypot(*np.diff(xy, axis=0).T).sum()),
                              min_clear_m=float(P.lookup(clr, org, res, xy).min()),
                              median_clear_m=float(np.median(P.lookup(clr, org, res, xy))), path=xy)
    r['alpha_sweep'] = {k: {kk: vv for kk, vv in v.items() if kk != 'path'} for k, v in sweep.items()}
    return r, dict(occ=occ, res=res, org=org, clr=clr, cost=cost, runs=runs, sweep=sweep, s=s, g=g)


# ---- intermediate ---------------------------------------------------------------------------------------------------------

def exact_clearance(points, occ, res, org):
    """Exact distance from each point to the union of occupied cell squares (negative inside), by brute force."""
    X, Y = world_xy(occ, res, org); cx, cy = X[occ], Y[occ]; h = res / 2
    out = []
    for p in points:
        dx = np.maximum(np.abs(p[0] - cx) - h, 0); dy = np.maximum(np.abs(p[1] - cy) - h, 0)
        d = np.hypot(dx, dy).min()
        out.append(-1e-3 if d == 0 else d)
    return np.array(out)


def rect_clearance(poses, occ, res, org, L=FP_L, W=FP_W):
    """Exact signed distance from the L x W footprint rectangle at each pose (k, 3) to the union of occupied cell squares:
    the separating-axis overlap (negative) if they intersect, otherwise the smallest vertex-to-polygon distance of the
    two convex polygons, which is their distance. The check for the planner's sampled, interpolated footprint test."""
    X, Y = world_xy(occ, res, org); C_ = np.c_[X[occ], Y[occ]]; h = res / 2; r = np.hypot(L, W) / 2 + res
    sq = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * h
    out = []
    for x, y, th in np.atleast_2d(poses):
        near = C_[np.abs(C_ - [x, y]).max(1) < r + 0.3]
        if len(near) == 0:
            out.append(np.inf); continue
        c, s = np.cos(th), np.sin(th); u, v = np.array([c, s]), np.array([-s, c])
        rv = np.array([x, y]) + (np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * [L / 2, W / 2]) @ np.array([u, v])
        # rectangle corners to each square (point to axis-aligned square)
        d1 = np.hypot(*np.maximum(np.abs(rv[None] - near[:, None]) - h, 0).transpose(2, 0, 1)).min(1)
        # square corners to the rectangle (in the rectangle frame)
        q = (near[:, None] + sq[None]) - [x, y]; qu, qv = q @ u, q @ v
        d2 = np.hypot(np.maximum(np.abs(qu) - L / 2, 0), np.maximum(np.abs(qv) - W / 2, 0)).min(1)
        # separating axes: x, y (square) and u, v (rectangle); overlap > 0 on all four means intersection
        ov = []
        for a in (np.array([1.0, 0]), np.array([0, 1.0]), u, v):
            pr = rv @ a; ps = (near[:, None] + sq[None]) @ a
            ov.append(np.minimum(pr.max(), ps.max(1)) - np.maximum(pr.min(), ps.min(1)))
        ov = np.min(ov, 0); d = np.where(ov > 0, -ov, np.minimum(d1, d2))
        out.append(float(d.min()))
    return np.array(out)


def scenario_maps(F):
    occ, res, org = F['occ'], F['res'], F['org']
    path = P.centre_of(F['runs']['astar']['path'], res, org)
    X, Y = world_xy(occ, res, org); out = {}
    for name, (c, hx, hy) in {'free': (None, 0, 0), 'box': (path[90], 0.3, 0.3), 'wall': (path[120], 0.2, 1.0)}.items():
        o = occ.copy() if c is None else occ | ((np.abs(X - c[0]) <= hx) & (np.abs(Y - c[1]) <= hy))
        cl = P.clearance_field(o, res)
        out[name] = dict(occ=o, clr=cl, cost=P.costmap(cl, R_LETHAL, R_INFLATE, DECAY), box=None if c is None else (c, hx, hy))
    return path, out


def intermediate(F):
    r = {}; occ, res, org, clr = F['occ'], F['res'], F['org'], F['clr']
    # unicycle closed form against an ODE solver
    err = 0.0; rng = np.random.default_rng(3)
    for v, w in [(0.5, 0.0), (0.4, 1.0), (-0.1, -0.8), (0.6, 1e-10)] + [tuple(x) for x in rng.uniform([-0.15, -1.2], [0.6, 1.2], (6, 2))]:
        t = np.linspace(0, 2, 21); pose = np.array([0.3, -0.2, 0.7])
        ref = solve_ivp(lambda _, z: [v * np.cos(z[2]), v * np.sin(z[2]), w], (0, 2), pose, t_eval=t, rtol=1e-12, atol=1e-12).y.T
        err = max(err, float(np.abs(P.unicycle(pose, v, w, t) - ref).max()))
    r['unicycle_vs_ivp_max_m'] = err
    # clearance lookup against the exact distance of footprint points to occupied squares
    p = P.DWA(L=FP_L, W=FP_W, margin=MARGIN); fp = p.footprint()
    X, Y = world_xy(occ, res, org)                                  # inside the walls only: the map's outer strip is free
    free = np.argwhere((clr > 0.05) & (clr < 0.6) & (np.abs(X) < 5.4) & (np.abs(Y) < 4.4)); pick = free[rng.integers(len(free), size=60)]
    poses = np.c_[P.centre_of(pick, res, org) + rng.uniform(-res / 2, res / 2, (60, 2)), rng.uniform(-np.pi, np.pi, 60)]
    pts = []
    for q in poses:
        c, s_ = np.cos(q[2]), np.sin(q[2]); pts.append(q[:2] + fp @ np.array([[c, s_], [-s_, c]]))
    pts = np.concatenate(pts); look = P.lookup(clr, org, res, pts); ex = exact_clearance(pts, occ, res, org)
    ok = ex > 0
    r['lookup_points'] = int(ok.sum()); r['lookup_err_max_m'] = float(np.abs(look - ex)[ok].max())
    r['lookup_err_bound_m'] = float(res / np.sqrt(2)); r['lookup_err_max_over_bound'] = r['lookup_err_max_m'] / r['lookup_err_bound_m']
    r['lookup_underestimates_frac'] = float(np.mean(look[ok] <= ex[ok] + 1e-12))
    # the referee itself: rect_clearance against a 149 x 149 point sampling of the filled rectangle, 40 clear poses near walls
    Cocc = np.c_[X[occ], Y[occ]]; u_ = np.linspace(-0.5, 0.5, 149); grid = np.c_[np.repeat(u_, 149) * FP_L, np.tile(u_, 149) * FP_W]
    diffs = []
    while len(diffs) < 40:
        c_ = P.centre_of(free[rng.integers(len(free))][None], res, org)[0]; q = np.r_[c_, rng.uniform(-np.pi, np.pi)]
        d_ex = rect_clearance(q, occ, res, org)[0]
        if d_ex <= 0:
            continue
        cs, sn = np.cos(q[2]), np.sin(q[2]); pts_ = q[:2] + grid @ np.array([[cs, sn], [-sn, cs]])
        near = Cocc[np.abs(Cocc - q[:2]).max(1) < np.hypot(FP_L, FP_W) / 2 + d_ex + res]
        d_s = min(np.hypot(*np.maximum(np.abs(ch[:, None] - near[None]) - res / 2, 0).transpose(2, 0, 1)).min()
                  for ch in np.array_split(pts_, 20))
        diffs.append(d_s - d_ex)
    r['rect_vs_sampling'] = dict(poses=40, grid=149, max_abs_m=float(np.abs(diffs).max()), min_m=float(np.min(diffs)))
    allfree = np.argwhere(~occ & (np.abs(X) < 5.9) & (np.abs(Y) < 4.9)); pick = allfree[rng.integers(len(allfree), size=300)]
    q300 = np.c_[P.centre_of(pick, res, org), rng.uniform(-np.pi, np.pi, 300)]
    t0 = time.perf_counter(); rect_clearance(q300, occ, res, org); r['rect_clearance_ms_per_pose'] = (time.perf_counter() - t0) / 3e2 * 1e3
    # tie-breaking: the lethal radius written as 0.164 + 0.05 or as 0.214 (one ulp apart) gives two equal-cost A* paths, and
    # DWA (5 cm margin, recovery) around the box at path index 90 behaves differently on each
    tb = {}; s, g = F['s'], F['g']
    for lab, rl in (('sum', FP_W / 2 + MARGIN), ('literal', 0.214)):
        q = P.astar(P.costmap(clr, rl, R_INFLATE, DECAY), s, g, res, ALPHA, 1.0); pth = P.centre_of(q['path'], res, org); c_ = pth[90]
        o_ = occ | ((np.abs(X - c_[0]) <= 0.3) & (np.abs(Y - c_[1]) <= 0.3)); cl_ = P.clearance_field(o_, res)
        cost_ = P.costmap(cl_, rl, R_INFLATE, DECAY)

        def replan(pose, cost_=cost_):
            q = P.astar(cost_, tuple(P.cell_of(pose[:2], res, org)), g, res, ALPHA, 1.0)
            return None if q['path'] is None else P.centre_of(q['path'], res, org)
        o = P.drive(np.r_[A_XY, 0.0], B_XY, pth, cl_, org, res, P.DWA(L=FP_L, W=FP_W, margin=MARGIN), t_max=90.0,
                    clear_true=lambda z, o_=o_: rect_clearance(z, o_, res, org), replan=replan)
        tb[lab] = dict(r_lethal=rl, cost=q['cost'], path=np.array(q['path']), box_centre=c_.tolist(), reached=int(o['reached']),
                       t_s=o['t'], replans=o['replans'], min_clear_m=float(o['clearance'].min()))
    a_, b_ = tb['sum'].pop('path'), tb['literal'].pop('path')
    tb['cells'] = len(a_); tb['cells_differ'] = int((a_ != b_).any(1).sum()) if len(a_) == len(b_) else -1
    tb['cost_diff'] = abs(tb['sum']['cost'] - tb['literal']['cost']); r['tie_break'] = tb
    # closed loop
    path, S = scenario_maps(F); g = F['g']; logs = {}
    for sc, M in S.items():
        def replan(pose, M=M):
            q = P.astar(M['cost'], tuple(P.cell_of(pose[:2], res, org)), g, res, ALPHA, 1.0)
            return None if q['path'] is None else P.centre_of(q['path'], res, org)
        def exact(q, M=M):                                          # the true world: exact rectangle-to-squares distance
            return rect_clearance(q, M['occ'], res, org)
        for name, kw in (('pp', dict(ctrl='pp', F=clr)), ('dwa', dict(F=M['clr'])), ('dwa_replan', dict(F=M['clr'], replan=replan)),
                         ('dwa_brake_replan', dict(F=M['clr'], replan=replan))):
            pp = P.DWA(L=FP_L, W=FP_W, margin=DWA_MARGIN, brake=name == 'dwa_brake_replan')
            Fk = kw.pop('F'); o = P.drive(np.r_[A_XY, 0.0], B_XY, path, Fk, org, res, pp, t_max=90.0, clear_true=exact, **kw)
            look = P.footprint_clearance(o['X'], fp, M['clr'], org, res)
            logs[(sc, name)] = o
            r[f'{sc}_{name}'] = dict(reached=int(o['reached']), collided=int(o['collided']), t_s=o['t'], replans=o['replans'],
                                     min_clear_m=float(o['clearance'].min()), min_clear_lookup_m=float(look.min()),
                                     lookup_minus_exact_max_m=float((look - o['clearance']).max()),
                                     length_m=float(np.hypot(*np.diff(o['X'][:, :2], axis=0).T).sum()),
                                     decision_ms_median=float(np.median(o['compute_s']) * 1e3),
                                     decision_ms_p95=float(np.percentile(o['compute_s'], 95) * 1e3))
    # the same runs with the planner margin at the required 5 cm and no pad: what the lookup's optimism costs in the true world
    for sc, name in (('box', 'dwa'), ('wall', 'dwa_replan')):
        M = S[sc]

        def replan(pose, M=M):
            q = P.astar(M['cost'], tuple(P.cell_of(pose[:2], res, org)), g, res, ALPHA, 1.0)
            return None if q['path'] is None else P.centre_of(q['path'], res, org)
        o = P.drive(np.r_[A_XY, 0.0], B_XY, path, M['clr'], org, res, P.DWA(L=FP_L, W=FP_W, margin=MARGIN), t_max=90.0,
                    clear_true=lambda q, M=M: rect_clearance(q, M['occ'], res, org), replan=replan if 'replan' in name else None)
        look = P.footprint_clearance(o['X'], fp, M['clr'], org, res); k = int(np.argmin(o['clearance']))
        logs[(sc, name + '_nopad')] = o
        r[f'{sc}_{name}_nopad'] = dict(reached=int(o['reached']), collided=int(o['collided']), t_s=o['t'],
                                       min_clear_m=float(o['clearance'].min()), min_clear_lookup_m=float(look.min()),
                                       min_at_step=k, lookup_at_min_m=float(look[k]))
    r['dwa_free_reached'] = r['free_dwa']['reached']
    r['dwa_min_clearance_all_m'] = min(r[f'{sc}_{n}']['min_clear_m'] for sc in S for n in ('dwa', 'dwa_replan'))
    r['pp_box_collided'] = r['box_pp']['collided']
    r['dwa_replan_reached_all'] = int(all(r[f'{sc}_dwa_replan']['reached'] for sc in S))
    r['dwa_decision_ms_p95'] = max(r[f'{sc}_dwa_replan']['decision_ms_p95'] for sc in S)
    r['dwa_plain_decision_ms_p95_max'] = max(r[f'{sc}_dwa']['decision_ms_p95'] for sc in S)
    r['dwa_brake_decision_ms_p95_max'] = max(r[f'{sc}_dwa_brake_replan']['decision_ms_p95'] for sc in S)
    r['dwa_window'] = dict(nv=p.nv, nw=p.nw, horizon_s=p.T, dt_s=p.dt, margin_m=DWA_MARGIN, lookup_pad_m=LOOKUP_PAD)
    return r, dict(path=path, S=S, logs=logs, fp=fp)


# ---- advanced -------------------------------------------------------------------------------------------------------------

def load_m12():
    spec = importlib.util.spec_from_file_location('m12_validate', HERE.parent / 'm12_perception' / 'validate.py')
    V = importlib.util.module_from_spec(spec); spec.loader.exec_module(V)
    return V


def terrain_model(boxes):
    """Go2 scene with the module 12 course as collidable boxes (module 12 builds them with contype 0 for posed scans)."""
    s = mujoco.MjSpec.from_file(require_model(scene=True))
    for i, b in enumerate(boxes):
        q = np.empty(4); mujoco.mju_mat2Quat(q, b.R.ravel())
        s.worldbody.add_geom(name=f'terrain{i}', type=mujoco.mjtGeom.mjGEOM_BOX, pos=b.c, quat=q, size=b.h,
                             rgba=[0.72, 0.72, 0.70, 1])
    m = s.compile(); m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    return m, mujoco.MjData(m)


def true_edge_distance(boxes, xy, thr=FOOT_R, rmax=0.06):
    """Distance from xy to the nearest point within rmax whose true height differs from h(xy) by more than thr (rmax if none):
    rings of 2 mm, 48 directions, on the true surface (module 12's ray caster)."""
    rad = np.arange(0.002, rmax + 1e-9, 0.002); ang = np.linspace(0, 2 * np.pi, 48, endpoint=False)
    out = []
    for p in xy:
        q = p + (rad[:, None, None] * np.stack([np.cos(ang), np.sin(ang)], -1)[None]).reshape(-1, 2)
        h = P12.true_height(boxes, q).reshape(len(rad), len(ang)); h0 = P12.true_height(boxes, p[None])[0]
        jump = np.any(np.abs(h - h0) > thr, 1)
        out.append(rad[np.argmax(jump)] if jump.any() else rmax)
    return np.array(out)


def normal_from(info, res, org):
    def f(p):
        i, j = P.cell_of(p[:2], res, org)
        n = np.r_[np.nan_to_num(info['nx'][i, j]), np.nan_to_num(info['ny'][i, j]), 1.0]
        return n / np.linalg.norm(n)
    return f


def feedforward(out):
    """(k, 12) stance torques of each check sample, zero for the swing leg."""
    FF = np.zeros((len(out), 12))
    for k, o in enumerate(out):
        if o['tau'] is not None:
            for j, i in enumerate(np.flatnonzero(o['stance'])):
                FF[k, 3 * i:3 * i + 3] = o['tau'][3 * j:3 * j + 3]
    return FF


class Rec(sim.Recorder):
    """sim.Recorder with an overlay callback and a playback speed-up (frames every `speed` / fps seconds of sim time)."""
    overlay, speed = None, 1.0

    def render(self, d):
        if not self.ok:
            return None
        self.renderer.update_scene(d, camera=self.cam, scene_option=self.opt)
        if self.overlay is not None:
            self.overlay(self.renderer.scene)
        return self.renderer.render()

    def __call__(self, m, d):
        import subprocess
        if not (self.ok and self.mp4) or d.time / self.speed + 1e-9 < self.n / self.fps or self.n >= sim.MAX_SECONDS * self.fps:
            return None
        if self.proc is None:
            self.mp4.parent.mkdir(parents=True, exist_ok=True)
            self.proc = subprocess.Popen(
                ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{self.w}x{self.h}', '-r',
                 str(self.fps), '-i', '-', '-c:v', 'libx264', '-preset', 'medium', '-crf', '26', '-pix_fmt', 'yuv420p',
                 '-movflags', '+faststart', str(self.mp4)], stdin=subprocess.PIPE)
        self.proc.stdin.write(self.render(d).tobytes()); self.n += 1


def add_geom(scn, gtype, size, pos, rgba):
    if scn.ngeom < scn.maxgeom:
        mujoco.mjv_initGeom(scn.geoms[scn.ngeom], gtype, np.asarray(size, float), np.asarray(pos, float), np.eye(3).ravel(),
                            np.asarray(rgba, float)); scn.ngeom += 1


def replay(m, d, plan, out, legs, x0, h0, rec=None, settle=1.0, world_swing=True):
    """Run the plan in MuJoCo: joint PD on closed-form IK targets plus the stance torques of the check as feedforward. Stance
    legs track the planned feet relative to the planned base. The swing leg tracks its planned world foothold relative to the
    measured base pose (world_swing; MuJoCo's base pose stands in for a state estimator), or relative to the planned base
    (world_swing=False, open loop). Returns logs sampled every 50 ms."""
    idx = sim.index(m); FF = feedforward(out); dts = out[1]['t'] - out[0]['t']
    sim.place_on_ground(m, d, xy=(x0, 0), clearance=h0)
    sim.run(m, d, sim.joint_pd(m, sim.Q_STAND, 60, 2), settle)
    t_start = d.time; st = dict(q=sim.Q_STAND.copy(), q_prev=None)

    def qdes(t, d):
        base, pitch, _, feet, stance, _ = plan.state(min(max(t, 0), plan.duration)); R = P.rot_y(pitch); q = st['q'].copy()
        pb, _, Rb = sim.base_pose(d)
        for i, L in enumerate(legs):
            # stance legs: the planned foot relative to the planned base (moves the body over the feet as planned);
            # swing leg: the planned world foothold relative to the measured base, so base errors do not move the foothold
            target = R.T @ (feet[i] - base) if (stance[i] or not world_swing) else Rb.T @ (feet[i] - pb)
            sols = L.ik_closed_form(target)
            if len(sols):
                q[3 * i:3 * i + 3] = sols[np.argmin(np.abs(sols - q[3 * i:3 * i + 3]).sum(1))]
        return q

    def ctrl(m, d):
        t = d.time - t_start; q = qdes(t, d); dq = np.zeros(12) if st['q_prev'] is None else (q - st['q_prev']) / m.opt.timestep
        st['q_prev'] = q; st['q'] = q
        return KP * (q - d.qpos[idx.qpos]) + KD * (dq - d.qvel[idx.qvel]) + FF[min(int(t / dts), len(FF) - 1)]
    log = []

    def on_step(m, d):
        if rec is not None:
            rec(m, d)
        t = d.time - t_start
        if abs(t / 0.05 - round(t / 0.05)) < 1e-6:
            base, pitch, _, feet, stance, leg = plan.state(min(t, plan.duration)); p, _, R = sim.base_pose(d)
            log.append(dict(t=t, p=p.copy(), plan=base.copy(), roll=np.degrees(np.arctan2(R[2, 1], R[2, 2])),
                            pitch=np.degrees(-np.arcsin(np.clip(R[2, 0], -1, 1))), pitch_plan=np.degrees(pitch),
                            feet=sim.foot_positions(m, d).copy(), feet_plan=feet.copy(), stance=stance.copy()))
    sim.run(m, d, ctrl, plan.duration + 0.5, on_step=on_step)
    t = np.array([x['t'] for x in log]); p = np.array([x['p'] for x in log]); b = np.array([x['plan'] for x in log])
    roll = np.array([x['roll'] for x in log]); pe = np.array([x['pitch'] - x['pitch_plan'] for x in log])
    e = p - b; tilt = np.maximum(np.abs(roll), np.abs(pe))
    fell = bool(tilt.max() > 30 or e[:, 2].min() < -0.10)
    return dict(t=t, p=p, b=b, roll=roll, pitch_err=pe, e=e, fell=fell, xy_err_max=float(np.hypot(*e[:, :2].T).max()),
                tilt_max_deg=float(tilt.max()), z_err_median=float(np.median(e[:, 2])),
                final_xy_err=float(np.hypot(*e[-1, :2])), log=log, t_start=t_start)


def advanced(media):
    r = {}
    V = load_m12(); t0 = time.perf_counter()
    boxes, cam, m12, d12, site = V.setup(); S = V.collect_scans(boxes, cam, m12, d12, site); M = V.build_map(cam, S)[0]
    r['m12_map_build_s'] = time.perf_counter() - t0
    X, Y = M.centres(); res, org = M.res, np.array([M.x0, M.y0])
    Hc = P12.true_height(boxes, np.c_[X.ravel(), Y.ravel()]).reshape(X.shape); He = M.h
    r['map_known_frac'] = float(np.isfinite(He).mean())
    mm, dd = sim.load(); T = B.Tree(mm); legs = [Leg(mm, l) for l in LEGS]
    nominal = np.array([L.fk(sim.Q_STAND[:3]) for L in legs]); mass = float(mm.body_mass.sum())
    com_b = B.com(T, np.r_[0, 0, 0, 1, 0, 0, 0, sim.Q_STAND]); com_fn = lambda q: B.com(T, q)   # noqa: E731
    r['nominal_feet_b'] = nominal.tolist(); r['com_b'] = com_b.tolist(); r['mass_kg'] = mass
    feet0 = np.c_[nominal[:, :2] + [X0_CRAWL, 0], P12.true_height(boxes, nominal[:, :2] + [X0_CRAWL, 0]) + FOOT_R]
    L = P12.region_label(X, Y); inner = np.abs(Y) < 0.9
    maps, plans, checks = {}, {}, {}
    for name, H in (('true', Hc), ('est', He)):
        t0 = time.perf_counter(); cost, info = P.foothold_cost(H, res); maps[name] = (H, cost, info)
        r[f'foothold_cost_ms_{name}'] = (time.perf_counter() - t0) * 1e3
        r[f'foothold_valid_frac_{name}'] = {P12.LABELS[k]: float(np.isfinite(cost[(L == k) & inner]).mean()) for k in range(5)}
    rough = (L == P12.ROUGH) & inner
    He_unknown = ~np.isfinite(He); inval = ~np.isfinite(maps['est'][1])
    r['foothold_invalid_unknown_frac_est'] = {P12.LABELS[k]: float(He_unknown[(L == k) & inner & inval].mean()) for k in (P12.FLAT, P12.STAIRS)}
    r['rough_slope_median_deg'] = float(np.degrees(np.nanmedian(maps['true'][2]['slope'][rough])))
    for name, (mp, sel) in {'nominal': ('true', False), 'true': ('true', True), 'est': ('est', True)}.items():
        H, cost, info = maps[mp]
        t0 = time.perf_counter()
        plan = P.crawl_plan(H, res, org, nominal, X0_CRAWL, X1_CRAWL, step=STEP, select=sel, cost=cost, com_b=com_b, feet0=feet0,
                            legs=legs)
        r[f'plan_ms_{name}'] = (time.perf_counter() - t0) * 1e3; r[f'plan_failed_{name}'] = plan.failed
        t0 = time.perf_counter()
        out, first = P.check_plan(plan, legs, sim.Q_STAND, com_fn, normal_from(info, res, org), mass, B.MU_FOOT, B.TAU_MAX[:3],
                                  H, res, org, FOOT_R)
        r[f'check_ms_per_sample_{name}'] = (time.perf_counter() - t0) * 1e3 / len(out)
        plans[name], checks[name] = plan, out
        bad = [o for o in out if not o['ok']]
        r[f'check_infeasible_{name}'] = len(bad); r[f'check_samples_{name}'] = len(out)
        r[f'check_reasons_{name}'] = sorted({o['reason'] for o in bad})
        r[f'check_min_s_{name}_N'] = float(min(o['s'] for o in out)); r[f'check_min_margin_{name}_m'] = float(min(o['margin'] for o in out))
        r[f'check_mu_used_max_{name}'] = float(max(o['mu_used'] for o in out))
        r[f'check_mu_used_p95_{name}'] = float(np.percentile([o['mu_used'] for o in out], 95))
        r[f'plan_duration_s_{name}'] = plan.duration; r[f'footholds_{name}'] = len(plan.footholds)
        xy = np.array([h[1][:2] for h in plan.footholds]); z = np.array([h[1][2] for h in plan.footholds])
        de = true_edge_distance(boxes, xy); td = P12.true_height(boxes, xy) + FOOT_R - z
        r[f'foot_on_edge_frac_selected_{name}' if name != 'nominal' else 'foot_on_edge_frac_nominal'] = float(np.mean(de < FOOT_R))
        r[f'foot_edge_dist_median_{name}_m'] = float(np.median(de))
        r[f'touchdown_err_p95_{name}_m'] = float(np.percentile(np.abs(td), 95)); r[f'touchdown_err_max_{name}_m'] = float(np.abs(td).max())
        plans[name].de, plans[name].td = de, td
        k = int(np.argmax(np.abs(td))); ij = P.cell_of(xy[k], res, org)
        r[f'touchdown_err_max_{name}_at'] = dict(xy=xy[k].tolist(), map_h=float(H[tuple(ij)]), true_h=float(Hc[tuple(ij)]))
    # the contact LP against the support polygon on flat ground: s* > 0 iff the CoM projection is inside the stance triangle
    rng = np.random.default_rng(5); agree, resid = [], []
    for _ in range(300):
        Pf = np.c_[nominal[:, :2] + rng.normal(0, 0.03, (4, 2)), np.zeros(4)]; idx = rng.choice(4, 3, replace=False)
        c = np.r_[rng.uniform([-0.15, -0.12], [0.15, 0.12]), 0.27]
        s_, f, _ = P.contact_lp(Pf[idx], np.tile([0, 0, 1.0], (3, 1)), c, np.zeros(3), mass, B.MU_FOOT)
        mg = P.support_margin(c[:2], P.ccw(Pf[idx, :2]))
        if abs(mg) > 1e-4:
            agree.append((s_ > 0) == (mg > 0))
        if f is not None:
            resid.append(max(np.abs(f.sum(0) - [0, 0, mass * 9.81]).max(),
                             np.abs(sum(np.cross(Pf[i] - c, f[k]) for k, i in enumerate(idx))).max()))
    r['lp_vs_polygon_agree'] = float(np.mean(agree)); r['lp_vs_polygon_n'] = len(agree)
    r['lp_wrench_residual_max_N'] = float(max(resid))
    r['stage2_active_set_failures'] = len(P.STAGE2_FAIL)
    # physics: the checker against MuJoCo, flat stretch x 0.6 -> 1.4, CoM margin +3 / 0 / -3 cm
    m, d = terrain_model(boxes); ph = {}
    H, cost, info = maps['true']
    for mg in (0.03, 0.0, -0.03):
        plan = P.crawl_plan(H, res, org, nominal, X0_CRAWL, 1.4, step=STEP, cost=cost, com_b=com_b, feet0=feet0, legs=legs, margin=mg)
        out, _ = P.check_plan(plan, legs, sim.Q_STAND, com_fn, normal_from(info, res, org), mass, B.MU_FOOT, B.TAU_MAX[:3], H, res,
                              org, FOOT_R)
        rp = replay(m, d, plan, out, legs, X0_CRAWL, 0.0)
        ph[mg] = rp
        r[f'margin_{mg:+.2f}'] = dict(check_infeasible=sum(not o['ok'] for o in out), check_min_margin_m=min(o['margin'] for o in out),
                                      physics_tilt_max_deg=rp['tilt_max_deg'], physics_xy_err_max_m=rp['xy_err_max'], fell=int(rp['fell']))
    pred = [r[f'margin_{mg:+.2f}']['check_infeasible'] > 0 for mg in (0.03, 0.0, -0.03)]
    real = [r[f'margin_{mg:+.2f}']['physics_tilt_max_deg'] > 5 or r[f'margin_{mg:+.2f}']['physics_xy_err_max_m'] > 0.05 for mg in (0.03, 0.0, -0.03)]
    r['checker_vs_physics_agree'] = float(np.mean([a == b for a, b in zip(pred, real)]))
    # physics: block field x 0.6 -> 2.4, swing foot to the world foothold (measured base) against open loop (planned base)
    plan = P.crawl_plan(H, res, org, nominal, X0_CRAWL, 2.4, step=STEP, cost=cost, com_b=com_b, feet0=feet0, legs=legs)
    out, _ = P.check_plan(plan, legs, sim.Q_STAND, com_fn, normal_from(info, res, org), mass, B.MU_FOOT, B.TAU_MAX[:3], H, res, org,
                          FOOT_R)
    for ws in (True, False):
        rp = replay(m, d, plan, out, legs, X0_CRAWL, 0.0, world_swing=ws); key = 'world' if ws else 'openloop'
        fe = np.array([np.linalg.norm((x['feet'] - x['feet_plan'])[:, :2], axis=1)[x['stance']].max() for x in rp['log']])
        ph[key] = rp
        r[f'blockfield_{key}'] = dict(fell=int(rp['fell']), tilt_max_deg=rp['tilt_max_deg'], xy_err_max_m=rp['xy_err_max'],
                                      stance_foot_xy_err_p95_m=float(np.percentile(fe, 95)))
        rp['foot_err'] = fe
    # physics: the slope x 3.8 -> 5.0, stage-1 (vertex) forces with vertical normals against stage-2 forces with map normals
    h38 = float(P12.true_height(boxes, np.array([[3.8, 0.0]]))[0])
    f38 = np.c_[nominal[:, :2] + [3.8, 0], P12.true_height(boxes, nominal[:, :2] + [3.8, 0]) + FOOT_R]
    plan = P.crawl_plan(H, res, org, nominal, 3.8, 5.0, step=STEP, cost=cost, com_b=com_b, feet0=f38, legs=legs)
    for key, nf, st2 in (('vertex', lambda p_: np.array([0, 0, 1.0]), False), ('qp', normal_from(info, res, org), True)):
        out, _ = P.check_plan(plan, legs, sim.Q_STAND, com_fn, nf, mass, B.MU_FOOT, B.TAU_MAX[:3], H, res, org, FOOT_R, stage2=st2)
        rp = replay(m, d, plan, out, legs, 3.8, h38); ph[f'slope_{key}'] = rp
        r[f'slope_{key}'] = dict(xy_err_max_m=rp['xy_err_max'], final_xy_err_m=rp['final_xy_err'], tilt_max_deg=rp['tilt_max_deg'],
                                 mu_used_max=float(max(o['mu_used'] for o in out)),
                                 mu_used_median=float(np.median([o['mu_used'] for o in out])))
    # the crawl without the body-height search and with the full terrain pitch: what the checker catches
    plan = P.crawl_plan(H, res, org, nominal, X0_CRAWL, X1_CRAWL, step=STEP, cost=cost, com_b=com_b, feet0=feet0, pitch_gain=1.0)
    out, _ = P.check_plan(plan, legs, sim.Q_STAND, com_fn, normal_from(info, res, org), mass, B.MU_FOOT, B.TAU_MAX[:3], H, res, org,
                          FOOT_R)
    bad = [o for o in out if not o['ok']]
    r['naive_body'] = dict(infeasible=len(bad), reasons=sorted({o['reason'] for o in bad}),
                           plan_x_first=float(bad[0]['base'][0]) if bad else float('nan'),
                           pitch_max_deg=float(np.degrees(max(abs(o['pitch']) for o in out))))
    # the check fed back into the planner (planning.plan_until_feasible): (a) the flat stretch from a shift margin of -3 cm,
    # replayed in MuJoCo; (b) the whole course on the estimated map from the naive body (no height search, full pitch)
    loops = {}
    for key, mp, x1, prm in (('flat', 'true', 1.4, dict(margin=-0.03, pitch_gain=0.5, search=True, clr=0.05)),
                             ('course_est', 'est', X1_CRAWL, dict(margin=0.03, pitch_gain=1.0, search=False, clr=0.05))):
        Hm, cm, im = maps[mp]

        def plan_fn(margin, pitch_gain, search, clr, Hm=Hm, cm=cm, x1=x1):
            return P.crawl_plan(Hm, res, org, nominal, X0_CRAWL, x1, step=STEP, cost=cm, com_b=com_b, feet0=feet0,
                                legs=legs if search else None, margin=margin, pitch_gain=pitch_gain, clr=clr)

        def check_fn(plan, Hm=Hm, im=im):
            return P.check_plan(plan, legs, sim.Q_STAND, com_fn, normal_from(im, res, org), mass, B.MU_FOOT, B.TAU_MAX[:3],
                                Hm, res, org, FOOT_R)
        t0 = time.perf_counter(); plan, out, log = P.plan_until_feasible(plan_fn, check_fn, prm)
        loops[key] = (plan, out)
        r[f'replan_loop_{key}'] = dict(iterations=len(log), log=log, wall_s=time.perf_counter() - t0, feasible=int(not log[-1]['failure']))
    r['replan_loop_course_est']['equals_default_plan'] = int(np.allclose([h[1] for h in loops['course_est'][0].footholds],
                                                                         [h[1] for h in plans['est'].footholds]))
    rp = replay(m, d, *loops['flat'], legs, X0_CRAWL, 0.0); ph['loop_flat'] = rp
    r['replan_loop_flat'].update(physics_tilt_max_deg=rp['tilt_max_deg'], physics_xy_err_max_m=rp['xy_err_max'], fell=int(rp['fell']))
    r['replan_loop_feasible'] = int(all(r[f'replan_loop_{k}']['feasible'] for k in loops))
    # physics: the full course, plans on the true and on the estimated map
    for name in ('true', 'est'):
        rec = None
        if media and name == 'true':
            rec = Rec(m, MEDIA / 'crawl_course.mp4', width=960, height=540, fps=25, distance=2.0, azimuth=120, elevation=-22)
            rec.speed = (plans[name].duration + 1.5) / 22.0
            pl = plans[name]
            rec.overlay = lambda scn, pl=pl: [add_geom(scn, mujoco.mjtGeom.mjGEOM_SPHERE, [0.012, 0, 0], h[1] - [0, 0, 0.008],
                                                       [0.86, 0.6, 0.1, 1]) for h in pl.footholds]
        with render_lock() if rec is not None else contextlib.nullcontext():
            rp = replay(m, d, plans[name], checks[name], legs, X0_CRAWL, 0.0, rec)
            if rec is not None and rec.ok:
                r['media_crawl_bytes'] = rec.close().stat().st_size
                rec.cam.distance, rec.cam.azimuth, rec.cam.elevation = 2.4, 125, -25
                rec.still(d, MEDIA / 'crawl_course.png')
        ph[name] = rp
        r[f'replay_{name}_ok'] = int(not rp['fell'] and rp['final_xy_err'] < 0.10)
        r[f'replay_{name}_xy_err_max_m'] = rp['xy_err_max']; r[f'replay_{name}_tilt_max_deg'] = rp['tilt_max_deg']
        r[f'replay_{name}_z_err_median_m'] = rp['z_err_median']; r[f'replay_{name}_final_xy_err_m'] = rp['final_xy_err']
        r[f'replay_{name}_fell'] = int(rp['fell'])
        if rp['fell']:
            k = int(np.argmax(np.maximum(np.abs(rp['roll']), np.abs(rp['pitch_err'])) > 10))
            r[f'replay_{name}_fail_t_s'] = float(rp['t'][k]); r[f'replay_{name}_fail_plan_x_m'] = float(rp['b'][k, 0])
    return r, dict(maps=maps, plans=plans, checks=checks, ph=ph, X=X, Y=Y, res=res, org=org, boxes=boxes, Hc=Hc, He=He,
                   nominal=nominal, legs=legs, m=m, d=d)


# ---- video: the Go2 in the arena, posed along the DWA run ---------------------------------------------------------------

def arena_model(box):
    """Go2 scene with the arena walls, boxes and pillars from make_arena (visual only: the robot is posed, not simulated) and the
    unknown obstacle `box` = (centre, half x, half y) drawn darker."""
    s = mujoco.MjSpec.from_file(require_model(scene=True)); grey, dark = [0.80, 0.80, 0.78, 1], [0.35, 0.38, 0.42, 1]
    add = lambda name, **kw: s.worldbody.add_geom(name=name, contype=0, conaffinity=0, **kw)   # noqa: E731
    for i, (x, y, sx, sy) in enumerate(make_arena.WALLS):
        add(f'wall{i}', type=mujoco.mjtGeom.mjGEOM_BOX, pos=[x, y, 0.3], size=[sx / 2, sy / 2, 0.3], rgba=grey)
    for i, b in enumerate(make_arena.BOXES):
        add(f'box{i}', type=mujoco.mjtGeom.mjGEOM_BOX, pos=[b[0], b[1], b[4] / 2], size=[b[2] / 2, b[3] / 2, b[4] / 2], rgba=grey)
    for i, c in enumerate(make_arena.CYLS):
        add(f'cyl{i}', type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=[c[0], c[1], c[3] / 2], size=[c[2], c[3] / 2, 0], rgba=grey)
    if box is not None:
        c, hx, hy = box
        add('unknown', type=mujoco.mjtGeom.mjGEOM_BOX, pos=[c[0], c[1], 0.3], size=[hx, hy, 0.3], rgba=dark)
    m = s.compile(); m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    return m, mujoco.MjData(m)


def trot_qpos(X, dt, t, nominal, legs, Tg=0.5, lift=0.06, z=0.275):
    """Kinematic trot along a planar trajectory X (k, 3) sampled every dt: diagonal pairs alternate; a stance foot stays at the
    hip's nominal point at mid-stance, a swing foot moves to the next one on a min-jerk path with a sine lift. Joints by
    closed-form IK. For the video only; no dynamics."""
    k = np.clip(np.arange(len(X)), 0, None); yaw = np.unwrap(X[:, 2])

    def pose(tt):
        u = np.clip(tt / dt, 0, len(X) - 1)
        return np.array([np.interp(u, k, X[:, 0]), np.interp(u, k, X[:, 1]), np.interp(u, k, yaw)])

    def foot_at(i, tt):
        p = pose(tt); c, s = np.cos(p[2]), np.sin(p[2]); return p[:2] + np.array([[c, -s], [s, c]]) @ nominal[i, :2]
    b = pose(t); c, s = np.cos(b[2]), np.sin(b[2]); Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    q = sim.Q_STAND.copy()
    for i, L in enumerate(legs):
        ph = 0.0 if i in (0, 3) else Tg / 2; u = (t + ph) / Tg; n = np.floor(u); sfr = u - n; a = n * Tg - ph
        if sfr < 0.5:
            f, h = foot_at(i, a + Tg / 4), 0.0
        else:
            sg = (sfr - 0.5) / 0.5; m_ = P.min_jerk(sg)[0]
            f = foot_at(i, a + Tg / 4) + m_ * (foot_at(i, a + 1.25 * Tg) - foot_at(i, a + Tg / 4)); h = lift * np.sin(np.pi * sg)
        sols = L.ik_closed_form(Rz.T @ (np.r_[f, FOOT_R - 0.013 + h] - np.r_[b[:2], z]))
        if len(sols):
            q[3 * i:3 * i + 3] = sols[np.argmin(np.abs(sols - sim.Q_STAND[3 * i:3 * i + 3]).sum(1))]
    quat = np.r_[np.cos(b[2] / 2), 0, 0, np.sin(b[2] / 2)]
    return np.r_[b[:2], z, quat, q]


def video_arena(I, legs, nominal):
    o = I['logs'][('wall', 'dwa_replan')]; box = I['S']['wall']['box']
    m, d = arena_model(box)
    rec = Rec(m, MEDIA / 'arena_dwa.mp4', width=960, height=540, fps=25, distance=5.5, azimuth=200, elevation=-55)
    if not rec.ok:
        return None
    speed = max(1.0, (o['t'] + 1) / 20.0); rec.speed = speed
    first, last, X = I['path'], o['path'], o['X']

    def overlay(scn):
        for q in first[::3]:
            add_geom(scn, mujoco.mjtGeom.mjGEOM_SPHERE, [0.03, 0, 0], [q[0], q[1], 0.02], [0.79, 0.52, 0.06, 0.6])
        for q in last[::3]:
            add_geom(scn, mujoco.mjtGeom.mjGEOM_SPHERE, [0.03, 0, 0], [q[0], q[1], 0.02], [0.79, 0.52, 0.06, 1])
        n = int(min(state['t'] / 0.1, len(X) - 1))
        for q in X[:n + 1:4]:
            add_geom(scn, mujoco.mjtGeom.mjGEOM_SPHERE, [0.025, 0, 0], [q[0], q[1], 0.04], [0.48, 0.51, 0.57, 1])
    state = dict(t=0.0); rec.overlay = overlay
    for f in range(int((o['t'] + 1.0) / speed * 25)):
        state['t'] = f / 25 * speed; d.qpos[:] = trot_qpos(X, 0.1, state['t'], nominal, legs); d.time = state['t']
        mujoco.mj_forward(m, d); rec(m, d)
    path = rec.close()
    rec.cam.distance, rec.cam.elevation = 9.0, -70
    rec.still(d, MEDIA / 'arena_dwa.png')
    return path


# ---- figures --------------------------------------------------------------------------------------------------------------

def fig_diagram():
    fig, ax = figstyle.diagram(9.6, 3.4, (0, 9.6), (0, 3.4))
    rows = [(2.35, [('occupancy map\narena.pgm', ''), ('EDT + inflation\ncostmap', ''), ('A* / Dijkstra\nglobal path', ''),
                     ('DWA\nfootprint check', ''), ('(v, ω)\nto the gait', '')]),
            (0.55, [('elevation map\nmodule 12', ''), ('foothold cost\nslope, rough., edge', ''), ('crawl plan\nshift, swing', ''),
                     ('kinodynamic check\nIK, contact LP, swing', ''), ('MuJoCo replay\njoint PD + ff', '')])]
    for y, items in rows:
        for k, (t, _) in enumerate(items):
            figstyle.box(ax, (0.15 + 1.9 * k, y), 1.6, 0.75, t, fontsize=8)
            if k:
                figstyle.arrow(ax, (0.15 + 1.9 * k - 0.3, y + 0.375), (0.15 + 1.9 * k, y + 0.375))
    figstyle.label(ax, (0.15, 3.25), 'navigation on a 2-D grid (fundamental, intermediate)', fontsize=9, color=C['muted'])
    figstyle.label(ax, (0.15, 1.45), 'where to put each foot (advanced)', fontsize=9, color=C['muted'])
    # feedback that exists in the code: drive() backs up and replans A* when stuck; plan_until_feasible() changes the crawl's
    # margin, body-height search or pitch gain when the check fails, and plans again
    for (x0, y0), (x1, y1), txt in (((6.65, 2.35), (4.75, 2.35), 'stuck: back up, replan'),
                                    ((6.65, 0.55), (4.75, 0.55), 'fails: adjust, replan')):
        ax.annotate('', xy=(x1, y1), xytext=(x0, y0), arrowprops=dict(arrowstyle='-|>', color=C['bad'], lw=1.1, shrinkA=0, shrinkB=0,
                                                                     mutation_scale=10, connectionstyle='arc3,rad=-0.45'))
        ax.text((x0 + x1) / 2, y0 - 0.5, txt, color=C['bad'], ha='center', va='center', fontsize=8)
    figstyle.save(fig, FIG / 'method_diagram')


def fig_global(F):
    occ, res, org, cost = F['occ'], F['res'], F['org'], F['cost']
    ext = [org[0], org[0] + occ.shape[0] * res, org[1], org[1] + occ.shape[1] * res]
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.9), sharey=True)
    for ax, name, title in zip(axs, ('dijkstra', 'astar', 'wastar5'), ('Dijkstra (w = 0)', 'A* (w = 1)', 'weighted A* (w = 5)')):
        rr = F['runs'][name]
        img = np.where(np.isinf(cost), 1.0, 0.0) * 0.8 + np.where(np.isinf(cost), 0, np.minimum(cost, 1)) * 0.35
        ax.imshow(img.T, origin='lower', extent=ext, cmap='Greys', vmin=0, vmax=1)
        ax.imshow(np.ma.masked_where(~rr['closed'], rr['closed']).T, origin='lower', extent=ext, cmap='Blues', alpha=0.35, vmin=0, vmax=1.5)
        ax.imshow(np.ma.masked_where(~occ, occ).T, origin='lower', extent=ext, cmap='Greys', vmin=0, vmax=1)
        xy = P.centre_of(rr['path'], res, org); ax.plot(*xy.T, color=C['plan'], lw=1.6)
        ax.plot(*A_XY, 'o', color=C['ink'], ms=4); ax.plot(*B_XY, 's', color=C['ink'], ms=4)
        ax.set_title(f"{title}: cost {rr['cost']:.2f}, {rr['expanded']} expanded", fontsize=9)
        ax.set_xlabel('x (m)'); ax.set_xlim(-6.3, 6.3); ax.set_ylim(-5.3, 5.3); ax.set_aspect('equal')
    axs[0].set_ylabel('y (m)')
    figstyle.save(fig, FIG / 'global_search')


def fig_search(R):
    fig, axs = plt.subplots(1, 3, figsize=(11, 3.2))
    sw = R['alpha_sweep']; als = list(sw)
    names = ['dijkstra', 'astar', 'wastar1.5', 'wastar2', 'wastar5']; ab = R['AB']
    axs[0].bar(range(5), [ab[n]['expanded'] for n in names], color=[C['gt'], C['est'], C['est2'], C['est2'], C['est2']])
    axs[0].set_xticks(range(5), ['Dijkstra', 'A*', 'wA* 1.5', 'wA* 2', 'wA* 5'], fontsize=8); axs[0].set_ylabel('cells expanded, A to B')
    axs[1].bar(range(5), [ab[n]['cost'] / ab['dijkstra']['cost'] for n in names], color=[C['gt'], C['est'], C['est2'], C['est2'], C['est2']])
    axs[1].set_xticks(range(5), ['Dijkstra', 'A*', 'wA* 1.5', 'wA* 2', 'wA* 5'], fontsize=8); axs[1].set_ylabel('path cost / optimal')
    axs[1].set_ylim(0.95, 1.12)
    axs[2].plot([sw[a]['length_m'] for a in als], [sw[a]['min_clear_m'] for a in als], 'o-', color=C['plan'])
    for a in als:
        axs[2].annotate(f'α = {float(a):g}', (sw[a]['length_m'], sw[a]['min_clear_m']), xytext=(5, -10), textcoords='offset points', fontsize=8)
    axs[2].set_xlabel('path length (m)'); axs[2].set_ylabel('smallest centre clearance (m)')
    figstyle.save(fig, FIG / 'search_comparison')


def fig_local(F, I):
    occ, res, org = F['occ'], F['res'], F['org']; ext = [org[0], org[0] + occ.shape[0] * res, org[1], org[1] + occ.shape[1] * res]
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.9), sharey=True)
    for ax, sc in zip(axs, ('free', 'box', 'wall')):
        M = I['S'][sc]
        ax.imshow(np.ma.masked_where(~M['occ'], M['occ']).T, origin='lower', extent=ext, cmap='Greys', vmin=0, vmax=1.2)
        if M['box'] is not None:
            c, hx, hy = M['box']; ax.add_patch(plt.Rectangle((c[0] - hx, c[1] - hy), 2 * hx, 2 * hy, fc=C['muted'], ec='none'))
        ax.plot(*I['path'].T, '--', color=C['plan'], lw=1, label='global path (prior map)')
        for name, col, lab in (('pp', C['bad'], 'pure pursuit'), ('dwa', C['est2'], 'DWA'), ('dwa_replan', C['est'], 'DWA + recovery')):
            o = I['logs'][(sc, name)]; ax.plot(*o['X'][:, :2].T, color=col, lw=1.3, label=lab)
            if o['collided']:
                ax.plot(*o['X'][-1, :2], 'x', color=C['bad'], ms=8, mew=2)
        ax.set_title({'free': 'prior map only', 'box': 'unknown 0.6 m box', 'wall': 'unknown wall closes the gap'}[sc], fontsize=9)
        ax.set_xlim(-6.3, 6.3); ax.set_ylim(-5.3, 5.3); ax.set_aspect('equal'); ax.set_xlabel('x (m)')
    axs[0].set_ylabel('y (m)'); axs[0].legend(fontsize=7, loc='lower right')
    figstyle.save(fig, FIG / 'local_planner')


def fig_clearance(F, I):
    """Footprint clearance along the box and wall runs: the planner's lookup against the exact rectangle distance, with the
    planner margin at 5 cm (no pad) and at 5 + 2 cm."""
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.4), sharey=True)
    for ax, (sc, name) in zip(axs, (('box', 'dwa'), ('wall', 'dwa_replan'))):
        M = I['S'][sc]; fp = I['fp']
        for key, ls, lab in ((name + '_nopad', '--', f'margin {100 * MARGIN:.0f} cm'), (name, '-', f'margin {100 * DWA_MARGIN:.0f} cm')):
            o = I['logs'][(sc, key)]; t = np.arange(len(o['X'])) * 0.1
            look = P.footprint_clearance(o['X'], fp, M['clr'], F['org'], F['res'])
            ax.plot(t, look * 100, ls, color=C['est'], lw=1.0, label=f'lookup, {lab}')
            ax.plot(t, o['clearance'] * 100, ls, color=C['gt'], lw=1.2, label=f'exact, {lab}')
            k = int(np.argmin(o['clearance'])); ax.plot(t[k], o['clearance'][k] * 100, 'o', color=C['bad'] if o['clearance'][k] < MARGIN else C['good'], ms=5)
        ax.axhline(100 * MARGIN, color=C['bad'], lw=0.8); ax.set_ylim(0, 30); ax.set_xlabel('t (s)')
        ax.set_title({'box': 'unknown box, DWA', 'wall': 'unknown wall, DWA + recovery'}[sc], fontsize=9)
    axs[0].set_ylabel('footprint clearance (cm)'); axs[0].legend(fontsize=7, loc='upper right')
    figstyle.save(fig, FIG / 'clearance_exact')


def fig_dwa_window(F, I):
    """One decision of the recorded DWA run in the box world, taken before the box: the first step whose base centre is within
    1.2 m of the box. Every candidate's rollout, admissible or not, the run's own carrot and the command it chose (recomputed
    from the logged velocity and carrot, and asserted equal to the logged command)."""
    res, org = F['res'], F['org']; M = I['S']['box']; o = I['logs'][('box', 'dwa')]
    cc, hx, hy = M['box']; dx = np.abs(o['X'][:, :2] - cc)
    gap = np.hypot(np.maximum(dx[:, 0] - hx, 0), np.maximum(dx[:, 1] - hy, 0))      # base centre to the box surface
    k = int(np.argmax(gap[:-1] <= 1.2)); assert k < int(np.argmin(gap)), 'the decision must come before the closest approach'
    pose, vel, carrot = o['X'][k], tuple(o['U'][k - 1]) if k else (0.0, 0.0), o['carrot'][k]
    p = P.DWA(L=FP_L, W=FP_W, margin=DWA_MARGIN); fp = p.footprint()
    v, w, info = P.dwa(pose, vel, carrot, M['clr'], org, res, p, fp)
    assert np.allclose((v, w), o['U'][k]), 'recomputed decision differs from the logged one'
    V = np.linspace(max(p.v_min, vel[0] - p.a_v * p.dt), min(p.v_max, vel[0] + p.a_v * p.dt), p.nv)
    W = np.linspace(max(-p.w_max, vel[1] - p.a_w * p.dt), min(p.w_max, vel[1] + p.a_w * p.dt), p.nw)
    V, W = [a.ravel() for a in np.meshgrid(V, W, indexing='ij')]
    t = np.arange(1, round(p.T / p.dt) + 1) * p.dt; Rr = P.unicycle(pose, V, W, t)
    ok = P.footprint_clearance(Rr, fp, M['clr'], org, res).min(1) > p.margin
    assert ok.sum() == info['admissible']
    fig, ax = plt.subplots(figsize=(6, 4.6)); occ = M['occ']
    ext = [org[0], org[0] + occ.shape[0] * res, org[1], org[1] + occ.shape[1] * res]
    ax.imshow(np.ma.masked_where(~occ, occ).T, origin='lower', extent=ext, cmap='Greys', vmin=0, vmax=1.2)
    ax.add_patch(plt.Rectangle((cc[0] - hx, cc[1] - hy), 2 * hx, 2 * hy, fc=C['muted'], ec='none'))
    ax.plot(*I['path'].T, '--', color=C['plan'], lw=1, label='global path (prior map)')
    for R_, a in zip(Rr, ok):
        ax.plot(R_[:, 0], R_[:, 1], color=C['good'] if a else C['bad'], lw=0.6, alpha=0.6)
    ax.plot(info['traj'][:, 0], info['traj'][:, 1], color=C['est'], lw=2.2, label=f'chosen v = {v:.2f} m/s, ω = {w:.2f} rad/s')
    cs, sn = np.cos(pose[2]), np.sin(pose[2]); corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1], [-1, -1]]) * [FP_L / 2, FP_W / 2]
    ax.plot(*(pose[:2] + corners @ np.array([[cs, sn], [-sn, cs]])).T, color=C['ink'], lw=1)
    ax.plot(*carrot, '*', color=C['plan'], ms=12, mec=C['ink'], mew=0.5, label='carrot of this step', zorder=5)
    ax.plot([], [], color=C['good'], label=f'admissible ({ok.sum()} of {len(ok)})')
    ax.plot([], [], color=C['bad'], label=f'looked-up clearance ≤ {100 * p.margin:.0f} cm')
    lo = np.minimum(pose[:2], carrot) - 0.6; hi = np.maximum(pose[:2], carrot) + 0.6
    lo, hi = np.minimum(lo, cc - [hx, hy] - 0.2), np.maximum(hi, cc + [hx, hy] + 0.2)
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_aspect('equal')
    ax.set_title(f'step {k} (t = {k * p.dt:.1f} s), base {gap[k]:.2f} m from the box', fontsize=9)
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.legend(fontsize=7, loc='best')
    figstyle.save(fig, FIG / 'dwa_window')
    return dict(step=k, gap_m=float(gap[k]), v=v, w=w, admissible=int(ok.sum()), n=len(ok))


def fig_footholds(A):
    X, Y = A['X'], A['Y']; res = A['res']; ext = [X[0, 0] - res / 2, X[-1, 0] + res / 2, Y[0, 0] - res / 2, Y[0, -1] + res / 2]
    fig, axs = plt.subplots(3, 1, figsize=(11, 6.6), sharex=True)
    He = A['He']; ax = axs[0]
    im = ax.imshow(He.T, origin='lower', extent=ext, cmap='viridis', aspect='auto'); fig.colorbar(im, ax=ax, label='height (m)', pad=0.01)
    ax.set_title('module 12 fused elevation map (white: never observed)', fontsize=9)
    for ax, name in zip(axs[1:], ('true', 'est')):
        cost = A['maps'][name][1]; cimg = np.where(np.isfinite(cost), np.minimum(cost, 2), np.nan)
        im = ax.imshow(cimg.T, origin='lower', extent=ext, cmap='Greys', vmin=0, vmax=2.5, aspect='auto')
        fig.colorbar(im, ax=ax, label='foothold cost', pad=0.01)
        pl = A['plans'][name]; xy = np.array([h[1][:2] for h in pl.footholds]); nom = np.array([h[2][:2] for h in pl.footholds])
        ax.plot(*nom.T, '+', color=C['gt'], ms=5, label='nominal')
        bad = pl.de < FOOT_R
        ax.plot(*xy[~bad].T, 'o', color=C['plan'], ms=3.5, label='selected')
        ax.plot(*xy[bad].T, 'o', mfc='none', color=C['bad'], ms=7, label='selected, on a true edge')
        ax.set_title(f'foothold cost on the {"true height grid" if name == "true" else "estimated map"} '
                     f'(blank: invalid or unknown)', fontsize=9)
        ax.set_ylim(-0.5, 0.5); ax.legend(fontsize=7, loc='upper right', ncol=3)
    axs[0].set_ylim(-0.5, 0.5)
    for ax in axs:
        ax.set_ylabel('y (m)')
    axs[-1].set_xlabel('x (m)')
    figstyle.save(fig, FIG / 'footholds')


def fig_check(A):
    out = A['checks']['est']; t = np.array([o['t'] for o in out]); pl = A['plans']['est']
    fig, axs = plt.subplots(4, 1, figsize=(10, 7), sharex=True)
    axs[0].plot(t, [o['base'][2] for o in out], color=C['plan']); axs[0].set_ylabel('base z (m)')
    ax2 = axs[0].twinx(); ax2.plot(t, np.degrees([o['pitch'] for o in out]), color=C['est2'], lw=0.8); ax2.set_ylabel('pitch (°)', color=C['est2'])
    axs[1].plot(t, [o['margin'] for o in out], color=C['est']); axs[1].axhline(0, color=C['bad'], lw=0.8)
    axs[1].set_ylabel('CoM margin (m)')
    axs[2].plot(t, [o['s'] for o in out], color=C['est']); axs[2].axhline(0, color=C['bad'], lw=0.8); axs[2].set_ylabel('LP s* (N)')
    axs[3].plot(t, [o['mu_used'] for o in out], color=C['est']); axs[3].axhline(B.MU_FOOT, color=C['bad'], lw=0.8, ls='--')
    axs[3].axhline(B.MU_FOOT / np.sqrt(2), color=C['muted'], lw=0.6, ls=':')
    axs[3].set_ylabel('friction ratio'); axs[3].set_xlabel('plan time (s)')
    for ax in axs:
        for ph in pl.phases:
            if ph['kind'] == 'swing' and ph['leg'] == 2:
                ax.axvspan(ph['t0'], ph['t0'] + ph['T'], color=C['fill'], lw=0)
    figstyle.save(fig, FIG / 'crawl_check')


def fig_physics(A, R):
    ph = A['ph']; fig, axs = plt.subplots(1, 3, figsize=(12, 3.3))
    for mg, col in ((0.03, C['good']), (0.0, C['plan']), (-0.03, C['bad'])):
        rp = ph[mg]; axs[0].plot(rp['t'], rp['roll'], color=col, label=f'margin {100 * mg:+.0f} cm, check: '
                                                                         f"{R[f'margin_{mg:+.2f}']['check_infeasible']} infeasible")
    axs[0].set_xlabel('t (s)'); axs[0].set_ylabel('base roll (°)'); axs[0].legend(fontsize=7)
    for key, col, lab in (('world', C['est'], 'swing to world foothold'), ('openloop', C['bad'], 'swing relative to planned base')):
        rp = ph[key]; axs[1].plot(rp['t'], rp['foot_err'] * 100, color=col, lw=0.9, label=lab)
    axs[1].set_xlabel('t (s)'); axs[1].set_ylabel('worst stance foot off plan, xy (cm)'); axs[1].legend(fontsize=7); axs[1].set_ylim(0, 10)
    for name, col in (('true', C['gt']), ('est', C['est'])):
        rp = ph[name]; axs[2].plot(rp['b'][:, 0], np.hypot(*rp['e'][:, :2].T) * 100, color=col, label=f'plan on {name} map')
    axs[2].set_xlabel('planned base x (m)'); axs[2].set_ylabel('base xy error (cm)'); axs[2].legend(fontsize=7)
    axs[2].set_ylim(0, 30)
    for x0, lab, yt in ((1.4, 'blocks', 28), (2.7, 'stairs', 28), (3.6, 'platform', 25), (4.0, 'slope', 28)):
        axs[2].axvline(x0, color=C['grid'], lw=0.8); axs[2].text(x0 + 0.03, yt, lab, fontsize=7, color=C['muted'], va='top')
    figstyle.save(fig, FIG / 'physics_replay')


def fig_touchdown(A):
    fig, ax = plt.subplots(figsize=(10, 3))
    for name, col in (('true', C['gt']), ('est', C['est'])):
        pl = A['plans'][name]; x = np.array([h[1][0] for h in pl.footholds])
        ax.plot(x, pl.td * 100, 'o', color=col, ms=3.5, label=f'plan on the {name} map')
    ax.axhline(0, color=C['ink'], lw=0.6)
    ax.set_xlabel('foothold x (m)'); ax.set_ylabel('true surface − planned (cm)'); ax.legend(fontsize=8)
    for x0 in (1.4, 2.7, 3.0, 3.3, 3.6, 4.0):
        ax.axvline(x0, color=C['grid'], lw=0.8)
    figstyle.save(fig, FIG / 'touchdown_error')


# ---- main -----------------------------------------------------------------------------------------------------------------

def main(media=True, cache=None):
    """cache: a pickle path; if it exists the experiments are loaded from it (figures only), otherwise it is written after them."""
    import pickle
    t_all = time.time()
    if cache and pathlib.Path(cache).exists():
        res, F, I, A = pickle.loads(pathlib.Path(cache).read_bytes())
    else:
        res = {}; load = [os.getloadavg()[0]]                   # 1-min load average: start and after each stage
        r, F = fundamental(); res.update(r); load.append(os.getloadavg()[0]); print(f'fundamental done {time.time() - t_all:.0f} s', flush=True)
        r, I = intermediate(F); res.update(r); load.append(os.getloadavg()[0]); print(f'intermediate done {time.time() - t_all:.0f} s', flush=True)
        r, A = advanced(media); res.update(r); load.append(os.getloadavg()[0]); print(f'advanced done {time.time() - t_all:.0f} s', flush=True)
        res['load_avg_1min'] = load
        if media:
            with render_lock():
                p = video_arena(I, A['legs'], A['nominal'])
            if p is not None:
                res['media_arena_bytes'] = p.stat().st_size
        res['wall_time_s'] = time.time() - t_all
        res['checks'] = {k: check(k, res[k]) for k in ACCEPT if k in res}
        res['passed'] = int(sum(res['checks'].values())); res['total'] = len(res['checks'])
        if cache:
            pathlib.Path(cache).write_bytes(pickle.dumps((res, F, I, {k: v for k, v in A.items() if k not in ('m', 'd')})))
    fig_diagram(); fig_global(F); fig_search(res); fig_local(F, I); res['dwa_window_fig'] = fig_dwa_window(F, I); fig_clearance(F, I); fig_footholds(A); fig_check(A)
    fig_physics(A, res); fig_touchdown(A)
    (HERE / 'results.json').write_text(json.dumps(res, indent=1, default=lambda x: x.tolist() if hasattr(x, 'tolist') else float(x)))
    for k, ok in res['checks'].items():
        print(f"{'PASS' if ok else 'MISS'}  {k:40s} {res[k]:.4g}   ({ACCEPT[k][0]} {ACCEPT[k][1]})")
    print(f"{res['passed']} of {res['total']} checks pass; wall {res['wall_time_s']:.0f} s")
    return res


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--no-media', action='store_true')
    ap.add_argument('--cache', help='pickle of the experiment results: load it if present (figures only), else write it')
    warnings.filterwarnings('ignore', category=RuntimeWarning)
    a = ap.parse_args()
    main(media=not a.no_media, cache=a.cache)
