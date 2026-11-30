#!/usr/bin/env python3
"""Experiment for module 13, all three levels.
  fundamental: SE(2) algebra and edge Jacobians against finite differences; scan-to-keyframe odometry on the recorded bags
      w1..w3 against /odom_gt and against the stack's EKF /odom; keyframe-to-keyframe error against the assumed odometry sigma;
      basin of attraction of the scan matcher; occupancy grid from the true poses against arena.pgm, with and without the
      half-cell hit push.
  intermediate: the closed MuJoCo loop (ray-cast lidar): pose graph, loop closures by scan matching, own Gauss-Newton against
      scipy.optimize.least_squares; ATE and map IoU with and without loop closure at 15 m and 4 m lidar range; the range sweep.
  advanced: robust kernels (Huber, Cauchy) against wrong closures, natural ones at 3 m range and injected ones at 15 m;
      multi-session mapping of w1+w2+w3 in one graph, relocalisation of each session, merged map against slam_toolbox's map.
Writes results.json, figures/ (PNG + SVG) and media/ (MP4 + PNG).
usage: python validate.py [--no-media]"""
import argparse, json, math, os, pathlib, sys, time
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
import sim  # noqa: E402  (first: sets MUJOCO_GL)
import world as Wd  # noqa: E402
import slam as S  # noqa: E402
from scipy import ndimage  # noqa: E402
from scipy.optimize import least_squares  # noqa: E402

FIG, MEDIA, DATA = HERE / 'figures', HERE / 'media', HERE / 'data'
PGM = HERE.parents[1] / 'src/go2_nav_sim/maps/arena.pgm'
BAGS = ('w1', 'w2', 'w3')
SEED_LIDAR, SEED_ODOM, SEED_BASIN, SEED_OUT = 0, 1, 2, 3
RMAX_SWEEP = (15.0, 8.0, 6.0, 5.0, 4.0, 3.0)
BIN_HALF = 0.5          # bag scans: angle_min corrected by half an increment (README, fundamental level, "a 0.25 deg surprise")
WRONG = (0.10, math.radians(2.0))     # a closure is wrong when its measurement is off the true relative pose by more than this
BAG_INFO_SCALE = 1.0               # set by fundamental(): per-sensor optimism factor of the Hessian information on the bags
K_ROBUST = math.sqrt(7.81)            # kernel width in sigma units: sqrt of the chi^2(3) 95 % quantile
TRANS_PRIOR = 1.0       # MuJoCo loop: weight of the leg-odometry prior on the directions a scan match cannot see (README, failure analysis)
DEG_COND = 400.0        # closure verification: translation-covariance eigenvalue ratio above which a closure is a wall slide (README, advanced)
BAG_SUBMAP = 8          # bag sessions in the multi-session graph: scan-to-submap front end over this many keyframes
N_SEEDS = 5             # lidar and odometry noise draws of the 3 m experiment (seed 0 is the recorded run of the other experiments)

# Acceptance thresholds, fixed before the recorded run (MODULE_SPEC.md). (key, op, threshold). Units in the key names.
ACCEPT = {
    # fundamental
    'se2_roundtrip_max': ('<', 1e-12), 'edge_jac_fd_rel_max': ('<', 1e-6),
    'odo_ate_w1_m': ('<', 0.02), 'odo_ate_w2_m': ('<', 0.02), 'odo_ate_w3_m': ('<', 0.02),
    'odo_ate_le_ekf_runs': ('>=', 3),
    'kf_rel_trans_rms_over_sigma': ('<', 1.0), 'kf_rel_yaw_rms_over_sigma': ('<', 1.0),
    'basin_success_0p3m': ('>=', 0.95), 'basin_success_10deg': ('>=', 0.95),
    'map_true_pose_iou_w2': ('>=', 0.75), 'map_true_pose_prec_tol1_w2': ('>=', 0.98),
    # intermediate
    'gn_vs_scipy_max': ('<', 1e-6), 'gn_iters_batch': ('<=', 10), 'chi2_per_dof': ('<', 3.0),
    'loop15_ate_ratio': ('<', 0.5), 'loop4_ate_ratio': ('<', 0.5), 'loop4_ate_m': ('<', 0.05),
    'loop15_wrong_closures': ('<=', 0), 'loop4_wrong_closures': ('<=', 0),
    'loop4_map_iou_over_true': ('>=', 0.9),
    # advanced
    'robust3_wrong_rejected_frac': ('>=', 0.9), 'robust3_right_kept_frac': ('>=', 0.9),
    'robust3_cauchy_ate_over_l2': ('<', 0.5),
    'inject20_cauchy_ate_m': ('<', 0.02), 'inject20_l2_ate_over_cauchy': ('>=', 5.0),
    'multi_ate_max_m': ('<', 0.02), 'multi_iou_over_true': ('>=', 0.95),
    'media_mp4_under_6MB': ('>=', 1.0),
    # (nees_odom_bags is evaluated after the per-sensor information scale fitted on w1, see fundamental(); thresholds unchanged)
    # added after the first full run, when the edge information changed from fixed sigmas to the scan-match Hessian
    'nees_odom_bags': ('in', (1.5, 6.0)), 'nees_odom_loop4': ('in', (1.5, 6.0)), 'nees_loop_loop4': ('in', (1.5, 6.0)),
    # changed after an independent review. The recorded dock guess is only 45 mm / 13 mm from the true session starts, so
    # 'multi_reloc_err_max_m' (< 2 cm) tested almost nothing; it is replaced by a dock guess perturbed inside the scan matcher's
    # measured basin (0.3 m in 4 directions, +-10 deg; basin_success_0p3m, basin_success_10deg). The slam_toolbox comparison is
    # made with this module's map drawn without the half-cell hit push, because slam_toolbox's grid gets no such correction.
    'multi_dock_basin_reloc_err_max_m': ('<', 0.02), 'multi_dock_wrong_closures': ('<=', 0),
    'multi_iou_push0_ge_slam_toolbox': ('>=', 1),
}
DOCK_BASIN = [(0.3, a, 0.0) for a in (0, 90, 180, 270)] + [(0.0, 0, y) for y in (-10, 10)]   # (m, direction deg, yaw deg)
DOCK_BEYOND = [(1.0, a, 0.0) for a in (0, 90, 180, 270)] + [(0.0, 0, y) for y in (-20, 20, -30, 30)] \
    + [(0.7, a, 20.0) for a in (0, 90, 180, 270)]                                           # outside the basin: where it breaks


def check(key, val):
    op, thr = ACCEPT[key]
    if op == 'in':
        return bool(thr[0] <= val <= thr[1])
    return bool({'<': val < thr, '<=': val <= thr, '>=': val >= thr}[op])


# ---- data -----------------------------------------------------------------------------------------------------------------

def load_bags():
    """Per bag: scan stamps, scans (Nx2, robot frame, half-bin corrected), true poses in the map (= arena) frame at the scan
    stamps, the EKF /odom at the scan stamps, and slam_toolbox's last map."""
    out = {}
    for n in BAGS:
        z = np.load(DATA / f'{n}.npz')
        meta = z['scan_meta'].copy(); meta[0] += BIN_HALF * meta[1]
        gt = S.interp_pose(z['scan_t'], z['gt']); gt[:, :2] += S.START_A
        out[n] = dict(t=z['scan_t'], scans=[S.scan_points(r, meta, rmax=14.9) for r in z['ranges']],
                      scans_raw=[S.scan_points(r, z['scan_meta'], rmax=14.9) for r in z['ranges']],
                      gt=gt, odom=S.interp_pose(z['scan_t'], z['odom']), gt_raw=z['gt'], odom_raw=z['odom'],
                      slam_grid=z['slam_grid'], slam_info=z['slam_info'])
    return out


def loop_data(seed=0, L0=None):
    """The closed MuJoCo loop: stamps, true poses, ranges (noise seed SEED_LIDAR + seed) and leg-odometry increments
    (SEED_ODOM + 10 seed). seed 0 is the recorded run. L0: an existing loop_data, whose model and route are reused."""
    if L0 is None:
        m, d = Wd.arena_model(); sim.place_on_ground(m, d); t, P = Wd.route()
    else:
        m, d, t, P = L0['m'], L0['d'], L0['t'], L0['P']
    rng = np.random.default_rng(SEED_LIDAR + seed)
    R = np.array([Wd.lidar(m, d, p, d.qpos[2], rng) for p in P])
    return dict(t=t, P=P, R=R, inc=Wd.leg_odometry(P, np.random.default_rng(SEED_ODOM + 10 * seed)), m=m, d=d)


def truth():
    occ = S.load_pgm(PGM); return occ, S.visible_truth(occ, S.START_A)


def kf_true(sl, gts):
    """True poses of all keyframes, sessions in order."""
    return np.concatenate([g[np.array(k)] for g, k in zip(gts, sl.kf_idx)])


def closure_errors(sl, Ptrue):
    """Per loop edge: (translation error m, |yaw error| rad) of its measurement against the true relative pose, and a mask."""
    err, mask = [], []
    for e, (i, j, z, _, kind) in enumerate(sl.g.edges):
        mask.append(kind == 'loop')
        if kind == 'loop':
            d = z - S.between(Ptrue[i], Ptrue[j]); err.append((math.hypot(d[0], d[1]), abs(S.wrap(d[2]))))
    return np.array(err).reshape(-1, 2), np.array(mask)


def is_wrong(err):
    return (err[:, 0] > WRONG[0]) | (err[:, 1] > WRONG[1])


def chain(g, start):
    """Initial guess from the odometry edges alone (dead reckoning through the graph), as a batch solver would start."""
    x = np.zeros_like(g.x); x[0] = start
    for i, j, z, _, kind in g.edges:
        if kind == 'odom':
            x[j] = S.compose(x[i], z)
    return x


def make_map(sl, scans_full, poses=None, push=None):
    """Hit/miss occupancy grid from the full-resolution keyframe scans at the graph's poses (or `poses`); push as in occupancy_grid."""
    occ, _ = truth()
    sc = [scans_full[s][t] for s, ks in enumerate(sl.kf_idx) for t in ks]
    return S.classify_counts(*S.hit_miss_grid(sc, sl.g.x if poses is None else poses, occ.shape, push=push))


# ---- fundamental ----------------------------------------------------------------------------------------------------------

def fundamental(B, r):
    rng = np.random.default_rng(0)
    P1 = rng.uniform([-3, -3, -math.pi], [3, 3, math.pi], (200, 3)); P2 = rng.uniform([-3, -3, -math.pi], [3, 3, math.pi], (200, 3))
    r['se2_roundtrip_max'] = float(max(np.abs(S.compose(a, S.between(a, b)) - b)[:2].max() for a, b in zip(P1, P2)))
    rel = 0.0
    for a, b in zip(P1[:50], P2[:50]):
        z = S.between(a, b) + rng.normal(0, [0.1, 0.1, 0.1])
        _, A, Bj = S.edge_error(a, b, z); h = 1e-6; An = np.zeros((3, 3)); Bn = np.zeros((3, 3))
        for k in range(3):
            dk = np.zeros(3); dk[k] = h
            An[:, k] = (S.edge_error(a + dk, b, z)[0] - S.edge_error(a - dk, b, z)[0]) / (2 * h)
            Bn[:, k] = (S.edge_error(a, b + dk, z)[0] - S.edge_error(a, b - dk, z)[0]) / (2 * h)
        rel = max(rel, np.abs(An - A).max() / np.abs(A).max(), np.abs(Bn - Bj).max() / np.abs(Bj).max())
    r['edge_jac_fd_rel_max'] = float(rel)

    # scan-to-keyframe odometry, constant-velocity prediction (no /odom: it already contains a lidar odometry)
    runs = {}; nle = 0; rel_t, rel_y, nees, comp, psd = [], [], [], [], []; nees_bag = {}
    for n in BAGS:
        b = B[n]; t0 = time.time()
        sl = S.run(b['scans'], b['t'], None, loops=False, start=b['gt'][0]); kf = np.array(sl.kf_idx[0])
        runs[n] = sl; G = b['gt'][kf]
        r[f'odo_ate_{n}_m'] = S.ate(sl.g.x, G); r[f'odo_ate_unaligned_{n}_m'] = S.ate(sl.g.x, G, align=False)
        r[f'ekf_ate_{n}_m'] = S.ate(b['odom'][kf], G)
        r[f'odo_time_{n}_s'] = time.time() - t0; r[f'n_kf_{n}'] = len(kf); r[f'n_scans_{n}'] = len(b['t'])
        sl_raw = S.run(b['scans_raw'], b['t'], None, loops=False, start=b['gt'][0])
        Gr = b['gt'][np.array(sl_raw.kf_idx[0])]
        r[f'odo_ate_unaligned_nobincorr_{n}_m'] = S.ate(sl_raw.g.x, Gr, align=False)
        R_, _ = S.align_se2(sl_raw.g.x[:, :2], Gr[:, :2]); r[f'align_deg_nobincorr_{n}'] = math.degrees(math.atan2(R_[1, 0], R_[0, 0]))
        R_, _ = S.align_se2(sl.g.x[:, :2], G[:, :2]); r[f'align_deg_{n}'] = math.degrees(math.atan2(R_[1, 0], R_[0, 0]))
        nle += r[f'odo_ate_{n}_m'] <= r[f'ekf_ate_{n}_m']
        for i, j, z, Om, _ in sl.g.edges:
            d = z - S.between(G[i], G[j]); d[2] = S.wrap(d[2]); rel_t.append(np.hypot(d[0], d[1])); rel_y.append(abs(d[2]))
            nees.append(float(d @ Om @ d)); nees_bag.setdefault(n, []).append(nees[-1]); comp.append(d); psd.append(np.sqrt(np.diag(np.linalg.inv(Om))))
    r['odo_ate_le_ekf_runs'] = int(nle)
    sig = S.Slam().odo_info
    r['kf_rel_trans_rms_m'] = float(np.sqrt(np.mean(np.square(rel_t)))); r['kf_rel_yaw_rms_deg'] = math.degrees(np.sqrt(np.mean(np.square(rel_y))))
    r['kf_rel_trans_rms_over_sigma'] = r['kf_rel_trans_rms_m'] / (math.sqrt(2) / math.sqrt(sig[0, 0]))   # 2-D: sqrt(2) sigma
    r['kf_rel_yaw_rms_over_sigma'] = math.radians(r['kf_rel_yaw_rms_deg']) * math.sqrt(sig[2, 2])
    comp, psd = np.array(comp), np.array(psd)
    r['kf_rel_err_rms_xy_mm_yaw_deg'] = [*(1000 * np.sqrt(np.mean(comp[:, :2] ** 2, 0))), math.degrees(np.sqrt(np.mean(comp[:, 2] ** 2)))]
    r['kf_pred_sd_median_xy_mm_yaw_deg'] = [*(1000 * np.median(psd[:, :2], 0)), math.degrees(np.median(psd[:, 2]))]
    # scan points that land in free space at the true pose (> 15 cm from any obstacle cell): floor returns, see Failure analysis
    occ, _ = truth(); dist = ndimage.distance_transform_edt(~occ) * S.MAP_RES; fr, rr = [], []
    for n in BAGS:
        for p_, g_ in zip(B[n]['scans'], B[n]['gt']):
            ij = np.floor((S.transform(p_, g_) - S.MAP_ORIGIN) / S.MAP_RES).astype(int)
            inb = (ij[:, 0] >= 0) & (ij[:, 0] < occ.shape[1]) & (ij[:, 1] >= 0) & (ij[:, 1] < occ.shape[0])
            dd = np.full(len(p_), 9.0); dd[inb] = dist[ij[inb, 1], ij[inb, 0]]; bad = dd > 0.15
            fr.append(bad.mean()); rr.append(np.linalg.norm(p_[bad], axis=1))
    rr = np.concatenate(rr)
    r['bag_free_space_points'] = dict(frac_mean=float(np.mean(fr)), scans_over_5pct=int(np.sum(np.array(fr) > 0.05)), scans=len(fr),
                                      range_p10_p50_p90_m=[float(v) for v in np.percentile(rr, [10, 50, 90])])
    # The Hessian information ignores association errors (Censi 2007) and treats the correlated beams of one wall as independent,
    # so it is optimistic by a factor that depends on the sensor (README, Failure analysis). One scale per sensor, fitted on w1 alone:
    # a chi^2_3 variable has mean 3, so kappa = mean NEES(w1) / 3 and Omega -> Omega / kappa. w2 and w3 are held out.
    global BAG_INFO_SCALE
    BAG_INFO_SCALE = float(np.mean(nees_bag['w1']) / 3.0)
    nees_raw = np.array(nees); nees_cal = nees_raw / BAG_INFO_SCALE
    r['bag_info_scale'] = BAG_INFO_SCALE
    r['nees_odom_bags_raw'] = float(nees_raw.mean()); r['nees_odom_bags_raw_median'] = float(np.median(nees_raw))
    r['nees_odom_bags_heldout_w2w3'] = float(np.mean(np.concatenate([nees_bag['w2'], nees_bag['w3']])) / BAG_INFO_SCALE)
    r['nees_odom_bags_per_bag'] = {n: float(np.mean(v) / BAG_INFO_SCALE) for n, v in nees_bag.items()}
    r['n_kf_edges_bags'] = len(rel_t); r['nees_odom_bags'] = float(nees_cal.mean()); r['nees_odom_bags_median'] = float(np.median(nees_cal))

    # basin of attraction: keyframe k+1 registered to keyframe k of w2 from perturbed initial guesses
    sl = runs['w2']; G = B['w2']['gt'][np.array(sl.kf_idx[0])]; rng = np.random.default_rng(SEED_BASIN)
    pairs = rng.choice(len(G) - 1, 20, replace=False); basin = {'trans_m': [], 'trans_ok': [], 'yaw_deg': [], 'yaw_ok': []}
    for off in (0.1, 0.2, 0.3, 0.5, 0.7, 1.0, 1.5):
        ok = []
        for k in pairs:
            zt = S.between(G[k], G[k + 1])
            for _ in range(5):
                a = rng.uniform(-math.pi, math.pi); g0 = zt + [off * math.cos(a), off * math.sin(a), 0]
                x, *_ = S.register(sl.kf_pts[k + 1], sl.kf_maps[k], g0, sl.sigma, 0.0, fix_yaw=False)
                e = x - zt; ok.append(math.hypot(e[0], e[1]) < 0.02 and abs(S.wrap(e[2])) < math.radians(0.5))
        basin['trans_m'].append(off); basin['trans_ok'].append(float(np.mean(ok)))
    for off in (5, 10, 20, 30, 45, 60, 90):
        ok = []
        for k in pairs:
            zt = S.between(G[k], G[k + 1])
            for sgn in (-1, 1):
                x, *_ = S.register(sl.kf_pts[k + 1], sl.kf_maps[k], zt + [0, 0, sgn * math.radians(off)], sl.sigma, 0.0, fix_yaw=False)
                e = x - zt; ok.append(math.hypot(e[0], e[1]) < 0.02 and abs(S.wrap(e[2])) < math.radians(0.5))
        basin['yaw_deg'].append(off); basin['yaw_ok'].append(float(np.mean(ok)))
    r['basin'] = basin
    r['basin_success_0p3m'] = basin['trans_ok'][basin['trans_m'].index(0.3)]
    r['basin_success_10deg'] = basin['yaw_ok'][basin['yaw_deg'].index(10)]

    # occupancy grid from the true poses (w2): the mapping half alone
    occ, vis = truth(); b = B['w2']; kk = np.array(runs['w2'].kf_idx[0])
    maps = {}
    for push in (0.0, 0.025, 0.05):
        sc_k = [b['scans'][k] for k in kk]
        c = S.classify_counts(*S.hit_miss_grid(sc_k, b['gt'][kk], occ.shape, push=push))
        sc = S.map_scores(c, occ, vis); maps[push] = c
        r[f'map_true_pose_push{int(push * 1000)}mm_w2'] = sc
        r[f'map_true_pose_logodds_push{int(push * 1000)}mm_w2'] = S.map_scores(
            S.classify(S.occupancy_grid(sc_k, b['gt'][kk], occ.shape, push=push)), occ, vis)
    r['map_true_pose_iou_w2'] = r['map_true_pose_push25mm_w2']['iou']
    r['map_true_pose_prec_tol1_w2'] = r['map_true_pose_push25mm_w2']['prec_tol1']
    return runs, maps


# ---- intermediate ---------------------------------------------------------------------------------------------------------

def run_loop(L, rmax, loops, **kw):
    kw.setdefault('trans_prior', TRANS_PRIOR)
    scans = [S.scan_points(rr, Wd.SCAN_META, rmax=rmax) for rr in L['R']]
    sl = S.run(scans, L['t'], L['inc'], loops=loops, start=L['P'][0], **kw)
    return sl, scans


def score_loop(sl, L, scans, prefix, r, occ, vis, iou_true=None):
    kf = np.array(sl.kf_idx[0]); G = L['P'][kf]
    err, _ = closure_errors(sl, G)
    out = dict(ate_m=S.ate(sl.g.x, G), ate_unaligned_m=S.ate(sl.g.x, G, align=False),
               end_err_m=float(np.hypot(*(sl.g.x[-1, :2] - G[-1, :2]))), n_kf=len(kf), n_closures=len(err),
               n_wrong=int(is_wrong(err).sum()) if len(err) else 0, tried=sl.loops_tried,
               closure_err_max_m=float(err[:, 0].max()) if len(err) else 0.0)
    if iou_true is not None:
        out['map'] = S.map_scores(make_map(sl, [scans]), occ, vis)
    r[prefix] = out
    return out


def intermediate(L, r):
    occ, vis = truth(); res = {}
    for rmax in RMAX_SWEEP:
        for loops in (False, True):
            t0 = time.time(); sl, scans = run_loop(L, rmax, loops)
            key = f'loop_r{int(rmax)}_{"lc" if loops else "nolc"}'
            o = score_loop(sl, L, scans, key, r, occ, vis, iou_true=rmax in (15.0, 4.0))
            o['time_s'] = time.time() - t0; res[(rmax, loops)] = (sl, scans)
    # map from the true poses on the same keyframes (upper bound for the IoU)
    sl, scans = res[(4.0, True)]; kf = np.array(sl.kf_idx[0])
    r['loop_true_pose_map'] = S.map_scores(make_map(sl, [scans], L['P'][kf]), occ, vis)
    r['loop4_map_iou_over_true'] = r['loop_r4_lc']['map']['iou'] / r['loop_true_pose_map']['iou']
    r['loop15_ate_ratio'] = r['loop_r15_lc']['ate_m'] / r['loop_r15_nolc']['ate_m']
    r['loop4_ate_ratio'] = r['loop_r4_lc']['ate_m'] / r['loop_r4_nolc']['ate_m']
    r['loop4_ate_m'] = r['loop_r4_lc']['ate_m']
    r['loop15_wrong_closures'] = r['loop_r15_lc']['n_wrong']; r['loop4_wrong_closures'] = r['loop_r4_lc']['n_wrong']
    sl, _ = res[(4.0, True)]; G = L['P'][np.array(sl.kf_idx[0])]; nees = {'odom': [], 'loop': [], 'local': []}
    for i, j, z, Om, kind in sl.g.edges:
        d = z - S.between(G[i], G[j]); d[2] = S.wrap(d[2]); nees[kind].append(float(d @ Om @ d))
    r['nees_odom_loop4'] = float(np.mean(nees['odom'])); r['nees_loop_loop4'] = float(np.mean(nees['loop'])); r['nees_local_loop4'] = float(np.mean(nees['local']))
    r['nees_loop4_all'] = nees
    psd = np.array([np.sqrt(np.diag(np.linalg.inv(e[3]))) for e in sl.g.edges if e[4] == 'odom'])
    r['odom_pred_sd_loop4_median_xy_mm_yaw_deg'] = [*(1000 * np.median(psd[:, :2], 0)), math.degrees(np.median(psd[:, 2]))]
    r['odom_pred_sd_loop4_max_xy_mm_yaw_deg'] = [*(1000 * np.max(psd[:, :2], 0)), math.degrees(np.max(psd[:, 2]))]
    sl_f, sc_f = run_loop(L, 4.0, True, info='fixed'); score_loop(sl_f, L, sc_f, 'loop_r4_lc_fixedinfo', r, occ, vis, iou_true=True)
    # odometry only (no scan matching between keyframes): the closure search fails, see Failure analysis
    sl_o, sc_o = run_loop(L, 15.0, True, match_odometry=False, local_lags=())   # local_lags=(): they would register scans between keyframes again
    score_loop(sl_o, L, sc_o, 'loop_r15_odoonly_lc', r, occ, vis)
    kf = np.array(sl_o.kf_idx[0]); d = S.between(L['P'][kf[-1]], sl_o.g.x[-1])
    r['odoonly_end_drift'] = dict(trans_m=float(np.hypot(d[0], d[1])), yaw_deg=math.degrees(abs(d[2])))
    res['odoonly'] = (sl_o, sc_o)

    # batch Gauss-Newton on the final rmax = 4 graph from the dead-reckoning guess, against scipy least_squares
    sl, scans = res[(4.0, True)]; g = sl.g; x_online = g.x.copy(); x0 = chain(g, L['P'][0])
    g.x = x0.copy(); t0 = time.time(); hist, _ = g.optimize(iters=50, tol=1e-9); r['gn_batch_time_s'] = time.time() - t0
    r['gn_cost_hist'] = hist; r['gn_iters_batch'] = len(hist) - 1; x_gn = g.x.copy()
    I, J, Z, Om, _ = g._arrays(); Lc = np.linalg.cholesky(Om)        # Omega = Lc Lc^T, whitened residual Lc^T e

    def resid(v):
        x = np.vstack([L['P'][0], v.reshape(-1, 3)]); e, _, _ = S.PoseGraph._errors(x, I, J, Z)
        return np.einsum('mba,mb->ma', Lc, e).ravel()
    t0 = time.time()       # MINPACK Levenberg-Marquardt, Jacobian by scipy's own finite differences
    ls = least_squares(resid, x0[1:].ravel(), method='lm', xtol=1e-15, ftol=1e-15, gtol=1e-15, max_nfev=20000)
    r['scipy_cost'] = float(ls.cost); r['scipy_nfev'] = int(ls.nfev); r['scipy_status'] = int(ls.status)
    r['scipy_time_s'] = time.time() - t0; r['scipy_over_gn_time'] = r['scipy_time_s'] / r['gn_batch_time_s']
    x_sp = np.vstack([L['P'][0], ls.x.reshape(-1, 3)])
    dd = x_gn - x_sp; dd[:, 2] = S.wrap(dd[:, 2]); r['gn_vs_scipy_max'] = float(np.abs(dd).max())
    m_, n_ = len(I), len(g.x); r['chi2_per_dof'] = 2 * hist[-1] / (3 * m_ - 3 * (n_ - 1)); r['graph_size'] = [n_, m_]
    r['gn_vs_online_max'] = float(np.abs(x_gn - x_online)[:, :2].max())
    i, j, z, Om_, _ = next(e for e in g.edges if e[4] == 'loop'); kf = np.array(sl.kf_idx[0]); we = {}
    for name, x in (('dead_reckoning', x0), ('optimum', x_gn)):
        e, A, Bj = S.edge_error(x[i], x[j], z)
        we[name] = dict(xi=x[i].tolist(), xj=x[j].tolist(), e=e.tolist(), s=float(e @ Om_ @ e), A=A.tolist(), B=Bj.tolist())
    r['worked_edge'] = dict(i=int(i), j=int(j), t_i_s=float(L['t'][kf[i]]), t_j_s=float(L['t'][kf[j]]), z=z.tolist(),
                            z_true=S.between(L['P'][kf[i]], L['P'][kf[j]]).tolist(), Omega=Om_.tolist(),
                            sd=np.sqrt(np.diag(np.linalg.inv(Om_))).tolist(), **we)
    r['hessian_nonzero_blocks'] = int((np.abs(g.hessian()) > 0).sum() // 9)
    r['ate_batch_r4_m'] = S.ate(x_gn, L['P'][np.array(sl.kf_idx[0])])
    g.x = x_online
    return res


# ---- advanced -------------------------------------------------------------------------------------------------------------

def robust_one(L, kern, info, cond):
    """One online run at 3 m range with one kernel; cond = closure verification (DEG_COND) or None. The weights are those of the
    final graph. Returns the summary dict and (sl, scans, w, wrong, cond of every closure)."""
    sl, scans = run_loop(L, 3.0, True, kernel=kern, k=K_ROBUST, info=info, deg_cond=cond); kf = np.array(sl.kf_idx[0]); G = L['P'][kf]
    err, _ = closure_errors(sl, G); wrong = is_wrong(err)
    _, w = sl.g.optimize(iters=30, kernel=kern, k=K_ROBUST, gate=cond)
    dg = S.PoseGraph.degeneracy(np.array([e[3] for e in sl.g.edges if e[4] == 'loop']))
    out = dict(ate_m=S.ate(sl.g.x, G), n_closures=len(err), n_wrong=int(wrong.sum()),
               n_wrong_rejected=int((w[wrong] < 0.1).sum()), n_right=int((~wrong).sum()), n_right_kept=int((w[~wrong] > 0.5).sum()),
               wrong_rejected=float(np.mean(w[wrong] < 0.1)) if wrong.any() else float('nan'),
               right_kept=float(np.mean(w[~wrong] > 0.5)) if (~wrong).any() else float('nan'))
    return out, (sl, scans, w, wrong, dg)


def robust_natural(L, r, info='hessian'):
    """3 m range: wrong closures appear without any injection. Online runs with each kernel, then the weights at the end. With
    info='hessian' the run is repeated on N_SEEDS noise draws, with the closure verification (DEG_COND) and without it; the
    three acceptance numbers are taken over all draws (README, advanced level: one draw decides how many wrong closures least squares
    swallows, so a single ratio of two ATEs says little)."""
    kerns = ('l2', 'huber', 'cauchy'); runs = {}
    if info != 'hessian':
        out = {}
        for kern in kerns:
            out[kern], runs[kern] = robust_one(L, kern, info, None)
        r[f'robust3_{info}'] = out; return {k: v[:4] for k, v in runs.items()}
    tab = {'verified': [], 'unverified': []}; cond = {'right': [], 'wrong': []}
    for sd in range(N_SEEDS):
        Ls = L if sd == 0 else loop_data(sd, L)
        for name, c in (('verified', DEG_COND), ('unverified', None)):
            row = {}
            for kern in (kerns if (sd == 0 or name == 'verified') else ('l2', 'cauchy')):
                row[kern], run = robust_one(Ls, kern, info, c)
                if name == 'verified' and kern == 'cauchy':
                    cond['right'] += list(run[4][~run[3]]); cond['wrong'] += list(run[4][run[3]])
                if sd == 0 and name == 'verified':
                    runs[kern] = run
            tab[name].append(row)
    r['robust3'] = tab['verified'][0]; r['robust3_unverified'] = tab['unverified'][0]; r['robust3_seeds'] = tab
    r['robust3_cond_right_wrong'] = {k: [float(v) for v in np.percentile(c, [5, 50, 95])] for k, c in cond.items()}
    for name in tab:
        pool = lambda kern, key: sum(row[kern][key] for row in tab[name])
        mean_ate = lambda kern: float(np.mean([row[kern]['ate_m'] for row in tab[name]]))
        r[f'robust3_pooled_{name}'] = dict(
            wrong_rejected=pool('cauchy', 'n_wrong_rejected') / max(pool('cauchy', 'n_wrong'), 1), n_wrong=pool('cauchy', 'n_wrong'),
            right_kept=pool('cauchy', 'n_right_kept') / pool('cauchy', 'n_right'), n_right=pool('cauchy', 'n_right'),
            cauchy_ate_m=mean_ate('cauchy'), l2_ate_m=mean_ate('l2'), cauchy_ate_over_l2=mean_ate('cauchy') / mean_ate('l2'),
            ratio_per_seed=[row['cauchy']['ate_m'] / row['l2']['ate_m'] for row in tab[name]])
    pv = r['robust3_pooled_verified']
    r['robust3_wrong_rejected_frac'] = pv['wrong_rejected']; r['robust3_right_kept_frac'] = pv['right_kept']
    r['robust3_cauchy_ate_over_l2'] = pv['cauchy_ate_over_l2']
    r['robust3_wrong_rejected_frac_seed0'] = tab['verified'][0]['cauchy']['wrong_rejected']
    r['robust3_right_kept_frac_seed0'] = tab['verified'][0]['cauchy']['right_kept']
    r['robust3_cauchy_ate_over_l2_seed0'] = tab['verified'][0]['cauchy']['ate_m'] / tab['verified'][0]['l2']['ate_m']
    return {k: v[:4] for k, v in runs.items()}


def robust_injected(sl15, L, r, counts=(0, 5, 10, 20, 40, 80), seeds=3, tag=''):
    """False closures added to the final 15 m graph: pairs of keyframes whose true positions are within 5 m and at least
    loop_min_sep apart, measurement = true relative pose + 0.3..1.5 m in a random direction and +-15 deg, information that of a
    randomly drawn true closure (a false match looks as confident as a right one). Batch Gauss-Newton from the dead-reckoning
    guess, per kernel."""
    kf = np.array(sl15.kf_idx[0]); G = L['P'][kf]; n = len(G); base_edges = list(sl15.g.edges)
    infos = [e[3] for e in base_edges if e[4] == 'loop']
    cand = [(i, j) for i in range(n) for j in range(i + sl15.loop_min_sep, n) if np.hypot(*(G[i, :2] - G[j, :2])) < 5.0]
    tab = {k: {c: [] for c in counts} for k in ('l2', 'huber', 'cauchy')}
    for c in counts:
        for s in range(seeds if c else 1):
            rng = np.random.default_rng(SEED_OUT + 100 * s + c)
            fake = [cand[q] for q in rng.choice(len(cand), c, replace=False)] if c else []
            g = S.PoseGraph(); g.x = sl15.g.x.copy(); g.edges = list(base_edges)
            for i, j in fake:
                a = rng.uniform(-math.pi, math.pi); mag = rng.uniform(0.3, 1.5)
                z = S.between(G[i], G[j]) + [mag * math.cos(a), mag * math.sin(a), math.radians(rng.uniform(-15, 15))]
                g.add_edge(i, j, z, infos[rng.integers(len(infos))], 'loop')
            x0 = chain(g, L['P'][0])
            for kern in tab:
                g.x = x0.copy(); g.optimize(iters=40, kernel=kern, k=K_ROBUST)
                tab[kern][c].append(S.ate(g.x, G))
    r['inject' + tag] = {k: {str(c): float(np.mean(v)) for c, v in d.items()} for k, d in tab.items()}
    if tag:
        return tab
    r['inject_true_closures'] = sum(e[4] == 'loop' for e in base_edges)
    r['inject20_cauchy_ate_m'] = r['inject']['cauchy']['20']; r['inject20_l2_ate_over_cauchy'] = r['inject']['l2']['20'] / r['inject']['cauchy']['20']
    return tab


def slam_toolbox_classes(b, shape):
    """slam_toolbox's /slam/map resampled into the arena grid. Frame: slam_map = odom at the start of the run (passive mapper,
    config/slam.yaml), odom -> world from the first common sample of /odom and /odom_gt (+ A). Cells: 100 occupied, 0 free."""
    t0 = max(b['odom_raw'][0, 0], b['gt_raw'][0, 0])
    gw = S.interp_pose(np.array([t0]), b['gt_raw'])[0]; gw[:2] += S.START_A; ob = S.interp_pose(np.array([t0]), b['odom_raw'])[0]
    T = S.compose(gw, S.between(ob, np.zeros(3)))              # world <- odom
    res, ox, oy, _ = b['slam_info']; grid = b['slam_grid']; H, W = shape
    xs = S.MAP_ORIGIN[0] + (np.arange(W) + 0.5) * S.MAP_RES; ys = S.MAP_ORIGIN[1] + (np.arange(H) + 0.5) * S.MAP_RES
    X, Y = np.meshgrid(xs, ys); c, s = math.cos(T[2]), math.sin(T[2])
    u = c * (X - T[0]) + s * (Y - T[1]); v = -s * (X - T[0]) + c * (Y - T[1])
    col = np.floor((u - ox) / res).astype(int); row = np.floor((v - oy) / res).astype(int)
    inb = (col >= 0) & (col < grid.shape[1]) & (row >= 0) & (row < grid.shape[0])
    val = np.full(shape, -1); val[inb] = grid[row[inb], col[inb]]
    cls = np.full(shape, -1); cls[val == 0] = 0; cls[val >= 65] = 1
    return cls


def multi_graph(B, dock, guess, sl1=None):
    """w1 from the dock (the gauge), then w2 and w3 each started at `guess` and tied in by the closures of their first
    keyframe. sl1: a finished w1 Slam to continue from (deep-copied), so a sweep over guesses runs w1 only once."""
    import copy
    sl = copy.deepcopy(sl1) if sl1 is not None else S.run(B['w1']['scans'], B['w1']['t'], None, start=dock, info_scale=BAG_INFO_SCALE, submap=BAG_SUBMAP)
    for n in BAGS[1:]:
        sl.new_session(guess)                              # "put back on the same dock": the guess for the next session
        sl = S.run(B[n]['scans'], B[n]['t'], None, sl=sl, start=guess)
    return sl


def reloc_errors(sl, G):
    """Per session after the first: (translation m, |yaw| rad) of its first keyframe against the truth."""
    sess = np.array(sl.sess); X = sl.g.x; f = [int(np.flatnonzero(sess == s)[0]) for s in range(1, sess.max() + 1)]
    return [float(np.hypot(*(X[i, :2] - G[i, :2]))) for i in f], [abs(S.wrap(X[i, 2] - G[i, 2])) for i in f]


def dock_sweep(B, dock, sl1, gts, r):
    """The dock guess for w2 and w3 moved by (offset, direction, yaw) in the map frame. A run fails when a first keyframe
    finds no closure (slam.run raises) or a wrong closure enters the graph."""
    rows = []
    for tag, cases in (('basin', DOCK_BASIN), ('beyond', DOCK_BEYOND)):
        for off, ang, yaw in cases:
            a = math.radians(ang); guess = dock + [off * math.cos(a), off * math.sin(a), math.radians(yaw)]
            row = dict(set=tag, offset_m=off, direction_deg=ang, yaw_deg=yaw)
            try:
                sl = multi_graph(B, dock, guess, sl1)
            except RuntimeError as ex:
                row.update(ok=False, error=str(ex)); rows.append(row); continue
            G = kf_true(sl, gts); et, ey = reloc_errors(sl, G); err, _ = closure_errors(sl, G)
            row.update(ok=True, reloc_err_m=et, reloc_err_deg=[math.degrees(v) for v in ey],
                       n_closures=len(err), n_wrong=int(is_wrong(err).sum()))
            rows.append(row)
    r['multi_dock_sweep'] = rows
    basin = [w for w in rows if w['set'] == 'basin']
    r['multi_dock_basin_reloc_err_max_m'] = max(max(w['reloc_err_m']) for w in basin) if all(w['ok'] for w in basin) else float('inf')
    r['multi_dock_wrong_closures'] = sum(w.get('n_wrong', 0) for w in rows)
    r['multi_dock_failed_runs'] = {tag: [f"{w['offset_m']} m @ {w['direction_deg']} deg, yaw {w['yaw_deg']} deg"
                                         for w in rows if w['set'] == tag and not w['ok']] for tag in ('basin', 'beyond')}


def multi_session(B, r):
    occ, vis = truth(); dock = B['w1']['gt'][0]; t0 = time.time()
    sl1 = S.run(B['w1']['scans'], B['w1']['t'], None, start=dock, info_scale=BAG_INFO_SCALE, submap=BAG_SUBMAP); sl = multi_graph(B, dock, dock, sl1)
    r['multi_time_s'] = time.time() - t0
    gts = [B[n]['gt'] for n in BAGS]; G = kf_true(sl, gts); sess = np.array(sl.sess); X = sl.g.x
    # how far the dock guess is from each session's true start, before any correction
    r['multi_dock_offset_m'] = [float(np.hypot(*(B[n]['gt'][0, :2] - dock[:2]))) for n in BAGS]
    r['multi_dock_offset_deg'] = [math.degrees(abs(S.wrap(B[n]['gt'][0, 2] - dock[2]))) for n in BAGS]
    et, ey = reloc_errors(sl, G)
    r['multi_reloc_err_m'] = [0.0] + et; r['multi_reloc_err_deg'] = [0.0] + [math.degrees(v) for v in ey]
    r['multi_reloc_err_max_m'] = max(et)
    t1 = time.time(); dock_sweep(B, dock, sl1, gts, r); r['multi_dock_sweep_time_s'] = time.time() - t1
    r['multi_ate_m'] = [S.ate(X[sess == s], G[sess == s], align=False) for s in range(3)]
    r['multi_ate_max_m'] = max(r['multi_ate_m'])
    loops = [(i, j) for i, j, _, _, k in sl.g.edges if k == 'loop']
    r['multi_closures'] = len(loops); r['multi_inter_closures'] = int(sum(sess[i] != sess[j] for i, j in loops))
    err, _ = closure_errors(sl, G); r['multi_wrong_closures'] = int(is_wrong(err).sum())
    merged = make_map(sl, [B[n]['scans'] for n in BAGS])
    r['multi_map'] = S.map_scores(merged, occ, vis)
    r['multi_map_push0'] = S.map_scores(make_map(sl, [B[n]['scans'] for n in BAGS], push=0.0), occ, vis)
    r['multi_true_pose_map'] = S.map_scores(make_map(sl, [B[n]['scans'] for n in BAGS], G), occ, vis)
    r['multi_iou_over_true'] = r['multi_map']['iou'] / r['multi_true_pose_map']['iou']
    st = {}
    for n in BAGS:
        st[n] = S.map_scores(slam_toolbox_classes(B[n], occ.shape), occ, vis)
    r['slam_toolbox_map'] = st
    best = {}                                      # its best IoU over whole-cell shifts of up to 4 cells (20 cm): frame vs map
    for n in BAGS:
        cls = slam_toolbox_classes(B[n], occ.shape)
        best[n] = max((S.map_scores(np.roll(cls, (dy, dx), (0, 1)), occ, vis)['iou'], dx, dy)
                      for dx in range(-4, 5) for dy in range(-4, 5))
    r['slam_toolbox_best_shift'] = {n: dict(iou=b[0], dx_cells=b[1], dy_cells=b[2]) for n, b in best.items()}
    r['multi_iou_ge_slam_toolbox'] = int(r['multi_map']['iou'] >= max(v['iou'] for v in st.values()))
    r['multi_iou_push0_ge_slam_toolbox'] = int(r['multi_map_push0']['iou'] >= max(v['iou'] for v in st.values()))
    return sl, merged


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--no-media', action='store_true'); a = ap.parse_args()
    r = {'load_avg_1min_start': os.getloadavg()[0]}; T0 = time.time()
    B = load_bags(); L = loop_data()
    runs, maps = fundamental(B, r); print('fundamental %.0f s' % (time.time() - T0), flush=True)
    res = intermediate(L, r); print('intermediate %.0f s' % (time.time() - T0), flush=True)
    rob = robust_natural(L, r); inj = robust_injected(res[(15.0, True)][0], L, r)
    robust_natural(L, r, info='fixed'); robust_injected(run_loop(L, 15.0, True, info='fixed')[0], L, r, tag='_fixed'); print('robust %.0f s' % (time.time() - T0), flush=True)
    ms, merged = multi_session(B, r); print('multi %.0f s' % (time.time() - T0), flush=True)
    import figures as F
    F.all_figures(B, L, r, runs, maps, res, rob, inj, ms, merged)
    if not a.no_media:
        r.update(F.videos(B, L, res, ms))
    r['wall_time_s'] = time.time() - T0; r['load_avg_1min_end'] = os.getloadavg()[0]
    r['checks'] = {k: check(k, r[k]) for k in ACCEPT if k in r}
    (HERE / 'results.json').write_text(json.dumps(r, indent=1, default=float))
    for k, ok in r['checks'].items():
        print(f'{"PASS" if ok else "MISS"}  {k} = {r[k]}  ({ACCEPT[k][0]} {ACCEPT[k][1]})')


if __name__ == '__main__':
    main()
