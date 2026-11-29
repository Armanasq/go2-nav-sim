"""Figures and videos of module 13, called by validate.py with the objects its experiments returned. Plotting only: every
number drawn here was computed in validate.py and is in results.json."""
import math
import pathlib
import subprocess

import numpy as np
import sim  # noqa: F401  (MUJOCO_GL before mujoco)
import mujoco
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from PIL import Image, ImageDraw, ImageFont

import figstyle as fs
import slam as S
import world as Wd

HERE = pathlib.Path(__file__).resolve().parent
FIG, MEDIA = HERE / 'figures', HERE / 'media'
C = fs.C
EXT = [S.MAP_ORIGIN[0], S.MAP_ORIGIN[0] + 260 * S.MAP_RES, S.MAP_ORIGIN[1], S.MAP_ORIGIN[1] + 220 * S.MAP_RES]
LS = ['-', '--', ':']


def arena(ax, occ, alpha=1.0):
    ax.imshow(np.where(occ, 0.82, 1.0), origin='lower', extent=EXT, cmap='gray', vmin=0, vmax=1, alpha=alpha,
              interpolation='nearest')
    ax.set(xlabel='x [m]', ylabel='y [m]', aspect='equal'); ax.grid(False)


def cell_compare(ax, cls, occ, vis, title):
    """Occupied cells: true positive (good), false positive (bad), missed visible truth (grey)."""
    pred = cls == 1; img = np.zeros(occ.shape, int)
    img[vis & ~pred] = 1; img[pred & ~occ] = 2; img[pred & occ] = 3
    cmap = ListedColormap(['#ffffff', C['gt'], C['bad'], C['good']])
    ax.imshow(img, origin='lower', extent=EXT, cmap=cmap, vmin=0, vmax=3, interpolation='nearest')
    ax.set(title=title, xlabel='x [m]', ylabel='y [m]', aspect='equal'); ax.grid(False)


# ---- method diagram -------------------------------------------------------------------------------------------------------

def method_diagram():
    fig, ax = fs.diagram(10.5, 4.6, (0, 10.5), (0, 4.6))
    blocks = [((0.1, 3.2), 'lidar scan\n(ranges)'), ((1.9, 3.2), 'scan-to-keyframe\nmatch (GN, $\\Omega$ = Hessian)'),
              ((3.9, 3.2), 'keyframe every\n0.25 m or 10°'), ((5.9, 3.2), 'loop candidates\n< 2.5 m, ≥ 40 kf back'),
              ((7.9, 3.2), 'verify by scan match\n≥ 60 % inliers, rms < 5 cm')]
    for (xy, t) in blocks:
        fs.box(ax, xy, 1.7, 0.9, t, fontsize=8)
    for a, b in zip(blocks[:-1], blocks[1:]):
        fs.arrow(ax, (a[0][0] + 1.7, a[0][1] + 0.45), (b[0][0], b[0][1] + 0.45))
    fs.box(ax, (5.9, 1.7), 1.7, 0.9, 'pose graph\nGauss-Newton + kernel', fontsize=8)
    fs.box(ax, (8.6, 1.7), 1.7, 0.9, 'occupancy grid\n(log-odds, 5 cm)', fontsize=8)
    fs.arrow(ax, (4.75, 3.2), (5.9, 2.35), 'odometry edges', offset=(-48, -16), fontsize=7.5)
    fs.arrow(ax, (8.75, 3.2), (7.6, 2.35), 'closure edges', offset=(34, -16), fontsize=7.5)
    fs.arrow(ax, (7.6, 1.95), (8.6, 1.95), 'poses', offset=(0, 2), fontsize=7.5)
    fs.arrow(ax, (6.75, 2.6), (6.75, 3.2), None, color=C['muted'], lw=0.9)
    ax.text(5.9, 1.35, 'corrected poses feed the next candidate search', fontsize=7.5, color=C['muted'])
    # inset: one edge
    xi, xj, zj = np.array([0.8, 0.6]), np.array([3.0, 1.3]), np.array([3.25, 0.9])
    ax.plot(*np.c_[xi, xj], color=C['est'], lw=1.2); ax.plot(*np.c_[xi, zj], '--', color=C['plan'], lw=1.0)
    for p, n, th in ((xi, '$x_i$', 0.3), (xj, '$x_j$', 0.6)):
        fs.frame_axes(ax, p, ((math.cos(th), -math.sin(th)), (math.sin(th), math.cos(th))), 0.35, names=('x', 'y'), color=C['est'])
        ax.text(p[0] - 0.2, p[1] - 0.3, n, color=C['est'], fontsize=9)
    ax.plot(*zj, 'o', color=C['plan'], ms=4); ax.text(zj[0] + 0.08, zj[1] - 0.25, '$x_i Z_{ij}$ (measured)', color=C['plan'], fontsize=8)
    fs.arrow(ax, tuple(zj), tuple(xj), None, color=C['bad'], lw=1.0)
    ax.text(3.35, 1.25, '$e_{ij}=\\mathrm{t2v}(Z_{ij}^{-1}X_i^{-1}X_j)$', color=C['bad'], fontsize=8.5)
    ax.text(0.1, 2.35, 'one edge: the measurement says where $j$ should be seen from $i$;\nthe error is the residual pose, cost $e^\\top\\Omega e$',
            fontsize=8, color=C['ink'])
    fs.save(fig, FIG / 'method_diagram')


# ---- fundamental ----------------------------------------------------------------------------------------------------------

def bag_odometry(B, runs, occ):
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4.3), gridspec_kw=dict(width_ratios=[1.25, 1]))
    arena(a, occ); bb = B['w2']; sl = runs['w2']; kf = np.array(sl.kf_idx[0])
    a.plot(bb['gt'][:, 0], bb['gt'][:, 1], color=C['gt'], lw=2.2, label='ground truth /odom_gt')
    a.plot(sl.g.x[:, 0], sl.g.x[:, 1], '.-', color=C['est'], lw=1, ms=3, label='scan-to-keyframe odometry (keyframes)')
    T = S.compose(bb['gt'][0], S.between(bb['odom'][0], np.zeros(3)))
    od = np.array([S.compose(T, p) for p in bb['odom']])
    a.plot(od[:, 0], od[:, 1], color=C['est2'], lw=1, label='stack EKF /odom')
    a.set(title='Run w2 in the arena frame', xlim=(-5.5, 5), ylim=(-4.5, 4.2)); a.legend(loc='upper left', fontsize=7.5)
    for n, ls in zip(('w1', 'w2', 'w3'), LS):
        sl = runs[n]; kf = np.array(sl.kf_idx[0]); G = B[n]['gt'][kf]; t = B[n]['t'][kf] - B[n]['t'][0]
        b.plot(t, 100 * np.hypot(*(sl.g.x[:, :2] - G[:, :2]).T), ls, color=C['est'], label=f'{n} scan odometry')
        T = S.compose(B[n]['gt'][0], S.between(B[n]['odom'][0], np.zeros(3)))
        od = np.array([S.compose(T, p) for p in B[n]['odom'][kf]])
        b.plot(t, 100 * np.hypot(*(od[:, :2] - G[:, :2]).T), ls, color=C['est2'], label=f'{n} EKF /odom')
    b.set(xlabel='time since first scan [s]', ylabel='position error, start-anchored [cm]', title='Error against /odom_gt')
    b.legend(fontsize=7, ncol=2)
    fs.save(fig, FIG / 'bag_odometry')


def basin(r):
    bs = r['basin']; fig, (a, b) = plt.subplots(1, 2, figsize=(9, 3.2))
    a.plot(bs['trans_m'], 100 * np.array(bs['trans_ok']), 'o-', color=C['est'])
    a.set(xlabel='initial translation error [m]', ylabel='converged to < 2 cm, < 0.5° [%]', title='Translation offset (yaw exact)', ylim=(-5, 105))
    b.plot(bs['yaw_deg'], 100 * np.array(bs['yaw_ok']), 'o-', color=C['est'])
    b.set(xlabel='initial yaw error [deg]', title='Yaw offset (translation exact)', ylim=(-5, 105))
    for ax in (a, b):
        ax.axhline(95, color=C['plan'], lw=0.8, ls='--')
    a.text(0.75, 88, '95 %', color=C['plan'], fontsize=8)
    fs.save(fig, FIG / 'basin')


def hit_push(maps, occ, vis, r):
    fig, axs = plt.subplots(1, 3, figsize=(11, 3.6))
    for ax, push in zip(axs, (0.0, 0.025, 0.05)):
        sc = r[f'map_true_pose_push{int(push * 1000)}mm_w2']
        cell_compare(ax, maps[push], occ, vis, f'hit moved {push * 100:.1f} cm: IoU {sc["iou"]:.2f}')
        ax.set(xlim=(0.3, 2.0), ylim=(-1.6, 0.0))
    axs[0].text(0.35, -1.5, 'green: occupied and true\nred: occupied, truth free\ngrey: true, not occupied', fontsize=7.5,
                bbox=dict(fc='white', ec=C['grid']))
    fs.save(fig, FIG / 'hit_push')


# ---- intermediate ---------------------------------------------------------------------------------------------------------

def loop_graph(L, res, occ, r):
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.6))
    for ax, rmax in zip(axs, (4.0, 15.0)):
        arena(ax, occ, 0.7)
        sl0, _ = res[(rmax, False)]; sl1, _ = res[(rmax, True)]
        ax.plot(L['P'][:, 0], L['P'][:, 1], color=C['gt'], lw=2.4, label='ground truth')
        ax.plot(sl0.g.x[:, 0], sl0.g.x[:, 1], color=C['est'], lw=1.1,
                label=f'no loop closure: ATE {100 * r[f"loop_r{int(rmax)}_nolc"]["ate_m"]:.1f} cm')
        ax.plot(sl1.g.x[:, 0], sl1.g.x[:, 1], color=C['est2'], lw=1.1,
                label=f'with loop closure: ATE {100 * r[f"loop_r{int(rmax)}_lc"]["ate_m"]:.1f} cm')
        X = sl1.g.x
        for i, j, _, _, kind in sl1.g.edges:
            if kind == 'loop':
                ax.plot(*X[[i, j], :2].T, color=C['est2'], lw=0.5, alpha=0.6)
        ax.plot(*X[0, :2], 'o', color=C['ink'], ms=4); ax.text(X[0, 0] + 0.15, X[0, 1] - 0.4, 'start A', fontsize=8)
        ax.set(title=f'Closed MuJoCo loop, lidar range {rmax:.0f} m ({r[f"loop_r{int(rmax)}_lc"]["n_closures"]} closures)',
               xlim=(-6.2, 6.2), ylim=(-5.2, 5.2))
        ax.legend(loc='center', bbox_to_anchor=(0.5, 0.32), fontsize=7.5)
        # zoom on the revisit
        ins = ax.inset_axes([0.25, 0.55, 0.5, 0.3]); kf0 = np.array(sl0.kf_idx[0])
        ins.plot(L['P'][:, 0], L['P'][:, 1], color=C['gt'], lw=2.4); ins.plot(*sl0.g.x[:, :2].T, color=C['est'], lw=1)
        ins.plot(*sl1.g.x[:, :2].T, color=C['est2'], lw=1)
        ins.set(xlim=(-0.6, 1.7), ylim=(-4.15, -3.55), xticks=[], yticks=[]); ins.set_title('end of the revisit, x = -0.6..1.7 m', fontsize=7)
    fs.save(fig, FIG / 'loop_trajectories')


def gn_figure(res, r):
    sl, _ = res[(4.0, True)]; H = sl.g.hessian()
    fig, (a, b) = plt.subplots(1, 2, figsize=(10, 4))
    a.semilogy(range(len(r['gn_cost_hist'])), np.array(r['gn_cost_hist']), 'o-', color=C['est'])
    a.axhline(r['scipy_cost'], color=C['gt'], ls='--', lw=1)
    a.text(0.4, r['scipy_cost'] * 1.6, 'scipy LM optimum', color=C['gt'], fontsize=8)
    a.set(xlabel='Gauss-Newton iteration', ylabel='cost $\\frac{1}{2}\\sum e^\\top\\Omega e$',
          title=f'Batch solve from dead reckoning, {r["graph_size"][0]} nodes, {r["graph_size"][1]} edges')
    b.spy(np.abs(H) > 0, markersize=0.3, color=C['ink'])
    b.set(title='Non-zero 3x3 blocks of $H=J^\\top\\Omega J$', xlabel='column (3 per node)', ylabel='row'); b.grid(False)
    fs.save(fig, FIG / 'gn_sparsity')


def loop_maps(L, res, occ, vis, r):
    import validate as V
    fig, axs = plt.subplots(1, 3, figsize=(14, 4.2))
    sl0, sc0 = res[(4.0, False)]; sl1, sc1 = res[(4.0, True)]; kf = np.array(sl1.kf_idx[0])
    for ax, (cls, t) in zip(axs, ((V.make_map(sl0, [sc0]), f'no loop closure, IoU {r["loop_r4_nolc"]["map"]["iou"]:.2f}'),
                                  (V.make_map(sl1, [sc1]), f'with loop closure, IoU {r["loop_r4_lc"]["map"]["iou"]:.2f}'),
                                  (V.make_map(sl1, [sc1], L['P'][kf]), f'true poses, IoU {r["loop_true_pose_map"]["iou"]:.2f}'))):
        cell_compare(ax, cls, occ, vis, t); ax.set(xlim=(-6.2, 6.2), ylim=(-5.2, 5.2))
    fig.suptitle('Occupied cells from 154 keyframes, lidar range 4 m (green: right, red: truth free, grey: missed)', fontsize=9.5)
    fs.save(fig, FIG / 'loop_maps')


def range_sweep(r):
    import validate as V
    rs = V.RMAX_SWEEP; fig, ax = plt.subplots(figsize=(6.4, 3.6))
    a0 = [100 * r[f'loop_r{int(x)}_nolc']['ate_m'] for x in rs]; a1 = [100 * r[f'loop_r{int(x)}_lc']['ate_m'] for x in rs]
    ax.semilogy(rs, a0, 'o-', color=C['est'], label='no loop closure'); ax.semilogy(rs, a1, 's-', color=C['est2'], label='with loop closure')
    for x, y in zip(rs, a1):
        w = r[f'loop_r{int(x)}_lc']['n_wrong']; n = r[f'loop_r{int(x)}_lc']['n_closures']
        ax.annotate(f'{w}/{n} wrong', (x, y), xytext=(4, -12), textcoords='offset points', fontsize=7,
                    color=C['bad'] if w else C['muted'])
    ax.set(xlabel='lidar maximum range [m]', ylabel='ATE after SE(2) alignment [cm]', title='Same loop, shorter lidar')
    ax.invert_xaxis(); ax.legend(fontsize=8)
    fs.save(fig, FIG / 'range_sweep')


def nees_figure(r):
    from scipy.stats import chi2
    fig, ax = plt.subplots(figsize=(6.4, 3.6)); bins = np.linspace(0, 20, 41)
    ax.hist(r['nees_loop4_all']['odom'], bins, density=True, histtype='step', color=C['est'], label='MuJoCo loop, odometry edges')
    ax.hist(r['nees_loop4_all']['loop'], bins, density=True, histtype='step', color=C['est2'], label='MuJoCo loop, closure edges')
    xs = np.linspace(0.05, 20, 200); ax.plot(xs, chi2.pdf(xs, 3), color=C['gt'], lw=2, label='$\\chi^2_3$ (consistent)')
    ax.set(xlabel='NEES $e^\\top\\Omega e$ per edge, against the true relative pose', ylabel='density',
           title=f'Hessian information: mean NEES {r["nees_odom_loop4"]:.1f} (loop), {r["nees_odom_bags"]:.0f} (bags)')
    ax.legend(fontsize=8)
    fs.save(fig, FIG / 'nees')


# ---- advanced -------------------------------------------------------------------------------------------------------------

def robust_figure(L, r, rob, inj, occ):
    import validate as V
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.3))
    u = np.linspace(0, 8, 400); k = V.K_ROBUST; s = u ** 2
    a = axs[0]
    for name, rho, w, col in (('least squares', 0.5 * s, np.ones_like(s), C['bad']),
                              ('Huber', np.where(u <= k, 0.5 * s, k * u - 0.5 * k * k), np.where(u <= k, 1, k / np.maximum(u, 1e-9)), C['est']),
                              ('Cauchy', 0.5 * k * k * np.log1p(s / k ** 2), 1 / (1 + s / k ** 2), C['est2'])):
        a.plot(u, rho, color=col, label=f'{name} cost'); a.plot(u, 10 * w, '--', color=col, lw=0.9)
    a.axvline(k, color=C['muted'], lw=0.7); a.text(k + 0.1, 25, f'k = {k:.2f}', fontsize=8, color=C['muted'])
    a.set(xlabel='$\\sqrt{e^\\top\\Omega e}$ (sigmas)', ylabel='cost (solid);  10 x IRLS weight (dashed)', ylim=(0, 32),
          title='Kernels on one closure edge'); a.legend(fontsize=7.5)
    b = axs[1]; counts = [int(c) for c in r['inject']['l2']]
    for kern, col in (('l2', C['bad']), ('huber', C['est']), ('cauchy', C['est2'])):
        b.semilogy(counts, [100 * r['inject'][kern][str(c)] for c in counts], 'o-', color=col, label=f'{kern}, Hessian $\\Omega$')
        b.semilogy(counts, [100 * r['inject_fixed'][kern][str(c)] for c in counts], 'o--', color=col, lw=0.8, ms=3,
                   label=f'{kern}, fixed sigmas')
    b.set(xlabel=f'false closures added (to {r["inject_true_closures"]} true ones)', ylabel='ATE [cm], mean of 3 seeds',
          title='Injected false closures, 15 m lidar'); b.legend(fontsize=6.5, ncol=2)
    c = axs[2]; arena(c, occ, 0.7); c.plot(L['P'][:, 0], L['P'][:, 1], color=C['gt'], lw=2.4, label='ground truth')
    for kern, col in (('l2', C['est']), ('cauchy', C['est2'])):
        sl, _, w, wrong = rob[kern]; X = sl.g.x
        c.plot(X[:, 0], X[:, 1], color=col, lw=1, label=f'{kern}: ATE {100 * r["robust3"][kern]["ate_m"]:.0f} cm, '
               f'{r["robust3"][kern]["n_wrong"]}/{r["robust3"][kern]["n_closures"]} closures wrong')
    sl, _, w, wrong = rob['l2']; X = sl.g.x; li = [(i, j) for i, j, _, _, kd in sl.g.edges if kd == 'loop']
    for (i, j), bad in zip(li, wrong):
        if bad:
            c.plot(*X[[i, j], :2].T, color=C['bad'], lw=0.8)
    c.set(title='Lidar range 3 m: wrong closures (red) occur by themselves', xlim=(-6.2, 6.2), ylim=(-5.2, 5.2))
    c.legend(fontsize=7, loc='center')
    fs.save(fig, FIG / 'robust')


def multi_figure(B, r, ms, merged, occ, vis):
    import validate as V
    fig, axs = plt.subplots(1, 2, figsize=(13, 4.8))
    a = axs[0]; arena(a, occ, 0.6); X = ms.g.x; sess = np.array(ms.sess)
    for s_, (n, ls) in enumerate(zip(V.BAGS, LS)):
        a.plot(*X[sess == s_, :2].T, ls, color=C['est'], lw=1.2, label=f'{n}: ATE {100 * r["multi_ate_m"][s_]:.1f} cm')
    for i, j, _, _, kd in ms.g.edges:
        if kd == 'loop' and sess[i] != sess[j]:
            a.plot(*X[[i, j], :2].T, color=C['est2'], lw=0.4, alpha=0.5)
    a.plot([], [], color=C['est2'], lw=0.8, label=f'{r["multi_inter_closures"]} inter-session closures')
    a.set(title='Three sessions, one graph', xlim=(-5.6, 4.8), ylim=(-4.2, 3.9)); a.legend(fontsize=7.5, loc='lower right')
    st_iou = ', '.join('%.2f' % v['iou'] for v in r['slam_toolbox_map'].values())
    b = axs[1]; cell_compare(b, merged, occ, vis, f'merged map, IoU {r["multi_map"]["iou"]:.2f} (slam_toolbox w1..w3: {st_iou})')
    b.set(xlim=(-6.2, 6.2), ylim=(-5.2, 5.2))
    fs.save(fig, FIG / 'multi_session')
    st = V.slam_toolbox_classes(B['w2'], occ.shape)
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.2)); m0 = r['multi_map_push0']
    cell_compare(axs[0], st, occ, vis, f'slam_toolbox /slam/map, w2: IoU {r["slam_toolbox_map"]["w2"]["iou"]:.2f}')
    cell_compare(axs[1], V.make_map(ms, [B[n]['scans'] for n in V.BAGS], push=0.0), occ, vis,
                 f'this module, w1+w2+w3, no hit push: IoU {m0["iou"]:.2f}')
    cell_compare(axs[2], merged, occ, vis, f'this module, half-cell hit push: IoU {r["multi_map"]["iou"]:.2f}')
    for ax in axs:
        ax.set(xlim=(-1.0, 2.2), ylim=(-1.6, 1.6))
    fs.save(fig, FIG / 'vs_slam_toolbox')


def all_figures(B, L, r, runs, maps, res, rob, inj, ms, merged):
    import validate as V
    occ, vis = V.truth()
    method_diagram(); bag_odometry(B, runs, occ); basin(r); hit_push(maps, occ, vis, r)
    loop_graph(L, res, occ, r); gn_figure(res, r); loop_maps(L, res, occ, vis, r); range_sweep(r); nees_figure(r)
    robust_figure(L, r, rob, inj, occ); multi_figure(B, r, ms, merged, occ, vis)


# ---- videos ---------------------------------------------------------------------------------------------------------------

class OverlayRecorder(sim.Recorder):
    """sim.Recorder with extra scene geoms (scan points, map points, trajectory) and a caption burnt into each frame."""
    overlay = None; caption = ''

    def render(self, d):
        if not self.ok:
            return None
        self.renderer.update_scene(d, camera=self.cam, scene_option=self.opt)
        if self.overlay is not None:
            self.overlay(self.renderer.scene)
        img = Image.fromarray(self.renderer.render()); dr = ImageDraw.Draw(img)
        try:
            font = ImageFont.truetype('DejaVuSans.ttf', 17)
        except OSError:
            font = ImageFont.load_default()
        dr.rectangle([0, 0, self.w, 30], fill=(255, 255, 255)); dr.text((10, 6), self.caption, fill=(30, 30, 30), font=font)
        return np.asarray(img)


def _geom(scn, gtype, size, pos, rgba, mat=None):
    if scn.ngeom >= scn.maxgeom:
        return
    mujoco.mjv_initGeom(scn.geoms[scn.ngeom], gtype, size, pos, (np.eye(3) if mat is None else mat).ravel(), rgba); scn.ngeom += 1


def _line(scn, a, b, rgba, width=2.0):
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]; mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_LINE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), rgba)
    mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_LINE, width, np.asarray(a, float), np.asarray(b, float)); scn.ngeom += 1


def _rgba(hexcol, a=1.0):
    h = hexcol.lstrip('#'); return [int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)] + [a]


def _map_points(sl, X, upto, voxel=0.1):
    """Keyframe points (voxel-downsampled already) at the current estimate X, merged on a voxel grid: what the map would
    look like if built now."""
    pts = [S.transform(sl.kf_pts[i], X[i]) for i in range(min(upto, len(X)))]
    return S.voxel_downsample(np.vstack(pts), voxel) if pts else np.zeros((0, 2))


def _video(m, d, path, frames, title, sessions):
    """frames: list of (true pose, gait time, Slam, history index, scan points robot frame, caption). Overview camera."""
    rec = OverlayRecorder(m, path, width=960, height=540, fps=20)
    if not rec.ok:
        return None
    rec.cam.type = mujoco.mjtCamera.mjCAMERA_FREE; rec.cam.lookat[:] = (0, -0.4, 0); rec.cam.distance = 12.0
    rec.cam.elevation = -70; rec.cam.azimuth = 90
    for i in range(m.ngeom):                       # translucent arena so the map drawn at the wall feet stays visible
        if m.geom_group[i] == Wd.ARENA_GROUP:
            m.geom_rgba[i, 3] = 0.35
    gait = Wd.Gait(m, d); est, est2, gt = _rgba(C['est']), _rgba(C['est2']), _rgba(C['plan'])
    state = {}

    def overlay(scn):
        sl, h, pts, P = state['sl'], state['h'], state['pts'], state['P']
        if h is not None:
            X = h[2]; upto = len(X)
            for p in _map_points(sl, X, upto):
                _geom(scn, mujoco.mjtGeom.mjGEOM_BOX, [0.04, 0.04, 0.06], [p[0], p[1], 0.06], est)
            for s_ in range(sessions):
                idx = [i for i in range(upto) if sl.sess[i] == s_]
                for a, b in zip(idx[:-1], idx[1:]):
                    _line(scn, [*X[a, :2], 0.05], [*X[b, :2], 0.05], est, 3)
            for i, j, _, _, kd in sl.g.edges:
                if kd == 'loop' and i < upto and j < upto:
                    _line(scn, [*X[i, :2], 0.06], [*X[j, :2], 0.06], est2, 1.5)
        for p in S.transform(pts, P)[::3]:
            _geom(scn, mujoco.mjtGeom.mjGEOM_SPHERE, [0.05, 0, 0], [p[0], p[1], 0.35], est2)
    rec.overlay = overlay
    for f, (P, tg, sl, hi, pts, cap) in enumerate(frames):
        Wd.pose_robot(m, d, P, gait.q(tg), gait.z)
        state.update(sl=sl, h=sl.history[hi] if hi is not None else None, pts=pts, P=P)
        rec.caption = cap; d.time = f / rec.fps; rec(m, d)
    out = rec.close()
    rec.still(d, path.with_suffix('.png'))
    return out


def _caption_loop(sl, hi, t, title, G):
    """G: true poses of all keyframes in graph order; the caption gives the newest keyframe's current position error."""
    if hi is None:
        return f'{title}   t = {t:4.1f} s'
    X = sl.history[hi][2]; n = len(X)
    nl = sum(1 for e in sl.g.edges if e[4] == 'loop' and max(e[0], e[1]) < n)
    err = 100 * math.hypot(*(X[-1, :2] - G[n - 1, :2]))
    return f'{title}   t = {t:4.1f} s   keyframes {n}   closures {nl}   newest keyframe error {err:4.1f} cm'


def videos(B, L, res, ms):
    import validate as V
    out = {}
    m, d = Wd.arena_model()
    # 1: the MuJoCo loop at 4 m range; blue = map and trajectory from the current graph estimate, violet = live scan and closures
    sl, scans = res[(4.0, True)]; kt = [h[1] for h in sl.history]; T = L['t'][-1]; nf = 24 * 20
    G = L['P'][np.array(sl.kf_idx[0])]
    frames = []
    for f in range(nf):
        t = T * f / (nf - 1); k = min(int(round(t / 0.1)), len(L['t']) - 1)
        hi = int(np.searchsorted(kt, k, side='right') - 1)
        frames.append((L['P'][k], t, sl, hi if hi >= 0 else None, scans[k],
                       _caption_loop(sl, hi if hi >= 0 else None, t, 'MuJoCo loop, lidar 4 m', G)))
    p = _video(m, d, MEDIA / 'loop_closure.mp4', frames, '', 1); out['video_loop'] = str(p) if p else None
    # 2: the three bags in one graph
    kt = [(h[0], h[1]) for h in ms.history]; frames = []; G = V.kf_true(ms, [B[n]['gt'] for n in V.BAGS]); tot = sum(B[n]['t'][-1] - B[n]['t'][0] for n in V.BAGS)
    for f in range(nf):
        tau = tot * f / (nf - 1); s_ = 0
        while s_ < 2 and tau > B[V.BAGS[s_]]['t'][-1] - B[V.BAGS[s_]]['t'][0]:
            tau -= B[V.BAGS[s_]]['t'][-1] - B[V.BAGS[s_]]['t'][0]; s_ += 1
        b = B[V.BAGS[s_]]; k = min(int(np.searchsorted(b['t'] - b['t'][0], tau)), len(b['t']) - 1)
        hi = max(i for i, h in enumerate(kt) if h <= (s_, k)) if any(h <= (s_, k) for h in kt) else None
        frames.append((b['gt'][k], tau, ms, hi, b['scans'][k], _caption_loop(ms, hi, tau, f'bags w1+w2+w3, session {V.BAGS[s_]}', G)))
    p = _video(m, d, MEDIA / 'multi_session.mp4', frames, '', 3); out['video_multi'] = str(p) if p else None
    sizes = [pathlib.Path(v).stat().st_size for v in out.values() if v]
    out['media_mp4_under_6MB'] = float(bool(sizes) and max(sizes) < 6e6); out['media_mp4_bytes'] = sizes
    return out
