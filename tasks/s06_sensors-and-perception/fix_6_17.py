#!/usr/bin/env python3
"""6.17 platform height and edges, with the far edge bracketed instead of read off the last row of points.
usage: python3 fix_6_17.py [runs] [out-name]   (writes results/<out-name>.json and figures/6.17_*; each run is a fresh simulator)
A depth image samples the top at discrete rows. In every image column the last row that hits the top gives a point
x_lo <= far edge, and the next row, which already misses it, gives the point x_hi where that ray would have met the top
surface (the plane parallel to the fitted top through the hit point; the fitted offset itself is not used: at a grazing 0.05 rad
2 mm of height error moves a point 4 cm along the floor): x_lo <= far edge <= x_hi (per column; the medians over the central columns are used). One view has x_hi - x_lo = one row spacing (0.09 m at A). The robot
then steps forward a few times (ground truth pose each view); the rows land elsewhere on the edge each time and the nearer
views have finer spacing, so the mean of the views' midpoints is much closer than any one view's. Height, near, right and left edges are
the unchanged estimator of run.py 6.17 on the first view (their errors were <= 0.016 m in every run)."""
import json, math, pathlib, sys
import numpy as np
import run as R
from run import rclpy, pc, fs, plt, worlds, CAM, camera_K, depth_array, Image, RELIABLE

STEPS = (0.0, 0.1, 0.2, 0.3, 0.4, 0.5)        # forward distance from A of each view [m]; far edge is 2.2 m ahead of the camera at A


def view(n):
    ms = n.grab(Image, 'camera/depth/image_raw', RELIABLE, n=3)
    g = n.pose()
    fx, fy, cx, cy = camera_K(n, 'camera/depth/camera_info')
    D = np.nanmedian(np.stack([depth_array(m) for m in ms]), axis=0)
    P = pc.backproject(D, fx, fy, cx, cy, zmax=4.0)
    r = pc.platform_from_points(P)
    return D, P, r, g, (fx, fy, cx, cy)


def to_world(T, g):
    _, x, y, z, roll, pitch, yaw, _ = g
    cxw, cyw = x + CAM[0] * math.cos(yaw), y + CAM[0] * math.sin(yaw)
    return (cxw + math.cos(yaw) * T[:, 0] - math.sin(yaw) * T[:, 1], cyw + math.sin(yaw) * T[:, 0] + math.cos(yaw) * T[:, 1])


def far_interval(D, P, r, g, K):
    """[x_lo, x_hi] in world x that must contain the far edge, from the last hit and the first miss in each image column."""
    fx, fy, cx, cy = K
    nf, df = r['floor']; nt, dt = r['top']
    ok = np.isfinite(D) & (D > 0) & (D <= 4.0)
    flat = np.nonzero(ok.ravel())[0][r['top_mask']]
    v, u = np.divmod(flat, D.shape[1])
    Xlo = to_world(pc.ground_frame(P[r['top_mask']], nf, df), g)[0]
    lo, hi = [], []
    ucols = np.unique(u)
    ucols = ucols[(ucols > np.percentile(ucols, 25)) & (ucols < np.percentile(ucols, 75))]   # columns well inside the platform
    for c in ucols:
        m = u == c
        j = np.argmin(np.where(m, v, 10**6))                  # far-most hit in this column (smallest row)
        ray = np.array([(c - cx) / fx, (v[j] - 1 - cy) / fy, 1.0])
        t = (nt @ P[r['top_mask']][j]) / (nt @ ray)           # ray meets the plane parallel to the top's that holds the hit point
        lo.append(Xlo[j]); hi.append(to_world(pc.ground_frame((t * ray)[None], nf, df), g)[0][0])
    return float(np.median(lo)), float(np.median(hi)), float(np.std(np.array(lo) - np.median(lo)))


def one(n, fig=None):
    px, py, sx, sy, ph = worlds.PLATFORM
    x_far = px + sx / 2
    views = []
    start = n.pose()
    for k, s in enumerate(STEPS):
        if k:                                                   # walk to s metres beyond A, then stand still
            t0 = n.now()
            while True:
                g = n.pose()
                if math.hypot(g[1] - start[1], g[2] - start[2]) >= s or n.now() - t0 > 20: break
                n.drive(0.2, 0.0, 0.25)
            n.stand(3.0)
        D, P, r, g, K = view(n)
        lo, hi, w = far_interval(D, P, r, g, K)
        if abs(r['height'] - ph) > 0.02 or not r['detected']:    # closer than ~1 m the near edge leaves the image and the top is lost
            break
        views.append(dict(lo=lo, hi=hi, width=hi - lo, med_width=w, r=r, P=P, g=g, walked=math.hypot(g[1] - start[1], g[2] - start[2])))
    lo = max(v['lo'] for v in views); hi = min(v['hi'] for v in views)
    est_far = float(np.mean([(v['lo'] + v['hi']) / 2 for v in views]))      # each view's midpoint is within half its interval
    # the other edges and the height: run.py 6.17's estimator on the first view
    v0 = views[0]; r0 = v0['r']; nf, df = r0['floor']
    X, Y = to_world(pc.ground_frame(v0['P'][r0['top_mask']], nf, df), v0['g'])
    est = dict(near_x=np.percentile(X, 1), far_x=est_far, right_y=np.percentile(Y, 1), left_y=np.percentile(Y, 99))
    true = dict(near_x=px - sx / 2, far_x=x_far, right_y=py - sy / 2, left_y=py + sy / 2)
    err = {k: float(est[k] - true[k]) for k in est}
    m = dict(height_m=r0['height'], height_error_m=abs(r0['height'] - ph), edges_est_m={k: float(v) for k, v in est.items()}, edge_errors_m=err,
             max_edge_error_m=max(abs(e) for e in err.values()), far_x_error_m=err['far_x'],              n_views=len(views), mid_spread_m=float(np.std([(v['lo'] + v['hi']) / 2 for v in views])),
             far_edge_in_every_view_interval=bool(all(v['lo'] <= x_far <= v['hi'] for v in views)),
             view_intervals=[dict(walked_m=v['walked'], lo=v['lo'], hi=v['hi'], width=v['width'], err_mid=(v['lo'] + v['hi']) / 2 - x_far) for v in views])
    if fig:
        f, ax = plt.subplots(figsize=(5.6, 3.4))
        for i, v in enumerate(views):
            ax.plot([v['lo'], v['hi']], [i, i], color=fs.C['plan'], lw=4, solid_capstyle='butt', label='one view: last hit to first miss' if i == 0 else None)
        ax.plot([est_far], [len(views) + 0.3], 'o', color=fs.C['est'], label='estimate: mean of the midpoints')
        ax.axvline(x_far, color=fs.C['gt'], ls='--', label='true far edge')
        ax.set_yticks(range(len(views))); ax.set_yticklabels([f'{v["walked"]:.2f} m' for v in views]); ax.set_ylabel('walked beyond A')
        ax.set_xlabel('world x [m]'); ax.legend(fontsize=7.5, loc='upper center', bbox_to_anchor=(0.5, -0.2), ncol=3); ax.set_title('6.17 far edge bracketed from several views')
        m['figure'] = R.save(f, fig)
        f, ax = plt.subplots(figsize=(5.0, 4.0))
        ax.scatter(X[::5], Y[::5], s=0.5, color=fs.C['plan'], rasterized=True, label='top-plane points, view at A (every 5th)')
        ax.add_patch(plt.Rectangle((true['near_x'], true['right_y']), sx, sy, fill=False, ec=fs.C['gt'], lw=1.5, ls='--', label='true platform'))
        ax.add_patch(plt.Rectangle((est['near_x'], est['right_y']), est['far_x'] - est['near_x'], est['left_y'] - est['right_y'],
                                   fill=False, ec=fs.C['est'], lw=1.2, label='estimated edges'))
        ax.set_aspect('equal'); ax.set_xlim(-4.5, -1.3); ax.set_ylim(-4.6, -2.4); ax.legend(loc='upper left', fontsize=7.5)
        ax.set_xlabel('world x [m]'); ax.set_ylabel('world y [m]')
        ax.set_title(f'6.17 height {r0["height"] * 100:.1f} cm (true {ph * 100:.0f} cm), far edge from {len(views)} views')
        m['figure_top_view'] = R.save(f, '6.17_platform_edges')
    return m


if __name__ == '__main__':
    runs = int(sys.argv[1]) if len(sys.argv) > 1 else 3
    name = sys.argv[2] if len(sys.argv) > 2 else '6.17_fix'
    acc = R.ACC['6.17']; res = []
    rclpy.init(); n = R.Probe()
    try:
        for k in range(runs):
            R.start_stack(n, 'platform')
            m = one(n, '6.17_far_edge_intervals' if k == 0 else None); n.send(0.0)
            ok = {c: R.passes(m[c], r) for c, r in acc['checks'].items()}
            res.append(dict(metrics=m, checks=ok, passed=all(ok.values())))
            print(f'run {k+1}/{runs}', 'passed' if res[-1]['passed'] else 'failed', 'h_err', round(m['height_error_m'], 4), 'max_edge', round(m['max_edge_error_m'], 4),
                  'far', round(m['far_x_error_m'], 4), 'nviews', m['n_views'], 'in every interval', m['far_edge_in_every_view_interval'],
                  [(round(v['walked_m'], 2), round(v['width'], 3)) for v in m['view_intervals']], flush=True)
    finally:
        n.send(0.0)
        (R.RES / f'{name}.json').write_text(json.dumps(R.jsonable(dict(runs=res, passed=sum(r['passed'] for r in res), total=len(res))), indent=2) + '\n')
