#!/usr/bin/env python3
"""Score a mapping run: the saved map against the true arena map, and the robot's path on /odom and on slam_toolbox's pose
against ground truth. Draws figures/NAME.png. No ROS needed.
usage: python3 projects/p07_build-a-map/analyze.py [--name NAME]      (reads results/NAME.csv and maps/NAME.yaml)
The first logged row gives where each estimate's frame sits in the world (the true pose and the estimate at the same tick),
the same anchoring explore.py uses. 'placed' scores the map with that anchor, 'fitted' after a rigid point-to-line fit of its
occupied cells onto the true outline. How far the fit moves the map is the error of the anchor plus any rigid map error."""
import argparse, csv, math, pathlib, sys

import warnings
from typing import cast
warnings.filterwarnings('ignore', 'Unable to import Axes3D')     # harmless: two matplotlib installs on this machine
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'p06_avoid-obstacles')]
import arena2d  # noqa: E402
import mapcmp  # noqa: E402
import reactive  # noqa: E402
import route  # noqa: E402

TRUTH = HERE.parents[1] / 'src/go2_nav_sim/maps/arena.yaml'


def track(rows, keys, anchor=None):
    p = [tuple(float(r[k]) for k in keys) for r in rows]
    return np.array([reactive.compose(anchor, q) if anchor else q for q in p])


def main():
    ap = argparse.ArgumentParser(usage=__doc__)
    ap.add_argument('--name', default='my_map')
    ap.add_argument('--until', type=float, default=1e9, help='score only the first UNTIL seconds of the log')
    a = ap.parse_args()
    rows = [r for r in csv.DictReader(open(HERE / 'results' / f'{a.name}.csv')) if float(r['t']) <= a.until]
    ok = [i for i, r in enumerate(rows) if r['slam_x'] != 'nan']
    gt = track(rows, ('gt_x', 'gt_y', 'gt_yaw'))
    keys = ('x', 'y', 'yaw'), ('slam_x', 'slam_y', 'slam_yaw')
    at = lambda k: reactive.compose(tuple(gt[ok[0]]), reactive.inverse(tuple(track(rows[ok[0]:ok[0] + 1], k)[0])))
    odom = track(rows, keys[0], at(keys[0]))
    anchor = at(keys[1])                                         # the SLAM map frame in the world
    slam_t = track([rows[i] for i in ok], keys[1], anchor)

    walked = np.sum(np.hypot(*np.diff(gt[:, :2], axis=0).T))
    print(f'run {a.name}: {float(rows[-1]["t"]):.0f} s simulated, {walked:.1f} m walked (true path), '
          f'legs ended in timeout: {len({r["leg"] for r in rows if r["phase"] == "timeout"})}')
    for name, est, idx in (('odom', odom, range(len(rows))), ('slam', slam_t, ok)):
        e = np.hypot(*(est[:, :2] - gt[list(idx), :2]).T)
        h = np.degrees(np.abs(np.angle(np.exp(1j * (est[:, 2] - gt[list(idx), 2])))))     # wrapped heading error
        ate = np.hypot(*(mapcmp.transform(est[:, :2], mapcmp.fit_se2(est[:, :2], gt[list(idx), :2])) - gt[list(idx), :2]).T)
        print(f'  {name:4s} error vs ground truth: position rms {np.sqrt(np.mean(e**2)):.3f} m, max {e.max():.3f} m, '
              f'end {e[-1]:.3f} m; heading max {h.max():.1f} deg, end {h[-1]:.1f} deg; '
              f'ATE (rigidly aligned) rms {np.sqrt(np.mean(ate**2)):.3f} m')
    path = HERE / 'maps' / f'{a.name}.yaml'
    fig, axes = plt.subplots(1, 2 if path.exists() else 1, figsize=(13 if path.exists() else 6.5, 5.4), squeeze=False)
    ax1, ax2 = axes[0][0], axes[0][-1]
    draw_route(ax1, gt, odom, slam_t, walked)
    if path.exists():
        draw_map(ax2, *score_map(path, anchor))
    fig.tight_layout()
    (HERE / 'figures').mkdir(exist_ok=True)
    fig.savefig(HERE / 'figures' / f'{a.name}.png', dpi=110, bbox_inches='tight')
    print(f'figure: {HERE / "figures" / (a.name + ".png")}')


def score_map(path, anchor):
    truth, slam = mapcmp.load(TRUTH), mapcmp.load(path)
    outline, _ = mapcmp.visible_outline(truth, route.A)
    fit, matches, rms = mapcmp.align(slam, mapcmp.centres(truth, outline), guess=anchor)
    d = np.subtract(fit[:2], anchor[:2])
    print(f'  fit moves the placed map by {np.hypot(*d):.3f} m and {math.degrees(reactive.wrap(fit[2] - anchor[2])):+.2f} deg '
          f'({matches} cells matched, rms {rms * 100:.1f} cm)')
    for i, (k, pose) in enumerate((('placed', anchor), ('fitted', fit))):
        s = mapcmp.scores(slam, pose, truth, route.A)
        if i == 0:
            print(f'  {"":7s}' + ''.join(f'{k:>16s}' for k in s))
        print(f'  {k:7s}' + ''.join(f'{v:16.3f}' for v in s.values()))
    return truth, outline, mapcmp.resample(slam, fit, truth)


def arena(ax, fill):
    for cx, cy, sx, sy in arena2d.RECTS:
        ax.add_patch(plt.Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, fc=fill, ec='0.45', lw=0.8))
    for cx, cy, r in arena2d.CIRCLES:
        ax.add_patch(plt.Circle((cx, cy), r, fc=fill, ec='0.45', lw=0.8))
    ax.set_aspect('equal'); ax.set_xlim(-6.3, 6.3); ax.set_ylim(-5.3, 5.3); ax.set_xlabel('x (m)')


def draw_route(ax1, gt, odom, slam_t, walked):
    arena(ax1, '0.85')
    ax1.plot(*gt[:, :2].T, color='0.3', lw=2.2, label='ground truth')
    ax1.plot(*odom[:, :2].T, color='tab:blue', lw=1, label='/odom')
    ax1.plot(*slam_t[:, :2].T, color='tab:purple', lw=1, ls='--', label='slam_toolbox (map -> base_footprint)')
    ax1.plot(*np.array(route.WAYPOINTS).T, 'k+', ms=8, label='waypoints')
    ax1.plot(*route.A, 'o', color='tab:green', ms=7, label='A (start and end)')
    ax1.set_ylabel('y (m)'); ax1.legend(loc='upper center', bbox_to_anchor=(0.5, -0.1), ncol=3, fontsize=8); ax1.set_title(f'Route, {walked:.1f} m')


def draw_map(ax2, truth, outline, g):
    arena(ax2, 'none')
    occ, near = g == mapcmp.OCC, cast(np.ndarray, mapcmp.ndimage.binary_dilation(outline, np.ones((3, 3), bool)))  # scipy has no stubs: bool array
    img = np.full(g.shape + (3,), 0.88)                          # unknown
    img[g == mapcmp.FREE] = 1.0
    img[occ & near] = (0.0, 0.0, 0.0)
    img[occ & ~near] = (0.85, 0.1, 0.1)
    ext = [truth[2][0], truth[2][0] + g.shape[1] * truth[1], truth[2][1], truth[2][1] + g.shape[0] * truth[1]]
    ax2.imshow(img, origin='lower', extent=ext, interpolation='nearest')
    ax2.set_title('Saved map after the fit. Occupied: black within one cell (5 cm)\n'
                  'of the true outline, red further. White free, light grey unknown.')
    ax2.title.set_fontsize(9)


if __name__ == '__main__':
    main()
