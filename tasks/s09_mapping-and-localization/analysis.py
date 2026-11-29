"""Scores and figures of stage 9 from the logs and maps that run.py writes. No ROS, so tests/ can check it.
The map comparison is project 7's mapcmp.py (load, resample onto the true grid, rigid fit, scores); the SE(2) helpers are
project 6's reactive.py. A log is a CSV of projects/p07_build-a-map/explore.py: per 20 Hz tick /odom, the true pose in the
world frame and the estimate TF map -> base_footprint (slam_toolbox's or AMCL's)."""
import csv, pathlib, sys

import warnings
warnings.filterwarnings('ignore', 'Unable to import Axes3D')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
P = HERE.parents[1] / 'projects'
sys.path[:0] = [str(HERE / 'worlds'), str(P / 'p07_build-a-map'), str(P / 'p06_avoid-obstacles')]
import make_worlds as mw  # noqa: E402
import mapcmp  # noqa: E402
import reactive  # noqa: E402

GT, ODOM, EST = '0.3', 'tab:blue', 'tab:purple'      # colours of docs/WRITING.md: truth grey, odometry blue, estimate violet


def load_log(path):
    rows = list(csv.DictReader(open(path)))
    col = lambda *k: np.array([[float(r[c]) for c in k] for r in rows])
    return dict(t=col('t')[:, 0], leg=col('leg')[:, 0].astype(int), phase=[r['phase'] for r in rows],
                odom=col('x', 'y', 'yaw'), gt=col('gt_x', 'gt_y', 'gt_yaw'), est=col('slam_x', 'slam_y', 'slam_yaw'))


def apply(frame, poses):
    """Poses (Nx3) expressed in frame -> the same poses in the frame that frame is expressed in."""
    return np.array([reactive.compose(tuple(frame), tuple(p)) for p in poses])


def anchor(gt, est):
    """Where the estimate's frame sits in the world: true pose and estimate at the first tick that has an estimate."""
    i = int(np.flatnonzero(np.isfinite(est[:, 0]))[0])
    return np.array(reactive.compose(tuple(gt[i]), reactive.inverse(tuple(est[i]))))


def pose_errors(est_w, gt):
    """Position error (m) and wrapped heading error (deg) per row; rows without an estimate are dropped."""
    ok = np.isfinite(est_w[:, 0])
    e = np.hypot(*(est_w[ok, :2] - gt[ok, :2]).T)
    h = np.degrees(np.abs(np.angle(np.exp(1j * (est_w[ok, 2] - gt[ok, 2])))))
    return e, h, ok


def corrections(odom, est):
    """TF map -> odom per row (the correction slam_toolbox applies to odometry): est composed with the inverse of odom."""
    return np.array([reactive.compose(tuple(e), reactive.inverse(tuple(o))) if np.isfinite(e[0]) else (np.nan,) * 3
                     for o, e in zip(odom, est)])


def truth(world):
    return mapcmp.load(HERE / 'worlds' / f'{world}.yaml')


def score_map(world, map_yaml, placed_at):
    """The saved map against the true map: scores with the map placed by the run's anchor, and after a rigid fit. A map that
    cannot be scored is a failed metric, not a crash: with no occupied cell at all (map_empty) every score is 0, and when
    the rigid fit fails (mapcmp.align) the fitted scores are 0 and the fit is None (fit_failed); every check on them fails."""
    tr, slam = truth(world), mapcmp.load(map_yaml)
    outline, _ = mapcmp.visible_outline(tr, mw.A)
    zero = dict(iou_occupied=0.0, precision_1cell=0.0, recall_1cell=0.0, cell_accuracy=0.0, free_coverage=0.0,
                dist_median_m=None, dist_p95_m=None)
    empty = not (slam[0] == mapcmp.OCC).any()      # 9.01 on ground-truth odometry once saved a 1 x 6 m map with no wall
    fit = None
    if not empty:
        try:
            fit, matches, rms = mapcmp.align(slam, mapcmp.centres(tr, outline), guess=placed_at)
        except AssertionError:      # too few mapped cells near the true walls (a map that slid, 9.01)
            fit = None
    out = dict(fit_failed=fit is None, map_empty=empty)
    for k, pose in (('placed', placed_at), ('fitted', placed_at if fit is None else fit)):
        sc = zero if empty or (k == 'fitted' and fit is None) else mapcmp.scores(slam, pose, tr, mw.A)
        out[k] = {m: None if v is None else round(float(v), 4) for m, v in sc.items()}
        out[k]['grid'] = mapcmp.resample(slam, pose, tr)
    if fit is None:
        out.update(fit=None, fit_shift_m=None, fit_rms_m=None)
        return out
    out['fit'] = [round(float(v), 4) for v in fit]
    out['fit_shift_m'] = round(float(np.hypot(*(fit[:2] - placed_at[:2]))), 4)
    out['fit_rms_m'] = round(float(rms), 4)
    return out


def end_faces(cells, tr, y=-3.5, band=0.7):
    """x of the westmost and eastmost occupied cell centres between the corridor walls (|y - centre| < band)."""
    xy = mapcmp.centres(tr, cells == mapcmp.OCC)
    x = xy[np.abs(xy[:, 1] - y) < band, 0]
    return float(x.min()), float(x.max())


def draw_world(ax, world):
    for x, y, sx, sy in mw.WORLDS[world]['rects']:
        ax.add_patch(plt.Rectangle((x - sx / 2, y - sy / 2), sx, sy, fc='0.85', ec='0.5', lw=0.6))
    x0, x1, y0, y1 = mw.grid_bounds(world)
    ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_aspect('equal')


def draw_map(ax, world, g):
    """Mapped cells on the true walls: black within one cell of a true face, red further; free white, unknown light grey."""
    tr = truth(world)
    outline, _ = mapcmp.visible_outline(tr, mw.A)
    near = mapcmp.ndimage.binary_dilation(outline, np.ones((3, 3), bool))
    img = np.full(g.shape + (4,), (0.0, 0.0, 0.0, 0.0))
    img[g == mapcmp.FREE] = (1, 1, 1, 0.9)
    img[(g == mapcmp.OCC) & near] = (0, 0, 0, 1)
    img[(g == mapcmp.OCC) & ~near] = (0.85, 0.1, 0.1, 1)
    x0, y0 = tr[2]
    ax.imshow(img, origin='lower', extent=[x0, x0 + g.shape[1] * tr[1], y0, y0 + g.shape[0] * tr[1]], interpolation='nearest',
              zorder=1.5)                     # above the grey walls (patches, zorder 1): the mapped cells lie on their faces


def save(fig, name):
    (HERE / 'figures').mkdir(exist_ok=True)
    fig.savefig(HERE / 'figures' / name, dpi=100)
    plt.close(fig)
    return HERE / 'figures' / name
