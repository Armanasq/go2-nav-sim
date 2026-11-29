#!/usr/bin/env python3
"""Score the runs in results/runs/*.csv on ground truth and draw figures/detection.png and figures/runs.png.
usage: python3 projects/p09_see-and-reach/plot.py [RUN ...] [--dir DIR]
With no run names: scores s1..s5 and s2_video and draws the figures. With run names: only prints their scores.
Without --dir it reads the author's runs (results/runs/, results/frames/) and rewrites figures/. With --dir DIR (your runs,
e.g. ~/p09) it reads DIR/RUN.csv and DIR/s1_start.npz, DIR/s1_end.npz and writes the figures into DIR."""
import argparse, csv, math, pathlib, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
import detect, seek

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'src/go2_nav_sim/scripts'))
import make_arena as arena                      # the obstacle list the world was generated from

CAM_X, B = 0.28, arena.B


def load(path):
    rows = list(csv.DictReader(open(path)))
    r = {k: np.array([float(x[k]) for x in rows]) for k in rows[0] if k != 'phase'}
    r['phase'] = np.array([x['phase'] for x in rows])
    return r


def score(name, r):
    seen = r['phase'] != 'search'
    t0 = r['t'][0]
    first = r['t'][seen][0] - t0 if seen.any() else math.nan
    app = np.isfinite(r['range'])
    e = r['range'][app] - r['true_range'][app]
    eb = np.degrees(np.angle(np.exp(1j * (r['bearing'][app] - r['true_bearing'][app]))))
    start = f"({r['gt_x'][0]:+.2f}, {r['gt_y'][0]:+.2f}) {math.degrees(r['gt_yaw'][0]):+4.0f}"
    slow = (r['v'] == seek.command(0, 0.51)[0]) & np.isfinite(r['true_range'])     # commanded v_min
    ts, rs = r['t'][slow], r['true_range'][slow]
    v_slow = (rs[0] - rs[-1]) / (ts[-1] - ts[0]) if slow.sum() > 1 else math.nan
    return dict(name=name, start=start, v_slow=v_slow, b0=math.degrees(r['true_bearing'][0]), r0=r['true_range'][0], end=r['phase'][-1], found=first, time=r['t'][-1] - t0, n=int(app.sum()),
                range_err=f'{e.mean():+.3f} / {np.sqrt((e ** 2).mean()):.3f}', bearing_err=f'{eb.mean():+.1f} / {np.sqrt((eb ** 2).mean()):.1f}')


def draw_arena(ax):
    for x, y, sx, sy in arena.WALLS + [b[:4] for b in arena.BOXES]:
        ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, color='0.55'))
    for x, y, rad, *_ in arena.CYLS:
        ax.add_patch(Circle((x, y), rad, color='0.55'))
    ax.add_patch(Circle(B, seek.R_MARKER, color='tab:red', alpha=0.5))
    ax.add_patch(Circle(B, 0.5 + CAM_X, fill=False, ls='--', color='tab:red', lw=0.8))


def detection_panel(ax, path):
    m = detect.measure(path)
    rgb, vs, us, d, K = m['rgb'], m['vs'], m['us'], m['depth'][m['vs'], m['us']], m['K']
    far = np.argmax(np.hypot(d, (K[0, 2] - us) * d / K[0, 0]))
    blob = np.zeros(rgb.shape[:2]); blob[vs, us] = 1
    ax.imshow(rgb)
    ax.contour(blob, [0.5], colors='yellow', linewidths=1)
    ax.axvline(us.mean(), color='yellow', lw=0.8, ls='--')
    ax.plot(us[far], vs[far], 'x', color='cyan', ms=9, mew=2)
    ax.set_title(f'{len(us)} red pixels; bearing {math.degrees(m["bearing"]):+.1f} deg (true {math.degrees(m["true_bearing"]):+.1f}), '
                 f'range {m["range"]:.2f} m (true {m["true_range"]:.2f})', fontsize=9)
    ax.set_xticks([]); ax.set_yticks([])


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('names', nargs='*'); ap.add_argument('--dir', type=pathlib.Path)
    a = ap.parse_args()
    if a.dir:
        run_dir = frame_dir = fig_dir = a.dir.expanduser()
    else:
        run_dir, frame_dir, fig_dir = HERE / 'results/runs', HERE / 'results/frames', HERE / 'figures'
    names = a.names or ['s1', 's2', 's3', 's4', 's5', 's2_video']
    runs = {n: load(run_dir / f'{n}.csv') for n in names if (run_dir / f'{n}.csv').exists()}
    if not runs:
        sys.exit(f'no runs {names} in {run_dir}')
    print('run       start x, y (m), yaw (deg)  B: range bearing  end   found(s) time(s) pairs  range err mean/RMS (m)  bearing err mean/RMS (deg)  closing speed at v_min (m/s)')
    for n, r in runs.items():
        s = score(n, r)
        print(f'{n:9} {s["start"]:>25} {s["r0"]:9.2f} {s["b0"]:+7.0f}  {s["end"]:5} {s["found"]:8.1f} {s["time"]:7.1f} {s["n"]:5}  '
              f'{s["range_err"]:>22}  {s["bearing_err"]:>26}  {s["v_slow"]:27.3f}')
    if a.names:
        return

    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(13, 5), gridspec_kw={'width_ratios': [1.2, 1]})
    draw_arena(ax)
    for i, (n, r) in enumerate(runs.items()):
        c = f'C{i}'
        ax.plot(r['gt_x'], r['gt_y'], color=c, lw=1.5, label=n)
        ax.annotate('', (r['gt_x'][0] + 0.5 * math.cos(r['gt_yaw'][0]), r['gt_y'][0] + 0.5 * math.sin(r['gt_yaw'][0])),
                    (r['gt_x'][0], r['gt_y'][0]), arrowprops=dict(arrowstyle='->', color=c, lw=1.5))
        ax.plot(r['gt_x'][-1], r['gt_y'][-1], 'o', color=c, ms=4)
        app = np.isfinite(r['range'])
        ax2.plot(r['true_range'][app], r['range'][app] - r['true_range'][app], '.', color=c, ms=3, label=n)
    ax.set_aspect('equal'); ax.set_xlim(-6.2, 6.2); ax.set_ylim(-5.2, 5.2)
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.legend(loc='lower left', fontsize=8)
    ax.set_title('ground-truth tracks of base_link; arrow = start heading; dashed = stop circle for base_link', fontsize=9)
    ax2.axhline(0, color='0.5', lw=0.8)
    ax2.set_xlabel('true range, camera to centre of B (m)'); ax2.set_ylabel('estimated - true range (m)')
    ax2.set_title('range error of every image pair used for control', fontsize=9); ax2.legend(fontsize=8); ax2.invert_xaxis()
    fig.tight_layout(); fig.savefig(fig_dir / 'runs.png', dpi=110)

    frames = [frame_dir / 's1_start.npz', frame_dir / 's1_end.npz']
    frames = [f for f in frames if f.exists()]
    if frames:
        fig, axs = plt.subplots(1, len(frames), figsize=(6.4 * len(frames), 4.0), squeeze=False)
        for a, f in zip(axs[0], frames):
            detection_panel(a, f)
        fig.tight_layout(); fig.savefig(fig_dir / 'detection.png', dpi=110)


if __name__ == '__main__':
    main()
