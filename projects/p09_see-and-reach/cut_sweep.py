"""Sweep synthetic views of marker B near the image side (test_seek.floor_view) and count what the cut test and command() do.
usage: python3 projects/p09_see-and-reach/cut_sweep.py        (about 3 minutes; output in results/cut_sweep.txt)
A view is "cut" when the noise-free range reads more than 1 cm short and the region reaches the first or last column.
For each view three draws of 7 mm Gaussian depth noise (the simulated camera's) are scored with the farthest-pixel test of
the first version and with range_is_cut(); a "wrong stop" is a command() that stops (stop 0.5 and 0.7 m) while the true
range is more than 2 cm beyond the stop distance."""
import math, pathlib, sys
import numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import seek
from test_seek import floor_view, K, W


def old_command(b, rng, stop, cut):           # the first version: the stop test came before the bearing test
    if cut:
        return False
    return rng <= stop


def main():
    rng = np.random.default_rng(0)
    n_cut = n_views = missed_old = missed_new = missed_clean = 0
    min_bear = math.inf
    wrong = {k: 0 for k in ('old test, old command', 'new test, old command', 'new test, new command')}
    for d in np.arange(0.40, 1.61, 0.05):
        for bdeg in range(-60, 61):
            b = math.radians(bdeg)
            rgb, depth = floor_view(d * math.cos(b), d * math.sin(b), cam_h=0.23)   # 0.23 m: camera above the disc top
            blob = seek.largest_blob(seek.red_mask(rgb))
            if blob is None:
                continue
            vs, us = blob
            r0 = seek.marker_range(vs, us, depth, K)
            bear = seek.bearing(us.mean(), K[0, 2], K[0, 0])
            cut = r0 < d - 0.01 and bool(((us == 0) | (us == W - 1)).any())
            n_views += 1
            if cut:
                n_cut += 1
                min_bear = min(min_bear, abs(bear))
                missed_clean += seek.far_pixel(vs, us, depth, K)[1] not in (0, W - 1)   # noise-free depth
            for _ in range(3):
                noisy = depth + rng.normal(0, 0.007, depth.shape).astype(np.float32)
                r = seek.marker_range(vs, us, noisy, K)
                old = seek.far_pixel(vs, us, noisy, K)[1] in (0, W - 1)
                new = seek.range_is_cut(vs, us, noisy, K, W)
                if cut:
                    missed_old += not old
                    missed_new += not new
                for stop in (0.5, 0.7):
                    if d <= stop + 0.02:
                        continue
                    wrong['old test, old command'] += old_command(bear, r, stop, old)
                    wrong['new test, old command'] += old_command(bear, r, stop, new)
                    wrong['new test, new command'] += seek.command(bear, r, stop=stop, cut=new)[2]
    print(f'{n_views} views (range 0.40 to 1.60 m, bearing -60 to +60 deg), {n_cut} cut by the image side')
    print(f'smallest |bearing of the region mean| over the cut views: {min_bear:.3f} rad ({math.degrees(min_bear):.1f} deg)')
    print(f'noise-free cut views not flagged: farthest-pixel test {missed_clean} of {n_cut}')
    print(f'noisy cut views not flagged: farthest-pixel test {missed_old} of {3 * n_cut}, range_is_cut {missed_new} of {3 * n_cut}')
    for k, v in wrong.items():
        print(f'wrong stops, {k}: {v} (of {3 * n_views} noisy views x 2 stop distances)')


if __name__ == '__main__':
    main()
