#!/usr/bin/env python3
"""Occupancy grid from the scans recorded by fix_9_01_rec.py and slam_toolbox's poses, with the counting rule of
slam_toolbox's grid (config slam.yaml): a cell is known when at least min_pass_through rays crossed it and occupied when
hits / crossings >= occupancy_threshold. Unlike slam_toolbox's /map, the grid extends over every cell a ray touched plus a margin,
so a wall at the edge of the data keeps its cells (9.01). Writes NAME.pgm and NAME.yaml like nav2 map_saver_cli --free 0.19.
usage: fix_9_01_map.py scans.npz OUT_PREFIX"""
import sys

import numpy as np
from PIL import Image

RES, MARGIN, MIN_PASS, OCC_TH, STEP = 0.05, 0.5, 2, 0.35, 0.02


def render(npz, prefix, rmin=0.4, rmax=12.0):
    d = np.load(npz); P, R = d['pose'], d['ranges']
    ang0, inc = float(d['angle_min']), float(d['inc'])
    th = ang0 + inc * np.arange(R.shape[1])
    ok = np.isfinite(R) & (R > rmin) & (R < rmax)
    ends = np.stack([P[:, 0:1] + R * np.cos(P[:, 2:3] + th), P[:, 1:2] + R * np.sin(P[:, 2:3] + th)], -1)
    pts = np.concatenate([ends[ok], P[:, :2]])
    lo, hi = pts.min(0) - MARGIN, pts.max(0) + MARGIN
    shape = np.ceil((hi - lo) / RES).astype(int)                       # (nx, ny)
    hit, cross = np.zeros(shape, int), np.zeros(shape, int)
    s = np.arange(0, rmax, STEP)
    for i in range(len(P)):
        r = R[i][ok[i]]
        if not len(r):
            continue
        a = P[i, 2] + th[ok[i]]
        t = s[None, :] * (s[None, :] <= r[:, None]) + r[:, None] * (s[None, :] > r[:, None])          # samples clamp at the end point
        xy = np.stack([P[i, 0] + t * np.cos(a)[:, None], P[i, 1] + t * np.sin(a)[:, None]], -1)
        c = np.floor((xy - lo) / RES).astype(int)
        key = np.unique(c[..., 0] * shape[1] + c[..., 1] + np.arange(len(r))[:, None] * (shape[0] * shape[1]))   # one crossing per ray and cell
        cell = key % (shape[0] * shape[1]); np.add.at(cross, (cell // shape[1], cell % shape[1]), 1)
        e = np.floor((ends[i][ok[i]] - lo) / RES).astype(int); np.add.at(hit, (e[:, 0], e[:, 1]), 1)
    known = cross >= MIN_PASS
    occ = known & (hit >= OCC_TH * np.maximum(cross, 1))
    img = np.where(occ, 0, np.where(known, 254, 205)).astype(np.uint8)[:, ::-1].T                    # rows top = +y
    Image.fromarray(img).save(prefix + '.pgm')
    open(prefix + '.yaml', 'w').write(f'image: {prefix.split("/")[-1]}.pgm\nmode: trinary\nresolution: {RES}\norigin: [{lo[0]:.4f}, {lo[1]:.4f}, 0]\n'
                                      'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.19\n')
    return int(occ.sum()), img.shape


def demo():
    """A robot walks 3 m along a wall 1.1 m to its left, scans every 0.1 m: the wall row (y = 1.1) must be fully occupied."""
    import tempfile, os
    th = -np.pi + 0.01 * np.arange(629); n = 31
    P = np.array([[0.1 * i, 0.0, 0.0] for i in range(n)])
    R = np.full((n, len(th)), np.inf, np.float32)
    up = (th > 0.05) & (th < np.pi - 0.05)
    R[:, up] = 1.1 / np.sin(th[up])
    f = os.path.join(tempfile.mkdtemp(), 'w'); np.savez(f + '.npz', pose=P, ranges=R, angle_min=th[0], inc=0.01)
    n_occ, shape = render(f + '.npz', f)
    img = np.array(Image.open(f + '.pgm')); occ_rows = np.where((img == 0).any(1))[0]
    assert len(occ_rows) <= 2 and n_occ >= 60, (occ_rows, n_occ)       # one or two rows of cells, along the whole wall
    print('demo ok:', n_occ, 'occupied cells in rows', occ_rows)


if __name__ == '__main__':
    demo() if sys.argv[1] == 'demo' else print(render(sys.argv[1], sys.argv[2]))
