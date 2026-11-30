"""11.10 fix: the planner keeps a wider, steeper clearance band round lethal cells (OUTER, W_OUT), measured on the 15 cm block.

Mechanism (README 11.10): the A* plans a point robot with a hard 0.25 m inflation and a soft band to 0.40 m of weight 3; the trunk
is 0.70 x 0.31 m, so its corners sweep 0.38 m round the base when it turns, and the odom yaw drifts up to 6 degrees (0.2 m at 2 m
range). A path hugging the hard edge brushed the block with a trunk corner. The band is widened to 0.55 m and its weight raised to
30, so that a path keeps clear of lethal cells wherever there is room and still passes where there is not (a hard 0.38 m inflation
closed the 0.24 m lane north of the block: results/11.10_fix_li6*)."""
import math
import os
import numpy as np

import terrain as T

MODE = os.environ.get('FIX_11_10_MODE', 'infl')            # experiment switch: 'base' = the stage's nav_cost
INFLATE = float(os.environ.get('FIX_11_10_INFL', '0.25'))  # m, hard inflation radius (stage default)
OUTER = float(os.environ.get('FIX_11_10_OUTER', '0.55'))   # m, end of the sloped band (stage default 0.40)
W_OUT = float(os.environ.get('FIX_11_10_WOUT', '30'))      # cost at the inflation edge (stage default 3)

DIAG = dict(view_pose=[])


def map_frame(g, n, M, zf, s, parts=None):
    """run.map_frame (g: run.py's globals) that also records each view's odom pose against the ground truth at the image stamp."""
    DIAG['view_pose'].append([float(s['t']), float(n.now()), *map(float, s['pose_odom']), float(s['gt'][1]), float(s['gt'][2]),
                              float(s['gt'][6])])
    return g['_map_frame0'](n, M, zf, s, parts)


def false_cells(log, boxes, x0, y0, half=0.8, xs=(0.3, 3.5), tol=0.015, clear=0.06):
    """Cells of the finished map in the lane before the block (|y_world - y0| < half, x0+0.3 to x0+3.5) more than `tol` above the floor and more
    than `clear` from every true box (world frame): heights the terrain does not have."""
    M, H = log['map'], log['H']
    ii, jj = np.nonzero(np.isfinite(H) & (H > tol))
    xo, yo = M.xr[0] + (ii + 0.5) * M.res, M.yr[0] + (jj + 0.5) * M.res
    tx, ty, a = log['Tow']
    x, y = tx + math.cos(a) * xo - math.sin(a) * yo, ty + math.sin(a) * xo + math.cos(a) * yo
    keep = (np.abs(y - y0) < half) & (x - x0 > xs[0]) & (x - x0 < xs[1])
    near = np.zeros(len(ii), bool)
    for cx, cy, sx, sy, h, psi in boxes:
        c, s = math.cos(psi), math.sin(psi)
        u, v = (x - cx) * c + (y - cy) * s, -(x - cx) * s + (y - cy) * c
        near |= (np.abs(u) <= sx / 2 + clear) & (np.abs(v) <= sy / 2 + clear)
    return int((keep & ~near).sum())


def first_contact(log, high, T_=T):
    """(time_s, ground-truth x, y, what) of the first foot or trunk contact with a block in `high`, or None."""
    G, F = np.array(log['gt']), np.array(log['feet'])
    for k, (g, f) in enumerate(zip(G, F)):
        for b in high:
            if T_.inside_box(b, f, T_.FOOT_R).any():
                return float(log['odom'][k][0]), float(g[1]), float(g[2]), 'foot'
            if T_.inside_box(b, T_.trunk_points(g[1], g[2], g[6])).any():
                return float(log['odom'][k][0]), float(g[1]), float(g[2]), 'trunk'
    return None
