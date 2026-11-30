"""5.12 rough patch: crawl with flat-footprint footholds.

The stage 5 crawl aims every foot at (x + L, lane y). On boxes of unequal height a foot centred near a box edge rests on that
edge and slides off (a drop of up to the height step, a roll of the whole trunk). Here the target is moved to the nearest point
(within DX along x, DY across the lane) whose whole footprint, enlarged by MARGIN, lies at one terrain height.
usage (experiments): python fix_5_12.py <h_mm> <seed> <tag> [key=value ...]
"""
import json
import sys

import numpy as np

import lib as G
from lib import LEGS

DX, DY, STEP = 0.05, 0.04, 0.005      # search window around the nominal foothold [m]
MARGIN = 0.006                        # footprint radius = foot radius + MARGIN (placement error of the stance, 5.01)
FLAT_TOL = 1e-3                       # height range under the footprint that counts as flat [m]
_RING = np.linspace(0, 2 * np.pi, 8, endpoint=False)


def footprint(r):
    return np.vstack([[0, 0]] + [k * r * np.c_[np.cos(_RING), np.sin(_RING)] for k in (0.5, 1.0)])


def flat_foothold(tr, xy_nom, lane_y, dx=DX, dy=DY, step=STEP, margin=MARGIN):
    """Nearest candidate to xy_nom (dx along x, lane_y +- dy across) with terrain height range under the footprint <= FLAT_TOL;
    if none is flat, the flattest one. Returns (xy, range)."""
    fp = footprint(G.R_FOOT + margin)
    best = None
    for ox in np.arange(-dx, dx + 1e-9, step):
        for y in lane_y + np.arange(-dy, dy + 1e-9, step):
            c = np.array([xy_nom[0] + ox, y])
            z = [tr.z(*(c + o)) for o in fp]
            rg = max(z) - min(z)
            cost = np.hypot(ox, y - lane_y) if rg <= FLAT_TOL else 1.0 + rg
            if best is None or cost < best[0]:
                best = (cost, c, rg)
    return best[1], best[2]


def crawl_step(pose, leg, L, lane, margin=0.04, clearance=0.04, T=(0.8, 0.3, 0.8, 0.3), bias=0.02, events=None):
    """G.crawl_step with the foothold of the swing foot moved to a flat footprint."""
    i = LEGS.index(leg)
    ev = events if events is not None else []
    t = pose.d.time
    xy = G.com_target(pose, leg, margin, bias)
    p, rpy = G.body_target(pose, pose.P, xy, True, False)
    pose.move(T[0], p=p, rpy=rpy); G.check_upright(pose); ev.append((leg, 'shift', t, pose.d.time)); t = pose.d.time
    w = pose.w.copy(); w[i] = 0.0
    pose.move(T[1], w=w); G.check_upright(pose); ev.append((leg, 'unload', t, pose.d.time)); t = pose.d.time
    target, _ = flat_foothold(pose.terrain, pose.P[i, :2] + [L, 0.0], lane[i])
    path = G.swing_path(pose, i, target, T[2], clearance)
    N = len(path)
    PP = np.repeat(pose.P[None], N, 0); PP[:, i] = path
    pose.execute(pose.path(np.tile(pose.p, (N, 1)), np.tile(pose.rpy, (N, 1)), PP, np.tile(pose.w, (N, 1))))
    G.check_upright(pose); ev.append((leg, 'swing', t, pose.d.time)); t = pose.d.time
    w = pose.w.copy(); w[i] = 1.0
    pose.move(T[3], w=w); G.check_upright(pose); ev.append((leg, 'load', t, pose.d.time))
    return ev


def crawl(pose, x_goal, L=0.10, max_cycles=40, **kw):
    """G.crawl with crawl_step above. Returns (events, outcome)."""
    events = []
    pose.sink = np.mean([P[2] - pose.terrain.foot_z(P) - pose.terrain.centre_offset(P) for P in pose.P])
    pose.c_off = pose.com_world(pose.p, pose.rpy)[:2] - pose.P[:, :2].mean(0)
    lane = pose.P[:, 1].copy()
    try:
        for _ in range(max_cycles):
            for leg in G.ORDER:
                crawl_step(pose, leg, L, lane, events=events, **kw)
            if pose.p[0] >= x_goal:
                xy = pose.P[:, :2].mean(0) + pose.c_off
                p, rpy = G.body_target(pose, pose.P, xy, True, False)
                pose.move(0.8, p=p, rpy=rpy); pose.hold(0.5); G.check_upright(pose)
                return events, 'done'
        return events, 'max_cycles'
    except G.Fell as e:
        return events, f'fell: {e}'
    except G.Rejected as e:
        return events, f'rejected: {e.reason}'


def walk(scene, x_goal, gait_kw, metrics, rec=None):
    """run.walk for the crawl, with the flat-footprint foothold. metrics = run.walk_metrics."""
    try:
        m, d, pose, terrain = G.spawn(scene, rec=rec)
    except G.Rejected as e:
        return dict(completed=False, outcome=f'rejected at spawn: {e.reason}'), None, [], None
    n0 = len(pose._log)
    events, outcome = crawl(pose, x_goal, **gait_kw)
    log = pose.log(n0)
    return metrics(pose, log, events, outcome), log, events, pose


if __name__ == '__main__':
    import run as R
    h, seed, tag = int(sys.argv[1]) / 1e3, int(sys.argv[2]), sys.argv[3]
    kw = {k: eval(v) for k, v in (a.split('=') for a in sys.argv[4:])}
    globals().update({k: v for k, v in kw.items() if k in ('DX', 'DY', 'STEP', 'MARGIN', 'FLAT_TOL')})
    scene, H = G.rough_scene(seed, h)
    r, log, ev, pose = walk(scene, R.ROUGH['x_goal'], R.GAIT, R.walk_metrics)
    out = dict(h_max_m=h, seed=seed, kw=kw, **R.slim(r))
    (R.RES / f'5.12-fix-{tag}-{int(round(h * 1e3))}-{seed}.json').write_text(json.dumps(out, indent=1, default=float))
    print(tag, int(round(h * 1e3)), seed, out['outcome'][:40], 'roll', round(out['max_roll_error_deg'], 2), 'pitch', round(out['max_pitch_error_deg'], 2),
          'slip', round(out['max_stance_slip_m'] * 1e3, 1), 'perr', round(out['max_placement_error_m'] * 1e3, 1), flush=True)
