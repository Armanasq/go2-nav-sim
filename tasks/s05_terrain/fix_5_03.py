"""5.03 downhill: crawl that re-reads the stance (base pose, foot positions) before every leg, a slower CoM shift and no forward
bias of the CoM target (params/5.03_gait.json). Used by 5.03 only; see README 5.03."""
import contextlib
import json
import pathlib

import lib as G

PARAMS = json.loads((pathlib.Path(__file__).resolve().parent / 'params' / '5.03_gait.json').read_text())


def crawl_reanchor(pose, x_goal, L=0.12, max_cycles=40, **kw):
    """lib.crawl, with Posture.anchor() before every crawl_step: the foot targets of the next swing and the body target are
    planned from the measured feet and trunk, not from the commanded ones (which have drifted downhill by the slip)."""
    events = []
    pose.sink = sum(P[2] - pose.terrain.foot_z(P) - pose.terrain.centre_offset(P) for P in pose.P) / 4
    pose.c_off = pose.com_world(pose.p, pose.rpy)[:2] - pose.P[:, :2].mean(0)
    try:
        for _ in range(max_cycles):
            for leg in G.ORDER:
                pose.anchor()
                G.crawl_step(pose, leg, L, events=events, **kw)
            if pose.p[0] >= x_goal:
                xy = pose.P[:, :2].mean(0) + pose.c_off
                p, rpy = G.body_target(pose, pose.P, xy, kw.get('follow_pitch', True), kw.get('follow_roll', False))
                pose.move(0.8, p=p, rpy=rpy); pose.hold(0.5); G.check_upright(pose)
                return events, 'done'
        return events, 'max_cycles'
    except G.Fell as e:
        return events, f'fell: {e}'
    except G.Rejected as e:
        return events, f'rejected: {e.reason}'


@contextlib.contextmanager
def reanchored():
    """Within the block lib.crawl is crawl_reanchor (run.walk calls it through the lib module)."""
    old, G.crawl = G.crawl, crawl_reanchor
    try:
        yield
    finally:
        G.crawl = old
