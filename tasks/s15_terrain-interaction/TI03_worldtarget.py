"""TI03 diagnostic variant: the foot is sent to a point referenced to the platform edge in the world (X_EDGE + EDGE_OFF), not to
foot0 + DX. Usage: python TI03_worldtarget.py <seed> [<seed> ...]  -> results/TI03_worldtarget.json (original vs world-referenced, per seed).
Seeds outside acceptance.json's tuning and held-out lists are a diagnostic, not an acceptance run."""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_TI03 as T  # noqa: E402
import sim  # noqa: E402

EDGE_OFF = 0.04                  # m, platform edge to foot centre at the hold
_orig = T.place_plan


def world_plan(h, st=None):
    base = _orig(h, st)

    def plan(m, d):
        x0 = float(sim.foot_positions(m, d)[0, 0]); R = sim.base_pose(d)[2]
        T.DX = (T.X_EDGE + EDGE_OFF - x0) / (R[0, 0] / np.linalg.norm(R[:2, 0]))     # advance along the heading that lands on x_target
        return base(m, d)
    return plan


def run_all(seeds, entry):
    rows = []
    for s in seeds:
        T.DX = 0.07; T.place_plan = _orig
        a = T.one_seed(s, entry, T.nominal_scene())
        T.place_plan = world_plan
        b = T.one_seed(s, entry, T.nominal_scene())
        rows.append(dict(seed=s, dx_world_m=float(T.DX), original=a, world=b))
        k = ('success', 'landing_edge_distance_m', 'placement_error_m', 'press_force_min_N', 'max_tilt_deg', 'peak_torque_frac')
        print(s, {n: [None if r.get(n) is None else round(float(r[n]), 4) for r in (a, b)] for n in k}, flush=True)
    return rows


if __name__ == '__main__':
    entry = json.load(open(HERE / 'acceptance.json'))['TI03']
    rows = run_all([int(x) for x in sys.argv[1:]], entry)
    (HERE / 'results' / 'TI03_worldtarget.json').write_text(json.dumps(rows, indent=1, default=float))
