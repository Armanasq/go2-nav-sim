"""TI09 ablation on the tuning seeds: the same crawl with the foothold left at the nominal point (previous foothold + L, lane y)
instead of moved to a flat footprint. usage: .venv-modules/bin/python tasks/s15_terrain-interaction/TI09_ablation.py
Writes results/TI09_ablation.json. Not part of the acceptance test."""
import json
import multiprocessing as mp
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

S5 = ti.stage('s05_terrain')
HEIGHTS, SEEDS = (0.02, 0.04), (0, 1, 2)


def trial(args):
    h, s = args
    S5.FX.flat_foothold = lambda tr, xy_nom, lane_y, **kw: (xy_nom, 0.0)      # ponytail: ablation, no search
    r = S5._rough_trial(h, s)
    return {k: r.get(k) for k in ('h_max_m', 'seed', 'completed', 'outcome', 'max_roll_error_deg', 'max_pitch_error_deg')}


if __name__ == '__main__':
    with mp.get_context('fork').Pool(6) as pool:
        rows = pool.map(trial, [(h, s) for h in HEIGHTS for s in SEEDS])
    for r in rows:
        print(r, flush=True)
    (HERE / 'results' / 'TI09_ablation.json').write_text(json.dumps(rows, indent=1, default=float) + '\n')
