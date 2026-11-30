"""TI08 walk across stepping stones (explicit footholds). Scene of our own (scenes/TI08_stones.xml): two columns of five square
stones across a 1 m deep pit, between a start and an end platform. Engine reused from stage 5: the foothold crawl
lib_step.crawl_to with lib_step.foothold, whose validity test (flat within a 40 mm disc, above the pit) accepts a stone top only
where the whole disc is on it, so a foot is never planned onto a stone edge. Seeds jitter the stone centres."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

REUSES = ('s05_terrain', 'lib.spawn', 'lib_step.prepare', 'lib_step.crawl_to', 'lib_step.foothold', 'run.phase_stats')
STONE_HALF = 0.07                                  # m, stones are 0.14 m square, tops at z = 0
STONE_X = [0.40 + 0.20 * k for k in range(5)]      # m, centres; gaps of 0.06 m between stones (pitch 0.20)
COL_Y = (0.142, -0.142)                            # m, the hip-line y of the feet (Q_STAND: 0.0465 + 0.0955)
JITTER_X, JITTER_Y = 0.015, 0.010                  # m, uniform per stone
X_START_END, X_END_START = 0.24, 1.36              # m, front edge of the start platform, near edge of the end platform
FLOOR_Z = -1.0


def layout(seed=None):
    """[(x0, x1, y0, y1)] of every supporting top: start platform, stones, end platform."""
    rng = np.random.default_rng(seed) if seed is not None else None
    j = lambda s: float(rng.uniform(-s, s)) if rng is not None else 0.0  # noqa: E731
    stones = [(x + j(JITTER_X), y + j(JITTER_Y)) for x in STONE_X for y in COL_Y]
    return [(-2.0, X_START_END, -1.5, 1.5)] + [(x - STONE_HALF, x + STONE_HALF, y - STONE_HALF, y + STONE_HALF) for x, y in stones] \
        + [(X_END_START, 3.2, -1.5, 1.5)]


def stones_scene(seed=None, name='TI08_stones'):
    geoms = [f'<geom name="top{k}" type="box" size="{(x1 - x0) / 2:.4f} {(y1 - y0) / 2:.4f} 0.25" '
             f'pos="{(x0 + x1) / 2:.4f} {(y0 + y1) / 2:.4f} -0.25" rgba="0.55 0.5 0.42 1"/>' for k, (x0, x1, y0, y1) in enumerate(layout(seed))]
    return ti.write_scene(name, geoms, floor_z=FLOOR_Z)


def nominal_scene():
    return stones_scene(None)


def margin(xy, tops):
    """Distance from a foot centre to the nearest edge of the top it stands on (positive inside), maximised over tops."""
    return max(min(xy[0] - x0, x1 - xy[0], xy[1] - y0, y1 - xy[1]) for x0, x1, y0, y1 in tops)


def trial(seed, rec=None):
    S5 = ti.stage('s05_terrain')
    G, S = S5.G, S5.S
    tops = layout(seed)
    scene = stones_scene(seed, f'TI08_stones_s{seed}')
    m, d, pose, _ = G.spawn(scene, rec=rec)
    S.prepare(pose, m)
    n0, ev = len(pose._log), []
    caps = X_END_START + 0.10 - pose.off[S.REAR].mean() + pose.off

    def go():
        S.crawl_to(pose, caps, ev)
        S.level(pose, ev)
    out = S.run_safely(go)
    log = pose.log(n0)
    recs = S.step_records(pose, log, ev)
    for r in recs:
        r['edge_distance_m'] = margin(r['foot'][:2], tops)
    st = S5.phase_stats(log, pose.limit)
    end = bool(all(log['feet'][-1, :, 0] > X_END_START + G.R_FOOT))
    summ = S5.records_summary(recs)
    row = dict(outcome=out, end_on_platform=end, success=bool(out == 'done' and end and st['n_other_contacts_max'] == 0),
               stone_margin_min_m=summ['min_landing_edge_distance_m'], min_foot_z_m=float(log['feet'][:, :, 2].min()),
               max_placement_error_m=summ['max_placement_error_m'], n_placements=summ['n_placements'], **st)
    print(f'  seed {seed}: {out}, {summ["n_placements"]} placements', flush=True)
    return row, pose


def run(args):
    S5 = ti.stage('s05_terrain')
    rows, rec, outs = [], None, []
    seeds = args.entry[f'{args.split}_seeds']
    for s in seeds:
        if args.video and s == seeds[0]:
            rec = S5.G.Lapse(S5.G.model_for(stones_scene(s, f'TI08_stones_s{s}')), args.media / f'{args.id}_stones.mp4', speed=6.0,
                             t_skip=S5.SPAWN_S, distance=1.7, azimuth=90, elevation=-10)
        row, pose = trial(s, rec if s == seeds[0] else None)
        if rec is not None and s == seeds[0]:
            _, outs = S5.G.finish(rec, pose.d, args.media / f'{args.id}_stones.png', args.stage, {})
        rows.append(dict(seed=int(s), **row))
    measured = ti.worst(rows, lower=('max_roll_error_deg', 'max_pitch_error_deg', 'max_torque_fraction', 'max_stance_slip_m',
                                     'n_other_contacts_max', 'max_placement_error_m'),
                        higher=('stone_margin_min_m', 'min_foot_z_m'))
    measured['success_rate'] = float(np.mean([r['success'] for r in rows]))
    name = f'{args.id}_{args.split}'
    ti.threshold_figure(rows, args.entry, args.figures / name, f'{args.id} per seed, 1 = threshold ({args.split})')
    return dict(measured=measured, per_seed=rows, outputs=[f'figures/{name}.png'] + outs, reuse=REUSES)
