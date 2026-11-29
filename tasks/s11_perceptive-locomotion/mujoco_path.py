#!/usr/bin/env python3
"""11.05 MuJoCo path: the stage 5 foothold crawl (tasks/s05_terrain lib_step.cross_edge, imported, not copied) driven by
what the Gazebo robot perceived. Physics runs on the true step; the crawl plans its footholds and swing heights on a second
MuJoCo model built from the perceived height and the perceived edge position (lib_step.prepare on that model), so every
perception and odometry error of the Gazebo approach reaches the controller as a map error.
usage (MuJoCo venv): .venv-modules/bin/python mujoco_path.py in.json out.json
       .venv-modules/bin/python mujoco_path.py margins results/11.05-mujoco-margins.json   (break it on purpose: MARGINS, in parallel)
in.json: {"h": true height m, "length": platform length m, "x_e": true edge x m, "trials": [{"h_hat": m, "edge_err": m}, ...]}
edge_err > 0: the planner believes the edge is farther away than it is."""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
S05 = HERE.parents[0] / 's05_terrain'
sys.path.insert(0, str(S05))
import numpy as np  # noqa: E402
import lib as G  # noqa: E402
import lib_step as S  # noqa: E402
import sim  # noqa: E402

G.SCENES = HERE / 'mjscenes'          # scene files go here, not into stage 5 (same depth below the root: the include path holds)


def trial(h, length, x_e, h_hat, edge_err):
    m_true = S.step_scene(h, x_e, length)
    m_hat = G.model_for(S.step_scene(round(h_hat, 4), round(x_e + edge_err, 4), length))
    m, d, pose, _ = G.spawn(m_true)
    S.prepare(pose, m_hat)                                       # the crawl plans on the perceived step
    z0 = float(sim.foot_positions(m, d)[:, 2].mean())
    ev, marks = [], {}
    up = S.run_safely(S.cross_edge, pose, x_e + edge_err, ev, marks, 'up')
    F = sim.foot_positions(m, d)
    # on the top as stage 5 scores it (run.py on_level): centre h + z0 within 5 mm (z0: standing centre height, 9 mm here, the
    # soft contact sinks the 22 mm sphere) and the whole sphere on the top
    on_top = bool(all(np.abs(F[:, 2] - h - z0) < 0.005) and all(x_e + G.R_FOOT < F[:, 0]) and all(F[:, 0] < x_e + length - G.R_FOOT))
    log = pose.log(0)
    rp = np.degrees(np.abs(log['rpy'][:, :2])).max() if 'rpy' in log else float('nan')
    return dict(h=h, h_hat=h_hat, edge_err=edge_err, up=up, on_top=on_top, success=up == 'done' and on_top,
                feet_z_minus_h=(F[:, 2] - h).tolist(), feet_x_past_edge=(F[:, 0] - x_e).tolist(), z_stand=z0,
                max_tilt_deg=float(rp), sim_time_s=float(d.time))


# (h_hat, edge_err) on the true 2 cm step: edge belief errors beyond what 11.05 met, and a height read 1 cm low and high
MARGINS = [(0.02, -0.07), (0.02, -0.05), (0.02, 0.05), (0.02, 0.07), (0.01, 0.0), (0.03, 0.0)]


if __name__ == '__main__' and sys.argv[1] == 'margins':
    import multiprocessing as mp
    with mp.Pool(len(MARGINS)) as pool:
        out = pool.starmap(trial, [(0.02, 0.70, 0.49, hh, e) for hh, e in MARGINS])
    for r in out:
        print(f"  h 0.020 planned as {r['h_hat']:.3f}, edge belief error {r['edge_err'] * 100:+.0f} cm: {r['up']}, on top {r['on_top']}")
    pathlib.Path(sys.argv[2]).write_text(json.dumps(dict(id='11.05-mujoco-margins', command=' '.join(['.venv-modules/bin/python'] + sys.argv),
                                                       trials=out), indent=1) + '\n')
elif __name__ == '__main__':
    cfg = json.loads(pathlib.Path(sys.argv[1]).read_text())
    out = [trial(cfg['h'], cfg['length'], cfg['x_e'], t['h_hat'], t['edge_err']) for t in cfg['trials']]
    for r in out:
        print(f"  MuJoCo crawl: h {r['h']:.3f} planned as {r['h_hat']:.4f}, edge belief error {r['edge_err'] * 100:+.1f} cm: "
              f"{r['up']}, on top {r['on_top']}", flush=True)
    pathlib.Path(sys.argv[2]).write_text(json.dumps(out, indent=1))
