"""Fast checks for stage 5 part A (no rendering, no walking): the derived terrain scenes have the geometry they claim, the
terrain height query and the sphere-on-slope offset, the swing path clears the terrain, the CoM target is inside the
triangle, the reduced-friction scenes really change the contact friction, the push delivers its impulse, and every part A
results file agrees with acceptance.json.
run: python -m pytest -q tests"""
import json
import pathlib
import sys

import numpy as np
import pytest

HERE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
import lib as G  # noqa: E402
import mujoco  # noqa: E402
import sim  # noqa: E402

PART_A = ('5.01', '5.02', '5.03', '5.04', '5.12', '5.13', '5.16')


@pytest.mark.parametrize('deg,down', [(5, False), (20, False), (20, True), (35, True)])
def test_ramp_height_is_the_stated_plane(deg, down):
    tr = G.Terrain(G.model_for(G.ramp_scene(deg, down=down)))
    s = -1 if down else 1
    for x in (-0.5, 0.0, 0.29, 0.31, 0.8, 1.6):
        want = 0.0 if x <= 0.30 else s * (x - 0.30) * np.tan(np.deg2rad(deg))
        assert abs(tr.z(x, 0.1) - want) < 1e-6


def test_side_slope_and_sphere_offset():
    tr = G.Terrain(G.model_for(G.side_scene(15)))
    th = np.deg2rad(15)
    for y in (-0.3, 0.0, 0.2):
        assert abs(tr.z(0.5, y) - y * np.tan(th)) < 1e-6
    assert abs(tr.centre_offset((0.5, 0.0)) - G.R_FOOT / np.cos(th)) < 1e-6


def test_rough_patch_heights():
    path, H = G.rough_scene(3, 0.04)
    tr = G.Terrain(G.model_for(path))
    assert 0.008 - 1e-9 <= H.min() and H.max() <= 0.04
    tol = 1e-5                                                  # box half-heights are written with 5 decimals
    assert abs(tr.z(0.35 + 0.05, -0.35 + 0.05) - H[0, 0]) < tol and tr.z(0.2, 0.0) == pytest.approx(0.0, abs=1e-9)
    assert tr.foot_z((0.35 + 0.1 - 0.01, -0.35 + 0.05)) == pytest.approx(max(H[0, 0], H[1, 0]), abs=tol)   # disc spans 2 cells


@pytest.fixture(scope='module')
def placed():
    m = G.model_for(G.ramp_scene(20))
    d, tr = mujoco.MjData(m), G.Terrain(m)
    G.place_on_terrain(m, d, tr, sim.Q_STAND)
    pose = G.TerrainPosture(m, d, tr)
    pose.sink = -0.013
    return m, d, tr, pose


def test_placement_touches_terrain(placed):
    m, d, tr, pose = placed
    gap = [z - tr.z(x, y) - tr.centre_offset((x, y)) for x, y, z in sim.foot_positions(m, d)]
    assert abs(min(gap)) < 1e-9


def test_swing_path_clears_terrain(placed):
    m, d, tr, pose = placed
    i = 0                                                       # FL, stepping from the flat onto the 20 deg ramp
    xy1 = pose.P[i, :2] + [0.25, 0.0]
    path = G.swing_path(pose, i, xy1, 0.6, 0.04)
    assert np.allclose(path[-1, :2], xy1) and abs(path[-1, 2] - (tr.foot_z(xy1) + tr.centre_offset(xy1) + pose.sink)) < 1e-9
    clear = [p[2] - G.R_FOOT - tr.foot_z(p[:2]) for p in path]
    assert min(clear[len(path) // 5: -len(path) // 5]) > 0.0      # above the terrain except where it starts and lands
    assert path[:, 2].max() > max(tr.foot_z(xy1), pose.P[i, 2]) + 0.04


def test_com_target_inside_triangle(placed):
    m, d, tr, pose = placed
    for leg in G.ORDER:
        xy = G.com_target(pose, leg, 0.04, 0.02)
        assert G.support_margin(pose.P[np.array(G.LEGS) != leg], xy) > 0.04 - 1e-4


def test_low_friction_scene_sets_contact_friction():
    m = G.model_for(G.flat_scene(0.15))
    d, tr = mujoco.MjData(m), G.Terrain(m)
    G.place_on_terrain(m, d, tr, sim.Q_STAND)
    d.qpos[2] -= 0.002                                          # press the feet in so contacts exist
    mujoco.mj_forward(m, d)
    feet = set(sim.index(m).feet)
    fr = [d.contact[k].friction[0] for k in range(d.ncon) if {d.contact[k].geom1, d.contact[k].geom2} & feet]
    assert len(fr) == 4 and np.allclose(fr, 0.15)


def test_push_impulse():
    m = G.model_for(G.flat_scene())
    d = mujoco.MjData(m)
    push = G.Push(m, 0.1, (0, 50.0, 0), 0.1)
    sim.run(m, d, None, 0.4, on_step=push)
    assert push.impulse == pytest.approx(5.0, abs=50 * m.opt.timestep + 1e-9)
    assert not d.xfrc_applied.any()


def test_results_agree_with_acceptance():
    acc = json.loads((HERE / 'acceptance.json').read_text())
    for tid in PART_A:
        f = HERE / 'results' / f'{tid}.json'
        if not f.exists():
            continue
        r = json.loads(f.read_text())
        assert set(r['checks']) == set(acc[tid]['checks'])
        for k, c in r['checks'].items():
            (op, x), = acc[tid]['checks'][k].items()
            v = r['measured'].get(k)
            ok = v is not None and (v <= x if op == 'max' else v >= x if op == 'min' else v == x)
            assert c['passed'] == ok and c['rule'] == f'{op} {x}'
        assert r['status'] == ('verified' if all(c['passed'] for c in r['checks'].values()) else 'failed')


def test_5_13_shift_time_follows_the_friction():
    import fix_5_13
    assert fix_5_13.shift_time(0.1) == pytest.approx(1.46, abs=0.01)           # README 5.13 worked example (flat)
    assert fix_5_13.shift_time(0.3, 10) == pytest.approx(1.31, abs=0.01)       # 10 deg at mu 0.3
    assert fix_5_13.shift_time(0.15, 10) == fix_5_13.T_MAX                     # mu below tan 10 deg: no spare friction
    assert fix_5_13.shift_time(0.8) == fix_5_13.T_MIN                          # clipped to the shared 0.6 s


def test_5_12_foothold_footprint_is_flat():
    import fix_5_12
    path, H = G.rough_scene(1, 0.04)
    tr = G.Terrain(G.model_for(path))
    xy, rg = fix_5_12.flat_foothold(tr, np.array([0.5, 0.0]), 0.0)
    assert rg <= fix_5_12.FLAT_TOL + 1e-12 and abs(xy[0] - 0.5) <= fix_5_12.DX + 1e-9 and abs(xy[1]) <= fix_5_12.DY + 1e-9


def test_5_14_edge_is_restored():
    import fix_5_14
    import lib_step
    old = lib_step.EDGE
    with fix_5_14.edge():
        assert lib_step.EDGE == pytest.approx(old + 0.008)
    assert lib_step.EDGE == old
