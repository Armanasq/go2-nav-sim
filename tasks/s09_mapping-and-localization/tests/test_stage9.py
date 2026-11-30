"""Stage 9 checks without the simulator: /usr/bin/python3 -m pytest -q tests"""
import json, math, pathlib, sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
import analysis as A  # noqa: E402
import run  # noqa: E402

mw = A.mw


def test_every_route_keeps_clear_of_the_walls():
    for name, w in mw.WORLDS.items():
        pts = [mw.A] + w['route']
        for p, q in zip(pts, pts[1:]):
            for s in np.linspace(0, 1, 100):
                x, y = p[0] + s * (q[0] - p[0]), p[1] + s * (q[1] - p[1])
                assert mw.clearance(name, x, y) > 0.45, (name, p, q)        # half width 0.16 m + 0.3 m for sway and drift


def test_routes_that_close_a_loop_end_on_A():
    for name in ('room', 'corridor', 'rooms', 'one_wall'):
        assert mw.WORLDS[name]['route'][-1] == mw.A


def test_true_map_marks_the_wall_cells(tmp_path):
    occ, (ox, oy) = mw.occupancy('corridor')
    assert occ.shape == (60, 420)                       # 21 m x 3 m at 5 cm
    c = lambda x, y: occ[int((y - oy) / mw.RES), int((x - ox) / mw.RES)]
    assert c(0.0, -4.5) and c(0.0, -2.5) and c(13.98, -3.5) and not c(0.0, -3.5) and not c(13.8, -3.5)


def test_perfect_map_scores_one():
    """The true map, scored against itself at the identity pose, has IoU, precision and recall 1."""
    for name in ('room', 'rooms'):
        tr = A.truth(name)
        outline, _ = A.mapcmp.visible_outline(tr, mw.A)
        g = np.where(outline, A.mapcmp.OCC, np.where(tr[0] == A.mapcmp.FREE, A.mapcmp.FREE, A.mapcmp.UNKNOWN)).astype(np.int8)
        s = A.mapcmp.scores((g, tr[1], tr[2]), np.zeros(3), tr, mw.A)
        assert s['iou_occupied'] == 1.0 and s['precision_1cell'] == 1.0 and s['recall_1cell'] == 1.0


def test_corridor_length_from_the_true_outline():
    tr = A.truth('corridor')
    outline, _ = A.mapcmp.visible_outline(tr, mw.A)
    w, e = A.end_faces(outline.astype(np.int8), tr)
    assert abs((e - w) - 19.85) < 1e-6                  # occupied cell centres 2.5 cm behind the faces at -5.9 and 13.9


def test_anchor_and_errors_undo_a_known_frame():
    frame = np.array([-4.5, -3.5, 0.3])
    est = np.array([[0.0, 0.0, 0.0], [1.0, 0.5, 0.2], [2.0, -1.0, -0.4]])
    gt = A.apply(frame, est)
    assert np.allclose(A.anchor(gt, est), frame)
    e, h, ok = A.pose_errors(A.apply(A.anchor(gt, est), est), gt)
    assert ok.all() and e.max() < 1e-9 and h.max() < 1e-6


def test_correction_is_the_map_to_odom_transform():
    odom = np.array([[1.0, 0.0, 0.0], [2.0, 0.5, 0.3]])
    frame = np.array([0.1, -0.2, 0.2])                                   # map -> odom
    est = A.apply(frame, odom)
    assert np.allclose(A.corrections(odom, est), frame)


def test_trinary_uses_the_save_thresholds():
    assert list(run.trinary(np.array([-1, 0, 19, 20, 64, 65, 100], np.int8))) == [-1, 0, 0, -1, -1, 1, 1]


def test_unknown_grey_is_below_the_default_free_threshold():
    """Why 9.07 saves with --free 0.19: map_server reads grey 205 as occupancy 1 - 205/255 = 0.196, free below 0.25."""
    occ = 1 - 205 / 255
    assert occ < 0.25 and occ > 0.19


def test_every_task_has_a_threshold_and_a_test():
    acc = json.loads((HERE / 'acceptance.json').read_text())
    ids = [f'9.{i:02d}' for i in range(1, 12)]
    assert all(i in acc and acc[i]['checks'] for i in ids) and sorted(run.TASKS) == ids
    assert math.isclose(math.dist(acc['9.08']['offset'][:2], (0, 0)), 0.36, abs_tol=0.01)


def test_a_map_that_cannot_be_fitted_fails_its_checks_instead_of_raising(tmp_path):
    """9.01 slid 12 m in one run and mapcmp.align raised, which stopped run.py all. A map whose only occupied cells are far
    from every true wall now scores fit_failed, precision and recall 0, and fails the 9.01 checks."""
    tr = A.truth('one_wall')
    img = np.full(tr[0].shape, 254, np.uint8)
    img[5:8, 5:8] = 0                                   # a few occupied cells 2 m from the wall
    (tmp_path / 'm.pgm').write_bytes(b'P5 %d %d 255\n' % (img.shape[1], img.shape[0]) + img[::-1].tobytes())
    (tmp_path / 'm.yaml').write_text(f'image: m.pgm\nresolution: {tr[1]}\norigin: [{tr[2][0]}, {tr[2][1]}, 0]\n')
    sm = A.score_map('one_wall', tmp_path / 'm.yaml', np.zeros(3))
    assert sm['fit_failed'] and sm['fit'] is None and sm['fitted']['precision_1cell'] == 0.0
    m = dict(timeouts=0, slam_rmse_m=0.01, slam_end_m=0.01, precision_1cell=0.0, recall_1cell=0.0, fit_shift_m=None)
    assert not all(run.check(run.ACC['9.01']['checks'], m).values())


def test_a_map_with_no_occupied_cell_scores_zero(tmp_path):
    """A fresh 9.01 run on ground-truth odometry saved a 22 x 121 cell map with no occupied cell, and mapcmp.scores raised
    on the empty set. It now scores map_empty, fit_failed and zeros."""
    img = np.full((22, 121), 254, np.uint8)
    (tmp_path / 'e.pgm').write_bytes(b'P5 121 22 255\n' + img.tobytes())
    (tmp_path / 'e.yaml').write_text('image: e.pgm\nresolution: 0.05\norigin: [-1.51, -0.002, 0]\n')
    sm = A.score_map('one_wall', tmp_path / 'e.yaml', np.array([-4.5, -3.5, 0.0]))
    assert sm['map_empty'] and sm['fit_failed'] and sm['placed']['precision_1cell'] == 0.0 and sm['fitted']['recall_1cell'] == 0.0


def test_9_11_native_iou_scores_a_perfect_map_one_and_a_map_off_by_one_cell_below_the_limit(tmp_path):
    """The true outline drawn on a grid that is not aligned with the world scores 1.0; the same map placed 5 cm off scores
    well under the 0.5 of acceptance.json, so the check still tells a wrong map from a right one."""
    import compare_9_11 as C
    pts, res = C.surface_pts('room'), 0.05
    lo = np.floor(pts.min(0) / res - 2) * res + 0.0137
    n = np.ceil((pts.max(0) - lo) / res).astype(int) + 2
    img = np.full((n[1], n[0]), 254, np.uint8)
    c, r = np.floor((pts - lo) / res).astype(int).T
    img[r, c] = 0
    (tmp_path / 'm.pgm').write_bytes(b'P5 %d %d 255\n' % (n[0], n[1]) + img[::-1].tobytes())
    (tmp_path / 'm.yaml').write_text(f'image: m.pgm\nresolution: {res}\norigin: [{lo[0]}, {lo[1]}, 0]\n')
    assert C.native_iou('room', tmp_path / 'm.yaml', np.zeros(3), pts)['iou'] == 1.0
    assert C.native_iou('room', tmp_path / 'm.yaml', np.array([res, 0, 0.0]), pts)['iou'] < run.ACC['9.11']['checks']['min_iou_native']['min']
    assert C.native_iou('room', tmp_path / 'm.yaml', None)['iou'] == 0.0
