"""Checks behind chapters 14 to 16: the SW01 held-out result is frozen and re-judges; the chord-error law the keyframe
section of chapter 15 derives."""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE.parent))
import motionlab as ml  # noqa: E402


def test_sw01_result_is_frozen_and_rejudges():
    acc = json.loads((HERE / 'acceptance.json').read_text())['SW01']
    res = json.loads((HERE / 'results' / 'SW01.json').read_text())
    lock = json.loads((HERE / 'acceptance.lock.json').read_text())['SW01']
    assert res['acceptance_hash'] == lock['hash'] == ml.protocol.stage_hash(HERE, 'SW01', acc)
    checks, ok = ml.judge(acc['checks'], res['measured'])
    assert ok and res['status'] == 'verified'
    assert set(acc['tuning_seeds']).isdisjoint(acc['heldout_seeds'])
    assert any(c['id'] == 'SW01' for c in json.loads((HERE / 'acceptance.json').read_text())['changes'])


def test_chord_error_is_the_sagitta():
    rho = 0.05
    for K in (8, 16, 32):
        th = np.linspace(0, np.pi / 2, 4001); arc = rho * np.c_[np.cos(th), np.sin(th)]
        knots = arc[np.round(np.linspace(0, 4000, K + 1)).astype(int)]
        e = 0.0
        for a, b in zip(knots[:-1], knots[1:]):                         # exact point-to-segment distance
            u = np.clip(((arc - a) @ (b - a)) / ((b - a) @ (b - a)), 0, 1)
            seg = np.linalg.norm(arc - (a + u[:, None] * (b - a)), axis=1)
            inside = (np.arctan2(arc[:, 1], arc[:, 0]) >= np.arctan2(a[1], a[0])) & (np.arctan2(arc[:, 1], arc[:, 0]) <= np.arctan2(b[1], b[0]))
            e = max(e, seg[inside].max())
        ell = 2 * rho * np.sin(np.pi / 4 / K)
        assert abs(e - ell ** 2 / (8 * rho)) < 0.05 * e
