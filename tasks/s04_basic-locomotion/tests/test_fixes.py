"""Checks of the stored calibrations and results of the stage 4 fixes (no ROS, no simulator):  python3 -m pytest -q tests"""
import json
import pathlib

import numpy as np

HERE = pathlib.Path(__file__).resolve().parents[1]


def test_414_feedforward_inverts_the_measured_map():
    t = json.loads((HERE / 'params/4.14_ff.json').read_text())
    assert np.all(np.diff(t['speed']) > 0)                                      # a map that can be inverted
    ref = [0.05, 0.10, 0.15, 0.20, 0.25, 0.30]
    assert np.allclose(np.interp(ref, t['speed'], t['cmd']), [0.0854, 0.1277, 0.1698, 0.2132, 0.2573, 0.2971], atol=2e-4)


def test_411_feedforward_is_the_fixed_point_of_the_last_calibration_pass():
    p = json.loads((HERE / 'params/4.11_turn_ff.json').read_text())
    last = p['calibration'][-1]                                                 # ff applied, body velocity measured
    assert np.allclose([p['ff_vx'], p['ff_vy']], np.array(last['ff']) - last['body_velocity'][:2], atol=1e-9)
    assert max(abs(v) for v in last['body_velocity'][:2]) < 5e-4                  # residual body velocity, m/s


def test_result_status_agrees_with_its_checks():
    for f in sorted((HERE / 'results').glob('4.[0-2][0-9].json')):
        r = json.loads(f.read_text())
        assert r['status'] == ('verified' if all(c['passed'] for c in r['checks'].values()) else 'failed'), f.name
