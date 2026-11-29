"""Module 18 acceptance tests: results.json against validate.py's ACCEPT, the bridge core re-checked on short runs, and one
live ROS 2 run of the bridge (skipped when ROS 2 Humble or the colcon build is not available, or domain 61 is busy)."""
import importlib.util
import json
import math
import pathlib
import sys
import time

import numpy as np
import pytest

mujoco = pytest.importorskip('mujoco')
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / 'src' / 'go2_mujoco_bridge'))
from common import GO2_XML  # noqa: E402
import integration as I  # noqa: E402
from go2_mujoco_bridge import core as K  # noqa: E402
_spec = importlib.util.spec_from_file_location('m18_validate', HERE / 'validate.py')
V = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V)

pytestmark = pytest.mark.skipif(not GO2_XML.exists(), reason='run modules/fetch_go2.sh first')
KNOWN_MISSES = {'lifecycle_clock_rate_after_activate_max_hz',      # README, Failure analysis 3
                'e2e_minus_offline_median_ms_limited',            # README, Failure analysis 2 (missed in run 2)
                'pacing_absolute_rtf_err'}                        # README, Failure analysis 1 (missed at load 13.5)


def test_results_json_meets_acceptance():
    res = json.load(open(HERE / 'results.json'))
    failed = {k for k, c in res['checks'].items() if not c['passed']}
    assert failed <= KNOWN_MISSES, failed - KNOWN_MISSES
    assert set(res['checks']) == set(V.ACCEPT)                     # no row dropped
    for k, c in res['checks'].items():                              # thresholds in the file are the registered ones
        assert (c['op'], c['threshold']) == tuple(V.ACCEPT[k])


def test_conversions():
    rng = np.random.default_rng(3)
    from scipy.spatial.transform import Rotation
    for q in rng.normal(size=(200, 4)):
        q /= np.linalg.norm(q)
        assert np.abs(K.rotation(q) - Rotation.from_quat(K.quat_ros(q)).as_matrix()).max() < 1e-14
    t = 0.0
    for k in range(1, 20001):
        t += 0.002
        from fractions import Fraction
        assert K.stamp(t) == divmod(round(Fraction(t) * 10 ** 9), 10 ** 9)
    assert K.stamp(0.9999999999) == (1, 0)                          # rounding carries into the seconds
    qpos = np.r_[0, 0, 0.3, np.cos(0.4), 0, 0, np.sin(0.4), np.zeros(12)]   # yawed 0.8 rad
    qvel = np.r_[1.0, 0, 0, 0, 0, 0.5, np.zeros(12)]
    v_b, w_b = K.odom_twist(qpos, qvel)
    assert np.allclose(v_b, [math.cos(0.8), -math.sin(0.8), 0]) and np.allclose(w_b, [0, 0, 0.5])


def test_cmdfilter():
    f = K.CmdFilter()
    f.set((2.0, -1.0, 9.0), 0.0)
    assert np.allclose(f.target, [0.8, -0.3, 1.5])
    assert not f.set((math.inf, 0, 0), 0.0) and f.rejected == 1 and np.allclose(f.target, [0.8, -0.3, 1.5])
    f = K.CmdFilter(); f.set((0.4, 0.0, 0.0), 0.0)
    u = [f(t, 0.004)[0] for t in np.arange(0, 2.0, 0.004)]
    k_peak = int(np.argmax(u))
    assert abs(max(u) - 0.4) < 1e-12 and abs(k_peak * 0.004 - 0.396) < 1e-9   # ramp at 1 m/s^2 from the first tick
    k_zero = next(k for k, x in enumerate(u) if k > k_peak and x <= 1e-12)
    assert abs(k_zero * 0.004 - (0.5 + 0.4)) <= 0.004 + 1e-9                    # timeout + v / a
    f.reset()
    assert np.all(f(10.0, 0.004) == 0)


def test_pacer_reanchors_instead_of_bursting():
    for max_lag, limit in ((0.1, 26), (math.inf, 51)):
        clk = [0.0]
        pc = K.Pacer(0.004, 1.0, max_lag=max_lag, clock=lambda: clk[0], sleep=lambda s: clk.__setitem__(0, clk[0] + s))
        for _ in range(50):
            pc.wait(); clk[0] += 0.002
        clk[0] += 4.0
        t_res, n = clk[0], 0
        while clk[0] - t_res < 0.1:
            pc.wait(); clk[0] += 0.002; n += 1
        assert n == limit, (max_lag, n)


def test_end_of_window_lag_sets_rtf():
    """README Theory 1: the logged lag is l_k + c_{k-1} - T (negative = slack), and without re-anchors the wall time of
    a window is N T + lam_end, so a stall just before the window is cut costs RTF that a stall earlier would not."""
    def window(stall_at):
        clk = [0.0]
        pc = K.Pacer(0.004, 1.0, clock=lambda: clk[0], sleep=lambda s: clk.__setitem__(0, clk[0] + s))
        n, lags = 0, []
        while clk[0] < 1.5:
            lags.append(pc.wait()); clk[0] += 0.002; n += 1
            if n == stall_at:
                clk[0] += 0.060
        lam = clk[0] - (pc.t0 + pc.k * 0.004)
        return n * 0.004 / clk[0], n * 0.004 / (n * 0.004 + lam), lags
    early, early_pred, lags = window(125)                       # 60 ms stall at 0.5 s: paid back
    late, late_pred, _ = window(360)                            # the same at 1.44 s: still owed when the window ends
    assert lags[1] == pytest.approx(-0.002)                     # 2 ms tick, 4 ms period: 2 ms of slack, logged negative
    assert abs(early - early_pred) < 1e-12 and abs(late - late_pred) < 1e-12
    assert abs(early - 1.0) < 0.0015 and 0.95 < late < 0.97


def test_simcore_equals_module09_loop():
    import sim
    L = K._imports()[2]
    prof = lambda t: np.array([0.3, 0.0, 0.4]) if t >= 0.101 else np.zeros(3)   # noqa: E731
    m, d = K._imports()[3].build_model()
    sim.place_on_ground(m, d)
    c = L.Locomotion(m, L.gaits()['stand'])
    sim.run(m, d, c, K.SETTLE, K.CTRL_DT)
    t0 = d.time
    g = L.gaits()['trot']; c.gait = L.Gait(g.name, g.period, g.duty, g.offsets - t0 / g.period)

    def ctrl(m_, d_):
        c.cmd[:] = prof(d_.time - t0)
        return c(m_, d_)
    sim.run(m, d, ctrl, 0.6, K.CTRL_DT)
    core = K.SimCore()
    while core.t < t0 + 0.6 - 1e-9:
        core.tick(prof(core.t - t0))
    assert np.array_equal(core.d.qpos, d.qpos)


def test_hz_lines_and_cmd_split():
    text = 'average rate: 247.5\n\tmin: 0.002s max: 0.007s std dev: 0.00068s window: 249\naverage rate: 250.1\n' \
           '\tmin: 0.002s max: 0.007s std dev: 0.00068s window: 1000\n'
    assert V.hz_lines(text) == [(247.5, 249), (250.1, 1000)]
    # ticks every 4 ms, each busy for its first 2 ms; one message published inside a tick, one between ticks
    ts = np.arange(0, 0.1, 0.004)
    tick = np.zeros((len(ts), 5)); tick[:, 0] = ts + 0.002; tick[:, 3] = 0.0015; tick[:, 4] = 0.0005
    P = dict(cmd_pub=np.array([[0.0401, 0, 0, 0], [0.0431, 0, 0, 0]]))
    B = dict(tick=tick, rx=np.array([[0.0419, 0, 0, 0, 0, 1], [0.0433, 0, 0, 0, 0, 1]]))
    r = V.cmd_split(P, B)
    assert r['frac_in_tick'] == 0.5 and abs(r['in_tick_ms'][50] - 1.8) < 1e-9 and abs(r['out_tick_ms'][50] - 0.2) < 1e-9
    assert r['frac_used_by_earliest_tick'] == 1.0                   # both reach the tick at 0.044 s


def test_response_models():
    wn = 6.0
    tp = 2 / wn                                                     # step model peak: (1 + e^-2) at t = 2 / wn
    assert abs(I.step_response(tp, wn) - (1 + math.exp(-2))) < 1e-12
    assert I.step_response(tp, wn) > max(I.step_response(tp - 1e-3, wn), I.step_response(tp + 1e-3, wn))
    t = I.step_cross_time(wn, 0.2)
    assert abs(I.step_response(t, wn) - 0.2) < 1e-12
    a = 1.0
    tr = I.ramp_cross_time(wn, a, 0.1)
    assert abs(I.ramp_response(tr, wn, a) - 0.1) < 1e-12 and 0.16 < tr < 0.163
    assert abs(V.stutter_mean(0.4, 1.0, 0.5, 1.0) - 0.2) < 1e-12


ROS_OK = pathlib.Path('/opt/ros/humble/setup.bash').exists()


@pytest.mark.skipif(not ROS_OK, reason='ROS 2 Humble not installed')
def test_live_bridge(tmp_path):
    if not (I.WORK / 'install' / 'setup.bash').exists():
        assert I.build()[0]
    if not I.graph_empty():
        pytest.skip(f'ROS_DOMAIN_ID {I.DOMAIN} busy')
    b = I.start('bridge', tmp_path / 'b.log', log_path=str(tmp_path / 'b.npz'))
    time.sleep(2.0)
    p = I.start('probe', tmp_path / 'p.log', use_sim_time=True, duration=3.0, out=str(tmp_path / 'p.npz'),
                schedule=[0.0, 0.3, 0.0, 0.0], late_join=1.5)
    assert p.wait(30) == 0
    assert b.stop() == 0
    P, B = np.load(tmp_path / 'p.npz'), np.load(tmp_path / 'b.npz')
    for k, nominal in V.NOMINAL.items():
        assert len(P[k]) > 0.8 * nominal * 2.5, k                    # at least 80% of the nominal count in 2.5 s
    assert int(P['imu_reliable']) == 0 and int(P['imu_incompatible']) >= 1
    assert int(P['static_transient']) == 1 and int(P['static_volatile']) == 0
    assert len(B['rx']) == len(P['cmd_pub'])                          # every /cmd_vel arrived (loopback, in order)
    assert B['tick'][:, 5].max() > 0.29                               # the command reached the controller
