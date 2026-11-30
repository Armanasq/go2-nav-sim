"""Module 18 experiment: the go2_mujoco_bridge package checked without ROS (fundamental), as a running ROS 2 graph
(intermediate: rates, real-time factor, QoS, sim time, CLI inspection) and end to end (advanced: /cmd_vel-to-motion latency,
lifecycle variant, driving with `ros2 topic pub`, video). Writes results.json, figures/ and media/.

  .venv-modules/bin/python modules/m18_ros2/validate.py            # everything, about 9 min wall, one core busy at a time
  .venv-modules/bin/python modules/m18_ros2/validate.py --reuse    # re-analyse the ROS runs already in /tmp/m18_arman/runs;
                                                                    # the offline part is re-run (it is cheap but load-dependent)
  .venv-modules/bin/python modules/m18_ros2/validate.py --reuse --bag-burst   # also replay the kept bag (Theory 10)
Each run also writes a copy of results.json to history/<date>-<time>_<mode>.json.

ROS processes run under /usr/bin/python3 on ROS_DOMAIN_ID 61 (integration.ros_env). Thresholds in ACCEPT were set after a
smoke run of the bridge and probe (10 s, unpinned) and the offline prototypes of the step response, before the first full run.
The rows marked 'third run' in ACCEPT (tf2, bag, GIL, action) were added and given thresholds after smoke runs of those
experiments and before the third full run; cli_topic_hz_rel_err was redefined then (README, Validation)."""
import argparse
import contextlib
import fcntl
import json
import math
import os
import pathlib
import platform
import resource
import subprocess
import sys
import threading
import time

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / 'src' / 'go2_mujoco_bridge'))
import sim  # noqa: E402  (MUJOCO_GL before mujoco)
import figstyle as fs  # noqa: E402
import numpy as np  # noqa: E402
import mujoco  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402
import integration as I  # noqa: E402
from go2_mujoco_bridge import core as K  # noqa: E402
from common import G  # noqa: E402

L = K._imports()[2]                            # module 09 locomotion (core put it on sys.path)
C = fs.C
FIG, MEDIA = HERE / 'figures', HERE / 'media'
RUNS = I.WORK / 'runs'
P_CORES, E_CORES = '4-7', '24-27'              # i9-13980HX: cpus 0-15 are P-core threads (5.4 GHz), 16-31 E-cores (4.0 GHz)
# P_CORES is replaced at the start of ros_runs() by the two least busy P-cores (both hyperthreads of each), see quiet_pcores()
V_STEP, V_TH = 0.5, 0.1                        # m/s: step size of the latency test, and the "it moves" threshold
WN = 6.0                                       # rad/s, module 09 Locomotion default wn[0] (x position loop)
STEP_T0, STEP_PERIOD, N_STEPS = 3.0, 4.13, 6   # s: latency schedule, steps 4.13 s apart (not a multiple of the 0.4 s trot)
DRIVE = [  # what the video shows: (ros2 topic pub YAML, messages at 10 Hz)
    ('{linear: {x: 0.5}}', 40), ('{linear: {x: 0.4}, angular: {z: 0.6}}', 40), ('{linear: {y: 0.2}}', 30),
    ('{angular: {z: -1.0}}', 25)]
STUTTER = ('{linear: {x: 0.4}}', 6)            # ros2 topic pub -r 1: one message per second against a 0.5 s watchdog

RATE_WIN = 1.0                                 # s, window of the lifecycle /clock rate check (ACCEPT_CHANGES)

# Record of acceptance changes: key -> what changed and why. No threshold was changed, two definitions were.
ACCEPT_CHANGES = {
    'gil_in_tick_delay_ratio': dict(
        threshold_old=0.5, threshold_new=0.5, definition_old='median in-tick delay, 50 us / default',
        definition_new='(in-tick median - between-ticks median) with 50 us / the same with the default interval',
        reason='the in-tick delay is F + W (F: transport and executor wake-up, 0.35 ms between ticks; W: GIL wait). The model of '
               'Theory 8 predicts W only; the ratio (F + W50) / (F + Wdef) rose from 0.35-0.43 to 0.54 when the machine was idle '
               'and the tick shortened from 3.3-4.4 ms to 2.1 ms (Wdef 1.7-2.0 -> 0.67 ms), because F stayed. Removing F measures '
               'W50 / Wdef, which is what the hypothesis is about'),
    'lifecycle_clock_rate_after_activate_max_hz': dict(
        threshold_old=275.0, threshold_new=275.0, window_old_s=0.2, window_new_s=RATE_WIN,
        reason='a catch-up burst after a 4 s pause runs at 2x (500 Hz) for 4 s; in a 0.2 s window one 4 ms lag already moves '
               'the rate by 25 Hz, so 275 Hz (+10 %) sat at the noise of the statistic. 1 s windows hold 250 ticks, 10 % = 25 ticks '
               '= 0.1 s of pay-back, below the 0.15 s stall at which the pacer re-anchors'),
}

ACCEPT = {
    # fundamental (no ROS)
    'quat_vs_scipy_max': ('<', 1e-14), 'quat_vs_mujoco_max': ('<', 1e-14),
    'stamp_exact_frac': ('>=', 1.0),
    'odom_twist_vs_mj_objectVelocity_max': ('<', 1e-12),
    'imu_gyro_vs_previous_state_max': ('<', 1e-12),
    'imu_acc_standing_minus_g_abs': ('<', 0.05),
    'simcore_vs_module09_qpos_max': ('<=', 0.0),
    'cmdfilter_stop_time_err_s': ('<=', 0.004),
    'pacer_fake_burst_ticks': ('<=', 26),
    'pacing_absolute_rtf_err': ('<', 0.005),
    'pacing_absolute_rtf_err_median': ('<', 0.005),   # this revision: median of 5 windows, same threshold
    # intermediate (ROS graph, bridge pinned to P-cores)
    'build_ok': ('==', 1),
    'rate_rel_err_max_pcore': ('<', 0.02),
    'rtf_pcore': ('>', 0.99),
    'gap_p99_over_T_max_pcore': ('<', 2.5),
    'qos_reliable_sub_msgs': ('==', 0), 'qos_incompatible_events': ('>=', 1),
    'tf_static_late_transient': ('==', 1), 'tf_static_late_volatile': ('==', 0),
    'imu_age_simtime_ms': ('==', 2.0),
    'cli_topic_hz_rel_err': ('<', 0.02),            # third run: worst full-window (1000 sample) line, bridge pinned
    'cli_nodes_found': ('==', 1),
    'launch_node_and_params_ok': ('==', 1),         # third run
    # third run: tf2 lookups, bag record and replay on simulated time
    'tf_latest_ok_frac_simtime': ('>=', 1.0),
    'tf_now_timeout_ok_frac_own_listener': ('>=', 0.99),
    'tf_now_timeout_ok_frac_shared_listener': ('<', 0.5),
    'tf_now_ok_frac_walltime': ('==', 0.0),
    'bag_record_imu_loss_frac': ('<', 0.01),
    'bag_replay_stamps_in_published_frac': ('>=', 1.0),
    'bag_replay_imu_age_ms': ('==', 2.0),
    'bag_replay_r2_rate_rel_err': ('<', 0.05),
    'bag_replay_tf_static_late_transient': ('==', 1),
    'bag_clock_flag_backward_jumps': ('>=', 1),
    # advanced
    'cmd_transport_p95_ms': ('<', 5.0), 'odom_transport_p95_ms': ('<', 5.0),
    'cmd_to_tick_max_ms': ('<', 6.0),
    'e2e_minus_offline_median_ms_limited': ('<', 15.0), 'e2e_minus_offline_median_ms_unlimited': ('<', 15.0),
    'e2e_median_ms_unlimited': ('<', 60.0),
    'lifecycle_msgs_while_not_active': ('==', 0),
    'lifecycle_sim_advance_while_inactive_s': ('<=', 0.0),
    'lifecycle_clock_rate_after_activate_max_hz': ('<', 275.0),
    'lifecycle_configure_ms': ('<', 1000.0),
    'watchdog_stop_err_s': ('<=', 0.012),
    'stutter_mean_speed_rel_err': ('<', 0.15),
    'video_ok': ('==', 1),
    # third run: GIL contention, executors and callback groups (action cancel)
    'gil_in_tick_delay_ratio': ('<', 0.5),
    'gil_tick_mean_ratio': ('<', 1.1),
    'action_cancel_ms_multi': ('<', 50.0),
    'action_status_multi_canceled': ('==', 1),
    'action_status_single_succeeded': ('==', 1),
}


def check(res):
    out = {}
    for k, (op, thr) in ACCEPT.items():
        v = res.get(k)
        if v is None or (isinstance(v, float) and math.isnan(v)):
            out[k] = dict(value=None, op=op, threshold=thr, passed=False)
            continue
        ok = dict(zip(('<', '<=', '>', '>=', '=='), (v < thr, v <= thr, v > thr, v >= thr, v == thr)))[op]
        out[k] = dict(value=v, op=op, threshold=thr, passed=bool(ok))
    return out


@contextlib.contextmanager
def pinned(cpus):
    old = os.sched_getaffinity(0)
    os.sched_setaffinity(0, cpus)
    try:
        yield
    finally:
        os.sched_setaffinity(0, old)


@contextlib.contextmanager
def render_lock():
    with open('/tmp/go2_render.lock', 'w') as fh:
        fcntl.flock(fh, fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(fh, fcntl.LOCK_UN)


def cpu_busy(dt=0.5):
    """Busy fraction of every CPU over dt seconds, from /proc/stat (idle + iowait count as idle)."""
    def snap():
        return {int(ln.split()[0][3:]): [int(x) for x in ln.split()[1:]] for ln in open('/proc/stat')
                if ln.startswith('cpu') and ln[3].isdigit()}
    a = snap(); time.sleep(dt); b = snap()
    out = {}
    for k in a:
        d = [y - x for x, y in zip(a[k], b[k])]
        out[k] = 1.0 - (d[3] + d[4]) / max(sum(d), 1)
    return out


def quiet_pcores(n_cores=2):
    """The n least busy physical P-cores (cpus 2i and 2i+1 are the two threads of core i on this CPU), as a sorted list of
    cpus, and the busy fractions they had. On a shared machine a fixed '4-7' can be the busiest place to run."""
    busy = cpu_busy()
    pick = sorted(range(8), key=lambda i: busy[2 * i] + busy[2 * i + 1])[:n_cores]
    cpus = sorted(c for i in pick for c in (2 * i, 2 * i + 1))
    return cpus, {c: round(busy[c], 3) for c in cpus}


def cpus_str(cpus):
    return ','.join(map(str, cpus))


# ==== fundamental: conversions, time pairing, the core equals module 09, command filter, pacing =========================

def fundamental():
    r = {}
    rng = np.random.default_rng(0)
    Q = rng.normal(size=(1000, 4)); Q /= np.linalg.norm(Q, axis=1, keepdims=True)
    e_sc, e_mj, wrong = 0.0, 0.0, []
    Rm = np.zeros(9)
    for q in Q:
        R = K.rotation(q)
        e_sc = max(e_sc, np.abs(R - Rotation.from_quat(K.quat_ros(q)).as_matrix()).max())
        mujoco.mju_quat2Mat(Rm, q); e_mj = max(e_mj, np.abs(R - Rm.reshape(3, 3)).max())
        wrong.append(np.degrees((Rotation.from_quat(q) * Rotation.from_quat(K.quat_ros(q)).inv()).magnitude()))
    r['quat_vs_scipy_max'], r['quat_vs_mujoco_max'] = float(e_sc), float(e_mj)
    r['quat_wrong_order_angle_deg_median'] = float(np.median(wrong))
    # stamps: d.time accumulates 0.002 per step. Reference: the float d.time converted exactly (Fraction), rounded to ns.
    # Against it, stamp() (round) and the common truncating split int(t), int((t - int(t)) * 1e9).
    from fractions import Fraction
    t, n_ok, n_naive, N = 0.0, 0, 0, 200000
    for k in range(1, N + 1):
        t += 0.002
        exact = divmod(round(Fraction(t) * 10 ** 9), 10 ** 9)
        n_ok += K.stamp(t) == exact
        s = int(t); n_naive += (s, int((t - s) * 1e9)) == exact
    r['stamp_exact_frac'], r['stamp_naive_exact_frac'] = n_ok / N, n_naive / N
    r['time_float_drift_after_200k_steps_s'] = float(t - N * 0.002)
    # a trot with turning: odometry twist frame, IMU pairing, standing accelerometer
    c = K.SimCore()
    m, d = c.m, c.d
    res6, dc = np.zeros(6), mujoco.MjData(m)
    e_tw, e_gp, e_gc, e_inert, acc_st, steps = 0.0, 0.0, 0.0, 0.0, [], 0
    while d.time < 3.0 - 1e-9:
        u = np.array([0.5, 0.0, 0.8]) if d.time > 1.0 else np.zeros(3)
        if not c.walking and d.time >= c.settle - 1e-9:
            c.tick(u); continue                          # let SimCore switch the gait, then step by hand below
        c.ctrl.cmd[:] = u if c.walking else 0.0
        tau = c.ctrl(m, d)
        d.ctrl[c.idx.act] = np.clip(tau, c.lo, c.hi)
        mujoco.mj_step(m, d)
        w_prev = d.qvel[3:6].copy()                      # state at the start of the second step
        mujoco.mj_step(m, d)
        _, gyro, acc = c.imu()
        e_gp = max(e_gp, np.abs(gyro - w_prev).max())
        e_gc = max(e_gc, np.abs(gyro - d.qvel[3:6]).max())
        dc.qpos[:], dc.qvel[:] = d.qpos, d.qvel
        mujoco.mj_forward(m, dc)                         # cvel of the current state (d.cvel is one step old, like sensordata)
        mujoco.mj_objectVelocity(m, dc, mujoco.mjtObj.mjOBJ_XBODY, c.idx.base, res6, 1)   # XBODY: body frame, not inertial
        _, _, _, vb, wb = c.base()
        e_tw = max(e_tw, np.abs(res6[3:] - vb).max(), np.abs(res6[:3] - wb).max())
        mujoco.mj_objectVelocity(m, dc, mujoco.mjtObj.mjOBJ_BODY, c.idx.base, res6, 1)
        e_inert = max(e_inert, np.abs(res6[3:] - vb).max())
        if 0.3 <= d.time <= 0.5:
            acc_st.append(acc)
        steps += 1
    r['odom_twist_vs_mj_objectVelocity_max'] = float(e_tw)
    r['odom_twist_vs_mjOBJ_BODY_inertial_frame_max'] = float(e_inert)
    r['imu_gyro_vs_previous_state_max'], r['imu_gyro_vs_current_state_max'] = float(e_gp), float(e_gc)
    a = np.array(acc_st).mean(0)
    r['imu_acc_standing_mean'] = a.tolist()
    r['imu_acc_standing_minus_g_abs'] = float(abs(np.linalg.norm(a) - G))
    # SimCore against module 09's own loop (sim.run + Locomotion, as modules/m09_locomotion/validate.py trial())
    prof = lambda t: np.array([0.3, 0.0, 0.4]) if 0.501 <= t < 2.003 else np.zeros(3)   # noqa: E731  off the 4 ms grid
    m2, d2 = K._imports()[3].build_model()
    sim.place_on_ground(m2, d2)
    c2 = L.Locomotion(m2, L.gaits()['stand'])
    sim.run(m2, d2, c2, K.SETTLE, K.CTRL_DT)
    t0 = d2.time
    g = L.gaits()['trot']; c2.gait = L.Gait(g.name, g.period, g.duty, g.offsets - t0 / g.period)
    traj_a = []

    def ctrl(m_, d_):
        c2.cmd[:] = prof(d_.time - t0)
        return c2(m_, d_)
    traj_a = sim.run(m2, d2, ctrl, 2.5, K.CTRL_DT, on_step=lambda m_, d_: d_.qpos.copy())[1::2]
    core = K.SimCore()
    traj_b = []
    while core.t < 3.0 - 1e-9:
        core.tick(prof(core.t - t0)); traj_b.append(core.d.qpos.copy())
    traj_b = traj_b[-len(traj_a):]
    r['simcore_vs_module09_qpos_max'] = float(np.abs(np.array(traj_a) - np.array(traj_b)).max())
    r['simcore_vs_module09_ticks'] = len(traj_a)
    # command filter: clamp, reject, ramp, watchdog
    f = K.CmdFilter()
    f.set((2.0, 1.0, -3.0), 0.0)
    r['cmdfilter_clamped'] = f.target.tolist()
    f.set((float('nan'), 0, 0), 0.0)
    r['cmdfilter_rejected_nan'], r['cmdfilter_target_after_nan'] = f.rejected, f.target.tolist()
    # (0.8, 0, 1.5) at 10 Hz until t = 1 s, then silence. One message alone would not do: the watchdog fires at 0.5 s,
    # when the 1 m/s^2 ramp has reached only 0.5 m/s.
    f = K.CmdFilter()
    tt, U, T_LAST = np.round(np.arange(0, 3.0, K.CTRL_DT), 9), [], 1.0
    for t_ in tt:
        if t_ <= T_LAST + 1e-9 and abs(t_ * 10 - round(t_ * 10)) < 1e-6:
            f.set((0.8, 0.0, 1.5), t_)
        U.append(f(t_, K.CTRL_DT))
    U = np.array(U)
    t_full = tt[np.flatnonzero(U[:, 0] >= 0.8 - 1e-12)[0]]
    t_zero = tt[np.flatnonzero((tt > T_LAST) & (np.abs(U).max(1) < 1e-12))[0]]
    pred_zero = T_LAST + K.TIMEOUT + max(0.8 / 1.0, 1.5 / 2.0)
    r['cmdfilter_time_to_full_s'], r['cmdfilter_stop_time_s'], r['cmdfilter_stop_time_pred_s'] = float(t_full), float(t_zero), pred_zero
    r['cmdfilter_stop_time_err_s'] = float(abs(t_zero - pred_zero))
    # pacer with a fake clock: a 2 ms tick, a 4 s pause (an inactive lifecycle node that forgot to re-anchor), then resume
    for name, max_lag in (('pacer_fake_burst_ticks', 0.1), ('pacer_fake_burst_ticks_no_reanchor', math.inf)):
        clk = [0.0]
        pc = K.Pacer(0.004, 1.0, max_lag=max_lag, clock=lambda: clk[0], sleep=lambda s: clk.__setitem__(0, clk[0] + s))
        for _ in range(100):
            pc.wait(); clk[0] += 0.002
        clk[0] += 4.0
        t_res, n = clk[0], 0
        while clk[0] - t_res < 0.1:
            pc.wait(); clk[0] += 0.002; n += 1
        r[name] = n
    r['pacing'] = pacing_offline()
    r['pacing_absolute_rtf_err'] = abs(r['pacing']['absolute']['rtf'] - 1.0)
    r['pacing_absolute_rtf_err_median'] = abs(float(np.median([w['rtf'] for w in r['pacing']['absolute_windows']])) - 1.0)
    r['gil'] = gil_offline()
    return r


def _absolute_window(c, wall, stall=None):
    """One window of the absolute schedule (core.Pacer) with the real SimCore tick. `stall` = (at_s, dur_s) sleeps dur_s
    once, inside the first tick that starts after at_s, to imitate another process taking the CPU. Returns the window's
    RTF and its decomposition (README Theory 1): wall = N T + (time given up at re-anchors) + lam_end, where lam_end is the
    lag the next wait() would log when the window is cut."""
    pc = K.Pacer(K.CTRL_DT)
    t0, s0, n0, trace, done = time.monotonic(), c.t, c.ticks, [], stall is None
    while time.monotonic() - t0 < wall:
        due, r0 = (None if pc.t0 is None else pc.t0 + pc.k * K.CTRL_DT), pc.reanchors
        lag = pc.wait()
        if pc.reanchors > r0:                              # wait() returns 0 on a re-anchor; trace the lag it gave up
            lag = time.monotonic() - due
        trace.append((time.monotonic() - t0, lag))
        c.tick(np.zeros(3))
        if not done and time.monotonic() - t0 >= stall[0]:
            time.sleep(stall[1]); done = True
    t_end = time.monotonic()
    n, W = c.ticks - n0, t_end - t0
    lam_end = t_end - (pc.t0 + pc.k * K.CTRL_DT)
    trace.append((t_end - t0, lam_end))                    # the lag when the window is cut
    out = dict(rtf=float((c.t - s0) / W), ticks=int(n), reanchors=int(pc.reanchors), overruns=int(pc.overruns),
               final_lag_ms=1e3 * lam_end, given_up_ms=1e3 * (W - n * K.CTRL_DT - lam_end))
    return out, np.array(trace)


PACE_TRACES = {}                               # lag traces of the stall experiment, for fig_pacing (not in results.json)


def pacing_offline(wall=1.5, n_abs=5):
    """Three ways to hold 250 Hz with the real SimCore tick, on the two least busy P-cores: sleep(period) after each tick;
    sleep(period - tick); the absolute schedule of core.Pacer. 'absolute' is the first absolute window (the check's
    original definition); 'absolute_windows' repeats it n_abs times, back to back (this revision)."""
    cpus, busy = quiet_pcores()
    out = dict(cpus=cpus, cpu_busy_before=busy, load_average=os.getloadavg()[0])
    with pinned(set(cpus)):
        for mode in ('naive', 'relative'):
            c = K.SimCore()
            t0, s0 = time.monotonic(), c.t
            while time.monotonic() - t0 < wall:
                a = time.monotonic()
                c.tick(np.zeros(3))
                el = time.monotonic() - a
                time.sleep(K.CTRL_DT if mode == 'naive' else max(0.0, K.CTRL_DT - el))
            out[mode] = dict(rtf=float((c.t - s0) / (time.monotonic() - t0)), ticks=c.ticks)
        c = K.SimCore()
        out['absolute_windows'] = [_absolute_window(c, wall)[0] for _ in range(n_abs)]
        out['absolute'] = out['absolute_windows'][0]
        # this revision: break the absolute schedule on purpose. A stall early in the window is paid back by back-to-back
        # ticks; the same stall near the end is not, and a stall longer than max_lag = 0.1 s is given up at a re-anchor
        out['stalls'] = {}
        for name, st in (('none', None), ('60ms_at_0.5s', (0.5, 0.060)), ('60ms_at_1.45s', (1.45, 0.060)),
                         ('150ms_at_0.5s', (0.5, 0.150))):
            out['stalls'][name], PACE_TRACES[name] = _absolute_window(c, wall, st)
    out['load_average_end'] = os.getloadavg()[0]
    return out


def gil_offline(wall=3.0, intervals=(0.005, 0.00005)):
    """The GIL without ROS: a thread runs SimCore ticks on the Pacer schedule (as the bridge's sim thread does) while the
    main thread sleeps for random 1-4 ms and records how late it wakes. time.sleep releases the GIL; waking needs it back.
    Split by whether the wake-up was due while a tick was running. Repeated for each sys.setswitchinterval value."""
    cpus, _ = quiet_pcores()
    out, old = dict(cpus=cpus), sys.getswitchinterval()
    with pinned(set(cpus)):
        for sw in intervals:
            sys.setswitchinterval(sw)
            c = K.SimCore()
            for _ in range(150):
                c.tick(np.zeros(3))
            stop, spans = [False], []

            def loop():
                pc = K.Pacer()
                while not stop[0]:
                    pc.wait(); a = time.monotonic(); c.tick(np.zeros(3)); spans.append((a, time.monotonic()))
            th = threading.Thread(target=loop); th.start()
            rng, late, due = np.random.default_rng(0), [], []
            t0 = time.monotonic()
            while time.monotonic() - t0 < wall:
                s_ = rng.uniform(0.001, 0.004); a = time.monotonic(); time.sleep(s_)
                late.append(time.monotonic() - a - s_); due.append(a + s_)
            stop[0] = True; th.join()
            late, due, sp = np.array(late) * 1e3, np.array(due), np.array(spans)
            j = np.searchsorted(sp[:, 0], due, side='right') - 1
            inside = (j >= 0) & (due < sp[np.maximum(j, 0), 1])
            out[f'{sw * 1e6:g}us'] = dict(n=int(len(late)), frac_in_tick=float(inside.mean()),
                                          late_in_tick_median_ms=float(np.median(late[inside])),
                                          late_out_tick_median_ms=float(np.median(late[~inside])),
                                          tick_median_ms=float(np.median(np.diff(sp, axis=1)) * 1e3))
    sys.setswitchinterval(old)
    return out


# ==== offline response: what the physics needs, without ROS ===============================================================

def offline_response(n_phase=10):
    """SimCore + CmdFilter, a 0 -> V_STEP command arriving at 10 phases of the trot cycle; time to body vx > V_TH."""
    out, traces = {}, {}
    for name, acc in (('limited', K.ACCEL), ('unlimited', np.full(3, np.inf))):
        lat, tr = [], []
        for ph in np.linspace(0, 0.9, n_phase):
            c = K.SimCore(); f = K.CmdFilter(accel=acc)
            ts, t_sent, rows = 1.5 + ph * 0.4, None, []
            while c.t < ts + 1.5:
                if c.t >= ts - 1e-9 and (t_sent is None or c.t - t_sent >= 0.05 - 1e-9):   # 20 Hz, like the probe
                    if t_sent is None:
                        t_apply = c.t
                    f.set((V_STEP, 0, 0), c.t); t_sent = c.t
                u = f(c.t, c.ctrl_dt)
                c.tick(u)
                rows.append((c.t, c.base()[3][0], c.ctrl.w_d[0], c.ctrl.f.sum(0)[0], u[0]))
            a = np.array(rows)
            tx = I.first_crossing(a[:, 0], a[:, 1], t_apply, V_TH)
            lat.append(tx - t_apply)
            tr.append(np.c_[a[:, 0] - t_apply, a[:, 1:]])
        out[name] = dict(lat_ms=[1e3 * x for x in lat], median_ms=float(1e3 * np.median(lat)),
                         min_ms=float(1e3 * min(lat)), max_ms=float(1e3 * max(lat)))
        traces[name] = tr
    tr = traces['unlimited'][0]
    w = (tr[:, 0] >= 0) & (tr[:, 0] < 0.1)
    out['unlimited']['Fx_cmd_mean_N'] = float(tr[w, 2].mean())
    out['unlimited']['Fx_qp_mean_N'] = float(tr[w, 3].mean())
    out['model_ms'] = dict(limited=1e3 * I.ramp_cross_time(WN, K.ACCEL[0], V_TH),
                           unlimited=1e3 * I.step_cross_time(WN, V_TH / V_STEP))
    return out, traces


# ==== ROS runs ===============================================================================================================

def bridge_cmd(executable, log, npz, cpus=None, **kw):
    args = ['ros2', 'run', 'go2_mujoco_bridge', executable, '--ros-args', *I.params(log_path=str(npz), **kw)]
    return I.Proc((['taskset', '-c', cpus] if cpus else []) + args, log)


LOADS = {}                                     # run name -> 1-min load average when it started (README, Failure analysis 1)


def run_rates(name, cpus=None, dur=20.0, use_sim_time=True, pacing='thread', cli=False, schedule=(0.0,), cmd_rate=20.0,
              **bkw):
    LOADS[name] = os.getloadavg()[0]
    b = bridge_cmd('bridge', RUNS / f'{name}_bridge.log', RUNS / f'{name}_bridge.npz', cpus, pacing=pacing, **bkw)
    time.sleep(2.5)
    p = I.start('probe', RUNS / f'{name}_probe.log', use_sim_time=use_sim_time, duration=dur,
                out=str(RUNS / f'{name}_probe.npz'), schedule=list(schedule), late_join=min(5.0, dur / 2), cmd_rate=cmd_rate)
    cli_out = None
    if cli:
        time.sleep(3.0)
        cli_out = cli_session()
    p.wait(dur + 30)
    b.stop()
    if cli_out is not None:
        (MEDIA / 'cli_session.txt').write_text(cli_out)


def cli_session():
    """rqt-free inspection of the running graph: what a person types, with its output."""
    cmds = [['node', 'list', '--no-daemon'], ['node', 'info', '/mujoco_bridge', '--no-daemon'],
            ['topic', 'list', '-t', '--no-daemon'], ['topic', 'info', '-v', '/imu/data', '--no-daemon'],
            ['topic', 'info', '-v', '/cmd_vel', '--no-daemon'],
            ['param', 'get', '/mujoco_bridge', 'use_sim_time', '--no-daemon'],
            ['param', 'get', '/bridge_probe', 'use_sim_time', '--no-daemon'],
            ['topic', 'echo', '--once', '/odom_gt', '--no-daemon'],
            ['timeout', '-s', 'INT', '10', 'ros2', 'topic', 'hz', '/imu/data', '-w', '1000'],
            ['timeout', '-s', 'INT', '6', 'ros2', 'topic', 'bw', '/joint_states']]
    text = []
    for c in cmds:
        if c[0] == 'timeout':
            r = subprocess.run(c, env=I.ros_env(), capture_output=True, text=True)
            out, shown = (r.stdout + r.stderr).strip(), ' '.join(c[4:])
        else:
            rc, out = I.ros2(*c)
            shown = 'ros2 ' + ' '.join(c)
        text.append(f'$ {shown}\n{out}\n')
    return '\n'.join(text)


def run_latency(name, accel, cpus=None):
    sched = [0.0, 0.0, 0.0, 0.0]
    for k in range(N_STEPS):
        t = STEP_T0 + k * STEP_PERIOD
        sched += [t, V_STEP, 0.0, 0.0, t + STEP_PERIOD / 2, 0.0, 0.0, 0.0]
    dur = STEP_T0 + N_STEPS * STEP_PERIOD + 0.5
    run_rates(name, cpus, dur=dur, schedule=sched, accel_limit=accel)


def run_lifecycle(cpus=None):
    name = 'lifecycle'
    LOADS[name] = os.getloadavg()[0]
    b = bridge_cmd('bridge_lifecycle', RUNS / f'{name}_bridge.log', RUNS / f'{name}_bridge.npz', cpus)
    time.sleep(2.5)
    t0 = time.monotonic()
    p = I.start('probe', RUNS / f'{name}_probe.log', use_sim_time=True, duration=27.0, out=str(RUNS / f'{name}_probe.npz'),
                late_join=100.0)
    plan = [(3.0, 'configure'), (6.0, 'activate'), (13.0, 'deactivate'), (17.0, 'activate'), (23.0, 'deactivate'),
            (24.5, 'cleanup')]
    events = []
    for at, tr in plan:
        while time.monotonic() - t0 < at:
            time.sleep(0.01)
        a = time.monotonic()
        rc, out = I.ros2('lifecycle', 'set', '/mujoco_bridge', tr, '--no-daemon')
        e = time.monotonic()
        _, state = I.ros2('lifecycle', 'get', '/mujoco_bridge', '--no-daemon')
        events.append(dict(transition=tr, cli_start=a, cli_end=e, rc=rc, out=out, state_after=state))
    _, nodes = I.ros2('lifecycle', 'nodes', '--no-daemon')
    p.wait(40)
    b.stop()
    json.dump(dict(events=events, lifecycle_nodes=nodes, t0=t0), open(RUNS / f'{name}_events.json', 'w'), indent=1)


def run_drive(cpus=None):
    name = 'drive'
    LOADS[name] = os.getloadavg()[0]
    b = bridge_cmd('bridge', RUNS / f'{name}_bridge.log', RUNS / f'{name}_bridge.npz', cpus)
    time.sleep(3.0)
    pubs = []

    def pub(yaml, n, rate):
        a = time.monotonic()
        r = subprocess.run(['ros2', 'topic', 'pub', '-r', str(rate), '-t', str(n), '/cmd_vel', 'geometry_msgs/msg/Twist', yaml],
                           env=I.ros_env(), capture_output=True, text=True, timeout=60)
        pubs.append(dict(yaml=yaml, n=n, rate=rate, start=a, end=time.monotonic(), rc=r.returncode))
    for yaml, n in DRIVE:
        pub(yaml, n, 10)
    time.sleep(2.5)
    pub(*STUTTER, 1)
    time.sleep(2.0)
    b.stop()
    json.dump(pubs, open(RUNS / f'{name}_pubs.json', 'w'), indent=1)


TIMER_TEST = '''
import json, sys, time, rclpy
rclpy.init(); n = rclpy.create_node('timer_skip_test'); calls = []
def cb():
    calls.append(time.monotonic()); time.sleep(0.020 if len(calls) % 10 == 0 else 0.002)   # one slow call in ten
n.create_timer(0.004, cb)
t0 = time.monotonic()
while time.monotonic() - t0 < 4.0:
    rclpy.spin_once(n, timeout_sec=0.1)
json.dump(calls, open(sys.argv[1], 'w'))
'''


def timer_test():
    """How an rclpy timer treats missed periods: a 4 ms timer whose every tenth callback takes 20 ms, for 4 s."""
    out = RUNS / 'timer_test.json'
    subprocess.run(['/usr/bin/python3', '-c', TIMER_TEST, str(out)], env=I.ros_env(), check=True, timeout=60)


BAG_TOPICS = ['/clock', '/imu/data', '/joint_states', '/odom_gt', '/tf', '/tf_static', '/cmd_vel']
REPLAYS = [('r1', []), ('r2', ['-r', '2']), ('clk', ['-r', '2', '--clock', '100'])]   # clk: a second /clock source


def run_tf_bag(cpus):
    """One bridge session: ros2 bag record of the bridge's topics while three tf_check runs (sim time with its own
    listener node, sim time sharing the node, wall time) and a probe driving 0.4 m/s run. Then three replays of the bag,
    each watched by a probe on simulated time."""
    LOADS['tf_bag'] = os.getloadavg()[0]
    bag = RUNS / 'bag'
    subprocess.run(['rm', '-rf', str(bag)], check=True)
    (RUNS / 'bag_imu.npy').unlink(missing_ok=True)       # the IMU stamps read back from the bag belong to this bag, not to an earlier run's
    b = bridge_cmd('bridge', RUNS / 'tfbag_bridge.log', RUNS / 'tfbag_bridge.npz', cpus)
    time.sleep(2.5)
    rec = I.Proc(['ros2', 'bag', 'record', '-o', str(bag), *BAG_TOPICS], RUNS / 'bag_record.log')
    time.sleep(1.5)
    p = I.start('probe', RUNS / 'tfbag_probe.log', use_sim_time=True, duration=11.0, out=str(RUNS / 'tfbag_probe.npz'),
                schedule=[0.0, 0.0, 0.0, 0.0, 1.0, 0.4, 0.0, 0.2], late_join=100.0)
    for tag, sim_time, own in (('sim_own', True, True), ('sim_shared', True, False), ('wall_own', False, True)):
        t = I.start('tf_check', RUNS / f'tf_{tag}.log', use_sim_time=sim_time, own_listener_node=own,
                    out=str(RUNS / f'tf_{tag}.npz'), duration=3.0, warmup=1.0)
        t.wait(40)
    p.wait(40)
    rec.stop(); b.stop()
    info = I.ros2('bag', 'info', str(bag))[1]
    for tag, extra in REPLAYS:
        LOADS['replay_' + tag] = os.getloadavg()[0]
        p = I.start('probe', RUNS / f'replay_{tag}_probe.log', use_sim_time=True, duration=19.0 if tag == 'r1' else 10.5,
                    out=str(RUNS / f'replay_{tag}_probe.npz'), late_join=4.0)
        time.sleep(1.5)
        a = time.monotonic()
        r = subprocess.run(['ros2', 'bag', 'play', str(bag), *extra], env=I.ros_env(), capture_output=True, text=True,
                           timeout=60)
        p.wait(40)
        info += f'\n# replay {tag}: ros2 bag play {" ".join(extra)} -> rc {r.returncode}, {time.monotonic() - a:.2f} s'
    (RUNS / 'bag_info.txt').write_text(info)


# this revision (README Theory 10): replays of the tf_bag recording that separate the two candidate causes of the IMU
# messages lost at the start of a replay: a burst written by the player, or a subscriber that matched late or took slowly.
# The probe keeps every IMU message's DDS source timestamp (when the player wrote it). (tag, ros2 bag play args, probe
# /imu/data history depth); '--start-paused' runs are resumed with the player's resume service 2 s after start.
BURSTS = [('r1', ['-r', '1'], 5), ('r1_deep', ['-r', '1'], 2000), ('r2', ['-r', '2'], 5), ('r2_deep', ['-r', '2'], 2000),
          ('r2_d1', ['-r', '2', '-d', '1'], 5), ('r2_ra10', ['-r', '2', '--read-ahead-queue-size', '10'], 5),
          ('r2_paused', ['-r', '2', '--start-paused'], 5)]


def run_bag_burst():
    bag = RUNS / 'bag'
    for tag, extra, depth in BURSTS:
        LOADS['burst_' + tag] = os.getloadavg()[0]
        rate = float(extra[1])
        p = I.start('probe', RUNS / f'burst_{tag}_probe.log', use_sim_time=True, duration=8.0 + 13.2 / rate,
                    out=str(RUNS / f'burst_{tag}_probe.npz'), late_join=100.0, imu_depth=depth)
        time.sleep(1.5)
        pl = I.Proc(['ros2', 'bag', 'play', str(bag), *extra], RUNS / f'burst_{tag}_play.log')
        if '--start-paused' in extra:
            time.sleep(2.0)
            I.ros2('service', 'call', '/rosbag2_player/resume', 'rosbag2_interfaces/srv/Resume')
        pl.wait(60)
        p.wait(40)


def run_action(cpus):
    """DriveOnHeading 1.5 m at 0.4 m/s, cancel requested 1 s after acceptance; executor single, then multi."""
    for ex in ('single', 'multi'):
        LOADS['action_' + ex] = os.getloadavg()[0]
        b = bridge_cmd('bridge', RUNS / f'action_{ex}_bridge.log', RUNS / f'action_{ex}_bridge.npz', cpus, executor=ex)
        time.sleep(2.5)
        a = I.start('action_check', RUNS / f'action_{ex}.log', out=str(RUNS / f'action_{ex}.npz'), distance=1.5, speed=0.4,
                    cancel_after=1.0, duration=12.0)
        a.wait(40)
        time.sleep(0.5)
        b.stop()


def run_launch():
    """ros2 launch with config/bridge.yaml, lifecycle:=false then true: the node list and two parameters as the launch
    file set them."""
    out = []
    for lc in ('false', 'true'):
        pr = I.Proc(['ros2', 'launch', 'go2_mujoco_bridge', 'bridge.launch.py', f'lifecycle:={lc}', 'rtf:=1.0'],
                    RUNS / f'launch_{lc}.log')
        time.sleep(4.0)
        for c in (['node', 'list', '--no-daemon'], ['param', 'get', '/mujoco_bridge', 'use_sim_time', '--no-daemon'],
                  ['param', 'get', '/mujoco_bridge', 'rate_imu', '--no-daemon'], ['lifecycle', 'get', '/mujoco_bridge', '--no-daemon']):
            if c[0] == 'lifecycle' and lc == 'false':
                continue
            rc, o = I.ros2(*c)
            out.append(f'# lifecycle:={lc}\n$ ros2 {" ".join(c)}\n{o}\n')
        pr.stop()
    (RUNS / 'launch.txt').write_text('\n'.join(out))


def rt_probe():
    """Can this user give a thread SCHED_FIFO? (chrt needs RLIMIT_RTPRIO > 0 or CAP_SYS_NICE.)"""
    r = subprocess.run(['chrt', '-f', '10', 'true'], capture_output=True, text=True)
    rd = lambda f: open(f).read().strip()   # noqa: E731
    return dict(chrt_fifo_rc=r.returncode, chrt_fifo_err=r.stderr.strip(), rlimit_rtprio=list(resource.getrlimit(resource.RLIMIT_RTPRIO)),
                sched_rt_runtime_us=int(rd('/proc/sys/kernel/sched_rt_runtime_us')),
                sched_rt_period_us=int(rd('/proc/sys/kernel/sched_rt_period_us')),
                kernel=platform.version(), isolcpus='isolcpus=' in rd('/proc/cmdline'))


def ros_runs():
    global P_CORES
    RUNS.mkdir(parents=True, exist_ok=True)
    load0 = list(os.getloadavg())
    ok, secs, tail = I.build()
    cpus, busy = quiet_pcores()
    P_CORES = cpus_str(cpus)
    json.dump(dict(ok=ok, secs=secs, tail=tail, load_average_start=load0, p_cores=P_CORES, p_cores_busy=busy),
              open(RUNS / 'build.json', 'w'))
    if not ok:
        raise SystemExit('colcon build failed: ' + '\n'.join(tail))
    if not I.graph_empty():
        raise SystemExit(f'ROS_DOMAIN_ID {I.DOMAIN} is in use by another graph; refusing to measure on it')
    LOADS.clear()
    run_launch()
    run_rates('inspect', P_CORES, dur=20.0, cli=True)           # pinned, with the CLI session running alongside
    run_rates('unpinned', None, dur=15.0)
    run_rates('pcore', P_CORES, dur=20.0)
    run_rates('ecore', E_CORES, dur=20.0, use_sim_time=False)  # probe on wall time: shows what stamps look like then
    run_rates('timer', P_CORES, dur=15.0, pacing='timer')
    # /cmd_vel (zero twist) at 47 Hz, GIL switch interval default or 50 us. 47 Hz, not 50: a 20 ms period is exactly five
    # ticks, so every message would land at the same point of a tick (phase lock, README Theory 8)
    for name, us in (('gil_default', 0.0), ('gil_50us', 50.0)):
        run_rates(name, P_CORES, dur=15.0, schedule=(0.0, 0.0, 0.0, 0.0), cmd_rate=47.0, gil_switch_us=us)
    run_latency('lat_limited', [1.0, 1.0, 2.0], P_CORES)
    run_latency('lat_unlimited', [0.0, 0.0, 0.0], P_CORES)
    run_lifecycle(P_CORES)
    run_drive(P_CORES)
    run_tf_bag(P_CORES)
    run_bag_burst()
    run_action(P_CORES)
    timer_test()
    I.ros2('daemon', 'stop')                                    # in case a CLI verb started one on domain 61
    b = json.load(open(RUNS / 'build.json'))
    b['load_average_end'] = list(os.getloadavg())
    b['loads'] = dict(LOADS)
    json.dump(b, open(RUNS / 'build.json', 'w'))


# ==== analysis ===============================================================================================================

NOMINAL = dict(clock=250.0, imu=250.0, joint=125.0, odom=125.0, tf=125.0)


def load(name):
    return np.load(RUNS / f'{name}_probe.npz'), np.load(RUNS / f'{name}_bridge.npz')


def rtf_of(tick, t_from=1.0):
    tk = tick[tick[:, 1] > t_from]
    return float((tk[-1, 1] - tk[0, 1]) / (tk[-1, 0] - tk[0, 0]))


def rates_analysis(name):
    P, B = load(name)
    tk = B['tick']
    t_first = P['clock'][0, 0] if len(P['clock']) else P['t0']
    out = dict(topics={k: I.rate_stats(P[k][:, 0], NOMINAL[k]) for k in NOMINAL})
    out['rtf'] = rtf_of(tk)
    w = tk[:, 0] >= t_first
    out['tick_ms'] = {q: float(np.percentile(tk[w, 3] * 1e3, q)) for q in (50, 99, 100)}
    out['publish_ms'] = {q: float(np.percentile(tk[w, 4] * 1e3, q)) for q in (50, 99, 100)}
    out['lag_ms'] = {q: float(np.percentile(tk[w, 2] * 1e3, q)) for q in (50, 99, 100)}
    # added in the third run (README, Theory 1): means, not medians, set the long-run RTF when every tick overruns
    out['tick_mean_ms'], out['publish_mean_ms'] = float(tk[w, 3].mean() * 1e3), float(tk[w, 4].mean() * 1e3)
    out['wall_per_tick_mean_ms'] = float(np.diff(tk[w, 0]).mean() * 1e3)
    out['loop_overhead_mean_ms'] = out['wall_per_tick_mean_ms'] - out['tick_mean_ms'] - out['publish_mean_ms']
    out['frac_ticks_late_over_T'] = float(np.mean(tk[w, 2] > K.CTRL_DT))
    out['overruns'], out['reanchors'] = int(B['overruns'][0]), int(B['overruns'][1])
    out['ticks'] = int(len(tk))
    out['qos'] = {k: int(P[k]) for k in ('imu_reliable', 'imu_incompatible', 'static_volatile', 'static_transient')}
    out['imu_age_simtime_ms'] = float(np.median((P['imu'][:, 2] - P['imu'][:, 1]) * 1e3))
    op = B['odom_pub']
    ia, ib = I.stamp_join(op[:, 0], P['odom'][:, 1])
    lat = (P['odom'][ib, 0] - op[ia, 1]) * 1e3
    out['odom_transport_ms'] = {q: float(np.percentile(lat, q)) for q in (50, 95, 100)}
    out['odom_matched'] = [int(len(ia)), int(len(op))]
    return out


def cmd_split(P, B):
    """/cmd_vel delay (probe publish -> bridge callback) of every message, split by whether the probe published while the
    sim thread was inside a tick (controller + physics + publishing). Also: is the message used by the earliest tick that
    could use it (the first tick starting after the publish), or later?"""
    tk, rx, cp = B['tick'], B['rx'], P['cmd_pub']
    n = min(len(rx), len(cp))
    d = (rx[:n, 0] - cp[:n, 0]) * 1e3
    ts, te = tk[:, 0] - tk[:, 3] - tk[:, 4], tk[:, 0]
    j = np.searchsorted(ts, cp[:n, 0], side='right') - 1
    inside = (j >= 0) & (cp[:n, 0] < te[np.maximum(j, 0)])
    used, ideal = np.searchsorted(ts, rx[:n, 0]), np.searchsorted(ts, cp[:n, 0])
    q = lambda x: {p_: float(np.percentile(x, p_)) for p_ in (50, 95)} if len(x) else {}   # noqa: E731
    return dict(n=int(n), frac_in_tick=float(inside.mean()), in_tick_ms=q(d[inside]), out_tick_ms=q(d[~inside]),
                all_ms=q(d), frac_used_by_earliest_tick=float(np.mean(used == ideal)),
                frac_one_tick_later=float(np.mean(used == ideal + 1)), frac_more_later=float(np.mean(used > ideal + 1)))


def latency_analysis(name):
    P, B = load(name)
    tk, rx, cp, od = B['tick'], B['rx'], P['cmd_pub'], P['odom']
    n = min(len(rx), len(cp))
    tr_in = (rx[:n, 0] - cp[:n, 0]) * 1e3
    out = dict(cmd_published=int(len(cp)), cmd_received=int(len(rx)),
               cmd_transport_ms={q: float(np.percentile(tr_in, q)) for q in (50, 95, 100)})
    t_start = tk[:, 0] - tk[:, 4] - tk[:, 3]                  # wall time at the start of each tick
    op = B['odom_pub']
    rows = []
    k_on = np.flatnonzero((cp[1:, 1] > 0) & (cp[:-1, 1] == 0)) + 1
    for k in k_on:
        t_pub = cp[k, 0]
        t_rx = rx[k, 0]                                       # same index: loopback delivered every message in order
        j = np.flatnonzero(t_start >= t_rx)[0]                # first tick that read the filter after the message arrived
        t_apply_wall, t_apply_sim = t_start[j], tk[j, 1] - K.CTRL_DT
        jm = np.flatnonzero((tk[:, 1] > t_apply_sim) & (tk[:, 5 + 3] > V_TH))[0]   # v_body x is column 8
        t_motion_sim, t_motion_wall = tk[jm, 1], tk[jm, 0] - tk[jm, 4]   # end of that tick's physics, before it publishes
        ko = np.flatnonzero(op[:, 0] >= t_motion_sim - 1e-9)[0]
        t_odom_pub = op[ko, 1]
        io = np.flatnonzero(np.abs(od[:, 1] - op[ko, 0]) < 1e-6)
        t_obs = od[io[0], 0] if len(io) else math.nan
        win = slice(j, jm + 1)
        rows.append(dict(transport_in=t_rx - t_pub, wait_tick=t_apply_wall - t_rx, rise=t_motion_wall - t_apply_wall,
                         publish_wait=t_odom_pub - t_motion_wall, transport_out=t_obs - t_odom_pub, e2e=t_obs - t_pub,
                         rise_sim=t_motion_sim - t_apply_sim,
                         stretch=(t_motion_wall - t_apply_wall) - (t_motion_sim - t_apply_sim),   # wall minus sim in the rise
                         lag_max=float(tk[win, 2].max())))
    out['steps'] = [{k: 1e3 * v for k, v in r.items()} for r in rows]
    for key in rows[0]:
        out[key + '_median_ms'] = float(1e3 * np.median([r[key] for r in rows]))
    out['wait_tick_max_ms'] = float(1e3 * max(r['wait_tick'] for r in rows))
    # added after the second full run (Failure analysis 2): what ROS and pacing add to each step's own physical rise
    out['overhead_vs_own_rise_ms'] = [1e3 * (r['e2e'] - r['rise_sim']) for r in rows]
    out['overhead_vs_own_rise_median_ms'] = float(np.median(out['overhead_vs_own_rise_ms']))
    out['rise_share_of_e2e'] = [float(r['rise'] / r['e2e']) for r in rows]    # this revision: the latency caption's range
    out['rtf'] = rtf_of(tk)
    out['cmd_split'] = cmd_split(P, B)
    return out


def gil_analysis():
    out = {}
    for name in ('gil_default', 'gil_50us'):
        P, B = load(name)
        tk = B['tick']
        out[name] = dict(cmd_split(P, B), tick_mean_ms=float(tk[:, 3].mean() * 1e3), rtf=rtf_of(tk))
    a, b = out['gil_default'], out['gil_50us']
    out['in_tick_delay_ratio_raw'] = b['in_tick_ms'][50] / a['in_tick_ms'][50]     # the check's earlier definition
    # GIL wait = in-tick delay minus the delay of a message that meets a free GIL (between ticks): the floor F (transport,
    # executor wake-up) does not depend on the switch interval, and (F + W50) / (F + W5000) tends to 1 when F is not small
    # next to the wait, i.e. when the tick is short (README Theory 8)
    out['in_tick_delay_ratio'] = ((b['in_tick_ms'][50] - b['out_tick_ms'][50])
                                  / (a['in_tick_ms'][50] - a['out_tick_ms'][50]))
    out['tick_mean_ratio'] = b['tick_mean_ms'] / a['tick_mean_ms']
    return out


def tf_analysis():
    out = {}
    for tag in ('sim_own', 'sim_shared', 'wall_own'):
        T = np.load(RUNS / f'tf_{tag}.npz')
        r = T['rows']
        cases = [str(c) for c in T['cases']]
        out[tag] = dict(n_attempts=int(np.sum(r[:, 1] == 0)),
                        ok_frac={c: float(r[r[:, 1] == i, 2].mean()) for i, c in enumerate(cases)},
                        call_ms_median={c: float(np.median(r[r[:, 1] == i, 5]) * 1e3) for i, c in enumerate(cases)},
                        errors=dict(zip([str(x) for x in T['err_cases']], [str(x) for x in T['err_text']])))
        now_ok = r[(r[:, 1] == 0) & (r[:, 2] == 1)]
        out[tag]['latest_stamp_behind_now_ms_median'] = float(np.median(now_ok[:, 3] - now_ok[:, 4]) * 1e3) \
            if len(now_ok) and tag != 'wall_own' else None
    return out


BAG_READ = '''
import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/imu/data']))
rows = []
while r.has_next():
    _, data, t_rec = r.read_next()
    st = deserialize_message(data, Imu).header.stamp
    rows.append((st.sec + st.nanosec * 1e-9, t_rec * 1e-9))     # header stamp (sim s), receive time stored in the bag (s)
np.save(sys.argv[2], np.array(rows))
'''


def bag_analysis():
    """ros2 bag info counts; for each replay: are the replayed stamps ones the bridge published, the IMU age on the
    replayed clock, simulated seconds per wall second, backward jumps of the probe's now(), the late /tf_static subs."""
    info = (RUNS / 'bag_info.txt').read_text()
    counts = {}
    for ln in info.splitlines():
        if 'Topic:' in ln and 'Count:' in ln:
            f = [x.strip() for x in ln.split('Topic:')[1].split('|')]
            counts[f[0]] = int(f[2].split(':')[1])
    B = np.load(RUNS / 'tfbag_bridge.npz')
    tk = B['tick']
    published = np.round((tk[:, 1] - 0.002) * 1e6).astype(np.int64)      # IMU stamps the bridge published
    if not (RUNS / 'bag_imu.npy').exists():                               # read the bag with rosbag2_py (system Python)
        subprocess.run(['/usr/bin/python3', '-c', BAG_READ, str(RUNS / 'bag'), str(RUNS / 'bag_imu.npy')], env=I.ros_env(),
                       check=True, timeout=120)
    bi = np.load(RUNS / 'bag_imu.npy')
    in_bag = np.round(bi[:, 0] * 1e6).astype(np.int64)
    span = (published >= in_bag.min()) & (published <= in_bag.max())
    out = dict(counts=counts, bag_size=[ln.split(':', 1)[1].strip() for ln in info.splitlines() if 'Bag size' in ln][:1],
               duration=[ln.split(':', 1)[1].strip() for ln in info.splitlines() if ln.startswith('Duration')][:1])
    for tag, _ in REPLAYS:
        P = np.load(RUNS / f'replay_{tag}_probe.npz')
        imu, ck = P['imu'], P['clock']
        got = np.round(imu[:, 1] * 1e6).astype(np.int64)
        now = imu[:, 2]
        good = ck[ck[:, 1] < 1e6]                                         # the bag's own /clock values (sim seconds)
        r = dict(imu_received=int(len(imu)), stamps_in_published_frac=float(np.isin(got, published).mean()),
                 imu_age_ms_median=float(np.median((now - imu[:, 1]) * 1e3)),
                 now_backward_jumps=int(np.sum(np.diff(now) < 0)), now_max_s=float(now.max()),
                 sim_per_wall=float((good[-1, 1] - good[0, 1]) / (good[-1, 0] - good[0, 0])),
                 clock_msgs=int(len(ck)), clock_msgs_above_1e6_s=int(np.sum(ck[:, 1] >= 1e6)),
                 tf_static_late_transient=int(P['static_transient']), tf_static_late_volatile=int(P['static_volatile']))
        r['bag_imu_replayed_frac'] = float(np.isin(in_bag, got).mean())  # of the bag's IMU messages, how many arrived
        out[tag] = r
    sel = (tk[:, 1] - 0.002 >= bi[0, 0] - 1e-9) & (tk[:, 1] - 0.002 <= bi[-1, 0] + 1e-9)
    out['record_session_rtf'] = float((tk[sel, 1][-1] - tk[sel, 1][0]) / (tk[sel, 0][-1] - tk[sel, 0][0]))
    out['published_imu_in_bag_span'] = int(span.sum())
    out['bag_imu_msgs'], out['bag_imu_unique_stamps'] = int(len(in_bag)), int(len(np.unique(in_bag)))
    out['record_imu_loss_frac'] = 1.0 - np.isin(published[span], in_bag).mean()
    out['bag_imu_stamps_sorted'] = bool(np.all(np.diff(bi[:, 0]) > 0))
    d = np.diff(bi[:, 1]) * 1e3                                           # receive-time gaps stored in the bag
    out['bag_imu_receive_gap_ms'] = {q: float(np.percentile(d, q)) for q in (50, 99, 100)}
    out['r2_rate_rel_err'] = abs(out['r2']['sim_per_wall'] / (2 * out['r1']['sim_per_wall']) - 1)
    return out


def bag_burst_analysis():
    """For each BURSTS replay: which of the bag's IMU messages the probe lost, and when the player wrote the ones it got.
    Lateness of a write = its DDS source timestamp minus its due time on the steady schedule (message i due
    (tau_i - tau_0) / r after message 0, anchored on the median offset of the second half of the replay). Messages written
    more than one replayed period late form the start-up burst. Field scope: burst_written_received and
    burst_write_gap_ms_median count every received message written more than one period late anywhere in the replay
    (start-up burst and any later late writes); the startup_* fields count only those before first_steady_index."""
    bi = np.load(RUNS / 'bag_imu.npy')
    st = np.round(bi[:, 0] * 1e6).astype(np.int64)
    out = {}
    for tag, extra, depth in BURSTS:
        f = RUNS / f'burst_{tag}_probe.npz'
        if not f.exists():
            continue
        P = np.load(f)
        im, src = P['imu'], P['imu_info'][:, 0] * 1e-9
        rate = float(extra[1])
        Tr = K.CTRL_DT / rate                                 # replayed IMU period (recorded at 250 Hz)
        idx = np.searchsorted(st, np.round(im[:, 1] * 1e6).astype(np.int64))
        due = (bi[idx, 1] - bi[0, 1]) / rate
        late = src - due
        late -= np.median(late[len(late) // 2:])
        burst = late > Tr
        i_steady = int(idx[np.flatnonzero(~burst)[0]])        # first message written on schedule
        start = burst & (idx < i_steady)                      # late writes of the start-up burst only
        miss = np.setdiff1d(np.arange(len(st)), idx)
        out[tag] = dict(rate=rate, imu_depth=depth, args=' '.join(extra), received=int(len(im)), bag_msgs=int(len(st)),
                        first_received_index=int(idx[0]), first_steady_index=i_steady,
                        first_write_after_due_ms=float(1e3 * (late[0] + due[0])),
                        burst_written_received=int(burst.sum()),
                        burst_write_gap_ms_median=float(np.median(np.diff(src[burst])) * 1e3) if burst.sum() > 1 else None,
                        startup_burst_written_received=int(start.sum()),
                        startup_burst_write_gap_ms_median=float(np.median(np.diff(src[start])) * 1e3) if start.sum() > 1 else None,
                        lost_before_steady=int(np.sum(miss < i_steady)), lost_after_steady=int(np.sum(miss > i_steady)),
                        arrival_gap_ms_burst_median=float(np.median(np.diff(im[burst, 0])) * 1e3) if burst.sum() > 1 else None,
                        trace=np.c_[idx[:200], 1e3 * late[:200]].round(3).tolist())
    return out


def action_analysis():
    out = {}
    for ex in ('single', 'multi'):
        A = np.load(RUNS / f'action_{ex}.npz')
        ev = A['ev']
        t = {int(c): ev[ev[:, 1] == c] for c in range(7)}
        B = np.load(RUNS / f'action_{ex}_bridge.npz')
        act, tk = B['action'], B['tick']
        t_cancel = t[3][0, 0]
        done = act[act[:, 4] == 1]
        fb = t[2]
        out[ex] = dict(status=int(A['status']), cancel_response_ms=float((t[4][0, 0] - t_cancel) * 1e3),
                       goals_canceling=int(t[4][0, 2]), result_after_cancel_ms=float((t[5][0, 0] - t_cancel) * 1e3),
                       elapsed_sim_s=float(t[6][0, 2]), distance_at_end_m=float(done[0, 2]) if len(done) else math.nan,
                       feedback_msgs=int(len(fb)),
                       feedback_rate_hz=float((len(fb) - 1) / (fb[-1, 0] - fb[0, 0])) if len(fb) > 2 else 0.0,
                       accept_ms=float((t[1][0, 0] - t[0][0, 0]) * 1e3))
        # the robot after the cancel request: last tick whose filtered command is nonzero, as wall time after the request
        nz = tk[(tk[:, 0] > t_cancel) & (np.abs(tk[:, 5]) > 1e-9)]
        out[ex]['cmd_zero_after_cancel_s'] = float(nz[-1, 0] - t_cancel) if len(nz) else 0.0
    return out


def lifecycle_analysis():
    P, B = load('lifecycle')
    ev = json.load(open(RUNS / 'lifecycle_events.json'))
    tk = B['tick']
    trn = np.load(RUNS / 'lifecycle_bridge_transitions.npz')
    # active windows from the CLI: activate returns -> deactivate called (the transition happens inside the CLI call)
    seq = ev['events']
    act = [(seq[1]['cli_start'], seq[2]['cli_end']), (seq[3]['cli_start'], seq[4]['cli_end'])]
    inactive = [(seq[2]['cli_end'], seq[3]['cli_start'])]
    unconf = [(P['t0'], seq[0]['cli_start'])]
    not_active = inactive + unconf + [(seq[4]['cli_end'], P['t0'] + 27.0)]
    out = dict(states=[(x['transition'], x['state_after'].splitlines()[-1] if x['state_after'] else '') for x in seq],
               cli_ms=[(x['transition'], 1e3 * (x['cli_end'] - x['cli_start'])) for x in seq],
               node_ms=[(str(nm), float(1e3 * dt)) for nm, dt in zip(trn['names'], trn['dt'])])
    cnt = 0
    for k in ('clock', 'imu', 'joint', 'odom', 'tf'):
        for a, b in not_active:
            cnt += int(np.sum((P[k][:, 0] > a) & (P[k][:, 0] < b)))
    out['msgs_while_not_active'] = cnt
    # sim time across the pause: last clock before deactivate, first after re-activate
    ck = P['clock']
    before = ck[ck[:, 0] < inactive[0][0]][-1, 1]
    after = ck[ck[:, 0] > inactive[0][1]][0, 1]
    out['sim_before_pause'], out['sim_after_resume'] = float(before), float(after)
    out['sim_advance_while_inactive'] = float(after - before - 0.004)
    # /clock receive rate in 1 s windows (step 0.2 s) starting within the first second after each activation. A catch-up
    # burst lasts as long as the pause (4 s), so a 1 s window sees it at 2x (500 Hz); 0.2 s windows resolve single ticks
    # (one 4 ms lag moves them by 25 Hz) and measured the receive jitter instead (README, Failure analysis 3)
    rmax = 0.0
    for a, _ in act:
        t1 = ck[ck[:, 0] > a][0, 0]
        for w0 in np.arange(t1, t1 + 1.0, 0.2):
            rmax = max(rmax, np.sum((ck[:, 0] >= w0) & (ck[:, 0] < w0 + RATE_WIN)) / RATE_WIN)
    out['clock_rate_after_activate_max_hz'] = float(rmax)
    out['configure_ms'] = float(1e3 * trn['dt'][list(trn['names']).index('configure')])
    rtf, adv = [], []
    for a, b in act:
        w = (tk[:, 0] > a) & (tk[:, 0] < b)
        rtf.append(float((tk[w, 1][-1] - tk[w, 1][0]) / (tk[w, 0][-1] - tk[w, 0][0])))
        t1 = tk[w, 0][0]
        w1 = (tk[:, 0] >= t1) & (tk[:, 0] < t1 + 1.0)
        adv.append(float(tk[w1, 1][-1] - tk[w1, 1][0] + K.CTRL_DT))
    out['rtf_active_windows'] = rtf
    out['sim_advance_first_wall_second_after_activate_s'] = adv     # added after the run (Failure analysis)
    out['ticks'] = int(len(tk))
    out['windows'] = dict(active=act, inactive=inactive, unconfigured=unconf, t0=float(P['t0']))
    return out


def drive_analysis():
    B = np.load(RUNS / 'drive_bridge.npz')
    pubs = json.load(open(RUNS / 'drive_pubs.json'))
    tk, rx = B['tick'], B['rx']
    out = dict(pubs=[dict(yaml=p['yaml'], rc=p['rc'], secs=p['end'] - p['start']) for p in pubs])
    # gaps between consecutive ros2 topic pub processes, seen at the bridge: last rx of one value to first rx of the next
    segs = []
    for p in pubs:
        w = (rx[:, 0] >= p['start']) & (rx[:, 0] <= p['end'] + 0.5)
        segs.append((rx[w, 0].min(), rx[w, 0].max(), rx[w, 1].min(), rx[w, 1].max(), int(w.sum())))
    out['segments'] = [dict(first_rx_wall=s[0], last_rx_wall=s[1], first_rx_sim=s[2], last_rx_sim=s[3], n=s[4]) for s in segs]
    out['startup_s'] = [float(s[0] - p['start']) for s, p in zip(segs, pubs)]
    out['gaps_s'] = [float(segs[i + 1][0] - segs[i][1]) for i in range(len(segs) - 1)]
    # watchdog after the last DRIVE publisher: time from its last message (sim) to u = 0
    last = segs[len(DRIVE) - 1][3]
    u = tk[:, 5:8]
    k0 = np.flatnonzero((tk[:, 1] > last) & (np.abs(u).max(1) < 1e-9))[0]
    yaw_rate = -1.0
    pred = K.TIMEOUT + abs(yaw_rate) / K.ACCEL[2]
    out['watchdog_stop_s'], out['watchdog_stop_pred_s'] = float(tk[k0, 1] - last), pred
    out['watchdog_stop_err_s'] = float(abs(tk[k0, 1] - last - pred))
    k1 = np.flatnonzero((tk[:, 1] > last) & (np.abs(tk[:, 13]) < 0.1) & (np.hypot(tk[:, 8], tk[:, 9]) < 0.05))
    out['body_still_after_last_s'] = float(tk[k1[0], 1] - last) if len(k1) else math.nan
    # stutter: one message per second, 0.5 s watchdog; mean commanded and measured speed over the 6 s
    s = segs[-1]
    w = (tk[:, 1] >= s[2]) & (tk[:, 1] < s[3] + 1.0)
    v_cmd = 0.4
    pred_mean = stutter_mean(v_cmd, K.ACCEL[0], K.TIMEOUT, 1.0)
    out['stutter_mean_u'], out['stutter_mean_vx'] = float(tk[w, 5].mean()), float(tk[w, 8].mean())
    out['stutter_pred_mean'] = pred_mean
    out['stutter_mean_speed_rel_err'] = float(abs(tk[w, 8].mean() - pred_mean) / pred_mean)
    out['rtf'] = rtf_of(tk)
    # added after the run (Failure analysis): does a new participant (each ros2 topic pub process) cost the bridge time?
    tw, near = tk[:, 0], np.zeros(len(tk), bool)
    for p in pubs:
        near |= (tw >= p['start']) & (tw < p['start'] + 1.5)
    far = ~near & (tw > tw[0] + 3.0)
    out['discovery'] = dict(lag_p99_ms_near_join=float(np.percentile(tk[near, 2] * 1e3, 99)),
                            lag_p99_ms_elsewhere=float(np.percentile(tk[far, 2] * 1e3, 99)),
                            tick_p99_ms_near_join=float(np.percentile(tk[near, 3] * 1e3, 99)),
                            tick_p99_ms_elsewhere=float(np.percentile(tk[far, 3] * 1e3, 99)),
                            n_near=int(near.sum()), n_elsewhere=int(far.sum()))
    return out


def hz_lines(text):
    """(average rate Hz, window samples) of each report in `ros2 topic hz` output."""
    out, rate = [], None
    for ln in text.splitlines():
        ln = ln.strip()
        if ln.startswith('average rate:'):
            rate = float(ln.split(':')[1])
        elif rate is not None and 'window:' in ln:
            out.append((rate, int(ln.split('window:')[1]))); rate = None
    return out


def stutter_mean(v, a, timeout, period):
    """Mean of the rate-limited command when each message holds the target for `timeout` s of every `period` s
    (README, Failure analysis): ramp up for min(timeout, v / a), hold, ramp down."""
    t_up = min(timeout, v / a)
    peak = a * t_up
    area = 0.5 * peak * t_up + peak * (timeout - t_up) + 0.5 * peak * (peak / a)
    return area / period


# ==== figures and video ======================================================================================================

def fig_diagram():
    fig, ax = fs.diagram(7.8, 4.4, (0, 10), (0, 5.6))
    fs.box(ax, (0.2, 2.3), 3.6, 3.0, None, fill='#eef3f8')
    ax.text(0.35, 5.05, 'mujoco_bridge (one process)', fontsize=9, color=C['ink'], weight='semibold')
    fs.box(ax, (0.5, 3.55), 3.0, 1.05, 'sim thread, 250 Hz\nCmdFilter -> Locomotion (m09)\n-> 2 x mj_step', fontsize=7.5)
    fs.box(ax, (0.5, 2.55), 3.0, 0.75, 'executor thread\n/cmd_vel callback, lifecycle services', fontsize=7.5)
    ax.text(0.5, 3.4, 'Pacer: t0 + k dt / rtf  (CLOCK_MONOTONIC)', fontsize=7, color=C['muted'])
    topics = [('/clock', 'reliable, depth 1', 250), ('/imu/data', 'sensor data (best effort, 5)', 250),
              ('/joint_states', 'sensor data', 125), ('/odom_gt', 'sensor data, twist in base_link', 125),
              ('/tf  odom->base_link', 'reliable, depth 100', 125), ('/tf_static base_link->imu_link', 'reliable, transient local', 0)]
    for i, (t, q, hz) in enumerate(topics):
        y = 5.0 - 0.5 * i
        fs.arrow(ax, (3.8, 4.1), (5.2, y), color=C['est'], lw=0.8)
        ax.text(5.3, y, f'{t}', fontsize=8, va='center', color=C['ink'])
        ax.text(7.75, y, f'{q}' + (f', {hz:.0f} Hz' if hz else ', once'), fontsize=6.8, va='center', color=C['muted'])
    fs.box(ax, (4.6, 0.15), 5.2, 1.15, 'other nodes, use_sim_time:=true: their clock is the last /clock\n'
           'ros2 topic pub, teleop, Nav2, estimators, RViz', fontsize=7.5)
    fs.arrow(ax, (6.4, 2.3), (6.4, 1.3), color=C['gt'], lw=0.9)
    ax.text(6.5, 1.8, 'subscribe', fontsize=7, color=C['muted'], va='center')
    fs.arrow(ax, (4.6, 1.0), (3.5, 2.6), color=C['plan'], lw=1.1)
    ax.text(3.0, 1.62, '/cmd_vel (Twist)\nsubscribed best effort, depth 1', fontsize=7.5, color=C['ink'], ha='right')
    ax.text(0.2, 0.55, 'stamps: every message carries d.time;\nthe IMU carries d.time - 2 ms (sensor\nvalues of the previous step)',
            fontsize=6.8, color=C['muted'])
    fs.save(fig, FIG / 'bridge_diagram')


def fig_rates(res):
    fig, axs = plt.subplots(1, 2, figsize=(9.2, 3.4))
    ax = axs[0]
    for name, col, lab in (('pcore', C['est'], 'pinned to P-cores'), ('unpinned', C['gt'], 'unpinned'),
                           ('ecore', C['bad'], 'pinned to E-cores'), ('timer', C['est2'], 'rclpy timer, P-cores')):
        _, B = load(name)
        lag = np.sort(B['tick'][:, 2] * 1e3)
        surv = 1.0 - np.arange(len(lag)) / len(lag)
        rr = res['rates'][name]
        ax.step(np.maximum(lag, 0.01), surv, where='post', color=col, lw=1.1,
                label=f"{lab}: RTF {rr['rtf']:.3f}, lag p99 {rr['lag_ms'][99]:.0f} ms")
    ax.axvline(4.0, color=C['muted'], lw=0.6, ls='--'); ax.text(4.4, 5e-3, 'one tick', fontsize=7, color=C['muted'])
    ax.set_xscale('log'); ax.set_yscale('log'); ax.set_xlim(0.05, 5000); ax.set_ylim(1e-4, 1.2)
    ax.set_xlabel('lag behind the 250 Hz schedule (ms)'); ax.set_ylabel('fraction of ticks later than x')
    ax.set_title('How late the ticks run'); ax.legend(fontsize=6.8, loc='lower left')
    ax = axs[1]
    for name, col, lab in (('pcore', C['est'], 'P-cores'), ('ecore', C['bad'], 'E-cores')):
        P, B = load(name)
        t_first = P['clock'][0, 0] if len(P['clock']) else P['t0']   # the window of rates_analysis (tick_mean_ms)
        tk = B['tick'][B['tick'][:, 0] >= t_first]
        tot = (tk[:, 3] + tk[:, 4]) * 1e3
        ax.hist(tot, bins=np.linspace(0, 8, 81), color=col, alpha=0.6,
                label=f'{lab}: median {np.median(tot):.2f}, mean {tot.mean():.2f} ms')
    ax.axvline(4.0, color=C['ink'], lw=0.8); ax.text(4.1, ax.get_ylim()[1] * 0.88, 'budget 4 ms', fontsize=7.5)
    ax.set_xlabel('controller tick + publishing (ms)'); ax.set_ylabel('ticks')
    ax.set_title('Compute per tick (ticks after the probe started)', fontsize=9)
    ax.legend(fontsize=7, loc='upper left')
    fs.save(fig, FIG / 'rates_pacing')


def fig_latency(res, traces):
    fig, axs = plt.subplots(1, 2, figsize=(9.6, 3.6), gridspec_kw=dict(width_ratios=[1.1, 1]))
    ax = axs[0]
    off = res['offline']
    for name, col, dy in (('limited', C['est'], 0), ('unlimited', C['est2'], 1)):
        for tr in traces[name]:
            ax.plot(tr[:, 0] * 1e3, tr[:, 1], color=C['gt'], lw=0.5, alpha=0.6)
        tt = np.linspace(0, 0.6, 300)
        # unclipped: the step model overshoots to (1 + e^-2) V at t = 2 / wn; the ramp model has no cap at V either, it
        # describes the command's ramp phase only (until V / a = 0.5 s)
        if name == 'limited':
            tt = tt[tt <= V_STEP / K.ACCEL[0]]                  # the ramp model holds while the command ramps
        model = I.ramp_response(tt, WN, K.ACCEL[0]) if name == 'limited' else V_STEP * I.step_response(tt, WN)
        ax.plot(tt * 1e3, model, color=C['plan'], lw=1.2, ls='--' if name == 'limited' else '-')
    ax.plot([2e3 / WN], [V_STEP * (1 + math.exp(-2))], 'o', color=C['plan'], ms=3.5)
    ax.text(2e3 / WN + 12, V_STEP * (1 + math.exp(-2)) + 0.005, 'model peak 0.568 m/s at 333 ms', fontsize=7, color=C['plan'])
    ax.axhline(V_TH, color=C['muted'], lw=0.6, ls=':'); ax.text(560, V_TH + 0.01, 'threshold 0.1 m/s', fontsize=7, ha='right')
    ax.set_xlim(0, 600); ax.set_ylim(-0.1, 0.62)
    ax.set_xlabel('time after the command reaches the controller (ms)'); ax.set_ylabel('body $v_x$ (m/s)')
    ax.set_title('Offline (no ROS): step 0 -> 0.5 m/s at 10 gait phases')
    ax.text(30, 0.53, 'no rate limit: model solid', fontsize=7, color=C['plan'])
    ax.text(250, 0.2, '1 m/s$^2$ ramp: model dashed', fontsize=7, color=C['plan'])
    ax = axs[1]
    parts = [('transport_in', '/cmd_vel transport', C['est']), ('wait_tick', 'wait for tick', C['est2']),
             ('rise', 'physical rise to 0.1 m/s', C['gt']), ('publish_wait', 'odom decimation', C['plan']),
             ('transport_out', '/odom_gt transport', C['ink'])]
    y = 0
    labels = []
    for name in ('unlimited', 'limited'):
        for i, s in enumerate(res['latency'][name]['steps']):
            left = 0.0
            for key, lab, col in parts:
                ax.barh(y, s[key], left=left, color=col, height=0.7, label=lab if y == 0 else None)
                left += s[key]
            labels.append(f'{name[:5]} {i + 1}')
            y += 1
        y += 0.6
    ax.set_yticks([i + (0.6 if i >= N_STEPS else 0) for i in range(2 * N_STEPS)]); ax.set_yticklabels(labels, fontsize=6.5)
    ax.set_xlabel('publish -> probe sees motion (ms)')
    ax.set_title('Where the time goes (measured, per step)'); ax.legend(fontsize=6.5, loc='lower right')
    fs.save(fig, FIG / 'latency')


def fig_concurrency(res):
    """Left: /cmd_vel delay CDFs, split in-tick / out-of-tick, GIL switch interval 5 ms and 50 us. Right: the action run,
    distance fed back against wall time after the cancel request, single- and multi-threaded executor."""
    fig, axs = plt.subplots(1, 2, figsize=(9.4, 3.4))
    ax = axs[0]
    for name, col, lab in (('gil_default', C['est'], 'switch interval 5 ms (default)'),
                           ('gil_50us', C['est2'], 'switch interval 50 us')):
        P, B = load(name)
        tk, rx, cp = B['tick'], B['rx'], P['cmd_pub']
        n = min(len(rx), len(cp)); d = (rx[:n, 0] - cp[:n, 0]) * 1e3
        ts, te = tk[:, 0] - tk[:, 3] - tk[:, 4], tk[:, 0]
        j = np.searchsorted(ts, cp[:n, 0], side='right') - 1
        inside = (j >= 0) & (cp[:n, 0] < te[np.maximum(j, 0)])
        for sel, ls, part in ((inside, '-', 'published in a tick'), (~inside, ':', 'between ticks')):
            x = np.sort(d[sel])
            ax.step(x, np.arange(1, len(x) + 1) / len(x), where='post', color=col, ls=ls, lw=1.2,
                    label=f'{lab}, {part} ({sel.mean() * 100:.0f} %)')
    ax.set_xscale('log'); ax.set_xlim(0.05, 20)
    ax.set_xlabel('/cmd_vel publish -> bridge callback (ms)'); ax.set_ylabel('fraction of messages')
    ax.set_title('The executor thread waits for the GIL'); ax.legend(fontsize=6.3, loc='lower right')
    ax = axs[1]
    for ex, col in (('single', C['bad']), ('multi', C['est'])):
        A = np.load(RUNS / f'action_{ex}.npz'); ev = A['ev']
        tc = ev[ev[:, 1] == 3][0, 0]
        fb = ev[ev[:, 1] == 2]
        a = res['action'][ex]
        ax.plot(fb[:, 0] - tc, fb[:, 2], color=col, lw=1.3,
                label=f"executor {ex}: cancel answered after {a['cancel_response_ms']:.0f} ms, status "
                      f"{'CANCELED' if a['status'] == 5 else 'SUCCEEDED' if a['status'] == 4 else a['status']}")
        tr = ev[ev[:, 1] == 4][0, 0] - tc
        ax.axvline(tr, color=col, lw=0.7, ls='--')
    ax.axvline(0, color=C['ink'], lw=0.8); ax.text(0.05, 1.45, 'cancel requested', fontsize=7)
    ax.set_xlabel('wall time after the cancel request (s)'); ax.set_ylabel('feedback: distance travelled (m)')
    ax.set_title('DriveOnHeading: a blocking execute callback'); ax.legend(fontsize=6.5, loc='lower right')
    fs.save(fig, FIG / 'concurrency')


def fig_bag_tf(res):
    fig, axs = plt.subplots(1, 3, figsize=(11.0, 3.4), gridspec_kw=dict(width_ratios=[1, 1, 1.15]))
    ax = axs[0]
    for tag, col, lab in (('r1', C['est'], 'ros2 bag play'), ('r2', C['est2'], 'ros2 bag play -r 2')):
        P = np.load(RUNS / f'replay_{tag}_probe.npz'); im = P['imu']
        ax.plot(im[:, 0] - im[0, 0], im[:, 2], color=col, lw=1.2,
                label=f"{lab}: {res['bag'][tag]['sim_per_wall']:.3f} sim s / wall s")
    ax.set_xlabel('wall time since the first replayed IMU message (s)'); ax.set_ylabel("probe's now() (sim s)")
    ax.set_title('Replay on simulated time', fontsize=9); ax.legend(fontsize=7, loc='lower right')
    ax = axs[1]
    P = np.load(RUNS / 'replay_clk_probe.npz'); im = P['imu']
    ax.plot(im[:, 0] - im[0, 0], im[:, 2], '.', color=C['bad'], ms=1.5)
    ax.set_yscale('log'); ax.set_ylim(0.5, 1e10)
    ax.set_xlabel('wall time (s)'); ax.set_ylabel("probe's now() (s, log)")
    ax.set_title(f"-r 2 --clock 100: two /clock sources,\n{res['bag']['clk']['now_backward_jumps']} backward jumps of now()",
                 fontsize=9)
    ax = axs[2]
    cases = ['latest', 'now', 'now_timeout', 'static_now', 'chain_now']
    labs = ['Time() (latest)', 'now()', 'now(), 0.1 s timeout', 'static at now()', 'odom->imu_link at now()']
    for k, (tag, lab) in enumerate((('sim_own', 'sim time, own listener node'), ('sim_shared', 'sim time, shared node'),
                                    ('wall_own', 'wall time'))):
        v = [res['tf'][tag]['ok_frac'][c] for c in cases]
        y = np.arange(len(cases)) + (k - 1) * 0.26
        ax.barh(y, v, height=0.25, color=(C['est'], C['est2'], C['gt'])[k], label=lab)
        for yy, vv in zip(y, v):
            ax.text(vv + 0.02, yy, f'{vv:.2f}', va='center', fontsize=6.5, color=C['ink'])
    ax.set_yticks(range(len(cases))); ax.set_yticklabels(labs, fontsize=7.5); ax.invert_yaxis()
    ax.set_xlim(0, 1.2); ax.set_xlabel('fraction of lookups that succeed')
    ax.set_title('tf2 lookups against the bridge', fontsize=9)
    ax.legend(fontsize=6.8, loc='upper center', bbox_to_anchor=(0.45, -0.2), ncol=3)
    fs.save(fig, FIG / 'bag_tf')


def fig_bag_burst(res):
    """Left: how late the player wrote each of the first IMU messages (DDS source timestamp against the steady schedule);
    right: IMU messages the probe lost before the first on-schedule write, per replay setting."""
    bb = res['bag'].get('burst', {})
    if not bb:
        return
    fig, axs = plt.subplots(1, 2, figsize=(10.0, 3.3), gridspec_kw=dict(width_ratios=[1.2, 1]))
    ax = axs[0]
    cols = dict(r1_deep=C['est'], r2_deep=C['est2'], r2_d1=C['plan'], r2_ra10=C['ink'], r2_paused=C['good'])
    for tag, col in cols.items():
        if tag not in bb:
            continue
        tr = np.array(bb[tag]['trace'])
        ax.plot(tr[:, 0], tr[:, 1], '.-', color=col, ms=2.5, lw=0.7, label=f"{bb[tag]['args']}, depth {bb[tag]['imu_depth']}")
    ax.axhline(0, color=C['muted'], lw=0.6)
    ax.set_xlim(-2, 120); ax.set_xlabel('index of the IMU message in the bag')
    ax.set_ylabel('written late by (ms)')
    ax.set_title('When ros2 bag play wrote the first IMU messages', fontsize=9); ax.legend(fontsize=6.5, loc='upper right')
    ax = axs[1]
    tags = [t for t, _, _ in BURSTS if t in bb]
    v = [bb[t]['lost_before_steady'] for t in tags]
    ax.barh(range(len(tags)), v, color=C['gt'], height=0.6)
    for i, t in enumerate(tags):
        ax.text(v[i] + 1, i, f"{v[i]} (burst {bb[t]['first_steady_index']} msgs)", va='center', fontsize=7)
    ax.set_yticks(range(len(tags)))
    ax.set_yticklabels([f"{bb[t]['args']}, depth {bb[t]['imu_depth']}" for t in tags], fontsize=7); ax.invert_yaxis()
    ax.set_xlim(0, max(v + [1]) * 1.6); ax.set_xlabel('IMU messages lost in the start-up burst')
    ax.set_title('Loss at the start of a replay', fontsize=9)
    fs.save(fig, FIG / 'bag_burst')


def fig_lifecycle(res):
    P, B = load('lifecycle')
    lc = res['lifecycle']
    t0 = lc['windows']['t0']
    fig, axs = plt.subplots(2, 1, figsize=(8.4, 4.4), sharex=True, gridspec_kw=dict(height_ratios=[1.4, 1]))
    ck = P['clock']
    ax = axs[0]
    tw = B['tick'][:, 0]
    cut = np.flatnonzero(np.diff(tw) > 0.5)
    for a, b in zip(np.r_[tw[0], tw[cut + 1]], np.r_[tw[cut], tw[-1]]):     # the node's own active spans (it ticked)
        for ax_ in axs:
            ax_.axvspan(a - t0, b - t0, color=C['good'], alpha=0.10, lw=0)
    ax.plot(ck[:, 0] - t0, ck[:, 1], color=C['est'], lw=1.2, label='/clock (sim time) as received')
    ax.set_ylabel('sim time (s)'); ax.legend(fontsize=7.5, loc='upper left')
    ev = json.load(open(RUNS / 'lifecycle_events.json'))['events']
    ax.set_ylim(-1.5, 13.5)
    for x in ev:
        ax.plot([x['cli_start'] - t0, x['cli_end'] - t0], [-0.8, -0.8], color=C['plan'], lw=3, solid_capstyle='butt')
        ax.text(x['cli_start'] - t0, 12.8, x['transition'], fontsize=7, rotation=90, va='top', color=C['muted'])
    ax.text(0.2, -0.45, 'amber bars: the ros2 lifecycle set call, start to return', fontsize=7, color=C['plan'])
    ax.set_title('Lifecycle variant: green = the node ticks; nothing arrives outside it')
    ax = axs[1]
    for k, col in (('imu', C['est']), ('odom', C['plan'])):
        t = P[k][:, 0] - t0
        bins = np.arange(0, 27.01, 0.25)
        h, _ = np.histogram(t, bins)
        ax.step(bins[:-1], h / 0.25, where='post', color=col, lw=1.0, label=f'/{k if k != "imu" else "imu/data"} rate')
    ax.set_ylabel('received (Hz)'); ax.set_xlabel('wall time since the probe started (s)'); ax.legend(fontsize=7.5)
    fs.save(fig, FIG / 'lifecycle')


def fig_pacing(res):
    """Left: RTF of the pacing strategies. One neutral colour for all bars; the absolute schedule shows every 1.5 s window
    of this run (dots), their median (bar), and the first window of run 3 and of run 4 (history files). Right: the lag the
    absolute schedule logs in the stall experiment, which explains why one window can miss."""
    fig, axs = plt.subplots(1, 2, figsize=(10.4, 3.3), gridspec_kw=dict(width_ratios=[1.05, 1]))
    ax = axs[0]
    p = res['fundamental']['pacing']
    win = [w['rtf'] for w in p['absolute_windows']]
    hist = {}
    for tag, f in (('run 3', 'run3.json'), ('run 4', 'run4_reuse.json')):
        try:
            h = json.load(open(HERE / 'history' / f))['fundamental']
            hist[tag] = (h['pacing']['absolute']['rtf'], h['pacing']['load_average'])
        except (OSError, KeyError):
            pass
    rows = [('sleep(dt) after tick', p['naive']['rtf']), ('sleep(dt - tick)', p['relative']['rtf']),
            (f'absolute, median of {len(win)} windows', float(np.median(win)))]
    rows += [(f'absolute, {k} first window (load {ld:.1f})', v) for k, (v, ld) in hist.items()]
    rows += [('rclpy wall timer (ROS run 4)', res['rates']['timer']['rtf']),
             ('absolute, ROS run 4 (pcore, 20 s)', res['rates']['pcore']['rtf'])]
    for i, (lab, v) in enumerate(rows):
        ax.barh(i, v, color=C['gt'], height=0.6)
        ax.text(max(v, 0.5) + 0.004, i, f'{v:.4f}' if v > 0.9 else f'{v:.3f}', va='center', fontsize=7.5)
    ax.plot(win, np.full(len(win), 2.0), 'o', ms=3.5, mfc='none', color=C['ink'], label='each 1.5 s window, this run')
    ax.set_yticks(range(len(rows))); ax.set_yticklabels([r[0] for r in rows], fontsize=7.5); ax.invert_yaxis()
    ax.set_xlim(0.5, 1.09); ax.axvline(1.0, color=C['ink'], lw=0.6)
    ax.axvspan(0.995, 1.005, color=C['grid'], lw=0)
    ax.set_xlabel('real-time factor (sim s / wall s)')
    ax.set_title(f"Pacing strategies, offline on P-cores {cpus_str(p['cpus'])} (load {p['load_average']:.1f})", fontsize=9)
    ax.legend(fontsize=7, loc='lower left')
    ax = axs[1]
    st = p['stalls']
    for (name, lab), col in zip((('none', 'no stall'), ('60ms_at_0.5s', '60 ms stall at 0.5 s'),
                                 ('60ms_at_1.45s', '60 ms stall at 1.45 s'), ('150ms_at_0.5s', '150 ms stall at 0.5 s')),
                                (C['gt'], C['est'], C['plan'], C['est2'])):
        tr = PACE_TRACES.get(name)
        if tr is None:
            continue
        ax.plot(tr[-1, 0], tr[-1, 1] * 1e3, 'o', color=col, ms=4)
        ax.plot(tr[:, 0], tr[:, 1] * 1e3, color=col, lw=0.9,
                label=f"{lab}: RTF {st[name]['rtf']:.4f}, end lag {st[name]['final_lag_ms']:.0f} ms, "
                      f"{st[name]['reanchors']} re-anchor")
    ax.axhline(100, color=C['muted'], lw=0.6, ls='--'); ax.text(0.02, 104, 're-anchor above 100 ms', fontsize=7, color=C['muted'])
    ax.text(0.75, 110, 'dot: lag when the window is cut', fontsize=7, color=C['muted'])
    ax.axhline(7.5, color=C['muted'], lw=0.6, ls=':'); ax.text(0.02, 10, '7.5 ms at the end = RTF error 0.005', fontsize=7,
                                                               color=C['muted'])
    ax.set_ylim(-5, 170); ax.set_xlim(0, 1.55)
    ax.set_xlabel('wall time in the 1.5 s window (s)'); ax.set_ylabel('lag now - due at each wait() (ms)')
    ax.set_title('Absolute schedule, a stall on purpose', fontsize=9); ax.legend(fontsize=6.3, loc='upper left',
                                                                                 bbox_to_anchor=(0.0, 0.93))
    fs.save(fig, FIG / 'pacing')


def fig_drive(res):
    B = np.load(RUNS / 'drive_bridge.npz')
    tk = B['tick']
    t = tk[:, 1]
    fig, axs = plt.subplots(3, 1, figsize=(8.6, 5.0), sharex=True)
    for ax, (iu, iv, lab, unit) in zip(axs, ((5, 8, '$v_x$', 'm/s'), (6, 9, '$v_y$', 'm/s'), (7, 13, '$\\omega_z$', 'rad/s'))):
        ax.plot(t, tk[:, iv], color=C['gt'], lw=0.7, label='measured (body frame, MuJoCo)')
        ax.plot(t, tk[:, iu], color=C['plan'], lw=1.2, label='command after CmdFilter')
        ax.set_ylabel(f'{lab} ({unit})')
    rx = B['rx']
    for ax in axs:
        ax.plot(rx[:, 1], np.full(len(rx), ax.get_ylim()[0]), '|', color=C['est'], ms=4)
    axs[0].legend(fontsize=7, loc='upper right', ncol=2)
    axs[0].set_title('Driven by ros2 topic pub (blue ticks: /cmd_vel arrivals); last 6 s: -r 1 against a 0.5 s watchdog')
    axs[-1].set_xlabel('sim time (s)')
    fs.save(fig, FIG / 'drive')


class DriveRecorder(sim.Recorder):
    """Recorder plus two arrows above the base: command after CmdFilter (amber) and measured velocity (grey)."""
    u = np.zeros(3)

    def render(self, d):
        if not self.ok:
            return None
        self.renderer.update_scene(d, camera=self.cam, scene_option=self.opt)
        scn = self.renderer.scene
        R = K.rotation(d.qpos[3:7]); yaw = math.atan2(R[1, 0], R[0, 0])
        Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
        base = d.qpos[:3] + [0, 0, 0.14]
        for vec, rgba, dz in ((Rz @ np.r_[self.u[:2], 0], (0.79, 0.52, 0.06, 1), 0.0),
                              (np.r_[d.qvel[:2], 0], (0.48, 0.51, 0.57, 1), 0.04)):
            if np.linalg.norm(vec) > 0.03 and scn.ngeom < scn.maxgeom:
                g = scn.geoms[scn.ngeom]
                mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9),
                                    np.array(rgba, np.float32))
                a = base + [0, 0, dz]
                mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW, 0.016, a, a + 0.9 * vec)
                scn.ngeom += 1
        return self.renderer.render()


def video(res):
    """Replay the drive run's logged qpos (250 Hz, every tick) at 25 fps, then burn the active ros2 topic pub command in
    with ffmpeg drawtext. The physics is the ROS run's; only the drawing happens afterwards."""
    B = np.load(RUNS / 'drive_bridge.npz')
    tk = B['tick']
    segs = res['drive']['segments']
    t_a = segs[0]['first_rx_sim'] - 1.0
    t_b = min(tk[-1, 1], t_a + 24.5)
    m, d = K._imports()[3].build_model()
    m.mat_reflectance[:] = 0.0
    raw, out, still = MEDIA / 'drive_raw.mp4', MEDIA / 'drive_ros2_topic_pub.mp4', MEDIA / 'drive_ros2_topic_pub.png'
    rows = tk[(tk[:, 1] >= t_a) & (tk[:, 1] <= t_b)]
    with render_lock():
        rec = DriveRecorder(m, raw, width=960, height=540, fps=25, distance=1.6, azimuth=150, elevation=-20)
        if not rec.ok:
            return dict(ok=False)
        for r in rows:
            d.qpos[:] = r[14:33]; d.qvel[:] = 0.0
            R = K.rotation(r[17:21])
            d.qvel[:3] = R @ r[8:11]
            mujoco.mj_forward(m, d)
            d.time = r[1] - t_a
            rec.u = r[5:8]
            rec(m, d)
        rec.close(); rec.__exit__()
    # text overlay per publisher segment
    filt = []
    txt_dir = RUNS / 'txt'; txt_dir.mkdir(exist_ok=True)
    pubs = json.load(open(RUNS / 'drive_pubs.json'))
    mono = 'fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'
    spans = []
    for i, (s, p) in enumerate(zip(segs, pubs)):
        f = txt_dir / f'seg{i}.txt'
        f.write_text(f"$ ros2 topic pub -r {p['rate']} -t {p['n']} /cmd_vel geometry_msgs/msg/Twist\n    \"{p['yaml']}\"")
        a, b = s['first_rx_sim'] - t_a, s['last_rx_sim'] - t_a + (1.0 if p['rate'] == 1 else 0.1)
        spans.append((a, b))
        filt.append(f"drawtext={mono}:textfile={f}:x=16:y=14:line_spacing=4:"
                    f"fontsize=16:fontcolor=white:box=1:boxcolor=black@0.55:boxborderw=6:enable='between(t,{a:.2f},{b:.2f})'")
    f = txt_dir / 'gap.txt'
    f.write_text('no /cmd_vel (next ros2 topic pub is starting):\nwatchdog 0.5 s, then the command ramps to zero')
    gaps = [(spans[i][1], spans[i + 1][0]) for i in range(len(spans) - 1)] + [(spans[-1][1], 99.0)]
    gap_on = '+'.join(f'between(t,{a:.2f},{b:.2f})' for a, b in gaps)
    filt.append(f"drawtext={mono}:textfile={f}:x=16:y=14:line_spacing=4:fontsize=16:fontcolor=white:box=1:"
                f"boxcolor=black@0.55:boxborderw=6:enable='{gap_on}'")
    f = txt_dir / 'legend.txt'
    f.write_text('amber: command after CmdFilter   grey: measured base velocity')
    filt.append(f"drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:textfile={f}:x=16:y=h-34:fontsize=15:"
                "fontcolor=white:box=1:boxcolor=black@0.45:boxborderw=5")
    filt.append(f"drawtext={mono}:text='sim %{{pts\\:hms}}':x=w-tw-16:y=h-34:fontsize=15:fontcolor=white:box=1:"
                "boxcolor=black@0.45:boxborderw=5")
    r = subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', str(raw), '-vf', ','.join(filt), '-c:v', 'libx264',
                        '-preset', 'medium', '-crf', '24', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(out)],
                       capture_output=True, text=True)
    if r.returncode != 0:
        return dict(ok=False, err=r.stderr[-400:])
    raw.unlink()
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-ss', '9.0', '-i', str(out), '-frames:v', '1', str(still)], check=True)
    probe = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration:stream=width,height,codec_name,pix_fmt',
                            '-of', 'json', str(out)], capture_output=True, text=True)
    info = json.loads(probe.stdout)
    st = info['streams'][0]
    return dict(ok=True, path=str(out.relative_to(HERE)), bytes=out.stat().st_size, duration_s=float(info['format']['duration']),
                width=st['width'], height=st['height'], codec=st['codec_name'], pix_fmt=st['pix_fmt'])


# ==== main ===================================================================================================================

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--reuse', action='store_true',
                    help='skip the ROS runs and analyse the ones already in /tmp/m18_arman/runs; the offline part '
                         '(conversions, pacing, GIL, step response) is still re-run and overwrites its numbers')
    ap.add_argument('--bag-burst', action='store_true',
                    help='with --reuse: run the bag start-up burst replays (BURSTS) on the kept bag before the analysis')
    ap.add_argument('--no-video', action='store_true')
    a = ap.parse_args()
    FIG.mkdir(exist_ok=True); MEDIA.mkdir(exist_ok=True)
    t_start = time.monotonic()
    res = dict(load_average_start=list(os.getloadavg()), cpu=platform.processor() or 'x86_64', python=sys.version.split()[0])
    try:
        res['cpu_model'] = [ln.split(':', 1)[1].strip() for ln in open('/proc/cpuinfo') if ln.startswith('model name')][0]
    except Exception:
        pass
    print('fundamental ...', flush=True)
    res['fundamental'] = fundamental()
    print('offline response ...', flush=True)
    res['offline'], traces = offline_response()
    if not a.reuse:
        print('ROS runs ...', flush=True)
        ros_runs()
    elif a.bag_burst:
        if not I.graph_empty():
            raise SystemExit(f'ROS_DOMAIN_ID {I.DOMAIN} is in use by another graph; refusing to measure on it')
        print('bag burst replays ...', flush=True)
        run_bag_burst()
        b = json.load(open(RUNS / 'build.json'))
        b.setdefault('loads', {}).update(LOADS)
        json.dump(b, open(RUNS / 'build.json', 'w'))
    res['build'] = json.load(open(RUNS / 'build.json'))
    res['rates'] = {n: rates_analysis(n) for n in ('inspect', 'unpinned', 'pcore', 'ecore', 'timer')}
    res['latency'] = {n: latency_analysis('lat_' + n) for n in ('limited', 'unlimited')}
    res['lifecycle'] = lifecycle_analysis()
    calls = np.array(json.load(open(RUNS / 'timer_test.json')))
    res['timer_test'] = dict(calls_in_4s=int(len(calls)), absolute_schedule_calls=1000,
                             intervals_below_3ms=int(np.sum(np.diff(calls) < 0.003)))
    res['drive'] = drive_analysis()
    res['gil'] = gil_analysis()
    res['tf'] = tf_analysis()
    res['bag'] = bag_analysis()
    res['bag']['burst'] = bag_burst_analysis()
    res['action'] = action_analysis()
    res['rt'] = rt_probe()
    lt = (RUNS / 'launch.txt').read_text()
    blocks = lt.split('# lifecycle:=')
    res['launch'] = dict(text=lt, ok=int(lt.count('/mujoco_bridge\n') >= 2 and lt.count('Boolean value is: False') == 2
                                         and lt.count('Double value is: 250.0') == 2 and 'unconfigured [1]' in lt))
    cli = (MEDIA / 'cli_session.txt').read_text() if (MEDIA / 'cli_session.txt').exists() else ''
    res['cli'] = dict(topic_hz_lines=hz_lines(cli), nodes_found=int('/mujoco_bridge' in cli and '/bridge_probe' in cli),
                      bw_kbps=[float(ln.split()[0]) for ln in cli.splitlines() if ln.strip().endswith('messages')
                               and 'KB/s' in ln])
    full = [hz for hz, w in res['cli']['topic_hz_lines'] if w >= 1000]
    res['cli']['topic_hz_full_window'] = full
    print('figures ...', flush=True)
    fig_diagram(); fig_rates(res); fig_latency(res, traces); fig_lifecycle(res); fig_pacing(res); fig_drive(res)
    fig_concurrency(res); fig_bag_tf(res); fig_bag_burst(res)
    res['video'] = video(res) if not a.no_video else dict(ok=False, skipped=True)
    # flat keys for the acceptance table
    F, R, LT, LC, D = res['fundamental'], res['rates'], res['latency'], res['lifecycle'], res['drive']
    pc = R['pcore']
    flat = {k: F[k] for k in ('quat_vs_scipy_max', 'quat_vs_mujoco_max', 'stamp_exact_frac', 'odom_twist_vs_mj_objectVelocity_max',
                              'imu_gyro_vs_previous_state_max', 'imu_acc_standing_minus_g_abs', 'simcore_vs_module09_qpos_max',
                              'cmdfilter_stop_time_err_s', 'pacer_fake_burst_ticks', 'pacing_absolute_rtf_err',
                              'pacing_absolute_rtf_err_median')}
    flat.update(build_ok=int(res['build']['ok']),
                rate_rel_err_max_pcore=max(abs(s['rate_hz'] / s['nominal_hz'] - 1) for s in pc['topics'].values()),
                rtf_pcore=pc['rtf'],
                gap_p99_over_T_max_pcore=max(s['gap_p99_ms'] * s['nominal_hz'] / 1e3 for s in pc['topics'].values()),
                qos_reliable_sub_msgs=pc['qos']['imu_reliable'], qos_incompatible_events=pc['qos']['imu_incompatible'],
                tf_static_late_transient=pc['qos']['static_transient'], tf_static_late_volatile=pc['qos']['static_volatile'],
                imu_age_simtime_ms=round(pc['imu_age_simtime_ms'], 6),
                cli_topic_hz_rel_err=max(abs(h / 250.0 - 1) for h in full) if full else None,
                cli_nodes_found=res['cli']['nodes_found'], launch_node_and_params_ok=res['launch']['ok'],
                cmd_transport_p95_ms=max(LT[n]['cmd_transport_ms'][95] for n in LT),
                odom_transport_p95_ms=pc['odom_transport_ms'][95],
                cmd_to_tick_max_ms=max(LT[n]['wait_tick_max_ms'] for n in LT),
                e2e_minus_offline_median_ms_limited=LT['limited']['e2e_median_ms'] - res['offline']['limited']['median_ms'],
                e2e_minus_offline_median_ms_unlimited=LT['unlimited']['e2e_median_ms'] - res['offline']['unlimited']['median_ms'],
                e2e_median_ms_unlimited=LT['unlimited']['e2e_median_ms'],
                lifecycle_msgs_while_not_active=LC['msgs_while_not_active'],
                lifecycle_sim_advance_while_inactive_s=round(LC['sim_advance_while_inactive'], 9),
                lifecycle_clock_rate_after_activate_max_hz=LC['clock_rate_after_activate_max_hz'],
                lifecycle_configure_ms=LC['configure_ms'],
                watchdog_stop_err_s=D['watchdog_stop_err_s'], stutter_mean_speed_rel_err=D['stutter_mean_speed_rel_err'],
                video_ok=int(bool(res['video'].get('ok')) and res['video'].get('bytes', 1e9) < 6e6
                             and res['video'].get('duration_s', 99) <= 25.0))
    TF, BG, GI, AC = res['tf'], res['bag'], res['gil'], res['action']
    flat.update(tf_latest_ok_frac_simtime=TF['sim_own']['ok_frac']['latest'],
                tf_now_timeout_ok_frac_own_listener=TF['sim_own']['ok_frac']['now_timeout'],
                tf_now_timeout_ok_frac_shared_listener=TF['sim_shared']['ok_frac']['now_timeout'],
                tf_now_ok_frac_walltime=TF['wall_own']['ok_frac']['now'],
                bag_record_imu_loss_frac=BG['record_imu_loss_frac'],
                bag_replay_stamps_in_published_frac=min(BG[t]['stamps_in_published_frac'] for t, _ in REPLAYS),
                bag_replay_imu_age_ms=round(BG['r1']['imu_age_ms_median'], 6),
                bag_replay_r2_rate_rel_err=BG['r2_rate_rel_err'],
                bag_replay_tf_static_late_transient=BG['r1']['tf_static_late_transient'],
                bag_clock_flag_backward_jumps=BG['clk']['now_backward_jumps'],
                gil_in_tick_delay_ratio=GI['in_tick_delay_ratio'], gil_tick_mean_ratio=GI['tick_mean_ratio'],
                action_cancel_ms_multi=AC['multi']['cancel_response_ms'],
                action_status_multi_canceled=int(AC['multi']['status'] == 5),      # action_msgs/GoalStatus: 5 CANCELED
                action_status_single_succeeded=int(AC['single']['status'] == 4))   # 4 SUCCEEDED
    res['flat'] = flat
    res['checks'] = check(flat)
    res['load_average_end'] = list(os.getloadavg())
    res['wall_s'] = time.monotonic() - t_start
    res['mode'] = 'reuse' + ('+bag-burst' if a.bag_burst else '') if a.reuse else 'full'
    json.dump(res, open(HERE / 'results.json', 'w'), indent=1, default=float)
    # every run keeps its own copy, so a number quoted from an earlier run still has a file (README, Experiment)
    hist = HERE / 'history' / time.strftime(f'%Y%m%d-%H%M%S_{res["mode"]}.json')
    hist.parent.mkdir(exist_ok=True)
    hist.write_text((HERE / 'results.json').read_text())
    n_ok = sum(c['passed'] for c in res['checks'].values())
    print(f'{n_ok} of {len(res["checks"])} checks pass')
    for k, c in res['checks'].items():
        if not c['passed']:
            print('  MISS', k, c['value'], c['op'], c['threshold'])


if __name__ == '__main__':
    main()
