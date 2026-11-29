"""Module 18: ROS 2 system integration. Harness and analysis for the go2_mujoco_bridge package (src/go2_mujoco_bridge).

ros_env()        the environment a ROS 2 process needs here: /opt/ros/humble + this package's install under /tmp, Cyclone DDS
                 on loopback, ROS_DOMAIN_ID 61, the module venv's site-packages appended to PYTHONPATH (mujoco, numpy 2).
build()          colcon build of the package into /tmp/m18_arman (never into the shared workspace install/).
Proc / start()   a ROS 2 process in its own process group, stopped with SIGINT so it writes its log.
ros2()           one ros2 CLI command, captured (rqt-free inspection).
Analysis         rate and inter-arrival statistics, the stamp join between bridge and probe logs, the latency
                 decomposition, and the closed-loop velocity response models of the README (step and ramp).

Everything here runs under .venv-modules/bin/python; the ROS processes themselves run under /usr/bin/python3."""
import math
import os
import pathlib
import signal
import subprocess
import time

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parents[1]
PKG = REPO / 'src' / 'go2_mujoco_bridge'
VENV_SITE = REPO / '.venv-modules' / 'lib' / 'python3.10' / 'site-packages'
WORK = pathlib.Path('/tmp/m18_arman')          # build, install, logs: per-user scratch under /tmp, rebuilt when missing
DOMAIN = 61
_ENV = {}


# ---- environment and processes -------------------------------------------------------------------------------------------

def _sourced(script_chain):
    out = subprocess.run(['bash', '-c', f'{script_chain} && env -0'], capture_output=True, check=True,
                         env={'HOME': os.environ.get('HOME', '/tmp'), 'PATH': '/usr/bin:/bin'}).stdout
    return dict(kv.split('=', 1) for kv in out.decode().split('\0') if '=' in kv)


def build():
    """colcon build --symlink-install of the package into WORK. Returns (ok, seconds, last lines of output)."""
    t = time.monotonic()
    env = _sourced('source /opt/ros/humble/setup.bash')
    r = subprocess.run(['colcon', '--log-base', str(WORK / 'log'), 'build', '--base-paths', str(PKG), '--build-base',
                        str(WORK / 'build'), '--install-base', str(WORK / 'install'), '--symlink-install'],
                       cwd=str(REPO), env=env, capture_output=True, text=True)
    _ENV.clear()
    return r.returncode == 0, time.monotonic() - t, (r.stdout + r.stderr).strip().splitlines()[-3:]


def ros_env():
    if not _ENV:
        env = _sourced(f'source /opt/ros/humble/setup.bash && source {WORK}/install/setup.bash')
        env.update(ROS_DOMAIN_ID=str(DOMAIN), RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                   CYCLONEDDS_URI=f'file://{REPO}/config/cyclonedds.xml', GO2_MODULES_DIR=str(REPO / 'modules'),
                   MUJOCO_GL='glfw', DISPLAY=os.environ.get('DISPLAY', ':0'), PYTHONUNBUFFERED='1',
                   ROS_LOG_DIR=str(WORK / 'roslog'))
        env['PYTHONPATH'] = env.get('PYTHONPATH', '') + ':' + str(VENV_SITE)     # appended: ROS paths stay first
        _ENV.update(env)
    return dict(_ENV)


class Proc:
    def __init__(self, args, log):
        self.log = open(log, 'w')
        self.p = subprocess.Popen(args, env=ros_env(), stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)

    def stop(self, timeout=10.0):
        """SIGINT to the process group (what Ctrl-C does), then wait; SIGKILL only if it does not exit."""
        if self.p.poll() is None:
            os.killpg(self.p.pid, signal.SIGINT)
            try:
                self.p.wait(timeout)
            except subprocess.TimeoutExpired:
                os.killpg(self.p.pid, signal.SIGKILL); self.p.wait()
        self.log.close()
        return self.p.returncode

    def wait(self, timeout):
        try:
            return self.p.wait(timeout)
        finally:
            self.log.close()


def params(**kw):
    out = []
    for k, v in kw.items():
        if isinstance(v, bool):
            v = str(v).lower()
        elif isinstance(v, (list, tuple, np.ndarray)):
            v = '[' + ', '.join(repr(float(x)) for x in v) + ']'   # 0.0, never 0: a mixed int/float YAML list is rejected
        out += ['-p', f'{k}:={v}']
    return out


def start(executable, log, **kw):
    return Proc(['ros2', 'run', 'go2_mujoco_bridge', executable, '--ros-args', *params(**kw)], log)


def ros2(*args, timeout=20.0):
    """One ros2 CLI call; returns (exit code, output text). --no-daemon where the verb has it, so no daemon is left over."""
    r = subprocess.run(['ros2', *args], env=ros_env(), capture_output=True, text=True, timeout=timeout)
    return r.returncode, (r.stdout + r.stderr).strip()


def graph_empty():
    """True when no node is on DOMAIN (nobody else is using it)."""
    rc, out = ros2('node', 'list', '--no-daemon', '--spin-time', '2')
    return rc == 0 and out.strip() == ''


# ---- statistics -----------------------------------------------------------------------------------------------------------

def rate_stats(t_arrival, nominal):
    """Receive rate (messages / span), and inter-arrival gaps (ms): median, p99, max, and the fraction of gaps above 2 x the
    nominal period (bunching or drops)."""
    t = np.asarray(t_arrival, float)
    if len(t) < 3:
        return dict(n=int(len(t)), rate_hz=0.0)
    g = np.diff(t) * 1e3
    return dict(n=int(len(t)), rate_hz=float((len(t) - 1) / (t[-1] - t[0])), nominal_hz=float(nominal),
                gap_med_ms=float(np.median(g)), gap_p99_ms=float(np.percentile(g, 99)), gap_max_ms=float(g.max()),
                gap_sd_ms=float(g.std()), frac_gap_over_2T=float(np.mean(g > 2e3 / nominal)))


def stamp_join(stamps_a, stamps_b):
    """Indices (ia, ib) of equal stamps (1 us tolerance) in two increasing stamp arrays."""
    a, b = np.round(np.asarray(stamps_a) * 1e6).astype(np.int64), np.round(np.asarray(stamps_b) * 1e6).astype(np.int64)
    common, ia, ib = np.intersect1d(a, b, return_indices=True)
    return ia, ib


def first_crossing(t, x, t_from, threshold):
    """First t >= t_from with x > threshold, or nan."""
    k = np.flatnonzero((t >= t_from) & (x > threshold))
    return float(t[k[0]]) if len(k) else math.nan


# ---- the closed-loop velocity response (README, Theory: "From a /cmd_vel step to motion") ---------------------------------

def step_response(t, wn):
    """v / v_d after a velocity step through the critically damped position loop: 1 - (1 - wn t) exp(-wn t)."""
    t = np.maximum(np.asarray(t, float), 0.0)
    return 1 - (1 - wn * t) * np.exp(-wn * t)


def ramp_response(t, wn, a):
    """v(t) for a commanded ramp v_d = a t through the same loop: a t (1 - exp(-wn t))."""
    t = np.maximum(np.asarray(t, float), 0.0)
    return a * t * (1 - np.exp(-wn * t))


def ramp_cross_time(wn, a, v_th):
    """Time for ramp_response to reach v_th (bisection; the function is increasing)."""
    lo, hi = 0.0, 10.0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if ramp_response(mid, wn, a) < v_th else (lo, mid)
    return 0.5 * (lo + hi)


def step_cross_time(wn, frac):
    lo, hi = 0.0, 10.0 / wn
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if step_response(mid, wn) < frac else (lo, mid)
    return 0.5 * (lo + hi)
