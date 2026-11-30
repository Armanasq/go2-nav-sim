"""Simulation side of the MuJoCo-to-ROS 2 bridge. No rclpy in this file, so it runs and is tested under the module venv.

SimCore     the Go2 scene with module 06's IMU sensors, module 09's Locomotion controller, one control tick = one controller
            call followed by ctrl_dt / timestep physics steps (zero-order hold), exactly like modules/sim.py run().
CmdFilter   what the bridge does to /cmd_vel before the controller sees it: reject non-finite, clamp to the envelope module 09
            validated, rate-limit (module 09's ACC), and a watchdog that commands zero when the last message is too old.
Pacer       real-time pacing on an absolute schedule t0 + k * ctrl_dt / rtf, with overrun counting and re-anchoring.
Conversions MuJoCo quaternion (w x y z) to ROS (x y z w), stamps as integer nanoseconds, the odometry twist in the child frame.

Time pairing (README, "Which instant a message describes"): after mj_step, d.qpos / d.qvel / d.time are the new state, but
d.sensordata was computed in the forward pass at the start of the last step, so the IMU sample is stamped d.time - timestep."""
import math
import os
import pathlib
import sys
import time

import numpy as np

CTRL_DT = 0.004                                   # s, module 09's control period (250 Hz)
SETTLE = 0.5                                      # s under the stand gait before the trot starts (module 09 SETTLE)
CMD_LO = np.array([-0.4, -0.3, -1.5])             # vx, vy (m/s), wz (rad/s): module 09 sweep range (README, Advanced)
CMD_HI = np.array([0.8, 0.3, 1.5])                # vx capped at 0.8 m/s, the top of module 09's tracking band
ACCEL = np.array([1.0, 1.0, 2.0])                 # m/s^2, m/s^2, rad/s^2: module 09 validate.py ACC
TIMEOUT = 0.5                                     # s of sim time without /cmd_vel before the target falls to zero
F_ON = 12.0                                       # N, foot contact threshold (module 11 validate.py F_ON)
SETTLE_CONTACT = 0.06                             # s of continuous contact before a foot counts (module 11 SETTLE_S)
R_ROLL, KAPPA = 0.0142, 6.15e-5                   # m, m/N: module 11 results.json rolling_radius_m, compliance_m_per_N


def modules_dir():
    """The repository's modules/ folder: $GO2_MODULES_DIR, else the first parent of this file that contains it."""
    env = os.environ.get('GO2_MODULES_DIR')
    cands = [pathlib.Path(env)] if env else []
    cands += [p / 'modules' for p in pathlib.Path(__file__).resolve().parents]
    for c in cands:
        if (c / 'sim.py').is_file() and (c / 'm09_locomotion' / 'locomotion.py').is_file():
            return c
    raise RuntimeError('modules/ not found: set GO2_MODULES_DIR to <repo>/modules')


def _imports():
    M = modules_dir()
    if str(M) not in sys.path:
        sys.path.insert(0, str(M))
    for sub in ('m09_locomotion', 'm06_sensors', 'm11_estimation'):          # appended: their validate.py must not shadow anyone's
        if str(M / sub) not in sys.path:
            sys.path.append(str(M / sub))
    import sim                                              # noqa: F401  (sets MUJOCO_GL before mujoco)
    import mujoco
    import locomotion
    import sensors
    import estimation
    return sim, mujoco, locomotion, sensors, estimation


# ---- conversions ---------------------------------------------------------------------------------------------------------

def quat_ros(q_wxyz):
    """MuJoCo (w, x, y, z) -> ROS geometry_msgs/Quaternion order (x, y, z, w)."""
    w, x, y, z = q_wxyz
    return float(x), float(y), float(z), float(w)


def stamp(t):
    """Seconds -> (sec, nanosec), rounded to the nearest nanosecond. The whole seconds are split off first: t - floor(t) is
    exact in floating point, so only the fraction is scaled. Truncating instead (int(frac * 1e9)) is 1 ns short about half
    the time, because 0.002 * k is rarely representable and lands just below the nanosecond (README, Theory)."""
    s = math.floor(t)
    ns = round((t - s) * 1e9)
    if ns >= 1_000_000_000:
        s, ns = s + 1, ns - 1_000_000_000
    return int(s), int(ns)


def rotation(q_wxyz):
    """Body -> world rotation matrix of a unit quaternion (w, x, y, z)."""
    w, x, y, z = q_wxyz
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def odom_twist(qpos, qvel):
    """nav_msgs/Odometry twist, which is expressed in child_frame_id (the base): v_b = R^T v_w, and MuJoCo's free-joint
    angular velocity qvel[3:6] is already in the body frame."""
    R = rotation(qpos[3:7])
    return R.T @ qvel[:3], qvel[3:6].copy()


# ---- command conditioning ------------------------------------------------------------------------------------------------

class CmdFilter:
    """target = clamp(last finite /cmd_vel) while it is younger than `timeout` (sim seconds), else 0;
    u_{k+1} = u_k + clip(target - u_k, -a dt, a dt). accel entries of inf disable the rate limit on that axis."""

    def __init__(self, lo=CMD_LO, hi=CMD_HI, accel=ACCEL, timeout=TIMEOUT):
        self.lo, self.hi = np.asarray(lo, float), np.asarray(hi, float)
        self.accel = np.asarray(accel, float)
        self.timeout = float(timeout)
        self.rejected = 0
        self.reset()

    def reset(self):
        """Forget the last command (used on lifecycle activation: a command stored before a pause is not fresh)."""
        self.target, self.t_rx, self.u = np.zeros(3), -math.inf, np.zeros(3)

    def set(self, raw, t):
        raw = np.asarray(raw, float)
        if not np.all(np.isfinite(raw)):
            self.rejected += 1
            return False
        self.target, self.t_rx = np.clip(raw, self.lo, self.hi), float(t)
        return True

    def __call__(self, t, dt):
        tgt = self.target if t - self.t_rx <= self.timeout else np.zeros(3)
        step = self.accel * dt
        self.u = self.u + np.clip(tgt - self.u, -step, step)
        return self.u.copy()


# ---- real-time pacing ----------------------------------------------------------------------------------------------------

class Pacer:
    """Tick k is due at wall time t0 + k * period / rtf (absolute schedule: sleep errors do not accumulate). wait() sleeps until
    the next deadline and returns the lag (s, >= 0 when late). A lag above `max_lag` re-anchors the schedule instead of
    running a burst of catch-up ticks (sim time would then race ahead of wall time)."""

    def __init__(self, period=CTRL_DT, rtf=1.0, max_lag=0.1, clock=time.monotonic, sleep=time.sleep):
        self.period, self.rtf, self.max_lag = period, rtf, max_lag
        self.clock, self.sleep = clock, sleep
        self.restart()

    def restart(self):
        self.t0, self.k, self.overruns, self.reanchors = None, 0, 0, 0

    def wait(self):
        now = self.clock()
        if self.t0 is None:
            self.t0 = now
        due = self.t0 + self.k * self.period / self.rtf
        lag = now - due
        if lag < 0:
            self.sleep(-lag)
        elif lag > self.period / self.rtf:
            self.overruns += 1
            if lag > self.max_lag:
                self.t0, self.k, lag = now, 0, 0.0
                self.reanchors += 1
        self.k += 1
        return lag


# ---- the simulation ------------------------------------------------------------------------------------------------------

class SimCore:
    """Go2 + IMU sensors + module 09 controller. tick(cmd) advances one control period. Read the state with the methods
    below; the bridge never reads d.* directly."""

    def __init__(self, gait='trot', ctrl_dt=CTRL_DT, settle=SETTLE, **ctrl_kw):
        sim, mujoco, L, S, E = _imports()
        self.sim, self.mj, self.L, self.ctrl_kw = sim, mujoco, L, ctrl_kw
        self.m, self.d = S.build_model()
        sim.place_on_ground(self.m, self.d)
        self.idx = sim.index(self.m)
        self.ctrl = L.Locomotion(self.m, L.gaits()['stand'], **ctrl_kw)
        self.dec = max(1, round(ctrl_dt / self.m.opt.timestep))
        self.ctrl_dt = self.dec * self.m.opt.timestep
        self.lo, self.hi = self.m.actuator_ctrlrange[self.idx.act].T
        sl = S.sensor_slices(self.m)
        self.sl_gyro, self.sl_acc = sl['gyro'], sl['acc']
        sid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, 'imu')
        self.imu_pos, self.imu_quat = self.m.site_pos[sid].copy(), self.m.site_quat[sid].copy()   # in the base frame
        self.joint_names = [f'{l}_{p}_joint' for l in sim.LEGS for p in sim.JOINTS]
        self.gait_name, self.settle, self.walking = gait, settle, False
        self.ticks = 0
        assert np.allclose(self.imu_quat, [1, 0, 0, 0]), 'the estimator takes the gyro as body rates: imu site must be unrotated'
        p0, _, R0 = sim.base_pose(self.d)                  # odometry starts at the true pose, as /odom starts at the origin
        self.odo = E.LegOdometry(E.Legs(self.m), R0, p0, R_ROLL, kappa=KAPPA)
        self.n_contact = np.zeros(4, int)

    @property
    def t(self):
        return self.d.time

    def tick(self, cmd):
        """Controller once with command cmd = (vx, vy, wz), then `dec` physics steps. During the first `settle` seconds the
        stand gait runs and the command is ignored; then the gait starts with its cycle at that instant (module 09)."""
        m, d, c = self.m, self.d, self.ctrl
        if not self.walking and d.time >= self.settle - 1e-9 and self.gait_name != 'stand':
            g = self.L.gaits()[self.gait_name]
            c.gait = self.L.Gait(g.name, g.period, g.duty, g.offsets - d.time / g.period)
            self.walking = True
        c.cmd[:] = cmd if self.walking else 0.0
        tau = c(m, d)
        d.ctrl[self.idx.act] = np.clip(tau, self.lo, self.hi)
        for _ in range(self.dec):
            self.mj.mj_step(m, d)
        self.ticks += 1

    def tick_with(self, ctrl, on_step=None):
        """One control period under a controller that runs every physics step (motionlab's rate: skills, holds, the joint
        servo of the ros2_control path), with on_step(m, d) after each step, like sim.run. An exception from on_step
        (motionlab stops a skill this way) is re-raised after the period has been completed under the last torque, so d.time
        stays on the 4 ms grid every stamp and decimation of the bridge assumes."""
        m, d, err = self.m, self.d, None
        for _ in range(self.dec):
            if err is None:
                tau = ctrl(m, d)
                if tau is not None:
                    d.ctrl[self.idx.act] = np.clip(tau, self.lo, self.hi)
            self.mj.mj_step(m, d)
            if err is None and on_step is not None:
                try:
                    on_step(m, d)
                except Exception as e:                      # noqa: BLE001  (motionlab's _Stop, re-raised below)
                    err = e
        self.ticks += 1
        if err is not None:
            raise err

    def stand_when_down(self):
        """Stop stepping: switch the gait controller to the stand gait (four feet in stance) at an instant when every
        swinging foot is due to touch down within this period, so no foot is held as stance in mid air. Call every tick until
        it returns True. The position target stays where it is, so the base decelerates under module 09's PD."""
        c, t = self.ctrl, self.d.time
        if c.gait.name != 'stand':
            st, _, s_sw, _, T_sw = c.gait.state(t)
            if not np.all(st | (s_sw >= 1 - 1.5 * self.ctrl_dt / T_sw)):
                return False
            c.gait = self.L.gaits()['stand']
        self.walking, self.settle = False, np.inf           # inf: tick() must not restart the gait
        return True

    def restart_gait(self):
        """Hand the actuators back to locomotion: a fresh module 09 controller in the stand gait, the configured gait after
        SETTLE, exactly the start-up path module 09 validated (a controller kept from before a skill holds stale targets)."""
        self.ctrl = self.L.Locomotion(self.m, self.L.gaits()['stand'], **self.ctrl_kw)
        self.walking, self.settle = False, self.d.time + SETTLE

    def estimate(self):
        """Module 11's leg odometry, one step per control period, from what the robot itself measures: gyro, joint encoders,
        foot forces (contact after 60 ms above 12 N, rolling foot, compliance). Returns (position, R body->world, v body)."""
        d, idx = self.d, self.idx
        fz = self.sim.foot_forces(self.m, d)[:, 2]
        self.n_contact = np.where(fz > F_ON, self.n_contact + 1, 0)
        contact = self.n_contact * self.ctrl_dt > SETTLE_CONTACT
        p, R = self.odo.step(d.sensordata[self.sl_gyro], d.qpos[idx.qpos], d.qvel[idx.qvel], contact, self.ctrl_dt, fz)
        return p, R, self.odo.v_body

    # state readout (copies) -----------------------------------------------------------------------------------------------
    def joints(self):
        """(stamp, position, velocity, effort) in LEGS x JOINTS order; effort is MuJoCo's actuator force (gear 1)."""
        d = self.d
        return d.time, d.qpos[self.idx.qpos].copy(), d.qvel[self.idx.qvel].copy(), d.actuator_force[self.idx.act].copy()

    def imu(self):
        """(stamp, gyro rad/s, specific force m/s^2) at the `imu` site, site frame. Stamped one physics step back: the sensor
        values come from the forward pass at the start of the last mj_step."""
        d = self.d
        return d.time - self.m.opt.timestep, d.sensordata[self.sl_gyro].copy(), d.sensordata[self.sl_acc].copy()

    def base(self):
        """(stamp, position world, quaternion w x y z, linear velocity in the base frame, angular velocity in the base frame)."""
        d = self.d
        v_b, w_b = odom_twist(d.qpos, d.qvel)
        return d.time, d.qpos[:3].copy(), d.qpos[3:7].copy(), v_b, w_b
