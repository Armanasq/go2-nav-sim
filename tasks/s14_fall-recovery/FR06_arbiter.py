"""FR06 helpers: an IMU fall monitor and a command arbiter between the navigator, the module 09 gait and a fall-safe controller.

  FallMonitor   noisy gyro + accelerometer -> gravity direction in the body frame (complementary filter) -> tilt, tilt rate -> flag
  Arbiter       one torque output, three sources by priority: fall reflex (damped joint hold) > recovery (a controller the
                caller attaches) > locomotion (module 09 gait fed by the navigator's velocity command). A fall latches the
                reflex; navigator commands are rejected while latched; locomotion is released only after the robot has stood
                (tilt, four loaded feet, still) for rearm_s.
  trial         standing start from scenes.scene(seed), trot under an Arbiter, a shove (external force on the base), scoring log
Ground truth (true tilt, true posture) is read only to score; the Arbiter sees what module 15's Proprioception delivers."""
import pathlib
import sys

import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
sys.path.insert(0, str(HERE))
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import locomotion as LOC  # noqa: E402
import scenes as S  # noqa: E402,F401  (puts module 15 on sys.path)
import navigation as N  # noqa: E402
from diffik import QD_MAX  # noqa: E402
from estimation import Legs  # noqa: E402   module 11: foot positions in the IMU frame

G, DT = 9.81, N.CTRL_DT
TAU_MAX = np.tile([23.7, 23.7, 45.43], 4)
STAND_H = 0.20            # m, base height above the lowest foot sole that separates standing from lying (standing is 0.288 m)


class FallMonitor:
    """Gravity direction g = R^T e_z in the body frame from the gyro w and the accelerometer specific force f (= +9.81 g at rest).
    Prediction  g <- g - (w x g) dt;  correction  g <- g + (dt/tau_c)(f/|f| - g)  only while | |f| - 9.81 | < gate (the
    accelerometer is a gravity sensor only when the body is not accelerating); renormalise.  tilt = arccos g_z.
    Tilt rate from the gyro:  d tilt/dt = -(dg_z/dt)/sin(tilt),  dg_z/dt = -(w x g)_z.
    Fall flag: tilt >= theta, or the tilt `look` s ahead (tilt + look max(rate, 0)) >= theta_pred while tilt >= tilt_min,
    either one held for hold_s."""

    def __init__(self, theta_deg=45.0, theta_pred_deg=75.0, look_s=0.10, tilt_min_deg=20.0, hold_s=0.02, tau_c=0.4, gate=3.0):
        self.theta, self.theta_pred, self.look = np.radians(theta_deg), np.radians(theta_pred_deg), look_s
        self.tilt_min, self.hold, self.tau_c, self.gate = np.radians(tilt_min_deg), hold_s, tau_c, gate
        self.reset()

    def reset(self):
        self.g = np.array([0.0, 0.0, 1.0]); self.over = 0.0; self.tilt = self.rate = self.pred = 0.0
        self.fallen = False; self.t_fall = None; self.why = ''

    def update(self, t, gyro, acc, dt=DT):
        g = self.g - np.cross(gyro, self.g) * dt
        if abs(np.linalg.norm(acc) - G) < self.gate:
            g += (dt / self.tau_c) * (acc / np.linalg.norm(acc) - g)
        self.g = g / np.linalg.norm(g)
        self.tilt = float(np.arccos(np.clip(self.g[2], -1, 1)))
        self.rate = float(np.cross(gyro, self.g)[2] / max(np.sin(self.tilt), 1e-3))
        self.pred = self.tilt + self.look * max(self.rate, 0.0)
        a, b = self.tilt >= self.theta, (self.tilt >= self.tilt_min) and self.pred >= self.theta_pred
        self.over = self.over + dt if (a or b) else 0.0
        if not self.fallen and self.over >= self.hold:
            self.fallen, self.t_fall, self.why = True, t, 'tilt' if a else 'tilt-rate'
        return self.fallen


class Arbiter:
    """Controller for sim.run (called every CTRL_DT).  `nav(t) -> (vx, vy, wz)` is the navigator, polled every tick, whose command
    reaches the gait only in state 'walk'.  `prox` is the Proprioception.  enabled=False is the baseline: the gait always runs
    (a ValueError from its QP is caught and the torques are zeroed from then on).
    States: walk -> latched on a fall (monitor) or a gait fault; latched -> walk after standing for rearm_s, when recovery is
    None or finished (recovery.done)."""

    def __init__(self, m, nav, prox, enabled=True, kp=10.0, kd=1.0, rearm_s=1.0, gait='trot', quiet_win=0.2, zeta=1.0, reflex='tuck', rate=4.0, cap=0.8):
        self.m, self.nav, self.prox, self.enabled, self.kp, self.kd, self.rearm_s = m, nav, prox, enabled, kp, kd, rearm_s
        self.quiet_win = quiet_win; self.legs = Legs(m)
        self.reflex, self.rate, self.cap = reflex, rate, cap      # 'hold' the takeover pose or 'tuck' toward S.Q_LIE at `rate` rad/s; torque saturated at cap x limit
        self.zeta = zeta                                         # None: the fixed kd; else kd_j = 2 zeta sqrt(kp M_jj) per joint at the takeover pose
        self.gait = gait
        self.mon = FallMonitor()
        self.loco = self._new_loco()
        self.state, self.clock, self.t_take, self.why = 'walk', 0.0, None, ''
        self.q_hold = None; self.recovery = None; self.stand_s = 0.0
        self.t_release = None; self.dead = False; self.t_fault = None
        self.quiet_s, self.a_sum = 0.0, np.zeros(3)
        self.cmd_in = np.zeros(3); self.cmd_out = np.zeros(3); self.src = 'loco'
        self.n_rej = self.n_acc_latched = self.n_loco_latched = self.n_ticks_latched = self.n_nav_ticks = 0
        self.n_acc_walk = 0

    def _new_loco(self):
        c = LOC.Locomotion(self.m, LOC.gaits()[self.gait]); c.cmd = np.zeros(3)
        return c

    def _take(self, d, why, q):
        self.state, self.t_take, self.why, self.q_hold = 'latched', self.clock, why, q.copy()
        self.loco.cmd = np.zeros(3); self.stand_s = 0.0
        if self.zeta is not None:
            M = np.zeros((self.m.nv, self.m.nv)); mujoco.mj_fullM(self.m, d, M)
            self.kd = 2.0 * self.zeta * np.sqrt(self.kp * np.diag(M)[6:])

    def __call__(self, m, d):
        gy, ac, q, dq, contact = self.prox.read()
        if gy is None:
            return None
        self.clock += DT
        self.mon.update(self.clock, gy, ac)
        self.cmd_in = np.asarray(self.nav(self.clock), float)
        moving = bool(np.any(self.cmd_in != 0))
        if self.state == 'walk' and self.enabled and self.mon.fallen:
            self._take(d, self.mon.why, q)
        if self.state == 'walk':
            self.src = 'loco'; self.loco.cmd = self.cmd_in; self.cmd_out = self.cmd_in
            self.n_nav_ticks += moving; self.n_acc_walk += moving
            if self.dead:
                return np.zeros(12)
            try:
                return self.loco(m, d)
            except ValueError as e:                              # module 08 QP: no feasible start (gravity torques beyond limits)
                self.t_fault = self.clock
                if self.enabled:
                    self._take(d, 'gait fault', q)
                else:
                    self.dead = True; return np.zeros(12)
        # latched: the navigator is heard and rejected; the reflex or the attached recovery owns the torques
        self.cmd_out = np.zeros(3); self.n_ticks_latched += 1
        self.n_nav_ticks += moving; self.n_rej += moving
        # static re-initialisation: a body at rest feels only gravity, so the mean specific force over a quiet window IS the gravity
        # direction. The normalised complementary filter leaves an inverted estimate only at the rate sin(tilt)/tau_c (3.2 s from 179 deg).
        quiet = np.linalg.norm(gy) < 0.2 and abs(np.linalg.norm(ac) - G) < 0.5
        self.quiet_s = self.quiet_s + DT if quiet else 0.0
        self.a_sum = self.a_sum + ac / np.linalg.norm(ac) if quiet else np.zeros(3)
        if self.quiet_s >= self.quiet_win:
            self.mon.g = self.a_sum / np.linalg.norm(self.a_sum); self.mon.tilt = float(np.arccos(np.clip(self.mon.g[2], -1, 1)))
        # base height above the lowest sole from the encoders and the gravity direction: a robot lying flat has tilt 0 and four feet
        # on the floor too, only the height tells it from standing
        Fk = self.legs(q)[0]
        height = float(np.max(-(Fk + self.legs.r_imu) @ self.mon.g)) + sim.FOOT_RADIUS
        standing = bool(contact.all() and self.mon.tilt < np.radians(5.0) and np.linalg.norm(gy) < 0.2 and height >= STAND_H)
        self.stand_s = self.stand_s + DT if standing else 0.0
        if self.recovery is not None:
            self.src = 'recovery'
            tau = self.recovery(m, d)
            if self.stand_s >= self.rearm_s and getattr(self.recovery, 'done', True):
                self._release(d)
            return tau
        self.src = 'reflex'
        if self.stand_s >= self.rearm_s:
            self._release(d)
        if self.reflex == 'tuck':
            self.q_hold = self.q_hold + np.clip(S.Q_LIE - self.q_hold, -self.rate * DT, self.rate * DT)
        return np.clip(self.kp * (self.q_hold - q) - self.kd * dq, -self.cap * TAU_MAX, self.cap * TAU_MAX)

    def _release(self, d):
        self.state, self.t_release = 'walk', self.clock
        self.loco = self._new_loco(); self.mon.fallen = False; self.mon.over = 0.0; self.mon.t_fall = None
        self.src = 'loco'
