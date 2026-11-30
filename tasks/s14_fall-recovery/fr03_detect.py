"""FR03 fall detector: tells a controlled crouch from a fall using only what the robot measures (IMU, encoders, foot-contact flags).

    Detector(acc0).update(gyro, acc, contact, dt)  ->  dict of features; .alarm latches True at the first sample a rule fires

State: the world 'up' unit vector in the body frame, u (module 11 attitude without yaw). It is propagated by the gyro,
    du/dt = -w x u,
and pulled toward the accelerometer direction while the specific force is close to g (complementary filter, time constant TAU_G).
Features (all causal):  tilt = arccos(u_z);  w_h = |(w_x, w_y)|, the roll/pitch rate;  s = |f| / g, the specific force in g;  n_down =
feet in contact (module 15 Proprioception flags).  Rules, thresholds in RULES, derived in the task README (notes/FR03.md)."""
import numpy as np

G = 9.81
TAU_G = 1.0                      # s, gravity-direction correction time constant
HIP, SAG = np.arange(12) % 3 == 0, np.arange(12) % 3 != 0     # hip abduction joints; thigh and calf joints (they carry the weight)
RULES = dict(
    tilt_deg=45.0,               # tilt above this: lying on a side or tipped past the point of recovery
    pred_s=0.20, pred_deg=60.0,  # tilt + pred_s * w_h above pred_deg: tipping fast enough to pass 60 deg within about 0.2 s
    e_q_rad=0.40,                # backstop: any joint this far from the angle the controller commands (the largest error of a survived bump is 0.38)
    e_acc_rad=0.15, e_acc_v=1.0, acc_win=3,   # a weight-carrying joint off its command by more than e_acc_rad, moving away at more than
                                              # e_acc_v rad/s and not decelerating (second difference over acc_win samples >= 0)
    feet_min=1, hold_feet_s=0.06,  # at most 'feet_min' feet down for this long
)


class Detector:
    def __init__(self, acc0, rules=None):
        self.r = {**RULES, **(rules or {})}
        self.u = np.asarray(acc0, float) / np.linalg.norm(acc0)
        self.alarm, self.t, self.reason, self.t_alarm = False, 0.0, '', None
        self._low = 0.0
        self._hist = []

    def update(self, gyro, acc, contact, dt, q=None, q_ref=None):
        self.t += dt
        w, f = np.asarray(gyro, float), np.asarray(acc, float)
        self.u = self.u - dt * np.cross(w, self.u)
        s = np.linalg.norm(f) / G
        if abs(s - 1.0) < 0.1:                                   # specific force is gravity alone: trust its direction
            self.u = self.u + dt / TAU_G * (f / np.linalg.norm(f) - self.u)
        self.u /= np.linalg.norm(self.u)
        tilt = np.degrees(np.arccos(np.clip(self.u[2], -1, 1)))
        w_h = float(np.hypot(w[0], w[1]))
        n_down = int(np.sum(contact))
        self._low = self._low + dt if n_down <= self.r['feet_min'] else 0.0
        self.e_vec = np.zeros(12) if q is None or q_ref is None else np.asarray(q) - q_ref
        e_q = float(np.max(np.abs(self.e_vec)))
        self.e_hip, self.e_sag = (float(np.max(np.abs(self.e_vec[a]))) for a in (HIP, SAG))
        self._hist = (self._hist + [self.e_sag])[-2 * self.r['acc_win'] - 1:]
        h, n = self._hist, self.r['acc_win']
        vel = (h[-1] - h[-1 - n]) / (n * dt) if len(h) > n else 0.0
        acc = (h[-1] - 2 * h[-1 - n] + h[-1 - 2 * n]) if len(h) > 2 * n else -1.0
        accel = self.e_sag > self.r['e_acc_rad'] and vel > self.r['e_acc_v'] and acc >= 0.0
        pred = tilt + np.degrees(self.r['pred_s'] * w_h)
        fire = [(tilt > self.r['tilt_deg'], 'tilt'), (pred > self.r['pred_deg'], 'tip-over prediction'),
                (e_q > self.r['e_q_rad'], 'joint tracking lost'), (accel, 'joint error growing'), (self._low >= self.r['hold_feet_s'], 'feet up')]
        why = [n for b, n in fire if b]
        if why and not self.alarm:
            self.alarm, self.reason, self.t_alarm = True, '+'.join(why), self.t
        return dict(tilt=tilt, w_h=w_h, s=s, n_down=n_down, pred=pred, low_s=self._low, e_q=e_q, e_sag=self.e_sag, accel=accel)
