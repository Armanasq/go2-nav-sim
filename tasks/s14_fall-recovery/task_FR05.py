"""FR05 classify the resting posture of a fallen Go2: standing, prone (belly down), left side, right side, inverted (back down).

The classifier reads what the robot has on board: gyro and accelerometer samples of module 06 / 15's noise model and the 12
encoder angles. It never reads d.qpos[:7]; ground truth (scenes.true_posture) is used only to score.
  PostureClassifier.update(gyro, acc, q) -> label or None   online, 250 Hz; None while the robot is moving
  classify(f, F, r_imu)                  -> label, details  pure function of a mean accelerometer sample and the foot positions
run(args) evaluates on args.entry (tuning or held-out seeds); `python task_FR05.py --split tuning|heldout [--video]` runs it
without the stage runner (acceptance entry ENTRY below, lock in FR05.lock.json)."""
import argparse
import collections
import datetime
import hashlib
import json
import pathlib
import subprocess
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(HERE))
import scenes as S  # noqa: E402  (puts skills/, modules/ and module 15 on sys.path)
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import mujoco  # noqa: E402
import estimation as E11  # noqa: E402   module 11 Legs: foot positions in the IMU frame
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from common import axis_angle_R, quat_to_R  # noqa: E402

N = S.N
G = 9.81
CLASSES = ('standing', 'prone', 'left', 'right', 'inverted')
FALLS = CLASSES[1:]
COS45 = np.cos(np.pi / 4)
RATE_HZ, WIN_S = 250, 0.30            # IMU rate, and the window over which the robot must be still before a label is given
W_STILL, A_TOL, DISP_DEG, HOLD_S = 0.10, 0.5, 1.0, 0.25   # gyro norm (rad/s), |accel norm - g| (m/s^2), direction spread (deg) inside the window
HORIZON_S, B_TILT_DEG = 5.0, 0.58     # s a committed label should hold; deg of tilt per 0.1 m/s^2 of accelerometer bias
W_MOVE = 0.2                          # rad/s, gyro norm at which the body counts as moving (the rest definition of scenes.true_posture checks)
Q_SETTLE_S = 1.0                      # s of quiet required after the last motion before a label other than prone is committed (roll-offs start within 0.6 s of the first quiet window)
STAND_H = 0.20                        # m, base height above the floor that separates standing from lying (standing is 0.288 m)
T_RUN, T_TUMBLE = 1.0, 4.0            # s of sensor stream at rest, s of stream after a drop
GAP_TUMBLE = 0.30                     # m, drop height of the tumble set
PLANE_TOL_DEG, PLANE_RMS_M = 3.0, 0.01  # foot-plane tilt is used for the standing cut when the plane normal is within 3 deg of the accelerometer up (3.5 sigma of the two-axis bias error, 0.82 deg) and the four foot centres lie within 1 cm rms of a plane
PLANE_UB_DEG = 0.21                   # deg added to the foot-plane tilt before the 5 deg standing cut: its mean error against the true tilt (0.067) + 2 sd (2 x 0.069), seeds 3000 to 3799 -> a fall is not called standing on a tie
SEED_STEP = 5000                      # tumble drops k = 0, 1, 2 use seed + k * SEED_STEP (a different draw per k, same split)

ENTRY = {
    'title': 'Classify prone, side and inverted postures',
    'checks': {
        'accuracy': {'min': 0.98},
        'fall_confusions': {'equals': 0},
        'fall_called_standing': {'equals': 0},
        'min_class_recall': {'min': 0.9},
        'min_gravity_margin_deg': {'min': 20.0},
        'max_latency_s': {'max': 0.45},
        'tumble_accuracy': {'min': 0.95},
        'tumble_premature': {'equals': 0},
        'tumble_unrested': {'max': 1},
        'accel_only_cannot_separate_standing': {'equals': True},
    },
    'tuning_seeds': [0, 1, 2],
    'heldout_seeds': [1000, 1001, 1002, 1003, 1004, 1005, 1006, 1007, 1008, 1009],
    'conditions': dict(S.CONDITIONS),
    'basis': 'Specific force at rest f = R^T (0, 0, g) = g u, so the accelerometer returns the world up axis in body axes, '
             'u = f / |f|. The classes are cones of the body z axis about up and down (45 deg half angle, scenes.true_posture) '
             'and the sign of u_y on the sides. The per-axis accelerometer bias sd is 0.1 m/s^2 (module 15 B0_SD), 0.6 deg of '
             'tilt, so a pose more than 20 deg from a cone boundary cannot be misread: the three fallen postures lie 39 to 45 '
             'deg from the nearest boundary. Accuracy 0.98 = at most one error in 50 trials (10 seeds x 5 classes); the two '
             'confusion counts must be 0 because the recovery for each fallen posture is different and a fall labelled standing '
             'would be left lying. Standing and prone both give u_z ~ 1, so they are separated by the foot height from the '
             'encoders (0.288 m standing, 0.077 m prone, threshold 0.20 m); accel_only_cannot_separate_standing records that '
             'the accelerometer alone makes the standing-to-prone separation impossible (all standing trials read upright). '
             'Latency 0.45 s = the 0.30 s still window + 0.15 s of the 1.0 s stream before the first update that satisfies it '
             'at 250 Hz. Tumble set: 3 drops per seed from 0.30 m with random orientation and joint angles; the label must '
             'not be committed before the robot has come to rest in a different posture (premature = 0) and at most one drop '
             'per split may fail to come to rest in 4 s.',
}


# ---- the classifier ------------------------------------------------------------------------------------------------------

def classify(f, F, r_imu):
    """Posture from the mean accelerometer sample f (3,), m/s^2, and the foot centres F (4, 3) in the IMU frame (module 11 Legs).
    At rest f = g u with u the world up axis in body axes. Returns (label, details); details has the gravity angle
    `tilt_deg` (body z axis to up), `margin_deg` (to the nearest 45 / 135 deg cone boundary), `height_m` (base above the floor
    from the lowest foot), `stand_tilt_deg` (the tilt the 5 deg standing cut reads: with four feet down on a plane whose normal is
    within PLANE_TOL_DEG of u and within PLANE_RMS_M of the centres, the plane's tilt from the encoders plus PLANE_UB_DEG, which has
    no accelerometer bias; otherwise `tilt_deg`) and the up vector u."""
    u = np.asarray(f, float) / np.linalg.norm(f)
    tilt = np.degrees(np.arccos(np.clip(u[2], -1, 1)))
    P = np.asarray(F) + r_imu
    h = float(np.max(-P @ u)) + sim.FOOT_RADIUS                                  # base origin above the lowest foot sole
    stand_tilt = tilt                                                            # tilt used for the standing cut (below)
    if u[2] > COS45 and h >= STAND_H:                                            # four feet down: their plane is the floor
        _, sv, vt = np.linalg.svd(P - P.mean(0))
        rms, n = sv[-1] / 2, vt[-1] * (1 if vt[-1] @ u > 0 else -1)              # rms distance of the 4 centres from the plane (s / sqrt 4); normal toward up
        if rms <= PLANE_RMS_M and np.degrees(np.arccos(np.clip(n @ u, -1, 1))) <= PLANE_TOL_DEG:
            stand_tilt = float(np.degrees(np.arccos(np.clip(n[2], -1, 1)))) + PLANE_UB_DEG   # no accelerometer bias in it (0.10 deg rms against 0.64); upper bound of the tilt
    if u[2] > COS45:
        label = 'standing' if (h >= STAND_H and stand_tilt <= S.STAND_TILT_DEG) else 'prone'
    elif u[2] < -COS45:
        label = 'inverted'
    else:
        label = 'right' if u[1] > 0 else 'left'            # body +y up: the left side is up, the robot lies on its right
    return label, dict(u=u, tilt_deg=float(tilt), stand_tilt_deg=float(stand_tilt),
                       margin_deg=float(min(abs(tilt - 45), abs(tilt - 135))), height_m=h)


class PostureClassifier:
    """Online posture from the IMU and the encoders, in two tiers. `estimate` is the class of the body now. It is given while the body is
    at rest (`still`: gyro norm < W_STILL, |accel norm - g| < A_TOL, every accel direction within DISP_DEG of the window mean) or
    `calm`: the body rattles on its contacts or settles its legs (gyro norm < W_MOVE, so the accel direction spreads by more than
    DISP_DEG) but is lying with a class that does not depend on the standing cut (not standing, not prone at base height >= STAND_H)
    and every sample of the window is inside the class cone, margin >= spread + 3 bias sigmas.
    `rate` is the fitted turn rate of the accelerometer direction over the window (rad/s, bias cancels). `label` is the committed
    posture, the one a recovery acts on: it needs the estimate, gyro norm < W_STILL, Q_SETTLE_S of quiet since the gyro last read W_MOVE
    (a body that has just stopped can still roll off its last contact; not asked of prone, a belly-down rest does not roll off) and a
    rest farther from the nearest cone boundary than three bias sigmas plus the drift at the measured turn rate over HORIZON_S.
    Both are withdrawn once the rest has been lost for HOLD_S and the latest 40 ms of samples put the body in another class; a
    committed label is also withdrawn when the estimate changes class. update() returns the committed label."""

    def __init__(self, m, rate=RATE_HZ, win_s=WIN_S):
        self.legs = E11.Legs(m)
        self.n = round(win_s * rate)
        self.buf = collections.deque(maxlen=self.n)
        self.t = 0.0; self.dt = 1.0 / rate
        self.label, self.info, self.estimate, self.still, self.calm, self.off, self.rate = None, None, None, False, False, 0, 0.0
        self.t_moved = None                            # last time the window's gyro norm reached W_MOVE (None: never since the window filled)

    def update(self, gyro, acc, q):
        self.t += self.dt
        self.buf.append((np.asarray(gyro, float), np.asarray(acc, float), np.asarray(q, float)))
        if len(self.buf) < self.n:
            self.still = self.calm = False
            return None
        g, a, qs = (np.array(x) for x in zip(*self.buf))
        fbar = a.mean(0)
        ang = np.degrees(np.arccos(np.clip((a @ fbar) / (np.linalg.norm(a, axis=1) * np.linalg.norm(fbar)), -1, 1)))
        u = a / np.linalg.norm(a, axis=1, keepdims=True)
        tau = (np.arange(self.n) - (self.n - 1) / 2) * self.dt
        self.rate = float(np.linalg.norm(tau @ (u - u.mean(0)) / (tau @ tau)))     # least-squares slope of u, rad/s; sensor bias cancels
        gmax = np.linalg.norm(g, axis=1).max()
        self.still = bool(gmax < W_STILL and np.abs(np.linalg.norm(a, axis=1) - G).max() < A_TOL and ang.max() < DISP_DEG)
        F = lab = info = None
        self.calm = False
        if not self.still and gmax < W_MOVE:
            # A body that is lying clearly (not on the standing / prone cut) can rattle on its contacts or settle its legs and still
            # have an unambiguous class: every sample of the window is inside the cone of the window mean.
            F, _, _ = self.legs(qs.mean(0))
            lab, info = classify(fbar, F, self.legs.r_imu)
            self.calm = bool(lab != 'standing' and not (lab == 'prone' and info['height_m'] >= STAND_H)
                             and info['margin_deg'] >= ang.max() + 3 * B_TILT_DEG)
        rest = self.still or self.calm
        self.off = 0 if rest else self.off + 1
        if np.linalg.norm(g, axis=1).max() >= W_MOVE:
            self.t_moved = self.t
        if not rest:
            if self.estimate is not None and self.off * self.dt > HOLD_S:           # an estimate survives a noisy window, not a quarter second of motion
                F, _, _ = self.legs(qs[-10:].mean(0))                              # withdrawn when the latest 40 ms put the body in another class,
                if classify(a[-10:].mean(0), F, self.legs.r_imu)[0] != self.estimate:   # not on contact vibration or a slow turn inside the class
                    self.estimate = self.label = self.info = None
            return self.label
        if lab is None:
            F, _, _ = self.legs(qs.mean(0))
            lab, info = classify(fbar, F, self.legs.r_imu)
        self.estimate = lab
        quiet = self.t_moved is None or self.t - self.t_moved >= Q_SETTLE_S or self.estimate == 'prone'   # belly down is a stable rest: roll-offs are side and back contacts (0 of 1487 early prone labels changed class)
        if quiet and gmax < W_STILL and info['margin_deg'] >= 3 * B_TILT_DEG + np.degrees(self.rate) * HORIZON_S:
            self.label, self.info = self.estimate, info
        elif self.label != self.estimate:
            self.label = self.info = None
        return self.label


# ---- trials --------------------------------------------------------------------------------------------------------------

def stream(m, d, seed, duration, clf=None, torque=None, on_step=None, rest_s=0.3):
    """Step the physics with torque(m, d) (None = limp, zero torque), feed module 15's sensor models (IMU 250 Hz, encoders) to
    clf and log. Returns a dict: t_commit (first label), first, final, trace (t, tilt, still, label index), t_rest (start of the
    last still-stretch of the true base motion that lasted rest_s, or None), rested."""
    prop = N.Proprioception(m, seed + 777)
    idx = sim.index(m)
    clf = clf or PostureClassifier(m)
    lo, hi = m.actuator_ctrlrange.T
    first = t_commit = None
    trace, still_n, t_rest, t0 = [], 0, None, d.time
    for k in range(round(duration / m.opt.timestep)):
        if torque is not None:
            d.ctrl[idx.act] = np.clip(torque(m, d), lo[idx.act], hi[idx.act])
        mujoco.mj_step(m, d)
        prop.physics_step(m, d)
        v, w = sim.base_velocity(d)
        still_n = still_n + 1 if (np.linalg.norm(v) < 0.02 and np.linalg.norm(w) < 0.2) else 0
        if still_n * m.opt.timestep >= rest_s and t_rest is None:
            t_rest = d.time - t0 - still_n * m.opt.timestep
        if still_n == 0:
            t_rest = None
        if k % 2 == 1:
            gy, ac, q, _, _ = prop.read()
            lab = clf.update(gy, ac, q)
            u = ac / np.linalg.norm(ac)
            trace.append((d.time - t0, float(np.degrees(np.arccos(np.clip(u[2], -1, 1)))), clf.still,
                          -1 if lab is None else CLASSES.index(lab)))
            if lab is not None and first is None:
                first, t_commit = lab, d.time - t0
            if on_step is not None:
                on_step(m, d, clf, lab, ac)
    return dict(first=first, final=clf.estimate, committed=clf.label, t_commit=t_commit, t_rest=t_rest, rested=bool(t_rest is not None),
                trace=np.array(trace), info=clf.info)


def standing_scene(seed, conditions=None):
    """The Go2 standing under joint PD with offsets drawn from the seed; the scene model carries the IMU sensors."""
    m, d, cond = S.scene(seed, conditions)
    c = {**S.CONDITIONS, **(conditions or {})}
    rng = cond.pop('rng_state')
    q0 = sim.Q_STAND + rng.normal(0, c['joint_offset_sd_rad'], 12)
    sim.place_on_ground(m, d, q0)
    ctrl = sim.joint_pd(m, q0)
    sim.run(m, d, ctrl, 1.0)
    return m, d, cond, ctrl


# Side lying. scenes.fallen's side drops (Q_LOWER, Q_UPPER) come to rest for 0.3 s and then roll onto the back within 1.5 s (probe, seeds
# 0 and 1, both sides), so they are not a rest posture. A 160-setting search with 6 friction / payload / joint-offset draws each found
# these two settings at 6 of 6 and, over seeds 0-19 and 5 s, at the counts printed in notes/FR05.md.
Q_LOW_SIDE, Q_UP_SIDE = np.array([0.08, 1.68, -1.88]), np.array([0.82, 1.06, -1.34])


def side_fallen(seed, posture, conditions=None):
    """(m, d, cond) like scenes.fallen for 'left' / 'right', with legs that keep the robot on its side. Mirror image: the hip
    abduction angles change sign for the right side; the floor-side legs are FL RL (left) or FR RR (right)."""
    m, d, cond = S.scene(seed, conditions)
    c = {**S.CONDITIONS, **(conditions or {})}
    rng = cond.pop('rng_state')
    sgn = np.array([1.0, 1, 1]) if posture == 'left' else np.array([-1.0, 1, 1])
    low = (0, 2) if posture == 'left' else (1, 3)
    q = np.clip(np.concatenate([(Q_LOW_SIDE if i in low else Q_UP_SIDE) * sgn for i in range(4)]) + rng.normal(0, c['joint_offset_sd_rad'], 12),
                *S._limits(m))
    yaw = rng.uniform(-np.pi, np.pi)
    rested = S.drop(m, d, axis_angle_R([1, 0, 0], S.ROLL[posture]), q, yaw, gap=c['drop_gap_m'], settle_s=c['settle_s'])
    cond.update(posture=posture, yaw=float(yaw), q0=q.tolist(), rested=rested, attempts=1)
    return m, d, cond


def at_rest_trial(seed, posture, conditions):
    """One trial of the main set: `posture` in CLASSES, robot at rest, T_RUN s of sensor stream."""
    if posture == 'standing':
        m, d, cond, ctrl = standing_scene(seed, conditions)
        torque = ctrl
    else:
        m, d, cond = (side_fallen if posture in ('left', 'right') else S.fallen)(seed, posture, conditions); torque = None
    r = stream(m, d, seed, T_RUN, torque=torque)
    r.update(truth=S.true_posture(d), intended=posture, seed=seed, tilt_true=S.true_tilt_deg(d), z_true=float(d.qpos[2]))
    if posture != 'standing':
        r['attempts'] = cond['attempts']
    return r, (m, d)


def tumble_trial(seed, k, conditions):
    """Random orientation and joint angles dropped from GAP_TUMBLE, zero torque, T_TUMBLE s of stream."""
    m, d, cond = S.random_fallen(seed + k * SEED_STEP, {**(conditions or {}), 'drop_gap_m': GAP_TUMBLE, 'settle_s': 0.0})
    r = stream(m, d, seed + k * SEED_STEP, T_TUMBLE)
    r.update(truth=S.true_posture(d), seed=seed + k * SEED_STEP, tilt_true=S.true_tilt_deg(d), z_true=float(d.qpos[2]))
    return r, (m, d)


def accel_only(u):
    """What the accelerometer alone says: the cone label with no encoders. Standing and prone cannot be told apart."""
    return 'upright' if u[2] > COS45 else 'inverted' if u[2] < -COS45 else 'right' if u[1] > 0 else 'left'


# ---- evaluation ----------------------------------------------------------------------------------------------------------

def confusion(rows, key='final'):
    M = np.zeros((5, 5), int)
    for r in rows:
        M[CLASSES.index(r['truth']), CLASSES.index(r[key]) if r[key] in CLASSES else 0] += 1
    return M


def measure(seeds, conditions):
    main, tumble, logs = [], [], {}
    for s in seeds:
        for p in CLASSES:
            r, _ = at_rest_trial(s, p, conditions)
            main.append(r)
        for k in range(3):
            r, _ = tumble_trial(s, k, conditions)
            tumble.append(r)
    ok = [r for r in main if r['final'] == r['truth']]
    M = confusion(main)
    recall = M.diagonal() / np.maximum(M.sum(1), 1)
    fall_conf = sum(1 for r in main if r['truth'] in FALLS and r['final'] in FALLS and r['final'] != r['truth'])
    called_standing = sum(1 for r in main if r['truth'] in FALLS and r['final'] == 'standing') \
        + sum(1 for r in main if r['truth'] in FALLS and r['final'] is None)
    margins = [r['info']['margin_deg'] for r in main if r['info'] and r['truth'] != 'standing']
    lat = [r['t_commit'] - (r['t_rest'] or 0.0) for r in main if r['t_commit'] is not None] + \
          [T_RUN] * sum(1 for r in main if r['t_commit'] is None)
    settled = [r for r in tumble if r['rested']]
    t_acc = np.mean([r['final'] == r['truth'] for r in settled]) if settled else 0.0
    prem = sum(1 for r in settled if r['first'] is not None and r['first'] != r['truth'])
    acc_only_upright = all(accel_only(r['info']['u']) == 'upright' for r in main if r['truth'] in ('standing', 'prone') and r['info'])
    meas = dict(accuracy=float(len(ok) / len(main)), n_trials=len(main), fall_confusions=int(fall_conf),
                fall_called_standing=int(called_standing), min_class_recall=float(recall.min()),
                recall={c: float(x) for c, x in zip(CLASSES, recall)},
                min_gravity_margin_deg=float(min(margins)), max_latency_s=float(max(lat)),
                tumble_accuracy=float(t_acc), tumble_premature=int(prem), tumble_unrested=int(len(tumble) - len(settled)),
                tumble_n=len(tumble), accel_only_cannot_separate_standing=bool(acc_only_upright),
                intended_not_reached=int(sum(1 for r in main if r['truth'] != r['intended'])))
    return meas, main, tumble, M


# ---- figure and video ----------------------------------------------------------------------------------------------------

def figure(main, tumble, M, path):
    colors = dict(standing=fs.C['good'], prone=fs.C['est'], left=fs.C['plan'], right=fs.C['est2'], inverted=fs.C['bad'])
    fig, ax = plt.subplots(1, 3, figsize=(12, 3.7), gridspec_kw=dict(width_ratios=[1, 1.15, 1.3]))
    ax[0].imshow(M, cmap='Blues', vmin=0, vmax=max(M.max(), 1)); ax[0].grid(False)
    for i in range(5):
        for j in range(5):
            ax[0].text(j, i, M[i, j], ha='center', va='center', color='white' if M[i, j] > M.max() / 2 else fs.C['ink'])
    ax[0].set_xticks(range(5), CLASSES, rotation=30); ax[0].set_yticks(range(5), CLASSES)
    ax[0].set(xlabel='classified as', ylabel='true posture (scoring only)', title='confusion, robot at rest')
    for c in CLASSES:
        pts = np.array([r['info']['u'] for r in main if r['truth'] == c and r['info']])
        ax[1].scatter(pts[:, 1], pts[:, 2], s=14, color=colors[c], label=c)
    for y in (COS45, -COS45):
        ax[1].axhline(y, color=fs.C['muted'], lw=0.8, ls='--')
    ax[1].text(-1.0, 0.0, 'side: sign of $u_y$', color=fs.C['muted'], fontsize=8, va='center')
    ax[1].set(xlabel='$u_y$ (body y axis along up)', ylabel='$u_z$ (body z axis along up)', xlim=(-1.1, 1.1), ylim=(-1.1, 1.1),
              title='accelerometer up vector'); ax[1].legend(loc='center right', fontsize=7.5)
    r = next((x for x in tumble if x['rested'] and x['first'] is not None and len(x['trace']) and x['trace'][:, 1].max() > 20), None)
    if r is not None:
        tr = r['trace']
        ax[2].plot(tr[:, 0], tr[:, 1], color=fs.C['gt'], lw=1.0, label='tilt from accelerometer')
        ax[2].fill_between(tr[:, 0], 0, 180, where=tr[:, 2].astype(bool), color=fs.C['good'], alpha=0.15, label='rest gate open')
        ax[2].axvline(r['t_commit'], color=fs.C['est'], lw=1.2, label=f'label given: {r["first"]}')
        if r['t_rest'] is not None:
            ax[2].axvline(r['t_rest'], color=fs.C['bad'], lw=1.0, ls=':', label='true rest begins')
        ax[2].set(xlabel='time after release (s)', ylabel='angle of body z from up (deg)', ylim=(0, 185),
                  title=f'one drop from {GAP_TUMBLE:.2f} m, seed {r["seed"]}'); ax[2].legend(loc='center right', fontsize=7.5)
    fs.save(fig, path)


def record_video(path, seed, conditions):
    """Four drops (prone, left, right, inverted) from 0.25 m, 4.5 s each, 960 x 540, with the classifier state written on the frame."""
    from PIL import Image, ImageDraw, ImageFont
    import matplotlib
    font = lambda s: ImageFont.truetype(str(pathlib.Path(matplotlib.get_data_path()) / 'fonts/ttf/DejaVuSans.ttf'), s)  # noqa: E731
    proc, fps, T = None, 30, 4.5
    for i, post in enumerate(('prone', 'left', 'right', 'inverted')):
        m, d, cond = S.scene(seed, conditions)
        rng = cond['rng_state']
        q = np.clip(S.q_posture(post) + rng.normal(0, 0.05, 12), *S._limits(m)); yaw = rng.uniform(-np.pi, np.pi)
        S.drop(m, d, axis_angle_R([1, 0, 0], S.ROLL[post]), q, yaw, gap=0.25, settle_s=0.0)
        rec = sim.Recorder(m, None, 960, 540, distance=1.1, azimuth=150, elevation=-18, contacts=False)
        if not rec.ok:
            raise RuntimeError('no renderer')
        if proc is None:
            path.parent.mkdir(parents=True, exist_ok=True)
            proc = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', '960x540',
                                     '-r', str(fps), '-i', '-', '-c:v', 'libx264', '-preset', 'medium', '-crf', '24',
                                     '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(path)], stdin=subprocess.PIPE)
        nxt = [0]

        def frame(m, d, clf, lab, ac, _i=i, _p=post):
            if d.time + 1e-9 < nxt[0] / fps:
                return
            nxt[0] += 1
            img = Image.fromarray(rec.render(d)); dr = ImageDraw.Draw(img)
            u = ac / np.linalg.norm(ac)
            dr.rectangle([0, 0, 960, 86], fill=(255, 255, 255))
            dr.text((14, 8), f'drop {_i + 1} of 4   t = {d.time:4.2f} s', fill=(31, 35, 40), font=font(17))
            dr.text((14, 34), f'accelerometer up vector u = ({u[0]:+.2f}, {u[1]:+.2f}, {u[2]:+.2f})   |f| = {np.linalg.norm(ac):5.2f} m/s^2',
                    fill=(91, 99, 110), font=font(15))
            state = 'moving: no label' if lab is None else f'at rest: {lab.upper()}'
            dr.text((14, 58), state, fill=(27, 127, 71) if lab else (184, 53, 45), font=font(19))
            proc.stdin.write(np.asarray(img).tobytes())
        stream(m, d, seed, T, on_step=frame)
        rec.renderer.close()
    proc.stdin.close(); proc.wait()
    return path


# ---- the run and the stand-alone runner ----------------------------------------------------------------------------------

MEASURED = ('accuracy', 'n_trials', 'fall_confusions', 'fall_called_standing', 'min_class_recall', 'recall', 'min_gravity_margin_deg', 'max_latency_s', 'tumble_accuracy', 'tumble_premature', 'tumble_unrested', 'tumble_n', 'accel_only_cannot_separate_standing', 'intended_not_reached')   # keys of run(args)["measured"]; tests/test_stage.py checks the acceptance entry against them


def run(args):
    entry = args.entry
    seeds = entry[f'{args.split}_seeds']
    meas, main, tumble, M = measure(seeds, entry['conditions'])
    name = 'FR05_posture_classification' + ('' if args.split == 'heldout' else '_tuning')
    figure(main, tumble, M, args.figures / name)
    outputs = [f'figures/{name}.png']
    if args.video:
        v = args.media / 'FR05_posture_classification.mp4'
        record_video(v, seeds[0], entry['conditions'])
        outputs.append(f'media/{v.name}')
    per = lambda rows: [dict(seed=r['seed'], truth=r['truth'], intended=r.get('intended'), first=r['first'], final=r['final'],  # noqa: E731
                             t_commit=r['t_commit'], t_rest=r['t_rest'],
                             tilt_deg=None if not r['info'] else r['info']['tilt_deg'],
                             margin_deg=None if not r['info'] else r['info']['margin_deg'],
                             height_m=None if not r['info'] else r['info']['height_m']) for r in rows]
    return dict(measured=meas, per_seed=per(main), outputs=outputs, confusion=M.tolist(), classes=list(CLASSES),
                tumble=per(tumble))


def hash_entry(entry):
    keep = {k: entry.get(k) for k in ('checks', 'tuning_seeds', 'heldout_seeds', 'conditions')}
    keep['task_sha256'] = hashlib.sha256(pathlib.Path(__file__).read_bytes()).hexdigest()
    return hashlib.sha256(json.dumps(keep, sort_keys=True).encode()).hexdigest()[:16]     # same recipe as motionlab.protocol


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--split', choices=('tuning', 'heldout'), default='tuning')
    ap.add_argument('--video', action='store_true')
    a = ap.parse_args()
    ml.protocol._seeds(ENTRY)
    h = None
    lockf = HERE / 'FR05.lock.json'
    if a.split == 'heldout':
        h = hash_entry(ENTRY)
        lock = json.loads(lockf.read_text()) if lockf.exists() else {}
        if lock and lock['hash'] != h:
            sys.exit(f'FR05 changed after the held-out run frozen as {lock["hash"]} (now {h}); log the change before re-running')
        lockf.write_text(json.dumps(dict(hash=h, frozen=lock.get('frozen', datetime.datetime.now().isoformat(timespec='seconds'))),
                                    indent=1) + '\n')
    args = argparse.Namespace(id='FR05', split=a.split, video=a.video, entry=ENTRY, figures=HERE / 'figures', media=HERE / 'media')
    import time
    t0 = time.time()
    out = run(args)
    checks, ok = ml.judge(ENTRY['checks'], out['measured'])
    st = ('verified' if ok else 'failed') if a.split == 'heldout' else ('tuning-pass' if ok else 'tuning-fail')
    res = dict(id='FR05', stage=HERE.name, title=ENTRY['title'], split=a.split, status=st, checks=checks, measured=out['measured'],
               seeds=ENTRY[f'{a.split}_seeds'], acceptance_hash=h, outputs=out['outputs'], per_seed=out['per_seed'],
               details={k: v for k, v in out.items() if k not in ('measured', 'per_seed', 'outputs')},
               command=f'python {HERE.name}/task_FR05.py --split {a.split}', mujoco=mujoco.__version__,
               wall_s=round(time.time() - t0, 1), date=datetime.date.today().isoformat())
    (HERE / 'results').mkdir(exist_ok=True)
    (HERE / 'results' / ('FR05.json' if a.split == 'heldout' else 'FR05-tuning.json')).write_text(
        json.dumps(res, indent=1, default=float) + '\n')
    print('FR05', st, json.dumps({k: (round(v['value'], 4) if isinstance(v['value'], float) else v['value'])
                                  for k, v in checks.items()}), flush=True)
