"""MuJoCo scenes of stage 14: the Go2 in a fallen posture, on a slope, next to an obstruction, and the module 15 box mission.

Everything here is a starting condition or a ground-truth label; no controller or detector lives in this file.
  scene(seed, conditions, blocker)       model with IMU sensors and one movable box ('obst0'), friction and payload drawn from seed
  fallen(seed, posture, ...)             the robot dropped in a posture, 12 joints limp, settled at rest
  random_fallen(seed, ...)               random orientation and random joint angles inside the limits, dropped, settled
  tilt_floor(m, d, pitch_deg, roll_deg)  rotate the floor plane about the origin
  place_blocker(m, d, x, y)              move the box next to the robot (it starts 50 m away)
  true_posture(m, d), true_tilt_deg(d)   ground-truth labels used only for scoring
  NAV                                    module 15 box mission: world, start, goal
Seeds mean the same draw as motionlab.perturbed_start (friction scale, then payload)."""
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
import motionlab as ml  # noqa: E402,F401  (puts modules/ on sys.path)
import sim  # noqa: E402
import mujoco  # noqa: E402
from common import axis_angle_R, quat_to_R  # noqa: E402

sys.path.insert(0, str(ROOT / 'modules' / 'm15_navigation'))
import navigation as N  # noqa: E402

Q_LIE = np.tile([0.0, 1.35, -2.65], 4)               # legs folded under the body, the posture the Go2 lies down in
Q_LOWER, Q_UPPER = (0.0, 1.35, -1.8), (0.0, 2.5, -2.65)   # side lying: legs on the floor side and legs on the upper side; with
#   Q_LIE a side drop rolled back to 27 deg of tilt, the folded legs acting as a cradle (probe, 81 leg settings: 17 rest on the side)
ROLL = {'prone': 0.0, 'left': -np.pi / 2, 'right': np.pi / 2, 'inverted': np.pi}   # about the body x axis; 'left' = left side down
STAND_Z, STAND_TILT_DEG = 0.20, 5.0                  # a base above 0.20 m (standing: 0.288 m) and within 5 deg is 'standing'
CONDITIONS = dict(joint_offset_sd_rad=0.05, friction_scale=[0.5, 1.0], payload_kg=[0.0, 1.5], settle_s=3.0, drop_gap_m=0.005)
BLOCKER = (50.0, 0.0, 0.8, 0.2, 0.30)                # (cx, cy, sx, sy, h) of 'obst0' while parked; boxes stand on the floor
NAV = dict(world=N.World(boxes=[(2.0, 0.3, 0.4, 0.6, 0.5)]), start=(0.0, 0.0, 0.0), goal=(4.0, 0.0))   # module 15 validate.py BOXW


def scene(seed, conditions=None, blocker=False):
    """(m, d, cond): module 15 model (IMU gyro and accelerometer at site imu, optional parked box) with every geom's friction
    scaled by k and a payload on the base, both drawn from default_rng(seed) in perturbed_start's order."""
    c = {**CONDITIONS, **(conditions or {})}
    rng = np.random.default_rng(seed)
    m, d = N.build_model(N.World(boxes=[BLOCKER] if blocker else []))
    k, pay = rng.uniform(*c['friction_scale']), rng.uniform(*c['payload_kg'])
    m.geom_friction[:, 0] *= k
    m.body_mass[sim.index(m).base] += pay
    mujoco.mj_setConst(m, d)
    return m, d, dict(seed=int(seed), friction_scale=float(k), payload_kg=float(pay), rng_state=rng)


def tilt_floor(m, d, pitch_deg=0.0, roll_deg=0.0):
    """Floor plane through the origin, rising toward +x by pitch_deg and toward -y by roll_deg: normal = R_x(roll) R_y(-pitch) e_z."""
    R = axis_angle_R([1, 0, 0], np.radians(roll_deg)) @ axis_angle_R([0, 1, 0], -np.radians(pitch_deg))
    mujoco.mju_mat2Quat(m.geom_quat[0], R.ravel())
    mujoco.mj_setConst(m, d)          # mj_forward alone does not refresh the pose of a world-body geom
    mujoco.mj_forward(m, d)


def place_blocker(m, d, x, y):
    """Move the box 'obst0' (see BLOCKER) so that its centre is at (x, y); it keeps its size and stands on the floor."""
    g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'obst0')
    m.geom_pos[g, :2] = (x, y)
    mujoco.mj_forward(m, d)


def _robot_geoms(m):
    return [g for g in range(m.ngeom) if m.geom_bodyid[g] != 0 and m.geom_contype[g] != 0]


def lowest_gap(m, d):
    """Smallest distance from any robot collision geom to the floor plane (mj_geomDistance), m."""
    fromto = np.zeros(6)
    return min(mujoco.mj_geomDistance(m, d, g, 0, 1.0, fromto) for g in _robot_geoms(m))


def drop(m, d, R, q, yaw=0.0, xy=(0.0, 0.0), gap=0.005, settle_s=3.0, v_rest=0.02):
    """Base orientation R_z(yaw) R, joints q, moved straight down until the lowest geom is `gap` above the floor, then simulated
    with zero torques for up to settle_s until base speed < v_rest m/s and angular speed < 10 v_rest rad/s for 0.3 s."""
    mujoco.mj_resetData(m, d)
    d.qpos[:3] = (xy[0], xy[1], 0.8)
    d.qpos[sim.index(m).qpos] = q
    mujoco.mju_mat2Quat(d.qpos[3:7], (axis_angle_R([0, 0, 1], yaw) @ R).ravel())
    mujoco.mj_forward(m, d)
    d.qpos[2] -= lowest_gap(m, d) - gap
    mujoco.mj_forward(m, d)
    still = 0
    for _ in range(round(settle_s / m.opt.timestep)):
        mujoco.mj_step(m, d)
        v, w = sim.base_velocity(d)
        still = still + 1 if (np.linalg.norm(v) < v_rest and np.linalg.norm(w) < 10 * v_rest) else 0
        if still * m.opt.timestep >= 0.3:
            break
    return still * m.opt.timestep >= 0.3


def q_posture(posture):
    """Joint angles the robot is dropped with: Q_LIE, or for a side the two legs on the floor side and the two on the upper side."""
    if posture not in ('left', 'right'):
        return Q_LIE
    low = (0, 2) if posture == 'left' else (1, 3)        # FL RL, or FR RR
    return np.concatenate([Q_LOWER if i in low else Q_UPPER for i in range(4)])


def fallen(seed, posture, conditions=None, blocker=False):
    """(m, d, cond) with the robot lying in `posture` (prone, left, right, inverted) at rest, joints limp around Q_LIE + N(0, sd);
    heading drawn uniformly. Redraws (up to 8) until it rests in `posture`; cond['rested'] and cond['attempts'] report it."""
    m, d, cond = scene(seed, conditions, blocker)
    c = {**CONDITIONS, **(conditions or {})}
    rng = cond.pop('rng_state')
    for attempt in range(1, 9):                          # a side drop sometimes rolls over: redraw (same rng, so deterministic)
        q = np.clip(q_posture(posture) + rng.normal(0, c['joint_offset_sd_rad'], 12), *_limits(m))
        yaw = rng.uniform(-np.pi, np.pi)
        rested = drop(m, d, axis_angle_R([1, 0, 0], ROLL[posture]), q, yaw, gap=c['drop_gap_m'], settle_s=c['settle_s'])
        if rested and true_posture(d) == posture:
            break
    cond.update(posture=posture, yaw=float(yaw), q0=q.tolist(), rested=rested, attempts=attempt)
    return m, d, cond


def random_fallen(seed, conditions=None, blocker=False, shrink=0.9):
    """As fallen(), but a uniformly random orientation (normal quaternion) and joint angles uniform inside shrink x the range."""
    m, d, cond = scene(seed, conditions, blocker)
    c = {**CONDITIONS, **(conditions or {})}
    rng = cond.pop('rng_state')
    lo, hi = _limits(m); mid, half = (lo + hi) / 2, shrink * (hi - lo) / 2
    q = rng.uniform(mid - half, mid + half)
    quat = rng.normal(size=4); quat /= np.linalg.norm(quat)
    R = quat_to_R(quat)
    cond.update(q0=q.tolist(), quat0=quat.tolist(),
                rested=drop(m, d, R, q, 0.0, gap=c['drop_gap_m'], settle_s=c['settle_s']))
    return m, d, cond


def _limits(m):
    return m.jnt_range[1:, 0].copy(), m.jnt_range[1:, 1].copy()


# ---- ground truth, for scoring only -------------------------------------------------------------------------------------------

def true_tilt_deg(d):
    """Angle between the body z axis and world up, 0 to 180 deg."""
    return float(np.degrees(np.arccos(np.clip(quat_to_R(d.qpos[3:7])[2, 2], -1, 1))))


def true_posture(d):
    """standing, prone, left, right or inverted from the base pose alone. Boundaries at 45 deg of the body z axis from up
    (upright) or from down (inverted); in between the sign of the world height of the body y axis picks the side
    (body +y up means the left side is up, so the robot lies on its right)."""
    R = quat_to_R(d.qpos[3:7])
    if R[2, 2] > np.cos(np.pi / 4):
        return 'standing' if (d.qpos[2] >= STAND_Z and true_tilt_deg(d) <= STAND_TILT_DEG) else 'prone'
    if R[2, 2] < -np.cos(np.pi / 4):
        return 'inverted'
    return 'right' if R[2, 1] > 0 else 'left'
