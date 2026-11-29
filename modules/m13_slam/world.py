"""Simulated data for module 13: the arena of the recorded bags rebuilt in MuJoCo, a closed route through it, a 2-D lidar cast
with mj_multiRay and a leg-odometry noise model.

arena_model()   Go2 scene + the arena's walls, boxes and pillars, read from make_arena.py (the generator of arena.pgm), so the
                MuJoCo world, the Gazebo world and the truth map come from one obstacle list. World frame = arena frame.
route()         the closed loop the robot walks: A, south wall, east wall, north of the blue pillar, west wall, back past A.
pose_robot()    kinematic pose of the Go2 (base on the route, legs in a trot pattern through m04's closed-form IK).
lidar()         one horizontal scan: 900 beams over 360 deg (the bag's /scan has 901 at 0.4 deg), Gaussian range noise.
leg_odometry()  per-scan odometry increments from the true ones with a scale error, a yaw-rate bias and white noise.
The robot is posed, not simulated: this module is about mapping, and the bags (w1..w3) carry the real walking effects."""
import math
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / 'src/go2_nav_sim/scripts'))
import sim  # noqa: E402  (sets MUJOCO_GL before mujoco)
import mujoco  # noqa: E402
import make_arena as MA  # noqa: E402
from common import require_model  # noqa: E402
from m04_kinematics.kinematics import Leg  # noqa: E402

ARENA_GROUP = 1                                   # geom group of the arena; floor is group 0, robot geoms 2 and 3
LIDAR_Z = 0.10                                    # lidar origin above the base origin, m (chosen; the scan plane clears the 0.45 m boxes)
N_BEAMS = 900


def arena_model():
    """(m, d) with the arena as static geoms (no collisions: the robot is posed) and an offscreen buffer of 1280x720."""
    s = mujoco.MjSpec.from_file(require_model(scene=True))
    grey, wood, brick = [0.80, 0.80, 0.78, 1], [0.62, 0.47, 0.30, 1], [0.60, 0.30, 0.25, 1]
    for i, (x, y, sx, sy) in enumerate(MA.WALLS):
        s.worldbody.add_geom(name=f'wall{i}', type=mujoco.mjtGeom.mjGEOM_BOX, pos=[x, y, MA.WALL_H / 2],
                             size=[sx / 2, sy / 2, MA.WALL_H / 2], group=ARENA_GROUP, contype=0, conaffinity=0, rgba=grey)
    for i, (x, y, sx, sy, h, mat) in enumerate(MA.BOXES):
        s.worldbody.add_geom(name=f'box{i}', type=mujoco.mjtGeom.mjGEOM_BOX, pos=[x, y, h / 2], size=[sx / 2, sy / 2, h / 2],
                             group=ARENA_GROUP, contype=0, conaffinity=0, rgba=wood if mat == 'WoodPallet' else brick)
    for i, (x, y, r, h, mat) in enumerate(MA.CYLS):
        s.worldbody.add_geom(name=f'pillar{i}', type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=[x, y, h / 2], size=[r, h / 2, 0],
                             group=ARENA_GROUP, contype=0, conaffinity=0,
                             rgba=[0.2, 0.35, 0.8, 1] if mat == 'Blue' else [0.9, 0.5, 0.15, 1])
    m = s.compile()
    m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    d = mujoco.MjData(m); mujoco.mj_forward(m, d)      # static geom poses exist only after a forward pass
    return m, d


# Waypoints of the loop (world frame, m). Clearances from make_arena.py: >= 0.45 m to every obstacle surface.
WAYPOINTS = np.array([MA.A, (4.6, -4.2), (5.0, -1.0), (5.0, 3.9), (2.0, 4.3), (-2.0, 4.3), (-5.0, 3.9), (-5.0, -1.0),
                      (-5.0, -3.0), MA.A, (-1.0, -3.6), (1.5, -3.9)])


def route(v=0.5, dt=0.1, smooth=0.8):
    """Times t (s) and poses (N, 3) = (x, y, yaw) every dt along the waypoint polyline, corners rounded by a Gaussian of
    standard deviation `smooth`/3 m along the path, walked at constant speed v, yaw along the tangent."""
    seg = np.diff(WAYPOINTS, axis=0); L = np.hypot(*seg.T)
    s = np.arange(0, L.sum(), 0.01); cum = np.r_[0, np.cumsum(L)]
    k = np.clip(np.searchsorted(cum, s, side='right') - 1, 0, len(L) - 1)
    p = WAYPOINTS[k] + seg[k] * ((s - cum[k]) / L[k])[:, None]
    w = np.exp(-0.5 * (np.arange(-150, 151) * 0.01 / (smooth / 3)) ** 2); w /= w.sum()
    pad = np.r_[np.repeat(p[:1], 150, 0), p, np.repeat(p[-1:], 150, 0)]
    p = np.c_[np.convolve(pad[:, 0], w, 'valid'), np.convolve(pad[:, 1], w, 'valid')]
    arc = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
    t = np.arange(0, arc[-1] / v, dt)
    xy = np.c_[np.interp(t * v, arc, p[:, 0]), np.interp(t * v, arc, p[:, 1])]
    d = np.gradient(xy, axis=0); yaw = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    return t, np.c_[xy, yaw]


class Gait:
    """Trot for the video only: feet on ellipses in the base frame (stride 0.12 m, lift 0.06 m, 2 Hz), joints from Leg.ik_closed_form.
    Diagonal pairs FL+RR and FR+RL are half a period apart."""

    def __init__(self, m, d):
        self.idx = sim.index(m); self.legs = [Leg(m, n) for n in ('FL', 'FR', 'RL', 'RR')]
        sim.place_on_ground(m, d)
        self.z = d.qpos[2]
        self.p0 = [L.fk(sim.Q_STAND[3 * i:3 * i + 3]) for i, L in enumerate(self.legs)]

    def q(self, t, moving=True):
        out = sim.Q_STAND.copy()
        for i, (L, p0) in enumerate(zip(self.legs, self.p0)):
            ph = 2 * math.pi * 2.0 * t + (0 if i in (0, 3) else math.pi)
            dx, dz = (0.06 * math.cos(ph), 0.06 * max(0.0, math.sin(ph))) if moving else (0.0, 0.0)
            sol = L.ik_closed_form(p0 + np.array([dx, 0, dz]))
            if len(sol):
                out[3 * i:3 * i + 3] = sol[0]
        return out


def pose_robot(m, d, pose, q, z):
    """Base at (x, y, z) with yaw only, joints q; mj_forward so site and geom poses are current."""
    d.qpos[:3] = pose[0], pose[1], z
    d.qpos[3:7] = math.cos(pose[2] / 2), 0, 0, math.sin(pose[2] / 2)
    d.qpos[7:19] = q
    mujoco.mj_forward(m, d)


def lidar(m, d, pose, z, rng=None, sigma=0.01, rmax=15.0, rmin=0.4):
    """Ranges (N_BEAMS,) of a horizontal scan from (x, y, z + LIDAR_Z), beam k at angle -pi + k 2pi/N_BEAMS in the robot frame.
    Gaussian noise sigma (0.01 m, the bag's Gazebo lidar, sensors.xacro); returns outside [rmin, rmax] are inf, as in LaserScan.
    Rays see only the arena (geom group ARENA_GROUP), never the robot."""
    a = -math.pi + np.arange(N_BEAMS) * 2 * math.pi / N_BEAMS + pose[2]
    u = np.c_[np.cos(a), np.sin(a), np.zeros(N_BEAMS)]
    gid = np.zeros(N_BEAMS, np.int32); dist = np.zeros(N_BEAMS)
    grp = np.zeros(6, np.uint8); grp[ARENA_GROUP] = 1
    mujoco.mj_multiRay(m, d, np.array([pose[0], pose[1], z + LIDAR_Z]), u.ravel().copy(), grp, 1, -1, gid, dist, None,
                       N_BEAMS, 50.0)
    r = np.where(dist >= 0, dist, np.inf)
    if rng is not None:
        r = r + sigma * rng.standard_normal(N_BEAMS)
    r[(r < rmin) | (r > rmax)] = np.inf
    return r


SCAN_META = np.array([-math.pi, 2 * math.pi / N_BEAMS, 0.4, 15.0])      # angle_min, increment, range_min, range_max


def leg_odometry(poses, rng, dt=0.1, scale=0.03, yaw_bias=math.radians(0.3), sig_xy=0.003, sig_yaw=math.radians(0.1)):
    """Measured increments (N-1, 3) in the robot frame: true increment with forward and lateral scaled by (1 + scale),
    yaw + yaw_bias dt, plus white noise (sig_xy, sig_yaw per step). Values chosen for this module: a 3 % stride-length error and
    a 0.3 deg/s heading drift. Real leg odometry drifts more in some gaits and less in others."""
    from slam import between
    inc = np.array([between(poses[k], poses[k + 1]) for k in range(len(poses) - 1)])
    inc[:, :2] *= 1 + scale
    inc[:, 2] += yaw_bias * dt
    inc[:, :2] += sig_xy * rng.standard_normal((len(inc), 2)); inc[:, 2] += sig_yaw * rng.standard_normal(len(inc))
    return inc
