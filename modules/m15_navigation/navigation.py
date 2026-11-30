"""Module 15: closed-loop autonomous navigation of the Go2 in MuJoCo, with no ground truth in the loop.

The loop, every tick of its own clock:
    sensors (IMU 250 Hz, encoders 500 Hz, foot force)  ->  state estimator (module 11 InEKF)
    -> navigator at 10 Hz: global A* on a costmap (module 14) + DWA local planner (module 14) -> (v, w)
    -> locomotion controller at 250 Hz (module 09 trot, or module 10 MPC) on the *estimated* state -> joint torques
    -> MuJoCo physics (2 ms) -> sensors.

What is written here, from first principles: the world builder (obstacles and terrain as collidable boxes, the IMU and a depth
camera), the online sensor models (module 06's noise models applied sample by sample, a hysteresis contact detector with a
settling delay), the state bridge that turns a filter estimate into the (qpos, qvel) the controller reads (with the body height
measured against the stance feet instead of the drifting world z), the mission loop with its success, fall and collision tests,
and the perceptive layer: depth images fused into module 12's elevation map at the estimated pose, its traversability turned
into a planning cost, A* replanned on it.

Reused, not rewritten: module 09 `Locomotion`, module 10 `MPCLocomotion`, module 11 `Legs`, `InEKF`, `QEKF`, `make_P0`,
`Noise`, module 06 `Inertial`, `quantise`, module 14 `astar`, `costmap`, `clearance_field`, `dwa`, `DWA`, `carrot_on`,
`footprint_clearance`, `unicycle`, `read_map`, module 12 `DepthCamera`, `measure`, `ElevationMap`, `features`,
`traversability`, `Box`, `terrain`.

MuJoCo is used to build and step the world, to produce raw sensor readings (gyro and accelerometer at the `imu` site, joint
angles, foot contact force, depth rays) and, outside the loop, as ground truth for scoring. Nothing inside the loop reads
d.qpos[:7], d.qvel[:6] or any other state an on-board computer would not have."""
import pathlib
import sys
import warnings
from dataclasses import dataclass, field

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
for _p in (HERE.parent, HERE.parent / 'm09_locomotion', HERE.parent / 'm10_mpc', HERE.parent / 'm14_planning',
           HERE.parent / 'm12_perception', HERE.parent / 'm06_sensors'):
    sys.path.insert(0, str(_p))
sys.path.append(str(HERE.parent / 'm11_estimation'))     # appended: its validate.py must not shadow ours
import sim  # noqa: E402  (sets MUJOCO_GL before mujoco is imported)
import mujoco  # noqa: E402
from common import G, require_model, quat_to_R  # noqa: E402
import locomotion as L9  # noqa: E402                                     module 09
import mpc as M10  # noqa: E402                                           module 10
import estimation as E11  # noqa: E402                                    module 11
import planning as P14  # noqa: E402                                      module 14
import perception as P12  # noqa: E402                                    module 12
import sensors as S06  # noqa: E402                                       module 06

DT = 0.002                       # physics step (MuJoCo default), s
CTRL_DT = 0.004                  # controller and estimator period (module 09 / 11), s
NAV_DT = 0.1                     # navigator period (module 14 DWA), s
# module 06 / 11 sensor configuration (module 11 validate.py: GYRO, ACC, ENC_RES, SIGMA_F, F_ON, F_OFF, B0_SD)
GYRO = dict(N=1.0e-4, K=2.0e-5, q=np.deg2rad(2000) / 32768, limit=np.deg2rad(2000))
ACC = dict(N=1.0e-3, K=1.0e-4, q=16 * 9.81 / 32768, limit=16 * 9.81)
ENC_RES = 2 * np.pi / 2 ** 14
SIGMA_F, F_ON, F_OFF = 3.0, 12.0, 3.0          # N: foot-force noise sd, hysteresis on / off
B0_SD = (5e-3, 0.1)                            # initial gyro (rad/s) and accelerometer (m/s^2) bias sd
SETTLE_S = 0.06                                # module 11: soft-foot rebound, contact accepted after 60 ms
R_ROLL = 0.0125                                # module 11 rolling radius fit (results.json rolling_radius_m 0.01253)
NOISE = dict(contact=0.03, fk=0.004)           # module 11 filter tuning
BIAS_LEAK_SD = 1.0e-3                          # rad/s, prior sd of the static gyro average: the error measured at rest (README, gyro bias at rest)
SETTLE_STAND = 2.0                             # s, joint-PD stand before the start; the gyro is averaged over its last 1 s (README, gyro bias at rest)
FOOT_Z = 0.009                                 # m, foot-sphere centre height of a standing foot (MODULE_SPEC, soft contact)
# footprint and margins of module 14 (validate.py FP_L, FP_W, MARGIN, LOOKUP_PAD)
FP_L, FP_W = 0.742, 0.328
MARGIN, LOOKUP_PAD = 0.05, 0.02
KP_STAND, KD_STAND = 60.0, 2.0                 # joint PD of the pre-start stand (sim.stand values)
OBST_GROUP = 0                                 # geom group of obstacles and terrain (the depth rays see only this group)


# ---- world -------------------------------------------------------------------------------------------------------------------

@dataclass
class World:
    """Obstacles for the physics: boxes (cx, cy, sx, sy, h) standing on the floor, cylinders (cx, cy, r, h), and terrain boxes
    (module 12 `Box`, any orientation). All collide with the robot."""
    boxes: list = field(default_factory=list)
    cyls: list = field(default_factory=list)
    terrain: list = field(default_factory=list)


def build_model(world, cam=None):
    """(m, d): Go2 scene + IMU sensors at the `imu` site + the world's obstacles (group OBST_GROUP, collidable) + a `depth_cam`
    site when cam (module 12 DepthCamera) is given."""
    s = mujoco.MjSpec.from_file(require_model(scene=True))
    S, O, Gt = mujoco.mjtSensor, mujoco.mjtObj, mujoco.mjtGeom
    s.add_sensor(name='gyro', type=S.mjSENS_GYRO, objtype=O.mjOBJ_SITE, objname='imu')
    s.add_sensor(name='acc', type=S.mjSENS_ACCELEROMETER, objtype=O.mjOBJ_SITE, objname='imu')
    grey, dark = [0.78, 0.78, 0.76, 1], [0.62, 0.60, 0.56, 1]
    for i, (x, y, sx, sy, h) in enumerate(world.boxes):
        s.worldbody.add_geom(name=f'obst{i}', type=Gt.mjGEOM_BOX, pos=[x, y, h / 2], size=[sx / 2, sy / 2, h / 2],
                             group=OBST_GROUP, rgba=grey)
    for i, (x, y, r, h) in enumerate(world.cyls):
        s.worldbody.add_geom(name=f'cyl{i}', type=Gt.mjGEOM_CYLINDER, pos=[x, y, h / 2], size=[r, h / 2, 0],
                             group=OBST_GROUP, rgba=grey)
    for i, b in enumerate(world.terrain):
        q = np.empty(4); mujoco.mju_mat2Quat(q, np.asarray(b.R, float).ravel())
        s.worldbody.add_geom(name=f'terrain{i}', type=Gt.mjGEOM_BOX, pos=b.c, quat=q, size=b.h, group=OBST_GROUP, rgba=dark)
    if cam is not None:
        q = np.empty(4); mujoco.mju_mat2Quat(q, cam.R_bc.ravel())
        s.body('base').add_site(name='depth_cam', pos=cam.pos_b, quat=q, size=[0.01, 0, 0])
    m = s.compile()
    m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    return m, mujoco.MjData(m)


def obstacle_geoms(m):
    """Geom ids of everything that is not the robot or the floor."""
    return np.array([g for g in range(m.ngeom) if m.geom_bodyid[g] == 0 and m.geom_type[g] != mujoco.mjtGeom.mjGEOM_PLANE])


def occupancy(world, res, xr, yr, pad_terrain=False):
    """Occupancy grid (nx, ny), x index first, cell-centre test, of the boxes and cylinders (and, with pad_terrain, of the
    terrain footprints). Cells outside [xr) x [yr) are not represented. Returns occ, origin."""
    nx, ny = round((xr[1] - xr[0]) / res), round((yr[1] - yr[0]) / res)
    X, Y = np.meshgrid(xr[0] + (np.arange(nx) + 0.5) * res, yr[0] + (np.arange(ny) + 0.5) * res, indexing='ij')
    occ = np.zeros((nx, ny), bool)
    for x, y, sx, sy, _ in world.boxes:
        occ |= (np.abs(X - x) <= sx / 2) & (np.abs(Y - y) <= sy / 2)
    for x, y, r, _ in world.cyls:
        occ |= (X - x) ** 2 + (Y - y) ** 2 <= r ** 2
    if pad_terrain:
        for b in world.terrain:
            ext = np.abs(np.asarray(b.R)[:2, :]) @ np.asarray(b.h)
            occ |= (np.abs(X - b.c[0]) <= ext[0]) & (np.abs(Y - b.c[1]) <= ext[1])
    return occ, np.array([xr[0], yr[0]], float)


# ---- online sensors -----------------------------------------------------------------------------------------------------------

class Proprioception:
    """Module 06's sensor models applied one sample at a time, in the pairing module 11 uses (README, Implementation).
    Call physics_step(m, d) after every mj_step; read() at a control tick returns what the estimator receives:
    the IMU sample from the last two physics steps (their mean: a delta-velocity output, module 11 'mean'), the quantised joint
    angles of the current state, their backward-difference rate over one physics step, and the contact flags from noisy foot
    forces through a 12 N / 3 N hysteresis and a 60 ms settling delay."""

    def __init__(self, m, seed, settle=SETTLE_S, contact='force'):
        self.rng = np.random.default_rng(seed)
        sl = S06.sensor_slices(m); self.sl_g, self.sl_a = sl['gyro'], sl['acc']
        self.idx = sim.index(m)
        self.gyro = S06.Inertial(N=GYRO['N'], K=GYRO['K'], q=GYRO['q'], limit=GYRO['limit'], b0=self.rng.normal(0, B0_SD[0], 3))
        self.acc = S06.Inertial(N=ACC['N'], K=ACC['K'], q=ACC['q'], limit=ACC['limit'], b0=self.rng.normal(0, B0_SD[1], 3))
        self.n_settle, self.contact_mode = int(round(settle / DT)), contact
        self.buf_g, self.buf_a = [], []
        self.state = np.ones(4, bool); self.run = np.full(4, 10 ** 6)
        self.q = self.q_prev = S06.quantise(np.zeros(12), ENC_RES)
        self.true_bias = (self.gyro.b0.copy(), self.acc.b0.copy())

    def physics_step(self, m, d, stance=None):
        # sensordata and contact forces of this mj_step belong to the state before it; d.qpos is already the next state
        self.buf_g.append(d.sensordata[self.sl_g].copy()); self.buf_a.append(d.sensordata[self.sl_a].copy())
        if self.contact_mode == 'force':
            Fz = sim.foot_forces(m, d)[:, 2] + SIGMA_F * self.rng.standard_normal(4)
            self.state = np.where(self.state, Fz > F_OFF, Fz > F_ON)
        else:                                                       # the gait clock (module 11 'schedule')
            self.state = np.asarray(stance, bool).copy()
        self.run = np.where(self.state, self.run + 1, 0)
        self.q_prev, self.q = self.q, S06.quantise(d.qpos[self.idx.qpos], ENC_RES)

    def read(self):
        """(gyro, acc, q, dq, contact); gyro and acc are None before the first IMU sample."""
        gy = ac = None
        if self.buf_g:
            dt = DT * len(self.buf_g)
            gy, bg = self.gyro.corrupt(np.mean(self.buf_g, 0)[None], dt, self.rng)
            ac, ba = self.acc.corrupt(np.mean(self.buf_a, 0)[None], dt, self.rng)
            self.gyro.b0, self.acc.b0 = bg[0], ba[0]                       # bias random walk carried between samples
            gy, ac = gy[0], ac[0]
            self.buf_g, self.buf_a = [], []
        return gy, ac, self.q.copy(), (self.q - self.q_prev) / DT, self.run > self.n_settle


# ---- the state bridge: estimate -> what the controller reads -----------------------------------------------------------------

class EstimatedState:
    """Duck-types the three fields of MjData that module 09/10 controllers read (qpos, qvel, time), filled from the estimate.
    qpos = [p_base, quat, q_enc], qvel = [v_base (world), w (body), dq_enc]. The base height is the height above the stance
    feet, h = FOOT_Z - mean_i (R fk_i(q))_z over the feet the filter holds as contacts (README, height from the feet)."""

    def __init__(self):
        self.qpos, self.qvel, self.time = np.zeros(19), np.zeros(18), 0.0


def rot_to_quat(R):
    q = np.empty(4); mujoco.mju_mat2Quat(q, np.asarray(R, float).ravel()); return q


class Bridge:
    """Filter + sensors -> EstimatedState at every control tick. kind: 'inekf' or 'qekf' (module 11), or 'truth' (the oracle,
    for the comparison runs only: it reads MuJoCo's state and is never used in a 'no ground truth' result)."""

    def __init__(self, m, d, sensors, kind='inekf', height='feet', bias_init=True, gap='hold'):
        self.m, self.sens, self.kind, self.height, self.gap = m, sensors, kind, height, gap
        self.legs = E11.Legs(m); self.r_imu = self.legs.r_imu
        self.idx = sim.index(m)
        self.s = EstimatedState()
        self.flt = None; self.bias_init = bias_init
        self.gyro_sum, self.n_gyro, self.t_avg = np.zeros(3), 0, 0.0
        self.last_w = np.zeros(3); self.z_off = 0.0

    def start(self, R0, p0_base, v0=np.zeros(3), bg0=None):
        """Initialise the filter at a known start pose (the mission's A), zero velocity; bg0 from the static average."""
        if self.kind == 'truth':
            return
        cls = E11.InEKF if self.kind == 'inekf' else E11.QEKF
        bg0 = (self.gyro_sum / max(self.n_gyro, 1)) if (bg0 is None and self.bias_init) else (bg0 if bg0 is not None else np.zeros(3))
        P0 = E11.make_P0(self.kind if self.kind != 'truth' else 'inekf', sd_att=np.deg2rad([0.5, 0.5, 0.5]), sd_v=0.02)
        if self.bias_init:                     # the static average leaves N / sqrt(T) of noise and the leakage of the stand's last motion
            sl = E11.IBG
            P0[sl, sl] = np.eye(3) * ((GYRO['N'] / np.sqrt(max(self.n_gyro, 1) * CTRL_DT)) ** 2 + BIAS_LEAK_SD ** 2)
        p_imu = p0_base + R0 @ self.r_imu
        self.flt = cls(self.legs, E11.Noise(**NOISE), R0, v0, p_imu, P0, bg0=bg0, r_roll=R_ROLL)

    def tick(self, d):
        """One control tick. Returns the EstimatedState the controller should see."""
        gy, ac, q, dq, contact = self.sens.read()
        s = self.s; s.time = d.time
        if self.kind == 'truth':
            s.qpos[:] = d.qpos; s.qvel[:] = d.qvel
            return s
        if self.flt is None:                   # standing before the start: accumulate the gyro for its bias
            if gy is not None and d.time >= self.t_avg:     # average only after the drop from place_on_ground has settled
                self.gyro_sum += gy; self.n_gyro += 1
            s.qpos[7:] = q; s.qvel[6:] = dq    # only the encoders are filled: the stand is joint PD
            return s
        if gy is not None:
            self.flt.step(gy, ac, q, dq, contact, CTRL_DT)
            self.last_w = gy - self.flt.bg
        f = self.flt
        R = f.R
        p_base = f.p - R @ self.r_imu
        v_base = f.v - R @ np.cross(self.last_w, self.r_imu)
        if self.height == 'feet':
            p_base = p_base.copy()
            if f.active.any():
                F, _, _ = self.legs(q)                      # feet relative to the IMU, body frame
                z = FOOT_Z - np.mean((F[f.active] + self.r_imu) @ R.T, 0)[2]
                self.z_off = z - p_base[2]
            # no foot accepted (the 60 ms settling gap after each trot touchdown): carry the last offset on the filter's z.
            # Falling back to the bare filter z here fed the controller a 3 cm sawtooth (README, failure analysis).
            p_base[2] = p_base[2] + (self.z_off if self.gap == 'hold' or f.active.any() else 0.0)
        s.qpos[:3] = p_base; s.qpos[3:7] = rot_to_quat(R); s.qpos[7:] = q
        s.qvel[:3] = v_base; s.qvel[3:6] = self.last_w; s.qvel[6:] = dq
        return s

    def pose2d(self):
        """(x, y, yaw) of the base from the estimate."""
        R = quat_to_R(self.s.qpos[3:7])
        p = self.s.qpos[:2]
        return np.array([p[0], p[1], np.arctan2(R[1, 0], R[0, 0])])


# ---- navigator ---------------------------------------------------------------------------------------------------------------

@dataclass
class NavConfig:
    v_max: float = 0.5
    w_max: float = 1.0
    a_v: float = 0.8
    a_w: float = 2.0
    tol: float = 0.15                  # m, goal reached when the *estimated* base is this close
    r_inflate: float = 0.75            # module 14: inflation radius and decay (Nav2 values)
    decay: float = 4.0
    alpha: float = 1.0                 # cost weight of the A* edge cost
    lookahead: float = 1.5
    stuck_t: float = 3.0
    stuck_d: float = 0.10
    backup_t: float = 1.5
    w_trav: float = 0.0                # perceptive: weight of (1 - traversability) in the A* cost


class Navigator:
    """Global A* on the module 14 costmap of a grid, DWA towards a carrot on that path, back-up and replan when stuck.
    The grid can be swapped at run time (set_grid), which the perceptive layer does as the elevation map grows."""

    def __init__(self, occ, res, origin, goal, cfg=NavConfig(), extra_cost=None, escape=True):
        self.cfg, self.res, self.origin, self.goal = cfg, res, np.asarray(origin, float), np.asarray(goal, float)
        self.p = P14.DWA(v_max=cfg.v_max, w_max=cfg.w_max, a_v=cfg.a_v, a_w=cfg.a_w, dt=NAV_DT, L=FP_L, W=FP_W,
                         margin=MARGIN + LOOKUP_PAD, lookahead=cfg.lookahead, backup_t=cfg.backup_t)
        self.fp = self.p.footprint()
        self.vel = (0.0, 0.0); self.i = 0; self.path = None; self.replans = 0; self.no_adm = 0
        self.hist = []; self.back = 0; self.k = 0; self.k_last = 0; self.done = False; self.use_escape = escape
        self.n_escape = 0
        self.set_grid(occ, extra_cost)

    def set_grid(self, occ, extra_cost=None):
        # the grid's edge is a wall: DWA's lookup treats everything beyond the grid as an obstacle, so A* must too, or it
        # plans along the edge where no command is admissible (README, failure analysis)
        occ = occ.copy(); occ[[0, -1], :] = True; occ[:, [0, -1]] = True
        self.occ = occ
        self.F = P14.clearance_field(occ, self.res)
        r_lethal = FP_W / 2 + MARGIN + LOOKUP_PAD
        self.cost = P14.costmap(self.F, r_lethal, self.cfg.r_inflate, self.cfg.decay)
        if extra_cost is not None:
            self.cost = self.cost + extra_cost

    def plan(self, pose):
        s = P14.cell_of(pose[:2], self.res, self.origin); g = P14.cell_of(self.goal, self.res, self.origin)
        cost = self.cost.copy()
        # the robot's own cell and the goal's are never lethal for the search (it may start inside the inflation)
        for c in (s, g):
            cost[c[0], c[1]] = min(cost[c[0], c[1]], 50.0) if np.isfinite(cost[c[0], c[1]]) else 50.0
        r = P14.astar(cost, s, g, self.res, self.cfg.alpha, 1.0)
        if r['path'] is None:
            return None
        xy = P14.centre_of(r['path'], self.res, self.origin); xy[0] = pose[:2]; xy[-1] = self.goal
        self.path, self.i = xy, 0
        return xy

    def escape(self, pose, T=1.0, v_esc=0.15):
        """No admissible DWA command: the robot is already inside the margin. Of slow arcs (v in {-v_esc, 0, v_esc}, w on a
        grid) held for T, take the one that ends with the most footprint clearance among those whose clearance never drops
        below the current value (README, recovery). Returns (0, 0) if none."""
        V, W = [a.ravel() for a in np.meshgrid([-v_esc, 0.0, v_esc], np.linspace(-self.cfg.w_max, self.cfg.w_max, 9),
                                               indexing='ij')]
        t = np.arange(1, round(T / NAV_DT) + 1) * NAV_DT
        Rr = P14.unicycle(pose, V, W, t)
        cl = P14.footprint_clearance(Rr, self.fp, self.F, self.origin, self.res)
        c0 = P14.footprint_clearance(np.asarray(pose)[None], self.fp, self.F, self.origin, self.res)[0]
        ok = cl.min(1) >= min(c0, self.p.margin) - 1e-3
        if not ok.any():
            return 0.0, 0.0
        k = int(np.argmax(np.where(ok, cl[:, -1], -np.inf)))
        return float(V[k]), float(W[k])

    def step(self, pose):
        """One 10 Hz decision from the estimated pose: returns (v, w, carrot)."""
        cfg, p = self.cfg, self.p
        self.k += 1; self.hist.append(pose[:2].copy())
        if np.hypot(*(self.goal - pose[:2])) < cfg.tol:
            self.done = True; self.vel = (0.0, 0.0)
            return 0.0, 0.0, self.goal
        if self.path is None and self.plan(pose) is None:
            self.vel = (0.0, 0.0); return 0.0, 0.0, None
        if self.back > 0:
            self.back -= 1; v, w = p.v_min, 0.0
            nxt = P14.unicycle(pose, v, w, np.array([p.dt]))[0]
            if P14.footprint_clearance(nxt, self.fp, self.F, self.origin, self.res) <= p.margin:
                self.back, v = 0, 0.0
            if self.back == 0 and self.plan(pose) is not None:
                self.replans += 1
            self.vel = (v, w)
            return v, w, None
        self.i, c = P14.carrot_on(self.path, pose, self.i, p.lookahead)
        if np.hypot(*(self.goal - pose[:2])) < p.lookahead:
            c = self.goal
        v, w, info = P14.dwa(pose, self.vel, c, self.F, self.origin, self.res, p, self.fp)
        if info['admissible'] == 0:
            self.no_adm += 1
            if self.use_escape:
                v, w = self.escape(pose); self.n_escape += (v, w) != (0.0, 0.0)
        n_back = round(cfg.stuck_t / p.dt)
        if (self.k - self.k_last > n_back and len(self.hist) > n_back
                and np.hypot(*(self.hist[-1] - self.hist[-1 - n_back])) < cfg.stuck_d):
            self.back, self.k_last = max(1, round(cfg.backup_t / p.dt)), self.k
        self.vel = (v, w)
        return v, w, c


# ---- mission -----------------------------------------------------------------------------------------------------------------

@dataclass
class Mission:
    start: tuple                       # (x, y, yaw) of the base, known to the robot (the mission's A)
    goal: tuple                        # (x, y)
    t_max: float = 60.0
    seed: int = 0


def make_controller(m, ctrl='trot'):
    if ctrl == 'mpc':
        return M10.MPCLocomotion(m, L9.gaits()['stand'])
    return L9.Locomotion(m, L9.gaits()['stand'])


def shifted(gait, t0):
    """Copy of a gait whose cycle starts at t0 (module 09 validate.py)."""
    return L9.Gait(gait.name, gait.period, gait.duty, gait.offsets - t0 / gait.period)


def true_footprint_clearance(m, d, obst):
    """Smallest signed distance between any robot collision geom and any obstacle geom (MuJoCo mj_geomDistance, up to 1 m):
    the ground truth used to score clearance, never fed back."""
    best = 1.0
    fromto = np.zeros(6)
    for g in obst:
        for r in ROBOT_GEOMS.get(id(m), []):
            dist = mujoco.mj_geomDistance(m, d, int(r), int(g), 1.0, fromto)
            best = min(best, dist)
    return best


ROBOT_GEOMS = {}


def robot_geoms(m):
    if id(m) not in ROBOT_GEOMS:
        ROBOT_GEOMS[id(m)] = np.array([g for g in range(m.ngeom) if m.geom_bodyid[g] != 0 and m.geom_contype[g] != 0])
    return ROBOT_GEOMS[id(m)]


def run_mission(m, d, mission, nav, estimator='inekf', ctrl='trot', settle=SETTLE_STAND, avg_t=1.0, on_nav=None, rec=None, log_every=0.05,
                perceive=None, contact='force', height='feet', bias_init=True, clear_geoms=None,
                stop_on_collision=True, keep_qpos=False, gap='hold'):
    """Stand still for `settle` s (the gyro is averaged), start the trot and the filter at the known start pose, drive until the
    estimate is within tol of the goal (then 1 s of zero command), a fall, or t_max. Returns a dict of logs and outcome.
    perceive(m, d, bridge, nav, t) is called at the navigator rate before the decision (the perceptive layer)."""
    import time as _time
    sim.place_on_ground(m, d, xy=mission.start[:2])
    yaw0 = mission.start[2]
    d.qpos[3:7] = [np.cos(yaw0 / 2), 0, 0, np.sin(yaw0 / 2)]
    mujoco.mj_forward(m, d)
    c = make_controller(m, ctrl)
    sens = Proprioception(m, mission.seed, contact=contact)
    br = Bridge(m, d, sens, estimator, height=height, bias_init=bias_init, gap=gap)
    br.t_avg = settle - avg_t
    obst = obstacle_geoms(m); robot_geoms(m)
    obst_set = set(int(g) for g in obst); feet = set(int(g) for g in sim.index(m).feet)
    calf_bodies = set(int(v['calf']) for v in sim.index(m).legs.values())
    calves = set(int(g) for g in robot_geoms(m) if int(m.geom_bodyid[g]) in calf_bodies)
    clear_geoms = obst if clear_geoms is None else clear_geoms
    idx = sim.index(m)
    lo, hi = m.actuator_ctrlrange.T
    log = dict(t=[], p=[], yaw=[], p_est=[], yaw_est=[], cmd=[], v_true=[], carrot=[], z=[], z_est=[], tilt=[], fz=[])
    state = dict(phase='settle', t_start=None, t_done=None, fell=False, collided=False, t_nav=-1.0, cmd=np.zeros(3),
                 carrot=None, min_clear=np.inf, n_collide=0, shin=0, nav_ms=[], ctrl_ms=[])
    dec = round(CTRL_DT / DT)
    n_steps = round((settle + mission.t_max + 1.0) / DT)
    t_log = -1.0; paths = []; qlog = []
    for k in range(n_steps):
        t = d.time
        if k % dec == 0:
            t0 = _time.perf_counter()
            if state['phase'] == 'settle' and t >= settle:
                R0 = quat_to_R(np.r_[np.cos(yaw0 / 2), 0, 0, np.sin(yaw0 / 2)])
                F0, _, _ = br.legs(sens.q)                         # known start: base x, y, yaw; height from the feet
                p0 = np.r_[mission.start[:2], FOOT_Z - np.mean((F0 + br.r_imu) @ R0.T, 0)[2]]
                br.start(R0, p0)
                state['phase'] = 'drive'; state['t_start'] = t
                c.gait = shifted(L9.gaits()['trot'], t)
            es = br.tick(d)
            if state['phase'] == 'settle':              # joint PD on the encoders only: no base state is needed to stand
                tau = KP_STAND * (sim.Q_STAND - es.qpos[7:]) - KD_STAND * es.qvel[6:]
            else:
                if t - state['t_nav'] >= NAV_DT - 1e-9:
                    state['t_nav'] = t
                    pose = br.pose2d()
                    tn = _time.perf_counter()
                    if perceive is not None:
                        perceive(m, d, br, nav, t)
                    if state['phase'] == 'drive':
                        v, w, car = nav.step(pose)
                        state['cmd'] = np.array([v, 0.0, w]); state['carrot'] = car
                        if nav.done:
                            state['phase'] = 'arrived'; state['t_done'] = t
                    else:
                        state['cmd'] = np.zeros(3)
                    state['nav_ms'].append(1e3 * (_time.perf_counter() - tn))
                    if nav.path is not None and (not paths or paths[-1][1] is not nav.path):
                        paths.append((t, nav.path))
                    if on_nav is not None:
                        on_nav(m, d, br, nav, state)
                c.cmd[:] = state['cmd']
                try:
                    tau = c(m, es)
                except ValueError as e:                    # module 08's QP has no feasible start: the robot is lost
                    state['fault'] = str(e); break
            d.ctrl[idx.act] = np.clip(tau, lo[idx.act], hi[idx.act])
            state['ctrl_ms'].append(1e3 * (_time.perf_counter() - t0))
        mujoco.mj_step(m, d)
        sens.physics_step(m, d, getattr(c, 'stance', None))
        if rec is not None:
            rec(m, d)
        # ---- scoring only (ground truth, never fed back) ----
        if d.time - t_log >= log_every - 1e-9:
            t_log = d.time
            R = quat_to_R(d.qpos[3:7])
            log['t'].append(d.time); log['p'].append(d.qpos[:3].copy()); log['yaw'].append(np.arctan2(R[1, 0], R[0, 0]))
            log['fz'].append(np.nan if br.flt is None else (br.flt.p - br.flt.R @ br.r_imu)[2])
            log['z'].append(d.qpos[2]); log['tilt'].append(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1))))
            pe = br.pose2d(); log['p_est'].append(np.r_[pe[:2], br.s.qpos[2]]); log['yaw_est'].append(pe[2])
            log['cmd'].append(state['cmd'].copy()); log['v_true'].append(np.r_[R.T @ d.qvel[:3], d.qvel[5]])
            log['carrot'].append(np.full(2, np.nan) if state['carrot'] is None else np.asarray(state['carrot'], float))
            if keep_qpos:
                qlog.append(d.qpos.copy())
            if len(clear_geoms) and state['phase'] != 'settle':
                cl = true_footprint_clearance(m, d, clear_geoms)
                state['min_clear'] = min(state['min_clear'], cl)
        if state['phase'] != 'settle':
            R22 = d.xmat[1][8]
            if d.qpos[2] < 0.12 or R22 < np.cos(np.radians(50)):
                state['fell'] = True; break
            for i in range(d.ncon):                       # a robot geom other than a foot touching an obstacle
                g1, g2 = int(d.contact[i].geom1), int(d.contact[i].geom2)
                if (g1 in obst_set) != (g2 in obst_set):
                    r = g2 if g1 in obst_set else g1
                    if r in feet or m.geom_bodyid[r] == 0:
                        continue
                    if r in calves:                        # shin on an obstacle: counted, not a stop (README, collisions)
                        state['shin'] += 1; continue
                    if True:
                        state['collided'] = True; state['n_collide'] += 1
                        state['collide_geoms'] = (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, r) or
                                                  f"{mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[r])} geom {r}",
                                                  mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g1 if r == g2 else g2))
                        break
        if state['phase'] == 'arrived' and d.time - state['t_done'] >= 1.0:
            break
        if state['collided'] and stop_on_collision:
            break
    out = {k: np.array(v) for k, v in log.items()}
    p_end = d.qpos[:2].copy(); pe = br.pose2d()
    out.update(reached=state['phase'] == 'arrived' and not state['fell'] and not state['collided'] and 'fault' not in state,
               fell=state['fell'], fault=state.get('fault'),
               collided=state['collided'], collide_geoms=state.get('collide_geoms'), t_start=state['t_start'], t_done=state['t_done'],
               time_s=(state['t_done'] - state['t_start']) if state['t_done'] is not None else np.nan,
               final_err_true=float(np.hypot(*(p_end - np.asarray(mission.goal)))),
               est_err_end=float(np.hypot(*(p_end - pe[:2]))),
               min_clear=float(state['min_clear']), shin_contacts=state['shin'], replans=nav.replans, no_admissible=nav.no_adm,
               nav_ms=np.array(state['nav_ms']), ctrl_ms=np.array(state['ctrl_ms']),
               plan=None if nav.path is None else nav.path.copy(), bias_true=sens.true_bias, paths=paths,
               qpos=np.array(qlog), n_escape=nav.n_escape, gyro_avg_n=br.n_gyro,
               bg_init=None if br.flt is None else br.flt.bg.copy())
    k0 = np.searchsorted(out['t'], state['t_start'] or 0.0)
    P = out['p'][k0:, :2]
    out['path_len'] = float(np.hypot(*np.diff(P, axis=0).T).sum()) if len(P) > 1 else 0.0
    return out


# ---- perceptive layer --------------------------------------------------------------------------------------------------------

# traversability critical values of *this* robot and controller (module 09 trot, 7 cm swing apex), from the step test of
# validate.py (README, what the controller can cross); module 12's CRIT (20 cm step) is for a robot that can climb.
CRIT15 = dict(slope=np.radians(20.0), rough=0.03, step=0.08)


@dataclass
class PerceiveConfig:
    scan_dt: float = 0.2               # s, depth image period
    plan_dt: float = 1.0               # s, map -> costmap -> A* period
    crit: dict = field(default_factory=lambda: dict(CRIT15))
    k: int = 7                         # feature window (module 12)
    w_trav: float = 10.0               # weight of (1 - t) in the A* cell cost
    unknown_cost: float = 0.3          # cell cost of unobserved cells (optimistic: unknown is crossable, at a price)
    t_lethal: float = 0.3              # traversability at or below this is lethal (module 12: 1 flat, 0 at a critical feature; README, seed 1 and 2)
    pose_aware: bool = True            # pass the filter's pose covariance into the map (module 12 aggregate)


class Perception:
    """Depth camera (module 12) -> elevation map at the *estimated* pose -> features -> traversability -> lethal cells and an
    extra A* cost -> Navigator.set_grid + replan. Called by run_mission at the navigator rate."""

    def __init__(self, m, cam, xr, yr, res=P12.RES, cfg=PerceiveConfig(), seed=0, prior_occ=None):
        self.m, self.cam, self.cfg, self.res = m, cam, cfg, res
        self.site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, 'depth_cam')
        self.map = P12.ElevationMap(res, xr, yr)
        self.rng = np.random.default_rng(1000 + seed)
        self.t_scan = self.t_plan = -1e9
        self.prior = prior_occ
        self.snap = []                                   # (t, lethal mask, path) for the video and figures
        self.n_scans = 0; self.ms_scan = []; self.ms_plan = []
        self.lethal = np.zeros((self.map.nx, self.map.ny), bool); self.t = None

    def pose(self, br):
        """Base pose for the map: attitude and x, y from the filter, z from the feet (the filter's world z drifts upwards at a few
        mm/s on flat ground), and the filter's covariance in
        (dz, dth_x, dth_y), world small rotation on the left (module 12 measure)."""
        f = br.flt
        R = f.R; p = f.p - R @ br.r_imu
        if br.height == 'feet':                          # the filter's world z drifts (README, failure analysis); the height from the
            p = p.copy(); p[2] = br.s.qpos[2]            # feet does not: the same z the controller is fed (flat support assumed)
        if not self.cfg.pose_aware:
            return R, p, np.zeros((3, 3))
        B = f.blocks(); Pp, Pa = f.P[B['p'], B['p']], f.P[B['att'], B['att']]
        if br.kind == 'qekf':                            # body-frame attitude error -> world
            Pa = R @ Pa @ R.T
        S = np.zeros((3, 3)); S[0, 0] = Pp[2, 2]; S[1:, 1:] = Pa[:2, :2]
        return R, p, S

    def __call__(self, m, d, br, nav, t):
        import time as _time
        if br.flt is None:
            return
        if t - self.t_scan >= self.cfg.scan_dt - 1e-9:
            t0 = _time.perf_counter(); self.t_scan = t
            z, *_ = P12.scan(m, d, self.cam, self.site)            # the simulated sensor: rays from the true camera pose
            z = P12.add_noise(z, self.cam, self.rng)
            R, p, S = self.pose(br)                                # ... interpreted at the estimated pose
            xy, h, var_s, J = P12.measure(z, self.cam, R, p)
            if len(h):
                c, hm, r = self.map.aggregate(xy, h, var_s, J, S)
                self.map.fuse(c, hm, r)
            self.n_scans += 1; self.ms_scan.append(1e3 * (_time.perf_counter() - t0))
        if t - self.t_plan >= self.cfg.plan_dt - 1e-9:
            t0 = _time.perf_counter(); self.t_plan = t
            occ, extra = self.costs()
            nav.set_grid(occ, extra)
            if nav.back == 0 and not nav.done:
                nav.plan(br.pose2d())
            self.snap.append((t, self.lethal.copy(), None if nav.path is None else nav.path.copy()))
            self.ms_plan.append(1e3 * (_time.perf_counter() - t0))

    def costs(self):
        """Lethal mask and extra cell cost from the current map (README, from height to cost)."""
        cr = self.cfg.crit
        slope, rough, step = P12.features(self.map.h, self.cfg.k, self.res)
        t = P12.traversability(slope, rough, step, cr)
        known = np.isfinite(t)
        # a step seen only in part is still a step: module 12's features need a full 7 x 7 window, so the side of a platform
        # whose top the camera cannot see stays unknown (and cheap). Height range over the observed cells of each 3 x 3
        # window, lethal at the critical step (README, a step seen in part).
        from numpy.lib.stride_tricks import sliding_window_view
        Wn = sliding_window_view(np.pad(self.map.h, 1, constant_values=np.nan), (3, 3))
        n_obs = np.isfinite(Wn).sum((-1, -2))
        with np.errstate(invalid='ignore'), warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)
            rng = np.nanmax(Wn, (-1, -2)) - np.nanmin(Wn, (-1, -2))
        edge = (n_obs >= 2) & (np.nan_to_num(rng) >= cr['step'])
        lethal = (known & (t <= self.cfg.t_lethal)) | edge
        self.edge = edge
        extra = np.where(known, self.cfg.w_trav * (1 - np.clip(t, 0, 1)), self.cfg.unknown_cost)
        self.lethal, self.t = lethal, t
        occ = lethal if self.prior is None else (lethal | self.prior)
        return occ, extra
