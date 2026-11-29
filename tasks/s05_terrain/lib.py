"""Stage 5 part A shared code: known-geometry terrain scenes derived from scene.xml, terrain height by ray casting, and a
quasi-static crawl gait built on the stage 3 posture API (tasks/s03_posture-and-balance/lib.py, imported, not copied).

Interface: the twelve MuJoCo <motor> actuators (joint torque, gear 1, ctrlrange +-23.7 N m hip and thigh, +-45.43 N m knee),
driven every 2 ms by the stage 3 posture controller tau = kp (q* - q) + kd (dq* - dq) + b dq* + g_leg(q) - J^T R^T f.
The gait only changes the posture references (body position and attitude, four foot targets, four load weights); q* is the
stage 2 closed-form IK of those targets. The base position is read once, when the stance is anchored, and never fed back.
Terrain is known: foot target heights come from rays cast down onto the terrain geoms (group 0) of the loaded MJCF.

Crawl, one leg at a time in the order RL, FL, RR, FR. For each leg:
    shift   body moves (all four feet loaded) so the predicted CoM projection is `margin` inside the triangle of the other three
    unload  the leg's load weight ramps 1 -> 0, the other three take its share of the weight
    swing   the foot follows a lift-move-lower path to (x + L, y), its height read from the terrain, `clearance` above the
            highest terrain point under the path
    load    the weight ramps 0 -> 1."""
import importlib.util
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location('s03_lib', HERE.parent / 's03_posture-and-balance' / 'lib.py')
s03 = importlib.util.module_from_spec(_spec)
sys.modules['s03_lib'] = s03
_spec.loader.exec_module(s03)                        # also puts modules/ and modules/m04_kinematics on sys.path
import mujoco  # noqa: E402
import sim  # noqa: E402
from common import LEGS, SCENE_XML  # noqa: E402

DT = s03.DT
Rejected, rpy_to_R, R_to_rpy, support_margin = s03.Rejected, s03.rpy_to_R, s03.R_to_rpy, s03.support_margin
SCENES = HERE / 'scenes'
ORDER = ('RL', 'FL', 'RR', 'FR')                     # crawl sequence: each front foot steps right after the rear foot behind it
R_FOOT = sim.FOOT_RADIUS
FOOT_FRICTION = '0.8 0.02 0.01'                      # go2.xml class "foot"; feet have priority 1
FOOT_SOLIMP = '0.015 1 0.022'


# ---- scenes ------------------------------------------------------------------------------------------------------------------

def write_scene(name, geoms, floor_z=0.0, floor=True):
    """scene.xml with the include path and mesh directory made valid from scenes/, the floor plane moved to floor_z (or
    removed) and the terrain geoms (MJCF text) added to the world body. Returns the file path."""
    xml = SCENE_XML.read_text()
    rel = pathlib.Path('../../../modules/assets/unitree_go2')
    xml = xml.replace('<include file="go2.xml"/>', f'<include file="{rel}/go2.xml"/>\n  <compiler meshdir="{rel}/assets"/>')
    plane = '<geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>'
    assert plane in xml
    new = (f'<geom name="floor" size="0 0 0.05" pos="0 0 {floor_z}" type="plane" material="groundplane"/>' if floor else '')
    xml = xml.replace(plane, new + '\n    ' + '\n    '.join(geoms))
    SCENES.mkdir(exist_ok=True)
    path = SCENES / f'{name}.xml'
    path.write_text(xml)
    return path


def friction_attr(mu):
    """Terrain contact parameters: None keeps the foot's (mu 0.8); a number gives the terrain priority 2 so its friction
    and condim are used for foot contacts, with the foot's solimp so the contact softness does not change."""
    if mu is None:
        return ''
    return f' priority="2" condim="6" friction="{mu} 0.02 0.01" solimp="{FOOT_SOLIMP}"'


def ramp_scene(deg, down=False, x0=0.30, length=2.5, mu=None, name=None):
    """Flat ground for x < x0, then a plane at `deg` degrees rising (down=False) or falling with x. Uphill: the floor plane
    at z = 0 plus a tilted box whose top surface starts at (x0, 0). Downhill: a box with its top at z = 0 for x < x0, the
    falling ramp box, and the floor plane 1.5 m below."""
    th, t = np.deg2rad(deg), 0.05                                   # slope, box half-thickness
    s = -1.0 if down else 1.0
    c = np.array([x0 + length / 2 * np.cos(th), 0, s * length / 2 * np.sin(th)])
    c += t * np.array([s * np.sin(th), 0, -np.cos(th)])            # half a thickness below the top surface
    fr = friction_attr(mu)
    geoms = [f'<geom name="ramp" type="box" size="{length / 2 + 0.002} 1.5 {t}" pos="{c[0]:.6f} 0 {c[2]:.6f}" '
             f'euler="0 {-s * th:.6f} 0" rgba="0.55 0.5 0.42 1"{fr}/>']
    if down:
        geoms.append(f'<geom name="top" type="box" size="{(x0 + 2) / 2} 1.5 0.5" pos="{(x0 - 2) / 2} 0 -0.5" rgba="0.4 0.45 0.5 1"{fr}/>')
        return write_scene(name or f'down_{deg:g}deg', geoms, floor_z=-1.5)
    if mu is not None:                                               # the flat approach gets the same friction
        geoms.append(f'<geom name="approach" type="box" size="{(x0 + 2) / 2} 1.5 0.05" pos="{(x0 - 2) / 2} 0 -0.05" rgba="0.4 0.45 0.5 1"{fr}/>')
    return write_scene(name or f'up_{deg:g}deg' + (f'_mu{mu:g}' if mu is not None else ''), geoms,
                       floor_z=0.0 if mu is None else -0.5)   # the floor must not touch the feet where mu is set


def side_scene(deg, name=None):
    """A plane tilted by `deg` about the x axis (rising towards +y), through the origin; the robot starts on it."""
    th = np.deg2rad(deg)
    geoms = [f'<geom name="side" type="box" size="3 1.5 0.05" pos="0.8 {0.05 * np.sin(th):.6f} {-0.05 * np.cos(th):.6f}" '
             f'euler="{th:.6f} 0 0" rgba="0.55 0.5 0.42 1"/>']
    return write_scene(name or f'side_{deg:g}deg', geoms, floor_z=-1.5)


def rough_scene(seed, h_max, cell=0.10, x=(0.35, 1.05), y=(-0.35, 0.35)):
    """A patch of square boxes (side `cell`), heights uniform in [0.2 h_max, h_max], one per cell, on the floor. Returns
    (path, heights (nx, ny))."""
    rng = np.random.default_rng(seed)
    nx, ny = int(round((x[1] - x[0]) / cell)), int(round((y[1] - y[0]) / cell))
    H = rng.uniform(0.2 * h_max, h_max, (nx, ny))
    geoms = []
    for i in range(nx):
        for j in range(ny):
            cx, cy, h = x[0] + (i + 0.5) * cell, y[0] + (j + 0.5) * cell, H[i, j]
            shade = 0.35 + 0.4 * h / h_max
            geoms.append(f'<geom type="box" size="{cell / 2:.4f} {cell / 2:.4f} {h / 2:.5f}" pos="{cx:.4f} {cy:.4f} {h / 2:.5f}" '
                         f'rgba="{shade:.2f} {shade * 0.9:.2f} {shade * 0.75:.2f} 1"/>')
    return write_scene(f'rough_{1000 * h_max:g}mm_s{seed}', geoms), H


def flat_scene(mu=None):
    if mu is None:
        return SCENE_XML
    return write_scene(f'flat_mu{mu:g}', [f'<geom name="low_mu" type="box" size="3 1.5 0.05" pos="0.8 0 -0.05" rgba="0.6 0.7 0.8 1"{friction_attr(mu)}/>'],
                       floor_z=-0.5)


# ---- terrain height ----------------------------------------------------------------------------------------------------------

class Terrain:
    """Height of the known terrain: a ray cast straight down onto the geoms of group 0 (the floor and terrain boxes; the
    robot's geoms are groups 2 and 3, so they are never hit)."""

    def __init__(self, m):
        self.m, self.d = m, mujoco.MjData(m)
        mujoco.mj_forward(m, self.d)
        self.mask = np.array([1, 0, 0, 0, 0, 0], np.uint8)
        self.gid = np.zeros(1, np.int32)
        ring = np.linspace(0, 2 * np.pi, 8, endpoint=False)
        self.disc = np.vstack([[0, 0], R_FOOT * np.c_[np.cos(ring), np.sin(ring)]])

    def z(self, x, y):
        dist = mujoco.mj_ray(self.m, self.d, np.array([x, y, 3.0]), np.array([0, 0, -1.0]), self.mask, 1, -1, self.gid)
        return 3.0 - dist if dist >= 0 else -np.inf

    def foot_z(self, xy):
        """Highest terrain point under the foot sphere's footprint (centre and 8 points on its radius)."""
        return max(self.z(*(np.asarray(xy[:2]) + o)) for o in self.disc)

    def slope(self, xy, h=0.05):
        """(dz/dx, dz/dy) by central differences."""
        x, y = xy[:2]
        return np.array([(self.z(x + h, y) - self.z(x - h, y)) / (2 * h), (self.z(x, y + h) - self.z(x, y - h)) / (2 * h)])

    def centre_offset(self, xy):
        """Height of a sphere's centre above the terrain point straight below it, when the sphere touches the plane there:
        r / cos(theta), so a foot on a slope sits r (1/cos(theta) - 1) higher than on the flat."""
        g = self.slope(xy)
        return R_FOOT * np.sqrt(1 + g @ g)


class TerrainPosture(s03.Posture):
    """Stage 3 Posture whose trunk-clearance guard measures against the terrain, not z = 0, and which also logs the
    velocity of each foot's contact point (for the slip integral)."""

    def __init__(self, m, d, terrain, **kw):
        self.terrain = terrain
        self.vid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, l) for l in LEGS]
        super().__init__(m, d, **kw)

    def clearance(self, p, R):
        corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * s03.BOX
        pts = p + corners @ R.T
        c = min(z - self.terrain.z(x, y) for x, y, z in pts)
        ch = p + R @ s03.CHIN[0]
        return min(c, ch[2] - s03.CHIN[1] - self.terrain.z(ch[0], ch[1]))

    def path(self, pp, rr, PP, ww):
        N = len(pp)
        Q, q = np.empty((N, 12)), self.q_ref
        for k in range(N):
            if k % 25 == 0 or k == N - 1:                 # ponytail: guard every 50 ms of plan, the body moves < 5 mm in that time
                c = self.clearance(pp[k], rpy_to_R(rr[k]))
                if c < s03.MIN_CLEARANCE:
                    raise Rejected('clearance', f'predicted trunk clearance {c:.4f} m < {s03.MIN_CLEARANCE} m')
            q = Q[k] = self.ik(pp[k], rr[k], PP[k], q)
        return dict(Q=Q, p=pp, rpy=rr, P=PP, w=ww, support=np.ones(N))

    def sample(self):
        s = super().sample()
        v6, v = np.zeros(6), np.zeros((4, 3))
        for i, g in enumerate(self.vid):
            if not np.isnan(s['cp'][i, 0]):               # velocity of the material point of the foot at the contact
                mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_GEOM, g, v6, 0)
                v[i] = v6[3:] + np.cross(v6[:3], s['cp'][i] - s['feet'][i])
        s['vcp'] = v
        return s


# ---- spawning ----------------------------------------------------------------------------------------------------------------

def place_on_terrain(m, d, terrain, q, xy=(0.0, 0.0), rpy=(0.0, 0.0, 0.0)):
    """Base at xy with attitude rpy, joints q, lowered until the lowest foot sphere touches the terrain under it."""
    idx = sim.index(m)
    mujoco.mj_resetData(m, d)
    d.qpos[:2], d.qpos[2] = xy, 1.0
    mujoco.mju_mat2Quat(d.qpos[3:7], rpy_to_R(rpy).ravel())
    d.qpos[idx.qpos] = q
    mujoco.mj_kinematics(m, d)
    gap = min(z - terrain.z(x, y) - terrain.centre_offset((x, y)) for x, y, z in d.geom_xpos[idx.feet])
    d.qpos[2] -= gap
    mujoco.mj_forward(m, d)


def spawn(scene, xy=(0.0, 0.0), level=True, rec=None, cls=None):
    """Load a scene, rest the robot on the terrain (stage 3 rest: Q_REST, soft joint PD), stand up (stage 3 stand_up), and,
    on a slope, level the trunk. The rest pose is aligned with the ground plane under the robot, so all four feet touch.
    Returns (m, d, pose, terrain)."""
    m = mujoco.MjModel.from_xml_path(str(scene))
    m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    d = mujoco.MjData(m)
    terrain = Terrain(m)
    g = terrain.slope(xy)
    rpy0 = (np.arctan(g[1]), -np.arctan(g[0]), 0.0)
    place_on_terrain(m, d, terrain, s03.Q_REST, xy, rpy0)
    pose = (cls or TerrainPosture)(m, d, terrain, rec=rec)
    pose.joint_move(s03.Q_REST, 2.0, kp=40.0, kd=2.0, support=(0.0, 0.0))
    s03.stand_up(pose)
    if level and np.abs(rpy0).max() > 1e-4:
        pose.set_body_pose(rpy=(0.0, 0.0, pose.rpy[2]), T=1.5)
        pose.hold(0.5)
    pose.H0 = pose.p[2] - ground_plane(pose.P, pose.p[:2])[0]
    return m, d, pose, terrain


# ---- crawl -------------------------------------------------------------------------------------------------------------------

def ground_plane(P, xy):
    """Least-squares plane z = a + b x + c y through the four foot targets: (height at xy, dz/dx, dz/dy)."""
    A = np.c_[np.ones(4), P[:, 0], P[:, 1]]
    a, b, c = np.linalg.lstsq(A, P[:, 2], rcond=None)[0]
    return a + b * xy[0] + c * xy[1], b, c


def body_target(pose, P, xy, follow_pitch=True, follow_roll=False):
    """Body position and attitude for CoM projection xy with feet P: height H0 above the foot plane, pitch along the foot
    plane (follow_pitch), roll level unless follow_roll. Fixed-point iteration because the legs move the CoM too."""
    _, b, c = ground_plane(P, xy)
    rpy = np.array([np.arctan(c) if follow_roll else 0.0, -np.arctan(b) if follow_pitch else 0.0, pose.rpy[2]])
    p = pose.p.copy()
    for _ in range(6):
        p[2] = ground_plane(P, p[:2])[0] + pose.H0
        p[:2] += np.asarray(xy) - pose.com_world(p, rpy, P)[:2]
    return p, rpy


def com_target(pose, leg, margin, bias=0.0):
    """Point closest to the current CoM projection, pushed `bias` m forward, that lies `margin` inside the triangle of the
    three feet other than `leg` (SLSQP, as in stage 3 com_into_triangle)."""
    from scipy.optimize import minimize
    tri = pose.P[np.array(LEGS) != leg, :2]
    c = pose.com_world(pose.p, pose.rpy)[:2] + [bias, 0.0]
    cons = {'type': 'ineq', 'fun': lambda x: support_margin(tri, x) - margin}
    return minimize(lambda x: np.sum((x - c) ** 2), tri.mean(0), constraints=[cons], method='SLSQP').x


def swing_path(pose, i, xy1, T, clearance):
    """Foot i from its target to xy1 (terrain height + sphere centre offset): up over the first 35 %, across between 20 % and
    80 %, down over the last 35 %; the top is `clearance` above the highest terrain under the straight line. Returns (N, 3)."""
    tr = pose.terrain
    p0 = pose.P[i].copy()
    z1 = tr.foot_z(xy1) + tr.centre_offset(xy1) + pose.sink
    line = [p0[:2] + u * (np.asarray(xy1) - p0[:2]) for u in np.linspace(0, 1, 11)]
    top = max(max(tr.foot_z(x) for x in line) + R_FOOT, p0[2], z1) + clearance
    N = max(2, int(round(T / DT)))
    tau = np.arange(1, N + 1) / N
    mj = lambda u: (lambda s: 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)(np.clip(u, 0, 1))  # noqa: E731
    sh = mj((tau - 0.2) / 0.6)
    z = np.where(tau < 0.5, p0[2] + (top - p0[2]) * mj(tau / 0.35), top + (z1 - top) * mj((tau - 0.65) / 0.35))
    return np.c_[p0[0] + sh * (xy1[0] - p0[0]), p0[1] + sh * (xy1[1] - p0[1]), z]


class Fell(RuntimeError):
    pass


def check_upright(pose, max_tilt_deg=20.0):
    """Raise Fell if the trunk or a leg (not a foot) touches the terrain, or roll or pitch is more than max_tilt_deg away
    from the reference attitude."""
    if s03.other_contacts(pose.m, pose.d):
        m, d, feet = pose.m, pose.d, set(pose.idx.feet)
        names = sorted({mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) for c in d.contact[:d.ncon]
                        for g in (c.geom1, c.geom2) if m.geom_bodyid[g] > 0 and g not in feet})
        raise Fell(f'body contact: {", ".join(names)}')
    e = np.rad2deg(R_to_rpy(sim.base_pose(pose.d)[2])[:2] - pose.rpy[:2])
    if np.abs(e).max() > max_tilt_deg:
        raise Fell(f'roll, pitch {e.round(1)} deg from the reference')


def crawl_step(pose, leg, L, margin=0.04, clearance=0.04, T=(0.8, 0.3, 0.8, 0.3), follow_pitch=True, follow_roll=False,
               bias=0.02, events=None):
    """One leg of the crawl: shift, unload, swing to (x + L, y), load. Appends (leg, phase, t0, t1) to events."""
    i = LEGS.index(leg)
    ev = events if events is not None else []
    t = pose.d.time
    xy = com_target(pose, leg, margin, bias)
    p, rpy = body_target(pose, pose.P, xy, follow_pitch, follow_roll)
    pose.move(T[0], p=p, rpy=rpy); check_upright(pose); ev.append((leg, 'shift', t, pose.d.time)); t = pose.d.time
    w = pose.w.copy(); w[i] = 0.0
    pose.move(T[1], w=w); check_upright(pose); ev.append((leg, 'unload', t, pose.d.time)); t = pose.d.time
    target = pose.P[i, :2] + [L, 0.0]
    path = swing_path(pose, i, target, T[2], clearance)
    N = len(path)
    PP = np.repeat(pose.P[None], N, 0); PP[:, i] = path
    pose.execute(pose.path(np.tile(pose.p, (N, 1)), np.tile(pose.rpy, (N, 1)), PP, np.tile(pose.w, (N, 1))))
    check_upright(pose); ev.append((leg, 'swing', t, pose.d.time)); t = pose.d.time
    w = pose.w.copy(); w[i] = 1.0
    pose.move(T[3], w=w); check_upright(pose); ev.append((leg, 'load', t, pose.d.time))
    return ev


def crawl(pose, x_goal, L=0.10, max_cycles=40, **kw):
    """Crawl until the body reference passes x_goal. Returns (events, outcome): outcome 'done', or the reason it stopped
    ('fell: ...', 'rejected: ...', 'max_cycles')."""
    events = []
    pose.sink = np.mean([P[2] - pose.terrain.foot_z(P) - pose.terrain.centre_offset(P) for P in pose.P])   # soft-contact sinkage, < 0
    pose.c_off = pose.com_world(pose.p, pose.rpy)[:2] - pose.P[:, :2].mean(0)
    try:
        for _ in range(max_cycles):
            for leg in ORDER:
                crawl_step(pose, leg, L, events=events, **kw)
            if pose.p[0] >= x_goal:
                xy = pose.P[:, :2].mean(0) + pose.c_off
                p, rpy = body_target(pose, pose.P, xy, kw.get('follow_pitch', True), kw.get('follow_roll', False))
                pose.move(0.8, p=p, rpy=rpy); pose.hold(0.5); check_upright(pose)
                return events, 'done'
        return events, 'max_cycles'
    except Fell as e:
        return events, f'fell: {e}'
    except Rejected as e:
        return events, f'rejected: {e.reason}'



# ---- trot --------------------------------------------------------------------------------------------------------------------

class TrotPosture(TerrainPosture):
    """TerrainPosture for two-foot support. Stage 3 force_distribution needs three loaded feet (with two, A W A^T is
    singular), so this torque() is stage 3 Posture.torque with the vertical forces of the loaded feet from the least-squares
    solution of [1; dx; dy] f = [m g; 0; 0]: the weight is carried exactly, the moment about the diagonal is not (the CoM is
    off the support line) and the trunk rocks a little about it."""

    def torque(self, qd, dqd, w, support, kp, kd):
        d = self.d
        q, dq = d.qpos[self.idx.qpos], d.qvel[self.idx.qvel]
        R = sim.base_pose(d)[2]
        c = R @ self.com_body(q)
        dxy = np.array([(R @ L.fk(q[3 * i:3 * i + 3]))[:2] for i, L in enumerate(self.L)]) - c[:2]
        st = np.asarray(w) > 0
        f = np.zeros(4)
        if support > 0 and st.any():
            A = np.vstack([np.ones(4), dxy.T])[:, st]
            f[st] = np.maximum(np.linalg.lstsq(A, [support * self.M * -self.g[2], 0.0, 0.0], rcond=None)[0], 0.0)
        tau = kp * (qd - q) + kd * (dqd - dq) + self.b * dqd
        gb = R.T @ self.g
        for i, L in enumerate(self.L):
            qi = q[3 * i:3 * i + 3]
            L.g = gb
            tau[3 * i:3 * i + 3] += L.gravity(qi) - L.jacobian(qi).T @ (R.T @ [0.0, 0.0, f[i]])
        return tau


PAIRS = (('FL', 'RR'), ('FR', 'RL'))


def trot(pose, x_goal, v=0.2, Ts=0.25, clearance=0.05, ramp=4, max_steps=200, follow_pitch=True):
    """Trot: the diagonal pairs swing in turn for Ts seconds each, no four-foot phase. The body reference moves at v
    (reached over the first `ramp` half-cycles); each swing foot lands at its standing offset from where the body will be
    at touchdown plus v Ts / 2 ahead (half the stance travel, so the foot is under its hip at mid-stance). Body height and
    pitch follow the plane of the landing targets. Returns (events, outcome) like crawl()."""
    tr, events = pose.terrain, []
    pose.sink = np.mean([P[2] - tr.foot_z(P) - tr.centre_offset(P) for P in pose.P])
    off = pose.P[:, :2] - pose.p[:2]
    N = int(round(Ts / DT))
    s = (np.arange(1, N + 1) / N)[:, None]
    try:
        for k in range(max_steps):
            sw = [LEGS.index(l) for l in PAIRS[k % 2]]
            vk = v * min(1.0, (k + 1) / ramp)
            p1 = pose.p + [vk * Ts, 0.0, 0.0]
            PP = np.repeat(pose.P[None], N, 0)
            for i in sw:
                PP[:, i] = swing_path(pose, i, p1[:2] + off[i] + [vk * Ts / 2, 0.0], Ts, clearance)
            p1[2], b, _ = ground_plane(PP[-1], p1[:2])
            p1[2] += pose.H0
            r1 = np.array([0.0, -np.arctan(b) if follow_pitch else 0.0, pose.rpy[2]])
            w = np.ones(4); w[sw] = 0.0
            t = pose.d.time
            pose.execute(pose.path(pose.p + s * (p1 - pose.p), pose.rpy + s * (r1 - pose.rpy), PP, np.tile(w, (N, 1))))
            check_upright(pose)
            events.append(('-'.join(PAIRS[k % 2]), 'swing', t, pose.d.time))
            if pose.p[0] >= x_goal and k % 2 == 1:
                pose.move(0.4, w=np.ones(4)); pose.hold(0.5); check_upright(pose)    # stop: four feet loaded, body still
                return events, 'done'
        return events, 'max_steps'
    except Fell as e:
        return events, f'fell: {e}'
    except Rejected as e:
        return events, f'rejected: {e.reason}'


# ---- disturbances and video ---------------------------------------------------------------------------------------------------

class Push:
    """A horizontal force F (N, world) on the trunk for dur seconds from t0, through d.xfrc_applied: the impulse is F dur.
    It is an external disturbance, stated in the task, not a support. Set it as pose.rec (Posture calls it after every
    physics step); it forwards the call to an optional recorder."""

    def __init__(self, m, t0, F, dur, rec=None):
        self.base = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'base')
        self.t0, self.F, self.dur, self.rec, self.impulse = t0, np.asarray(F, float), dur, rec, 0.0

    def __call__(self, m, d):
        on = self.t0 - 1e-9 <= d.time < self.t0 + self.dur - 1e-9
        d.xfrc_applied[self.base, :3] = self.F if on else 0.0
        self.impulse += float(np.linalg.norm(self.F)) * m.opt.timestep if on else 0.0     # acts during the next step
        if self.rec is not None:
            self.rec(m, d)


class Lapse(sim.Recorder):
    """sim.Recorder writing one frame per speed / fps seconds of sim time, so the video plays `speed` times faster; frames
    before t_skip are dropped. segment(t_skip) starts a new piece in the same file (for a second trial whose clock restarts)."""

    def __init__(self, m, mp4, speed=1.0, t_skip=0.0, **kw):
        super().__init__(m, mp4, **kw)
        self.speed, self.t_skip, self.n0 = speed, t_skip, 0

    def segment(self, t_skip):
        self.t_skip, self.n0 = t_skip, self.n

    def __call__(self, m, d):
        if (d.time - self.t_skip) / self.speed + 1e-9 < (self.n - self.n0) / self.fps:
            return None
        t = d.time
        d.time = self.n / self.fps                   # ponytail: sim.Recorder times frames by d.time; hand it the video clock
        try:
            return super().__call__(m, d)
        finally:
            d.time = t


def finish(rec, d, png, root, meas):
    """Close the video, write a still of d, return (meas, [relative output paths])."""
    mp4 = rec.close()
    still = rec.still(d, png) if d is not None else None
    rec.__exit__()
    return meas, [str(p.relative_to(root)) for p in (mp4, still) if p]


def model_for(scene):
    m = mujoco.MjModel.from_xml_path(str(scene))
    m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    return m
