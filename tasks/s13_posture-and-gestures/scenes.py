"""Worlds and starts of stage 13 (posture, balance and expressive movements).

Every world adds only mocap or static geoms to the Go2 scene, so the model keeps nq = 19 and nv = 18 and motionlab's
d.qpos[7:] / d.qvel[6:] still mean the twelve leg joints.

    plain        the Go2 scene (floor only)
    handshake    plain + a mocap sphere "hand" (PB10); Hand moves it as a spring-mass-damper under the contact force
    tap          plain + a static pad "pad" (PB11) whose top is PAD_TOP above the floor, in front of the FL foot
    tap_missing  the same with the pad sunk 0.06 m: a tap that must report "no contact"

world(name) makes ml.perturbed_start and ml.evaluate build that world; lying_start(seed) is the PB01 start."""
import contextlib
import pathlib
import sys

import mujoco
import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules')]
import common  # noqa: E402
import motionlab as ml  # noqa: E402
import sim  # noqa: E402

Q_REST = np.tile([0.0, 1.36, -2.65], 4)       # stage 3 resting pose (tasks/s03_posture-and-balance/lib.py Q_REST)
HAND0 = np.array([0.30, 0.142, 0.14])         # m, hand centre in the world with the base at the origin (PB10)
HAND_R, HAND_K, HAND_C, HAND_M = 0.035, 150.0, 3.0, 0.25      # m, N/m, N s/m, kg
PAD_XY, PAD_HALF, PAD_TOP, PAD_SINK = (0.27, 0.142), (0.05, 0.05), 0.03, 0.06   # m, in front of the FL foot (0.192, 0.142)


def build(name='plain'):
    """MjModel and MjData of a named world (see the module docstring), offscreen buffer as sim.load."""
    if name == 'plain':
        return sim.load()
    spec = mujoco.MjSpec.from_file(common.require_model(scene=True))
    if name == 'handshake':
        b = spec.worldbody.add_body(name='hand', mocap=True, pos=HAND0.tolist())
        b.add_geom(name='hand', type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[HAND_R, 0, 0], rgba=[0.9, 0.6, 0.2, 1])
    elif name in ('tap', 'tap_missing'):
        top = PAD_TOP - (PAD_SINK if name == 'tap_missing' else 0.0)
        spec.worldbody.add_geom(name='pad', type=mujoco.mjtGeom.mjGEOM_BOX, size=[*PAD_HALF, 0.05],
                                pos=[*PAD_XY, top - 0.05], rgba=[0.8, 0.3, 0.3, 1])
    else:
        raise ValueError(f'unknown world {name!r}')
    m = spec.compile()
    m.vis.global_.offwidth, m.vis.global_.offheight = max(m.vis.global_.offwidth, sim.MAX_W), max(m.vis.global_.offheight, sim.MAX_H)
    return m, mujoco.MjData(m)


@contextlib.contextmanager
def world(name):
    """Inside the block sim.load() returns world `name`, so ml.perturbed_start / ml.evaluate / lying_start build it."""
    orig = sim.load
    sim.load = lambda scene=True: build(name)
    try:
        yield
    finally:
        sim.load = orig


def lying_start(seed, conditions=None):
    """PB01 start: the Go2 in Q_REST (+ N(0, joint_offset_sd) on the joints) on the floor, friction scaled and a payload added
    as ml.perturbed_start does, then settle_s + 1 s under a soft joint PD (kp 40, kd 2, as stage 3's rest) so the trunk carries
    the weight. perturbed_start cannot be used: its settle phase is stance computed torque, which assumes the feet carry it.
    Returns (m, d, condition)."""
    c = {**ml.protocol.CONDITIONS, **(conditions or {})}
    rng = np.random.default_rng(seed)
    m, d = sim.load()
    k, pay = rng.uniform(*c['friction_scale']), rng.uniform(*c['payload_kg'])
    m.geom_friction[:, 0] *= k
    m.body_mass[sim.index(m).base] += pay
    mujoco.mj_setConst(m, d)
    q0 = Q_REST + rng.normal(0, c['joint_offset_sd_rad'], 12)
    sim.place_on_ground(m, d, q0)
    sim.run(m, d, sim.joint_pd(m, q0, kp=40.0, kd=2.0), c['settle_s'] + 1.0)
    return m, d, dict(seed=int(seed), friction_scale=float(k), payload_kg=float(pay), q0=q0.tolist())


class Hand:
    """The PB10 handshake partner: a point mass m on a spring k and damper c about HAND0, moved as a mocap body.
    m x'' = F - k x - c x', x the displacement from home, F the contact force the robot puts on the hand. advance() is
    semi-implicit Euler at the physics step; step(m, d) reads the contact force and moves the mocap body."""
    def __init__(self, m, d, k=HAND_K, c=HAND_C, mass=HAND_M):
        self.k, self.c, self.mass = k, c, mass
        self.gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'hand')
        self.home = d.mocap_pos[0].copy()
        self.x, self.v = np.zeros(3), np.zeros(3)

    def advance(self, F, dt):
        self.v = self.v + dt * (F - self.k * self.x - self.c * self.v) / self.mass
        self.x = self.x + dt * self.v
        return self.x

    def force_on_hand(self, m, d):
        """Sum of the contact forces on the hand geom, world frame, N (mj_contactForce, sign fixed by who is geom1)."""
        F, f6 = np.zeros(3), np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            if self.gid in (c.geom1, c.geom2):
                mujoco.mj_contactForce(m, d, i, f6)
                w = c.frame.reshape(3, 3).T @ f6[:3]          # force that geom1 applies on geom2
                F += w if c.geom2 == self.gid else -w
        return F

    def step(self, m, d):
        F = self.force_on_hand(m, d)
        d.mocap_pos[0] = self.home + self.advance(F, m.opt.timestep)
        return F


def contact_report(m, d):
    """Normal contact force (N) the floor (geom 0) exerts, summed per group: 'feet' (the four foot spheres), 'rump' (any geom of
    the base body), 'front_legs' and 'rear_legs' (non-foot geoms of the hip, thigh and calf bodies: the knee or calf on the floor),
    'other'. Contacts with dist > 0 are counted when they carry force (the base box has a margin). PB04 allows feet + rump;
    PB12 to PB15 allow rump + rear_legs + rear feet and count front_legs + front feet as 'front'."""
    idx, out, f6 = sim.index(m), dict(feet=np.zeros(4), rump=0.0, front_legs=0.0, rear_legs=0.0, other=0.0), np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        if 0 not in (c.geom1, c.geom2):
            continue
        g = int(c.geom2 if c.geom1 == 0 else c.geom1)
        mujoco.mj_contactForce(m, d, i, f6)
        if f6[0] <= 0:
            continue
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or ''
        if g in idx.feet.tolist():
            out['feet'][idx.feet.tolist().index(g)] += f6[0]
        elif m.geom_bodyid[g] == idx.base:
            out['rump'] += f6[0]
        elif name[:2] in ('FL', 'FR'):
            out['front_legs'] += f6[0]
        elif name[:2] in ('RL', 'RR'):
            out['rear_legs'] += f6[0]
        else:
            out['other'] += f6[0]
    out['feet'] = out['feet'].tolist()
    return out
