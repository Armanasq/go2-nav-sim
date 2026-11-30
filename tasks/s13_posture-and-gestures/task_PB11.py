"""PB11 tap the ground with one foot, three times, detect each contact from the foot force, estimate the pad height, and report
a miss when the pad is not there.

Sequence (motionlab.sequence): com_shift('FL'), the tap skill (this file), return_to_stand. The tap skill is event driven: the
foot descends at V_DOWN until the FL foot force passes F_ON (module 11 hysteresis, 12 N on, 3 N off), retracts RETRACT above the
detected height, and repeats. The reference is a straight-line foot path in a world-aligned frame at the base origin, converted
to joints with module 04's closed-form IK, tracked by module 07's stance computed torque with a stiff gain on the tapping leg.
The floor height is estimated from the three stance feet (kinematics, IMU attitude, force sinkage), never read from the world.

run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec', 'details'}. Thresholds: acceptance.json['PB11']."""
import pathlib
import sys

import matplotlib.pyplot as plt
import mujoco
import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules'), str(pathlib.Path(__file__).resolve().parent)]
import motionlab as ml  # noqa: E402                                      (puts the module directories on sys.path)
import balance as B  # noqa: E402                                      module 08
import control as C  # noqa: E402                                      module 07
import common  # noqa: E402
import scenes  # noqa: E402
import figstyle as fs  # noqa: E402
import sim  # noqa: E402
from dynamics import Tree, from_mj_vel  # noqa: E402                    module 05
from motionlab.skill import F_OFF, F_ON, _feet  # noqa: E402            module 11 hysteresis levels
from motionlab.trajectory import DT, Traj, scaling  # noqa: E402

RF = sim.FOOT_RADIUS
PAD_TOP = scenes.PAD_TOP                        # m, the pad height the robot is told (the task says 0.03 m)
C_TOUCH = PAD_TOP + RF                          # m, foot-centre height above the floor at first touch of the pad
RETRACT, STROKE, V_DOWN, T_RAMP, T_UP, T_STOP, V_PLANT = 0.05, 0.020, 0.40, 0.08, 0.20, 0.016, 0.12     # m, m, m/s, s, s, s, m/s
C_HI, C_LIM = C_TOUCH + RETRACT, C_TOUCH - STROKE             # m, retract height; stroke limit (0.032 m)
COM_MARGIN = 0.06                               # m, com_shift target: the tap and the leg's own motion take 8 to 15 mm off it (tuning runs)
F_PLANT = 20.0                                  # N, the FL foot is planted when it carries this much (return_to_stand needs 12 N)
SINK_A, SINK_B, TAU_FLOOR = 0.00741, 0.151, 0.05        # static sinkage law of a loaded foot, floor-estimate filter (s): PB11_calibrate.py
DELTA_DET = 0.00907                             # m, pad: sinkage of the foot centre at the 12 N detection at V_DOWN, minus the floor-estimate bias (PB11_calibrate.py)
PAD_XY = (0.285, 0.142)                         # m, pad centre in the world with the base at the origin (scenes.PAD_XY is 0.27: see build())
WN_ST, WN_FL, ZETA = 20.0, 160.0, 1.0            # rad/s, stance legs (module 07 STANCE_CT), tapping leg
H_FD = DT                                       # s, step of the finite differences of the reference

SPEC = dict(name='tap_the_ground', kind='event', controller=dict(type='tap', wn_st=WN_ST, wn_fl=WN_FL, zeta=ZETA),
            v_down=V_DOWN, retract=RETRACT, stroke=STROKE, f_on=F_ON, f_off=F_OFF, taps=3, pad_top_told=PAD_TOP, pad_xy=PAD_XY,
            sink_law=dict(a=SINK_A, b=SINK_B), delta_det=DELTA_DET)


# ---- 1-D profiles along a straight path: p(tau) = P0 + u L(tau), with L, L', L'' analytic ---------------------------------

def sink(F):
    """Penetration (m) of a foot sphere into a flat surface under a normal force F (N): delta = a F^b, fitted to the three stance
    feet of the tuning seeds (results/PB11_calibration.json) (MuJoCo's impedance grows with penetration, so a spring is a poor model)."""
    return SINK_A * max(float(F), 1.0) ** SINK_B


def _S(x):
    """Integral of the quintic velocity profile s(x) = 10 x^3 - 15 x^4 + 6 x^5 on [0, x]: 2.5 x^4 - 3 x^5 + x^6."""
    return 2.5 * x ** 4 - 3 * x ** 5 + x ** 6


class Seg:
    """A straight segment from P0 along unit vector u with path length L(tau), tau seconds after t0."""
    def __init__(self, t0, P0, kind, **kw):
        self.t0, self.P0, self.kind, self.kw = t0, np.asarray(P0, float), kind, kw
        self.u = np.asarray(kw.get('u', [0, 0, -1.0]), float)

    def L(self, tau):
        k, kw = self.kind, self.kw
        if k == 'rest':                                          # rest to rest over D in T (quintic)
            s, s1, s2, _ = scaling('quintic', tau / kw['T'])
            return kw['D'] * float(s), kw['D'] * float(s1) / kw['T'], kw['D'] * float(s2) / kw['T'] ** 2
        if k == 'down':                                          # ramp to v in Tr, constant, optional ramp down to rest at D
            v, Tr, D, Td = kw['v'], kw['Tr'], kw['D'], kw['Td']
            tc = (D - v * (Tr + Td) / 2) / v
            if tau <= 0:
                return 0.0, 0.0, 0.0
            if tau < Tr:
                s, s1, s2, _ = scaling('quintic', tau / Tr)
                return v * Tr * float(_S(tau / Tr)), v * float(s), v * float(s1) / Tr
            if tau < Tr + tc or Td == 0:
                return v * Tr / 2 + v * (tau - Tr), v, 0.0
            x = (tau - Tr - tc) / Td
            if x >= 1:
                return D, 0.0, 0.0
            s, s1, _, _ = scaling('quintic', x)
            return v * Tr / 2 + v * tc + v * Td * (x - float(_S(x))), v * (1 - float(s)), -v * float(s1) / Td
        if k == 'hermite':                                       # p(0)=0, p'(0)=v0, p''(0)=0 -> p(T)=D, p'(T)=0, p''(T)=0
            T, D, v0 = kw['T'], kw['D'], kw['v0']
            if tau >= T:
                return D, 0.0, 0.0
            a3, a4, a5 = np.linalg.solve([[T ** 3, T ** 4, T ** 5], [3 * T ** 2, 4 * T ** 3, 5 * T ** 4], [6 * T, 12 * T ** 2, 20 * T ** 3]],
                                         [D - v0 * T, -v0, 0.0])
            return (v0 * tau + a3 * tau ** 3 + a4 * tau ** 4 + a5 * tau ** 5, v0 + 3 * a3 * tau ** 2 + 4 * a4 * tau ** 3 + 5 * a5 * tau ** 4,
                    6 * a3 * tau + 12 * a4 * tau ** 2 + 20 * a5 * tau ** 3)
        raise ValueError(k)

    def __call__(self, t):
        tau = t - self.t0
        if tau < 0 and self.kind == 'hermite':                   # the finite differences of the reference look back one step: continue the
            L, L1, L2 = self.kw['v0'] * tau, self.kw['v0'], 0.0   # previous segment's velocity instead of clamping (a clamp is a 100 m/s^2 spike)
        else:
            L, L1, L2 = self.L(max(tau, 0.0))
        return self.P0 + self.u * L, self.u * L1, self.u * L2

    @property
    def T(self):
        k, kw = self.kind, self.kw
        if k in ('rest', 'hermite'):
            return kw['T']
        v, Tr, D, Td = kw['v'], kw['Tr'], kw['D'], kw['Td']
        return Tr + (D - v * (Tr + Td) / 2) / v + Td

    @property
    def end(self):
        return self(self.t0 + self.T)[0]


def seg_to(t0, P0, P1, T):
    D = float(np.linalg.norm(np.asarray(P1) - P0)); u = (np.asarray(P1) - P0) / max(D, 1e-12)
    return Seg(t0, P0, 'rest', u=u, D=D, T=T)


def seg_down(t0, P0, c_stop, v=V_DOWN, Td=0.0):
    return Seg(t0, P0, 'down', u=[0, 0, -1.0], v=v, Tr=T_RAMP, D=float(P0[2] - c_stop), Td=Td)


# ---- the event-driven tap controller -----------------------------------------------------------------------------------------

class Tap:
    """One run of the tap skill. Positions are in the world-aligned frame at the base origin, z measured as foot-centre height c
    above the estimated floor surface (c = RF + sinkage-free), so the references do not depend on the base height."""
    def __init__(self, m, world='tap', wn_fl=WN_FL, wn_st=WN_ST, zeta=ZETA, v_down=V_DOWN, home_press=0.004, t_stop=T_STOP, t_up=T_UP):
        self.t_stop, self.t_up = t_stop, t_up
        self.m, self.world, self.wn_fl, self.wn_st, self.zeta, self.v_down = m, world, wn_fl, wn_st, zeta, v_down
        self.home_press = home_press
        self.L = ml.legs(m)
        self.T, self.idx = Tree(m), sim.index(m)
        self.weight = float(m.body_mass.sum() * 9.81)
        self.pad_gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'pad')
        self.n = 0
        self.phase, self.on, self.taps, self.miss = 'init', False, [], None
        self.log = []                                            # per-step rows: t, phase, Fz_FL, z_FL, Fz_stance(3), margin, pad contact
        self.k_tap = 0
        self.finished = False
        self.floor_c = None
        self.floor_f = None
        self.seg = None
        self.q_hold = None

    # frames ----------------------------------------------------------------------------------------------------------------
    def _R(self, d):
        return sim.base_pose(d)[2]

    def floor_rel(self, d, R, F):
        """Height of the floor surface above the base origin along world z: each stance foot sits at its centre height minus the
        radius plus its sinkage sink(F). Mean over the three planted feet."""
        zs = [(R @ self.L[i].fk(d.qpos[7 + 3 * i:10 + 3 * i]))[2] - RF + sink(F[i]) for i in self.stance]
        z = float(np.mean(zs))
        self.floor_f = z if self.floor_f is None else self.floor_f + (z - self.floor_f) * min(1.0, self.m.opt.timestep / TAU_FLOOR)
        return self.floor_f

    def to_joint(self, p_rel, R, q_prev):
        sol = self.L[0].ik_closed_form(R.T @ p_rel)
        if not len(sol):
            return q_prev
        return sol[np.argmin(np.abs(sol - q_prev).sum(1))]

    # state machine --------------------------------------------------------------------------------------------------------
    def new(self, name, seg, t):
        self.phase, self.seg, self.t_ph = name, seg, t

    def step(self, d, t, R, F, floor):
        """Advance the machine; returns nothing. c is the measured FL foot-centre height above the floor estimate."""
        q = d.qpos[7:10]
        pr = R @ self.L[0].fk(q)
        c = pr[2] - floor
        Fl = F[0]
        self.foot_vz = float((R @ (self.L[0].jacobian(q) @ d.qvel[6:9]))[2])           # m/s, foot velocity from the encoders
        was_on = self.on
        self.on = Fl > F_ON if not self.on else Fl > F_OFF          # module 11 hysteresis
        rose = self.on and not was_on
        ph = self.phase
        ref_c = self.seg(t)[0][2] if self.seg is not None else c
        if ph == 'init':
            self.p0_xy, self.c_home = pr[:2].copy(), float(c)
            p0, _, R0 = sim.base_pose(d)
            pad_w = np.array([*PAD_XY, 0.0])
            self.pad_xy = (pad_w - p0)[:2]                       # base origin to pad centre, world axes, localised pad
            self.new('lift', seg_to(t, [*pr[:2], c], [*pr[:2], C_HI], 0.35), t)
        elif ph == 'lift' and t - self.t_ph >= self.seg.T:
            P = self.seg.end
            self.new('over', seg_to(t, P, [*self.pad_xy, P[2]], 0.45), t)
        elif ph == 'over' and t - self.t_ph >= self.seg.T:
            self.start_down(t, self.seg.end)
        elif ph == 'down':
            if rose:
                self.detect(d, t, c, Fl, floor)
            elif ref_c <= C_LIM + 1e-6 and t - self.t_ph >= self.seg.T:
                self.miss = dict(t=float(t), c_ref=float(ref_c), c=float(c))
                P = self.seg.end
                self.new('hold', seg_to(t, P, P, 0.1), t)
        elif ph == 'stop' and t - self.t_ph >= self.seg.T:
            P = self.seg.end
            self.new('up', Seg(t, P, 'hermite', u=[0, 0, 1.0], T=self.t_up, D=self.taps[-1]['c_det'] + RETRACT - P[2], v0=0.0), t)
        elif ph == 'up' and t - self.t_ph >= self.seg.T:
            if self.k_tap < 3:
                self.start_down(t, self.seg.end)
            else:
                P = self.seg.end
                self.new('back', seg_to(t, P, [*self.p0_xy, P[2]], 0.45), t)
        elif ph == 'hold' and t - self.t_ph >= self.seg.T:
            P = self.seg.end
            self.new('up', Seg(t, P, 'hermite', u=[0, 0, 1.0], T=0.25, D=C_HI - P[2], v0=0.0), t)
            self.k_tap = 3                                       # after a miss there are no more taps; go home
        elif ph == 'back' and t - self.t_ph >= self.seg.T:
            self.new('plant', seg_down(t, self.seg.end, 0.0, v=V_PLANT), t)
        elif ph == 'plant':
            if rose and self.floor_c is None:
                self.floor_c, self.t_floor = c, t
                P = np.array([*self.p0_xy, c])
                self.new('press', seg_to(t, P, [*P[:2], self.c_home - self.home_press], 0.3), t)
        elif ph == 'press' and t - self.t_ph >= self.seg.T + 0.1 and Fl >= F_PLANT:
            self.phase = 'done'; self.finished = True
        return c, ref_c

    def start_down(self, t, P):
        c_stop = C_LIM
        self.new('down', seg_down(t, P, c_stop, v=self.v_down, Td=0.05), t)
        self.t_down = t

    def detect(self, d, t, c, Fl, floor):
        pad_est = c - RF + DELTA_DET                          # pad top above the floor surface: centre height minus radius plus the sinkage at 12 N
        self.k_tap += 1
        self.taps.append(dict(t_det=float(t), c_det=float(c), F_det=float(Fl), pad_est=float(pad_est)))
        # the reference stops from where it is, in t_stop, and the retract starts from that stop (a reset to the measured foot, or a
        # step to rest, is a one-step torque impulse that shakes the stance feet)
        P, v0 = self.seg(t)[0], self.seg(t)[1][2]
        self.new('stop', Seg(t, P, 'hermite', u=[0, 0, 1.0], T=self.t_stop, D=v0 * self.t_stop / 2, v0=v0), t)

    # controller ------------------------------------------------------------------------------------------------------------
    def factory(self, m, ref):
        dt = m.opt.timestep
        kp = np.r_[np.full(3, self.wn_fl ** 2), np.full(9, self.wn_st ** 2)]
        kd = np.r_[np.full(3, 2 * self.zeta * self.wn_fl), np.full(9, 2 * self.zeta * self.wn_st)]
        idx = self.idx
        self.t0 = None

        def ctrl(m, d):
            if self.t0 is None:
                self.t0 = d.time
            t = d.time - self.t0
            R = self._R(d)
            F = sim.foot_forces(m, d)[:, 2]
            self.stance = [1, 2, 3]
            floor = self.floor_rel(d, R, F)
            c, ref_c = self.step(d, t, R, F, floor)
            pos = lambda x: self.seg(x)[0] + np.array([0, 0, floor])  # noqa: E731
            q_d = self.to_joint(pos(t), R, d.qpos[7:10])
            q_plus, q_minus = self.to_joint(pos(t + H_FD), R, q_d), self.to_joint(pos(t - H_FD), R, q_d)
            v_d = (q_plus - q_minus) / (2 * H_FD)
            a_d = (q_plus - 2 * q_d + q_minus) / H_FD ** 2
            Q = np.r_[q_d, d.qpos[10:]]; V = np.r_[v_d, np.zeros(9)]; A = np.r_[a_d, np.zeros(9)]
            # stance legs hold the posture they have; the planted feet stay where they are
            if self.q_hold is None:
                self.q_hold = d.qpos[10:].copy()
            Q[3:] = self.q_hold
            tau = C.stance_computed_torque(self.T, d.qpos.copy(), from_mj_vel(d.qpos, d.qvel), Q, V, A, kp, kd,
                                           _feet(m, d, idx, np.array(self.stance)), 2.0, dt)[0]
            ref(d)                                                # advances the motionlab Player clock over the nominal plan
            self.log_row(m, d, t, F, c, ref_c)
            return tau
        return ctrl

    def log_row(self, m, d, t, F, c, ref_c):
        self.n += 1
        pad = 0.0
        if self.pad_gid >= 0:
            for i in range(d.ncon):
                cc = d.contact[i]
                if self.pad_gid in (cc.geom1, cc.geom2) and self.idx.feet[0] in (cc.geom1, cc.geom2) and cc.dist <= 0:
                    pad = 1.0
        marg = np.nan
        if self.phase not in ('init', 'press', 'done') and self.n % 5 == 0:
            P = sim.foot_positions(m, d)
            marg = B.margin(B.com(self.T, d.qpos), B.hull(P[1:, :2]))
        zf = sim.foot_positions(m, d)[0, 2]
        self.log.append([t, ['init', 'lift', 'over', 'down', 'up', 'hold', 'back', 'plant', 'press', 'done', 'stop'].index(self.phase), F[0], zf, ref_c,
                         *F[1:], marg, pad, c, *sim.foot_positions(m, d)[1:, 2], *sim.foot_positions(m, d)[0, :2], self.foot_vz, *d.actuator_force[self.idx.act][:3]])


def three_down(m, d):
    """Precondition of the tap skill: the three feet that stay down are loaded, tilt below 5 deg, base still."""
    F = sim.foot_forces(m, d)[:, 2]
    ok, why = ml.standing(m, d)
    if F[1:].min() < F_ON:
        return False, f'stance foot unloaded (min Fz {F[1:].min():.1f} N)'
    if why.startswith('tilted') or why == 'base moving':
        return False, why
    return True, ''


# ---- worlds: scenes.py's pad moved 15 mm further from the foot (see build) --------------------------------------------------------

def build(name):
    """MjModel and MjData of the PB11 world: the Go2 scene plus a static box 'pad' whose top is PAD_TOP above the floor ('tap') or
    scenes.PAD_SINK lower ('tap_missing'). scenes.build('tap') puts the pad at x = 0.27 m, whose near edge (0.22 m) is 4 mm
    inside the foot (centre 0.2018 m, radius 0.022 m) of tuning seed 2 after its +-0.03 rad joint offsets: the robot would start
    against the pad. The pad is at PAD_XY here, near edge 0.235 m, 11 mm clear of that foot."""
    spec = mujoco.MjSpec.from_file(common.require_model(scene=True))
    top = PAD_TOP - (scenes.PAD_SINK if name == 'tap_missing' else 0.0)
    spec.worldbody.add_geom(name='pad', type=mujoco.mjtGeom.mjGEOM_BOX, size=[*scenes.PAD_HALF, 0.05],
                            pos=[*PAD_XY, top - 0.05], rgba=[0.8, 0.3, 0.3, 1])
    m = spec.compile()
    m.vis.global_.offwidth, m.vis.global_.offheight = max(m.vis.global_.offwidth, sim.MAX_W), max(m.vis.global_.offheight, sim.MAX_H)
    return m, mujoco.MjData(m)


class world:
    """with world('tap'): sim.load() returns the PB11 world, so ml.perturbed_start builds it (as scenes.world)."""
    def __init__(self, name):
        self.name = name

    def __enter__(self):
        self.orig, sim.load = sim.load, (lambda scene=True: build(self.name))

    def __exit__(self, *a):
        sim.load = self.orig


# ---- nominal plan for the feasibility check -----------------------------------------------------------------------------------

def nominal(m, d, world_name='tap'):
    """Kinematic plan of the tap skill from the measured start: lift, over the pad, three taps (down to the expected contact height,
    stop, retract; in 'tap_missing' down to the stroke limit, hold, retract), back. Foot centre heights c are relative to the floor
    and the sample times come from the same Seg profiles the controller runs, so ml.check sees the motion the controller will command.
    Stance feet are held at the start joint angles."""
    L0, R, F = ml.legs(m)[0], sim.base_pose(d)[2], sim.foot_forces(m, d)[:, 2]
    q0 = d.qpos[7:].copy()
    floor = float(np.mean([(R @ ml.legs(m)[i].fk(q0[3 * i:3 * i + 3]))[2] - RF + sink(F[i]) for i in (1, 2, 3)]))
    pr = R @ L0.fk(q0[:3]); xy0 = pr[:2]; c0 = pr[2] - floor
    p0 = sim.base_pose(d)[0]; pad = (np.array([*PAD_XY, 0.0]) - p0)[:2]
    segs, t = [], 0.0
    def add(seg):
        nonlocal t
        segs.append(seg); t += seg.T
    add(seg_to(t, [*xy0, c0], [*xy0, C_HI], 0.35)); add(seg_to(t, segs[-1].end, [*pad, C_HI], 0.45))
    c_hit = C_TOUCH + 0.0045                                    # the stop ends 1 mm above first touch: ml.check counts every contact as a collision, and the
    # intended tap is one (the controller goes on to ~0.043 m, where the force passes 12 N)
    for k in range(3 if world_name == 'tap' else 1):
        down = seg_down(t, segs[-1].end, C_LIM if world_name == 'tap_missing' else c_hit, v=V_DOWN, Td=0.05 if world_name == 'tap_missing' else 0.0)
        add(down)
        if world_name == 'tap_missing':
            add(seg_to(t, segs[-1].end, segs[-1].end, 0.1)); P = segs[-1].end
            add(Seg(t, P, 'hermite', u=[0, 0, 1.0], T=0.25, D=C_HI - P[2], v0=0.0))
        else:
            P, v0 = down.end, -V_DOWN
            stop = Seg(t, P, 'hermite', u=[0, 0, 1.0], T=T_STOP, D=v0 * T_STOP / 2, v0=v0); segs.append(stop); t += T_STOP
            add(Seg(t, stop.end, 'hermite', u=[0, 0, 1.0], T=T_UP, D=c_hit + RETRACT - stop.end[2], v0=0.0))
    add(seg_to(t, segs[-1].end, [*xy0, C_HI], 0.45))
    tt = np.arange(0, t + DT / 2, DT); Q = np.tile(q0, (len(tt), 1)); feet = np.full((len(tt), 4, 3), np.nan); un = np.zeros((len(tt), 4), bool)
    starts = np.cumsum([0.0] + [s.T for s in segs])
    q = q0[:3].copy()
    for k, x in enumerate(tt):
        j = min(np.searchsorted(starts, x, side='right') - 1, len(segs) - 1)
        p = segs[j](x)[0] + np.array([0, 0, floor])
        pb = R.T @ p; feet[k, 0] = pb
        sol = L0.ik_closed_form(pb)
        if len(sol):
            q = sol[np.argmin(np.abs(sol - q).sum(1))]
        else:
            un[k, 0] = True
        Q[k, :3] = q
    qd = np.gradient(Q, DT, axis=0); qdd = np.gradient(qd, DT, axis=0)
    return Traj(tt, Q, qd, qdd, np.tile([False, True, True, True], (len(tt), 1)), feet, un)


def tap_skill(tap, world_name='tap'):
    return ml.Skill('tap_the_ground', lambda m, d: nominal(m, d, world_name), tap.factory, precondition=three_down,
                    done=lambda m, d, info: tap.finished, timeout=4.0, safety=ml.Safety(max_tilt_deg=20.0, min_base_height=0.12))


# ---- measurement -----------------------------------------------------------------------------------------------------------------

PH = dict(init=0, lift=1, over=2, down=3, up=4, hold=5, back=6, plant=7, press=8, done=9, stop=10)
CH = dict(t=0, ph=1, F=2, z=3, ref=4, Fst=slice(5, 8), margin=8, pad=9, c=10, zst=slice(11, 14), xy=slice(14, 16), vz=16, tau=slice(17, 20))


def run_one(seed, world_name, entry, rec_factory=None):
    """One seed in one world: perturbed start, com_shift('FL'), the tap skill, return_to_stand. Returns the per-seed record."""
    with world(world_name):
        m, d, cond = ml.perturbed_start(seed, entry['conditions'])
    tap = Tap(m, world_name)
    rec = rec_factory(m) if rec_factory else None
    res = ml.sequence(m, d, [ml.com_shift('FL', margin=COM_MARGIN), tap_skill(tap, world_name), ml.return_to_stand()], rec=rec)
    video = still = None
    if rec is not None:
        video = rec.close(); still = rec.still(d, pathlib.Path(video).with_suffix('.png')) if video else None
        rec.__exit__()
    L = np.array(tap.log) if tap.log else np.zeros((0, 20))
    ok = len(res) == 3 and all(r['status'] == 'success' for r in res)
    out = dict(seed=int(seed), world=world_name, friction_scale=cond['friction_scale'], payload_kg=cond['payload_kg'],
               status=[r['status'] for r in res], reason=[r.get('reason', '') for r in res], success=bool(ok),
               fell=bool(any(r.get('metrics', {}).get('fell', False) for r in res) or any(r['status'] == 'aborted' for r in res)),
               total_s=float(sum(r.get('t_end', r['t_start']) - r['t_start'] for r in res)), taps=tap.taps, miss=tap.miss,
               weight_N=tap.weight, feasibility=res[1].get('feasibility', {}).get('worst') if len(res) > 1 else None)
    if len(L):
        pad = L[:, CH['pad']] > 0
        lat, clear = [], []
        for tp in tap.taps:
            i = int(np.searchsorted(L[:, 0], tp['t_det'])); j = i
            while j > 0 and pad[j - 1]:
                j -= 1
            lat.append(float(tp['t_det'] - L[j, 0]) if pad[i] or pad[max(i - 1, 0)] else float('nan'))
            w = (L[:, 0] >= tp['t_det']) & (L[:, 0] <= tp['t_det'] + 0.30)
            clear.append(float(L[w, CH['z']].max() - L[i, CH['z']]))
        tapph = np.isin(L[:, 1], [PH['down'], PH['stop'], PH['up'], PH['hold']])
        run = np.isin(L[:, 1], [PH[k] for k in ('lift', 'over', 'down', 'up', 'hold', 'back', 'plant', 'stop')])
        atpad = np.isin(L[:, 1], [PH[k] for k in ('over', 'down', 'up', 'hold', 'stop', 'back')])
        mg = L[run, CH['margin']]
        out.update(latency_s=lat, retract_clear_m=clear, pad_err_m=[abs(tp['pad_est'] - PAD_TOP) for tp in tap.taps],
                   peak_force_N=float(L[tapph, CH['F']].max()), stance_min_Fz_N=float(L[run, CH['Fst']].min()),
                   min_margin_m=float(np.nanmin(mg)) if np.isfinite(mg).any() else float('nan'),
                   min_z_at_pad_m=float(L[atpad, CH['z']].min()))
    return out, L


def measure(runs):
    """Worst case over the seeds, for every check key of acceptance.json['PB11'] (README, Measurement)."""
    tp = [r for r in runs if r['world'] == 'tap']; ms = [r for r in runs if r['world'] == 'tap_missing']
    cnt = [len(r['taps']) for r in tp]
    flat = lambda key: [x for r in tp for x in r.get(key, [])]  # noqa: E731
    lat = flat('latency_s')
    return dict(
        success_rate=float(np.mean([r['success'] for r in runs])), n_falls=int(sum(r['fell'] for r in runs)), n_seeds=len(tp),
        taps_detected=int(max(cnt, key=lambda c: abs(c - 3))) if cnt else 0,
        detect_latency_s=float(np.nanmax(lat)) if lat and not np.isnan(lat).all() else float('inf'),
        tap_peak_force_frac_weight=float(max(r['peak_force_N'] / r['weight_N'] for r in tp)),
        pad_height_error_m=float(max(flat('pad_err_m'))) if flat('pad_err_m') else float('inf'),
        retract_clear_m=float(min(flat('retract_clear_m'))) if flat('retract_clear_m') else 0.0,
        min_com_margin_m=float(min(r['min_margin_m'] for r in runs)), stance_foot_min_Fz_N=float(min(r['stance_min_Fz_N'] for r in runs)),
        miss_reported=bool(ms and all(r['miss'] is not None and not r['taps'] for r in ms)),
        miss_foot_min_z_m=float(min(r['min_z_at_pad_m'] for r in ms)) if ms else 0.0,
        total_s=float(max(r['total_s'] for r in runs)))


# ---- figure and run ------------------------------------------------------------------------------------------------------------------

def figure(runs, Ls, path):
    fig, ax = plt.subplots(2, 3, figsize=(13.5, 6.6))
    tp = [(r, L) for r, L in zip(runs, Ls) if r['world'] == 'tap']; ms = [(r, L) for r, L in zip(runs, Ls) if r['world'] == 'tap_missing']
    a = ax[0, 0]
    for r, L in tp:
        a.plot(L[:, 0], L[:, CH['z']] * 1e3, color=fs.C['gt'], lw=0.7)
        for t in r['taps']:
            a.plot(t['t_det'], L[np.searchsorted(L[:, 0], t['t_det']), CH['z']] * 1e3, 'o', ms=3, color=fs.C['est'])
    a.axhline(C_TOUCH * 1e3, color=fs.C['plan'], ls='--', lw=0.9); a.text(0.05, C_TOUCH * 1e3 + 2, 'first touch, 52 mm', fontsize=7.5, color=fs.C['plan'])
    a.set(xlabel='time since the tap skill started (s)', ylabel='front-left foot centre height (mm)', title=f'tap world, {len(tp)} seeds'); a.set_xlim(0, 3.6)
    a = ax[0, 1]
    for r, L in tp:
        pad = L[:, CH['pad']] > 0
        for t in r['taps']:
            i = int(np.searchsorted(L[:, 0], t['t_det'])); j = i
            while j > 0 and pad[j - 1]:
                j -= 1
            w = slice(max(j - 2, 0), i + 4)
            a.plot((L[w, 0] - L[j, 0]) * 1e3, L[w, CH['F']], color=fs.C['est'], lw=0.7)
    a.axhline(F_ON, color=fs.C['bad'], ls=':', lw=0.9); a.axvline(30, color=fs.C['bad'], ls=':', lw=0.9)
    a.text(31, 2, 'latency limit 30 ms', fontsize=7.5, color=fs.C['bad']); a.text(1, F_ON + 1, '12 N', fontsize=7.5, color=fs.C['bad'])
    a.set(xlabel='time since first geometric contact (ms)', ylabel='foot force (N)', title='force build-up at each tap'); a.set_xlim(-4, 40)
    a = ax[0, 2]
    r, L = tp[0]
    for j, c in zip(range(3), (fs.LEGS['FR'], fs.LEGS['RL'], fs.LEGS['RR'])):
        a.plot(L[:, 0], L[:, CH['Fst'].start + j], color=c, lw=0.8, label=('FR', 'RL', 'RR')[j])
    a.plot(L[:, 0], L[:, CH['F']], color=fs.LEGS['FL'], lw=0.8, label='FL (tapping)'); a.axhline(F_ON, color=fs.C['bad'], ls=':', lw=0.9)
    a.set(xlabel='time (s)', ylabel='vertical foot force (N)', title=f'foot forces, seed {r["seed"]}'); a.legend(ncol=2, fontsize=7.5)
    a = ax[1, 0]
    for r, L in ms:
        k = np.isin(L[:, 1], [PH[x] for x in ('over', 'down', 'up', 'hold', 'stop', 'back')])
        a.plot(L[k, 0], L[k, CH['z']] * 1e3, color=fs.C['gt'], lw=0.8)
    a.axhline(C_LIM * 1e3, color=fs.C['plan'], ls='--', lw=0.9); a.axhline(30, color=fs.C['bad'], ls=':', lw=0.9)
    a.text(0.4, C_LIM * 1e3 + 1.5, 'stroke limit 32 mm', fontsize=7.5, color=fs.C['plan']); a.text(0.4, 30 - 3, 'foot below this: no longer a miss (30 mm)', fontsize=7.5, color=fs.C['bad'])
    a.set(xlabel='time (s)', ylabel='foot centre height (mm)', title='tap_missing: the pad is 60 mm lower', ylim=(24, 108))
    a = ax[1, 1]
    for r, L in tp:
        a.scatter(np.full(len(r['taps']), r['seed']) + np.linspace(-0.2, 0.2, len(r['taps'])), [t['pad_est'] * 1e3 for t in r['taps']], s=14, color=fs.C['est'])
    a.axhline(PAD_TOP * 1e3, color=fs.C['plan'], ls='--', lw=0.9); a.axhspan((PAD_TOP - 0.006) * 1e3, (PAD_TOP + 0.006) * 1e3, color=fs.C['fill'], zorder=0)
    a.set(xlabel='seed', ylabel='estimated pad height (mm)', title='pad height at the 12 N detection (band: +-6 mm)'); a.set_ylim(20, 40)
    a = ax[1, 2]
    rows = []
    for r in runs:
        if r['world'] == 'tap':
            rows.append((np.nanmax(r['latency_s']) / 0.03, r['peak_force_N'] / r['weight_N'] / 0.5, max(r['pad_err_m']) / 0.006,
                         F_ON / r['stance_min_Fz_N'], 0.025 / r['min_margin_m'], r['total_s'] / 8.0, 0.03 / min(r['retract_clear_m'])))
    names = ['latency', 'peak force', 'pad error', 'stance Fz', 'CoM margin', 'total time', 'retract']
    for i in range(len(names)):
        v = np.array([x[i] for x in rows])
        a.scatter(np.full(len(v), i) + np.linspace(-0.15, 0.15, len(v)), v, s=12, color=[fs.C['good'] if x <= 1 else fs.C['bad'] for x in v])
    a.axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':'); a.set_xticks(range(len(names)), names, rotation=20)
    a.set(ylabel='value / threshold (1 = limit, lower is better)', title='per seed against the acceptance limits', ylim=(0, 1.2))
    fs.save(fig, path)


def run(args):
    entry = args.entry
    seeds = entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_tap_the_ground.mp4'
    runs, Ls = [], []
    for s in seeds:
        for w in ('tap', 'tap_missing'):
            rf = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.0, azimuth=55, elevation=-14, contacts=True)) \
                if (args.video and s == seeds[0] and w == 'tap') else None
            r, L = run_one(s, w, entry, rf); runs.append(r); Ls.append(L)
    measured = measure(runs)
    name = f'{args.id}_tap_the_ground' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, Ls, args.figures / name)
    per_seed = [{k: (None if isinstance(v, float) and np.isnan(v) else v) for k, v in r.items()} for r in runs]
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, details=dict(spec=SPEC, nominal_plan_check=runs[0].get('feasibility')))
