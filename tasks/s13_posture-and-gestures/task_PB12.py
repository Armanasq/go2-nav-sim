"""PB12 raise both front legs: reduced-contact balance. Stand, sit back onto the rear calves with the feet planted, raise both
front legs (folded up and back, 0.20 m off the floor) for 2 s, lower them, stand.

Why not the PB04 sit: with the rump on the floor the rear hips are 0.05 m above it, and the Go2's rear thigh (-0.52 rad) and calf
(-2.72 rad) limits keep the rear feet behind the CoM, so the front legs always keep 38 to 44 % of the weight (README, Theory). The
rear calves lying on the floor extend the support polygon forward of the CoM; this file plans that posture, checks it with module 08
before anything moves, and holds it with a module 07 PD plus the module 08 GRF QP over every contact point found from geometry.
run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec', 'feasibility'}."""
import pathlib
import sys

import mujoco
import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules')]
import motionlab as ml  # noqa: E402
import balance as B  # noqa: E402
import sim  # noqa: E402
from common import G, axis_angle_R, quat_to_R  # noqa: E402
from dynamics import Tree, from_mj_vel  # noqa: E402
from control import contact_jacobian  # noqa: E402
from motionlab.trajectory import Traj, interpolate, legs  # noqa: E402

STATUS = "built"
ALPHA = np.radians(10.0)                     # rad, nose-up pitch of the sat-back posture
REAR_THIGH, DEPTH = -0.40, 0.003            # rad, m: rear thigh in the sat-back posture; calf pressed this far into the floor in the plan
RAISE = (2.6, -2.7)                         # front thigh and calf of the raised posture (legs folded up and back)
T_SIT, T_RAISE, T_HOLD, T_STAND, T_CALF = 2.0, 2.0, 2.0, 2.5, 0.8   # s
LIFT, BACK, S_LIFT = 0.05, 0.08, 0.75                    # m, m, share of the sit path after which the front feet leave the floor
KP, KD, CTRL_DT, NEAR = 240.0, 4.5, 0.004, 0.004   # N m/rad, N m s/rad, s, m (a geom this close to the floor is a contact)
FRONT, REAR_LEGS = (0, 1), (2, 3)
SPEC = dict(name='raise_both_front_legs', kind='custom', phases=dict(sit=T_SIT, raise_=T_RAISE, hold=T_HOLD, stand=T_STAND),
            alpha_deg=float(np.degrees(ALPHA)), rear_thigh=REAR_THIGH, calf_depth_m=DEPTH, raised=RAISE, controller=dict(type='contact_pdg', kp=KP, kd=KD, ctrl_dt=CTRL_DT),
            safety=dict(max_tilt_deg=40.0, min_base_height=0.10, body_ground=False), precondition='standing', timeout=1.5, tol=0.03)


# ---- plan --------------------------------------------------------------------------------------------------------------------

def Ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def sym_feet(F):
    """Rear feet at the same x (their mean). The start differs by up to 3 cm between the two rear feet (joint offsets), and with
    unequal feet one calf lies on the floor while the other hovers (three rear contacts, margin about zero)."""
    F = F.copy()
    F[2:, 0] = F[2:, 0].mean()
    return F


def level_pitch(R0, alpha):
    """Rotation of the sat-back posture: the measured heading, no roll, nose up `alpha`. The start is tilted by the joint offsets
    (up to about 1 deg); keeping that roll would put one rear calf 2 to 3 mm above the floor and leave three rear contacts."""
    yaw = np.arctan2(R0[1, 0], R0[0, 0])
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ Ry(-alpha)


def slerp(R0, R1, s):
    """R0 -> R1 along the geodesic, s in [0, 1]."""
    w = B.rot_log(R0.T @ R1)
    n = np.linalg.norm(w)
    return R0 if n < 1e-12 else R0 @ axis_angle_R(w, n * s)


def rear_pose(m, d, alpha, thigh, depth=DEPTH):
    """Calf angle c for which the rear calves just lie on the floor in the sat-back posture: with the rear feet at their measured
    places, base pitched `alpha`, rear thigh `thigh` (hip at its measured angle), take the largest c (least folded) at which the
    knee-side calf cylinder is `depth` below the floor, so the plan carries a contact there (mj_geomDistance, kinematics only).
    Returns (c, p1, R1)."""
    L, q0 = legs(m), d.qpos[7:].copy()
    p0, _, R0 = sim.base_pose(d)
    F0, R1 = sym_feet(sim.foot_positions(m, d)), level_pitch(R0, alpha)
    d2, ft = mujoco.MjData(m), np.zeros(6)
    cyl = [g for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER and
           mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) in ('RL_calf', 'RR_calf')]

    def base(c):
        p1 = np.mean([F0[i] - R1 @ L[i].fk(np.array([q0[3 * i], thigh, c])) for i in REAR_LEGS], axis=0)
        p1[1] = p0[1]
        return p1

    def dist(c):
        q = q0.copy()
        for i in REAR_LEGS:
            q[3 * i + 1:3 * i + 3] = (thigh, c)
        d2.qpos[:] = np.r_[base(c), mat2quat(R1), q]; mujoco.mj_fwdPosition(m, d2)
        return min(mujoco.mj_geomDistance(m, d2, 0, g, 0.1, ft) for g in cyl)
    cs = np.linspace(-1.0, -2.0, 101)
    for c in cs:                                                   # fold the calf until its knee end reaches the floor
        if dist(c) <= -depth:
            return float(c), base(c), R1
    raise ValueError('no calf angle puts the rear calves on the floor')


def sit_path(m, d, alpha=ALPHA, thigh=REAR_THIGH, back=BACK, s_lift=S_LIFT):
    """Phase 1 as a base-pose path with the four feet planted at their measured places: R(s) = R0 Ry(-s alpha), the base
    position follows linearly to p1 (rear_pose). Returns (curves {leg: fn(s)}, p1, R1, planted world feet, pose(s) -> base
    positions and rotations)."""
    p0, _, R0 = sim.base_pose(d)
    F0, Fs = sim.foot_positions(m, d), sym_feet(sim.foot_positions(m, d))
    c_rear, p1, R1 = rear_pose(m, d, alpha, thigh)

    def pose(s):
        s = np.asarray(s, float)[:, None]
        return p0 + s * (p1 - p0), [slerp(R0, R1, float(x)) for x in s[:, 0]]

    def target(i, s):
        """World foot target: planted at its measured place; a front foot, once the CoM is behind the rear feet (s > s_lift),
        rises LIFT and moves `back` toward the body, on a quintic; a rear foot slides to its symmetric place."""
        if i not in FRONT:
            return F0[i] + ml.scaling('quintic', s)[0] * (Fs[i] - F0[i])      # the rear feet slide into line (up to 3 cm)
        u = ml.scaling('quintic', np.clip((s - s_lift) / (1.0 - s_lift), 0, 1))[0]
        return F0[i] + u * np.array([-back, 0.0, LIFT])

    def curve(i):
        def fn(s):
            p, R = pose(s)
            return np.array([Rk.T @ (target(i, float(sk)) - pk) for sk, pk, Rk in zip(np.asarray(s, float), p, R)])
        return fn
    return {l: curve(i) for i, l in enumerate(ml.trajectory.LEGS)}, p1, R1, F0, pose


def plan(m, d, **kw):
    """The whole movement as one Traj of the twelve joints: sit (4 feet planted), raise (fold the legs in joint space), hold, lower
    (the same in reverse), stand."""
    q0 = d.qpos[7:].copy()
    curves, p1, R1, F0, pose = sit_path(m, d, **kw)
    sit = ml.foot_paths(m, q0, curves, T_SIT, stance=(True,) * 4)
    q1, st = sit.q[-1], (False, False, True, True)
    up = q1.copy()
    for i in FRONT:
        up[3 * i + 1:3 * i + 3] = RAISE
    mid = q1.copy()                                           # calves folded first: the feet rise while the thighs are still forward
    for i in FRONT:
        mid[3 * i + 2] = RAISE[1]
    fold = interpolate(q1, mid, T_CALF, stance=st).then(interpolate(mid, up, T_RAISE - T_CALF, stance=st))
    hold = ml.hold(up, T_HOLD, st)
    unfold = interpolate(up, mid, T_RAISE - T_CALF, stance=st).then(interpolate(mid, q1, T_CALF, stance=st))
    stand = ml.foot_paths(m, q1, {l: (lambda c: lambda s: c(1.0 - s))(c) for l, c in curves.items()}, T_STAND, stance=(True,) * 4)
    tr = sit.then(fold).then(hold).then(unfold).then(stand)
    t_end = tr.duration

    def base_at(t):
        """Planned base pose at time t: the sit path, fixed on the rear calves while the front legs move, the path back."""
        if t <= T_SIT:
            s = ml.scaling('quintic', t / T_SIT)[0]
        elif t >= t_end - T_STAND:
            s = 1.0 - ml.scaling('quintic', (t - (t_end - T_STAND)) / T_STAND)[0]
        else:
            s = 1.0
        p, R = pose(np.array([s]))
        return p[0], R[0]
    return tr, dict(p1=p1, R1=R1, F0=F0, q_sit=q1, q_up=up, base_at=base_at, t_hold=(T_SIT + T_RAISE, T_SIT + T_RAISE + T_HOLD))


# ---- controller: module 07 PD + module 08 GRF QP over every contact found from geometry -------------------------------------

def contact_pdg(kp=KP, kd=KD, ctrl_dt=CTRL_DT, feedforward=True):
    """tau = kp (q_d - q) + kd (v_d - v) + g_j - J_j^T f. f is the module 08 GRF QP over the contact points: for every collision
    geom within NEAR of the floor, the closest point (mujoco.mj_geomDistance), so feet, calves, thighs and rump corners count. The
    QP balances the weight about the CoM with the friction pyramid and the torque limits. feedforward=False is the PD alone (the
    ablation in notes/PB12.md)."""
    def make(m, ref):
        T, idx, mass = B.CachedTree(m), sim.index(m), float(m.body_subtreemass[1])
        geoms = [g for g in range(1, m.ngeom) if m.geom_contype[g] or m.geom_conaffinity[g]]
        lim = ml.Limits.from_model(m)
        ft = np.zeros(6)

        def points(d):
            out = []
            for g in geoms:
                if mujoco.mj_geomDistance(m, d, 0, g, 0.02, ft) < NEAR:
                    out.append((int(m.geom_bodyid[g]) - 1, ft[3:].copy()))
            return out

        def ctrl(m, d):
            q_d, v_d, _, _ = ref(d)
            q = d.qpos.copy()
            tau = kp * (q_d - q[7:]) + kd * (v_d - d.qvel[6:])
            P = points(d)
            g = T.gravity_torque(q)
            if not feedforward:
                return tau
            if not P:
                return tau + g[6:]
            c = B.com(T, q)
            xyz = np.array([p for _, p in P])
            J = contact_jacobian(T, q, P)
            Ai, bi = B.friction_rows(len(P), lim.mu)
            At, bt = B.torque_rows(J[:, 6:], g[6:], lim.tau_max * lim.torque_frac)
            f = B.solve_grf(B.wrench_matrix(xyz, c), np.r_[0, 0, mass * G, 0, 0, 0], np.vstack([Ai, At]), np.r_[bi, bt],
                            np.diag([1, 1, 1, 20, 20, 10.0]))[0]
            return tau + g[6:] - J[:, 6:].T @ f
        ctrl.dt = ctrl_dt
        return ctrl
    return make


# ---- contact-aware check (module 08) before anything moves ----------------------------------------------------------------

def floor_points(m, d, near=NEAR):
    """[(geom, body name, closest point on the geom)] for every collision geom within `near` of the floor."""
    ft, out = np.zeros(6), []
    for g in range(1, m.ngeom):
        if (m.geom_contype[g] or m.geom_conaffinity[g]) and mujoco.mj_geomDistance(m, d, 0, g, 0.05, ft) < near:
            out.append((g, mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]), ft[3:].copy()))
    return out


def check_plan(m, d, tr, info, stride=25):
    """Sweep the plan: planned base pose from the rear-planted path, then per sample (a) every non-foot, non-rear-calf geom of
    the front half stays off the floor, (b) the GRF QP over the floor points (module 08 solve_grf, friction pyramid, torque
    limits) balances m g within 2 %, (c) the joint torques it needs stay within 0.9 of the limits, (d) the CoM is inside the
    polygon of the rear-support points by 0.02 m while the front feet are up, (e) front feet clear 0.10 m in the hold, and joint
    limit / speed from motionlab.Limits. Returns {ok, failures, worst}."""
    lim, idx = ml.Limits.from_model(m), sim.index(m)
    T, mass, d2 = Tree(m), float(m.body_subtreemass[1]), mujoco.MjData(m)
    fails, worst = [], {}
    over = np.maximum(lim.lo - tr.q, tr.q - lim.hi).max()
    sp = (np.abs(tr.qd) / lim.qd_max).max()
    unreach = int(tr.unreachable.any(axis=1).sum()) if tr.unreachable is not None else 0
    worst.update(joint_limit=float(over), joint_speed=float(sp), unreachable=float(unreach))
    z_ref = float(np.median(sim.foot_positions(m, d)[:, 2]))
    res = dict(wrench=0.0, torque=0.0, margin=np.inf, clearance=np.inf, front_floor=0.0)
    when, trace = dict.fromkeys(res, 0.0), []
    for j in range(0, len(tr.t), stride):
        t = tr.t[j]
        p, R = info['base_at'](t)
        qpos = np.r_[p, mat2quat(R), tr.q[j]]
        d2.qpos[:] = qpos; mujoco.mj_fwdPosition(m, d2)
        pts = floor_points(m, d2)
        feet_z = d2.geom_xpos[idx.feet][:2, 2] - z_ref
        raised = feet_z.min() > 0.02
        if raised:
            res['clearance'] = min(res['clearance'], float(feet_z.min())) if info['t_hold'][0] <= t <= info['t_hold'][1] else res['clearance']
            res['front_floor'] = max(res['front_floor'], sum(1 for g, n, x in pts if n[:2] in ('FL', 'FR') or (n == 'base' and (R.T @ (x - p))[0] > 0)))
        if not pts:
            continue
        P = np.array([x for _, _, x in pts])
        bodies = [int(m.geom_bodyid[g]) - 1 for g, _, _ in pts]
        c, g_q = B.com(T, qpos), T.gravity_torque(qpos)
        J = contact_jacobian(T, qpos, list(zip(bodies, P)))
        Ai, bi = B.friction_rows(len(P), lim.mu)
        At, bt = B.torque_rows(J[:, 6:], g_q[6:], lim.tau_max * lim.torque_frac)
        Aw, w = B.wrench_matrix(P, c), np.r_[0, 0, mass * G, 0, 0, 0]
        try:
            f = B.solve_grf(Aw, w, np.vstack([Ai, At]), np.r_[bi, bt], np.diag([1, 1, 1, 20, 20, 10.0]))[0]
            for k, v in (('wrench', float(np.linalg.norm(Aw @ f - w) / (mass * G))),
                         ('torque', float((np.abs(g_q[6:] - J[:, 6:].T @ f) / lim.tau_max).max()))):
                if v > res[k]:
                    res[k], when[k] = v, float(t)
        except (ValueError, RuntimeError):
            res['wrench'], when['wrench'] = np.inf, float(t)
        if raised:
            rear = np.array([x[:2] for g, n, x in pts if n in ('RL_calf', 'RR_calf')])
            mg = B.margin(c, B.hull(rear)) if len(rear) >= 3 and len(B.hull(rear)) >= 3 else -np.inf
            trace.append((float(t), float(mg), len(rear)))
            if mg < res['margin']:
                res['margin'], when['margin'] = mg, float(t)
    for k, bad, v, lm in (('joint_limit', over > 1e-9, over, 0.0), ('unreachable', unreach > 0, unreach, 0), ('joint_speed', sp > 1, sp, 1.0),
                          ('wrench', res['wrench'] > lim.wrench_tol, res['wrench'], lim.wrench_tol),
                          ('torque', res['torque'] > lim.torque_frac, res['torque'], lim.torque_frac),
                          ('com_margin', res['margin'] < lim.min_margin, res['margin'], lim.min_margin),
                          ('clearance', res['clearance'] < 0.10, res['clearance'], 0.10),
                          ('front_floor', res['front_floor'] > 0, res['front_floor'], 0)):
        worst[k] = float(v)
        if bad:
            fails.append(dict(check=k, value=float(v), limit=lm, t=when.get(k)))
    return dict(ok=not fails, failures=fails, worst=worst, margin_trace=trace)


def mat2quat(R):
    q = np.empty(4); mujoco.mju_mat2Quat(q, np.ascontiguousarray(R).ravel()); return q


# ---- one run, logged every 4 ms -------------------------------------------------------------------------------------------------

class Log:
    """monitor() for run_skill: samples the quantities the measurements need. All from MuJoCo truth (the state a Go2 would have
    to estimate), none fed back to the controller."""
    COLS = ('t', 'pitch', 'base_z', 'fz_l', 'fz_r', 'front_N', 'chest_N', 'rump_N', 'rear_leg_N', 'rear_feet_N', 'margin',
            'n_rear_pts', 'tau_frac')

    def __init__(self, m, d, every=2):
        self.m, self.T, self.idx, self.every, self.rows, self.k = m, Tree(m), sim.index(m), every, [], 0
        self.z_ref = float(np.median(sim.foot_positions(m, d)[:, 2])); self.W = float(m.body_subtreemass[1]) * G
        calf = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n) for n in ('RL_calf', 'RR_calf')]
        self.rear_geoms = [next(g for g in range(m.ngeom) if m.geom_bodyid[g] == b and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER)
                           for b in calf]                         # the knee-side cylinder of each rear calf
        self.xy = []                                              # per sample: world xy of rear feet and rear calf geoms
        self.lim = ml.Limits.from_model(m)

    def forces(self, d):
        m, idx = self.m, self.idx
        out = dict(front=0.0, chest=0.0, rump=0.0, rear_leg=0.0, rear_feet=0.0); f6 = np.zeros(6)
        R = quat_to_R(d.qpos[3:7])
        for i in range(d.ncon):
            c = d.contact[i]
            if 0 not in (c.geom1, c.geom2):
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            if f6[0] <= 0:
                continue
            g = int(c.geom2 if c.geom1 == 0 else c.geom1)
            b = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or ''
            if b == 'base':
                out['chest' if (g != 6 or (R.T @ (c.pos - d.qpos[:3]))[0] > 0) else 'rump'] += f6[0]
            elif b[:2] in ('FL', 'FR'):
                out['front'] += f6[0]
            elif g in idx.feet.tolist():
                out['rear_feet'] += f6[0]
            elif b[:2] in ('RL', 'RR'):
                out['rear_leg'] += f6[0]
        return out

    def __call__(self, m, d, name, t):
        self.k += 1
        if self.k % self.every:
            return None
        F = self.forces(d); fz = sim.foot_positions(m, d)[:, 2] - self.z_ref
        R = quat_to_R(d.qpos[3:7])
        pts = [x for g, n, x in floor_points(m, d, NEAR + 0.001) if n in ('RL_calf', 'RR_calf')]
        P = np.array([x[:2] for x in pts])
        c = B.com(self.T, d.qpos)
        h = B.hull(P) if len(P) >= 3 else np.zeros((0, 2))
        mg = B.margin(c, h) if len(h) >= 3 else -1.0
        self.xy.append(np.r_[sim.foot_positions(m, d)[2:, :2].ravel(), d.geom_xpos[self.rear_geoms][:, :2].ravel()])
        self.rows.append([t, np.degrees(np.arcsin(-R[2, 0])), d.qpos[2], fz[0], fz[1], F['front'] / self.W, F['chest'] / self.W,
                          F['rump'] / self.W, F['rear_leg'] / self.W, F['rear_feet'] / self.W, mg, len(pts),
                          float(np.max(np.abs(d.actuator_force[self.idx.act]) / self.lim.tau_max))])
        return None

    def arrays(self):
        A = np.array(self.rows)
        return {k: A[:, i] for i, k in enumerate(self.COLS)}, np.array(self.xy)


def measure(res, lg, xy, t_hold, weight_N):
    """The task's measured values from one run (README, Measurement)."""
    a = lg
    t = a['t']; clr = np.minimum(a['fz_l'], a['fz_r'])
    hold = (t >= t_hold[0]) & (t <= t_hold[1])
    up = clr >= 0.10
    # longest contiguous time with both front feet at least 0.10 m above their standing height
    best, start = 0.0, None
    for i, u in enumerate(up):
        if u and start is None:
            start = t[i]
        if (not u or i == len(up) - 1) and start is not None:
            best, start = max(best, t[i] - start), None
    t_lift = t[np.argmax(clr >= 0.02)]                       # first lift-off; the window ends where the lowering phase ends
    win = (t >= t_lift) & (t <= t_hold[1] + T_RAISE)
    front = (a['front_N'] + a['chest_N'])[win]
    raised = slice(np.searchsorted(t, t_hold[0] - T_RAISE), np.searchsorted(t, t_hold[1] + T_RAISE))
    slip = np.linalg.norm(xy[raised].reshape(-1, 4, 2) - xy[np.searchsorted(t, T_SIT)].reshape(4, 2), axis=2).max()
    mt = res['metrics']
    margin = a['margin'][up] if up.any() else np.array([-1.0])
    fell = bool(res['status'] != 'success' or mt['max_tilt_deg'] > 40.0 or a['base_z'].min() < 0.10 or a['chest_N'].max() * weight_N > 2.0)
    return dict(front_foot_clearance_m=float(clr[hold].min()), hold_s=float(best),
                pitch_drift_deg=float(np.ptp(a['pitch'][hold])), joint_rms_error_rad=mt['joint_rms_error_rad'],
                total_s=mt['completion_s'], front_load_frac=float(front.max()) if front.size else float('nan'),
                rump_slip_m=float(slip), rear_support_com_margin_m=float(margin.min()), max_tilt_deg=mt['max_tilt_deg'],
                fell=fell, peak_torque_frac=float(a['tau_frac'].max()))


def one_run(seed, conditions, rec_factory=None):
    m, d, cond = ml.perturbed_start(seed, conditions)
    out = dict(seed=seed, condition={k: v for k, v in cond.items() if k != 'q0'})
    try:
        tr, info = plan(m, d)
        chk = check_plan(m, d, tr, info)
    except (ValueError, RuntimeError) as e:                      # no IK solution, a calf angle that does not exist: infeasible
        return dict(out, check=dict(ok=False, failures=[dict(check='plan', reason=str(e))], worst={}), status='infeasible',
                    reason=str(e)), (None, m, d)
    chk.pop('margin_trace')
    lg = Log(m, d)
    rec = rec_factory(m) if rec_factory else None
    skill = ml.Skill(SPEC['name'], lambda m_, d_: plan(m_, d_)[0], contact_pdg(), precondition=ml.standing,
                     safety=ml.Safety(**SPEC['safety']), timeout=SPEC['timeout'], tol=SPEC['tol'])
    res = ml.run_skill(m, d, skill, rec, monitor=lg, feasibility=False,
                       runner=lambda *a, **k: sim.run(*a, ctrl_dt=CTRL_DT, **k)) if chk['ok'] else None
    out.update(check=chk, status='infeasible' if res is None else res['status'], reason='' if res is None else res['reason'])
    if res is not None and res['status'] != 'aborted':
        a, xy = lg.arrays()
        out.update(metrics=measure(res, a, xy, info['t_hold'], lg.W), series=a)
    return out, (rec, m, d)


# ---- figure and run ----------------------------------------------------------------------------------------------------------

def figure(runs, path):
    import figstyle as fs
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 4, figsize=(15, 3.5))
    marks = np.cumsum([T_SIT, T_RAISE, T_HOLD, T_RAISE])
    for r in runs:
        a = r.get('series')
        if a is None:
            continue
        clr = np.minimum(a['fz_l'], a['fz_r'])
        ax[0].plot(a['t'], clr * 1e3, color=fs.C['est'], lw=0.8)
        ax[1].plot(a['t'], (a['front_N'] + a['chest_N']) * 100, color=fs.C['bad'], lw=0.8)
        ax[2].plot(a['t'], a['pitch'], color=fs.C['gt'], lw=0.8)
        ax[3].plot(a['t'], a['margin'] * 1e3, color=fs.C['good'], lw=0.8)
    for A in ax:
        for x in marks:
            A.axvline(x, color=fs.C['grid'], lw=0.8)
    ax[0].axhline(100, color=fs.C['plan'], ls='--', lw=0.8); ax[0].text(0.1, 108, '0.10 m', fontsize=7, color=fs.C['plan'])
    ax[1].axhline(2.0, color=fs.C['plan'], ls='--', lw=0.8); ax[1].text(7.0, 2.4, '2 % of the weight', fontsize=7, color=fs.C['plan'])
    ax[2].axvspan(marks[1], marks[2], color=fs.C['fill'], zorder=0)
    ax[3].axhline(20, color=fs.C['plan'], ls='--', lw=0.8); ax[3].text(0.1, 24, '0.02 m', fontsize=7, color=fs.C['plan'])
    ax[0].set(xlabel='time (s)', ylabel='lower front foot above standing (mm)', title=f'{len(runs)} seeds: clearance')
    ax[1].set(xlabel='time (s)', ylabel='front-leg floor force / weight (%)', title='front load', ylim=(-0.5, 60))
    ax[2].set(xlabel='time (s)', ylabel='pitch, negative = nose up (deg)', title='trunk pitch (hold shaded)')
    ax[3].set(xlabel='time (s)', ylabel='CoM inside rear polygon by (mm)', title='rear-support margin', ylim=(-20, 130))
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry, conds = args.entry, args.entry['conditions']
    seeds = entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_raise_front_legs.mp4'
    rec_f = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.7, azimuth=150, elevation=-10, contacts=True)) \
        if args.video else None
    runs, per_seed = [], []
    for s in seeds:
        out, (rec, m, d) = one_run(s, conds, rec_f if s == seeds[0] else None)
        if rec is not None:
            out['video'] = rec.close(); out['still'] = rec.still(d, video.with_suffix('.png')); rec.__exit__()
        runs.append(out)
        per_seed.append({k: v for k, v in out.items() if k not in ('series', 'video', 'still')})
    ok = [r for r in runs if 'metrics' in r]
    k = [r['metrics'] for r in ok]
    wst = lambda key, f: float(f(x[key] for x in k)) if k else None   # noqa: E731
    measured = dict(success_rate=float(np.mean([r['status'] == 'success' for r in runs])),
                    n_falls=int(sum(r['metrics']['fell'] for r in ok) + len(runs) - len(ok)),
                    front_foot_clearance_m=wst('front_foot_clearance_m', min), hold_s=wst('hold_s', min),
                    pitch_drift_deg=wst('pitch_drift_deg', max), joint_rms_error_rad=wst('joint_rms_error_rad', max),
                    total_s=None if any(x['total_s'] is None for x in k) else wst('total_s', max),
                    front_load_frac=wst('front_load_frac', max), rump_slip_m=wst('rump_slip_m', max),
                    rear_support_com_margin_m=wst('rear_support_com_margin_m', min), max_tilt_deg=wst('max_tilt_deg', max))
    name = f'{args.id}_raise_front_legs' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, args.figures / name)
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=None,
                feasibility=[dict(seed=r['seed'], **r['check']) for r in runs])
