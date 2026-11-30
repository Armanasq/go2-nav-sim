"""TI11 push a lightweight object with a foot (compliant control). A motion-lab skill: weight shift over FR, RL, RR, then the
front-left foot rises to the cube's centre height 0.05 m, approaches to 10 mm from the cube's rear face, pushes it PUSH forward
(quintic, so the contact starts at zero speed), holds, retraces. Joint controller: module 07 computed torque, wn = 30 rad/s. Scene: scenes/TI11_object.xml, a 0.10 m cube as a MOCAP body. Modules 05 to 09 build their
dynamics tree from the whole model and assume the robot is its only free body, so a movable object cannot be a free joint here:
the cube's planar motion (mass, Coulomb friction with the floor) is integrated in Python from the contact force on it, and written
to the mocap pose every step (one step of lag, 2 ms). The object pose is read from the scene (perception of a target is TI12)."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402
import motionlab as ml  # noqa: E402
import mujoco  # noqa: E402
import sim  # noqa: E402

REUSES = ('motionlab.foot_paths', 'motionlab.com_shift', 'motionlab.joint_ct', 'motionlab.check')
PUSH, GAP, Z_C = 0.10, 0.010, 0.05      # m: push distance, free travel before the contact, foot-centre height (cube half height)
OBJ_X, OBJ_Y, OBJ_HALF = 0.3634, 0.1426, 0.05   # m: cube centre (rear face 0.098 m ahead of the nominal FL foot front), half edge
MASS_KG, MU_OBJ, G = (0.2, 1.0), (0.3, 0.6), 9.81
N_AVG = 10                              # steps (20 ms): the force is the 20 ms mean of the foot-cube contact force (a load cell's bandwidth)
WN = 30.0   # rad/s: foot stiffness Lambda wn^2 (Lambda 0.8 to 1 kg); the push stops short by F_friction/(Lambda wn^2). Worst corner (1.0 kg, mu 0.6, scale 1.0): wn 20 -> 21 mm short, wn 30 -> 9 mm
T_LIFT, T_APPR, T_PUSH, T_HOLD, T_BACK = 0.8, 1.0, 2.4, 0.3, 1.0   # a push of 2.4 s peaks at 0.086 m/s foot speed
FL_UP = (False, True, True, True)


def object_scene(name='TI11_object'):
    body = (f'<body name="obj" mocap="true" pos="{OBJ_X:.4f} {OBJ_Y:.4f} {OBJ_HALF:.4f}">'
            f'<geom name="obj_geom" type="box" size="{OBJ_HALF} {OBJ_HALF} {OBJ_HALF}" priority="2" friction="0.15 0.005 0.0001" solimp="0.9 0.95 0.002" rgba="0.9 0.6 0.2 1"/></body>')
    return ti.write_scene(name, [body])


def nominal_scene():
    return object_scene()


def push_plan(obj_xy=(OBJ_X, OBJ_Y), scale=1.0):
    def plan(m, d):
        q = d.qpos[7:19].copy(); f = ml.legs(m)[0].fk(q[:3])
        R, w0 = sim.base_pose(d)[2], sim.foot_positions(m, d)[0]
        xc = obj_xy[0] - OBJ_HALF - ti.R_FOOT                            # foot-centre x at first contact
        wb = lambda P: f + R.T @ (np.asarray(P) - w0)                    # noqa: E731  world foot-centre point -> base frame
        P0, P1 = w0, np.array([w0[0], obj_xy[1], Z_C]); P2 = np.array([xc - GAP, obj_xy[1], Z_C]); P3 = np.array([xc + PUSH, obj_xy[1], Z_C])
        seg = lambda q0, a, b, T: ml.foot_paths(m, q0, {'FL': ml.line(wb(a), wb(b))}, T * scale)   # noqa: E731
        s1 = seg(q, P0, P1, T_LIFT); s2 = seg(s1.q[-1], P1, P2, T_APPR); s3 = seg(s2.q[-1], P2, P3, T_PUSH)
        hd = ml.hold(s3.q[-1], T_HOLD, FL_UP)
        r1 = seg(hd.q[-1], P3, P2, T_BACK); r2 = seg(r1.q[-1], P2, P1, T_LIFT); r3 = seg(r2.q[-1], P1, P0, T_LIFT)
        return s1.then(s2).then(s3).then(hd).then(r1).then(r2).then(r3).then(ml.hold(r3.q[-1], 0.3))
    return plan


def three_stance(m, d):
    """Precondition while FL is raised or just back: the three stance feet loaded (12 N), body within 5 deg of upright, base still.
    The default `standing` also asks FL for 12 N, which com_shift deliberately takes away (9.8 N on seed 1005)."""
    Fz = sim.foot_forces(m, d)[:, 2]
    if Fz[1:].min() < ml.skill.F_ON:
        return False, f'stance foot unloaded (min Fz {Fz[1:].min():.1f} N)'
    tilt = np.degrees(np.arccos(np.clip(ml.skill.quat_to_R(d.qpos[3:7])[2, 2], -1, 1))); v, w = sim.base_velocity(d)
    return (tilt <= 5 and np.linalg.norm(v) <= 0.05 and np.linalg.norm(w) <= 0.2), f'tilted {tilt:.1f} deg or base moving'


def make_skill(obj_xy=(OBJ_X, OBJ_Y), scale=1.0):
    return ml.Skill('push_object_FL', push_plan(obj_xy, scale), ml.joint_ct(wn=WN, zeta=1.0), precondition=three_stance, tol=0.05, timeout=1.5)


def return_skill():
    k = ml.return_to_stand(); k.precondition = three_stance
    return k


def rejections(entry):
    seed = entry['tuning_seeds'][0]
    nominal, m, d, shift = ti.preflight(seed, entry, make_skill().plan)
    no_shift = ml.check(m, d, make_skill().plan(m, d))
    fast = ti.preflight(seed, entry, make_skill(scale=0.04).plan)[0]
    brief = lambda r: [dict(check=f['check'], value=f['value'], t=f['t']) for f in r['failures']]  # noqa: E731
    return dict(nominal_worst=nominal['worst'], nominal_ok=nominal['ok'], no_shift=brief(no_shift), too_fast=brief(fast)), \
        not no_shift['ok'], not fast['ok']


class Cube:
    """monitor: integrates the cube's planar motion (m a = F_contact - mu m g v/|v|, sticking below mu m g) from the contact force on
    it and writes the mocap pose; records the FL-cube normal force, the cube position and speed."""

    def __init__(self, m, mass, mu):
        self.m, self.mass, self.mu = m, mass, mu
        self.geom = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'obj_geom')
        self.fl, self.mid = int(sim.index(m).feet[0]), int(m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'obj')])
        self.x, self.v = np.array([OBJ_X, OBJ_Y]), np.zeros(2)
        self.pos, self.speed, self.Fn, self.F_all = [self.x.copy()], [0.0], [], []

    def __call__(self, m, d, name, t):
        dt = m.opt.timestep
        F, _ = ti.contact_wrench(m, d, self.geom)
        Ff, _ = ti.contact_wrench(m, d, self.geom, self.fl)
        Fxy, fmax = F[:2], self.mu * self.mass * G
        if np.linalg.norm(self.v) < 1e-6 and np.linalg.norm(Fxy) <= fmax:
            self.v[:] = 0.0                                              # stuck
        else:
            vn = self.v + Fxy / self.mass * dt
            sp = np.linalg.norm(vn)
            self.v = vn * max(0.0, sp - self.mu * G * dt) / sp if sp > 0 else vn
        self.x = self.x + self.v * dt
        d.mocap_pos[self.mid] = [self.x[0], self.x[1], OBJ_HALF]
        self.pos.append(self.x.copy()); self.speed.append(float(np.linalg.norm(self.v))); self.Fn.append(float(np.linalg.norm(Ff)))
        return None


def one_seed(seed, entry, rec_factory=None):
    rng = np.random.default_rng(10_000 + seed)
    mass, mu, dy = float(rng.uniform(*MASS_KG)), float(rng.uniform(*MU_OBJ)), float(rng.uniform(-0.01, 0.01))
    pre = ti.preflight(seed, entry, make_skill((OBJ_X, OBJ_Y + dy)).plan)[0]
    if not pre['ok']:
        return dict(seed=int(seed), success=False, fell=False, status=['infeasible'], reason=[', '.join(f['check'] for f in pre['failures'])])
    with ti.in_scene(object_scene(f'TI11_object_s{seed}')):
        m, d, cond = ml.perturbed_start(seed, entry['conditions'])
    mu_eff = mu * cond['friction_scale']                                 # the cube is rubbed on the floor at the seed's friction scale
    d.mocap_pos[0] = [OBJ_X, OBJ_Y + dy, OBJ_HALF]
    cube = Cube(m, mass, mu_eff); cube.x = np.array([OBJ_X, OBJ_Y + dy]); cube.pos = [cube.x.copy()]
    rec = rec_factory(m) if rec_factory else None
    rs = ti.run_chain(m, d, [ml.com_shift('FL'), make_skill((OBJ_X, OBJ_Y + dy)), return_skill()], rec=rec,
                      monitor=lambda m_, d_, name, t: cube(m_, d_, name, t))
    p = np.array(cube.pos)
    row = dict(seed=int(seed), mass_kg=mass, mu_eff=mu_eff, friction_scale=cond['friction_scale'], status=[r['status'] for r in rs],
               reason=[r['reason'] for r in rs], success=len(rs) == 3 and all(r['status'] == 'success' for r in rs),
               push_error_m=float(abs(p[-1, 0] - p[0, 0] - PUSH)), object_lateral_m=float(abs(p[-1, 1] - p[0, 1])),
               peak_object_force_N=float(np.convolve(cube.Fn, np.ones(N_AVG) / N_AVG, 'valid').max()) if len(cube.Fn) >= N_AVG else None, object_speed_max_m_s=float(max(cube.speed)))
    if len(rs) >= 2 and 'metrics' in rs[1]:
        k = rs[1]['metrics']
        row.update({x: k.get(x) for x in ('max_foot_slip_m', 'max_tilt_deg', 'peak_torque_frac')})
    row['fell'] = bool(any(r.get('metrics', {}).get('fell') for r in rs))
    if rec is not None:
        video = rec.close(); row['video'] = str(video) if video else None
        row['still'] = str(rec.still(d, pathlib.Path(video).with_suffix('.png'))) if video else None
        rec.__exit__()
    return row


def run(args):
    entry = args.entry
    info, no_shift_rej, fast_rej = rejections(entry)
    seeds = entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_push_object.mp4'
    rf = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.2, azimuth=135, elevation=-20, contacts=True)) if args.video else None
    rows = []
    for s in seeds:
        rows.append(one_seed(s, entry, rf if args.video and s == seeds[0] else None))
        print(f'  seed {s}: {rows[-1]["status"]}, push error {rows[-1].get("push_error_m")}, force {rows[-1].get("peak_object_force_N")}', flush=True)
    measured = ti.worst(rows, lower=('push_error_m', 'object_lateral_m', 'peak_object_force_N', 'object_speed_max_m_s', 'max_foot_slip_m',
                                     'max_tilt_deg', 'peak_torque_frac'))
    measured.update(success_rate=float(np.mean([r['success'] for r in rows])), n_falls=int(sum(r['fell'] for r in rows)),
                    no_shift_rejected=no_shift_rej, too_fast_rejected=fast_rej)
    name = f'{args.id}_{args.split}'
    ti.threshold_figure(rows, entry, args.figures / name, f'{args.id} per seed, 1 = threshold ({args.split})')
    outs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=rows, outputs=outs, feasibility=info)
