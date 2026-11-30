"""TI12 press a simulated button (perception and interaction). Scene: scenes/TI12_button.xml, a wall with a 40 mm square pad on
a spring-loaded slide joint (stiffness 1500 N/m, so 12 N at the 8 mm that counts as pressed; travel 12 mm, then the pad rests on
the wall). The pad position is not given to the planner: a grid of rays from the trunk (mj_ray, range noise 2 mm + 0.1 % of range)
finds the points that stand more than 20 mm in front of the wall, and their centroid is the target. A motion-lab skill then shifts
the weight over FR, RL, RR and moves the front-left foot to the pad, presses to 19.5 mm past the resting pad face, holds, retraces.
A control run stops 30 mm before the pad: it must not count as pressed."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402
import motionlab as ml  # noqa: E402
import mujoco  # noqa: E402
import sim  # noqa: E402

REUSES = ('motionlab.foot_paths', 'motionlab.com_shift', 'motionlab.check')
K_PAD, TRAVEL, TRIGGER, PAD_T, GAP_WALL = 1500.0, 0.012, 0.008, 0.030, 0.012     # N/m, m, m, m, m
WN_PRESS = 30.0                                                                   # rad/s, joint controller of the press (EX01: 20; 40 goes unstable on about a quarter of the draws)
PAD_M, PAD_C = 0.05, 15.0                                                         # kg, N s/m: the pad is a mocap body (as TI11's cube), its slide is integrated below
X_FACE, Y_PAD, Z_PAD = (0.44, 0.47), (0.12, 0.17), (0.08, 0.12)                   # m, drawn per seed (pad face x, centre y, centre z)
REACH_MARGIN = 0.0005                                                              # m kept from the joint limit when the planned depth is clipped
PUSH, HOVER, SHORT = 0.0195, 0.030, 0.030                                          # m: last waypoint past the resting pad face (K x = k (PUSH - x) gives x = 10 mm), hover before the face, control stops short
T_LIFT, T_APPR, T_PRESS, T_HOLD, T_BACK = 1.0, 1.2, 1.6, 0.6, 0.8                  # s
SIGMA_ABS, SIGMA_REL, SENSOR = 0.002, 0.001, np.array([0.30, 0.0, 0.25])
FL_UP = (False, True, True, True)


def button_scene(x_face=0.455, y=0.145, z=0.10, name='TI12_button'):
    xw = x_face + PAD_T + GAP_WALL
    geoms = [f'<geom name="wall" type="box" size="0.05 0.8 0.35" pos="{xw + 0.05:.4f} 0.15 0.35" rgba="0.5 0.55 0.6 1"/>',
             f'<geom type="cylinder" fromto="{xw:.4f} {y:.4f} {z:.4f} {xw - 0.004:.4f} {y:.4f} {z:.4f}" size="0.008" contype="0" conaffinity="0" rgba="0.3 0.3 0.3 1"/>',
             f'<body name="button" mocap="true" pos="{x_face + PAD_T / 2:.4f} {y:.4f} {z:.4f}">'
             f'<geom name="btn_geom" type="box" size="{PAD_T / 2} 0.02 0.02" priority="2" solref="0.01 1" solimp="0.9 0.95 0.002" rgba="0.85 0.2 0.2 1"/></body>']
    return ti.write_scene(name, geoms)


def nominal_scene():
    return button_scene()


def perceive(scene, rng):
    """Pad (x_face, y, z) from rays cast from SENSOR towards a grid on the plane x = 0.5: the points more than 20 mm in front of the
    median wall depth. Returns the estimate or None."""
    m = mujoco.MjModel.from_xml_path(str(scene)); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    group, gid, P = np.array([1, 0, 0, 0, 0, 0], np.uint8), np.zeros(1, np.int32), []
    for y in np.arange(-0.10, 0.40, 0.005):
        for z in np.arange(0.02, 0.22, 0.005):
            v = np.array([0.5, y, z]) - SENSOR; v /= np.linalg.norm(v)
            r = mujoco.mj_ray(m, d, SENSOR, v, group, 1, -1, gid)
            if r > 0:
                r += rng.normal(0, SIGMA_ABS + SIGMA_REL * r); P.append(SENSOR + r * v)
    P = np.array(P)
    if len(P) < 100:
        return None
    near = P[:, 0] < np.median(P[:, 0]) - 0.02
    if near.sum() < 10:
        return None
    return np.array([np.median(P[near, 0]), *P[near, 1:].mean(0)])


def press_plan(pad, depth):
    """Foot path to the perceived pad; depth = how far past the pad face the last waypoint lies (negative: short of it)."""
    def plan(m, d):
        q = d.qpos[7:19].copy(); f = ml.legs(m)[0].fk(q[:3]); R = sim.base_pose(d)[2]; w0 = sim.foot_positions(m, d)[0]
        wb = lambda P: f + R.T @ (np.asarray(P) - w0)                    # noqa: E731
        xc = pad[0] - ti.R_FOOT                                          # foot-centre x when the sphere touches the face
        P0, P1 = w0, np.array([w0[0], pad[1], pad[2]]); P2 = np.array([xc - HOVER, pad[1], pad[2]])
        leg, q3 = ml.legs(m)[0], q[:3]
        reach = lambda dd: bool(leg.ik(wb([xc + dd, pad[1], pad[2]]), q3)[3])        # noqa: E731  the IK converges inside the joint limits
        dep = depth
        if dep > 0 and not reach(dep):                                               # a far pad after the weight shift: the calf reaches its limit
            lo, hi = 0.0, dep
            for _ in range(14):
                mid = (lo + hi) / 2; lo, hi = (mid, hi) if reach(mid) else (lo, mid)
            dep = lo - REACH_MARGIN
        P3 = np.array([xc + dep, pad[1], pad[2]])
        seg = lambda q0, a, b, T: ml.foot_paths(m, q0, {'FL': ml.line(wb(a), wb(b))}, T)   # noqa: E731
        s1 = seg(q, P0, P1, T_LIFT); s2 = seg(s1.q[-1], P1, P2, T_APPR); s3 = seg(s2.q[-1], P2, P3, T_PRESS)
        hd = ml.hold(s3.q[-1], T_HOLD, FL_UP)
        r1 = seg(hd.q[-1], P3, P2, T_BACK); r2 = seg(r1.q[-1], P2, P1, T_APPR); r3 = seg(r2.q[-1], P1, P0, T_LIFT)
        return s1.then(s2).then(s3).then(hd).then(r1).then(r2).then(r3).then(ml.hold(r3.q[-1], 0.3))
    return plan


def make_skill(pad, depth=PUSH):
    return ml.Skill('press_button_FL', press_plan(pad, depth), ml.joint_ct(wn=WN_PRESS), tol=0.05, timeout=1.5)


class Probe:
    """monitor: integrates the pad (m x'' = F_contact - k x - c x', 0 <= x <= TRAVEL, semi-implicit with the damping implicit) from the
    contact force on it and writes the mocap pose, one step of lag. Modules 05 to 09 assume the robot is the only moving body, so
    the slide cannot be a joint of the scene. Records, while press_button_FL runs, the pad displacement, the FL-pad normal force and
    any robot contact with the wall."""

    def __init__(self, m, p0):
        g = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)    # noqa: E731
        self.pad, self.wall, self.fl = g('btn_geom'), g('wall'), int(sim.index(m).feet[0])
        self.mid = int(m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'button')])
        self.p0, self.pos, self.v = np.asarray(p0, float), 0.0, 0.0
        self.x, self.F, self.wall_contacts = [], [], 0

    def __call__(self, m, d, name, t):
        dt = m.opt.timestep
        F, _ = ti.contact_wrench(m, d, self.pad)
        v = (self.v + dt * (F[0] - K_PAD * self.pos) / PAD_M) / (1 + dt * PAD_C / PAD_M)
        x = self.pos + v * dt
        if x < 0.0 or x > TRAVEL:
            x, v = min(max(x, 0.0), TRAVEL), 0.0
        self.pos, self.v = x, v
        d.mocap_pos[self.mid] = self.p0 + [x, 0.0, 0.0]
        if name != 'press_button_FL':
            return None
        w = any(self.wall in (c.geom1, c.geom2) and any(m.geom_bodyid[g] >= 1 and g != self.pad for g in (c.geom1, c.geom2) if g != self.wall)
                for c in d.contact[:d.ncon])
        self.x.append(x); self.F.append(float(ti.contact_wrench(m, d, self.pad, self.fl)[0][0])); self.wall_contacts += int(w)
        return None


def one(seed, entry, scene, pad_hat, depth, rec_factory=None):
    pre = ti.preflight(seed, entry, make_skill(pad_hat, depth).plan)[0]
    if not pre['ok']:
        return dict(status=['infeasible'], reason=[', '.join(f['check'] for f in pre['failures'])], skills_ok=False, press_depth_m=0.0,
                    pressed_s=0.0, peak_press_force_N=0.0, n_wall_contacts=0, fell=False, friction_scale=None)
    with ti.in_scene(scene):
        m, d, cond = ml.perturbed_start(seed, entry['conditions'])
    pr, rec = Probe(m, d.mocap_pos[0].copy()), rec_factory(m) if rec_factory else None
    rs = ti.run_chain(m, d, [ml.com_shift('FL'), make_skill(pad_hat, depth), ml.return_to_stand()], rec=rec, monitor=pr)
    x = np.array(pr.x) if pr.x else np.zeros(1)
    dt = m.opt.timestep
    out = dict(status=[r['status'] for r in rs], reason=[r['reason'] for r in rs], skills_ok=len(rs) == 3 and all(r['status'] == 'success' for r in rs),
               press_depth_m=float(x.max()), pressed_s=float((x >= TRIGGER).sum() * dt), peak_press_force_N=float(max(pr.F)) if pr.F else 0.0,
               n_wall_contacts=int(pr.wall_contacts), fell=bool(any(r.get('metrics', {}).get('fell') for r in rs)),
               friction_scale=cond['friction_scale'])
    if len(rs) >= 2 and 'metrics' in rs[1]:
        out.update({k: rs[1]['metrics'].get(k) for k in ('max_foot_slip_m', 'max_tilt_deg', 'peak_torque_frac')})
    if rec is not None:
        video = rec.close(); out['video'] = str(video) if video else None
        out['still'] = str(rec.still(d, pathlib.Path(video).with_suffix('.png'))) if video else None
        rec.__exit__()
    return out


def run(args):
    entry, seeds = args.entry, args.entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_press_button.mp4'
    rows, per_seed = [], []
    for s in seeds:
        rng = np.random.default_rng(20_000 + s)
        truth = np.array([rng.uniform(*X_FACE), rng.uniform(*Y_PAD), rng.uniform(*Z_PAD)])
        scene = button_scene(*truth, name=f'TI12_button_s{s}')
        hat = perceive(scene, rng)
        if hat is None:
            rows.append(dict(success=False, fell=True)); per_seed.append(dict(seed=int(s), truth=truth.tolist(), perceived=None)); continue
        rf = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.4, azimuth=40, elevation=-12, contacts=True)) if args.video and s == seeds[0] else None
        press = one(s, entry, scene, hat, PUSH, rf)
        ctl = one(s, entry, scene, hat, -SHORT)
        err = float(np.linalg.norm(hat - truth))
        rows.append(dict(success=bool(press['skills_ok'] and press['pressed_s'] >= 0.3 and press['press_depth_m'] >= TRIGGER),
                         button_error_m=err, false_press=bool(ctl['press_depth_m'] >= TRIGGER), fell=press['fell'] or ctl['fell'],
                         **{k: press.get(k) for k in ('pressed_s', 'press_depth_m', 'peak_press_force_N', 'n_wall_contacts', 'max_foot_slip_m',
                                                       'max_tilt_deg', 'peak_torque_frac')}))
        per_seed.append(dict(seed=int(s), truth=truth.tolist(), perceived=hat.tolist(), press=press, control=ctl))
        print(f'  seed {s}: error {1e3 * err:.1f} mm, depth {1e3 * press["press_depth_m"]:.1f} mm, control {1e3 * ctl["press_depth_m"]:.1f} mm', flush=True)
    measured = ti.worst(rows, lower=('button_error_m', 'peak_press_force_N', 'n_wall_contacts', 'max_foot_slip_m', 'max_tilt_deg', 'peak_torque_frac'),
                        higher=('pressed_s', 'press_depth_m'))
    measured.update(success_rate=float(np.mean([r['success'] for r in rows])), n_false_presses=int(sum(r.get('false_press', True) for r in rows)),
                    n_falls=int(sum(r['fell'] for r in rows)))
    name = f'{args.id}_{args.split}'
    ti.threshold_figure([r for r in rows if 'button_error_m' in r], entry, args.figures / name, f'{args.id} per seed, 1 = threshold ({args.split})')
    outs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outs)
