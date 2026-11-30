"""PB04 sit and return to standing: a contact transition. The rear legs fold until the rump (base box) takes load, the front feet
stay planted, then the rear feet push the hips back up.

Plan (task-local, not a library skill; sit_paths and plan): a base pose path from standing to the sit pose (25 deg nose up, level
in roll and yaw, rump box on the floor, base DX behind the front-foot line), the same quintic time scaling for every leg, 2.0 s
down, 1.0 s hold, 2.5 s up. Front feet fixed in the world, rear feet fixed in the world until s_c and then slid back 0.05 m and
raised 6 mm; module 04 IK gives the joints. Controller `joint_pd_ff`: joint PD (kp 100, kd 3) plus the static feedforward
tau = g_j(q) - J_feet,j^T f_feet from the measured vertical foot forces (the rump force acts on the base rows only, so it never
enters), i.e. gravity compensation without a stance assumption. Safety(max_tilt_deg 40, body_ground False), tol 0.05 rad.
motionlab.check supplies joint_limit, joint_speed and reachable; its stance_slip, touchdown, body_ground, com_margin, grf and torque
assume planted feet and the rump on the floor is by design, so they do not apply, and its self_collision fits the base pose to the
stance feet (wrong while the rear feet slide), so self_collision() sweeps the planned base pose instead. Floor contacts are classified
by scenes.contact_report: feet and rump allowed, any other group counted in other_floor_force_N. n_falls counts runs aborted, tilted
past 40 deg or lower than 0.10 m (the rump contact is not a fall). Thresholds and conditions: acceptance.json['PB04'].
run(args) -> {'measured', 'per_seed', 'outputs', 'feasibility', 'plan', 'sweep'}."""
import functools
import itertools
import pathlib
import sys

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules'), str(HERE)]
import motionlab as ml  # noqa: E402
import control as C  # noqa: E402
import scenes  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from common import quat_to_R  # noqa: E402
from dynamics import Tree  # noqa: E402
from motionlab.skill import Safety, Skill, standing  # noqa: E402
import balance as B  # noqa: E402

STATUS = 'tuning'
T_DOWN, T_HOLD, T_UP = 2.0, 1.0, 2.5  # s
KP, KD, LP = 100.0, 3.0, 0.02         # N m/rad, N m s/rad, s (feedforward low-pass)
HOLD = (T_DOWN + 0.5, T_DOWN + T_HOLD)  # s, window of the hold in which pitch and loads are measured


PITCH_DEG, DX, S_C, S_E = 25.0, 0.14, 0.5, 1.0    # nose-up angle of the sit pose, front-foot line to base distance (m), s at which the rear feet start to slide
SLIDE, LIFT, SPREAD = 0.05, 0.006, 0.002  # m, rear-foot slide back and rise (hover) at the end of the descent; m, rear-foot y beyond the thigh plane
LEGS = ml.trajectory.LEGS


def ry(a):
    """Rotation by -a about +y: the nose goes up by a (rad)."""
    return np.array([[np.cos(a), 0, -np.sin(a)], [0, 1, 0], [np.sin(a), 0, np.cos(a)]])


def smooth(x):
    return x * x * x * (10 - 15 * x + 6 * x * x)            # quintic smoothstep on [0, 1]


def sit_paths(m, d, dx=None, pitch_deg=None, s_c=None, s_e=None, slide=None, lift=None, spread=None):
    """Base-frame foot curves s -> (N, 3) for the four legs of the descent (s = 0 start, 1 sit), and the pose path.
    Body pose path (the same s for every leg): attitude R0 exp(s w) from the start to level in roll and yaw and `pitch` nose up;
    base x and y from the start to (front-foot line - dx, mean of the front feet); height linear in s from the start to the height at
    which the rump box touches the floor in the sit attitude (+ 0.5 mm). Front feet and, up to s_c, rear feet fixed in the world:
    foot target in the base frame R(s)^T (F_w - p(s)). From s_c the rear feet slide back `slide`, to the thigh plane of a leg with hip 0 (y = 0.1420 m, + `spread`: any more needs a large hip angle, since the foot must lie
    in the plane 0.0955 m from the hip axis) and rise `lift` (quintic smoothstep,
    rise as u^2): the rear legs reach their calf stop when the hips are as low as the rump needs, so a planted foot cannot follow.
    Module 04 IK turns the targets into joints."""
    L = ml.legs(m)
    q0 = d.qpos[7:].copy()
    p0, _, R0 = sim.base_pose(d)
    g = 6                                                   # the base box (rump): centre and half sizes in the base frame
    pos, half = m.geom_pos[g].copy(), m.geom_size[g].copy()
    F0 = np.array([L[i].fk(q0[3 * i:3 * i + 3]) for i in range(4)])
    Fw0 = F0 @ R0.T + p0                                    # world feet implied by the joints
    Rs = ry(np.radians(PITCH_DEG if pitch_deg is None else pitch_deg))      # sit attitude
    w = Rotation.from_matrix(R0.T @ Rs).as_rotvec()         # R(s) = R0 exp(s w): a geodesic from the start attitude to the sit
    z_rump = lambda R: -min((R @ (pos + np.array(c) * half))[2] for c in itertools.product((-1, 1), repeat=3)) + 0.0005  # noqa: E731
    ps = np.array([Fw0[:2, 0].mean() - (DX if dx is None else dx), Fw0[:2, 1].mean(), z_rump(Rs)])
    e0 = S_E if s_e is None else s_e
    y_plane = abs(L[2].fk(np.array([0.0, 0.9, -1.8]))[1])          # rear foot y with hip 0: the thigh plane
    c0, sl, lf, sp = (S_C if s_c is None else s_c), (SLIDE if slide is None else slide), (LIFT if lift is None else lift), (SPREAD if spread is None else spread)

    @functools.lru_cache(maxsize=None)
    def pose(s):
        return R0 @ Rotation.from_rotvec(s * w).as_matrix(), p0 + s * (ps - p0)

    def curve(i):
        def c(s):
            out = []
            for sk in np.atleast_1d(s):
                R, p = pose(float(sk)); u = smooth(np.clip((sk - c0) / (e0 - c0), 0, 1))
                F = Fw0[i] + (np.array([-sl * u, u * (ps[1] + np.sign(Fw0[i, 1]) * (y_plane + sp) - Fw0[i, 1]), lf * u * u]) if i >= 2 else 0)
                out.append(R.T @ (F - p))
            return np.array(out)
        return c
    return {l: curve(i) for i, l in enumerate(LEGS)}, pose, z_rump


def plan(m, d, **kw):
    """Traj of the sit and return; .poses = (R, p) of the planned base at every sample, for the self-collision sweep."""
    q0 = d.qpos[7:].copy()
    paths, pose, _ = sit_paths(m, d, **kw)
    down = ml.foot_paths(m, q0, paths, T_DOWN, stance=(True,) * 4)
    back = {l: (lambda c: (lambda s: c(1.0 - np.asarray(s))))(c) for l, c in paths.items()}
    tr = down.then(ml.hold(down.q[-1], T_HOLD)).then(ml.foot_paths(m, down.q[-1], back, T_UP, stance=(True,) * 4))
    s_t = np.r_[ml.scaling('quintic', down.t / T_DOWN)[0], np.ones(int(round(T_HOLD / ml.trajectory.DT))),
                1.0 - ml.scaling('quintic', np.arange(1, int(round(T_UP / ml.trajectory.DT)) + 1) / round(T_UP / ml.trajectory.DT))[0]][:len(tr.t)]
    tr.poses = [pose(float(x)) for x in s_t[::5]]
    return tr


def self_collision(m, tr):
    """Robot-robot contacts (floor excluded) at the planned base pose and joints, every 5th sample: number of poses in contact.
    motionlab.check fits the base pose to the stance feet, which is wrong while the rear feet slide, so the sweep is done here."""
    d2 = mujoco.MjData(m); n = 0
    for k, (R, p) in enumerate(tr.poses):
        d2.qpos[:3] = p; mujoco.mju_mat2Quat(d2.qpos[3:7], R.ravel()); d2.qpos[7:] = tr.q[5 * k]; mujoco.mj_fwdPosition(m, d2)
        n += any(c.dist <= 0 and 0 not in (c.geom1, c.geom2) for c in d2.contact[:d2.ncon])
    return n


def joint_pd_ff(kp=KP, kd=KD, lp=LP, horizontal=False):
    """Joint PD + static feedforward from the measured foot forces. Statics of the floating base, joint rows:
    g_j(q) = tau + sum_i J_i,j^T f_i  =>  tau_ff = g_j(q) - J_f,j^T f_f. The rump contact has no joint rows. First-order low-pass lp."""
    def make(m, ref):
        T, idx, st = Tree(m), sim.index(m), {}
        a = m.opt.timestep / (lp + m.opt.timestep)

        def ctrl(m, d):
            q_d, v_d, _, _ = ref(d)
            q = d.qpos.copy()
            feet = [(m.geom_bodyid[g] - 1, d.geom_xpos[g].copy()) for g in idx.feet]
            J = C.contact_jacobian(T, q, feet)
            ff = T.gravity_torque(q)[6:] - J[:, 6:].T @ (sim.foot_forces(m, d) * (1.0 if horizontal else np.array([0, 0, 1.0]))).ravel()
            st['ff'] = ff if 'ff' not in st else st['ff'] + a * (ff - st['ff'])
            return C.pd(d.qpos[7:], d.qvel[6:], q_d, v_d, kp, kd) + st['ff']
        return ctrl
    return make


def make_skill(plan_kw=None, **kw):
    return Skill('sit_and_return', lambda m, d: plan(m, d, **(plan_kw or {})), joint_pd_ff(**kw), standing,
                 safety=Safety(max_tilt_deg=40.0, min_base_height=0.10, body_ground=False), timeout=1.0, tol=0.05)


def run_one(seed, conditions, plan_kw=None, rec_factory=None, **kw):
    """One sit-and-return from perturbed_start(seed). Returns (result, series, m, d, feasibility info)."""
    m, d, cond = ml.perturbed_start(seed, conditions)
    skill = make_skill(plan_kw, **kw)
    tr = skill.plan(m, d)
    rep = ml.check(m, d, tr)
    keep = ('joint_limit', 'joint_speed', 'reachable')
    bad = [f for f in rep['failures'] if f['check'] in keep]
    n_sc = self_collision(m, tr)
    bad += [dict(check='self_collision')] * (n_sc > 0)
    info = dict(worst={k: rep['worst'][k] for k in keep}, self_collision_poses=n_sc, failures_used=[f['check'] for f in bad],
                ignored=sorted({f['check'] for f in rep['failures']} - set(keep) - {'self_collision'}))
    rec = rec_factory(m) if rec_factory else None
    ser = dict(t=[], R=[], rump=[], feet=[], other=[], base=[])

    def runner(m, d, ctrl, T, on_step=None):
        def step(m, d):
            on_step(m, d)
            r = scenes.contact_report(m, d)
            ser['t'].append(d.time); ser['R'].append(quat_to_R(d.qpos[3:7])); ser['rump'].append(r['rump'])
            ser['feet'].append(r['feet']); ser['other'].append(r['other'] + r['front_legs'] + r['rear_legs'])
        return sim.run(m, d, ctrl, T, on_step=step)

    if bad:
        res = dict(status='infeasible', reason=', '.join(f['check'] for f in bad))
    else:
        res = ml.run_skill(m, d, skill, rec, feasibility=False, runner=runner)
    res['ends_standing'], res['standing_reason'] = standing(m, d)
    if rec is not None:
        res['video'] = rec.close(); res['still'] = rec.still(d, pathlib.Path(res['video']).with_suffix('.png')) if res['video'] else None
        rec.__exit__()
    ser = {k: np.array(v) for k, v in ser.items()}
    ser['W'] = float(m.body_subtreemass[1] * 9.81)
    return dict(res, condition=cond), ser, info


def seed_metrics(res, ser):
    """Hold pitch (nose up, deg), rump share of the weight, peak non-foot non-rump force, front-foot slip, return height error."""
    if res['status'] not in ('success', 'timeout'):
        return None
    lg, t = res['log'], ser['t'] - res['t_start']
    h = (t >= HOLD[0]) & (t <= HOLD[1])
    nose_up = np.degrees(np.arcsin(np.clip([R[2, 0] for R in ser['R'][h]], -1, 1)))
    fxy = lg['foot_xy'].reshape(-1, 4, 2)[:, :2]
    return dict(sit_nose_up_deg=float(nose_up.mean()), rump_load_frac=float(ser['rump'][h].mean() / ser['W']),
                rear_feet_load_frac=float(ser['feet'][h][:, 2:].sum(1).mean() / ser['W']),
                front_feet_load_frac=float(ser['feet'][h][:, :2].sum(1).mean() / ser['W']),
                base_z_hold_m=float(lg['base'][:len(h)][h, 2].mean()),
                other_floor_force_N=float(ser['other'].max()), front_foot_slip_m=float(np.linalg.norm(fxy - fxy[0], axis=2).max()),
                final_height_error_m=float(abs(lg['base'][-1, 2] - lg['base'][0, 2])), rump_peak_frac=float(ser['rump'].max() / ser['W']))


def predicted_share(m, d, **kw):
    """Statics of the hold with the rear feet unloaded: rump share = (x_front - x_com) / (x_front - x_rump), x_com from module 08 on the
    sit pose with nominal masses, x_rump the lowest corner of the rump box. Returns (share, x_com, x_rump, x_front)."""
    paths, pose, z_rump = sit_paths(m, d, **kw)
    tr = plan(m, d, **kw); k = int(round((T_DOWN + 0.5 * T_HOLD) / ml.trajectory.DT))
    R, p = pose(1.0)
    qpos = np.r_[p, Rotation.from_matrix(R).as_quat()[[3, 0, 1, 2]], tr.q[k]]
    xc = float(B.com(Tree(sim.load()[0]), qpos)[0])
    pos, half = m.geom_pos[6], m.geom_size[6]
    corners = [R @ (pos + np.array(c) * half) for c in itertools.product((-1, 1), repeat=3)]
    xr = float(p[0] + min(corners, key=lambda c: c[2])[0])
    xf = float(sim.foot_positions(m, d)[:2, 0].mean())
    return (xf - xc) / (xf - xr), xc, xr, xf


def figure(runs, sweep, path):
    fig, ax = plt.subplots(1, 4, figsize=(15.5, 3.5))
    for k, (res, ser, _) in enumerate(runs):
        if res['status'] not in ('success', 'timeout'):
            continue
        t = ser['t'] - res['t_start']; W = ser['W']
        ax[0].plot(t, ser['rump'] / W, color=fs.C['est'], lw=0.8); ax[0].plot(t, ser['feet'].sum(1) / W, color=fs.C['gt'], lw=0.8)
        ax[0].plot(t, ser['other'] / W, color=fs.C['bad'], lw=0.8)
        ax[1].plot(t, np.degrees(np.arcsin(np.clip([R[2, 0] for R in ser['R']], -1, 1))), color=fs.C['gt'], lw=0.8)
        ax[2].plot(t, res['log']['base'][:len(t), 2] * 1e3, color=fs.C['gt'], lw=0.8)
    for a in ax[:3]:
        a.axvspan(*HOLD, color=fs.C['plan'], alpha=0.12, lw=0)
    ax[0].plot([], [], color=fs.C['est'], label='rump'); ax[0].plot([], [], color=fs.C['gt'], label='four feet')
    ax[0].plot([], [], color=fs.C['bad'], label='other'); ax[0].legend(fontsize=7, loc='center right')
    ax[0].set(xlabel='time (s)', ylabel='floor force / weight', title=f'{len(runs)} seeds, hold shaded')
    ax[1].axhspan(22, 34, color=fs.C['good'], alpha=0.15, lw=0); ax[1].set(xlabel='time (s)', ylabel='nose up (deg)', title='trunk pitch')
    ax[2].set(xlabel='time (s)', ylabel='base height (mm)', title='base height')
    dx = [s['dx'] for s in sweep]
    ax[3].plot(dx, [s['rump'] for s in sweep], 'o', color=fs.C['est'], ms=4, label='rump, measured')
    ax[3].plot(dx, [s['predicted'] for s in sweep], '-', color=fs.C['est'], lw=0.8, label='rump, statics')
    ax[3].plot(dx, [s['front'] for s in sweep], '^', color=fs.C['plan'], ms=4, label='front feet, measured')
    ax[3].plot(dx, [s['rear'] for s in sweep], 's', color=fs.C['gt'], ms=3, label='rear feet, measured')
    ax[3].axhline(0.35, color=fs.C['bad'], lw=0.8, ls=':'); ax[3].axvline(DX, color='0.5', lw=0.8, ls='--')
    ax[3].set(xlabel='front-foot line to base, dx (m)', ylabel='share of the weight, hold', title='sit pose scan, tuning seed 0'); ax[3].legend(fontsize=6.5)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry, cond = args.entry, args.entry['conditions']
    seeds = entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_sit_and_return.mp4'
    rec = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.5, azimuth=150, elevation=-10, contacts=True)) \
        if args.video else None
    runs = [run_one(s, cond, rec_factory=rec if s == seeds[0] else None) for s in seeds]
    per, ms = [], []
    for (res, ser, info) in runs:
        mm = seed_metrics(res, ser); ms.append(mm)
        per.append(dict(seed=res['condition']['seed'], friction_scale=res['condition']['friction_scale'],
                        payload_kg=res['condition']['payload_kg'], status=res['status'], reason=res['reason'] if 'reason' in res else '',
                        ends_standing=bool(res['ends_standing'] and mm), standing_reason=res['standing_reason'], completion_s=(res.get('metrics') or {}).get('completion_s'),
                        max_tilt_deg=(res.get('metrics') or {}).get('max_tilt_deg'), **(mm or {}), feasibility=info))
    fell = lambda r: r['status'] == 'aborted' or (r.get('metrics') or {}).get('max_tilt_deg', 0) > 40 \
        or (r.get('metrics') or {}).get('base_z_min_m', 1) < 0.10  # noqa: E731
    full = all(m_ is not None for m_ in ms)
    measured = dict(success_rate=float(np.mean([r['status'] == 'success' for r, _, _ in runs])),
                    n_falls=int(sum(fell(r) for r, _, _ in runs)), n_seeds=len(runs))
    if full:
        measured.update(sit_nose_up_deg_min=min(p['sit_nose_up_deg'] for p in per), sit_nose_up_deg_max=max(p['sit_nose_up_deg'] for p in per),
                        rump_load_frac=min(p['rump_load_frac'] for p in per), other_floor_force_N=max(p['other_floor_force_N'] for p in per),
                        front_foot_slip_m=max(p['front_foot_slip_m'] for p in per), final_height_error_m=max(p['final_height_error_m'] for p in per),
                        ends_standing=all(p['ends_standing'] for p in per), max_tilt_deg=max(p['max_tilt_deg'] for p in per),
                        completion_s=max(p['completion_s'] for p in per if p['completion_s'] is not None) if all(p['completion_s'] is not None for p in per) else None)
    sweep = []                                              # rump share against the base position, tuning seed 0, slide 0.09 m
    for dx in (0.12, 0.14, 0.16, 0.18):
        kw = dict(dx=dx, slide=0.09)
        res, ser, _ = run_one(entry['tuning_seeds'][0], cond, plan_kw=kw)
        mm = seed_metrics(res, ser) if res['status'] in ('success', 'timeout') else None
        m0, d0, _ = ml.perturbed_start(entry['tuning_seeds'][0], cond)
        if mm:
            sweep.append(dict(dx=dx, rump=mm['rump_load_frac'], rear=mm['rear_feet_load_frac'], front=mm['front_feet_load_frac'],
                              predicted=predicted_share(m0, d0, **kw)[0], other=mm['other_floor_force_N'], nose_up=mm['sit_nose_up_deg'],
                              z=mm['base_z_hold_m'], front_foot_slip_m=mm['front_foot_slip_m']))
    name = f'{args.id}_sit_and_return' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, sweep, args.figures / name)
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per, outputs=outputs, sweep=sweep, feasibility=runs[0][2],
                plan=dict(pitch_deg=PITCH_DEG, dx=DX, s_c=S_C, s_e=S_E, slide=SLIDE, lift=LIFT, y_plane_extra=SPREAD, T_down=T_DOWN, T_hold=T_HOLD, T_up=T_UP, kp=KP, kd=KD, lp=LP))

