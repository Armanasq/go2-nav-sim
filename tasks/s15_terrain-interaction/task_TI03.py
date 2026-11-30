"""TI03 place one foot on a platform (Cartesian control). A motion-lab skill, not stage 5's crawl: from the standing start the
body shifts over the three feet that stay (com_shift), the front-left foot rises 0.04 m above the platform, moves forward to a point EDGE_OFF past the platform edge (a world-frame target, not an advance from where it stood),
lowers until it presses PRESS into the platform top and holds, then retraces the path; the other three feet stay planted.
Scene: scenes/TI03_platform.xml (a 0.05 m high box whose near edge is 0.03 m beyond the nominal FL foot, on the left half).
run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec'}."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import mujoco  # noqa: E402

REUSES = ('motionlab.foot_paths', 'motionlab.com_shift', 'motionlab.check', 'motionlab.return_to_stand')
H_PLAT = 0.05                    # m, platform height (stage 5.05's first height, from the reachable workspace)
X_EDGE = 0.2234                  # m, platform edge x in the world: nominal FL foot x (hip 0.1934, Q_STAND foot under the hip) + 0.03
EDGE_OFF, CLEAR, PRESS = 0.04, 0.04, 0.020   # m: platform edge to foot centre at the hold, clearance above the platform top, depth the target lies below the surface
T_UP, T_FWD, T_DOWN, T_HOLD = 0.7, 0.9, 0.8, 0.8   # s
FL_UP = (False, True, True, True)
HOLD_SKIP_S = 0.3               # s of the hold before the contact force is judged


def platform_scene(h=H_PLAT, x_edge=X_EDGE):
    geoms = [f'<geom name="platform" type="box" size="0.30 0.28 {h / 2:.4f}" pos="{x_edge + 0.30:.4f} 0.32 {h / 2:.4f}" '
             f'rgba="0.55 0.5 0.42 1" friction="0.8 0.02 0.01"/>']
    return ti.write_scene('TI03_platform', geoms)


def nominal_scene():
    return platform_scene()


def place_plan(h, st=None):
    """plan(m, d) for the place-and-retrace skill on a platform of height h; st (dict) receives the planned times and start."""
    def plan(m, d):
        q = d.qpos[7:19].copy()
        f = ml.legs(m)[0].fk(q[:3])                                   # FL foot, base frame, measured posture
        z0 = float(sim.foot_positions(m, d)[0, 2])                    # world height of the sphere centre now
        dz = h + ti.R_FOOT - PRESS - z0                               # rise of the target above the foot, world z = base z (level)
        up = dz + CLEAR
        R = sim.base_pose(d)[2]; hd_xy = R[:2, 0] / np.linalg.norm(R[:2, 0])
        dx = (X_EDGE + EDGE_OFF - float(sim.foot_positions(m, d)[0, 0])) / hd_xy[0]   # advance along the heading that lands the foot on the world target
        a, b, c, e = f, f + [0, 0, up], f + [dx, 0, up], f + [dx, 0, dz]
        seg = lambda q0, p0, p1, T: ml.foot_paths(m, q0, {'FL': ml.line(p0, p1)}, T)   # noqa: E731
        s1 = seg(q, a, b, T_UP); s2 = seg(s1.q[-1], b, c, T_FWD); s3 = seg(s2.q[-1], c, e, T_DOWN)
        hd = ml.hold(s3.q[-1], T_HOLD, FL_UP)
        r1 = seg(hd.q[-1], e, c, T_DOWN); r2 = seg(r1.q[-1], c, b, T_FWD); r3 = seg(r2.q[-1], b, a, T_UP)
        if st is not None:
            st.update(t_hold=(T_UP + T_FWD + T_DOWN, T_UP + T_FWD + T_DOWN + T_HOLD), foot0=sim.foot_positions(m, d)[0, :2].copy(),
                      heading=hd_xy, dx=dx)
        return s1.then(s2).then(s3).then(hd).then(r1).then(r2).then(r3).then(ml.hold(r3.q[-1], 0.3))
    return plan


def make_skill(h=H_PLAT, st=None):
    return ml.Skill('place_FL', place_plan(h, st), ml.joint_ct(), tol=0.05, timeout=1.5)


def rejections(entry):
    """Pre-flight on the robot-only model (ti.preflight): the nominal chain must pass; the placement without the weight shift and a
    0.30 m platform must be refused before anything moves."""
    seed = entry['tuning_seeds'][0]
    nominal, m, d, shift = ti.preflight(seed, entry, make_skill().plan)
    no_shift = ml.check(m, d, make_skill().plan(m, d))
    too_high = ti.preflight(seed, entry, make_skill(0.30).plan)[0]
    brief = lambda r: [dict(check=f['check'], value=f['value'], t=f['t']) for f in r['failures']]  # noqa: E731
    return dict(nominal_worst=nominal['worst'], nominal_ok=nominal['ok'], no_shift=brief(no_shift), too_high=brief(too_high)), \
        not no_shift['ok'], not too_high['ok']


class Probe:
    """monitor(m, d, name, t): while place_FL runs, the FL-platform contact force and every other robot-platform contact."""

    def __init__(self, m):
        self.m, self.pl = m, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'platform')
        self.fl = int(sim.index(m).feet[0]); self.t, self.f, self.other = [], [], 0

    def __call__(self, m, d, name, t):
        if name != 'place_FL':
            return None
        f6, fn, other = np.zeros(6), 0.0, False
        for i in range(d.ncon):
            c = d.contact[i]
            if self.pl in (c.geom1, c.geom2):
                g = c.geom2 if c.geom1 == self.pl else c.geom1
                if g == self.fl:
                    mujoco.mj_contactForce(m, d, i, f6); fn += f6[0]
                elif m.geom_bodyid[g] > 0 and g != self.pl:
                    other = True
        self.t.append(t); self.f.append(fn); self.other += int(other)
        return None


def one_seed(seed, entry, scene, rec_factory=None):
    st = {}
    pre = ti.preflight(seed, entry, make_skill().plan)[0]
    if not pre['ok']:
        return dict(seed=int(seed), success=False, fell=False, status=['infeasible'], reason=[', '.join(f['check'] for f in pre['failures'])])
    with ti.in_scene(scene):
        m, d, cond = ml.perturbed_start(seed, entry['conditions'])
    pr, rec = Probe(m), rec_factory(m) if rec_factory else None
    rs = ti.run_chain(m, d, [ml.com_shift('FL'), make_skill(H_PLAT, st), ml.return_to_stand()], rec=rec, monitor=pr)
    ok = len(rs) == 3 and all(r['status'] == 'success' for r in rs)
    row = dict(seed=int(seed), friction_scale=cond['friction_scale'], payload_kg=cond['payload_kg'], status=[r['status'] for r in rs],
               reason=[r['reason'] for r in rs], success=ok)
    if len(rs) >= 2 and 'log' in rs[1]:
        lg, k = rs[1]['log'], rs[1]['metrics']
        t = np.array(pr.t); f = np.array(pr.f)
        w = (t >= st['t_hold'][0] + HOLD_SKIP_S) & (t <= st['t_hold'][1])
        j = np.flatnonzero((lg['t'] >= st['t_hold'][0] + HOLD_SKIP_S) & (lg['t'] <= st['t_hold'][1]))
        fx = lg['foot_xy'][j, 0:2]
        tgt = st['foot0'] + st['dx'] * st['heading']
        row.update(press_force_min_N=float(f[w].min()) if w.any() else None,
                   placement_error_m=float(np.linalg.norm(fx - tgt, axis=1).max()) if len(j) else None,
                   landing_edge_distance_m=float(fx[:, 0].min() - X_EDGE) if len(j) else None,
                   n_other_platform_contacts=int(pr.other), **{x: k.get(x) for x in ('max_foot_slip_m', 'max_tilt_deg', 'peak_torque_frac')})
        row['fell'] = bool(any(r.get('metrics', {}).get('fell') for r in rs))
    if rec is not None:
        video = rec.close(); row['video'] = str(video) if video else None
        row['still'] = str(rec.still(d, pathlib.Path(video).with_suffix('.png'))) if video else None
        rec.__exit__()
    return row


def run(args):
    entry, scene = args.entry, nominal_scene()
    info, no_shift_rej, high_rej = rejections(entry)
    seeds = entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_place_foot.mp4'
    rf = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.5, azimuth=60, elevation=-14, contacts=True)) if args.video else None
    rows = [one_seed(s, entry, scene, rf if args.video and s == seeds[0] else None) for s in seeds]
    measured = ti.worst(rows, lower=('placement_error_m', 'max_foot_slip_m', 'max_tilt_deg', 'peak_torque_frac', 'n_other_platform_contacts'),
                        higher=('landing_edge_distance_m', 'press_force_min_N'))
    measured.update(success_rate=float(np.mean([r['success'] for r in rows])), n_falls=int(sum(r.get('fell', True) for r in rows)),
                    no_shift_rejected=no_shift_rej, too_high_rejected=high_rej)
    name = f'{args.id}_{args.split}'
    ti.threshold_figure(rows, entry, args.figures / name, f'{args.id} per seed, 1 = threshold ({args.split})')
    outs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=rows, outputs=outs, feasibility=info)
