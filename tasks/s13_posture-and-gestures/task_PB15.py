"""PB15 heart gesture on the hind legs: the front feet draw the two halves of a heart in the air while the robot rests on its rear
feet and rear calves.

Posture (derived, README): the rump cannot carry the weight with the front legs free, because the CoM is 0.19 m ahead of the hips and
the rear feet cannot be placed more than a few centimetres in front of them while the hips are low. The hind legs therefore
fold into an L: the thigh leans forward from the hip (angle PSI_F from the vertical), the knee rests on the floor and the calf lies along
it with the foot in front. The support is the segment knee to foot of both rear legs (about 0.2 m long, 0.28 m wide); the CoM
lies over its middle and the front legs are free.

Plan (task-local, not a library skill; every phase is a whole-body path: base pose chosen, the planted feet fixed in the world, module 04
closed-form IK for each leg):
  A crouch    hips move back 0.08 m and down 0.1 m with the four feet planted, T_CROUCH
  B unfold    the rear hips swing about the planted knee K from psi = PSI_0 to PSI_F (thigh vertical, then leaning forward) while the trunk
              pitches up to ALPHA_F; the front feet unload when the CoM passes the rear feet (psi about 0.1) and are lifted to the heart
              start C0 (base frame) from the fraction S_LIFT of the phase, T_UNFOLD
  C hold, D heart (motionlab.foot_paths, 4.0 s, left half shifted +0.03 m, right half mirrored), a straight return of the feet to the
  cusp, hold, then B and A reversed.
Controller `joint_pd_cf`: joint PD plus the static feedforward tau_ff = qfrc_bias - qfrc_constraint (gravity and the measured contact
forces mapped to the joints: g_j(q) - J_c^T f_c over every contact, the knees included), first-order low-pass LP.
motionlab.check supplies joint_limit, joint_speed and self_collision; the planted-feet checks (stance_slip, com_margin, grf,
torque) do not apply to a posture with the front feet in the air (README, PB12). The contact-aware checks are measured instead:
`front_load_frac`, `rear_support_com_margin_m` (hull of the rear contact points). Thresholds: acceptance.json['PB15'].
run(args) -> {'measured', 'per_seed', 'outputs', 'feasibility', 'plan'}."""
import pathlib
import sys

import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules'), str(HERE)]
import motionlab as ml  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import scenes  # noqa: E402
import sim  # noqa: E402
from common import LEGS, quat_to_R  # noqa: E402
from kinematics import Leg  # noqa: E402
from motionlab.skill import Safety, Skill, standing  # noqa: E402
from motionlab.trajectory import DT, Traj, heart, mirror_curve, parametric, scaling  # noqa: E402
from scipy.spatial import ConvexHull  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402
from scipy.spatial.distance import cdist  # noqa: E402

STATUS = 'tuning'
# ---- plan constants ----------------------------------------------------------------------------------------------------------
PSI_0, PSI_F = 0.70, -0.30           # rad, thigh angle from the vertical (positive: knee behind the hip), start and end of the unfold
ALPHA_F = np.radians(18.0)           # rad, trunk nose-up pitch at the end of the unfold
C0 = np.array([0.36, 0.03, -0.22])   # m, base frame: where the left foot starts the heart (the cusp); the right foot is the mirror
WIDTH, SHIFT = 0.12, 0.03            # m, heart width; the halves are shifted +-SHIFT in y
T_CROUCH, T_UNFOLD, T_HOLD, T_HEART, T_RET = 1.1, 2.2, 0.25, 4.0, 0.6   # s
KNEE_DZ = 0.012                      # m, the planted knee is pressed this far below the foot centre so both calves load the floor
S_LIFT, H_LIFT = 0.45, 0.04          # fraction of the unfold at which the front feet leave, m world-vertical lift of the swing
KP, KD, LP = 150.0, 8.0, 0.3         # N m/rad, N m s/rad, s (feedforward low-pass)
T_RAISED = (T_CROUCH + T_UNFOLD, T_CROUCH + T_UNFOLD + 2 * T_HOLD + T_HEART + T_RET)   # s, window in which the front legs are free
T_HEART0 = T_CROUCH + T_UNFOLD + T_HOLD
HEART = heart(np.zeros(3), WIDTH)


def left_curve(c0=C0):
    return parametric(lambda s: np.asarray(c0) + HEART(0.5 * np.asarray(s)) + 0.0)


def pitch_up(R):
    return float(np.arcsin(np.clip(R[2, 0], -1, 1)))


def Ry(b):
    c, s = np.cos(b), np.sin(b)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def forward_plan(m, d, psi0=PSI_0, psif=PSI_F, alpha_f=ALPHA_F, c0=C0, T1=T_CROUCH, T2=T_UNFOLD, s_lift=S_LIFT, lift=H_LIFT, dz=KNEE_DZ):
    """Stand -> raised posture (heart start). Returns a Traj (stance False for the front legs from the lift) and the base poses (p, R)."""
    L = ml.trajectory.legs(m)
    p0, R0 = d.qpos[:3].copy(), quat_to_R(d.qpos[3:7]); a0 = pitch_up(R0)
    P = sim.foot_positions(m, d).copy()
    l1, l2, hx = L[2].l1, L[2].l2, L[2].hip[0]
    K = np.array([P[2:, 0].mean() - np.sqrt(l2 ** 2 - dz ** 2), P[2:, 2].mean() - dz])   # knee, world (x, z): calf along the floor, foot in front
    arc = lambda psi: K + l1 * np.array([np.sin(psi), np.cos(psi)])  # noqa: E731
    yaw, _, roll0 = Rotation.from_matrix(R0).as_euler('ZYX')         # the start roll is removed during the crouch: a rolled trunk
    Rz = Rotation.from_euler('Z', yaw).as_matrix()                   # puts one knee a few mm lower than the other

    def Rot(a, wr=1.0):
        return Rz @ Ry(-a) @ Rotation.from_euler('X', roll0 * (1 - wr)).as_matrix()
    hb = np.array([hx, 0.0, 0.0])

    def base(hip, a, wr=1.0):
        R = Rot(a, wr)
        return np.array([hip[0], p0[1], hip[1]]) - R @ hb, R
    hip0 = np.array([p0[0], p0[2]]) + (R0 @ hb)[[0, 2]]
    n1, n2 = round(T1 / DT), round(T2 / DT)
    q = d.qpos[7:].copy()
    Q, FT, ST, poses, frozen = [], [], [], [], None
    up = lambda R: R.T @ np.array([0.0, 0.0, 1.0])                   # noqa: E731

    def solve(p, R, tgt, prev):
        out, un = prev.copy(), False
        for i in range(4):
            sol = L[i].ik_closed_form(R.T @ (tgt[i] - p))
            if len(sol) == 0:
                un = True
            else:
                out[3 * i:3 * i + 3] = sol[np.argmin(np.abs(sol - prev[3 * i:3 * i + 3]).sum(1))]
        return out, un

    for k in range(n1 + n2 + 1):
        if k <= n1:
            w = scaling('quintic', k / n1)[0]; p, R = base(hip0 + w * (arc(psi0) - hip0), a0, w); u = 0.0
        else:
            u = (k - n1) / n2; w = scaling('quintic', u)[0]
            p, R = base(arc(psi0 + w * (psif - psi0)), a0 + w * (alpha_f - a0))
        tgt, feet, stance = P.copy(), np.full((4, 3), np.nan), np.ones(4, bool)
        if u >= s_lift:
            if frozen is None:
                p_, R_ = poses[-1]; frozen = [R_.T @ (P[i] - p_) for i in (0, 1)]
            wl = scaling('quintic', (u - s_lift) / (1 - s_lift))[0]
            for i, sg in ((0, 1), (1, -1)):
                tb = (1 - wl) * frozen[i] + wl * c0 * np.array([1, sg, 1]) + lift * np.sin(np.pi * wl) * up(R)
                tgt[i] = p + R @ tb; feet[i] = tb
            stance[:2] = False
        q, un = solve(p, R, tgt, q)
        if un:
            raise ValueError(f'forward plan unreachable at t = {k * DT:.3f} s')
        Q.append(q); FT.append(feet); ST.append(stance); poses.append((p, R))
    Q = np.array(Q)
    qd = np.gradient(Q, DT, axis=0); qdd = np.gradient(qd, DT, axis=0)
    return Traj(np.arange(len(Q)) * DT, Q, qd, qdd, np.array(ST), np.array(FT), np.zeros((len(Q), 4), bool)), poses


def reverse(tr):
    return Traj(tr.t, tr.q[::-1].copy(), -tr.qd[::-1], tr.qdd[::-1].copy(), tr.stance[::-1].copy(), tr.feet[::-1].copy(),
                tr.unreachable[::-1].copy())


def plan(m, d, **kw):
    fwd, _ = forward_plan(m, d, **kw)
    qe, st = fwd.q[-1], (False, False, True, True)
    hrt = ml.foot_paths(m, qe, {'FL': left_curve(kw.get('c0', C0)), 'FR': mirror_curve(left_curve(kw.get('c0', C0)))}, T_HEART, stance=st)
    c = left_curve(kw.get('c0', C0)); a, b = c(np.array([1.0]))[0], c(np.array([0.0]))[0]
    ret = ml.foot_paths(m, hrt.q[-1], {'FL': ml.line(a, b), 'FR': ml.line(a * [1, -1, 1], b * [1, -1, 1])}, T_RET, stance=st)
    hold = lambda: ml.hold(qe, T_HOLD, st)  # noqa: E731
    return fwd.then(hold()).then(hrt).then(ret).then(hold()).then(reverse(fwd))


def joint_pd_cf(kp=KP, kd=KD, lp=LP):
    """Joint PD + contact-force feedforward. tau_ff = g_j(q) - sum_c J_c,j^T f_c = (qfrc_bias - qfrc_constraint) on the joint rows,
    the sum running over every contact (feet, knees, thigh ends), low-passed with time constant lp."""
    def make(m, ref):
        st, a = {}, m.opt.timestep / (lp + m.opt.timestep)

        def ctrl(m, d):
            q_d, v_d, _, _ = ref(d)
            ff = (d.qfrc_bias - d.qfrc_constraint)[6:]
            st['ff'] = ff.copy() if 'ff' not in st else st['ff'] + a * (ff - st['ff'])
            return kp * (q_d - d.qpos[7:]) + kd * (v_d - d.qvel[6:]) + st['ff']
        return ctrl
    return make


def make_skill(**kw):
    ctl = {k: kw.pop(k) for k in ('kp', 'kd', 'lp') if k in kw}
    return Skill('heart_on_hind_legs', lambda m, d: plan(m, d, **kw), joint_pd_cf(**ctl), standing,
                 safety=Safety(max_tilt_deg=38.0, min_base_height=0.10, body_ground=False), timeout=1.5)


# ---- measurement ------------------------------------------------------------------------------------------------------------

def rear_contacts(m, d, fmin=0.5):
    """Floor contacts of the rear legs and of the rump box (geom 6) that carry at least fmin N: [(geom, x, y, f)]."""
    out, f6 = [], np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        if 0 not in (c.geom1, c.geom2):
            continue
        g = int(c.geom2 if c.geom1 == 0 else c.geom1)
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or ''
        if g == 6 or nm[:2] in ('RL', 'RR'):
            mujoco.mj_contactForce(m, d, i, f6)
            if f6[0] >= fmin:
                out.append((g, c.pos[0], c.pos[1], f6[0]))
    return out


def hull_margin(pts, p):
    """Signed distance (m, positive inside) from p to the convex hull of the 2-D points; -inf when the hull has no area."""
    pts = np.asarray(pts)
    if len(pts) < 3:
        return -np.inf
    try:
        h = ConvexHull(pts)
    except Exception:
        return -np.inf
    # facet equations: n . x + b <= 0 inside, n unit outward
    return float(np.min(-(h.equations[:, :2] @ p + h.equations[:, 2])))


class Series:
    def __init__(self, m):
        self.m, self.idx, self.L = m, sim.index(m), [Leg(m, l) for l in LEGS]
        self.W = float(m.body_subtreemass[1] * 9.81)
        self.rows, self.first = [], {}

    def __call__(self, m, d):
        t = d.time
        rep = scenes.contact_report(m, d)
        rc = rear_contacts(m, d)
        com = d.subtree_com[1][:2].copy()
        q = d.qpos[7:].copy()
        fk = np.array([self.L[i].fk(q[3 * i:3 * i + 3]) for i in range(4)])
        R = quat_to_R(d.qpos[3:7])
        self.rows.append(dict(t=t, front=rep['front_legs'] + float(np.sum(rep['feet'][:2])), head=rep['rump'] - sum(c[3] for c in rc if c[0] == 6),
                              rump=sum(c[3] for c in rc if c[0] == 6), rear=float(np.sum(rep['feet'][2:])) + rep['rear_legs'], other=rep['other'],
                              margin=hull_margin([(c[1], c[2]) for c in rc], com) if rc else -np.inf,
                              pitch=pitch_up(R), tilt=float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))), fk=fk, base=d.qpos[:3].copy(),
                              contacts=[(c[0], c[1], c[2]) for c in rc], com=com))


def seed_metrics(res, ser, W):
    """Window metrics from the series; t is time from the skill start."""
    if res['status'] not in ('success', 'timeout'):
        return None
    rows = ser.rows
    t = np.array([r['t'] for r in rows]) - res['t_start']
    inw = (t >= T_RAISED[0]) & (t <= T_RAISED[1])
    inh = (t >= T_HEART0) & (t <= T_HEART0 + T_HEART)
    ing = (t >= T_HEART0) & (t <= T_RAISED[1])                 # heart plus the return of the feet to the cusp
    A = lambda k: np.array([r[k] for r in rows])  # noqa: E731
    fk = A('fk'); pitch = A('pitch'); marg = A('margin')
    # recorded feet vs plan, heart window
    cl = left_curve(); s = np.linspace(0, 1, 400)
    PL = cl(s); PR = PL * np.array([1, -1, 1])
    fh = fk[inh]; th = t[inh] - T_HEART0
    sq = scaling('quintic', th / T_HEART)[0]
    planL, planR = cl(sq), cl(sq) * np.array([1, -1, 1])
    eL, eR = np.linalg.norm(fh[:, 0] - planL, axis=1), np.linalg.norm(fh[:, 1] - planR, axis=1)
    haus = lambda P, F: float(cdist(P, F).min(1).max())  # noqa: E731
    sym = np.linalg.norm(np.c_[fh[:, 0, 0] - fh[:, 1, 0], fh[:, 0, 1] + fh[:, 1, 1], fh[:, 0, 2] - fh[:, 1, 2]], axis=1)
    gap = np.linalg.norm(fh[:, 0] - fh[:, 1], axis=1)
    # rear contact slip in the raised window
    pos = {}
    for r, w_ in zip(rows, inw):
        if w_:
            for g, x, y in r['contacts']:
                pos.setdefault(g, []).append((x, y))
    slip = max([float(np.linalg.norm(np.array(v) - v[0], axis=1).max()) for v in pos.values()] or [0.0])
    mm = res['metrics']
    return dict(heart_shape_error_m=max(haus(PL, fh[:, 0]), haus(PR, fh[:, 1])),
                symmetry_rms_m=float(np.sqrt((sym ** 2).mean())),
                foot_rms_error_m=float(np.sqrt(((eL ** 2 + eR ** 2) / 2).mean())),
                min_foot_gap_m=float(gap.min()),
                pitch_drift_deg=float(np.degrees(np.abs(pitch[ing] - pitch[ing][0]).max())),
                front_load_frac=float(A('front')[inw].max() / W), rump_slip_m=slip,
                rear_support_com_margin_m=float(marg[inw].min()),
                max_tilt_deg=float(A('tilt').max()), rump_load_frac=float(A('rump')[inw].max() / W),
                rear_load_frac=float(A('rear')[inw].mean() / W), head_load_frac=float(A('head')[inw].max() / W),
                total_s=mm.get('completion_s'), heart_foot_err_max_m=float(max(eL.max(), eR.max())))


def run_one(seed, conditions, rec_factory=None, **kw):
    m, d, cond = ml.perturbed_start(seed, conditions)
    skill = make_skill(**kw)
    traj = skill.plan(m, d)
    rep = ml.check(m, d, traj)
    keep = ('joint_limit', 'joint_speed', 'self_collision')
    bad = [f for f in rep['failures'] if f['check'] in keep]
    info = dict(worst={k: rep['worst'][k] for k in keep if k in rep['worst']}, failures_used=sorted({f['check'] for f in bad}),
                ignored=sorted({f['check'] for f in rep['failures']} - set(keep)))
    rec = rec_factory(m) if rec_factory else None
    ser = Series(m)

    def runner(m, d, ctrl, T, on_step=None):
        def step(m, d):
            on_step(m, d); ser(m, d)
        return sim.run(m, d, ctrl, T, on_step=step)
    if bad:
        res = dict(status='infeasible', reason=', '.join(sorted({f['check'] for f in bad})), t_start=float(d.time))
    else:
        res = ml.run_skill(m, d, skill, rec, feasibility=False, runner=runner)
    res['ends_standing'], res['standing_reason'] = standing(m, d)
    if rec is not None:
        res['video'] = rec.close()
        res['still'] = rec.still(d, pathlib.Path(res['video']).with_suffix('.png')) if res['video'] else None
        rec.__exit__()
    return dict(res, condition=cond), ser, info, traj


def figure(runs, path):
    fig, ax = plt.subplots(1, 4, figsize=(15.5, 3.5))
    cl = left_curve(); s = np.linspace(0, 1, 200); PL = cl(s)
    ax[0].plot(PL[:, 1], PL[:, 2], '--', color=fs.C['plan'], lw=1.2, label='plan'); ax[0].plot(-PL[:, 1], PL[:, 2], '--', color=fs.C['plan'], lw=1.2)
    for res, ser, _, _ in runs:
        if res['status'] not in ('success', 'timeout'):
            continue
        rows = ser.rows; t = np.array([r['t'] for r in rows]) - res['t_start']
        inh = (t >= T_HEART0) & (t <= T_HEART0 + T_HEART); fk = np.array([r['fk'] for r in rows])[inh]
        ax[0].plot(fk[:, 0, 1], fk[:, 0, 2], color=fs.C['gt'], lw=0.7); ax[0].plot(fk[:, 1, 1], fk[:, 1, 2], color=fs.C['est'], lw=0.7)
        ax[1].plot(t, [np.degrees(r['pitch']) for r in rows], color=fs.C['gt'], lw=0.7)
        ax[2].plot(t, np.array([r['front'] for r in rows]) / ser.W, color=fs.C['bad'], lw=0.7)
        mg = np.array([r['margin'] for r in rows]); mg = np.where(np.isfinite(mg), mg, np.nan)
        ax[3].plot(t, mg * 1e3, color=fs.C['gt'], lw=0.7)
    ax[0].plot([], [], color=fs.C['gt'], label='left foot'); ax[0].plot([], [], color=fs.C['est'], label='right foot')
    ax[0].set(xlabel='y in base frame (m)', ylabel='z in base frame (m)', title='the heart, recorded feet', aspect='equal'); ax[0].legend(fontsize=7)
    for a in ax[1:]:
        a.axvspan(*T_RAISED, color=fs.C['plan'], alpha=0.12, lw=0)
    ax[1].set(xlabel='time (s)', ylabel='nose up (deg)', title='trunk pitch')
    ax[2].set(xlabel='time (s)', ylabel='front floor force / weight', title='front legs on the floor'); ax[2].axhline(0.02, color='0.5', lw=0.8, ls=':')
    ax[3].set(xlabel='time (s)', ylabel='margin (mm)', title='CoM inside the rear-contact hull'); ax[3].axhline(20, color='0.5', lw=0.8, ls=':')
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry, cond = args.entry, args.entry['conditions']
    seeds = entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_heart_on_hind_legs.mp4'
    rec = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=2.2, azimuth=125, elevation=-12, contacts=False)) \
        if args.video else None
    runs = [run_one(s, cond, rec_factory=rec if s == seeds[0] else None) for s in seeds]
    per, ms = [], []
    for (res, ser, info, _) in runs:
        mm = seed_metrics(res, ser, ser.W) if res['status'] in ('success', 'timeout') else None; ms.append(mm)
        per.append(dict(seed=res['condition']['seed'], friction_scale=res['condition']['friction_scale'], payload_kg=res['condition']['payload_kg'],
                        status=res['status'], reason=res.get('reason', ''), ends_standing=bool(res['ends_standing'] and mm),
                        standing_reason=res['standing_reason'], **(mm or {}), feasibility=info))
    fell = lambda r: r['status'] == 'aborted' or (r.get('metrics') or {}).get('base_z_min_m', 1) < 0.10  # noqa: E731
    ok = lambda r, mm: r['status'] == 'success' and bool(r['ends_standing']) and mm is not None  # noqa: E731
    measured = dict(success_rate=float(np.mean([ok(r, mm) for (r, _, _, _), mm in zip(runs, ms)])),
                    n_falls=int(sum(fell(r) for r, _, _, _ in runs)), n_seeds=len(runs))
    if all(mm is not None for mm in ms):
        for k in ('heart_shape_error_m', 'symmetry_rms_m', 'foot_rms_error_m', 'pitch_drift_deg', 'front_load_frac', 'rump_slip_m', 'max_tilt_deg', 'total_s'):
            measured[k] = max(p[k] for p in per)
        measured['min_foot_gap_m'] = min(p['min_foot_gap_m'] for p in per)
        measured['rear_support_com_margin_m'] = min(p['rear_support_com_margin_m'] for p in per)
    name = f'{args.id}_heart_on_hind_legs' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, args.figures / name)
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per, outputs=outputs, feasibility=runs[0][2],
                plan=dict(psi0=PSI_0, psif=PSI_F, alpha_f_deg=float(np.degrees(ALPHA_F)), c0=C0.tolist(), width=WIDTH, shift=SHIFT,
                          T_crouch=T_CROUCH, T_unfold=T_UNFOLD, T_hold=T_HOLD, T_heart=T_HEART, s_lift=S_LIFT, kp=KP, kd=KD, lp=LP))


if __name__ == '__main__':
    # Demonstration of one seed: flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s13_posture-and-gestures/task_PB15.py 1000
    # Same simulation as run.py (deterministic), so it records the first held-out seed without a second acceptance run.
    import json
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 1000
    media = HERE / 'media'; media.mkdir(exist_ok=True)
    cond = json.loads((HERE / 'acceptance.json').read_text())['PB15']['conditions']
    out = media / 'PB15_heart_on_hind_legs.mp4'
    res, ser, info, _ = run_one(seed, cond, rec_factory=lambda m: sim.Recorder(m, out, width=960, height=540, distance=2.2, azimuth=125, elevation=-12))
    print(res['status'], res.get('video'), res.get('still'))
