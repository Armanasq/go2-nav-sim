"""Chapter 15 (docs/15-heart-gesture.md): the heart gesture in five implementations of increasing capability, each run and measured
on the same five fresh seeds (3000 to 3004, PB15's conditions). Nothing here re-implements a controller or a kinematics routine:

  1 keyframes   joint keyframes sampled from the heart and interpolated rest-to-rest (motionlab.keyframes), kinematic first,
                then executed from the four-legged stand
  2 cartesian   mirrored Cartesian foot paths through module 04 IK (motionlab.foot_paths, mirror_curve) from the stand
  3 contact     PB15 (tasks/s13_posture-and-gestures/task_PB15.py): rear L support, joint PD + contact-force feedforward
  4 optimised   the heart's size and placement chosen by a constrained optimisation over the reachable workspace (below),
                executed by the PB15 controller
  5 imitation   module 16 (MLP, behaviour cloning, DAgger) learns the PB15 controller's torques during the gesture, then
                runs alone under pushes

usage: .venv-modules/bin/python skills/tutorials/heart.py kinematic|standing|contact|optimise|optimised|imitate|figure|video
Results: skills/tutorials/results/heart_<step>.json."""
import concurrent.futures as cf
import copy
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
S13 = ROOT / 'tasks' / 's13_posture-and-gestures'
sys.path[:0] = [str(S13), str(ROOT / 'modules' / 'm16_learning')]
import task_PB15 as P  # noqa: E402  (puts skills/ and modules/ on the path)
import motionlab as ml  # noqa: E402
import mujoco  # noqa: E402
import sim  # noqa: E402
from common import quat_to_R  # noqa: E402
from motionlab.trajectory import heart, mirror_curve, parametric, scaling  # noqa: E402
from scipy.spatial.distance import cdist  # noqa: E402

RES = HERE / 'results'; RES.mkdir(exist_ok=True)
COND = json.loads((S13 / 'acceptance.json').read_text())['PB15']['conditions']
SEEDS = [3000, 3001, 3002, 3003, 3004]
LIM = None


def save(name, obj):
    (RES / f'heart_{name}.json').write_text(json.dumps(obj, indent=1, default=float) + '\n')
    print('wrote', RES / f'heart_{name}.json')


def directed_haus(plan, rec):
    """Largest distance from a planned point to the recorded path (the PB15 shape error)."""
    return float(cdist(plan, rec).min(1).max())


# ---- 1. keyframes, kinematic ------------------------------------------------------------------------------------------------
def raised_state(seed, c0=P.C0):
    """(m, d at the heart start of PB15's plan run in physics, run result so far). The state is copied when the skill clock
    reaches T_HEART0, so the optimisation and the keyframe study use the posture the robot is really in."""
    m, d, cond = ml.perturbed_start(seed, COND)
    skill = P.make_skill(c0=c0)
    snap = {}

    def runner(m, d, ctrl, T, on_step=None):
        t0 = d.time

        def step(m, d):
            on_step(m, d)
            if 'd' not in snap and d.time - t0 >= P.T_HEART0:
                snap['d'] = copy.copy(d)
        return sim.run(m, d, ctrl, T, on_step=step)
    ml.run_skill(m, d, skill, feasibility=False, runner=runner)
    return m, snap['d'], cond


def at_cusp(L, q, c):
    """q with both front feet put exactly at the cusp c (left) and its mirror (right), closed-form IK, nearest branch."""
    q = q.copy()
    for i, sg in ((0, 1), (1, -1)):
        sol = L[i].ik_closed_form(np.asarray(c) * [1, sg, 1])
        if not len(sol):
            return None
        q[3 * i:3 * i + 3] = sol[np.argmin(np.abs(sol - q[3 * i:3 * i + 3]).sum(1))]
    return q


def kinematic():
    m, d, _ = raised_state(SEEDS[0])
    q0 = at_cusp(ml.trajectory.legs(m), d.qpos[7:], P.C0)
    cl = P.left_curve(); s = np.linspace(0, 1, 400); PL = cl(s)
    full = ml.foot_paths(m, q0, {'FL': cl, 'FR': mirror_curve(cl)}, P.T_HEART, stance=(False, False, True, True))
    L = ml.trajectory.legs(m)
    rows = []
    for K in (4, 6, 8, 12, 16, 24, 48):
        ks = np.round(np.linspace(0, len(full.t) - 1, K + 1)).astype(int)
        tr = ml.keyframes(q0, [(full.q[k], P.T_HEART / K) for k in ks[1:]], stance=(False, False, True, True))
        fk = np.array([L[0].fk(q[:3]) for q in tr.q])
        e = directed_haus(PL, fk)
        # joint speed peaks: every segment is rest-to-rest, so the robot stops K times
        rows.append(dict(K=K, shape_error_m=e, peak_qd=float(np.abs(tr.qd).max()), stops=K,
                         fk=fk[::20].tolist()))
        print(f'K={K}: shape error {1e3 * e:.1f} mm, peak joint speed {np.abs(tr.qd).max():.2f} rad/s', flush=True)
    rows.append(dict(K='cartesian', shape_error_m=directed_haus(PL, np.array([L[0].fk(q[:3]) for q in full.q])),
                     peak_qd=float(np.abs(full.qd).max()), stops=0))
    print('cartesian + IK:', rows[-1])
    save('kinematic', dict(seed=SEEDS[0], rows=rows, heart=PL[::10].tolist()))


# ---- 1 and 2 executed from the four-legged stand ----------------------------------------------------------------------------
STAND_C0 = np.array([0.30, 0.03, -0.20])     # m, base frame of the stand: the cusp 7 cm above and 0.1 m ahead of the front foot


def stand_plan(m, d, kind, K=8):
    q = d.qpos[7:].copy(); L = ml.trajectory.legs(m)
    f = L[0].fk(q[:3]); fr = L[1].fk(q[3:6])
    cl = parametric(lambda s: STAND_C0 + P.HEART(0.5 * np.asarray(s)))
    st = (False, False, True, True)
    up = ml.foot_paths(m, q, {'FL': ml.line(f, STAND_C0), 'FR': ml.line(fr, STAND_C0 * [1, -1, 1])}, 1.0, stance=st)
    hrt = ml.foot_paths(m, up.q[-1], {'FL': cl, 'FR': mirror_curve(cl)}, P.T_HEART, stance=st)
    if kind == 'cartesian':
        return up.then(hrt)
    ks = np.round(np.linspace(0, len(hrt.t) - 1, K + 1)).astype(int)
    return ml.keyframes(q, [(up.q[-1], 1.0)] + [(hrt.q[k], P.T_HEART / K) for k in ks[1:]], stance=st)


def standing_one(args):
    kind, seed = args
    m, d, cond = ml.perturbed_start(seed, COND)
    skill = ml.Skill(f'heart_{kind}', lambda m, d: stand_plan(m, d, kind), ml.joint_ct())
    tr = skill.plan(m, d)
    rep = ml.check(m, d, tr)
    m2, d2, _ = ml.perturbed_start(seed, COND)
    r = ml.run_skill(m2, d2, skill, feasibility=False)        # executed anyway, to see what the check predicted
    log = r['log']
    first_body = float(log['t'][log['body']][0]) if log['body'].any() else None
    return dict(kind=kind, seed=seed, check_ok=rep['ok'], check_failures=sorted({f['check'] for f in rep['failures']}),
                com_margin_m=rep['worst'].get('com_margin'), grf=rep['worst'].get('grf'), status=r['status'], reason=r['reason'],
                t_first_body_contact_s=first_body, max_tilt_deg=r['metrics']['max_tilt_deg'], fell=r['metrics']['fell'],
                peak_torque_frac=r['metrics']['peak_torque_frac'])


def standing():
    jobs = [(k, s) for k in ('keyframes', 'cartesian') for s in SEEDS]
    with cf.ProcessPoolExecutor(10) as ex:
        rows = list(ex.map(standing_one, jobs))
    for r in rows:
        print(r)
    save('standing', rows)


# ---- 3 and 4: the PB15 controller on the nominal and on the optimised heart --------------------------------------------------
def set_heart(width, c0):
    P.HEART = heart(np.zeros(3), width)
    P.left_curve.__defaults__ = (np.asarray(c0, float),)


def contact_one(args):
    seed, width, c0, push = args
    set_heart(width, c0)
    m, d, cond = ml.perturbed_start(seed, COND)
    skill = P.make_skill(c0=np.asarray(c0))
    ser = P.Series(m)
    pusher = Push(m, push) if push else None

    def runner(m, d, ctrl, T, on_step=None):
        def step(m, d):
            if pusher:
                pusher(m, d)
            on_step(m, d); ser(m, d)
        return sim.run(m, d, ctrl, T, on_step=step)
    res = ml.run_skill(m, d, skill, feasibility=False, runner=runner)
    mm = P.seed_metrics(res, ser, ser.W) if res['status'] in ('success', 'timeout') else None
    ends, why = ml.standing(m, d)
    out = dict(seed=seed, width=width, c0=list(c0), push=push, status=res['status'], reason=res.get('reason', ''),
               ends_standing=bool(ends), **{k: res['metrics'][k] for k in ('energy_J', 'peak_torque_frac', 'max_tilt_deg', 'fell', 'completion_s')})
    if mm:
        out.update({k: mm[k] for k in ('heart_shape_error_m', 'foot_rms_error_m', 'min_foot_gap_m', 'front_load_frac',
                                       'rear_support_com_margin_m', 'pitch_drift_deg')})
    return out


class Push:
    """A horizontal force on the base for dur seconds, starting t_on seconds into the heart (applied with xfrc_applied)."""

    def __init__(self, m, spec):
        self.F, self.t_on, self.dur = np.asarray(spec['F'], float), spec['t_on'], spec['dur']
        self.base, self.t0 = sim.index(m).base, None

    def __call__(self, m, d):
        if self.t0 is None:
            self.t0 = d.time
        t = d.time - self.t0 - P.T_HEART0
        d.xfrc_applied[self.base, :3] = self.F if self.t_on <= t < self.t_on + self.dur else 0.0


PUSHES = [None, dict(F=[0, 60, 0], t_on=1.0, dur=0.2), dict(F=[-60, 0, 0], t_on=2.0, dur=0.2)]


def contact(width=P.WIDTH, c0=tuple(P.C0), name='contact'):
    jobs = [(s, width, c0, p) for p in PUSHES for s in SEEDS]
    with cf.ProcessPoolExecutor(15) as ex:
        rows = list(ex.map(contact_one, jobs))
    for r in rows:
        print({k: r.get(k) for k in ('seed', 'push', 'status', 'heart_shape_error_m', 'rear_support_com_margin_m', 'peak_torque_frac')})
    save(name, rows)


# ---- 4. the constrained optimisation over the reachable workspace -----------------------------------------------------------
GAP_MIN, MARGIN_MIN, TAU_FRAC, TAU_REAR, QD_FRAC, LIMIT_MARGIN, FLOOR_MIN = 0.05, 0.03, 0.5, 0.95, 0.5, 0.05, 0.02


class Evaluator:
    """Constraints of one candidate heart (width w, cusp c in the base frame) at the measured heart-start state."""

    def __init__(self, seed=SEEDS[0]):
        self.m, self.d0, _ = raised_state(seed)
        m = self.m
        self.L = ml.trajectory.legs(m); self.idx = sim.index(m)
        self.lo, self.hi = m.jnt_range[1:, 0], m.jnt_range[1:, 1]
        self.tau_max = m.actuator_ctrlrange[self.idx.act, 1]
        self.qd_max = ml.feasibility.Limits.from_model(m).qd_max
        self.support = [(x, y) for _, x, y, _ in P.rear_contacts(m, self.d0)]
        self.d = mujoco.MjData(m)
        self.p, self.R = self.d0.qpos[:3].copy(), quat_to_R(self.d0.qpos[3:7])

    def __call__(self, w, c, T=P.T_HEART, stride=20, detail=False):
        m, d = self.m, self.d
        c = np.asarray(c, float)
        hrt = heart(np.zeros(3), w)
        cl = parametric(lambda s: c + hrt(0.5 * np.asarray(s)))
        q0 = at_cusp(self.L, self.d0.qpos[7:], c)            # the forward plan brings the front feet to the cusp
        if q0 is None:
            return dict(ok=False, reach=1.0)
        tr = ml.foot_paths(m, q0, {'FL': cl, 'FR': mirror_curve(cl)}, T, stance=(False, False, True, True))
        out = dict(reach=float(tr.unreachable.any()), limit=np.inf, gap=np.inf, collide=0, margin=np.inf, tau=0.0, tau_rear=0.0, qd=0.0, floor=np.inf)
        Q = tr.q[::stride]; QD = tr.qd[::stride]; QDD = tr.qdd[::stride]
        out['limit'] = float(np.min(np.minimum(Q - self.lo, self.hi - Q)))
        out['qd'] = float(np.max(np.abs(QD) / self.qd_max))
        F = tr.feet[::stride]
        out['gap'] = float(np.linalg.norm(F[:, 0] - F[:, 1], axis=1).min())
        for q, qd, qdd in zip(Q, QD, QDD):
            d.qpos[:3] = self.p; d.qpos[3:7] = self.d0.qpos[3:7]; d.qpos[7:] = q
            d.qvel[:] = 0; d.qvel[6:12] = qd[:6]; d.qacc[:] = 0; d.qacc[6:12] = qdd[:6]
            mujoco.mj_fwdPosition(m, d)
            for con in d.contact[:d.ncon]:
                if con.dist <= 0 and 0 not in (con.geom1, con.geom2):
                    out['collide'] += 1
            out['margin'] = min(out['margin'], P.hull_margin(self.support, d.subtree_com[1][:2]))
            out['floor'] = min(out['floor'], float(d.geom_xpos[self.idx.feet[:2], 2].min() - m.geom_size[self.idx.feet[0], 0]))
            mujoco.mj_inverse(m, d)
            f = np.abs(d.qfrc_inverse[6:]) / self.tau_max          # rear rows: the soft contacts at this posture carry the load
            out['tau'] = max(out['tau'], float(f[:6].max())); out['tau_rear'] = max(out['tau_rear'], float(f[6:].max()))
        out['ok'] = bool(not out['reach'] and out['limit'] >= LIMIT_MARGIN and out['gap'] >= GAP_MIN and out['collide'] == 0 and out['floor'] >= FLOOR_MIN
                         and out['margin'] >= MARGIN_MIN and out['tau'] <= TAU_FRAC and out['tau_rear'] <= TAU_REAR
                         and out['qd'] <= QD_FRAC)
        return out


_EV = None


def _ev():
    global _EV
    if _EV is None:
        _EV = Evaluator()
    return _EV


def best_width(c, lo=0.02, hi=0.30, n=9):
    """Largest width that satisfies every constraint at cusp c (bisection: a larger heart reaches further from the cusp)."""
    ev = _ev()
    if not ev(lo, c)['ok']:
        return 0.0, ev(lo, c)
    for _ in range(n):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if ev(mid, c)['ok'] else (lo, mid)
    return lo, ev(lo, c)


def _cell(c):
    w, info = best_width(c)
    return dict(c=list(c), w=w, **{k: info.get(k) for k in ('margin', 'floor', 'tau', 'tau_rear', 'qd', 'gap', 'limit', 'collide', 'reach')})


def optimise():
    xs, zs = np.arange(0.22, 0.47, 0.02), np.arange(-0.32, -0.11, 0.02)
    cells = [(round(x, 3), 0.03, round(z, 3)) for x in xs for z in zs]
    with cf.ProcessPoolExecutor(32) as ex:
        rows = list(ex.map(_cell, cells, chunksize=2))
    best = max(rows, key=lambda r: (round(r['w'], 3), r['margin'] if r['w'] > 0 else -1))
    ev = _ev()
    nominal = ev(P.WIDTH, P.C0)
    # shortest duration for the optimum: inertial torque and joint speed scale as 1/T^2 and 1/T
    Ts = []
    for T in (4.0, 3.0, 2.0, 1.5, 1.0, 0.75, 0.5):
        r = ev(best['w'], best['c'], T=T); Ts.append(dict(T=T, ok=r['ok'], tau=r['tau'], tau_rear=r['tau_rear'], qd=r['qd'], margin=r['margin'], floor=r['floor']))
    print('best', best, '\nnominal PB15 heart', nominal, '\nT sweep', Ts)
    save('optimise', dict(grid=rows, best=best, nominal=dict(w=P.WIDTH, c=P.C0.tolist(), **nominal), T_sweep=Ts,
                          constraints=dict(gap_min=GAP_MIN, margin_min=MARGIN_MIN, tau_frac=TAU_FRAC, tau_rear=TAU_REAR, qd_frac=QD_FRAC, floor_min=FLOOR_MIN,
                                           limit_margin=LIMIT_MARGIN), support=ev.support, seed=SEEDS[0]))


def optimised():
    o = json.loads((RES / 'heart_optimise.json').read_text())['best']
    contact(o['w'], tuple(o['c']), name='optimised')



# ---- 5. motion imitation with module 16 ---------------------------------------------------------------------------------------
import learning as L16  # noqa: E402  (module 16: MLP, fit; numpy only)

T_WIN = (P.T_HEART0, P.T_HEART0 + P.T_HEART + P.T_RET)     # s from the skill start: the student owns the motors in this window
N_OBS = 7 + 12 + 12 + 3 + 3


def observe(d, tau):
    """Phase features of the gesture clock, joint angles and rates, gravity and angular rate in the base frame (what the
    encoders and an IMU with an attitude filter give; the base position is not observed)."""
    k = np.arange(1, 4)
    R = quat_to_R(d.qpos[3:7])
    return np.r_[tau, np.sin(2 * np.pi * k * tau), np.cos(2 * np.pi * k * tau), d.qpos[7:], d.qvel[6:], R.T @ [0, 0, -1.0], d.qvel[3:6]]


def mixed(student=None, beta=1.0, noise=0.0, seed=0, data=None):
    """Controller factory: the PB15 expert outside the window; inside it, every 4 ms, the student's torque (or, with
    probability beta per episode, the expert's, plus Gaussian noise of `noise` x the torque limit: the DART trick that
    visits the states the student will drift into). Every tick inside the window stores (observation, expert torque)."""
    rng = np.random.default_rng(seed)
    use_expert = student is None or rng.random() < beta

    def make(m, ref):
        expert = P.joint_pd_cf()(m, ref)
        st = dict(t0=None, k=0, act=None)
        tmax = m.actuator_ctrlrange[sim.index(m).act, 1]

        def ctrl(m, d):
            if st['t0'] is None:
                st['t0'] = d.time
            te = expert(m, d)                                   # always called: its feedforward filter stays current
            t = d.time - st['t0']
            if not (T_WIN[0] <= t < T_WIN[1]):
                return te
            if st['k'] % 2 == 0:
                o = observe(d, (t - T_WIN[0]) / (T_WIN[1] - T_WIN[0]))
                if data is not None:
                    data.append((o, te.copy()))
                a = te if use_expert else student(o)
                st['act'] = a + noise * tmax * rng.standard_normal(12)
            st['k'] += 1
            return st['act']
        return ctrl
    return make


def imitate_one(args):
    seed, student, beta, noise, push, record = args
    m, d, _ = ml.perturbed_start(seed, COND)
    data = [] if record else None
    skill = ml.Skill('heart_imitation', lambda m, d: P.plan(m, d), mixed(student, beta, noise, seed, data), ml.standing,
                     safety=ml.Safety(max_tilt_deg=38.0, min_base_height=0.10, body_ground=False), timeout=1.5)
    ser = P.Series(m)
    pusher = Push(m, push) if push else None

    def runner(m, d, ctrl, T, on_step=None):
        def step(m, d):
            if pusher:
                pusher(m, d)
            on_step(m, d); ser(m, d)
        return sim.run(m, d, ctrl, T, on_step=step)
    res = ml.run_skill(m, d, skill, feasibility=False, runner=runner)
    mm = P.seed_metrics(res, ser, ser.W) if res['status'] in ('success', 'timeout') else None
    out = dict(seed=seed, push=push, status=res['status'], reason=res.get('reason', ''), ends_standing=bool(ml.standing(m, d)[0]),
               **{k: res['metrics'][k] for k in ('energy_J', 'peak_torque_frac', 'max_tilt_deg', 'fell', 'completion_s')})
    if mm:
        out.update({k: mm[k] for k in ('heart_shape_error_m', 'foot_rms_error_m', 'min_foot_gap_m', 'front_load_frac',
                                       'rear_support_com_margin_m', 'pitch_drift_deg')})
    return out, data


def random_push(rng):
    a = rng.uniform(0, 2 * np.pi)
    return dict(F=[float(rng.uniform(20, 80) * np.cos(a)), float(rng.uniform(20, 80) * np.sin(a)), 0.0],
                t_on=float(rng.uniform(0.2, 3.8)), dur=0.2)


TRAIN = list(range(10))                         # training seeds; the comparison seeds 3000 to 3004 are never trained on


def imitate(rounds='4'):
    rng = np.random.default_rng(0)
    net = L16.MLP([N_OBS, 128, 128, 12], rng)
    X, Y, hist = [], [], []

    def collect(jobs):
        with cf.ProcessPoolExecutor(len(jobs)) as ex:
            out = list(ex.map(imitate_one, jobs))
        for r, data in out:
            X.extend(o for o, _ in data); Y.extend(a for _, a in data)
        return [r for r, _ in out]

    def evaluate(student, tag):
        jobs = [(s, student, 0.0, 0.0, p, False) for p in PUSHES for s in SEEDS]
        with cf.ProcessPoolExecutor(15) as ex:
            rows = [r for r, _ in ex.map(imitate_one, jobs)]
        ok = np.mean([r['status'] == 'success' and r['ends_standing'] for r in rows])
        shape = max([r.get('heart_shape_error_m', np.inf) for r in rows])
        print(f'{tag}: success {ok:.2f}, worst shape error {1e3 * shape:.2f} mm', flush=True)
        return rows
    # behaviour cloning: expert rollouts with action noise and random pushes
    pr = [random_push(np.random.default_rng([s, 0])) for s in TRAIN]
    train = collect([(s, None, 1.0, 0.05, pr[i], True) for i, s in enumerate(TRAIN)])
    loss = L16.fit(net, np.array(X), np.array(Y), rng, epochs=40)
    hist.append(dict(round=0, n=len(X), train=train, loss=loss[-1].tolist(), eval=evaluate(net.copy(), 'BC')))
    for k in range(1, int(rounds) + 1):              # DAgger: the student drives, the expert labels what it visits
        pr = [random_push(np.random.default_rng([s, k])) for s in TRAIN]
        train = collect([(s, net.copy(), 0.0, 0.0, pr[i], True) for i, s in enumerate(TRAIN)])
        loss = L16.fit(net, np.array(X), np.array(Y), rng, epochs=40)
        hist.append(dict(round=k, n=len(X), train=train, loss=loss[-1].tolist(), eval=evaluate(net.copy(), f'DAgger {k}')))
    L16.save_mlp(net, RES / 'heart_imitation_policy.npz')
    save('imitation', hist)



# ---- traces, figure and videos ------------------------------------------------------------------------------------------------
def make(kind):
    """The skill of implementation `kind` (contact, optimised, imitation) for seed-independent use."""
    if kind == 'optimised':
        o = json.loads((RES / 'heart_optimise.json').read_text())['best']; set_heart(o['w'], o['c'])
        return P.make_skill(c0=np.asarray(o['c']))
    set_heart(P.WIDTH, P.C0)
    if kind == 'contact':
        return P.make_skill()
    net = L16.load_mlp(RES / 'heart_imitation_policy.npz')
    return ml.Skill('heart_imitation', lambda m, d: P.plan(m, d), mixed(net, 0.0), ml.standing,
                    safety=ml.Safety(max_tilt_deg=38.0, min_base_height=0.10, body_ground=False), timeout=1.5)


def trace_one(args):
    kind, push, mp4 = args
    m, d, _ = ml.perturbed_start(SEEDS[0], COND)
    skill = make(kind); ser = P.Series(m); pusher = Push(m, push) if push else None
    rec = sim.Recorder(m, mp4, width=960, height=540, distance=2.0, azimuth=150, elevation=-12, contacts=bool(push)) if mp4 else None

    def runner(m, d, ctrl, T, on_step=None):
        def step(m, d):
            if pusher:
                pusher(m, d)
            on_step(m, d); ser(m, d)
        return sim.run(m, d, ctrl, T, on_step=step)
    res = ml.run_skill(m, d, skill, rec, feasibility=False, runner=runner)
    if rec is not None:
        rec.close(); rec.__exit__()
    t = np.array([r['t'] for r in ser.rows]) - res['t_start']
    inh = (t >= P.T_HEART0) & (t <= P.T_HEART0 + P.T_HEART)
    fk = np.array([r['fk'] for r in ser.rows])[inh][::10]
    return dict(kind=kind, push=push, status=res['status'], fk=fk[:, :2].tolist())


def traces():
    jobs = [(k, p, None) for k in ('contact', 'optimised', 'imitation') for p in PUSHES[:2]]
    with cf.ProcessPoolExecutor(6) as ex:
        rows = list(ex.map(trace_one, jobs))
    save('traces', rows)


def video():
    """Three clips (run serially under flock /tmp/go2_render.lock): the Cartesian heart from the stand falling, the optimised
    heart, the imitation policy under the 60 N side push. Same seed (3000) and the same simulation as the measured runs."""
    out = ROOT / 'media'
    m, d, _ = ml.perturbed_start(SEEDS[0], COND)
    skill = ml.Skill('heart_cartesian', lambda m, d: stand_plan(m, d, 'cartesian'), ml.joint_ct())
    rec = sim.Recorder(m, out / 'c15-cartesian-falls.mp4', width=960, height=540, distance=1.6, azimuth=120, elevation=-10, contacts=True)
    ml.run_skill(m, d, skill, rec, feasibility=False); rec.close(); rec.__exit__()
    trace_one(('optimised', None, out / 'c15-optimised-heart.mp4'))
    trace_one(('imitation', PUSHES[1], out / 'c15-imitation-push.mp4'))


def figure():
    import figstyle as fs
    import matplotlib.pyplot as plt
    kin = json.loads((RES / 'heart_kinematic.json').read_text())
    opt = json.loads((RES / 'heart_optimise.json').read_text())
    tr = json.loads((RES / 'heart_traces.json').read_text())
    im = json.loads((RES / 'heart_imitation.json').read_text())
    fig, ax = plt.subplots(1, 4, figsize=(16, 3.8))
    rows = [r for r in kin['rows'] if r['K'] != 'cartesian']
    K = np.array([r['K'] for r in rows]); e = np.array([r['shape_error_m'] for r in rows]) * 1e3
    ax[0].loglog(K, e, 'o-', color=fs.C['gt'], label='keyframes (measured)')
    ax[0].loglog(K, e[2] * (K[2] / K) ** 2, ':', color=fs.C['plan'], label='$\\propto 1/K^2$ through K = 8')
    ax[0].axhline(kin['rows'][-1]['shape_error_m'] * 1e3, color=fs.C['est'], lw=0.9, ls='--', label='Cartesian + IK')
    ax[0].set(xlabel='keyframes K', ylabel='shape error (mm)', title='1 vs 2: keyframes cut the curve'); ax[0].legend(fontsize=7)
    g = opt['grid']; X = sorted({r['c'][0] for r in g}); Z = sorted({r['c'][2] for r in g})
    Wm = np.full((len(Z), len(X)), np.nan)
    for r in g:
        Wm[Z.index(r['c'][2]), X.index(r['c'][0])] = r['w'] * 1e3 if r['w'] > 0 else np.nan
    im0 = ax[1].pcolormesh(X, Z, Wm, cmap='Greys', shading='nearest')
    fig.colorbar(im0, ax=ax[1], label='largest width (mm)')
    ax[1].plot(*np.array(opt['nominal']['c'])[[0, 2]], 's', color=fs.C['est'], label=f"PB15 {1e3 * opt['nominal']['w']:.0f} mm")
    ax[1].plot(*np.array(opt['best']['c'])[[0, 2]], '*', color=fs.C['plan'], ms=11, label=f"optimum {1e3 * opt['best']['w']:.0f} mm")
    ax[1].set(xlabel='cusp x, base frame (m)', ylabel='cusp z, base frame (m)', title='4: feasible heart width'); ax[1].legend(fontsize=7)
    col = dict(contact=fs.C['gt'], optimised=fs.C['plan'], imitation=fs.C['bad'])
    for r in tr:
        f = np.array(r['fk'])
        if r['push'] is None:
            for i in (0, 1):
                ax[2].plot(f[:, i, 1], f[:, i, 2], color=col[r['kind']], lw=0.9, label=r['kind'] if i == 0 else None)
        elif r['kind'] in ('contact', 'imitation'):
            for i in (0, 1):
                ax[3].plot(f[:, i, 1], f[:, i, 2], color=col[r['kind']], lw=0.9, label=f"{r['kind']}, side push" if i == 0 else None)
    for a, t in ((ax[2], '3, 4, 5: recorded feet, no push'), (ax[3], '3 and 5 under a 60 N, 0.2 s side push')):
        a.set(xlabel='y, base frame (m)', ylabel='z, base frame (m)', title=t, aspect='equal'); a.legend(fontsize=7)
    fs.save(fig, ROOT / "docs" / "img" / "c15-heart-five-ways"); plt.close(fig)
    fig, ax = plt.subplots(figsize=(5.2, 3.2))
    for j, (push, mk) in enumerate(((None, 'o'), ('side', 's'), ('back', '^'))):
        sel = {None: slice(0, 5), 'side': slice(5, 10), 'back': slice(10, 15)}[push]
        y = [max([e['heart_shape_error_m'] * 1e3 for e in h['eval'][sel] if e['status'] == 'success'] or [np.nan])
             if all(e['status'] == 'success' for e in h['eval'][sel]) else np.nan for h in im]
        n = [sum(e['status'] != 'success' for e in h['eval'][sel]) for h in im]
        ax.plot([h['round'] for h in im], y, mk + '-', color=fs.C['gt'], lw=0.9, label=f"{push or 'no'} push")
        for h, yy, nn in zip(im, y, n):
            if nn:
                ax.annotate(f"{push or 'no'} push: {nn}/5 aborted", (h['round'] + 0.05, (45 if h['round'] == 0 else 5) / 1.3 ** j), fontsize=7, color=fs.C['bad'])
    ax.set(xlabel='DAgger round (0 = behaviour cloning)', ylabel='worst shape error (mm)', title='5: imitation, comparison seeds', yscale='log', xlim=(-0.3, 4.3), ylim=(3, 60))
    ax.legend(fontsize=7); fig.tight_layout(); fs.save(fig, ROOT / 'docs' / 'img' / 'c15-imitation-rounds'); plt.close(fig)


if __name__ == '__main__':
    globals()[sys.argv[1]](*sys.argv[2:])
