"""FR03 distinguish crouching from falling: a detector from IMU, encoders and foot-contact flags alone must stay silent through
controlled crouches (including a fast one, a play bow and lying down) and fire on real falls (limp collapse, shoves).

run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec': None}; called by run.py (motionlab.stage_main).
Ground truth (true_posture, true tilt, floor contacts) is read only after the run to label and time events."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / 'skills'))
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import mujoco  # noqa: E402
import scenes  # noqa: E402
import fr03_detect as FD  # noqa: E402
import navigation as N  # noqa: E402
from common import quat_to_R  # noqa: E402

DT, CTRL_DT = N.DT, N.CTRL_DT
TAIL_S = 1.0                      # s of monitoring after a crouch ends


def standing_start(seed, conditions=None):
    """(m, d, cond): the scene model (IMU sensors) with the Go2 standing, friction, payload and joint offsets drawn as in
    motionlab.perturbed_start, held by module 07 stance computed torque for settle_s."""
    c = {**ml.protocol.CONDITIONS, **(conditions or {})}
    m, d, cond = scenes.scene(seed, c)
    rng = cond.pop('rng_state')
    q0 = sim.Q_STAND + rng.normal(0, c['joint_offset_sd_rad'], 12)
    sim.place_on_ground(m, d, q0)
    sim.run(m, d, ml.joint_ct()(m, lambda d: (q0, np.zeros(12), np.zeros(12), np.ones(4, bool))), c['settle_s'])
    cond['q0'] = q0.tolist()
    return m, d, cond


class Watch:
    """Sensors + detector + truth log, driven from the physics loop. step(m, d) after every mj_step."""

    def __init__(self, m, d, seed, rules=None):
        self.prop = N.Proprioception(m, seed, settle=0.0)
        self.idx = sim.index(m)
        self.det = None
        self.rules = rules
        self.k, self.rows, self.on = 0, [], True
        self.q_ref, self.push = None, None
        self.t0 = d.time

    def step(self, m, d):
        if self.push is not None:                      # (t_start, duration, force on the base, N): an external bump
            t = d.time - self.t0
            d.xfrc_applied[self.idx.base, :3] = self.push[2] if self.push[0] <= t < self.push[0] + self.push[1] else 0.0
        self.prop.physics_step(m, d)
        self.k += 1
        if self.k % 2:
            return
        gy, ac, q, dq, con = self.prop.read()
        if self.det is None:
            self.det = FD.Detector(ac, self.rules)
        f = self.det.update(gy, ac, con, CTRL_DT, q, self.q_ref)
        Fz = sim.foot_forces(m, d)[:, 2]
        body = any(0 in (c.geom1, c.geom2) and (c.geom1 + c.geom2) not in self.idx.feet for c in d.contact[:d.ncon])
        self.rows.append([d.time - self.t0, f['tilt'], f['w_h'], f['s'], f['n_down'], float(self.det.alarm), scenes.true_tilt_deg(d),
                          d.qpos[2], float(body), Fz.sum() / (m.body_mass.sum() * 9.81), f['e_q'], self.det.e_hip, self.det.e_sag])

    def log(self):
        return np.array(self.rows)


def runner_with(watch):
    def runner(m, d, ctrl, duration, on_step=None):
        def both(m, d):
            watch.step(m, d)
            return on_step(m, d) if on_step else None
        return sim.run(m, d, ctrl, duration, ctrl_dt=CTRL_DT, on_step=both)
    return runner


# ---- events -------------------------------------------------------------------------------------------------------------

def _body(moves, **kw):
    return dict(name='crouch', kind='body', interp='quintic', moves=moves, controller=dict(type='joint_ct', wn=20.0, zeta=1.0),
                precondition='standing', safety=dict(max_tilt_deg=40.0, min_base_height=0.05, body_ground=False), timeout=1.0, tol=0.03, **kw)


CROUCH = {
    'nominal': lambda m, d: _body([[[0, 0, -0.10], 1.2], [[0, 0, -0.10], 0.3], [[0, 0, 0], 1.2]]),
    'fast': lambda m, d: _body([[[0, 0, -0.10], 0.5], [[0, 0, 0], 0.5]]),
    'fast3': lambda m, d: _body([[[0, 0, -0.10], 0.3], [[0, 0, 0], 0.3]]),
    'deep': lambda m, d: _body([[[0, 0, -0.15], 1.5], [[0, 0, -0.15], 0.5], [[0, 0, 0], 1.5]]),
}


def _tap(factory, watch):
    """Controller factory that also hands the reference joint angles to the detector (the robot knows what it commanded)."""
    def make(m, ref):
        def ref2(d):
            out = ref(d); watch.q_ref = out[0]; return out
        return factory(m, ref2)
    return make


BUMP_N = 160.0                                           # N on the base: 16 N s, a push the Go2 survives from any of the four directions
BUMP_DIR = [(0.0, 1.0, 0.0), (0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (-1.0, 0.0, 0.0)]    # +y, -y, +x, -x


def run_crouch(name, seed, rules=None, rec=None, bump=None):
    m, d, cond = standing_start(seed)
    w = Watch(m, d, seed, rules)
    if name == 'bump':
        w.push = (1.0, 0.1, (bump or (seed % 4, BUMP_N))[1] * np.array(BUMP_DIR[(bump or (seed % 4,))[0]]))     # 1 s into the crouch, 0.1 s long, direction by seed
    sk = ml.build(CROUCH['nominal' if name == 'bump' else name](m, d))
    sk.controller = _tap(sk.controller, w)
    r = ml.run_skill(m, d, sk, rec, runner=runner_with(w), feasibility=name not in ('bow', 'lie'))
    if r['status'] == 'success':                       # tail: stand there TAIL_S more
        q_end = d.qpos[7:].copy(); w.q_ref = q_end
        sim.run(m, d, ml.joint_ct()(m, lambda d: (q_end, np.zeros(12), np.zeros(12), np.ones(4, bool))), TAIL_S, ctrl_dt=CTRL_DT,
                on_step=w.step)
    return dict(kind='crouch', name=name, seed=seed, status=r['status'], reason=r.get('reason', ''), log=w.log(), det=w.det, cond=cond)


def run_fall(name, seed, rules=None, rec=None, T_end=2.5, t_ev=0.5):
    m, d, cond = standing_start(seed)
    w = Watch(m, d, seed, rules)
    q0 = d.qpos[7:].copy(); lim = np.ones(4, bool)
    hold = ml.joint_ct()(m, lambda d: (q0, np.zeros(12), np.zeros(12), lim))
    w.q_ref = q0
    base = m.body('base').id
    shove = dict(side=(0, 1), fwd=(1, 0), back=(-1, 0), diag=(0.7, 0.7))
    mode = 'shove' if name.split('_')[0] in shove else 'limp'

    def ctrl(m, d):
        tau = hold(m, d)
        if d.time - w.t0 < t_ev or (mode == 'shove' and not name.endswith('_limp')):
            return tau
        tau = np.array(tau, float)
        tau[LIMP.get(name, slice(None))] = 0.0
        return tau

    def on(m, d):
        t = d.time - w.t0
        if mode == 'shove':
            key = name.split('_')[0]; dx, dy = shove[key]
            d.xfrc_applied[base, 0] = dx * SHOVE_N if t_ev <= t < t_ev + SHOVE_S else 0.0
            d.xfrc_applied[base, 1] = dy * SHOVE_N if t_ev <= t < t_ev + SHOVE_S else 0.0
        w.step(m, d)
    sim.run(m, d, ctrl, T_end, ctrl_dt=CTRL_DT, on_step=on)
    return dict(kind='fall', name=name, seed=seed, post=scenes.true_posture(d), log=w.log(), det=w.det, cond=cond, t_ev=t_ev)


SHOVE_N, SHOVE_S = 250.0, 0.15


def _kf(frames_moves):
    return dict(name='posture', kind='keyframes', interp='quintic', frames=frames_moves[0], moves=frames_moves[1],
                controller=dict(type='joint_ct', wn=20.0, zeta=1.0), precondition='standing',
                safety=dict(max_tilt_deg=40.0, min_base_height=0.03, body_ground=False), timeout=1.5, tol=0.05)


BOW = (0.30, 0.36)                                       # rad: front thigh forward, front calf more bent (about 10 deg of pitch)


def _bow(m, d):
    q0 = d.qpos[7:].copy(); qb = q0.copy()
    for i in (0, 1):                                     # FL, FR fold: thigh forward, calf more bent
        qb[3 * i + 1] += BOW[0]; qb[3 * i + 2] -= BOW[1]
    return _kf(({'a': q0, 'b': qb}, [['b', 1.5], ['b', 0.5], ['a', 1.5]]))


def _lie(m, d):
    q0 = d.qpos[7:].copy()
    return _kf(({'a': q0, 'b': scenes.Q_LIE}, [['b', 2.5], ['b', 0.5], ['a', 2.5]]))


CROUCH.update(bow=_bow, lie=_lie, bump=None)


LIMP = dict(left_legs=np.r_[0:3, 6:9], rear_legs=np.r_[6:12], front_legs=np.r_[0:6], right_legs=np.r_[3:6, 9:12])   # FL RL / RL RR / FL FR / FR RR


# ---- scoring ----------------------------------------------------------------------------------------------------------------
# log columns: t, tilt_est, w_h, s, n_down, alarm, true_tilt, base_z, body_contact, load fraction, e_q, e_hip, e_sag

CROUCH_TRIALS = ('nominal', 'fast', 'bow', 'lie', 'bump')
FALL_TRIALS = ('limp', 'rear_legs', 'front_legs', 'side', 'fwd', 'back', 'diag')
WORKERS = 6                                      # parallel trial processes (no rendering in them)
T_EV = 0.5                                       # s after the start of the log: motors off or shove starts


def longest(flag, dt):
    """Longest run of True in flag, seconds."""
    best = cur = 0
    for b in flag:
        cur = cur + 1 if b else 0
        best = max(best, cur)
    return best * dt


def summarise(r, rules=None):
    """Plain numbers of one trial from its log (picklable): alarm time, first reason, rule margins, truth."""
    L, det, dt = r['log'], r['det'], CTRL_DT
    pred = L[:, 1] + np.degrees(FD.RULES['pred_s'] * L[:, 2])
    out = dict(kind=r['kind'], name=r['name'], seed=r['seed'], alarm=bool(det.alarm), reason=det.reason,
               t_alarm=None if det.t_alarm is None else float(det.t_alarm) + (L[0, 0] - dt), true_tilt_max=float(L[:, 6].max()),
               tilt_est_max=float(L[:, 1].max()), pred_max=float(pred.max()), e_q_max=float(L[:, 10].max()),
               feet_low_s=float(longest(L[:, 4] <= FD.RULES['feet_min'], dt)), base_z_min=float(L[:, 7].min()),
               body_contact=bool(L[:, 8].any()), friction=r['cond'].get('friction_scale'), payload=r['cond'].get('payload_kg'))
    if r['kind'] == 'crouch':
        out['status'] = r['status']; out['final_standing'] = bool(L[-1, 7] > 0.25 and L[-1, 6] < 15)
    else:
        out['post'] = r['post']; out['t_event'] = T_EV
        out['latency_s'] = None if out['t_alarm'] is None else out['t_alarm'] - T_EV
        k = np.nonzero(L[:, 1] > FD.RULES['tilt_deg'])[0]                       # baseline: the tilt rule alone
        out['tilt_only_latency_s'] = float(L[k[0], 0] - T_EV) if len(k) else None
    return out


def trial(kind, name, seed, rules=None):
    r = (run_crouch if kind == 'crouch' else run_fall)(name, seed, rules)
    return summarise(r), r


def trial_summary(args):
    return trial(*args)[0]


def aggregate(rows):
    cr = [x for x in rows if x['kind'] == 'crouch']; fl = [x for x in rows if x['kind'] == 'fall']
    seeds = sorted({x['seed'] for x in rows})
    fallen = [x for x in fl if x['post'] != 'standing']
    lat = [x['latency_s'] for x in fallen if x['latency_s'] is not None]
    pre = [x for x in fl if x['alarm'] and x['latency_s'] is not None and x['latency_s'] < 0]
    return dict(
        crouch_trials_per_seed=min(sum(x['seed'] == sd for x in cr) for sd in seeds),
        n_false_alarms=int(sum(x['alarm'] for x in cr)) + len(pre),
        fall_detection_rate=float(np.mean([x['alarm'] for x in fallen])) if fallen else 0.0,
        alarm_latency_max_s=float(max(lat)) if len(lat) == len(fallen) and lat else float('inf'),
        max_crouch_tilt_deg=float(max(x['true_tilt_max'] for x in cr)),
        # extras, not checked
        n_crouch_trials=len(cr), n_crouch_standing_at_end=int(sum(x['final_standing'] for x in cr)),
        n_fall_trials=len(fl), n_fall_ended_down=len(fallen), n_alarms_before_event=len(pre),
        alarm_latency_min_s=float(min(lat)) if lat else None, alarm_latency_mean_s=float(np.mean(lat)) if lat else None,
        crouch_margin=dict(tilt_est_max_deg=max(x['tilt_est_max'] for x in cr), pred_max_deg=max(x['pred_max'] for x in cr),
                           e_q_max_rad=max(x['e_q_max'] for x in cr), feet_low_s_max=max(x['feet_low_s'] for x in cr)),
        tilt_only_detected=float(np.mean([x['tilt_only_latency_s'] is not None for x in fallen])) if fallen else 0.0,
        tilt_only_in_time=float(np.mean([x['tilt_only_latency_s'] is not None and x['tilt_only_latency_s'] <= 0.2 for x in fallen])) if fallen else 0.0,
        crouch_bump_e_q_max_rad=max([x['e_q_max'] for x in cr if x['name'] == 'bump'] or [0.0]))


def bump_sweep(seeds, forces=(120.0, 160.0, 200.0, 240.0)):
    """Margin study, not part of the acceptance trials: the nominal crouch with a push of each force from each direction.
    Rows: dict(seed, dir, N, alarm, standing_at_end, e_sag_max, e_all_max)."""
    import multiprocessing as mp
    jobs = [(sd, k, F) for sd in seeds for k in range(4) for F in forces]
    ctx = mp.get_context('fork'); q = ctx.Queue()

    def work(part):
        for j in part:
            r = run_crouch('bump', j[0], bump=(j[1], j[2])); L = r['log']
            q.put((j, dict(seed=j[0], dir='+y -y +x -x'.split()[j[1]], N=j[2], alarm=bool(r['det'].alarm), reason=r['det'].reason,
                           standing_at_end=bool(L[-1, 7] > 0.25 and L[-1, 6] < 15), e_sag_max=float(L[:, 12].max()), e_all_max=float(L[:, 10].max()))))
    ps = [ctx.Process(target=work, args=(jobs[w::WORKERS],)) for w in range(WORKERS)]
    for p in ps:
        p.start()
    got = dict(q.get() for _ in jobs)
    for p in ps:
        p.join()
    return [got[j] for j in jobs]


# ---- figure and video ------------------------------------------------------------------------------------------------------------

def figure(bow, limp, path):
    """Rule signals of one play bow (silent) and one limp collapse (alarm), each against its threshold."""
    import matplotlib.pyplot as plt
    import figstyle as fs
    R = FD.RULES
    fig, ax = plt.subplots(4, 2, figsize=(11.5, 7.2), sharex='col')
    for j, (r, ttl) in enumerate(((bow, 'play bow (crouch), no alarm'), (limp, 'limp collapse, motors off at 0.5 s'))):
        L = r['log']; t = L[:, 0]; pred = L[:, 1] + np.degrees(R['pred_s'] * L[:, 2])
        rows = [(pred, R['pred_deg'], 'tilt + 0.2 w_h (deg)'), (L[:, 12], R['e_acc_rad'], 'thigh/calf |q - q_ref| (rad)'),
                (L[:, 4], R['feet_min'] + 0.5, 'feet down (of 4)'), (L[:, 7], None, 'base height (m)')]
        for i, (y, th, lab) in enumerate(rows):
            ax[i, j].plot(t, y, color=fs.C['ink'], lw=1.2)
            if th is not None:
                ax[i, j].axhline(th, color=fs.C['bad'], ls='--', lw=1.0)
            if i == 1:
                ax[i, j].plot(t, L[:, 11], color=fs.C['gt'], lw=1.0, label='hip |q - q_ref|')
                ax[i, j].axhline(R['e_q_rad'], color=fs.C['bad'], ls=':', lw=1.0)
                ax[i, j].legend(loc='upper left', fontsize=8)
            if i == 0:
                ax[i, j].plot(t, L[:, 6], color=fs.C['gt'], lw=1.0, label='true tilt')
            ax[i, j].axvline(T_EV if j else 0, color='none')
            if r['det'].t_alarm is not None:
                ax[i, j].axvline(L[0, 0] - CTRL_DT + r['det'].t_alarm, color=fs.C['bad'], lw=1.2, label='alarm' if i == 0 else None)
            if i == 0:
                ax[i, j].legend(loc='upper left', fontsize=8)
            ax[i, j].set(ylabel=lab if j == 0 else '')
        if j:
            for a in ax[:, j]:
                a.axvline(T_EV, color=fs.C['gt'], ls=':', lw=1.0)
        ax[0, j].set_title(ttl); ax[3, j].set_xlabel('time (s)')
    fs.save(fig, path); plt.close(fig)


class Overlay(sim.Recorder):
    """Recorder that paints the trial label and the detector state in the top-left corner (red while the alarm is up)."""
    label, alarm = '', False

    def render(self, d):
        img = super().render(d)
        if img is None:
            return None
        from PIL import Image, ImageDraw, ImageFont
        im = Image.fromarray(img); dr = ImageDraw.Draw(im)
        try:
            ft = ImageFont.load_default(size=20)
        except TypeError:
            ft = None
        dr.rectangle([12, 12, 360, 76], fill=(184, 53, 45) if self.alarm else (225, 225, 225))
        dr.text((20, 16), self.label, fill=(255, 255, 255) if self.alarm else (40, 40, 40), font=ft)
        dr.text((20, 44), 'FALL ALARM' if self.alarm else 'no alarm', fill=(255, 255, 255) if self.alarm else (40, 40, 40), font=ft)
        return np.asarray(im)


VIDEO_TRIALS = (('crouch', 'bow', 'play bow (crouch)'), ('crouch', 'bump', f'bump {BUMP_N:.0f} N, survived'),
                ('fall', 'limp', 'limp collapse, motors off'))


def record(seed, mp4):
    """The three trials of VIDEO_TRIALS in one clip (same seed, deterministic: the alarm trace equals the scored run's)."""
    m0, _, _ = scenes.scene(seed, None)
    rec = Overlay(m0, mp4, width=960, height=540, distance=1.7, azimuth=140, elevation=-15, contacts=True)
    if not rec.ok:
        return None
    orig, seen = Watch.step, {}

    def step(self, m, d):
        orig(self, m, d)
        if seen.get('w') is not self:                     # new trial: frames are due from this sim time on
            seen['w'] = self; rec.n = int(np.ceil(d.time * rec.fps - 1e-9))
        rec.alarm = bool(self.det is not None and self.det.alarm)
        rec(m, d)
    Watch.step = step
    try:
        for kind, name, label in VIDEO_TRIALS:
            rec.label = label
            (run_crouch if kind == 'crouch' else run_fall)(name, seed)
    finally:
        Watch.step = orig
    out = rec.close(); rec.__exit__()
    return out


# ---- stage entry point ------------------------------------------------------------------------------------------------------------

MEASURED = {
    "crouch_trials_per_seed": "crouch trials per seed (nominal, fast, bow, lie, bump)",
    "n_false_alarms": "crouch trials in which the fall alarm was raised, plus fall trials whose alarm came before the motors-off or shove start",
    "fall_detection_rate": "fraction of fall trials (limp collapses and shoves that end not standing) that raised the alarm",
    "alarm_latency_max_s": "alarm time minus the motors-off or shove start, s; maximum over fall trials",
    "max_crouch_tilt_deg": "largest true tilt in the crouch trials, degrees (scenario check)"
}


def run(args):
    import multiprocessing as mp
    entry = args.entry; seeds = entry[f'{args.split}_seeds']
    jobs = [(k, n, sd) for sd in seeds for k, names in (('crouch', CROUCH_TRIALS), ('fall', FALL_TRIALS)) for n in names]
    ctx = mp.get_context('fork'); q = ctx.Queue()
    procs = [ctx.Process(target=lambda part: [q.put((j, trial_summary(j))) for j in part], args=(jobs[w::WORKERS],)) for w in range(WORKERS)]
    for p in procs:
        p.start()
    got = dict(q.get() for _ in jobs)                       # fork: the target is not pickled; only the summaries are
    for p in procs:
        p.join()
    rows = [got[j] for j in jobs]
    sweep = bump_sweep(seeds[:3])
    per_seed = [dict(seed=sd, trials=[x for x in rows if x['seed'] == sd]) for sd in seeds]
    measured = aggregate(rows)
    sd0 = seeds[0]
    name = f'{args.id}_crouch_vs_fall' + ('' if args.split == 'heldout' else '_tuning')
    _, bow = trial('crouch', 'bow', sd0); _, limp = trial('fall', 'limp', sd0)
    figure(bow, limp, args.figures / name)
    outputs = [str((args.figures / name).relative_to(args.stage)) + '.png']
    if args.video:
        mp4 = args.media / f'{args.id}_crouch_vs_fall.mp4'
        out = record(sd0, mp4)
        if out:
            outputs.append(str(pathlib.Path(out).relative_to(args.stage)))
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, detector=FD.RULES, bump_sweep=sweep)
