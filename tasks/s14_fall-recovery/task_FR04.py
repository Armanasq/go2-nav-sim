"""FR04 detect a completed fall: from the IMU, the encoders and the FR03 alarm alone, say that the body has come to rest in a posture
that is not standing, and do it soon after it actually stopped.

run(args) -> {'measured', 'per_seed', 'outputs'}; called by run.py (motionlab.stage_main) when acceptance.json has an FR04 entry,
and by `python task_FR04.py --split tuning|heldout [--video]` (own entry in FR04_acceptance.json) before it has.
Per seed: one fall (standing Go2, motors switched off, a horizontal push on the base: direction and size drawn from the seed),
one stumble (the same push with the stance controller holding until FR03 alarms, then the FR06 reflex), and three non-falls
(stand still, crouch and rise, trot in place) that must not raise the alarm. Sensors: module 15's Proprioception (module 06 gyro
and accelerometer noise, quantised joints, foot-force contact flags with hysteresis)."""
import collections
import json
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import mujoco  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import scenes as S  # noqa: E402
import navigation as N  # noqa: E402
import estimation as E11  # noqa: E402   module 11 Legs: foot positions in the IMU frame
import fr03_detect as D3  # noqa: E402   FR03 detector: the fall-in-progress flag

G = 9.81
# detector parameters (derivations in notes/FR04.md)
W0 = 0.045              # rad/s, rest: 12-sample mean of |gyro - bias| below this (truth rest W_REST 0.05 minus a 5 mrad/s noise and drift margin)
GF = 12                 # samples (48 ms) of the moving average of |gyro - bias|
A0 = 0.30               # m/s^2, rest: the mean specific force of the last K samples differs from the K before by less than this
K_DF = 8                # samples (32 ms) per block of that difference
A_F = 0.60              # m/s^2, rest: | |f| - |f|_standing | below this (3 x 2 x the 0.1 m/s^2 bias sd: the bias projects differently on a rolled body)
N_DEB = 12              # samples (48 ms): a break of the quiet conditions shorter than this does not restart the dwell
T_DWELL = 0.20          # s, the rest conditions hold this long (the latency is T_DWELL + filter lag)
T_CAL = 0.30            # s of standing at the start of a trial: the gyro bias is measured here
H_STAND = 0.20          # m, base height above the lowest sole under which the body is lying (FR05 STAND_H; standing is 0.288 m)
# truth: the body is at rest from the last time its speed exceeds V_REST or W_REST. W_REST_OLD = 0.20 rad/s was the value of the first freeze (derivation in notes/FR04.md)
V_REST, W_REST, W_REST_OLD = 0.02, 0.05, 0.20
TILT_STAND = 10.0       # deg, the final label 'standing' needs the base above scenes.STAND_Z and the tilt below this (scenes.STAND_TILT_DEG is 5 deg)
T_PUSH, PUSH_S, T_END = 1.0, 0.15, 6.0   # s after the stand settles: motors off and push; push duration; trial length
# stumble: after the FR03 alarm the torques come from the FR06 reflex (FR06_arbiter.Arbiter 'tuck': damped joint hold, set point moved to the lying posture)
REFLEX_KP, REFLEX_KD, REFLEX_RATE, REFLEX_CAP = 10.0, 1.0, 4.0, 0.8
TAU_MAX = np.tile([23.7, 23.7, 45.43], 4)   # N m, hip, thigh, calf limits (FR06_arbiter.TAU_MAX)


class FallDetector:
    """Causal detector with a revocable output. update(t, gyro, acc, q, alarm) every IMU sample returns `state`: the declaration
    'the fall is complete'. `first` is the time of its first rise, `last` the time of the start of its most recent run, `n_runs` the number
    of rises, `fired` = `last`: the time from which the declaration holds (to the end of the trial if it is on there).
    The first T_CAL s (robot standing) give the gyro bias. Quiet = smoothed |gyro - bias| < W0, | |f| - g | < A_F
    and the specific force constant (block means differ by < A0), held for T_DWELL (breaks shorter than N_DEB samples are ignored). State = quiet for T_DWELL, the FR03 detector has
    alarmed (a fall began) and the base is below H_STAND over the lowest foot (encoders and the gravity direction)."""

    def __init__(self, dt, m):
        self.dt, self.legs = dt, E11.Legs(m)
        self.n = round(T_DWELL / dt)
        self.cal_g, self.bias = [], None
        self.gbuf, self.abuf = collections.deque(maxlen=GF), collections.deque(maxlen=2 * K_DF)
        self.win = collections.deque(maxlen=self.n)
        self.quiet_since, self.bad, self.at_rest, self.state, self.height = None, 0, False, False, None
        self.first, self.last, self.n_runs = None, None, 0

    @property
    def fired(self):
        return self.last

    def update(self, t, gyro, acc, q, alarm):
        gyro, acc = np.asarray(gyro, float), np.asarray(acc, float)
        if self.bias is None:
            self.cal_g.append(gyro)
            if t >= T_CAL:
                self.bias = np.mean(self.cal_g, axis=0)
                self.gbuf.extend(np.linalg.norm(g - self.bias) for g in self.cal_g[-GF:])
            return False
        self.gbuf.append(np.linalg.norm(gyro - self.bias))
        self.abuf.append(acc)
        self.win.append((acc, np.asarray(q, float)))
        a = np.array(self.abuf)
        df = np.inf if len(a) < 2 * K_DF else np.linalg.norm(a[K_DF:].mean(0) - a[:K_DF].mean(0))
        quiet = np.mean(self.gbuf) < W0 and abs(np.linalg.norm(acc) - G) < A_F and df < A0
        self.bad = 0 if quiet else self.bad + 1
        self.quiet_since = (t if self.quiet_since is None else self.quiet_since) if (quiet or (self.quiet_since is not None and self.bad <= N_DEB)) else None
        self.at_rest = self.quiet_since is not None and t - self.quiet_since >= T_DWELL - 1e-9 and len(self.win) == self.n
        on = False
        if self.at_rest and alarm:
            am, qm = (np.mean(x, axis=0) for x in zip(*self.win))
            self.height = base_height(self.legs, am, qm)
            on = self.height < H_STAND
        if on and not self.state:
            self.last, self.n_runs = t, self.n_runs + 1
            self.first = t if self.first is None else self.first
        self.state = on
        return on


def base_height(legs, acc_mean, q):
    """Base origin above the lowest sole (m) from the mean specific force (gravity direction in the body frame) and the foot positions
    of module 11 Legs: the same quantity as FR05's classify."""
    u = acc_mean / np.linalg.norm(acc_mean)
    F = legs(np.asarray(q, float))[0]
    return float(np.max(-(F + legs.r_imu) @ u)) + sim.FOOT_RADIUS


def _stand(seed, conditions=None):
    """Scene of module 15 (IMU sensors), friction and payload from seed, Go2 standing on module 07 stance computed torque."""
    m, d, cond = S.scene(seed, conditions)
    rng = np.random.default_rng(seed + 500)
    q0 = sim.Q_STAND + rng.normal(0, (conditions or {}).get('joint_offset_sd_rad', 0.03), 12)
    sim.place_on_ground(m, d, q0)
    hold = ml.joint_ct()(m, lambda d: (q0, np.zeros(12), np.zeros(12), np.ones(4, bool)))
    sim.run(m, d, hold, 1.0)
    return m, d, cond, hold, q0, rng


class Probe:
    """Runs Proprioception on every physics step, reads it every CTRL_DT, feeds the FR03 detector (alarm flag) and the fall detector
    and logs the sample. q_ref is the standing posture FR03 compares the joints with."""

    def __init__(self, m, seed, payload=0.0, q_ref=None):
        self.p = N.Proprioception(m, seed)
        self.rng, self.weight = np.random.default_rng(seed + 1), (m.body_subtreemass[1] - payload) * G
        self.det = FallDetector(N.CTRL_DT, m)
        self.k, self.dec, self.rows = 0, round(N.CTRL_DT / m.opt.timestep), []
        self.t0, self.q_ref, self.fr03 = None, q_ref, None
        self.q = self.dq = None

    @property
    def alarm(self):
        return self.fr03 is not None and self.fr03.alarm

    def __call__(self, m, d):
        self.p.physics_step(m, d)
        self.k += 1
        if self.k % self.dec:
            return None
        gy, ac, q, dq, c = self.p.read()
        v, w = sim.base_velocity(d)
        t = d.time - self.t0
        load = (sim.foot_forces(m, d)[:, 2] + N.SIGMA_F * self.rng.standard_normal(4)).sum() / self.weight
        self.q, self.dq = q, dq
        if self.fr03 is None:
            self.fr03 = D3.Detector(ac)
        self.det.update(t, gy, ac, q, self.alarm)
        self.fr03.update(gy, ac, c, N.CTRL_DT, q, self.q_ref)
        self.rows.append([t, np.linalg.norm(gy), np.linalg.norm(ac), load, float(self.det.at_rest), np.linalg.norm(v),
                          np.linalg.norm(w), S.true_tilt_deg(d), d.qpos[2], float(self.alarm)])
        return None


COLS = ['t', 'gyro', 'acc', 'load', 'at_rest', 'v', 'w', 'tilt', 'z', 'alarm']


def truth_rest(L, w_rest=W_REST):
    """Time (s) after which the true base speed stays below V_REST and the angular speed below w_rest to the end of the trial; None if never.
    An empty log (a skill refused by its precondition, nothing stepped) gives 0.0; the trial is still scored, and the detector, which saw no sample, has not declared."""
    L = np.asarray(L, float).reshape(-1, len(COLS))   # an empty log (the skill was refused before the first step) is a (0, n) array: no motion logged, at rest from the start
    moving = np.where((L[:, COLS.index('v')] > V_REST) | (L[:, COLS.index('w')] > w_rest))[0]
    if len(moving) == 0:
        return 0.0
    return float(L[moving[-1] + 1, 0]) if moving[-1] + 1 < len(L) else None


def posture_label(d):
    """scenes.true_posture, except that a base above STAND_Z within TILT_STAND of upright is 'standing': the standing Go2 here leans up
    to 5.3 deg (notes/FR04.md), which scenes.STAND_TILT_DEG = 5 deg calls prone."""
    p = S.true_posture(d)
    return 'standing' if (p == 'prone' and d.qpos[2] >= S.STAND_Z and S.true_tilt_deg(d) <= TILT_STAND) else p


def push_trial(seed, kind, conditions=None, rec_factory=None):
    """kind 'fall': motors switched off at T_PUSH and a push of 100-260 N for PUSH_S; kind 'stumble': the same push, 100-200 N,
    with the stance controller holding the posture until FR03 alarms, then the FR06 reflex (damped hold whose set point moves to the
    lying posture at REFLEX_RATE). Direction and size drawn from the seed (rng seed + 500, after the 12 joint offsets). Returns the
    log, the true rest time, the detection time and the truth label."""
    m, d, cond, hold, q0, rng = _stand(seed, conditions)
    ang = rng.uniform(0, 2 * np.pi)
    mag = rng.uniform(100.0, 260.0) if kind == 'fall' else rng.uniform(100.0, 200.0)
    push = mag * np.array([np.cos(ang), np.sin(ang), 0.0])
    probe = Probe(m, seed + 7000, cond['payload_kg'], q_ref=q0); probe.t0 = t0 = d.time
    base = sim.index(m).base
    rec = rec_factory(m, probe) if rec_factory else None
    q_hold = [None]

    def ctrl(m, d):
        if kind == 'stumble' and probe.alarm and probe.q is not None:
            q_hold[0] = np.array(probe.q) if q_hold[0] is None else q_hold[0] + np.clip(S.Q_LIE - q_hold[0], -REFLEX_RATE * N.CTRL_DT, REFLEX_RATE * N.CTRL_DT)
            return np.clip(REFLEX_KP * (q_hold[0] - probe.q) - REFLEX_KD * probe.dq, -REFLEX_CAP * TAU_MAX, REFLEX_CAP * TAU_MAX)
        return hold(m, d) if (kind == 'stumble' or d.time - t0 < T_PUSH) else np.zeros(12)

    def step(m, d):
        d.xfrc_applied[base, :3] = push if T_PUSH <= d.time - t0 < T_PUSH + PUSH_S else 0.0
        probe(m, d)
        return rec(m, d) if rec else None
    sim.run(m, d, ctrl, T_END, on_step=step)
    return finish(dict(seed=seed, kind=kind, cond=dict(cond, push_N=float(mag), push_deg=float(np.degrees(ang))), probe=probe,
                       posture=posture_label(d), tilt_end=S.true_tilt_deg(d), t_push=T_PUSH, rec=rec))


def finish(r):
    """Adds the truth label (final posture not standing), the true rest time, detection time and latency to a trial. The rest time
    and latency with the first freeze's W_REST_OLD are kept as t_rest_old, latency_old; latency_first is the latency of the first rise of the
    declaration (t_first) with the current rest time."""
    L = np.array(r['probe'].rows, float).reshape(-1, len(COLS))
    r['log'] = L
    r['t_detect'], r['t_first'], r['n_runs'] = r['probe'].det.fired, r['probe'].det.first, r['probe'].det.n_runs
    r['fallen'] = r.get('posture', 'standing') != 'standing'
    for sfx, f in (('', lambda L: truth_rest(L, W_REST)), ('_old', lambda L: truth_rest(L, W_REST_OLD))):
        r['t_rest' + sfx] = f(L) if r['fallen'] else None
        r['latency' + sfx] = None if (r['t_detect'] is None or r['t_rest' + sfx] is None) else r['t_detect'] - r['t_rest' + sfx]
    r['latency_first'] = None if (r['t_first'] is None or r['t_rest'] is None) else r['t_first'] - r['t_rest']
    return r


def skill_trial(seed, kind, conditions=None):
    m, d, cond, hold, q0, rng = _stand(seed, conditions)
    probe = Probe(m, seed + 7000, cond['payload_kg']); probe.t0 = d.time   # q_ref None: the joint-tracking rules of FR03 compare with the skill's own reference, which is followed
    skill = (ml.build(ml.load_skill('crouch_and_rise')) if kind == 'crouch'
             else ml.Skill('trot_in_place', None, ml.locomotion('trot', (0.0, 0.0, 0.0)), duration=4.0))
    if kind == 'stand':
        sim.run(m, d, hold, 4.0, on_step=probe); status = 'success'
    else:
        status = ml.run_skill(m, d, skill, runner=lambda m, d, ctrl, dur, ctrl_dt=None, on_step=None: sim.run(
            m, d, ctrl, dur, ctrl_dt=ctrl_dt, on_step=lambda m, d: (probe(m, d), on_step(m, d) if on_step else None)[1]))['status']
    return finish(dict(seed=seed, kind=kind, status=status, probe=probe, posture=posture_label(d), tilt_end=S.true_tilt_deg(d)))


KINDS = ('fall', 'stumble', 'stand', 'crouch', 'trot')


def one(seed, kind, conditions=None, rec_factory=None):
    return push_trial(seed, kind, conditions, rec_factory) if kind in ('fall', 'stumble') else skill_trial(seed, kind, conditions)


def summarise(runs):
    """Measured values of a split (README, Measurement): worst case over seeds. *_old_rest: the same with the first freeze's rest speed."""
    fallen = [r for r in runs if r['fallen']]
    hit = [r for r in fallen if r['t_detect'] is not None]
    lat = [r['latency'] for r in hit if r['latency'] is not None]
    lat_first = [r['latency_first'] for r in hit if r['latency_first'] is not None]
    lat_old = [r['latency_old'] for r in hit if r['latency_old'] is not None]
    false = [r for r in runs if not r['fallen'] and r['t_first'] is not None]
    return dict(n_trials=len(runs), n_fallen=len(fallen), detection_rate=len(hit) / max(len(fallen), 1),
                n_false_alarms=len(false), max_latency_s=max(lat) if lat else None, min_latency_s=min(lat) if lat else None,
                median_latency_s=float(np.median(lat)) if lat else None,
                n_premature=int(sum(1 for x in lat if x < 0.0)),
                max_latency_s_old_rest=max(lat_old) if lat_old else None, n_premature_old_rest=int(sum(1 for x in lat_old if x < 0.0)),
                n_premature_first_rise=int(sum(1 for x in lat_first if x < 0.0)), n_runs_max=max([r['n_runs'] for r in fallen] or [0]))


# ---- figure and video -----------------------------------------------------------------------------------------------------

def figure(runs, path):
    falls = [r for r in runs if r['kind'] == 'fall' and r['fallen'] and r['t_detect'] is not None and r['t_rest'] is not None]
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    r = falls[0]; L = r['log']; c = lambda k: L[:, COLS.index(k)]  # noqa: E731
    ax[0].semilogy(c('t'), np.maximum(c('gyro'), 1e-3), color=fs.C['est'], lw=0.8, label='|gyro| (rad/s)')
    ax[0].axhline(W0, color=fs.C['est'], lw=0.7, ls=':'); ax[0].axhline(W_REST, color=fs.C['plan'], lw=0.7, ls=':')
    ax[0].axvline(r['t_push'], color=fs.C['gt'], lw=0.8, ls='--'); ax[0].axvline(r['t_rest'], color=fs.C['plan'], lw=1.0)
    ax[0].axvline(r['t_detect'], color=fs.C['bad'], lw=1.0)
    ax[0].set(xlabel='time (s)', title=f"seed {r['seed']}: gyro (dotted: W0, W_REST)"); ax[0].legend(loc='upper right', fontsize=7)
    ax[1].plot(c('t'), c('load'), color=fs.C['good'], lw=0.9)
    ax[1].fill_between(c('t'), 0, 1.3, where=c('at_rest') > 0, color=fs.C['plan'], alpha=0.18, lw=0)
    ax[1].axvline(r['t_rest'], color=fs.C['plan'], lw=1.0, label='true rest'); ax[1].axvline(r['t_detect'], color=fs.C['bad'], lw=1.0, label='detected')
    ax[1].set(xlabel='time (s)', ylabel='feet load / weight', ylim=(-0.1, 1.3), title='foot load (not used), shaded: quiet for 0.2 s')
    ax[1].legend(loc='upper right', fontsize=7)
    pts = [(i, x['latency'], x['kind']) for i, x in enumerate(r_ for r_ in runs if r_['fallen'] and r_['latency'] is not None)]
    for kind, col in (('fall', fs.C['est']), ('stumble', fs.C['est2'])):
        p = [(i, v) for i, v, k in pts if k == kind]
        ax[2].scatter([i for i, _ in p], [v for _, v in p], color=col, s=14, label=kind)
    ax[2].axhline(T_DWELL, color=fs.C['gt'], lw=0.8, ls=':'); ax[2].axhline(0.4, color=fs.C['bad'], lw=0.8, ls='--'); ax[2].axhline(0.0, color='k', lw=0.5)
    ax[2].set(xlabel='trial (not standing at the end)', ylabel='detection - true rest (s)', ylim=(-0.1, 0.5),
              title='latency (dotted T_DWELL, dashed 0.40 s limit)'); ax[2].legend(loc='upper right', fontsize=7)
    fs.save(fig, path)


def video(seed, conditions, mp4):
    """Re-run the fall of `seed` with a recorder; a bar at the top shows the detector state (grey moving, amber quiet, red fired)."""
    from PIL import Image, ImageDraw

    class Banner(sim.Recorder):
        def __init__(self, m, probe, **kw):
            super().__init__(m, mp4, **kw); self.probe = probe

        def render(self, d):
            img = super().render(d)
            if img is None or not self.probe.rows:
                return img
            det = self.probe.det
            colour, text = ((190, 50, 45), 'FALL COMPLETE') if det.state else \
                ((201, 132, 16), 'quiet, waiting') if det.quiet_since is not None else ((122, 131, 146), 'moving')
            im = Image.fromarray(img); dr = ImageDraw.Draw(im); dr.rectangle([0, 0, im.width, 34], fill=colour)
            dr.text((10, 9), f"t = {d.time - self.probe.t0:4.2f} s   {text}   load {self.probe.rows[-1][3]:4.2f}", fill=(255, 255, 255))
            return np.asarray(im)
    holder = {}

    def factory(m, probe):
        holder['rec'] = Banner(m, probe, width=960, height=540, fps=30, distance=1.6, azimuth=135.0, elevation=-18.0); return holder['rec']
    r = push_trial(seed, 'fall', conditions, rec_factory=factory)
    out = holder['rec'].close(); holder['rec'].__exit__()
    return out, r


# ---- stage entry ------------------------------------------------------------------------------------------------------------

MEASURED = ('trials_per_seed', 'falls_per_seed', 'n_trials', 'n_fallen', 'detection_rate', 'n_false_alarms', 'max_latency_s', 'min_latency_s', 'median_latency_s', 'n_premature', 'max_latency_s_old_rest', 'n_premature_old_rest', 'n_premature_first_rise', 'n_runs_max')   # keys of run(args)["measured"]; tests/test_stage.py checks the acceptance entry against them


def run(args):
    entry = args.entry
    seeds = entry[f'{args.split}_seeds']
    runs = []
    for s in seeds:
        for k in KINDS:
            r = one(s, k, entry.get('conditions'))
            runs.append(r)
            print(f"  seed {s} {k:8s} final {r['posture']:8s} fallen {r['fallen']!s:5} detected {r['t_detect']} latency {r['latency']}", flush=True)
    measured = summarise(runs)
    measured['trials_per_seed'] = measured['n_trials'] / len(seeds)       # scenario size, independent of the split
    measured['falls_per_seed'] = measured['n_fallen'] / len(seeds)
    tag = f'FR04_detect_completed_fall' + ('' if args.split == 'heldout' else '_tuning')
    outputs = []
    pathlib.Path(args.figures).mkdir(exist_ok=True, parents=True)
    figure(runs, pathlib.Path(args.figures) / tag)
    outputs += [f'figures/{tag}.png', f'figures/{tag}.svg']
    if args.video:
        out, _ = video(seeds[0], entry.get('conditions'), pathlib.Path(args.media) / f'{tag}.mp4')
        outputs.append(f'media/{tag}.mp4')
    per_seed = [dict(seed=r['seed'], kind=r['kind'], posture=r['posture'], tilt_end_deg=r['tilt_end'], fallen=r['fallen'],
                     t_rest=r['t_rest'], t_detect=r['t_detect'], latency=r['latency'], t_rest_old=r['t_rest_old'], latency_old=r['latency_old'],
                     cond={k: v for k, v in (r.get('cond') or {}).items() if k != 'rng_state'},
                     status=r.get('status')) for r in runs]
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, detector=dict(
        W0=W0, GF=GF, A0=A0, K_DF=K_DF, A_F=A_F, T_DWELL=T_DWELL, T_CAL=T_CAL, H_STAND=H_STAND, V_REST=V_REST, W_REST=W_REST,
        W_REST_OLD=W_REST_OLD, reflex=dict(kp=REFLEX_KP, kd=REFLEX_KD, rate=REFLEX_RATE, cap=REFLEX_CAP)))


def main(argv=None):
    """Standalone driver (the stage runner is used once acceptance.json has the entry): reads FR04_acceptance.json."""
    import argparse
    import datetime
    import time
    ap = argparse.ArgumentParser()
    ap.add_argument('--split', choices=('tuning', 'heldout'), default='tuning')
    ap.add_argument('--video', action='store_true')
    a = ap.parse_args(argv)
    entry = json.loads((HERE / 'FR04_acceptance.json').read_text())['FR04']
    ml.protocol._seeds(entry)
    h = ml.protocol.stage_hash(HERE, 'FR04', entry)
    t0 = time.time()
    out = run(argparse.Namespace(id='FR04', split=a.split, video=a.video, entry=entry, stage=HERE, figures=HERE / 'figures',
                                 media=HERE / 'media'))
    checks, ok = ml.judge(entry['checks'], out['measured'])
    st = ('verified' if ok else 'failed') if a.split == 'heldout' else ('tuning-pass' if ok else 'tuning-fail')
    res = dict(id='FR04', stage=HERE.name, title=entry.get('title'), split=a.split, status=st, checks=checks,
               measured=out['measured'], seeds=entry[f'{a.split}_seeds'], acceptance_hash=h, outputs=out['outputs'],
               per_seed=out['per_seed'], details=dict(detector=out['detector']),
               command=f'python {HERE.name}/task_FR04.py --split {a.split}', mujoco=mujoco.__version__,
               wall_s=round(time.time() - t0, 1), date=datetime.date.today().isoformat())
    (HERE / 'results').mkdir(exist_ok=True)
    (HERE / 'results' / ('FR04.json' if a.split == 'heldout' else 'FR04-tuning.json')).write_text(json.dumps(res, indent=1, default=float) + '\n')
    print('FR04', st, json.dumps(checks, default=float))


if __name__ == '__main__':
    main()
