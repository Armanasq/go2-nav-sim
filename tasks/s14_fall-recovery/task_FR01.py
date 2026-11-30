"""FR01 detect excessive body tilt: from the IMU alone (module 15 Proprioception: module 06 gyro and accelerometer with noise,
bias and quantisation) estimate the tilt of the body and raise an alarm when it exceeds 30 deg.

run(args) -> {'measured', 'per_seed', 'outputs', 'detector'}; called by run.py (motionlab.stage_main).
Per seed five trials on scenes.scene(seed), 250 Hz samples:
  slow  standing under joint PD, a torque about a horizontal world axis ramped over 3 s tips the robot over
  fast  the same, a 0.2 s pulse (the FR02 tip)
  trot  module 09 trot, 3 s, command drawn from the seed (the tilt must stay below 12 deg: scenario check)
  stand 3 s of the module 07 stance controller
  crouch  the EX01 skill crouch_and_rise
The estimator is a gated complementary filter on the body-frame up axis u (README, shared theory): the gyro rotates u,
the accelerometer pulls it with time constant TAU_C when | |f| - g0 | < EPS. The alarm is tilt_hat = arccos(u_z) > ALARM_DEG."""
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
import locomotion as LOC  # noqa: E402                      module 09

G = 9.81
ALARM_DEG, BAND_DEG = 30.0, 3.0         # alarm threshold; samples within BAND_DEG of it are not scored (sensor error band)
TAU_0, N_START = 0.05, 100              # start-up: the first N_START gated samples (0.4 s) use the time constant TAU_0, to erase the error of the first sample
W_GATE = 0.5                            # rad/s: the accelerometer is also ignored while |gyro| exceeds this (centripetal term omega^2 r)
TAU_C, EPS = 1.0, 0.1 * G               # filter correction time constant (s) and gate on | |f| - g0 | (m/s^2); README: 1 s and 0.1 g
# tips: torque about a horizontal world axis (N m, FR02 numbers), applied from T_EVENT
TIP_NM, TIP_S, SLOW_S = {'roll': 45.0, 'pitch': 75.0}, 0.20, 3.0
TIP_AXES = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0)]
SLOW_GAIN = 1.0                         # peak of the ramp, in multiples of TIP_NM (tuned, notes/FR01.md)
CUT_DEG = 60.0                          # the torque is removed once the true tilt passes this (the rest is a free fall to the floor)
T_EVENT, T_TRIAL, T_RAMP = 1.0, 3.0, 0.5   # tip start; length of the trot, stand and crouch trials; trot command ramp (s)
KINDS = ('slow', 'fast', 'trot', 'stand', 'crouch')


class TiltFilter:
    """Gated complementary filter on u (up axis in body axes). update(gyro, acc) once per sample; tilt in degrees."""

    def __init__(self, dt, tau=TAU_C, eps=EPS):
        self.dt, self.tau, self.eps = dt, tau, eps
        self.u = None
        self.gated, self.n_gated = False, 0

    def update(self, gyro, acc):
        f = np.linalg.norm(acc)
        self.gated = abs(f - G) < self.eps and np.linalg.norm(gyro) < W_GATE
        if self.u is None:                                            # start-up: wait for a sample that is gravity alone, take its direction
            if self.gated:
                self.u = np.asarray(acc, float) / f
            return self.tilt
        a = -np.asarray(gyro, float) * self.dt                        # rotation of u by -omega dt (Rodrigues)
        th = np.linalg.norm(a)
        if th > 0:
            k = a / th
            self.u = self.u * np.cos(th) + np.cross(k, self.u) * np.sin(th) + k * (k @ self.u) * (1 - np.cos(th))
        if self.gated:
            self.n_gated += 1
            tau = TAU_0 if self.n_gated <= N_START else self.tau
            self.u = self.u + self.dt / tau * (acc / f - self.u)
        self.u /= np.linalg.norm(self.u)
        return self.tilt

    @property
    def tilt(self):
        return 0.0 if self.u is None else float(np.degrees(np.arccos(np.clip(self.u[2], -1, 1))))


class Probe:
    """Proprioception on every physics step; at each control tick the filter runs and one row is logged."""
    COLS = ['t', 'est', 'true', 'acc', 'gated', 'alarm', 'gyro']

    def __init__(self, m, seed):
        self.p = N.Proprioception(m, seed)
        self.filt = TiltFilter(N.CTRL_DT)
        self.k, self.dec, self.rows, self.t0 = 0, round(N.CTRL_DT / m.opt.timestep), [], 0.0

    def __call__(self, m, d):
        self.p.physics_step(m, d)
        self.k += 1
        if self.k % self.dec:
            return
        gy, ac, *_ = self.p.read()
        est = self.filt.update(gy, ac)
        self.rows.append([d.time - self.t0, est, S.true_tilt_deg(d), np.linalg.norm(ac), float(self.filt.gated), float(est > ALARM_DEG),
                          np.linalg.norm(gy)])


def _stand(seed, conditions=None):
    """module 15 scene, friction and payload from seed, the Go2 standing on module 07 stance computed torque (as FR04)."""
    m, d, cond = S.scene(seed, conditions)
    rng = cond.pop('rng_state')                                   # the stream continues as in motionlab.perturbed_start: the joint offsets
    q0 = sim.Q_STAND + rng.normal(0, (conditions or {}).get('joint_offset_sd_rad', 0.03), 12)   # are the ones EX01's crouch is verified on
    sim.place_on_ground(m, d, q0)
    hold = ml.joint_ct()(m, lambda d: (q0, np.zeros(12), np.zeros(12), np.ones(4, bool)))
    probe = Probe(m, seed + 7000)                                 # the filter starts in the 1 s of quiet standing, as on a real robot
    sim.run(m, d, hold, 1.0, on_step=probe)
    probe.rows, probe.t0 = [], d.time
    return m, d, cond, hold, rng, probe


def tip_trial(seed, kind, conditions=None, rec_factory=None):
    """kind slow or fast: PD stand 0.5 s, then the torque about the axis TIP_AXES[(seed + (kind == 'fast') * 2) % 4]."""
    m, d, cond = S.scene(seed, conditions)
    cond.pop('rng_state')
    sim.place_on_ground(m, d)
    pd = sim.joint_pd(m, sim.Q_STAND)
    probe = Probe(m, seed + 7000)
    sim.run(m, d, pd, 0.5, on_step=probe)                         # the filter starts on the settling stand
    probe.rows, probe.t0 = [], d.time
    t0 = d.time
    base = sim.index(m).base
    axis = np.array(TIP_AXES[(seed + (kind == 'fast') * 2) % 4], float)
    peak = TIP_NM['roll' if axis[0] else 'pitch']
    rec = rec_factory(m, probe) if rec_factory else None
    on = [True]

    def step(m, d):
        t = d.time - t0
        on[0] = on[0] and S.true_tilt_deg(d) < CUT_DEG
        if kind == 'fast':
            tau = peak if T_EVENT <= t < T_EVENT + TIP_S else 0.0
        else:
            tau = SLOW_GAIN * peak * min(max(t - T_EVENT, 0.0) / SLOW_S, 1.0)
        d.xfrc_applied[base, 3:6] = tau * axis if on[0] else 0.0
        probe(m, d)
        return rec(m, d) if rec else None
    sim.run(m, d, pd, T_EVENT + (TIP_S if kind == 'fast' else SLOW_S) + 2.0, on_step=step)
    return dict(seed=seed, kind=kind, probe=probe, cond=dict(cond, axis=axis.tolist(), peak_Nm=peak), rec=rec)


def skill_trial(seed, kind, conditions=None, rec_factory=None):
    m, d, cond, hold, rng, probe = _stand(seed, conditions)
    rec = rec_factory(m, probe) if rec_factory else None
    cmd = None
    if kind == 'trot':
        cmd = (float(rng.uniform(0.2, 0.4)), float(rng.uniform(-0.1, 0.1)), float(rng.uniform(-0.3, 0.3)))
        # module 09 as in FR02: the stand gait for 0.5 s (the stance controller takes over from the joint controller), then the
        # trot with its cycle starting at that instant and the command ramped over T_RAMP. A step in the command pitched the body
        # up to 13.2 deg in the first 0.2 s on tuning seed 0 (README, Failure analysis); a ramp keeps it under 7 deg.
        g = LOC.gaits(); c = LOC.Locomotion(m, g['stand'])
        sim.run(m, d, c, 0.5, N.CTRL_DT, on_step=probe)
        gt = g['trot']; c.gait = LOC.Gait('trot', gt.period, gt.duty, gt.offsets - d.time / gt.period)
        probe.rows, probe.t0 = [], d.time
        t0, v = d.time, np.array(cmd)

        def on_trot(m, d):
            c.cmd[:] = v * min((d.time - t0) / T_RAMP, 1.0)
            probe(m, d)
            return rec(m, d) if rec else None
        sim.run(m, d, c, T_TRIAL, N.CTRL_DT, on_step=on_trot)
        return dict(seed=seed, kind=kind, probe=probe, status='success', cond=dict(cond, cmd=cmd), rec=rec)
    if kind == 'crouch':
        skill = ml.build(ml.load_skill('crouch_and_rise'))

    def on(m, d):
        probe(m, d)
        return rec(m, d) if rec else None
    if kind == 'stand':
        sim.run(m, d, hold, T_TRIAL, on_step=on); status = 'success'
    else:
        status = ml.run_skill(m, d, skill, runner=lambda m, d, ctrl, dur, ctrl_dt=None, on_step=None: sim.run(
            m, d, ctrl, dur, ctrl_dt=ctrl_dt, on_step=lambda m, d: (on(m, d), on_step(m, d) if on_step else None)[1]))['status']
    return dict(seed=seed, kind=kind, probe=probe, status=status, cond=dict(cond, cmd=cmd), rec=rec)


def one(seed, kind, conditions=None, rec_factory=None):
    r = (tip_trial if kind in ('slow', 'fast') else skill_trial)(seed, kind, conditions, rec_factory)
    r['log'] = np.array(r['probe'].rows)
    if r['log'].ndim != 2 or len(r['log']) < 100:
        raise RuntimeError(f"FR01 {kind} seed {seed}: scenario did not run (status {r.get('status')}), no samples")
    return r


# ---- scoring --------------------------------------------------------------------------------------------------------------

def score(r):
    """Per-trial numbers: sample counts (scored, right), RMS error, first alarm, first true crossing and latency."""
    L, c = r['log'], Probe.COLS.index
    t, est, tru = L[:, c('t')], L[:, c('est')], L[:, c('true')]
    scored = np.abs(tru - ALARM_DEG) >= BAND_DEG
    right = ((est > ALARM_DEG) == (tru > ALARM_DEG)) & scored
    up = np.nonzero(tru > ALARM_DEG)[0]
    al = np.nonzero(est > ALARM_DEG)[0]
    t_cross = float(t[up[0]]) if len(up) else None
    t_alarm = float(t[al[0]]) if len(al) else None
    return dict(n_scored=int(scored.sum()), n_right=int(right.sum()), rms_deg=float(np.sqrt(np.mean((est - tru) ** 2))),
                max_true_deg=float(tru.max()), max_est_deg=float(est.max()), t_cross=t_cross, t_alarm=t_alarm,
                latency=None if (t_cross is None or t_alarm is None) else t_alarm - t_cross,
                gated_frac=float(L[:, c('gated')].mean()))


def summarise(runs):
    tips = [r for r in runs if r['kind'] in ('slow', 'fast')]
    quiet = [r for r in runs if r['kind'] not in ('slow', 'fast')]
    seeds = sorted({r['seed'] for r in runs})
    acc = [sum(r['sc']['n_right'] for r in runs if r['seed'] == s) / sum(r['sc']['n_scored'] for r in runs if r['seed'] == s) for s in seeds]
    lat = [r['sc']['latency'] for r in tips if r['sc']['latency'] is not None]
    return dict(sample_accuracy=min(acc), sample_accuracy_mean=float(np.mean(acc)),
                rms_estimate_error_deg=max(r['sc']['rms_deg'] for r in runs),
                crossing_latency_max_s=max(lat) if lat else None, crossing_latency_min_s=min(lat) if lat else None,
                n_tips=len(tips), n_missed=int(sum(1 for r in tips if r['sc']['t_cross'] is not None and r['sc']['t_alarm'] is None)),
                n_tips_not_crossing=int(sum(1 for r in tips if r['sc']['t_cross'] is None)),
                n_false_alarms=int(sum(1 for r in quiet if r['sc']['t_alarm'] is not None)),
                trot_max_tilt_deg=max(r['sc']['max_true_deg'] for r in runs if r['kind'] == 'trot'),
                quiet_max_est_deg=max(r['sc']['max_est_deg'] for r in quiet),
                trials_per_seed=len(runs) / len(seeds))


# ---- figure and video -------------------------------------------------------------------------------------------------------

def figure(runs, path):
    """Row 1: estimated and true tilt for the fast tip, the slow tip and the trot of the first seed (30 deg line, alarm and
    crossing instants); row 2: |f|/g0 with the gate band; right column: latency of every tip against the limit."""
    s0 = runs[0]['seed']
    fig, ax = plt.subplots(2, 4, figsize=(13, 5.0), gridspec_kw=dict(width_ratios=[1, 1, 1, 0.8]))
    for j, kind in enumerate(('fast', 'slow', 'trot')):
        r = next(x for x in runs if x['seed'] == s0 and x['kind'] == kind)
        L, c = r['log'], Probe.COLS.index
        t = L[:, c('t')]
        ax[0, j].plot(t, L[:, c('true')], color=fs.C['gt'], lw=1.6, label='true tilt')
        ax[0, j].plot(t, L[:, c('est')], color=fs.C['est'], lw=0.9, label='estimate')
        ax[0, j].axhline(ALARM_DEG, color=fs.C['bad'], lw=0.8, ls=':')
        if r['sc']['t_cross'] is not None:
            ax[0, j].axvline(r['sc']['t_cross'], color=fs.C['gt'], lw=0.8, ls='--')
        if r['sc']['t_alarm'] is not None:
            ax[0, j].axvline(r['sc']['t_alarm'], color=fs.C['bad'], lw=1.0)
        lat = r['sc']['latency']
        ax[0, j].set(title=f"{kind}, seed {s0}" + (f": latency {lat * 1e3:.0f} ms" if lat is not None else ': no crossing'),
                     ylabel='tilt (deg)' if j == 0 else '')
        if j == 0:
            ax[0, j].legend(loc='center right', fontsize=7)
        ax[1, j].plot(t, L[:, c('acc')] / G, color=fs.C['est2'], lw=0.7)
        ax[1, j].axhspan(1 - EPS / G, 1 + EPS / G, color=fs.C['good'], alpha=0.15, lw=0)
        ax[1, j].set(xlabel='time (s)', ylabel='$|f|/g_0$ (band: gate)' if j == 0 else '', ylim=(0, 2.5))
    tips = [r for r in runs if r['kind'] in ('slow', 'fast') and r['sc']['latency'] is not None]
    for k, col in (('slow', fs.C['est']), ('fast', fs.C['plan'])):
        v = [r['sc']['latency'] * 1e3 for r in tips if r['kind'] == k]
        ax[0, 3].scatter(range(len(v)), v, s=16, color=col, label=k)
    ax[0, 3].axhline(80, color=fs.C['bad'], lw=0.8, ls='--')
    ax[0, 3].set(title='crossing latency, every tip', xlabel='seed index', ylabel='alarm - crossing (ms)'); ax[0, 3].legend(fontsize=7)
    q = [r for r in runs if r['kind'] in ('trot', 'stand', 'crouch')]
    for k, col in (('trot', fs.C['plan']), ('stand', fs.C['gt']), ('crouch', fs.C['est2'])):
        v = [r['sc']['max_est_deg'] for r in q if r['kind'] == k]
        ax[1, 3].scatter(range(len(v)), v, s=16, color=col, label=k)
    ax[1, 3].axhline(ALARM_DEG, color=fs.C['bad'], lw=0.8, ls='--')
    ax[1, 3].set(title='largest estimate, quiet trials', xlabel='seed index', ylabel='deg', ylim=(0, 35)); ax[1, 3].legend(fontsize=7)
    fig.tight_layout()
    return fs.save(fig, path)


def video(seed, conditions, mp4):
    """Fast tip of `seed` with a recorder; a bar at the top shows the estimated tilt, the true tilt and the alarm."""
    from PIL import Image, ImageDraw

    class Banner(sim.Recorder):
        def __init__(self, m, probe, **kw):
            super().__init__(m, mp4, **kw); self.probe = probe

        def render(self, d):
            img = super().render(d)
            if img is None or not self.probe.rows:
                return img
            row = self.probe.rows[-1]
            on = row[Probe.COLS.index('alarm')] > 0
            im = Image.fromarray(img); dr = ImageDraw.Draw(im)
            dr.rectangle([0, 0, im.width, 34], fill=(190, 50, 45) if on else (60, 110, 150))
            dr.text((10, 9), f"t = {row[0]:4.2f} s   estimated tilt {row[1]:5.1f} deg   true {row[2]:5.1f} deg   "
                             + ('TILT ALARM (> 30 deg)' if on else 'tilt normal'), fill=(255, 255, 255))
            return np.asarray(im)
    holder = {}

    def factory(m, probe):
        holder['rec'] = Banner(m, probe, width=960, height=540, fps=30, distance=1.6, azimuth=135.0, elevation=-18.0)
        return holder['rec']
    r = tip_trial(seed, 'fast', conditions, rec_factory=factory)
    out = holder['rec'].close(); holder['rec'].__exit__()
    return out, r


# ---- stage entry ------------------------------------------------------------------------------------------------------------

MEASURED = {
    "sample_accuracy": "fraction of 4 ms samples classified right (tilt above 30 deg or not), samples within 3 deg of 30 deg excluded; minimum over seeds",
    "rms_estimate_error_deg": "RMS of estimated minus true tilt over a trial, degrees; maximum over trials and seeds",
    "crossing_latency_max_s": "alarm time minus the time the true tilt crosses 30 deg upward, s; maximum over tips and seeds",
    "n_missed": "tips whose true tilt exceeded 30 deg and raised no alarm",
    "n_false_alarms": "alarms in trot, stand and crouch trials",
    "trot_max_tilt_deg": "largest true tilt in the trot trials, degrees (scenario check)"
}


def run(args):
    entry = args.entry
    seeds = entry[f'{args.split}_seeds']
    runs = []
    for s in seeds:
        for k in KINDS:
            r = one(s, k, entry.get('conditions'))
            r['sc'] = score(r)
            runs.append(r)
            sc = r['sc']
            print(f"  seed {s} {k:6s} rms {sc['rms_deg']:5.2f} max true {sc['max_true_deg']:6.1f} max est {sc['max_est_deg']:6.1f} "
                  f"latency {sc['latency']} gated {sc['gated_frac']:.2f}", flush=True)
    measured = summarise(runs)
    tag = 'FR01_tilt_detection' + ('' if args.split == 'heldout' else '_tuning')
    outputs = []
    pathlib.Path(args.figures).mkdir(exist_ok=True, parents=True)
    figure(runs, pathlib.Path(args.figures) / tag)
    outputs += [f'figures/{tag}.png', f'figures/{tag}.svg']
    if args.video:
        out, _ = video(seeds[0], entry.get('conditions'), pathlib.Path(args.media) / f'{tag}.mp4')
        outputs.append(f'media/{tag}.mp4')
    per_seed = [dict(seed=r['seed'], kind=r['kind'], **r['sc'],
                     cond={k: v for k, v in r['cond'].items() if k != 'rng_state'}) for r in runs]
    return dict(measured=measured, per_seed=per_seed, outputs=outputs,
                detector=dict(ALARM_DEG=ALARM_DEG, BAND_DEG=BAND_DEG, TAU_C=TAU_C, EPS=EPS, SLOW_GAIN=SLOW_GAIN, CUT_DEG=CUT_DEG))
