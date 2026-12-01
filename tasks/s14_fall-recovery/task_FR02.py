"""FR02 detect loss of normal foot contact.

A causal detector (module 06: noisy foot normal force, moving average, hysteresis, plus a slow steady-force path for the
small loads of a robot lying on its side) reports a contact state per foot. A monitor
compares it with the contact the controller expects (the gait schedule of module 09; four feet when standing) and raises an
alarm when a foot that must be on the floor is not. Three scenarios per seed, scored against MuJoCo's geometric contact:
  trot   module 09 trot, 3 s: swing feet leave the floor by design, so the alarm must stay silent
  tip    standing under joint PD, a torque pulse about a horizontal axis tips the robot over: the far feet lift
  drop   standing, the base is lifted 0.05 to 0.15 m and released: all four feet are in the air for about 0.1 to 0.17 s
run(args) -> {'measured', 'per_seed', 'outputs', ...}; called by FR02_run.py (the stage run.py is not extended by this task)."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / 'skills'))
import motionlab as ml  # noqa: E402,F401  (puts modules/ on sys.path)
import sim  # noqa: E402
import scenes  # noqa: E402
import mujoco  # noqa: E402
import locomotion as LOC  # noqa: E402                      module 09
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

SIGMA_F = 3.0                      # N, force noise sd (module 06 contact model)
W, F_ON, F_OFF = 15, 3.5, 1.0      # samples of the causal moving average (30 ms), hysteresis on and off thresholds, N (module 06)
W_SLOW, GATE_N = 100, 20.0        # slow path: 100 samples (0.2 s, standard error 0.30 N); a sample above 20 N (6.7 sd of the raw noise) is a real load
K_ON, K_OFF = 4.5, 1.3             # hysteresis in standard errors, the module 06 design (3.5 / 0.77 = 4.5, 1.0 / 0.77 = 1.3)
N_CONFIRM = 10                     # consecutive samples (20 ms) a required foot must read 'no contact' before the alarm
TOL_TD, TOL_LO = 0.06, 0.03        # s: a scheduled stance foot is 'required' from 60 ms after touchdown to 30 ms before lift-off
LOSS_MIN_S = 0.02                  # truth loss event: a required foot truly off the floor for at least 20 ms
CTRL_DT, T_SETTLE, T_TROT = 0.004, 0.5, 3.0
TIP_NM, TIP_S = {'roll': 45.0, 'pitch': 75.0}, 0.20   # N m, s: torque pulse about a horizontal world axis (pitch: longer lever, 0.39 m)
TIP_AXES = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0)]   # roll +/-, pitch +/-, chosen by seed % 4
T_EVENT, T_AFTER = 1.0, 2.0        # s: the tip or drop starts 1 s after the PD stand begins, then 2 s are recorded


# ---- sensing ------------------------------------------------------------------------------------------------------------------

def truth_contact(m, d, feet):
    """(4,) bool: the foot sphere overlaps the floor (contact distance < 0 with geom 0)."""
    out = np.zeros(4, bool)
    for i in range(d.ncon):
        c = d.contact[i]
        if c.dist < 0 and (c.geom1 == 0 or c.geom2 == 0):
            g = c.geom2 if c.geom1 == 0 else c.geom1
            hit = np.nonzero(feet == g)[0]
            if len(hit):
                out[hit[0]] = True
    return out


class Detector:
    """Causal contact detector with two time scales per foot. Fast path (module 06): mean of the last W force samples, then
    hysteresis (on above F_ON, off below F_OFF). Slow path: mean of the last W_SLOW samples with levels at the same multiples of
    its standard error (on K_ON, off K_OFF standard errors), valid only while no sample in that window exceeded GATE_N, i.e. no
    real load passed through the foot, so a small mean is a steady small force. The state is contact if either path says so."""

    def __init__(self, w=W, on=F_ON, off=F_OFF):
        self.buf, self.on, self.off, self.n = np.zeros((w, 4)), on, off, 0
        self.state = np.zeros(4, bool)
        se = SIGMA_F / np.sqrt(W_SLOW)
        self.slow_buf, self.slow_on, self.slow_off, self.slow = np.zeros((W_SLOW, 4)), K_ON * se, K_OFF * se, np.zeros(4, bool)

    def __call__(self, F):
        self.buf[self.n % len(self.buf)] = F; self.slow_buf[self.n % W_SLOW] = F; self.n += 1
        Fm = self.buf[:min(self.n, len(self.buf))].mean(axis=0)
        self.state = np.where(self.state, Fm > self.off, Fm > self.on)
        if self.n >= W_SLOW:
            steady = (self.slow_buf < GATE_N).all(axis=0); Fs = self.slow_buf.mean(axis=0)
            self.slow = np.where(self.slow, Fs > self.slow_off, Fs > self.slow_on) & steady
        return self.state | self.slow


def required(gait, t):
    """(4,) bool: feet the schedule needs on the floor at t: in stance now, TOL_TD ago and TOL_LO from now (known in advance)."""
    return gait.state(t)[0] & gait.state(t - TOL_TD)[0] & gait.state(t + TOL_LO)[0]


# ---- scenarios ----------------------------------------------------------------------------------------------------------------

def simulate(kind, seed, conditions=None, rec=None):
    """Run one scenario. Returns dict of per-physics-step arrays: t, F (true normal force), Fm (measured), truth, det, req, base
    (position), tilt (deg), and the scenario's event time (tip or drop start). rec(m, d) is called every step if given."""
    m, d, cond = scenes.scene(seed, conditions)
    rng = cond.pop('rng_state'); sub = np.random.default_rng([seed, {'trot': 0, 'tip': 1, 'drop': 2}[kind]])
    sim.place_on_ground(m, d)
    idx = sim.index(m)
    feet = idx.feet
    det = Detector()
    rows = dict(t=[], F=[], Fm=[], truth=[], det=[], req=[], base=[], tilt=[])
    gaits = LOC.gaits()
    info = dict(kind=kind, seed=int(seed), friction_scale=cond['friction_scale'], payload_kg=cond['payload_kg'])
    if kind == 'trot':
        c = LOC.Locomotion(m, gaits['stand'])
        sim.run(m, d, c, T_SETTLE, CTRL_DT)
        t0 = d.time
        g = gaits['trot']
        c.gait = LOC.Gait('trot', g.period, g.duty, g.offsets - t0 / g.period)       # cycle starts at t0 (module 09 validate.shifted)
        c.cmd[:] = (0.3, 0.0, 0.0)
        gait, ctrl, dur, tev = c.gait, c, T_TROT, None
        stand = False
    else:
        pd = sim.joint_pd(m, sim.Q_STAND)
        sim.run(m, d, pd, 0.5)                                      # settle on the floor, feet loaded
        t0 = d.time
        gait, ctrl, dur, tev = gaits['stand'], pd, T_EVENT + T_AFTER, t0 + T_EVENT
        if kind == 'tip':
            info['axis'] = TIP_AXES[seed % 4]
        else:
            info['lift_m'] = float(sub.uniform(0.05, 0.15))
    ctrl_n = max(1, round(CTRL_DT / m.opt.timestep)); lo, hi = m.actuator_ctrlrange.T
    dropped = False
    for k in range(round(dur / m.opt.timestep)):
        t = d.time
        if k % ctrl_n == 0:
            tau = ctrl(m, d)
            d.ctrl[idx.act] = np.clip(tau, lo[idx.act], hi[idx.act])
        if kind == 'tip':
            on = tev <= t < tev + TIP_S
            d.xfrc_applied[idx.base, 3:6] = TIP_NM['roll' if info['axis'][0] else 'pitch'] * np.array(info['axis']) if on else 0.0
        elif kind == 'drop' and not dropped and t >= tev:
            d.qpos[2] += info['lift_m']; mujoco.mj_forward(m, d); dropped = True
        mujoco.mj_step(m, d)
        F = sim.foot_forces(m, d)[:, 2]
        Fm = F + sub.normal(0.0, SIGMA_F, 4)
        rows['t'].append(d.time - t0); rows['F'].append(F); rows['Fm'].append(Fm)
        rows['truth'].append(truth_contact(m, d, feet)); rows['det'].append(det(Fm))
        rows['req'].append(required(gait, d.time) if kind == 'trot' else np.ones(4, bool))
        rows['base'].append(d.qpos[:3].copy()); rows['tilt'].append(scenes.true_tilt_deg(d))
        if rec:
            rec(m, d)
    out = {k: np.array(v) for k, v in rows.items()}
    out['event_t'] = None if tev is None else tev - t0
    out.update(info)
    return out


# ---- scoring ------------------------------------------------------------------------------------------------------------------

def runs(flags, min_len=1):
    """[(start, stop)) index pairs of True runs at least min_len long."""
    f = np.concatenate([[0], flags.astype(int), [0]]); dd = np.diff(f)
    s, e = np.nonzero(dd == 1)[0], np.nonzero(dd == -1)[0]
    return [(a, b) for a, b in zip(s, e) if b - a >= min_len]


def alarm_signal(det, req):
    """(n,) bool: some required foot has read 'no contact' for N_CONFIRM consecutive samples."""
    bad = req & ~det
    run = np.zeros_like(bad, dtype=int)
    for k in range(len(bad)):
        run[k] = np.where(bad[k], (run[k - 1] if k else 0) + 1, 0)
    return (run >= N_CONFIRM).any(axis=1)


def score(r, dt):
    """Per-run scores. accuracy: fraction of (foot, sample) states equal to the geometric truth. Loss events: truth = a required
    foot off the floor for >= LOSS_MIN_S; alarm = rising edge of alarm_signal. A truth event is detected by the first alarm edge
    from 100 ms before to 300 ms after its start (latency = edge - start); an alarm edge with no truth event in the 300 ms
    before it and none starting up to 100 ms after it is false."""
    truth_loss = (r['req'] & ~r['truth']).any(axis=1)
    ev = [a * dt for a, _ in runs(truth_loss, round(LOSS_MIN_S / dt))]
    al = alarm_signal(r['det'], r['req'])
    edges = [a * dt for a, _ in runs(al)]
    lat = []
    for e0 in ev:
        hit = [e for e in edges if e0 - 0.1 <= e <= e0 + 0.3]
        lat.append(min(hit) - e0 if hit else None)
    false = [e for e in edges if not any(e0 - 0.1 <= e <= e0 + 0.3 for e0 in ev)]
    acc = float((r['det'] == r['truth']).mean())
    return dict(accuracy=acc, n_events=len(ev), latencies_s=lat, n_missed=int(sum(x is None for x in lat)),
                n_false=len(false), alarm_edges_s=edges, event_starts_s=ev)


# ---- baselines, figure, video, run --------------------------------------------------------------------------------------------

def plain_threshold(Fm, th=6.0):
    """Module 06's plain rule on the same samples: contact when the raw force exceeds th (no filter, no hysteresis)."""
    return Fm > th


def finish(r):
    """score() plus the two baselines on the same samples: plain threshold accuracy, and the alarm with no schedule (all four
    feet always required), which is what a standing-only monitor would do during a trot."""
    sc = score(r, 0.002)
    sc['plain_accuracy'] = float((plain_threshold(r['Fm']) == r['truth']).mean())
    sc['schedule_free_alarms'] = len(runs(alarm_signal(r['det'], np.ones_like(r['req']))))
    sc['peak_tilt_deg'] = float(r['tilt'].max()); sc['min_base_z_m'] = float(r['base'][:, 2].min())
    return sc


def figure(res, path):
    """Rows: trot, tip, drop of the first seed: force (measured), true and detected contact per foot, alarm and truth event."""
    fig, ax = plt.subplots(3, 3, figsize=(12.5, 6.4), sharex='col', gridspec_kw=dict(height_ratios=[1.3, 1, 0.5]))
    for j, kind in enumerate(('trot', 'tip', 'drop')):
        r, sc = res[kind]; t = r['t']
        for i, leg in enumerate(sim.LEGS):
            col = fs.LEGS[leg]
            ax[0, j].plot(t, r['Fm'][:, i], color=col, lw=0.4, alpha=0.5)
            ax[1, j].fill_between(t, 3 * i, 3 * i + r['truth'][:, i] * 1.0, step='mid', color=fs.C['gt'], alpha=0.5, lw=0)
            ax[1, j].plot(t, 3 * i + 1.3 + 0.0 * t + r['det'][:, i] * 1.0 - 1.0 + 0.0, lw=0) if False else None
            ax[1, j].fill_between(t, 3 * i + 1.1, 3 * i + 1.1 + r['det'][:, i], step='mid', color=col, lw=0)
        ax[0, j].plot(t, r['F'].sum(1) / 4, color=fs.C['ink'], lw=1.0, label='mean true force')
        ax[0, j].set(title={'trot': 'trot, 3 s', 'tip': f"shove about {r.get('axis')}", 'drop': f"drop from {r.get('lift_m', 0):.2f} m"}[kind],
                     ylabel='normal force (N)' if j == 0 else '')
        ax[1, j].set_yticks([0.5 + 3 * i for i in range(4)] if j == 0 else [], list(sim.LEGS) if j == 0 else [])
        ax[1, j].set(ylabel='truth (grey) / detected' if j == 0 else '')
        al = alarm_signal(r['det'], r['req'])
        ax[2, j].fill_between(t, 0, al, step='mid', color=fs.C['bad'], lw=0)
        for e0 in sc['event_starts_s']:
            ax[2, j].axvline(e0, color=fs.C['ink'], lw=0.8, ls='--')
        ax[2, j].set(xlabel='time (s)', yticks=[], ylabel='alarm' if j == 0 else '',
                     title=f"accuracy {sc['accuracy']:.3f}, latency " + (', '.join(f'{x * 1e3:.0f} ms' for x in sc['latencies_s'] if x is not None) or 'no event'),
                     )
        ax[0, j].set_ylim(-15, 190)
    ax[0, 0].plot([], [], color=fs.C['gt'], lw=0.6, label='force + noise (sd 3 N)'); ax[0, 0].legend(loc='upper right')
    fs.save(fig, path); plt.close(fig)


class AlarmRecorder(sim.Recorder):
    """Recorder that paints, in the top-left corner, one square per foot (grey: detected in the air, foot colour: detected in
    contact) and a red bar while the alarm is up. Set .state = (det (4,), alarm bool) every step."""
    state = (np.ones(4, bool), False)

    def render(self, d):
        img = super().render(d)
        if img is None:
            return None
        from PIL import Image, ImageDraw
        im = Image.fromarray(img); dr = ImageDraw.Draw(im)
        det, alarm = self.state
        for i, leg in enumerate(sim.LEGS):
            col = tuple(int(fs.LEGS[leg][k:k + 2], 16) for k in (1, 3, 5)) if det[i] else (200, 200, 200)
            dr.rectangle([12 + 46 * i, 12, 50 + 46 * i, 40], fill=col)
            dr.text((18 + 46 * i, 46), leg, fill=(30, 30, 30))
        dr.rectangle([12, 64, 176, 86], fill=(184, 53, 45) if alarm else (225, 225, 225))
        dr.text((18, 70), 'LOSS OF CONTACT' if alarm else 'contact normal', fill=(255, 255, 255) if alarm else (60, 60, 60))
        return np.asarray(im)


def record(kind, seed, mp4, conditions=None):
    """Re-run one scenario with the overlay recorder (same seed, so the same noise: the run is deterministic)."""
    holder = {}
    m0, _, _ = scenes.scene(seed, conditions)
    rec = AlarmRecorder(m0, mp4, width=960, height=540, distance=1.5, azimuth=140, elevation=-15, contacts=True)
    if not rec.ok:
        return None
    r0 = simulate(kind, seed, conditions)                        # for the alarm trace
    al = alarm_signal(r0['det'], r0['req']); k = [0]

    def on(m, d):
        i = min(k[0], len(al) - 1); rec.state = (r0['det'][i], bool(al[i])); k[0] += 1
        rec(m, d)
    rec.m = None
    r1 = simulate(kind, seed, conditions, rec=on)
    out = rec.close(); rec.__exit__()
    assert np.array_equal(r0['det'], r1['det']), 'recording run differs from the scored run'
    return out


MEASURED = ('accuracy_min', 'accuracy_mean', 'events_missed', 'events_total', 'false_alarms', 'latency_max_s', 'latency_min_s', 'latency_mean_s', 'tip_min_peak_tilt_deg', 'drop_events_min', 'tip_events_min', 'trot_min_base_z_m', 'schedule_free_alarms_min', 'plain_accuracy_mean')   # keys of run(args)["measured"]; tests/test_stage.py checks the acceptance entry against them


def run(args):
    entry = args.entry; seeds = entry[f'{args.split}_seeds']; cond = entry.get('conditions')
    per_seed, allres, first = [], [], {}
    for sd in seeds:
        row = dict(seed=sd)
        for kind in ('trot', 'tip', 'drop'):
            r = simulate(kind, sd, cond); sc = finish(r)
            row[kind] = sc; allres.append((kind, sd, r, sc))
            if sd == seeds[0]:
                first[kind] = (r, sc)
        row['friction_scale'] = r['friction_scale']; row['payload_kg'] = r['payload_kg']
        per_seed.append(row)
    lat = [x for kind, _, _, sc in allres if kind != 'trot' for x in sc['latencies_s'] if x is not None]
    ev = lambda kinds: [sc for kind, _, _, sc in allres if kind in kinds]  # noqa: E731
    measured = dict(
        accuracy_min=min(sc['accuracy'] for _, _, _, sc in allres),
        accuracy_mean=float(np.mean([sc['accuracy'] for _, _, _, sc in allres])),
        events_missed=int(sum(sc['n_missed'] for sc in ev(('trot', 'tip', 'drop')))),
        events_total=int(sum(sc['n_events'] for sc in ev(('trot', 'tip', 'drop')))),
        false_alarms=int(sum(sc['n_false'] for sc in ev(('trot', 'tip', 'drop')))),
        latency_max_s=float(max(lat)), latency_min_s=float(min(lat)), latency_mean_s=float(np.mean(lat)),
        tip_min_peak_tilt_deg=float(min(sc['peak_tilt_deg'] for sc in ev(('tip',)))),
        drop_events_min=int(min(sc['n_events'] for sc in ev(('drop',)))),
        tip_events_min=int(min(sc['n_events'] for sc in ev(('tip',)))),
        trot_min_base_z_m=float(min(sc['min_base_z_m'] for sc in ev(('trot',)))),
        schedule_free_alarms_min=int(min(sc['schedule_free_alarms'] for sc in ev(('trot',)))),
        plain_accuracy_mean=float(np.mean([sc['plain_accuracy'] for _, _, _, sc in allres])),
    )
    name = f'{args.id}_loss_of_contact' + ('' if args.split == 'heldout' else '_tuning')
    figure(first, args.figures / name)
    outputs = [str((args.figures / name).relative_to(args.stage)) + '.png']
    if args.video:
        mp4 = args.media / f'{args.id}_loss_of_contact.mp4'
        out = record('tip', seeds[0], mp4, cond)
        if out:
            outputs.append(str(pathlib.Path(out).relative_to(args.stage)))
    return dict(measured=measured, per_seed=per_seed, outputs=outputs,
                detector=dict(window=W, on_N=F_ON, off_N=F_OFF, slow_window=W_SLOW, slow_gate_N=GATE_N, slow_on_se=K_ON, slow_off_se=K_OFF, sigma_N=SIGMA_F, confirm=N_CONFIRM, tol_td_s=TOL_TD, tol_lo_s=TOL_LO))
