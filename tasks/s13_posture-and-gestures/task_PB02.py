"""PB02 Stand and hold posture: module 08 balance_hold for 10 s from a perturbed start, with a 40 N lateral push of 0.1 s at t = 5 s.

The push is d.xfrc_applied on the base in the monitor callback. Everything is measured from the run_skill log and from per-step
quantities the monitor records (standing precondition, CoM margin). Thresholds: acceptance.json['PB02']."""
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules')]
import motionlab as ml  # noqa: E402
import balance as B  # noqa: E402
from control import contact_jacobian  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

STATUS = 'built'
G = 9.81
T_HOLD, T_PUSH, PUSH_N, PUSH_S = 10.0, 5.0, 40.0, 0.1
GAINS = dict(wn=12.0, zeta=1.0, wn_r=5.0, zeta_r=1.0)         # stiff CoM loop of module 08 GAINS_HOLD; attitude loop softened to 5 rad/s
SOFT = dict(wn=1.0, zeta=0.5)                                  # CoM loop after centring (tuned on seeds 0 to 2)
KF = 0.0                                                       # foot-force feedback gain (0 = module 08 as is)
T_CENTRE = 2.0                                                 # s of stiff centring before the soft loop
SPEC = dict(name='stand_and_hold', kind='timed', controller=dict(type='balance_hold_centred', **GAINS, soft=SOFT, t_centre=T_CENTRE),
            precondition='standing', duration=T_HOLD, push=dict(N=PUSH_N, s=PUSH_S, t=T_PUSH, dir='+y at the base'))


class Centred(B.Balance):
    """Module 08 Balance with two changes. (1) The CoM target is the mean of the four foot points (equal static loads mg/4:
    sum of P_i / 4 = c). (2) After T_CENTRE s the CoM loop switches to the compliant gains SOFT, so a push is absorbed by the
    legs' inertia rather than resisted by a ground force whose moment h F_y shifts load onto the near feet."""
    def set_target(self, m, d):
        super().set_target(m, d)
        self.t0 = d.time
        self.c_d[:2] = d.geom_xpos[self.idx.feet][:, :2].mean(0)

    def __call__(self, m, d):
        if self.c_d is None:
            self.set_target(m, d)
        if d.time - self.t0 >= T_CENTRE:
            self.kp, self.kd = SOFT['wn'] ** 2, 2 * SOFT['zeta'] * SOFT['wn']
        tau = super().__call__(m, d)
        if KF:                         # foot-force feedback: tau = g - J^T (f + KF (f - f_measured)), f_measured from module 06's sensor
            P = d.geom_xpos[self.idx.feet].copy(); P[:, 2] = 0.0
            J = contact_jacobian(self.T, d.qpos.copy(), [(m.geom_bodyid[g] - 1, p) for g, p in zip(self.idx.feet, P)])
            tau = tau - KF * J[:, 6:].T @ (self.f - sim.foot_forces(m, d).ravel())
        return tau


def make_skill():
    return ml.Skill('stand_and_hold', None, lambda m, ref: Centred(m, **GAINS), duration=T_HOLD, safety=ml.Safety(max_tilt_deg=25.0))


class Probe:
    """monitor(m, d, name, t): applies the push and records, every physics step, the standing precondition and the CoM margin."""
    def __init__(self, m, push=True):
        self.idx, self.push, self.rows, self.rec = sim.index(m), push, [], None
        self.mg = float(m.body_subtreemass[1]) * G

    def __call__(self, m, d, name, t):
        on = self.push and T_PUSH <= t < T_PUSH + PUSH_S
        d.xfrc_applied[self.idx.base, 1] = PUSH_N if on else 0.0
        if self.rec is not None:
            self.rec.push = np.array([0.0, PUSH_N, 0.0]) if on else None       # arrow in the BalanceRecorder overlay
        P = d.geom_xpos[self.idx.feet]
        self.rows.append((t, ml.standing(m, d)[0], B.margin(d.subtree_com[1], B.hull(P)), on))
        return None


def measure(res, probe, push=True):
    """Metrics of one run from the log and the probe rows."""
    lg, k = res['log'], res['metrics']
    t, z = lg['t'], lg['base'][:, 2]
    pr = np.array(probe.rows, float); tp = pr[:, 0]
    z0 = z[t < 0.5].mean()
    pre = t < T_PUSH
    drift_pre = np.abs(z[pre] - z0).max()
    drift_end = abs(z[t >= t.max() - 1.0].mean() - z0)
    xy = lg['foot_xy'].reshape(-1, 4, 2)
    slip = np.linalg.norm(xy - xy[0], axis=2).max()
    load = lg['Fz'] / probe.mg
    from sensors import detect_contact
    cons = float(np.mean(detect_contact(lg['Fz'], ml.skill.F_ON, ml.skill.F_OFF)))     # all four planned down the whole time
    out = dict(hold_s=float(t.max()) if res['status'] == 'success' else 0.0, height_drift_m=float(max(drift_pre, drift_end)),
               height_drift_pre_push_m=float(drift_pre), height_drift_end_m=float(drift_end),
               max_foot_slip_m=float(slip), min_com_margin_m=float(pr[:, 2].min()), min_foot_load_frac=float(load.min()),
               contact_consistency=cons, max_tilt_deg=float(k['max_tilt_deg']))
    if push:
        w = (t >= T_PUSH) & (t < T_PUSH + 1.5)
        out['push_max_tilt_deg'] = float(lg['tilt'][(t >= T_PUSH)].max())
        ok = pr[:, 1].astype(bool); after = tp >= T_PUSH + PUSH_S
        bad = np.where(after & ~ok)[0]
        out['push_recovery_s'] = float(tp[bad[-1]] + (tp[1] - tp[0]) - T_PUSH - PUSH_S) if len(bad) else 0.0
        out['push_max_dz_m'] = float(np.abs(z[w] - z0).max())
        out['push_max_dy_m'] = float(np.abs(lg['base'][w, 1] - lg['base'][t < T_PUSH, 1].mean()).max())
    return out


def run_one(seed, entry, rec_factory=None, push=True):
    m, d, cond = ml.perturbed_start(seed, entry['conditions'])
    probe, rec = Probe(m, push), rec_factory(m) if rec_factory else None
    if rec is not None:
        probe.rec = rec
    res = ml.run_skill(m, d, make_skill(), rec, monitor=probe)
    if rec is not None:
        res['video'] = rec.close(); res['still'] = rec.still(d, pathlib.Path(res['video']).with_suffix('.png')) if res['video'] else None
        rec.__exit__()
    return res, probe, cond, measure(res, probe, push)


def figure(runs, path):
    fig, ax = plt.subplots(1, 4, figsize=(15, 3.4))
    for res, probe, cond, mm in runs:
        lg, pr = res['log'], np.array(probe.rows, float)
        t = lg['t']
        ax[0].plot(t, (lg['base'][:, 2] - lg['base'][t < 0.5, 2].mean()) * 1e3, color=fs.C['gt'], lw=0.8)
        ax[1].plot(t, lg['tilt'], color=fs.C['est'], lw=0.8)
        ax[2].plot(pr[:, 0], pr[:, 2] * 1e3, color=fs.C['plan'], lw=0.8)
        ax[3].plot(t, lg['Fz'].min(1) / probe.mg, color=fs.C['gt'], lw=0.8)
    for a in ax:
        a.axvspan(T_PUSH, T_PUSH + PUSH_S, color=fs.C['bad'], alpha=0.25, lw=0)
    ax[0].axhspan(-2, 2, color=fs.C['good'], alpha=0.12, lw=0); ax[1].axhline(6.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[2].axhline(100, color=fs.C['bad'], lw=0.8, ls=':'); ax[3].axhline(0.15, color=fs.C['bad'], lw=0.8, ls=':')
    ax[0].set(xlabel='time (s)', ylabel='base height change (mm)', title=f'{len(runs)} seeds, push shaded')
    ax[1].set(xlabel='time (s)', ylabel='tilt (deg)', title='true tilt, limit 6 deg')
    ax[2].set(xlabel='time (s)', ylabel='CoM margin (mm)', title='margin, limit 100 mm')
    ax[3].set(xlabel='time (s)', ylabel='lightest foot / weight', title='foot load, limit 0.15')
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry = args.entry
    seeds = entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_stand_and_hold.mp4'
    import importlib.util
    spec = importlib.util.spec_from_file_location('m08_validate', ROOT / 'modules' / 'm08_balance' / 'validate.py')
    v8 = importlib.util.module_from_spec(spec); spec.loader.exec_module(v8)
    rec = (lambda m: v8.recorder(m, video, width=960, height=540, distance=1.6, azimuth=60, elevation=-12, contacts=True)) \
        if args.video else None
    runs = [run_one(s, entry, rec if s == seeds[0] else None) for s in seeds]
    ms = [r[3] for r in runs]
    lowbetter = ('height_drift_m', 'max_foot_slip_m', 'push_max_tilt_deg', 'push_recovery_s', 'height_drift_pre_push_m',
                 'height_drift_end_m', 'push_max_dz_m', 'push_max_dy_m', 'max_tilt_deg')
    highbetter = ('hold_s', 'min_com_margin_m', 'min_foot_load_frac', 'contact_consistency')
    measured = dict(success_rate=float(np.mean([r[0]['status'] == 'success' for r in runs])),
                    n_falls=int(sum(r[0]['metrics']['fell'] for r in runs)), n_seeds=len(runs))
    measured.update({k: float(max(m[k] for m in ms)) for k in lowbetter}); measured.update({k: float(min(m[k] for m in ms)) for k in highbetter})
    name = f'{args.id}_stand_and_hold' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, args.figures / name)
    per_seed = [dict(seed=c['seed'], friction_scale=c['friction_scale'], payload_kg=c['payload_kg'], status=r['status'],
                     reason=r['reason'], **mm) for r, _, c, mm in runs]
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=None)
