"""PB14 move both front legs symmetrically. From a perturbed standing start: sit back onto the rear calves with the four feet
planted, fold both front legs up (the PB12 pose), swing the two front feet outward and inward together, FL along c and FR along
mirror_curve(c), amplitude 0.05 m, 1 Hz, two cycles in 2.0 s, unfold, stand (10.5 s). One Skill, one reference, tracked by
pb14_lib.contact_pdg (joint PD plus the module 08 GRF QP over every floor contact found from geometry; a snapshot of PB12's).
Thresholds, seeds and conditions: acceptance.json['PB14']; method and the ten sections: README.md.

run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec', 'feasibility'} (stage_main judges 'measured')."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import pb14_lib as P  # noqa: E402  (first: puts skills/ and modules/ on sys.path)
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
from common import G  # noqa: E402
from dynamics import Tree  # noqa: E402
from motionlab.trajectory import legs  # noqa: E402

V_REV = 0.05 * 2 * np.pi * P.FREQ * P.AMP          # m/s: velocity hysteresis for a reversal, 5 % of the peak speed
FALL_TILT_DEG, FALL_BASE_Z, FALL_CHEST_N = 38.0, 0.10, 2.0     # tilt, base height and chest force that count as a fall
UP_M = 0.10                                         # m, both front feet this far above their standing height = "raised"
SAFETY = dict(max_tilt_deg=FALL_TILT_DEG, min_base_height=FALL_BASE_Z, body_ground=False)


class Monitor:
    """Samples every 4 ms from the run_skill monitor: attitude, base, floor force by group, front-foot height, rear support."""
    def __init__(self, m, d):
        self.m, self.T, self.n = m, Tree(m), 0
        self.z_ref = float(np.median(sim.foot_positions(m, d)[:, 2])); self.W = float(m.body_subtreemass[1]) * G
        calf = [m.body(n).id for n in ('RL_calf', 'RR_calf')]
        self.rear_geoms = [next(g for g in range(m.ngeom) if m.geom_bodyid[g] == b and m.geom_type[g] == 5) for b in calf]
        self.rows, self.xy = [], []

    def __call__(self, m, d, name, t):
        self.n += 1
        if self.n % 2:
            return None
        fc = P.floor_contacts(m, d)
        f = dict(front=0.0, chest=0.0, rump=0.0, rear=0.0)
        for g, p, fn in fc:
            f[P.classify(m, d, g, p)] += fn
        roll, pitch = P.attitude(d.qpos)
        fz = sim.foot_positions(m, d)[:2, 2] - self.z_ref
        self.rows.append([t, roll, pitch, d.qpos[2], f['front'], f['chest'], f['rump'], f['rear'], P.support_margin(m, d, self.T, fc),
                          fz.min()])
        self.xy.append(np.r_[sim.foot_positions(m, d)[2:, :2].ravel(), d.geom_xpos[self.rear_geoms][:, :2].ravel()])
        return None

    def arrays(self):
        A = np.array(self.rows)
        return {k: A[:, i] for i, k in enumerate(('t', 'roll', 'pitch', 'z', 'front_N', 'chest_N', 'rump_N', 'rear_N', 'margin', 'clr'))}, \
            np.array(self.xy)


def reversals(t, y):
    """Indices where the lateral velocity changes sign through +-V_REV (hysteresis): the turning points."""
    v = np.gradient(y, t)
    sign, idx = 0, []
    for k, x in enumerate(v):
        s = 1 if x > V_REV else -1 if x < -V_REV else 0
        if s and sign and s != sign:
            idx.append(k)
        if s:
            sign = s
    return np.array(idx, int)


def run_measures(m, r, mon, info, traj):
    """All PB14 quantities of one run: encoders (module 04 forward kinematics) for the feet, MuJoCo truth for attitude and contacts."""
    lg, mt = r['log'], r['metrics']
    a, xy = mon.arrays()
    L = legs(m)
    t0, t1 = info['t_swing0'], info['t_swing1']
    k = (lg['t'] >= t0) & (lg['t'] <= t1)
    t, Q = lg['t'][k], lg['q'][k]
    FL = np.array([L[0].fk(q[0:3]) for q in Q]); FR = np.array([L[1].fk(q[3:6]) for q in Q])
    e = np.linalg.norm(np.c_[FL[:, 0] - FR[:, 0], FL[:, 1] + FR[:, 1], FL[:, 2] - FR[:, 2]], axis=1)
    tgt = np.array([traj._at(traj.feet, x) for x in lg['tau_ref'][k]])          # (n, 4, 3) planned base-frame feet
    err = np.concatenate([np.linalg.norm(FL - tgt[:, 0], axis=1), np.linalg.norm(FR - tgt[:, 1], axis=1)])
    err = err[np.isfinite(err)]                                                   # samples at the segment joins have no target
    y = FL[:, 1]
    rv = reversals(t, y)
    cut = np.r_[0, rv, len(t) - 1]
    amp = np.array([y[i:j + 1].max() - y[i:j + 1].min() for i, j in zip(cut[:-1], cut[1:])])          # excursion of each half swing
    f = 0.5 * (len(rv) - 1) / (t[rv[-1]] - t[rv[0]]) if len(rv) > 1 else 0.0
    ta = a['t']
    w = (ta >= t0) & (ta <= t1)
    lift = ta[np.argmax(a['clr'] >= 0.02)]                                      # first lift-off of a front foot
    win = (ta >= lift) & (ta <= info['t_unfolded'])
    load = ((a['front_N'] + a['chest_N'])[win] / mon.W).max()
    raised = slice(np.searchsorted(ta, P.T_SIT), np.searchsorted(ta, info['t_unfolded']))
    slip = np.linalg.norm(xy[raised].reshape(-1, 4, 2) - xy[np.searchsorted(ta, P.T_SIT)].reshape(4, 2), axis=2).max()
    up = a['clr'] >= UP_M
    mg = a['margin'][up]
    fell = bool(r['status'] != 'success' or mt['max_tilt_deg'] > FALL_TILT_DEG or a['z'].min() < FALL_BASE_Z or
                a['chest_N'].max() > FALL_CHEST_N)
    return dict(symmetry_rms_m=float(np.sqrt(np.mean(e ** 2))), symmetry_max_m=float(e.max()),
                foot_rms_error_m=float(np.sqrt(np.mean(err ** 2))),
                mirror_cycles=float((len(rv) + 1) / 2), swing_amplitude_error_m=float(np.abs(amp - P.AMP).max()),
                swing_frequency_hz=float(f), trunk_roll_deg=float(np.abs(a['roll'][w]).max()),
                pitch_drift_deg=float(np.abs(a['pitch'][w] - a['pitch'][w][0]).max()),
                front_load_frac=float(load), rump_slip_m=float(slip),
                rear_support_com_margin_m=float(np.nanmin(mg)) if up.any() and not np.isnan(mg).all() else float('nan'),
                margin_nan_frac=float(np.isnan(mg).mean()) if up.any() else 1.0, front_clearance_m=float(a['clr'][w].min()),
                max_tilt_deg=float(mt['max_tilt_deg']), fell=fell, peak_torque_frac=float(mt['peak_torque_frac']),
                total_s=float(mt['completion_s']) if mt['completion_s'] is not None else float('nan'),
                weight_N=float(mon.W)), (t, FL, FR, e)


def figure(runs, extra, path, info):
    fig, ax = plt.subplots(1, 4, figsize=(15, 3.4))
    ts = np.linspace(0, P.T_SWING, 400)
    for r, (w, tr) in zip(runs, extra):
        t, FL, FR, e = tr
        ax[0].plot(t - t[0], (FL[:, 1] - FL[0, 1]) * 1e3, color=fs.C['gt'], lw=0.8)
        ax[0].plot(t - t[0], -(FR[:, 1] - FR[0, 1]) * 1e3, color=fs.C['est'], lw=0.8)
        ax[1].plot(t - t[0], e * 1e3, color=fs.C['gt'], lw=0.8)
    ax[0].plot(ts, 1e3 * P.lateral(ts / P.T_SWING), color=fs.C['plan'], ls='--', lw=1.0, label='plan')
    ax[0].set(xlabel='time in the swing (s)', ylabel='outward foot displacement (mm)', title='left and mirrored right'); ax[0].legend(loc='upper right')
    ax[1].axhline(12.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[1].set(xlabel='time in the swing (s)', ylabel='symmetry error (mm)', title='|xL-xR, yL+yR, zL-zR| (limit 12 mm)')
    for r, (w, _) in zip(runs, extra):
        a = r['arrays']
        sw = (a['t'] >= info['t_swing0'] - 1.0) & (a['t'] <= info['t_swing1'] + 1.0)
        ax[2].plot(a['t'][sw] - info['t_swing0'], a['roll'][sw], color=fs.C['gt'], lw=0.7)
        ax[2].plot(a['t'][sw] - info['t_swing0'], a['pitch'][sw] - a['pitch'][sw][0], color=fs.C['est'], lw=0.7)
    ax[2].axhspan(-2, 2, color=fs.C['plan'], alpha=0.12)
    ax[2].set(xlabel='time from swing start (s)', ylabel='trunk roll (blue), pitch change (deg)', title='budget 2 deg')
    keys = [('symmetry_rms_m', 0.012), ('foot_rms_error_m', 0.008), ('trunk_roll_deg', 2.0), ('pitch_drift_deg', 2.0),
            ('front_load_frac', 0.02), ('rump_slip_m', 0.02), ('total_s', 11.0)]
    for j, (k, thr) in enumerate(keys):
        v = np.array([w[k] for w, _ in extra]) / thr
        ax[3].scatter(np.full(len(v), j) + np.linspace(-0.15, 0.15, len(v)), v, s=12, color=[fs.C['good'] if x <= 1 else fs.C['bad'] for x in v])
    ax[3].axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[3].set_xticks(range(len(keys)), ['symmetry', 'foot RMS', 'roll', 'pitch drift', 'front load', 'rump slip', 'total s'], rotation=25)
    ax[3].set(ylabel='value / threshold', title='per seed, 1 = threshold', ylim=(0, 1.3))
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry = args.entry
    skill = ml.Skill('symmetric_front_legs', lambda m, d: P.plan(m, d)[0], P.contact_pdg(), precondition=ml.skill.standing,
                     safety=ml.Safety(**SAFETY), timeout=1.5, tol=0.03)
    seeds = entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_symmetric_front_legs.mp4'
    runner = lambda *a, **k: sim.run(*a, ctrl_dt=P.CTRL_DT, **k)             # noqa: E731
    runs, extra, per_seed, feas, info = [], [], [], None, None
    for s in seeds:
        m, d, cond = ml.perturbed_start(s, entry['conditions'])
        traj, info = P.plan(m, d)
        if feas is None:
            lim = ml.Limits.from_model(m)
            feas = dict(joint_limit_margin_rad=float(np.minimum(traj.q - lim.lo, lim.hi - traj.q).min()),
                        joint_speed_frac=float((np.abs(traj.qd) / lim.qd_max).max()), unreachable=bool(traj.unreachable.any()),
                        duration_s=float(traj.duration))
        mon = Monitor(m, d)
        rec = sim.Recorder(m, video, width=960, height=540, distance=1.8, azimuth=150, elevation=-10, contacts=True) \
            if args.video and s == seeds[0] else None
        r = ml.run_skill(m, d, skill, rec, mon, feasibility=False, runner=runner)
        if rec is not None:
            r['video'] = rec.close(); r['still'] = rec.still(d, video.with_suffix('.png')); rec.__exit__()
        r['condition'], r['arrays'] = cond, mon.arrays()[0]
        w, tr = run_measures(m, r, mon, info, traj) if 'metrics' in r and r['status'] != 'aborted' else ({}, None)
        runs.append(r); extra.append((w, tr))
        per_seed.append(dict(seed=cond['seed'], friction_scale=cond['friction_scale'], payload_kg=cond['payload_kg'],
                             status=r['status'], reason=r['reason'], swing=w))
    ok = [i for i in range(len(runs)) if extra[i][0]]
    ws = [extra[i][0] for i in ok]
    measured = dict(success_rate=float(np.mean([r['status'] == 'success' for r in runs])),
                    n_falls=int(sum(w['fell'] for w in ws) + len(runs) - len(ok)), n_seeds=len(runs))
    for k in ('symmetry_rms_m', 'foot_rms_error_m', 'trunk_roll_deg', 'pitch_drift_deg', 'total_s', 'front_load_frac', 'rump_slip_m',
              'max_tilt_deg', 'swing_amplitude_error_m', 'peak_torque_frac'):
        measured[k] = float(max(w[k] for w in ws))
    measured['rear_support_com_margin_m'] = float(min(w['rear_support_com_margin_m'] for w in ws))
    measured['front_clearance_m'] = float(min(w['front_clearance_m'] for w in ws))
    cyc = [w['mirror_cycles'] for w in ws]
    measured['mirror_cycles'] = float(cyc[0]) if len(set(cyc)) == 1 else float(max(cyc, key=lambda c: abs(c - P.N_CYCLES)))
    name = f'{args.id}_symmetric_front_legs' + ('' if args.split == 'heldout' else '_tuning')
    figure([runs[i] for i in ok], [extra[i] for i in ok], args.figures / name, info)
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=None, feasibility=feas)
