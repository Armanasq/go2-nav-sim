"""PB17 return safely from an interrupted gesture: cancel a gesture at a seed-drawn time, bring the robot back to a standing state
without a fall, and pause and resume a second run of the same gesture.

Gesture by seed mod 3: 0 lift one front leg (PB08), 1 wave (PB09), 2 heart (PB15's curve, traced by one front foot, see HEART below).
Each gesture is one Traj (shift, raise, gesture, lower, shift back) tracked by joint_ct (module 07), as PB09 does, so that
motionlab.at can cancel or pause it at any instant. The safe controller of the cancel (Skill.abort) is module 08 balance when
four feet are down and, when a foot is up, a lowering of that foot (module 04 IK, module 07 computed torque) to a touchdown
below 0.3 m/s; then return_to_stand (1.5 s) and 0.5 s of settling.
Thresholds, seeds and conditions: acceptance.json['PB17']; method and the ten sections: README.md.
run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec', 'details'}."""
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules')]
import balance as B  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
from common import LEGS, quat_to_R  # noqa: E402
from dynamics import Tree  # noqa: E402
from motionlab.trajectory import com_offset, foot_paths, heart, legs, line, parametric  # noqa: E402

LEG, I = 'FL', 0
STANCE_UP = (False, True, True, True)
T_SHIFT, T_RAISE, T_LOWER, T_BACK = 1.0, 1.0, 1.0, 1.0           # s
T_HOLD, N_CYCLES, AMP, FREQ = 1.0, 3, 0.05, 1.0                  # lift hold s; wave cycles, amplitude m, frequency Hz
T_HEART, W_HEART = 4.0, 0.08                                     # s, m (width of the heart; PB15's is 0.12 m)
GESTURES = ('lift', 'wave', 'heart')                             # seed mod 3: PB08, PB09, PB15
UP = {'lift': (0.0, 0.0, 0.05), 'wave': (0.03, 0.04, 0.08), 'heart': (0.03, 0.04, 0.075)}   # m, base frame, above the planted foot
F_ON, F_OFF = ml.skill.F_ON, ml.skill.F_OFF                      # N, module 11 contact hysteresis
V_DOWN, T_PRESS, BELOW, DEEP = 0.15, 0.2, 0.006, 0.03          # m/s descent speed, s pressing, m pressed into the floor, m of path under the floor
T_RET, T_SETTLE, T_PAUSE = 1.5, 0.5, 1.0                         # s
DT = 0.002


def gesture_of(seed):
    return GESTURES[int(seed) % 3]


def cancel_fraction(seed):
    """t_c / T = 0.1 + 0.8 u, u = rng(seed).random() (acceptance.json basis)."""
    return 0.1 + 0.8 * float(np.random.default_rng(int(seed)).random())


def plan(kind):
    """plan(m, d) -> Traj for a gesture: com shift (T_SHIFT), raise (T_RAISE), the gesture, lower (T_LOWER), shift back (T_BACK)."""
    def build(m, d):
        q = d.qpos[7:].copy()
        L = legs(m)
        F0 = np.array([Li.fk(q[3 * i:3 * i + 3]) for i, Li in enumerate(L)])
        disp = com_offset(m, q, LEG, margin=0.04)
        s1 = ml.body_shift(m, q, [(disp, T_SHIFT)])
        Fs = F0 - disp                                           # base-frame feet while the body is shifted
        hi = Fs[I] + np.array(UP[kind])
        if kind == 'wave':
            first = hi - [0.0, AMP, 0.0]
            up = foot_paths(m, s1.q[-1], {LEG: line(Fs[I], first)}, T_RAISE, stance=STANCE_UP)
            g = foot_paths(m, up.q[-1], {LEG: parametric(lambda s: hi - np.outer(AMP * np.cos(2 * np.pi * N_CYCLES * s), [0, 1, 0]))},
                           N_CYCLES / FREQ, kind='linear', stance=STANCE_UP)
            end = first
        elif kind == 'heart':
            up = foot_paths(m, s1.q[-1], {LEG: line(Fs[I], hi)}, T_RAISE, stance=STANCE_UP)
            g = foot_paths(m, up.q[-1], {LEG: heart(hi, W_HEART)}, T_HEART, stance=STANCE_UP)
            end = hi
        else:
            up = foot_paths(m, s1.q[-1], {LEG: line(Fs[I], hi)}, T_RAISE, stance=STANCE_UP)
            g = ml.hold(up.q[-1], T_HOLD, STANCE_UP)
            end = hi
        down = foot_paths(m, g.q[-1], {LEG: line(end, Fs[I])}, T_LOWER, stance=STANCE_UP)
        back = foot_paths(m, down.q[-1], {l: line(Fs[k], F0[k]) for k, l in enumerate(LEGS)}, T_BACK, stance=(True,) * 4)
        return s1.then(up).then(g).then(down).then(back)
    return build


def skill(kind):
    return ml.Skill(f'gesture_{kind}', plan(kind), ml.joint_ct(wn=20.0, zeta=1.0), precondition=ml.standing,
                    safety=ml.Safety(), timeout=1.0, tol=0.03, abort=lower_abort())


def lower_abort(wn=20.0, zeta=1.0):
    """Skill.abort factory, the safe controller of a cancel (abort_hold_s = 1.0 s). Four feet loaded: module 08 balance holds the
    pose. A foot up (force below F_ON): each lifted foot descends vertically in the world at V_DOWN (module 04 IK, module 07
    computed torque with the other feet as stance) until module 06's contact test (force above F_OFF) fires, then the reference
    presses a further BELOW m into the floor over T_PRESS and holds, all four feet planned in stance. The foot lags its reference by
    about 2 zeta / wn x V_DOWN, so the touchdown speed is the descent speed and not the speed of a catch-up to a stopped target.
    Built from the state at the first call (a rest start: the linear reference starts at V_DOWN)."""
    def make(m, ref):
        st = {}

        def build(m, d):
            idx, L = sim.index(m), legs(m)
            F = sim.foot_forces(m, d)[:, 2]
            up = [i for i in range(4) if F[i] < F_ON]
            if not up:
                st['ctrl'] = ml.balance_hold()(m, ref); return
            q = d.qpos[7:].copy()
            p, _, R = sim.base_pose(d)
            P = sim.foot_positions(m, d)
            paths, T = {}, 0.0
            for i in up:
                a = L[i].fk(q[3 * i:3 * i + 3])
                w = P[i].copy(); w[2] = m.geom_size[idx.feet[i]][0] - DEEP     # world foot centre well under the floor
                b = R.T @ (w - p)
                paths[LEGS[i]] = line(a, b); T = max(T, np.linalg.norm(b - a) / V_DOWN)
            sw = tuple(i not in up for i in range(4))
            tr = foot_paths(m, q, paths, T, kind='linear', stance=sw, tol=5e-3)
            pl, t0, S = ml.Player(tr), d.time, dict(press=None)

            def ref2(d):
                t = d.time - t0
                if S['press'] is None:
                    q_d, v_d, a_d = pl(t)
                    if (sim.foot_forces(m, d)[up, 2] > F_OFF).all() or pl.done:
                        i1 = np.searchsorted(tr.t, min(pl.tau + BELOW / V_DOWN, tr.duration))
                        S['press'] = (ml.interpolate(q_d, tr.q[i1], T_PRESS, stance=(True,) * 4), t)
                        S['touch_t'] = d.time
                    else:
                        return q_d, v_d, a_d, tr.stance_at(pl.tau)
                pr, tp = S['press']
                return (*pr(t - tp), np.ones(4, bool))
            st['ctrl'] = ml.joint_ct(wn, zeta)(m, ref2)

        def ctrl(m, d):
            if not st:
                build(m, d)
            return st['ctrl'](m, d)
        return ctrl
    return make


def settle_skill():
    return ml.Skill('settle', lambda m, d: ml.hold(d.qpos[7:].copy(), T_SETTLE), ml.joint_ct(), precondition=ml.skill.four_down,
                    timeout=0.5)


class Probe:
    """Per-step recorder passed as `rec` to run_skill: time, qpos, base velocities, foot world positions and normal forces."""
    def __init__(self, m, video=None):
        self.m, self.video, self.rows = m, video, []

    def __call__(self, m, d):
        v, w = sim.base_velocity(d)
        self.rows.append((d.time, d.qpos.copy(), np.r_[v, w], sim.foot_positions(m, d), sim.foot_forces(m, d)[:, 2]))
        if self.video is not None:
            self.video(m, d)

    def arrays(self):
        t, Q, V, P, F = (np.array(x) for x in zip(*self.rows))
        return t, Q, V, P, F


def is_standing(Q, V, F):
    """The ml.standing precondition on arrays: four feet above F_ON, tilt below 5 deg, base speed below 0.05 m/s, rate 0.2 rad/s."""
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (Q[:, 4] ** 2 + Q[:, 5] ** 2), -1, 1)))
    return (F.min(1) >= F_ON) & (tilt <= 5) & (np.linalg.norm(V[:, :3], axis=1) <= 0.05) & (np.linalg.norm(V[:, 3:], axis=1) <= 0.2)


def tilt_deg(Q):
    return np.degrees(np.arccos(np.clip(1 - 2 * (Q[:, 4] ** 2 + Q[:, 5] ** 2), -1, 1)))


def margins(m, Q, P, F, k):
    """Module 08 margin of the true CoM against the hull of the feet carrying at least F_OFF (module 11 off threshold), at samples k."""
    T = Tree(m)
    out = np.full(len(k), np.nan)
    for n, i in enumerate(k):
        c = F[i] > F_OFF
        if c.sum() >= 3:
            out[n] = B.margin(B.com(T, Q[i]), B.hull(P[i][c][:, :2]))
    return out


def run_cancel(seed, entry, video=None, kind=None, frac=None):
    """Cancel run: gesture, cancel at t_c, abort hold, return_to_stand, settle. Returns (result dict, trace dict, (m, d, probe))."""
    kind = kind or gesture_of(seed)
    m, d, cond = ml.perturbed_start(seed, entry['conditions'])
    probe = Probe(m, video(m) if video else None)
    sk = skill(kind)
    T = plan(kind)(m, d).duration
    t_c = (cancel_fraction(seed) if frac is None else frac) * T
    res = ml.sequence(m, d, [sk], rec=probe, recover=ml.return_to_stand(T_RET), monitor=ml.at((t_c, 'cancel')))
    settle = ml.run_skill(m, d, settle_skill(), probe) if len(res) == 2 and res[1]['status'] == 'success' else None
    r0 = res[0]
    out = dict(seed=int(seed), gesture=kind, friction_scale=cond['friction_scale'], payload_kg=cond['payload_kg'], T_s=float(T),
               t_cancel_planned_s=float(t_c), status=[r['status'] for r in res] + ([settle['status']] if settle else []),
               reasons=[r.get('reason', '') for r in res])
    out['cancelled'] = r0['status'] == 'cancelled'
    allr = res + ([settle] if settle else [])
    out['fell'] = bool(any(r.get('metrics', {}).get('fell', False) for r in allr))
    return out, (m, d, probe, res, settle, t_c), cond


def analyse_cancel(out, ctx):
    m, d, probe, res, settle, t_c = ctx
    t, Q, V, P, F = probe.arrays()
    lg = res[0]['log']
    run = lg['running']
    k_run = int(np.flatnonzero(run)[-1])                                   # the step on which the monitor returned 'cancel'
    t0 = res[0]['t_start']
    t_cancel = t0 + float(lg['t'][k_run])
    out['t_cancel_s'] = float(t_cancel)
    ok = out['cancelled'] and len(res) == 2 and res[1]['status'] == 'success' and settle is not None and settle['status'] == 'success'
    # latency: the first step run by the safe controller minus the planned cancel time
    out['cancel_latency_s'] = float(lg['t'][k_run + 1] - t_c) if k_run + 1 < len(lg['t']) else float('nan')
    stand = is_standing(Q, V, F)
    after = t >= t_cancel
    bad = np.flatnonzero(after & ~stand)
    t_stand = float(t[bad[-1] + 1]) if len(bad) and bad[-1] + 1 < len(t) else (float(t_cancel) if not len(bad) else float('inf'))
    t_ret = res[1]['t_end'] if len(res) == 2 else float('inf')
    out['recovery_s'] = float(max(t_stand, t_ret) - t_cancel)
    out['ends_standing'] = bool(ok and stand[-1] and stand[t >= t[-1] - 0.3].all())
    out['max_tilt_deg'] = float(tilt_deg(Q).max())
    # touchdown of the feet that were up at the cancel
    kc = int(np.searchsorted(t, t_cancel))
    up = np.flatnonzero(F[kc] < F_OFF)
    v3, vz = 0.0, 0.0
    land = {}
    for i in up:
        j = np.flatnonzero((np.arange(len(t)) > kc) & (F[:, i] > F_OFF))
        if not len(j):
            v3 = vz = float('inf'); continue
        j = int(j[0]); a = max(0, j - 5)
        dv = (P[j, i] - P[a, i]) / (t[j] - t[a])
        v3, vz = max(v3, float(np.linalg.norm(dv))), max(vz, float(-dv[2]))
        land[int(i)] = float(t[j] - t_cancel)
    out['touchdown_speed_m_s'] = v3
    out['touchdown_vertical_speed_m_s'] = vz
    out['feet_up_at_cancel'] = [LEGS[i] for i in up]
    out['touchdown_after_cancel_s'] = {LEGS[i]: v for i, v in land.items()}
    k = np.flatnonzero(after)[::5]
    mg = margins(m, Q, P, F, k)
    out['min_com_margin_m'] = float(np.nanmin(mg)) if np.isfinite(mg).any() else float('-inf')
    out['n_unsupported_samples'] = int(np.isnan(mg).sum())
    out['cancel_ok'] = bool(ok)
    return dict(t=t - t_cancel, Q=Q, F=F, P=P, tilt=tilt_deg(Q), kc=kc, k=k, mg=mg, up=up, t_k=t[k] - t_cancel)


def run_resume(seed, entry):
    """Pause at 0.5 T, resume 1.0 s later; the gesture must finish. Pose error: measured q at the resume against the reference at the
    stopped clock, and against the measured q when the pause had taken effect (drift during the pause)."""
    kind = gesture_of(seed)
    m, d, cond = ml.perturbed_start(seed, entry['conditions'])
    sk = skill(kind)
    T = plan(kind)(m, d).duration
    tp, tr_ = 0.5 * T, 0.5 * T + T_PAUSE
    r = ml.run_skill(m, d, sk, None, ml.at((tp, 'pause'), (tr_, 'resume')))
    out = dict(seed=int(seed), gesture=kind, status=r['status'], reason=r.get('reason', ''), T_s=float(T))
    if 'log' not in r:
        out.update(resume_pose_error_rad=float('inf'), pause_drift_rad=float('inf'), resume_ok=False, fell=True)
        return out
    lg = r['log']; t = lg['t']
    ks = int(np.searchsorted(t, tp + 0.3))            # the quintic stop ramp is 0.25 s: the clock has stopped
    kr = int(np.searchsorted(t, tr_))
    tau_flat = np.ptp(lg['tau_ref'][ks:kr])
    out['pause_clock_motion_s'] = float(tau_flat)
    out['resume_pose_error_rad'] = float(np.abs(lg['q'][kr] - lg['q_ref'][ks]).max())
    out['pause_drift_rad'] = float(np.abs(lg['q'][kr] - lg['q'][ks]).max())
    out['resume_ok'] = r['status'] == 'success'
    out['fell'] = bool(r['metrics']['fell'])
    out['max_tilt_deg'] = float(r['metrics']['max_tilt_deg'])
    out['completion_s'] = r['metrics']['completion_s']
    return out


def figure(outs, traces, resumes, path):
    fig, ax = plt.subplots(1, 4, figsize=(15, 3.4))
    col = {'lift': fs.C['plan'], 'wave': fs.C['gt'], 'heart': fs.C['est']}
    for o, tr in zip(outs, traces):
        if tr is None:
            continue
        c = col[o['gesture']]
        for i in tr['up']:
            ax[0].plot(tr['t'], (tr['P'][:, i, 2] - tr['P'][-1, i, 2]) * 1e3, color=c, lw=0.7)
        ax[1].plot(tr['t'], tr['tilt'], color=c, lw=0.6)
        ax[2].plot(tr['t_k'], tr['mg'] * 1e3, color=c, lw=0.6)
    ax[0].set(xlim=(-0.3, 3.2), xlabel='time from the cancel (s)', ylabel='lifted foot height above its landing (mm)', title='lifted foot lands')
    ax[1].axhline(8, color=fs.C['bad'], lw=0.8, ls=':'); ax[1].set(xlabel='time from the cancel (s)', ylabel='tilt (deg)', title='tilt, limit 8 deg', xlim=(-0.3, 3.2))
    ax[2].axhline(20, color=fs.C['bad'], lw=0.8, ls=':'); ax[2].set(xlabel='time from the cancel (s)', ylabel='CoM margin (mm)', title='margin, limit 20 mm', xlim=(-0.3, 3.2))
    for g in GESTURES:
        ax[0].plot([], [], color=col[g], label=g)
    ax[0].legend(loc='upper right')
    keys = [('cancel_latency_s', 0.01), ('recovery_s', 3.0), ('max_tilt_deg', 8.0), ('touchdown_speed_m_s', 0.3)]
    for j, (k, thr) in enumerate(keys):
        v = np.array([o[k] for o in outs]) / thr
        ax[3].scatter(np.full(len(v), j) + np.linspace(-0.15, 0.15, len(v)), v, s=12, color=[fs.C['good'] if x <= 1 else fs.C['bad'] for x in v])
    v = np.array([r['resume_pose_error_rad'] for r in resumes]) / 0.02
    ax[3].scatter(np.full(len(v), 4) + np.linspace(-0.15, 0.15, len(v)), v, s=12, color=[fs.C['good'] if x <= 1 else fs.C['bad'] for x in v])
    ax[3].axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[3].set_xticks(range(5), ['latency', 'recovery', 'tilt', 'touchdown', 'resume'], rotation=25)
    ax[3].set(ylabel='value / threshold', title='per seed, 1 = threshold', ylim=(0, 1.3))
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry = args.entry
    seeds = entry[f'{args.split}_seeds']
    vseed = next((s for s in seeds if gesture_of(s) == 'wave'), seeds[0])
    video = args.media / f'{args.id}_interrupted_wave.mp4'
    fac = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.6, azimuth=125, elevation=-12, contacts=True))
    outs, traces, resumes = [], [], []
    for s in seeds:
        o, ctx, cond = run_cancel(s, entry, fac if (args.video and s == vseed) else None)
        tr = analyse_cancel(o, ctx) if o['cancelled'] and 'log' in ctx[3][0] else None
        if args.video and s == vseed:
            pr = ctx[2]
            o['video'] = pr.video.close(); pr.video.still(ctx[1], video.with_suffix('.png')); pr.video.__exit__()
        if tr is None:
            o.update(cancel_ok=False, cancel_latency_s=float('inf'), recovery_s=float('inf'), ends_standing=False, max_tilt_deg=float('inf'),
                     touchdown_speed_m_s=float('inf'), min_com_margin_m=float('-inf'))
        r = run_resume(s, entry)
        o['resume'] = r
        outs.append(o); traces.append(tr); resumes.append(r)
    n = len(outs)
    measured = dict(
        success_rate=float(np.mean([o['cancel_ok'] and r['resume_ok'] for o, r in zip(outs, resumes)])),
        n_falls=int(sum(o['fell'] for o in outs) + sum(r['fell'] for r in resumes)),
        cancelled_rate=float(np.mean([o['cancelled'] for o in outs])),
        cancel_ends_standing=bool(all(o['ends_standing'] for o in outs)),
        cancel_latency_s=float(max(o['cancel_latency_s'] for o in outs)),
        recovery_s=float(max(o['recovery_s'] for o in outs)),
        max_tilt_deg=float(max(max(o['max_tilt_deg'] for o in outs), max(r['max_tilt_deg'] for r in resumes))),
        touchdown_speed_m_s=float(max(o['touchdown_speed_m_s'] for o in outs)),
        min_com_margin_m=float(min(o['min_com_margin_m'] for o in outs)),
        resume_pose_error_rad=float(max(r['resume_pose_error_rad'] for r in resumes)),
        n_seeds=n)
    name = f'{args.id}_interrupted' + ('' if args.split == 'heldout' else '_tuning')
    figure(outs, traces, resumes, args.figures / name)
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    per_seed = []
    for o in outs:
        per_seed.append({k: v for k, v in o.items()})
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=None,
                details=dict(video_seed=int(vseed), gestures={s: gesture_of(s) for s in seeds},
                             abort=f'balance_hold, or lowering at {V_DOWN} m/s until contact then pressing {BELOW} m over {T_PRESS} s', return_to_stand_s=T_RET,
                             settle_s=T_SETTLE, pause_s=T_PAUSE))
