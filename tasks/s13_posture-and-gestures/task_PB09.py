"""PB09 wave with one front leg: shift the CoM over the three stance feet, raise FL, swing it laterally three times at 1 Hz
(amplitude 0.05 m), lower it, shift the body back. One Skill, one reference (joint_ct tracks it), so the whole gesture is checked
and measured as one movement. Thresholds, seeds and conditions: acceptance.json['PB09']; method and the ten sections: README.md.

run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec', 'feasibility'} (stage_main judges 'measured')."""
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
from dynamics import Tree  # noqa: E402
from common import LEGS, quat_to_R  # noqa: E402
from motionlab.trajectory import com_offset, foot_paths, legs, line, parametric  # noqa: E402

LEG, AMP, FREQ, N_CYCLES = 'FL', 0.05, 1.0, 3                  # leg, m, Hz, swings
UP = np.array([0.03, 0.04, 0.08])                               # m, raise of the planted foot (base frame, after the CoM shift)
T_SHIFT, T_RAISE, T_LOWER, T_BACK = 1.0, 1.0, 1.0, 1.0          # s
T_WAVE = N_CYCLES / FREQ                                        # s
STANCE_UP = (False, True, True, True)
CLEAR_M = 0.005                                                 # m, planned clearance above which the foot counts as lifted
TOL, KI, F_TOUCH, T_REL = 0.03, 8.0, 3.0, 0.3                                          # 1/s landing servo gain, N force that freezes it
V_REV = 0.05 * 2 * np.pi * FREQ * AMP                           # m/s: velocity hysteresis for a reversal, 5 % of the peak speed


def waypoints(m, q):
    """Base-frame foot positions of the plan: planted feet F0, shifted feet Fs, wave centre, first wave point."""
    L = legs(m)
    F0 = np.array([Li.fk(q[3 * i:3 * i + 3]) for i, Li in enumerate(L)])
    disp = com_offset(m, q, LEG, margin=0.04)
    return F0, disp, LEGS.index(LEG)


def plan(m, d):
    """shift (T_SHIFT) -> raise (T_RAISE) -> wave (T_WAVE) -> lower (T_LOWER) -> shift back (T_BACK), all one Traj. The wave is
    y = y_c - A cos(2 pi f t): a sine moved a quarter period, so it starts and ends at rest at an extreme (a sine would start
    at 0.31 m/s and ask the joints for a velocity step)."""
    q = d.qpos[7:].copy()
    F0, disp, i = waypoints(m, q)
    s1 = ml.body_shift(m, q, [(disp, T_SHIFT)])
    Fs = F0 - disp                                                # base-frame feet while the body is shifted
    hi = Fs[i] + UP
    first = hi - [0.0, AMP, 0.0]
    up = foot_paths(m, s1.q[-1], {LEG: line(Fs[i], first)}, T_RAISE, stance=STANCE_UP)
    wave = foot_paths(m, up.q[-1], {LEG: parametric(lambda s: hi - np.outer(AMP * np.cos(2 * np.pi * N_CYCLES * s), [0, 1, 0]))},
                      T_WAVE, kind='linear', stance=STANCE_UP)
    down = foot_paths(m, wave.q[-1], {LEG: line(first, Fs[i])}, T_LOWER, stance=STANCE_UP)
    back = foot_paths(m, down.q[-1], {l: line(Fs[k], F0[k]) for k, l in enumerate(LEGS)}, T_BACK,
                      stance=(True,) * 4)
    return s1.then(up).then(wave).then(down).then(back)


class WorldLanding:
    """Controller factory: module 07 `joint_ct` tracking the plan, with FL anchored in the world from the start of the lowering.

    The plan is in the base frame, so a base that is 1 to 5 mm off its planned pose, or an FL that lags its reference by 5 mm, puts
    the foot down that far from where it was lifted. Three terms close that loop from encoders and the IMU attitude only:
    1. leg odometry (module 11): the base position in the world frame of the first sample is the mean over the three planted
       feet of (foot at the first sample - R fk(q)), R from the attitude;
    2. a world target: the plan's FL position plus w e, e = (FL position at the first sample) - (plan position now) in the world
       horizontal plane, w a quintic ramp 0 -> 1 over the lowering and 1 after it, through the shift back;
    3. an integral servo on the measured FL position, c' = KI (target - measured), active during the lowering until the foot
       carries F_TOUCH; it removes the steady lag of the joint loop. The IK of (plan + R^T (w e + c)), nearest branch, is the
       joint reference. The planned stance flags, velocities and accelerations are the plan's."""
    def __init__(self):
        self.q_cmd = None

    def done(self, m, d, info):
        """Settled at the reference the controller is tracking (same tol and speed as the lab's default, whose target is the plan)."""
        return bool(np.abs(d.qpos[7:] - self.q_cmd).max() < TOL and np.abs(d.qvel[6:]).max() < 0.5)

    def __call__(self, m, ref):
        Ls, i0, store = legs(m), LEGS.index(LEG), {}
        sl = slice(3 * i0, 3 * i0 + 3)
        planted = [k for k in range(4) if k != i0]
        t_l0 = T_SHIFT + T_RAISE + T_WAVE
        inner = ml.joint_ct(wn=20.0, zeta=1.0)(m, lambda d: ref2(d))

        def odo(d, R):
            q = d.qpos[7:]
            return np.mean([store['P'][k] - R @ Ls[k].fk(q[3 * k:3 * k + 3]) for k in planted], axis=0)

        def ref2(d):
            q, qd, qdd, st = ref(d)
            t = d.time - store['t0']
            dt, store['tp'] = d.time - store['tp'], d.time
            if t >= t_l0:
                R = quat_to_R(d.qpos[3:7])
                p = odo(d, R)
                f = Ls[i0].fk(q[sl])
                e = store['P'][i0] - (R @ f + p)
                e[2] = 0.0
                w = ml.scaling('quintic', min((t - t_l0) / T_LOWER, 1.0))[0]
                meas = R @ Ls[i0].fk(d.qpos[7:][sl]) + p
                if 'td' not in store and sim.foot_forces(m, d)[i0, 2] > F_TOUCH:
                    store['td'] = t                                       # touchdown: the servo stops and its offset is released
                if 'td' not in store:
                    store['c'] += KI * (w * e + (R @ f + p) - meas) * dt * (1.0, 1.0, 0.0)
                rel = 1.0 - ml.scaling('quintic', min((t - store['td']) / T_REL, 1.0))[0] if 'td' in store else 1.0
                sol = Ls[i0].ik_closed_form(f + R.T @ (w * e + rel * store['c']))
                q = q.copy()
                if len(sol):
                    q[sl] = sol[np.argmin(np.abs(sol - q[sl]).sum(1))]
            self.q_cmd = q
            return q, qd, qdd, st

        def ctrl(m, d):
            if not store:
                R0, q0 = quat_to_R(d.qpos[3:7]), d.qpos[7:]
                store.update(t0=d.time, tp=d.time, c=np.zeros(3), P=[R0 @ Ls[k].fk(q0[3 * k:3 * k + 3]) for k in range(4)])
            return inner(m, d)
        return ctrl


def windows():
    t0 = T_SHIFT + T_RAISE
    return t0, t0 + T_WAVE


class MarginMonitor:
    """Module 08 static margin of the true CoM against the planned stance feet, sampled every 5 steps from the run_skill monitor."""
    def __init__(self, m, traj):
        self.T, self.idx, self.traj, self.n, self.t, self.v = Tree(m), sim.index(m), traj, 0, [], []

    def __call__(self, m, d, name, t):
        self.n += 1
        if self.n % 5:
            return None
        st = self.traj.stance_at(t)
        P = d.geom_xpos[self.idx.feet][st][:, :2]
        self.t.append(t); self.v.append(B.margin(B.com(self.T, d.qpos.copy()), B.hull(P)) if st.sum() >= 3 else np.nan)
        return None


def reversals(t, y):
    """Times (and indices) where the lateral velocity changes sign through +-V_REV (hysteresis): the turning points."""
    v = np.gradient(y, t)
    sign, idx = 0, []
    for k, x in enumerate(v):
        s = 1 if x > V_REV else -1 if x < -V_REV else 0
        if s and sign and s != sign:
            idx.append(k)
        if s:
            sign = s
    return np.array(idx, int)


def wave_measures(m, lg):
    """Cycles, amplitude error and frequency error of the measured wave: the FL foot in the base frame from the encoders
    (module 04 forward kinematics), inside the planned wave window, turning points from the velocity zero crossings."""
    t0, t1 = windows()
    k = (lg['t'] >= t0) & (lg['t'] <= t1)
    t = lg['t'][k]
    y = np.array([legs(m)[0].fk(q[:3])[1] for q in lg['q'][k][:, :3]])
    r = reversals(t, y)
    cut = np.r_[0, r, len(t) - 1]
    amp = np.array([(y[a:b + 1].max() - y[a:b + 1].min()) / 2 for a, b in zip(cut[:-1], cut[1:])])
    cycles = (len(r) + 1) / 2
    f = 0.5 * (len(r) - 1) / (t[r[-1]] - t[r[0]]) if len(r) > 1 else 0.0
    return dict(wave_cycles=float(cycles), wave_amplitude_error_m=float(np.abs(amp - AMP).max()),
                wave_frequency_error_hz=float(abs(f - FREQ)), wave_frequency_hz=float(f), half_swing_amplitude_m=amp.tolist(),
                reversal_times_s=t[r].tolist()), (t, y)


def run_measures(m, r, mon, traj):
    """All PB09 quantities of one run from its log."""
    lg, mt = r['log'], r['metrics']
    w, _ = wave_measures(m, lg)
    up = lg['running'] & ~lg['stance'][:, 0]
    i0 = LEGS.index(LEG)
    clear = np.array([traj._at(traj.feet, x)[i0, 2] for x in lg['tau_ref']]) - traj.feet[0, i0, 2]   # planned height above the planted foot
    lifted = up & (clear >= CLEAR_M)                  # the load hand-off in the first millimetres is reported separately
    qd_max = ml.Limits.from_model(m).qd_max
    i = LEGS.index(LEG)
    xy = lg['foot_xy'].reshape(-1, 4, 2)[:, i]
    w.update(lifted_foot_max_Fz_N=float(lg['Fz'][lifted, i].max()), liftoff_peak_Fz_N=float(lg['Fz'][up, i].max()),
             stance_foot_min_Fz_N=float(np.delete(lg['Fz'][up], i, axis=1).min()),
             min_com_margin_m=float(np.nanmin(mon.v)),
             peak_joint_speed_frac=float((np.abs(lg['dq']) / qd_max).max()),
             place_error_m=float(np.linalg.norm(xy[-1] - xy[0])),
             total_s=float(mt['completion_s']) if mt['completion_s'] is not None else float('nan'))
    return w


def figure(runs, extra, path):
    fig, ax = plt.subplots(1, 4, figsize=(15, 3.4))
    t0, t1 = windows()
    for r, (w, tr) in zip(runs, extra):
        lg = r['log']
        t, y = tr
        ax[0].plot(t - t0, (y - y.mean()) * 1e3, color=fs.C['gt'], lw=0.8)
        ax[1].plot(lg['t'], lg['Fz'][:, 0], color=fs.C['gt'], lw=0.6)
        ax[2].plot(lg['t'], np.delete(lg['Fz'], 0, axis=1).min(1), color=fs.C['est'], lw=0.6)
    ts = np.linspace(0, T_WAVE, 400)
    ax[0].plot(ts, -AMP * 1e3 * np.cos(2 * np.pi * FREQ * ts), color=fs.C['plan'], ls='--', lw=1.0, label='plan')
    ax[0].set(xlabel='time in the wave (s)', ylabel='FL foot y minus centre (mm)', title=f'{len(runs)} seeds'); ax[0].legend(loc='upper right')
    ax[1].axhline(3.0, color=fs.C['bad'], lw=0.8, ls=':'); ax[1].axvspan(T_SHIFT, T_SHIFT + T_RAISE + T_WAVE + T_LOWER, color=fs.C['plan'], alpha=0.12)
    ax[1].set(xlabel='time (s)', ylabel='FL foot Fz (N)', title='lifted foot force (limit 3 N)')
    ax[2].axhline(12.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[2].set(xlabel='time (s)', ylabel='weakest stance foot Fz (N)', title='stance feet (limit 12 N)')
    keys = [('foot_rms_error_m', 0.008), ('wave_amplitude_error_m', 0.008), ('wave_frequency_error_hz', 0.05), ('peak_torque_frac', 0.6),
            ('peak_joint_speed_frac', 0.5), ('place_error_m', 0.005), ('lifted_foot_max_Fz_N', 3.0)]
    for j, (k, thr) in enumerate(keys):
        v = np.array([(r['metrics'].get(k) if k in r['metrics'] else w[k]) for r, (w, _) in zip(runs, extra)]) / thr
        ax[3].scatter(np.full(len(v), j) + np.linspace(-0.15, 0.15, len(v)), v, s=12, color=[fs.C['good'] if x <= 1 else fs.C['bad'] for x in v])
    ax[3].axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[3].set_xticks(range(len(keys)), ['foot RMS', 'amplitude', 'frequency', 'torque', 'joint speed', 'placement', 'lifted Fz'], rotation=25)
    ax[3].set(ylabel='value / threshold', title='per seed, 1 = threshold', ylim=(0, 1.3))
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry = args.entry
    lander = WorldLanding()
    skill = ml.Skill('wave_front_left', plan, lander, precondition=ml.standing, safety=ml.Safety(), timeout=1.0, tol=TOL,
                     done=lander.done)
    seeds = entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_wave.mp4'
    runs, extra, per_seed = [], [], []
    info = None
    for s in seeds:
        m, d, cond = ml.perturbed_start(s, entry['conditions'])
        traj = plan(m, d)
        if info is None:
            rep = ml.check(m, d, traj)
            info = dict(ok=rep['ok'], worst=rep['worst'], failures=rep['failures'])
        mon = MarginMonitor(m, traj)
        rec = sim.Recorder(m, video, width=960, height=540, distance=1.6, azimuth=125, elevation=-12, contacts=True) \
            if args.video and s == seeds[0] else None
        r = ml.run_skill(m, d, skill, rec, mon)
        if rec is not None:
            r['video'] = rec.close(); r['still'] = rec.still(d, video.with_suffix('.png')); rec.__exit__()
        r['condition'] = cond
        w = run_measures(m, r, mon, traj) if 'metrics' in r else {}
        _, tr = wave_measures(m, r['log'])
        runs.append(r); extra.append((w, tr))
        per_seed.append(dict(seed=cond['seed'], friction_scale=cond['friction_scale'], payload_kg=cond['payload_kg'],
                             status=r['status'], reason=r['reason'], metrics=r.get('metrics'), wave=w))
    ok = [r for r in runs if 'metrics' in r]
    measured = dict(success_rate=float(np.mean([r['status'] == 'success' for r in runs])),
                    n_falls=int(sum(r['metrics']['fell'] for r in ok)), n_seeds=len(runs))
    for k in ('foot_rms_error_m', 'peak_torque_frac'):
        measured[k] = float(max(r['metrics'][k] for r in ok))
    ws = [e[0] for e in extra if e[0]]
    for k in ('wave_amplitude_error_m', 'wave_frequency_error_hz', 'lifted_foot_max_Fz_N', 'peak_joint_speed_frac', 'place_error_m',
              'total_s'):
        measured[k] = float(max(w[k] for w in ws))
    for k in ('stance_foot_min_Fz_N', 'min_com_margin_m'):
        measured[k] = float(min(w[k] for w in ws))
    cyc = [w['wave_cycles'] for w in ws]
    measured['wave_cycles'] = float(cyc[0]) if len(set(cyc)) == 1 else float(max(cyc, key=lambda c: abs(c - N_CYCLES)))
    name = f'{args.id}_wave' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, extra, args.figures / name)
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=None, feasibility=info)
