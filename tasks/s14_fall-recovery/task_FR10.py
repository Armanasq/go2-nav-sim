"""FR10 recover from a back-down posture (self-righting): the Go2 lies on its back, limp, and must stand up again.

run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec'}; called by run.py (motionlab.stage_main). One skill, three stages,
driven by the IMU (module 06 sensors: gyro and accelerometer at site imu) and a clock:
  HALF   one keyframe move (motionlab.keyframes, quintic) to the half-turn posture KF, joint PD at 100 N m/rad: the two legs on
         the right of the body (FR, RR) reach past the body edge to the floor and push that side up, the two on the left (FL, RL)
         fold in; the body rolls about its left edge from lying on the back to lying on its side.
  WAIT   hold KF until the accelerometer says one side is down (|a_y| / |a| above cos 40 deg) and the gyro says still (sensed).
  SIDE   the sign of a_y picks the skill: FR08 (left side down, a_y < 0) or FR09 (right side down, a_y > 0). Their controllers run
         unchanged from here on (roll to belly down, lie, stand).
Nothing here reads ground truth to decide anything; truth (base height, tilt, foot forces, joint ranges) is used for the done test
and the measured values only. If the IMU does not see a side within WAIT_MAX_S the skill reports 'half turn failed' and holds still."""
import importlib.util
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'skills'))
sys.path.insert(0, str(HERE))
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import scenes as S  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402


def _load(name):
    sp = importlib.util.spec_from_file_location(f'fr10_ref_{name}', HERE / f'task_{name}.py')
    mod = importlib.util.module_from_spec(sp); sp.loader.exec_module(mod)
    return mod


F8 = _load('FR08')                                          # constants and helpers of the side skill (read only)
import FR10_side as SIDE  # noqa: E402

MEASURED = {
    "success_rate": "fraction of seeds whose skill returned status success and whose true posture is standing at the end",
    "final_height_m": "base height at the end of the run, worst seed, m (minimum over seeds)",
    "final_tilt_deg": "true tilt at the end, degrees (maximum over seeds)",
    "final_min_foot_force_N": "smallest of the four vertical foot forces at the end, N (minimum over seeds)",
    "final_speed_ms": "base speed at the end, m/s (maximum over seeds)",
    "recovery_s": "time from the start of the skill to the first instant the standing predicate holds for 1 s (maximum over seeds)",
    "max_joint_speed_frac": "largest |dq| / QD_MAX over the run and joints, maximum over seeds",
    "n_joint_limit_violations": "samples in which a joint is within 0.01 rad of its range limit, summed over seeds",
    "start_all_inverted": "true tilt above 135 deg at the start of every seed"
}

# ---- the skill's data ----------------------------------------------------------------------------------------------------------

A_LEFT = (0.27, 0.55, -2.53)       # (hip, thigh, calf) of the legs on the left (FL, RL): folded, hip a little out
B_RIGHT = (-0.97, 2.67, -1.05)     # and of the legs on the right (FR, RR): hip out to the limit side, thigh past the vertical, so the feet reach the floor
KF = np.tile(np.r_[A_LEFT, B_RIGHT], 2)
T_HALF = 0.7                       # s for the move to KF
KP, KD = F8.KP_ROLL, F8.KD_ROLL
SIDE_COS, STILL_W = np.cos(np.radians(40.0)), 1.0   # |a_y| / |a| above this and |gyro| below this rad/s: lying on a side
WAIT_MAX_S = 2.0                   # s after KF is reached in which a side must be seen
T_MAX = T_HALF + WAIT_MAX_S + F8.T_MAX
INVERTED_COS = np.cos(np.radians(45.0))             # precondition: a_z / |a| below minus this
SAFETY = dict(max_tilt_deg=181.0, min_base_height=0.0, body_ground=False, max_speed_frac=1.0)
SPEC = dict(name='recover_back', kind='fr10', keyframes=dict(A_left=list(A_LEFT), B_right=list(B_RIGHT), T=T_HALF),
            gains=dict(half=[KP, KD]), wait_max_s=WAIT_MAX_S, hands_over_to=['FR10_side (FR08 keyframes, calf margin)', 'mirror (FR09)'],
            precondition='lying on the back (accelerometer z)', safety=SAFETY, t_max=T_MAX)
LOWER = dict(f1=(0.113, 3.193, -2.60), f2=(-0.444, 3.342, -2.225))   # FR08's roll keyframes with the calf of f1 moved 0.12 rad off its stop
UPPER = dict(f1=(-0.707, 2.368, -1.979), f2=(0.449, 3.347, -1.285))
Q_LIE = np.tile([0.0, 1.35, -2.45], 4)                                 # lying posture with the calf 0.27 rad off its stop
LIMIT_MARGIN = 0.01                # rad, for n_joint_limit_violations


def lying_inverted(m, d):
    """Precondition from the IMU at rest: body +z pointing down gives a_z = -g; accept a_z / |a| below -cos 45 deg, base still."""
    _, a = F8.imu(m, d)
    n = np.linalg.norm(a)
    v, w = sim.base_velocity(d)
    if np.linalg.norm(v) > 0.05 or np.linalg.norm(w) > 0.5:
        return False, 'base moving'
    if n < 1.0 or a[2] / n > -INVERTED_COS:
        return False, f'not lying on the back (a_z/|a| = {a[2] / max(n, 1e-9):+.2f})'
    return True, ''


def make_skill(spec=SPEC):
    """A fresh Skill (the state machine is per run). Returns (skill, st); st['phase_log'] is [(t, phase)], st['side'] the hand-over."""
    st = dict(phase_log=[], t_stand_ok=None, reason='', side=None, a_y=None)
    st8, st9 = dict(phase_log=[], reason=''), dict(phase_log=[], reason='')

    def controller(m, ref):
        c8 = SIDE.make_ctrl_factory(LOWER, UPPER, Q_LIE, False, st8)(m, None)
        c9 = SIDE.make_ctrl_factory(LOWER, UPPER, Q_LIE, True, st9)(m, None)
        S_ = dict(t0=None, phase='HALF', t_ph=0.0, half=None, hold=None, seen=0)

        def go(phase, d):
            S_['phase'], S_['t_ph'] = phase, d.time
            st['phase_log'].append((float(d.time - S_['t0']), phase))

        def ctrl(m, d):
            if S_['t0'] is None:
                S_['t0'] = S_['t_ph'] = d.time
                S_['half'] = ml.keyframes(d.qpos[7:].copy(), [(KF, T_HALF)], None, 'quintic', stance=(False,) * 4)
                st['phase_log'].append((0.0, 'HALF'))
            ph, tp = S_['phase'], d.time - S_['t_ph']
            if ph == 'HALF':
                q, qd, _ = S_['half'](min(tp, S_['half'].duration))
                if tp >= S_['half'].duration:
                    go('WAIT', d)
                return F8._pd(d, q, qd, KP, KD)
            if ph == 'WAIT':
                gyro, acc = F8.imu(m, d)
                r = acc[1] / max(np.linalg.norm(acc), 1e-9)
                if abs(r) > SIDE_COS and np.linalg.norm(gyro) < STILL_W:
                    st['side'], st['a_y'] = ('left' if r < 0 else 'right'), float(r)
                    go('SIDE_' + st['side'].upper(), d)
                elif tp > WAIT_MAX_S:
                    st['reason'] = 'half turn failed: no side-lying posture seen by the IMU'
                    S_['hold'] = d.qpos[7:].copy(); go('FAILED', d)
                else:
                    return F8._pd(d, S_['half'].q[-1], np.zeros(12), KP, KD)
            if S_['phase'] == 'FAILED':
                return F8._pd(d, S_['hold'], np.zeros(12), F8.KP, F8.KD)
            side = c8 if S_['phase'] == 'SIDE_LEFT' else c9
            sub = st8 if S_['phase'] == 'SIDE_LEFT' else st9
            tau = side(m, d)
            for tt, name in sub['phase_log'][S_['seen']:]:        # the side skill's own phases (ROLL, WAIT, LIE, STAND), on this clock
                st['phase_log'].append((float(d.time - S_['t0']), name))
            S_['seen'] = len(sub['phase_log'])
            return tau

        return ctrl

    def done(m, d, info):
        if F8.standing_true(m, d):
            st['t_stand_ok'] = d.time if st['t_stand_ok'] is None else st['t_stand_ok']
            return d.time - st['t_stand_ok'] >= F8.T_HOLD
        st['t_stand_ok'] = None
        return False

    skill = ml.Skill(spec['name'], None, controller, lying_inverted, done=done, safety=ml.Safety(**spec['safety']),
                     duration=T_MAX, timeout=0.0)
    return skill, st


# ---- run one start --------------------------------------------------------------------------------------------------------------

def one(seed, conditions=None, rec_factory=None):
    """Skill on fallen(seed, 'inverted'). Returns dict(status, reason, condition, metrics, phases, log)."""
    m, d, cond = S.fallen(seed, 'inverted', conditions)
    start_tilt = S.true_tilt_deg(d)
    skill, st = make_skill()
    rec = rec_factory(m, st) if rec_factory else None
    x0, y0 = d.qpos[:2].copy()
    r = ml.run_skill(m, d, skill, rec, feasibility=False)
    if 'log' not in r:
        return dict(status=r['status'], reason=r['reason'], condition=cond, metrics=None, phases=[])
    lg = r['log']
    lim = ml.feasibility.Limits.from_model(m)
    lo, hi = S._limits(m)
    lg['tau_frac'] = (np.abs(lg['tau']) / lim.tau_max).max(axis=1)
    lg['limit_margin'] = np.minimum(lg['q'] - lo, hi - lg['q']).min(axis=1)
    ok_m = lg['limit_margin'] >= LIMIT_MARGIN                # a limp joint can start on its stop (the drop clips the joint offsets to the
    k_clear = int(np.argmax(ok_m)) if ok_m.any() else len(ok_m)   # range): the count starts when the start posture has cleared every stop
    t_side = next((tt for tt, p in st['phase_log'] if p.startswith('SIDE')), None)
    mt = dict(
        recovery_s=r['metrics']['completion_s'],
        side_s=t_side, side=st['side'], side_a_y=st['a_y'], start_tilt_deg=start_tilt,
        final_height_m=float(lg['base'][-1, 2]),
        final_tilt_deg=float(lg['tilt'][-1]),
        final_min_foot_force_N=float(lg['Fz'][-1].min()),
        final_speed_ms=float(np.linalg.norm(d.qvel[:3])),
        max_joint_speed_frac=float((np.abs(lg['dq']) / lim.qd_max).max()),
        n_joint_limit_violations=int((~ok_m[k_clear:]).sum()), n_start_on_stop_samples=int(k_clear),
        min_limit_margin_rad=float(lg['limit_margin'].min()),
        peak_torque_frac=float((np.abs(lg['tau']) / lim.tau_max).max()),
        drift_m=float(np.hypot(*(lg['base'][:, :2] - np.array([x0, y0])).T).max()),
        energy_J=r['metrics']['energy_J'], max_tilt_deg=float(lg['tilt'].max()))
    return dict(status=r['status'], reason=r['reason'] or st['reason'], condition=cond, metrics=mt, phases=st['phase_log'], log=lg)


# ---- figure and video -----------------------------------------------------------------------------------------------------------

def figure(rows, seeds, path):
    """Three panels, one line per seed: trunk tilt from upright, base height, and the smallest distance of any joint to its range
    limit; the phase boundaries of the first seed are marked."""
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    ph = next((r['phases'] for r in rows if r['phases']), [])
    for i, (s, r) in enumerate(zip(seeds, rows)):
        if 'log' not in r:
            continue
        lg = r['log']; t = lg['t'] - lg['t'][0]; c = fs.cycle(i) if hasattr(fs, 'cycle') else None
        kw = dict(lw=0.8, alpha=0.85, **({'color': c} if c else {}))
        ax[0].plot(t, lg['tilt'], label=f'seed {s}' if i < 3 else None, **kw)
        ax[1].plot(t, lg['base'][:, 2], **kw)
        ax[2].plot(t, lg['limit_margin'], **kw)
    for a in ax:
        for tt, name in ph[1:]:
            a.axvline(tt, color=fs.C['gt'], lw=0.6, ls=':')
    ends = [tt for tt, _ in ph[1:]] + [float('inf')]
    for (tt, name), te in zip(ph, ends):
        if te - tt > 0.12:
            ax[0].text(tt + 0.04, 0.97, name.replace('SIDE_', 'SIDE ').replace('_', ' '), fontsize=6, color=fs.C['gt'], va='top',
                       rotation=90, transform=ax[0].get_xaxis_transform())
    ax[0].axhline(135.0, color=fs.C['bad'], lw=0.8, ls='--'); ax[0].axhline(5.0, color=fs.C['bad'], lw=0.8, ls='--')
    ax[0].set(xlabel='time (s)', ylabel='trunk tilt (deg)', title='tilt from upright (dashed: 135 and 5 deg)')
    ax[0].legend(loc='center right', fontsize=7)
    ax[1].axhline(0.27, color=fs.C['bad'], lw=0.8, ls='--')
    ax[1].set(xlabel='time (s)', ylabel='base height (m)', title='height (dashed: 0.27 m)')
    ax[2].axhline(LIMIT_MARGIN, color=fs.C['bad'], lw=0.8, ls='--')
    ax[2].set(xlabel='time (s)', ylabel='smallest joint range margin (rad)', title='distance to the nearest joint limit (dashed: 0.01 rad)')
    fs.save(fig, path)


def video(seed, conditions, mp4, frames_png):
    """Re-run `seed` with a recorder: a bar shows the phase. Also saves a 6-frame strip as frames_png."""
    from PIL import Image, ImageDraw
    snap_t = (0.0, 0.35, 0.8, 1.6, 3.0, 5.5)
    box = dict(frames=[], t0=None)

    class Banner(sim.Recorder):
        def __init__(self, m, st, **kw):
            super().__init__(m, mp4, **kw); self.st = st

        def render(self, d):
            img = super().render(d)
            if img is None:
                return img
            t = d.time - box['t0']
            name = next((p for tt, p in reversed(self.st['phase_log']) if tt <= t + 1e-9), 'HALF')
            im = Image.fromarray(img); dr = ImageDraw.Draw(im); dr.rectangle([0, 0, im.width, 34], fill=(60, 70, 90))
            dr.text((10, 9), f't = {t:4.2f} s   {name}', fill=(255, 255, 255))
            return np.asarray(im)

        def __call__(self, m, d):
            if box['t0'] is None:
                box['t0'] = d.time
            t = d.time - box['t0']
            if len(box['frames']) < len(snap_t) and t + 1e-9 >= snap_t[len(box['frames'])]:
                box['frames'].append(self.render(d))
            return super().__call__(m, d)
    holder = {}

    def factory(m, st):
        holder['rec'] = Banner(m, st, width=960, height=540, fps=30, distance=1.7, azimuth=135.0, elevation=-18.0); return holder['rec']
    r = one(seed, conditions, rec_factory=factory)
    holder['rec'].close(); holder['rec'].__exit__()
    if len(box['frames']) == len(snap_t):
        strip = np.concatenate([np.asarray(Image.fromarray(f).resize((320, 180))) for f in box['frames']], axis=1)
        Image.fromarray(strip).save(frames_png, optimize=True)
    return r


# ---- stage entry point ----------------------------------------------------------------------------------------------------------

def run(args):
    """Worst seed of the split: success = run_skill 'success' and the true posture is standing at the end."""
    entry = args.entry; seeds = entry[f'{args.split}_seeds']
    rows = [one(s, entry.get('conditions')) for s in seeds]
    nan = float('nan')
    for s, r in zip(seeds, rows):
        mt = r['metrics'] or {}
        print(f"  seed {s} {r['status']:8s} side {mt.get('side')} at {mt.get('side_s') if mt.get('side_s') is not None else nan:.2f} s"
              f"  recovery {mt.get('recovery_s') if mt.get('recovery_s') is not None else nan:.2f} s"
              f"  height {mt.get('final_height_m', nan):.3f} m  margin {mt.get('min_limit_margin_rad', nan):.3f} rad"
              f"  friction {r['condition']['friction_scale']:.2f}  payload {r['condition']['payload_kg']:.2f} kg  {r['reason']}", flush=True)
    good = [r for r in rows if r['metrics'] and r['status'] == 'success' and r['metrics']['final_height_m'] >= S.STAND_Z
            and r['metrics']['final_tilt_deg'] <= S.STAND_TILT_DEG]
    allm = [r['metrics'] for r in rows if r['metrics']]
    mt = [r['metrics'] for r in good]
    worst = lambda ms, k, f=max: float(f(x[k] for x in ms)) if ms else (float('inf') if f is max else float('-inf'))   # noqa: E731
    measured = dict(success_rate=len(good) / len(rows), recovery_s=worst(mt, 'recovery_s'),
                    final_height_m=worst(allm, 'final_height_m', min), final_tilt_deg=worst(allm, 'final_tilt_deg'),
                    final_min_foot_force_N=worst(allm, 'final_min_foot_force_N', min), final_speed_ms=worst(allm, 'final_speed_ms'),
                    max_joint_speed_frac=worst(allm, 'max_joint_speed_frac'),
                    n_joint_limit_violations=int(sum(x['n_joint_limit_violations'] for x in allm)),
                    start_all_inverted=bool(len(allm) == len(rows) and all(x['start_tilt_deg'] > 135.0 for x in allm)))
    if len(good) < len(rows):                                # a failed seed has no recovery time: the check must fail, not skip it
        measured['recovery_s'] = float('inf')
    per_seed = [dict(seed=int(s), status=r['status'], reason=r['reason'], metrics=r['metrics'], phases=r['phases'],
                     friction_scale=r['condition']['friction_scale'], payload_kg=r['condition']['payload_kg'],
                     attempts=r['condition']['attempts']) for s, r in zip(seeds, rows)]
    tag = 'FR10_recover_back' + ('' if args.split == 'heldout' else '_tuning')
    pathlib.Path(args.figures).mkdir(exist_ok=True, parents=True)
    figure(rows, seeds, pathlib.Path(args.figures) / tag)
    outputs = [f'figures/{tag}.png', f'figures/{tag}.svg']
    if args.video:
        mp4, strip = pathlib.Path(args.media) / f'{tag}.mp4', pathlib.Path(args.figures) / f'{tag}_frames.png'
        try:
            video(seeds[0], entry.get('conditions'), mp4, strip)
            outputs += [f'media/{tag}.mp4'] + ([f'figures/{tag}_frames.png'] if strip.exists() else [])
        except Exception as e:                              # a render failure must not lose the measured numbers
            print(f'  video failed: {type(e).__name__}: {e}', flush=True)
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=SPEC)
