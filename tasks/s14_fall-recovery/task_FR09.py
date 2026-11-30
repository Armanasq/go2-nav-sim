"""FR09 recover from the right side: the FR08 skill passed through motionlab.mirror.

The roll is FR08's two keyframes, planned for the left-side start that is the mirror image of the measured one and then reflected
with ml.mirror (legs swap sides, hip angles change sign, thigh and calf keep theirs). Everything after the roll (belly down is
left-right symmetric: Q_LIE, Q_STAND, the IMU test, the gains) is FR08's. The skill reads only the IMU and the clock; truth is
used for the done test and the measured values. The left run on the same seed is made here with FR08's own `one`, so
mirror_time_diff_s compares the two skills on identical payload, friction and joint-offset draws.

run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec'}; MEASURED below names every key."""
import importlib.util
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import scenes as S  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

_sp = importlib.util.spec_from_file_location('fr08_ref', HERE / 'task_FR08.py')
F8 = importlib.util.module_from_spec(_sp); _sp.loader.exec_module(F8)       # the skill being mirrored (read only)

MEASURED = {
    "success_rate": "fraction of seeds whose skill returned status success and whose true posture is standing at the end",
    "final_height_m": "base height at the end of the run, worst seed, m (minimum over seeds)",
    "final_tilt_deg": "true tilt at the end, degrees (maximum over seeds)",
    "final_min_foot_force_N": "smallest of the four vertical foot forces at the end, N (minimum over seeds)",
    "final_speed_ms": "base speed at the end, m/s (maximum over seeds)",
    "recovery_s": "time from the start of the skill to the first instant the standing predicate holds for 1 s (maximum over seeds)",
    "max_joint_speed_frac": "largest |dq| / QD_MAX over the run and joints, maximum over seeds",
    "drift_m": "largest horizontal base displacement from the start, m (maximum over seeds)",
    "mirror_time_diff_s": "|mean recovery time on the right side - mean recovery time on the left side| over the same seeds, s"
}

SIGN = np.tile([-1.0, 1.0, 1.0], 4)
COLS = (3 * ml.trajectory.SWAP[:, None] + np.arange(3)).ravel()
SPEC = dict(name='recover_right', kind='fr09', mirror_of='recover_left', keyframes=F8.SPEC['keyframes'], gains=F8.SPEC['gains'],
            t_lie=F8.T_LIE, t_stand=F8.T_STAND, precondition='lying on the right side (accelerometer y)',
            safety=F8.SAFETY, t_max=F8.T_MAX)


def mirror_q(q):
    """The joint vector of the reflected robot: legs swap sides, hip angles change sign (same map as ml.mirror on a Traj)."""
    return np.asarray(q, float)[COLS] * SIGN


def lying_right(m, d):
    """IMU precondition: body +y pointing up (right side down) makes a_y = +g; accept a_y / |a| above cos 40 deg, base still."""
    _, a = F8.imu(m, d)
    n = np.linalg.norm(a)
    v, w = sim.base_velocity(d)
    if np.linalg.norm(v) > 0.05 or np.linalg.norm(w) > 0.5:
        return False, 'base moving'
    if n < 1.0 or a[1] / n < np.cos(np.radians(40)):
        return False, f'not lying on the right side (a_y/|a| = {a[1] / max(n, 1e-9):+.2f})'
    return True, ''


def roll_traj(q0):
    """The FR08 roll for a left-side start that mirrors q0, reflected back: ml.mirror(FR08 keyframes from mirror_q(q0))."""
    f1, f2 = (F8.frame(F8.LOWER[k], F8.UPPER[k]) for k in ('f1', 'f2'))
    left = ml.keyframes(mirror_q(q0), [(f1, F8.T_KEY[0]), (f2, F8.T_KEY[1])], None, 'quintic', stance=(False,) * 4)
    return ml.mirror(left)


def make_skill(spec=SPEC):
    """Same state machine as FR08.make_skill; the roll comes from roll_traj and the precondition is lying_right."""
    st = dict(phase_log=[], t_stand_ok=None, reason='')
    kp, kd = F8.KP, F8.KD

    def controller(m, ref):
        pdg = ml.joint_pdg(kp, kd)
        S_ = dict(t0=None, phase='ROLL', t_ph=0.0, roll=None, up=None, hold=None, t_up=0.0)

        def go(phase, d):
            S_['phase'], S_['t_ph'] = phase, d.time
            st['phase_log'].append((float(d.time - S_['t0']), phase))

        def ctrl(m, d):
            if S_['t0'] is None:
                S_['t0'] = S_['t_ph'] = d.time
                S_['roll'] = roll_traj(d.qpos[7:].copy())
                st['phase_log'].append((0.0, 'ROLL'))
            ph, tp = S_['phase'], d.time - S_['t_ph']
            gyro, acc = F8.imu(m, d)
            if ph == 'ROLL':
                q, qd, _ = S_['roll'](tp)
                if tp >= S_['roll'].t[-1]:
                    go('WAIT', d)
                return F8._pd(d, q, qd, F8.KP_ROLL, F8.KD_ROLL)
            if ph == 'WAIT':
                q = S_['roll'].q[-1]
                belly = acc[2] / max(np.linalg.norm(acc), 1e-9) > F8.BELLY_DOWN_COS and np.linalg.norm(gyro) < F8.STILL_W
                if belly:
                    q0 = d.qpos[7:].copy()
                    S_['up'] = ml.interpolate(q0, S.Q_LIE, F8.T_LIE).then(ml.interpolate(S.Q_LIE, sim.Q_STAND, F8.T_STAND))
                    S_['t_up'] = d.time
                    go('LIE', d)
                elif tp > F8.WAIT_MAX_S:
                    st['reason'] = 'roll failed: no belly-down posture seen by the IMU'
                    S_['hold'] = d.qpos[7:].copy(); go('FAILED', d)
                return F8._pd(d, q, np.zeros(12), F8.KP_ROLL, F8.KD_ROLL)
            if ph == 'FAILED':
                return F8._pd(d, S_['hold'], np.zeros(12), kp, kd)
            tu = d.time - S_['t_up']
            q, qd, qdd = S_['up'](tu)
            if ph == 'LIE' and tu >= F8.T_LIE:
                go('STAND', d)
            if ph == 'LIE':
                return F8._pd(d, q, qd, kp, kd)
            return pdg(m, lambda d: (q, qd, qdd, np.ones(4, bool)))(m, d)

        return ctrl

    def done(m, d, info):
        if F8.standing_true(m, d):
            st['t_stand_ok'] = d.time if st['t_stand_ok'] is None else st['t_stand_ok']
            return d.time - st['t_stand_ok'] >= F8.T_HOLD
        st['t_stand_ok'] = None
        return False

    skill = ml.Skill(spec['name'], None, controller, lying_right, done=done, safety=ml.Safety(**spec['safety']),
                     duration=F8.T_MAX, timeout=0.0)
    return skill, st


def one(seed, conditions=None, rec_factory=None):
    """Skill on fallen(seed, 'right'); same metrics as FR08.one."""
    m, d, cond = S.fallen(seed, 'right', conditions)
    skill, st = make_skill()
    rec = rec_factory(m, st) if rec_factory else None
    x0, y0 = d.qpos[:2].copy()
    r = ml.run_skill(m, d, skill, rec, feasibility=False)
    if 'log' not in r:
        return dict(status=r['status'], reason=r['reason'], condition=cond, metrics=None, phases=[])
    lg = r['log']; t = lg['t']
    lim = ml.feasibility.Limits.from_model(m)
    lg['tau_frac'] = (np.abs(lg['tau']) / lim.tau_max).max(axis=1)
    roll_t = next((tt for tt, p in st['phase_log'] if p == 'LIE'), None)
    mt = dict(
        recovery_s=r['metrics']['completion_s'], roll_s=roll_t,
        final_height_m=float(lg['base'][-1, 2]), final_tilt_deg=float(lg['tilt'][-1]),
        final_min_foot_force_N=float(lg['Fz'][-1].min()), final_speed_ms=float(np.linalg.norm(d.qvel[:3])),
        max_joint_speed_frac=float((np.abs(lg['dq']) / lim.qd_max).max()),
        peak_torque_frac=float((np.abs(lg['tau']) / lim.tau_max).max()),
        drift_m=float(np.hypot(*(lg['base'][:, :2] - np.array([x0, y0])).T).max()),
        energy_J=r['metrics']['energy_J'], max_tilt_deg=float(lg['tilt'].max()))
    return dict(status=r['status'], reason=r['reason'] or st['reason'], condition=cond, metrics=mt, phases=st['phase_log'], log=lg)


# ---- figure and video -----------------------------------------------------------------------------------------------------------

def figure(right, left, seeds, path):
    """Left: base height, one line per seed, right side solid and left side dashed; middle: recovery time per seed, both sides;
    right: the lateral tilt (angle of the body y axis from horizontal) of the right-side runs through the roll."""
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    for i, (s, r, l) in enumerate(zip(seeds, right, left)):
        c = fs.cycle(i) if hasattr(fs, 'cycle') else None
        kw = dict(lw=0.9, **({'color': c} if c else {}))
        for row, ls in ((r, '-'), (l, '--')):
            if 'log' in row:
                lg = row['log']; t = lg['t'] - lg['t'][0]
                ax[0].plot(t, lg['base'][:, 2], ls=ls, label=f'seed {s}' if ls == '-' and i < 4 else None, **kw)
        if 'log' in r:
            lg = r['log']; ax[2].plot(lg['t'] - lg['t'][0], lg['tilt'], **kw)
    ax[0].axhline(0.27, color=fs.C['bad'], lw=0.8, ls=':')
    ax[0].set(xlabel='time (s)', ylabel='base height (m)', title='height: right solid, left dashed')
    ax[0].legend(fontsize=7, loc='lower right')
    x = np.arange(len(seeds)); w = 0.38
    tr = [r['metrics']['recovery_s'] if r['metrics'] else np.nan for r in right]
    tl = [l['metrics']['recovery_s'] if l['metrics'] else np.nan for l in left]
    ax[1].bar(x - w / 2, tl, w, label='left (FR08)', color=fs.C['gt'] if 'gt' in fs.C else None)
    ax[1].bar(x + w / 2, tr, w, label='right (FR09)')
    ax[1].set(xticks=x, xticklabels=[str(s) for s in seeds], xlabel='seed', ylabel='recovery time (s)',
              title=f'mean left {np.nanmean(tl):.2f} s, right {np.nanmean(tr):.2f} s')
    ax[1].set_ylim(0, 5.6); ax[1].legend(fontsize=7, ncol=2, loc='upper center')
    ax[2].axhline(5.0, color=fs.C['bad'], lw=0.8, ls='--')
    ax[2].set(xlabel='time (s)', ylabel='trunk tilt (deg)', title='right side: tilt from upright')
    fs.save(fig, path)


def video(seed, conditions, mp4, frames_png):
    """Re-run `seed` on the right side with a recorder and a phase banner; also a 5-frame strip."""
    from PIL import Image, ImageDraw
    snap_t = (0.0, 0.7, 1.4, 2.2, 3.4)
    box = dict(frames=[], t0=None)

    class Banner(sim.Recorder):
        def __init__(self, m, st, **kw):
            super().__init__(m, mp4, **kw); self.st = st

        def render(self, d):
            img = super().render(d)
            if img is None:
                return img
            t = d.time - box['t0']
            name = next((p for tt, p in reversed(self.st['phase_log']) if tt <= t + 1e-9), 'ROLL')
            im = Image.fromarray(img); dr = ImageDraw.Draw(im); dr.rectangle([0, 0, im.width, 34], fill=(60, 70, 90))
            dr.text((10, 9), f'right side   t = {t:4.2f} s   {name}', fill=(255, 255, 255))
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
        holder['rec'] = Banner(m, st, width=960, height=540, fps=30, distance=1.7, azimuth=45.0, elevation=-18.0); return holder['rec']
    r = one(seed, conditions, rec_factory=factory)
    holder['rec'].close(); holder['rec'].__exit__()
    if len(box['frames']) == len(snap_t):
        strip = np.concatenate([np.asarray(Image.fromarray(f).resize((384, 216))) for f in box['frames']], axis=1)
        Image.fromarray(strip).save(frames_png, optimize=True)
    return r


# ---- stage entry point ----------------------------------------------------------------------------------------------------------

def run(args):
    """Worst seed of the split on the right side; mirror_time_diff_s against FR08's skill on the same seeds (run here)."""
    entry = args.entry; seeds = entry[f'{args.split}_seeds']; cond = entry.get('conditions')
    right = [one(s, cond) for s in seeds]
    left = [F8.one(s, cond) for s in seeds]
    for s, r, l in zip(seeds, right, left):
        mr, ml_ = r['metrics'] or {}, l['metrics'] or {}
        print(f"  seed {s} right {r['status']:8s} {mr.get('recovery_s', float('nan')):.2f} s  left {l['status']:8s} "
              f"{ml_.get('recovery_s', float('nan')):.2f} s  height {mr.get('final_height_m', float('nan')):.3f} m  "
              f"drift {mr.get('drift_m', float('nan')):.3f} m  friction {r['condition']['friction_scale']:.2f}  "
              f"payload {r['condition']['payload_kg']:.2f} kg", flush=True)
    ok = [r for r in right if r['metrics'] and r['status'] == 'success']
    mt = [r['metrics'] for r in ok]
    worst = lambda k, f=max: float(f(x[k] for x in mt)) if mt else (float('inf') if f is max else float('-inf'))   # noqa: E731
    tr = [r['metrics']['recovery_s'] for r in ok]
    tl = [l['metrics']['recovery_s'] for l in left if l['metrics'] and l['status'] == 'success']
    diff = float(abs(np.mean(tr) - np.mean(tl))) if tr and tl else float('inf')
    measured = dict(success_rate=len(ok) / len(right), final_height_m=worst('final_height_m', min),
                    final_tilt_deg=worst('final_tilt_deg'), final_min_foot_force_N=worst('final_min_foot_force_N', min),
                    final_speed_ms=worst('final_speed_ms'), recovery_s=worst('recovery_s'),
                    max_joint_speed_frac=worst('max_joint_speed_frac'), drift_m=worst('drift_m'), mirror_time_diff_s=diff)
    per_seed = [dict(seed=int(s), status=r['status'], reason=r['reason'], metrics=r['metrics'], phases=r['phases'],
                     left_status=l['status'], left_recovery_s=(l['metrics'] or {}).get('recovery_s'),
                     friction_scale=r['condition']['friction_scale'], payload_kg=r['condition']['payload_kg'],
                     attempts=r['condition']['attempts']) for s, r, l in zip(seeds, right, left)]
    tag = 'FR09_recover_right' + ('' if args.split == 'heldout' else '_tuning')
    pathlib.Path(args.figures).mkdir(exist_ok=True, parents=True)
    figure(right, left, seeds, pathlib.Path(args.figures) / tag)
    outputs = [f'figures/{tag}.png', f'figures/{tag}.svg']
    if args.video:
        mp4, strip = pathlib.Path(args.media) / f'{tag}.mp4', pathlib.Path(args.figures) / f'{tag}_frames.png'
        try:
            video(seeds[0], cond, mp4, strip)
            outputs += [f'media/{tag}.mp4'] + ([f'figures/{tag}_frames.png'] if strip.exists() else [])
        except Exception as e:
            print(f'  video failed: {type(e).__name__}: {e}', flush=True)
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=None)
