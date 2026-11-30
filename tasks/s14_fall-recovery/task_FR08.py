"""FR08 recover from the left side: the Go2 lies on its left side, limp, and must stand up again.

run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec', ...}; called by run.py (motionlab.stage_main). One skill, four
phases, driven by the IMU (module 06 sensors: gyro and accelerometer at site imu) and a clock:
  ROLL   two keyframes, rest to rest (motionlab.keyframes, quintic), joint PD at 100 N m/rad: the two legs on the floor side
         reach back along the spine and push the back off the floor, the two upper legs swing over; the body goes belly down.
  WAIT   hold the last keyframe until the accelerometer says belly down and the gyro says still (no clock: sensed).
  LIE    quintic move to the folded posture S.Q_LIE (the posture a Go2 lies down in), PD.
  STAND  quintic move to the nominal stand sim.Q_STAND, module 07 'pdg' (PD plus the static torques that carry the weight of
         the planned stance feet), then hold; done when the true posture is standing for 1 s.
Nothing here reads ground truth to decide anything; truth (base height, tilt, foot forces) is used for the done test and the
measured values only. The roll phase is open loop: if the IMU does not see belly down within WAIT_MAX_S the skill reports
'roll failed' and holds still (FR12 detects obstructed recoveries)."""
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import scenes as S  # noqa: E402
from common import quat_to_R  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

# ---- the skill's data ----------------------------------------------------------------------------------------------------------

LOWER = dict(f1=(0.113, 3.193, -2.719), f2=(-0.444, 3.342, -2.225))      # (hip, thigh, calf) of the two legs on the floor side
UPPER = dict(f1=(-0.707, 2.368, -1.979), f2=(0.449, 3.347, -1.285))      # and of the two legs on the upper side
T_KEY = (0.7, 0.7)                  # s per keyframe move
KP_ROLL, KD_ROLL = 100.0, 3.0       # N m/rad, N m s/rad (the roll saturates the motors: gains are not what limits it)
KP, KD = 80.0, 2.5                  # LIE and STAND
T_LIE, T_STAND = 0.8, 1.5
BELLY_DOWN_COS, STILL_W = 0.9, 1.0  # accelerometer z / |a| above this and |gyro| below this rad/s: roll finished
WAIT_MAX_S = 1.5                    # s after the last keyframe in which belly down must be seen
T_MAX, T_HOLD = 8.0, 1.0            # s allowed in total; s standing before done
SAFETY = dict(max_tilt_deg=181.0, min_base_height=0.0, body_ground=False, max_speed_frac=1.0)
SPEC = dict(name='recover_left', kind='fr08', keyframes=dict(lower=LOWER, upper=UPPER, T=T_KEY),
            gains=dict(roll=[KP_ROLL, KD_ROLL], lie_stand=[KP, KD]), t_lie=T_LIE, t_stand=T_STAND,
            precondition='lying on the left side (accelerometer y)', safety=SAFETY, t_max=T_MAX)
PHASES = ('ROLL', 'WAIT', 'LIE', 'STAND')


def frame(low, up):
    """12 joint angles: the legs on the left (FL, RL) are the floor side, the legs on the right (FR, RR) the upper side."""
    return np.concatenate([low if i in (0, 2) else up for i in range(4)]).astype(float)


def imu(m, d):
    """(gyro (3,), accelerometer (3,)) from the model's sensors, body frame."""
    return d.sensordata[0:3].copy(), d.sensordata[3:6].copy()


def lying_left(m, d):
    """Precondition from the IMU at rest: the accelerometer measures the reaction to gravity, +g along world up in the body
    frame; body +y pointing down (left side down) makes a_y = -g. Accept a_y / |a| below -cos 40 deg and a base that is still."""
    _, a = imu(m, d)
    n = np.linalg.norm(a)
    v, w = sim.base_velocity(d)
    if np.linalg.norm(v) > 0.05 or np.linalg.norm(w) > 0.5:
        return False, 'base moving'
    if n < 1.0 or a[1] / n > -np.cos(np.radians(40)):
        return False, f'not lying on the left side (a_y/|a| = {a[1] / max(n, 1e-9):+.2f})'
    return True, ''


def standing_true(m, d):
    """Evaluation only: true posture standing, four feet loaded above 12 N, base still."""
    F = sim.foot_forces(m, d)[:, 2]
    v, w = sim.base_velocity(d)
    return S.true_posture(d) == 'standing' and F.min() > ml.skill.F_ON and np.linalg.norm(v) < 0.05 and np.linalg.norm(w) < 0.2


def make_skill(spec=SPEC):
    """A fresh Skill (the state machine is per run). Returns (skill, run_state) where run_state['phase_log'] is [(t, phase)]."""
    st = dict(phase_log=[], t_stand_ok=None, reason='')
    f1, f2 = (frame(LOWER[k], UPPER[k]) for k in ('f1', 'f2'))

    def controller(m, ref):
        pdg = ml.joint_pdg(KP, KD)
        S_ = dict(t0=None, phase='ROLL', t_ph=0.0, roll=None, up=None, hold=None, t_up=0.0)
        idx = sim.index(m)

        def go(phase, d):
            S_['phase'], S_['t_ph'] = phase, d.time
            st['phase_log'].append((float(d.time - S_['t0']), phase))

        def ctrl(m, d):
            if S_['t0'] is None:
                S_['t0'] = S_['t_ph'] = d.time
                S_['roll'] = ml.keyframes(d.qpos[7:].copy(), [(f1, T_KEY[0]), (f2, T_KEY[1])], None, 'quintic', stance=(False,) * 4)
                st['phase_log'].append((0.0, 'ROLL'))
            ph, tp = S_['phase'], d.time - S_['t_ph']
            gyro, acc = imu(m, d)
            if ph == 'ROLL':
                q, qd, _ = S_['roll'](tp)
                if tp >= S_['roll'].duration:
                    go('WAIT', d)
                return _pd(d, q, qd, KP_ROLL, KD_ROLL)
            if ph == 'WAIT':
                q = S_['roll'].q[-1]
                belly = acc[2] / max(np.linalg.norm(acc), 1e-9) > BELLY_DOWN_COS and np.linalg.norm(gyro) < STILL_W
                if belly:
                    q0 = d.qpos[7:].copy()
                    S_['up'] = ml.interpolate(q0, S.Q_LIE, T_LIE).then(ml.interpolate(S.Q_LIE, sim.Q_STAND, T_STAND))
                    S_['t_up'] = d.time
                    go('LIE', d)
                elif tp > WAIT_MAX_S:
                    st['reason'] = 'roll failed: no belly-down posture seen by the IMU'
                    S_['hold'] = d.qpos[7:].copy(); go('FAILED', d)
                return _pd(d, q, np.zeros(12), KP_ROLL, KD_ROLL)
            if ph == 'FAILED':
                return _pd(d, S_['hold'], np.zeros(12), KP, KD)
            tu = d.time - S_['t_up']
            q, qd, qdd = S_['up'](tu)
            if ph == 'LIE' and tu >= T_LIE:
                go('STAND', d)
            if ph == 'LIE':
                return _pd(d, q, qd, KP, KD)
            return pdg(m, lambda d: (q, qd, qdd, np.ones(4, bool)))(m, d)

        return ctrl

    def done(m, d, info):
        if standing_true(m, d):
            st['t_stand_ok'] = d.time if st['t_stand_ok'] is None else st['t_stand_ok']
            return d.time - st['t_stand_ok'] >= T_HOLD
        st['t_stand_ok'] = None
        return False

    skill = ml.Skill(spec['name'], None, controller, lying_left, done=done, safety=ml.Safety(**spec['safety']),
                     duration=T_MAX, timeout=0.0)
    return skill, st


def _pd(d, q_des, qd_des, kp, kd):
    return kp * (q_des - d.qpos[7:]) - kd * (d.qvel[6:] - qd_des)


# ---- run one start --------------------------------------------------------------------------------------------------------------

def one(seed, conditions=None, rec_factory=None, posture='left'):
    """Skill on the fallen(seed, posture) start. Returns dict(result, state, metrics) with FR08 metrics from the log."""
    m, d, cond = S.fallen(seed, posture, conditions)
    skill, st = make_skill()
    rec = rec_factory(m, st) if rec_factory else None
    x0, y0 = d.qpos[:2].copy()
    r = ml.run_skill(m, d, skill, rec, feasibility=False)
    if 'log' not in r:
        return dict(status=r['status'], reason=r['reason'], condition=cond, metrics=None, phases=[])
    lg = r['log']
    run = lg['running']
    lim = ml.feasibility.Limits.from_model(m)
    t = lg['t']
    ok = t[run] if run.any() else t
    k = len(t) - 1
    roll_t = next((tt for tt, p in st['phase_log'] if p == 'LIE'), None)
    lg['tau_frac'] = (np.abs(lg['tau']) / lim.tau_max).max(axis=1)
    mt = dict(
        recovery_s=r['metrics']['completion_s'],
        roll_s=roll_t,
        final_height_m=float(lg['base'][-1, 2]),
        final_tilt_deg=float(lg['tilt'][-1]),
        final_min_foot_force_N=float(lg['Fz'][-1].min()),
        final_speed_ms=float(np.linalg.norm(d.qvel[:3])),
        max_joint_speed_frac=float((np.abs(lg['dq']) / lim.qd_max).max()),
        peak_torque_frac=float((np.abs(lg['tau']) / lim.tau_max).max()),
        drift_m=float(np.hypot(*(lg['base'][:, :2] - np.array([x0, y0])).T).max()),
        energy_J=r['metrics']['energy_J'],
        max_tilt_deg=float(lg['tilt'].max()))
    return dict(status=r['status'], reason=r['reason'] or st['reason'], condition=cond, metrics=mt, phases=st['phase_log'], log=lg)



# ---- figure and video -----------------------------------------------------------------------------------------------------------

def figure(rows, seeds, path):
    """Three panels, one line per seed: base height, tilt of the trunk axis, and the largest joint torque / limit; the phase
    boundaries of the first seed are marked."""
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    ph = next((r['phases'] for r in rows if r['phases']), [])
    for i, (s, r) in enumerate(zip(seeds, rows)):
        if 'log' not in r:
            continue
        lg = r['log']; t = lg['t'] - lg['t'][0]; c = fs.cycle(i) if hasattr(fs, 'cycle') else None
        kw = dict(lw=0.8, alpha=0.85, **({'color': c} if c else {}))
        ax[0].plot(t, lg['base'][:, 2], **kw)
        ax[1].plot(t, lg['tilt'], **kw)
        ax[2].plot(t, lg['tau_frac'], label=f'seed {s}' if i < 3 else None, **kw)
    for a in ax:
        for tt, name in ph[1:]:
            a.axvline(tt, color=fs.C['gt'], lw=0.6, ls=':')
    ends = [tt for tt, _ in ph[1:]] + [float('inf')]
    for (tt, name), te in zip(ph, ends):
        if te - tt > 0.05:                                  # WAIT lasts one control step when the IMU confirms at once
            ax[0].text(tt + 0.04, 0.97, name, fontsize=7, color=fs.C['gt'], va='top', transform=ax[0].get_xaxis_transform())
    ax[0].axhline(0.27, color=fs.C['bad'], lw=0.8, ls='--')
    ax[0].set(xlabel='time (s)', ylabel='base height (m)', title='height (dashed: 0.27 m)')
    ax[1].axhline(5.0, color=fs.C['bad'], lw=0.8, ls='--')
    ax[1].set(xlabel='time (s)', ylabel='trunk tilt (deg)', title='tilt from upright (dashed: 5 deg)')
    ax[2].set(xlabel='time (s)', ylabel='max |torque| / limit', ylim=(0, 1.15), title=f'{len(seeds)} seeds: motor saturation in the roll')
    ax[2].legend(loc='upper right', fontsize=7)
    fs.save(fig, path)


def video(seed, conditions, mp4, frames_png):
    """Re-run `seed` with a recorder: a bar shows the phase. Also saves a 5-frame strip (start, end of keyframe 1, end of roll,
    standing up, standing) as frames_png."""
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
        strip = np.concatenate([np.asarray(Image.fromarray(f).resize((384, 216))) for f in box['frames']], axis=1)
        Image.fromarray(strip).save(frames_png, optimize=True)
    return r


# ---- stage entry point ----------------------------------------------------------------------------------------------------------

MEASURED = ('success_rate', 'recovery_s', 'final_height_m', 'final_tilt_deg', 'final_min_foot_force_N', 'final_speed_ms',
            'max_joint_speed_frac', 'peak_torque_frac', 'drift_m')


def run(args):
    """Worst seed of the split: success = run_skill 'success' and the true posture is standing at the end."""
    entry = args.entry; seeds = entry[f'{args.split}_seeds']
    rows = [one(s, entry.get('conditions')) for s in seeds]
    for s, r in zip(seeds, rows):
        mt = r['metrics'] or {}
        print(f"  seed {s} {r['status']:8s} recovery {mt.get('recovery_s', float('nan')):.2f} s  drift {mt.get('drift_m', float('nan')):.3f} m"
              f"  height {mt.get('final_height_m', float('nan')):.3f} m  friction {r['condition']['friction_scale']:.2f}"
              f"  payload {r['condition']['payload_kg']:.2f} kg", flush=True)
    ok = [r for r in rows if r['metrics'] and r['status'] == 'success']
    mt = [r['metrics'] for r in ok]
    worst = lambda k, f=max: float(f(x[k] for x in mt)) if mt else (float('inf') if f is max else float('-inf'))   # noqa: E731
    measured = dict(success_rate=len(ok) / len(rows), recovery_s=worst('recovery_s'), final_height_m=worst('final_height_m', min),
                    final_tilt_deg=worst('final_tilt_deg'), final_min_foot_force_N=worst('final_min_foot_force_N', min),
                    final_speed_ms=worst('final_speed_ms'), max_joint_speed_frac=worst('max_joint_speed_frac'),
                    peak_torque_frac=worst('peak_torque_frac'), drift_m=worst('drift_m'))
    per_seed = [dict(seed=int(s), status=r['status'], reason=r['reason'], metrics=r['metrics'], phases=r['phases'],
                     friction_scale=r['condition']['friction_scale'], payload_kg=r['condition']['payload_kg'],
                     attempts=r['condition']['attempts']) for s, r in zip(seeds, rows)]
    tag = 'FR08_recover_left' + ('' if args.split == 'heldout' else '_tuning')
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
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=None)
