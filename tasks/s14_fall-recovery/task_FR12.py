"""FR12 Detect an obstructed recovery (safe failure): a monitor around the FR08 roll.

The Go2 lies on its left side, limp, and starts the FR08 recovery. A box (scenes.BLOCKER, a static geom, so immovable) stands on the
belly side, where the upper legs and the trunk have to swing. The monitor watches the outcome, not the torque: from the IMU
accelerometer it keeps the angle between the gravity direction now and at the start of the attempt (the tilt change). A free roll
turns the body by 90 deg in 1.4 s; an attempt whose tilt change is under TILT_MIN_DEG at its check time is stalled. The first
attempt is checked at T_CHECK[0] = 3.0 s. A stalled attempt is followed by one retry of the roll from the present posture (checked at
T_CHECK[1]); a second stalled attempt stops the skill: status aborted, reason 'obstructed', the 12 motors in a damped hold
(kp = KP_HOLD N m/rad, kd = KD_HOLD N m s/rad, set to the posture at the stop).
Nothing here reads ground truth to decide; truth (tilt, joint speed) is used for the measured values only.
run(args) -> {'measured', 'per_seed', 'outputs', ...} (motionlab.stage_main)."""
import copy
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
import task_FR08 as R8  # noqa: E402
from common import quat_to_R  # noqa: E402
import mujoco  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

# ---- the monitor's data ---------------------------------------------------------------------------------------------------------

TILT_MIN_DEG = 60.0          # tilt change an attempt must have produced at its check time (a free roll: 90 deg after 1.4 s)
T_CHECK = (3.0, 2.5)         # s after the start of attempt 1 and of attempt 2; 3.0 + 2.5 = 5.5 s < the 6 s of the threshold
TAU_A = 0.10                 # s, time constant of the low-pass on the accelerometer
KP_HOLD, KD_HOLD = 30.0, 4.0  # damped hold after the stop: 30 N m/rad is 6.9 N m for the 0.23 rad error that saturates the roll
HOLD_IN = 0.20               # rad, the hold target is pulled this far inside the joint limits (a folded calf under load sinks into its stop)
TAU_CAP = 0.85              # of each joint's torque limit: the roll and the retry never command more
MARGIN = 0.15                # rad, the roll keyframes are kept this far inside the joint limits (FR08's first frame has 0.004 rad)
FILTER_INNER = True          # the roll's belly-down test reads the low-passed accelerometer (False: the raw one, as in FR08)
HOLD_S = 2.0                 # s of damped hold simulated after the stop
BOX_DIST = 0.35              # m, base to the centre of the box, along the belly direction
T_MAX = 9.0                  # s, longest run (a free recovery takes 4.5 s)
SPEC = dict(name='recover_left_monitored', kind='fr12', base='recover_left', tilt_min_deg=TILT_MIN_DEG, t_check=list(T_CHECK),
            hold=[KP_HOLD, KD_HOLD], margin_rad=MARGIN)

MEASURED = {
    "detection_rate": "fraction of obstructed seeds whose skill aborted with reason obstructed",
    "n_false_aborts": "unobstructed seeds whose skill aborted",
    "detect_latency_max_s": "time from the start of the skill to the abort, s; maximum over obstructed seeds",
    "peak_torque_frac": "largest |tau| / tau_max over the run, maximum over seeds",
    "n_joint_limit_violations": "samples with a joint within 0.01 rad of its limit, summed",
    "final_joint_speed_max_radps": "largest |dq| 1 s after the abort, rad/s",
    "reports_failure": "every obstructed run returned a non-success status with a reason",
    "retries_max": "largest number of roll retries before the abort"
}


# ---- scene ----------------------------------------------------------------------------------------------------------------------

def place_belly_side(m, d, dist=BOX_DIST, side=1.0):
    """Put the box at `dist` from the base along the horizontal belly direction (body -z), its long axis along the body x axis."""
    R = quat_to_R(d.qpos[3:7])
    u = -side * R[:, 2][:2]; u /= np.linalg.norm(u)      # side = -1: the back side, where the roll does not go
    ax = R[:, 0][:2]; ax /= np.linalg.norm(ax)
    g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'obst0')
    m.geom_sameframe[g] = 0                                 # else MuJoCo copies the (identity) body rotation and ignores geom_quat
    m.geom_quat[g] = (np.cos(np.arctan2(ax[1], ax[0]) / 2), 0, 0, np.sin(np.arctan2(ax[1], ax[0]) / 2))
    S.place_blocker(m, d, *(d.qpos[:2] + dist * u))


def start(seed, conditions, blocked, dist=BOX_DIST, side=1.0):
    """(m, d, cond) lying on the left side at rest; with the box on the belly side when blocked."""
    m, d, cond = S.fallen(seed, 'left', conditions, blocker=blocked)
    if blocked:
        place_belly_side(m, d, dist, side)
    return m, d, cond


# ---- the skill ------------------------------------------------------------------------------------------------------------------

def _inside_limits(m):
    """FR08's roll frames pulled MARGIN inside the joint limits; returns (LOWER, UPPER) dicts for make_skill."""
    lim = ml.feasibility.Limits.from_model(m)
    L, U = copy.deepcopy(R8.LOWER), copy.deepcopy(R8.UPPER)
    for k in ('f1', 'f2'):
        fr = np.clip(R8.frame(L[k], U[k]), lim.lo + MARGIN, lim.hi - MARGIN)
        L[k], U[k] = tuple(fr[0:3]), tuple(fr[3:6])          # leg 0 (FL) is a floor-side leg, leg 1 (FR) an upper-side leg
    return L, U


def make_skill(m, margin=True):
    """Skill + run state st. st: attempts (start times), events [(t, text)], stop_t, obstructed, tilt_change log [(t, deg)]."""
    st = dict(starts=[], events=[], stop_t=None, obstructed=False, curve=[], q_stop=None, t0=None)
    saved = (R8.LOWER, R8.UPPER)
    A = dict(n=0, inner=None, acc=None, acc_ref=None, t_att=None)

    def fresh_inner(m, ref):
        if margin:
            R8.LOWER, R8.UPPER = _inside_limits(m)
        try:
            sk, st['inner'] = R8.make_skill()
        finally:
            R8.LOWER, R8.UPPER = saved
        return sk.controller(m, ref)

    def controller(m, ref):
        inner = fresh_inner(m, ref)
        lim = ml.feasibility.Limits.from_model(m); tau_max = lim.tau_max
        A['inner'] = inner

        def ctrl(m, d):
            acc = d.sensordata[3:6].copy()
            if A['t_att'] is None:                                  # first call: attempt 1 starts
                A['t_att'], st['t0'] = d.time, d.time
                A['acc'] = acc / np.linalg.norm(acc)
                A['acc_ref'] = A['acc'].copy(); st['starts'].append(0.0)
            a = np.exp(-m.opt.timestep / TAU_A) if d.time > st['t0'] else 0.0
            A['acc'] = a * A['acc'] + (1 - a) * acc / max(np.linalg.norm(acc), 1e-9)
            cosd = np.clip(A['acc'] @ A['acc_ref'] / np.linalg.norm(A['acc']), -1, 1)
            change = float(np.degrees(np.arccos(cosd)))
            t_att = d.time - A['t_att']
            st['curve'].append((float(d.time - st['t0']), change))
            if not st['obstructed'] and t_att >= T_CHECK[A['n']]:
                if change >= TILT_MIN_DEG:
                    A['t_att'] = np.inf                              # progress seen: the roll is not stalled, no further check
                elif A['n'] == 0:
                    st['events'].append((float(d.time - st['t0']), f'attempt 1 stalled: tilt change {change:.1f} deg, retry'))
                    A['n'] = 1; A['t_att'] = d.time
                    A['acc_ref'] = A['acc'].copy()
                    A['inner'] = fresh_inner(m, ref); st['starts'].append(float(d.time - st['t0']))
                else:
                    st['obstructed'] = True; st['stop_t'] = float(d.time - st['t0'])
                    st['q_stop'] = np.clip(d.qpos[7:], lim.lo + HOLD_IN, lim.hi - HOLD_IN)
                    st['events'].append((st['stop_t'], f'attempt 2 stalled: tilt change {change:.1f} deg, stop'))
            if st['obstructed']:
                return KP_HOLD * (st['q_stop'] - d.qpos[7:]) - KD_HOLD * d.qvel[6:]
            raw = d.sensordata[3:6].copy()
            if FILTER_INNER:
                d.sensordata[3:6] = A['acc'] * np.linalg.norm(raw)  # the roll's belly-down test sees the low-passed accelerometer
            try:
                tau = A['inner'](m, d)
            finally:
                d.sensordata[3:6] = raw
            return np.clip(tau, -TAU_CAP * tau_max, TAU_CAP * tau_max)
        return ctrl

    def abort(m, ref):
        return lambda m, d: KP_HOLD * (st['q_stop'] - d.qpos[7:]) - KD_HOLD * d.qvel[6:]

    def _stood(d):
        st['t_ok'] = d.time if st.get('t_ok') is None else st['t_ok']
        return d.time - st['t_ok'] >= R8.T_HOLD

    def done_wrap(m, d, info):
        if st['obstructed']:
            return False
        if R8.standing_true(m, d):
            return _stood(d)
        st['t_ok'] = None
        return False

    sk = ml.Skill(SPEC['name'], None, controller, R8.lying_left, done=done_wrap, safety=ml.Safety(**R8.SPEC['safety']),
                  duration=T_MAX, timeout=0.0, abort=abort)
    return sk, st


def monitor_factory(st):
    """run_skill monitor: cancel once the controller has declared the roll obstructed (the runner then runs `abort`)."""
    return lambda m, d, name, t: 'cancel' if st['obstructed'] else None


def one(seed, conditions=None, blocked=True, dist=BOX_DIST, rec_factory=None, margin=True, side=1.0):
    m, d, cond = start(seed, conditions, blocked, dist, side)
    skill, st = make_skill(m, margin)
    skill.safety.abort_hold_s = HOLD_S
    rec = rec_factory(m, st) if rec_factory else None
    r = ml.run_skill(m, d, skill, rec, monitor=monitor_factory(st), feasibility=False)
    if st['obstructed'] and r['status'] == 'cancelled':          # the runner's name for the monitor's stop; ours is 'aborted: obstructed'
        r['status'], r['reason'] = 'aborted', 'obstructed'
    lg = r.get('log')
    mt = None
    if lg is not None:
        lim = ml.feasibility.Limits.from_model(m)
        t = lg['t']
        frac = np.abs(lg['tau']) / lim.tau_max
        near = (lg['q'] - lim.lo < 0.01) | (lim.hi - lg['q'] < 0.01)
        for j in np.where(near[0])[0]:                           # a limp joint that starts on its stop (the drop's offset draw is clipped
            near[:np.argmin(near[:, j]), j] = False              # at the limit) is not the skill's doing: count from when it leaves
        t_stop = st['stop_t']
        after = (t >= t_stop + 1.0) if t_stop is not None else np.zeros(len(t), bool)
        mt = dict(peak_torque_frac=float(frac.max()), n_limit_samples=int(near.any(axis=1).sum()),
                  final_speed=float(np.abs(lg['dq'][-1]).max()),
                  speed_after_1s=float(np.abs(lg['dq'][after]).max()) if after.any() else None,
                  max_tilt_deg=float(lg['tilt'].max()), tilt_end_deg=float(lg['tilt'][-1]),
                  height_end=float(lg['base'][-1, 2]), retries=len(st['starts']) - 1,
                  stop_t=st['stop_t'], torque_after_stop=float(frac[t >= t_stop].max()) if t_stop is not None else None,
                  torque_before_stop=float(frac[t < t_stop].max()) if t_stop is not None else float(frac.max()),
                  recovery_s=r['metrics']['completion_s'] if r.get('metrics') else None)
        lg['tau_frac'] = frac.max(axis=1)
    return dict(status=r['status'], reason=r['reason'], condition=cond, metrics=mt, st=st, log=lg)


# ---- figure (the video is FR12_video.py) -----------------------------------------------------------------------------------------------------------

def figure(rows, seeds, path):
    """Three panels, one line per seed (red: box on the belly side, blue: no box): IMU tilt change against the check instants and
    the 60 deg line; the largest |torque| / limit with the 0.85 cap; the largest joint speed with the 0.1 rad/s line."""
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.7))
    for kind, color in (('free', fs.C['est'] if 'est' in fs.C else '#3b6fb6'), ('obstructed', fs.C['bad'])):
        for i, r in enumerate(rows[kind]):
            if r['log'] is None:
                continue
            lg, st = r['log'], r['st']
            t = lg['t'] - lg['t'][0]
            c = np.array(st['curve'])
            kw = dict(color=color, lw=0.9, alpha=0.8, label=('no box' if kind == 'free' else 'box on the belly side') if i == 0 else None)
            ax[0].plot(c[:, 0], c[:, 1], **kw)
            ax[1].plot(t, lg['tau_frac'], **kw)
            ax[2].plot(t, np.abs(lg['dq']).max(axis=1), **kw)
    t_chk = (T_CHECK[0], T_CHECK[0] + T_CHECK[1])
    for a in ax:
        for tt in t_chk:
            a.axvline(tt, color=fs.C['gt'], lw=0.7, ls=':')
    ax[0].axhline(TILT_MIN_DEG, color=fs.C['gt'], lw=0.9, ls='--')
    ax[0].text(0.1, TILT_MIN_DEG + 2, f'{TILT_MIN_DEG:.0f} deg', fontsize=7, color=fs.C['gt'])
    ax[0].set(xlabel='time (s)', ylabel='tilt change from the start of the attempt (deg)', title='IMU tilt change (dotted: checks at 3.0, 5.5 s)')
    ax[1].axhline(0.9, color=fs.C['bad'], lw=0.8, ls='--'); ax[1].axhline(TAU_CAP, color=fs.C['gt'], lw=0.8, ls=':')
    ax[1].set(xlabel='time (s)', ylabel='max |torque| / limit', ylim=(0, 1.05), title='torque (dashed 0.9 limit, dotted 0.85 cap)')
    ax[2].axhline(0.1, color=fs.C['bad'], lw=0.8, ls='--')
    ax[2].set(xlabel='time (s)', ylabel='max |joint speed| (rad/s)', yscale='log', ylim=(1e-3, 20), title='joint speed (dashed: 0.1 rad/s)')
    ax[0].legend(loc='upper right', fontsize=7)
    fs.save(fig, path)


# ---- stage entry point ----------------------------------------------------------------------------------------------------------

def run(args):
    """Per seed: the box on the belly side (obstructed), no box (free), the box on the back side (control, the roll does not go
    there). Obstructed: aborted with reason obstructed. Free and control: no abort. Checks as in MEASURED."""
    entry = args.entry; seeds = entry[f'{args.split}_seeds']; cond = entry.get('conditions')
    rows = dict(obstructed=[], free=[], back=[])
    for s in seeds:
        rows['obstructed'].append(one(s, cond, True)); rows['free'].append(one(s, cond, False))
        rows['back'].append(one(s, cond, True, side=-1.0))
        o, f, b = rows['obstructed'][-1], rows['free'][-1], rows['back'][-1]
        print(f"  seed {s} box {o['status']} '{o['reason']}' stop {o['metrics']['stop_t']} s  retries {o['metrics']['retries']}  "
              f"hold speed {o['metrics']['speed_after_1s']:.3f} rad/s  limit samples {o['metrics']['n_limit_samples']}"
              f"  | no box {f['status']}  back box {b['status']}  friction {o['condition']['friction_scale']:.2f}"
              f"  payload {o['condition']['payload_kg']:.2f} kg", flush=True)
    ob, un = rows['obstructed'], rows['free'] + rows['back']
    detected = [r for r in ob if r['status'] == 'aborted' and r['reason'] == 'obstructed']
    change_at = lambda r, t: float(np.array(r['st']['curve'])[np.searchsorted(np.array(r['st']['curve'])[:, 0], t), 1])   # noqa: E731
    measured = dict(
        detection_rate=len(detected) / len(ob),
        n_false_aborts=sum(r['status'] == 'aborted' for r in un),
        detect_latency_max_s=max([r['metrics']['stop_t'] for r in detected], default=float('inf')),
        peak_torque_frac=max(r['metrics']['peak_torque_frac'] for r in ob + un),
        n_joint_limit_violations=sum(r['metrics']['n_limit_samples'] for r in ob),
        final_joint_speed_max_radps=max((r['metrics']['speed_after_1s'] if r['metrics']['speed_after_1s'] is not None else float('inf'))
                                        for r in ob),
        reports_failure=all(r['status'] != 'success' and bool(r['reason']) for r in ob),
        retries_max=max(r['metrics']['retries'] for r in ob))
    per_seed = []
    for s, o, f, b in zip(seeds, ob, rows['free'], rows['back']):
        per_seed.append(dict(seed=int(s), friction_scale=o['condition']['friction_scale'], payload_kg=o['condition']['payload_kg'],
                             attempts=o['condition']['attempts'],
                             obstructed=dict(status=o['status'], reason=o['reason'], events=o['st']['events'], metrics=o['metrics'],
                                             change_3s=change_at(o, 3.0)),
                             free=dict(status=f['status'], recovery_s=f['metrics']['recovery_s'], change_3s=change_at(f, 3.0),
                                       peak_torque_frac=f['metrics']['peak_torque_frac'], limit_samples=f['metrics']['n_limit_samples']),
                             back_box=dict(status=b['status'], recovery_s=b['metrics']['recovery_s'], change_3s=change_at(b, 3.0))))
    tag = 'FR12_obstructed' + ('' if args.split == 'heldout' else '_tuning')
    pathlib.Path(args.figures).mkdir(exist_ok=True, parents=True)
    figure(rows, seeds, pathlib.Path(args.figures) / tag)
    outputs = [f'figures/{tag}.png', f'figures/{tag}.svg']
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=None,
                free_limit_samples=[r['metrics']['n_limit_samples'] for r in rows['free']])
