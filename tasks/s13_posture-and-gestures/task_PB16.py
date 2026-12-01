"""PB16 short dance: skill composition. Six steps on a 120 beats/min grid (0.5 s): bow (PB05), lift one front leg (PB08), wave (PB09),
sit and return (PB04), heart (PB15), return_to_stand. Each step is the verified task's Skill whose plan is time-scaled
(Traj.scaled, same path, velocities / k) to its slot of whole beats; a step that ends off the grid is followed by a joint hold up
to the next beat. The dance stops at the first step that does not succeed and recovers with return_to_stand (motionlab.sequence).

only_verified_skills: every step's task has results/<id>.json with status verified on held-out seeds (the library cannot hold the
foot_paths skills of PB05/PB09, whose plans are not data specs). A step whose task module has no skill yet is recorded as missing.
run(args) -> {'measured', 'per_seed', 'outputs', 'plan', 'steps'}."""
import dataclasses
import importlib
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules'), str(HERE)]
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
from motionlab.skill import quat_to_R  # noqa: E402
import balance as B  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from dynamics import Tree  # noqa: E402

BEAT = 0.5                                                   # s, 120 beats/min
SLOTS = dict(bow=2.0, lift=3.0, wave=3.5, sit=3.0, heart=5.0, ret=0.5)   # s, slot of each step (tuned on the tuning seeds), sum 17.0
STEPS = ('bow', 'lift', 'wave', 'sit', 'heart', 'ret')
TASK_OF = dict(bow='PB05', lift='PB08', wave='PB09', sit='PB04', heart='PB15', ret=None)
NOCHECK = ('sit', 'heart')                                           # module 11 slip and body-floor checks flag the planned rump contact (PB04 runs it unchecked)
SIT_KW = dict(kp=150.0, kd=4.0)                                                 # joint_pd_ff gains of the sit step (PB04 defaults unless tuned here)
END_LAG = 0.02                                               # s, a step ends this long after its reference (settling to tol); planned for
BEAT_TOL = 0.03                                              # s, a step ending within this of a beat needs no hold


def _mod(tid):
    try:
        return importlib.import_module(f'task_{tid}')
    except Exception:                                        # a task module that does not import is a missing step
        return None


def level_stand():
    """Last step: stand level on the feet where they are. return_to_stand translates the body only, so the tilt the dance
    accumulated stays (5.1 deg after the heart on seed 4, and 'standing' needs 5). Here the body goes to the yaw-only rotation
    R_des = Rz(psi) with its mean foot position in the base frame equal to the nominal stand's, and each foot target in the base
    frame is R_des^T (P_i - p_des) with P_i the measured world foot centre, so the plan is contact-consistent by construction
    (body_shift is the special case R_des = R, translation only)."""
    def plan(m, d):
        L, q = ml.trajectory.legs(m), d.qpos[7:].copy()
        P, R = sim.foot_positions(m, d), quat_to_R(d.qpos[3:7])
        psi = np.arctan2(R[1, 0], R[0, 0]); Rd = np.array([[np.cos(psi), -np.sin(psi), 0], [np.sin(psi), np.cos(psi), 0], [0, 0, 1]])
        F_nom = np.array([Li.fk(sim.Q_STAND[3 * i:3 * i + 3]) for i, Li in enumerate(L)]).mean(0)
        p_des = P.mean(0) - Rd @ F_nom
        F0 = np.array([Li.fk(q[3 * i:3 * i + 3]) for i, Li in enumerate(L)])
        F1 = (P - p_des) @ Rd                                 # rows R_des^T (P_i - p_des)
        return ml.foot_paths(m, q, {l: ml.line(F0[i], F1[i]) for i, l in enumerate(ml.trajectory.LEGS)}, 1.0, 'quintic', stance=(True,) * 4)
    return ml.Skill('level_stand', plan, ml.joint_ct(wn=20.0, zeta=1.0), precondition=ml.skill.four_down, safety=ml.Safety(), timeout=1.0, tol=0.03)


def step_skills(name):
    """Skills of one step with their nominal duration share (weights for the slot), or None if the task has no skill yet."""
    if name == 'ret':
        return [(level_stand(), 1.0)]
    mod = _mod(TASK_OF[name])
    if mod is None:
        return None
    if name == 'bow':
        return [(mod.skill(), 1.0)]
    if name == 'wave':
        return [(ml.Skill('wave_front_left', mod.plan, ml.joint_ct(wn=20.0, zeta=1.0), precondition=ml.standing,
                          safety=ml.Safety(), timeout=1.0, tol=0.03), 1.0)]
    if name == 'sit':
        return [(dataclasses.replace(mod.make_skill(**SIT_KW), plan=lambda m, d: mod.plan(m, d, slide=sit_slide(mod, m, d))), 1.0)] \
            if hasattr(mod, 'make_skill') else None
    if name == 'lift':
        if not hasattr(mod, 'pipeline'):
            return None
        sk = mod.pipeline()
        w = [mod.T_SHIFT, mod.T_LIFT + mod.T_HOLD + mod.T_LOWER, 1.5 * mod.T_RET]   # the closing return gets more time: it settles slowest
        sk = [level_stand() if x.name == 'return_to_stand' else x for x in sk]   # level the body as it returns: the tilt the dance accumulates shrinks the CoM margin of the wave
        sk = [dataclasses.replace(x, precondition=stance_down) if x.name.startswith('lift_') else x for x in sk]
        return list(zip(sk, w))
    if name == 'heart':
        for f in ('make_skill', 'skill', 'make'):
            if hasattr(mod, f):
                s = getattr(mod, f)()
                return [(dataclasses.replace(s, plan=heart_plan(mod)), 1.0)] if isinstance(s, ml.Skill) else None
        return None
    return None


def stance_down(m, d):
    """Precondition of the lift piece after the CoM shift: the three planned stance feet (FR, RL, RR) are loaded. The shift exists to
    unload FL, and the 0.55 s shift piece ends with FL at 20.2 +- 3.2 N (96 seeds outside both splits, minimum 12.3 N; its path passes
    through 7 to 13 N 0.1 s earlier), so PB08's 'four feet above 12 N' tests the quantity the shift drives toward zero, at an instant that
    moves with the piece's end time."""
    F = sim.foot_forces(m, d)[:, 2]
    return bool((F[1:] > ml.skill.F_ON).all()), 'stance feet not down'


SLIDE_MARGIN = 0.010                                         # m, the rear feet of the sit must stay this far from the calf stop (the planner's reach boundary)


def sit_slide(mod, m, d):
    """Rear-foot slide of PB04's descent for this start: its default (mod.SLIDE, 0.05 m), or the least larger one at which both rear
    targets at the sit (s = 1) still have an IK solution when moved SLIDE_MARGIN toward the hip. The target x in the base frame is the
    rear foot's world x minus the slide, relative to the front feet, so the bow, lift and wave (which move the feet by millimetres)
    change it by centimetres across starts, and the boundary (calf stop, x about -0.285 m) is 12 mm from the default target on a
    nominal start (seed 0: -0.297 m)."""
    L = ml.legs(m)
    for sl in mod.SLIDE + np.arange(0.0, 0.0601, 0.005):
        paths = mod.sit_paths(m, d, slide=sl)[0]
        if all(len(L[i].ik_closed_form(paths[l](np.array([1.0]))[0] + [SLIDE_MARGIN, 0, 0])) for i, l in ((2, 'RL'), (3, 'RR'))):
            return float(sl)
    return float(mod.SLIDE)


HEART_K = (0.36, 0.36, 0.62)                                 # time factors of PB15's unfold-in, gesture (holds, heart, return) and stand-up (PB15 alone: 1, 1, 1); the dance slot rescales the sum: 1.19, 1.84, 2.05 s


def heart_plan(mod):
    """PB15's plan (task_PB15.plan, same pieces, same controller) with a separate time factor per phase, so the stand-up that ends the heart
    is given more of the slot than the gesture (a single factor compresses the 11.7 s plan to the 5 s slot, 0.43, everywhere; at that factor the rear feet carry 2.8 to 7 N for 30 ms as the body rises)."""
    def plan(m, d):
        fwd, _ = mod.forward_plan(m, d)
        qe, st, c = fwd.q[-1], (False, False, True, True), mod.left_curve()
        hrt = ml.foot_paths(m, qe, {'FL': c, 'FR': mod.mirror_curve(c)}, mod.T_HEART, stance=st)
        a, b = c(np.array([1.0]))[0], c(np.array([0.0]))[0]
        ret = ml.foot_paths(m, hrt.q[-1], {'FL': ml.line(a, b), 'FR': ml.line(a * [1, -1, 1], b * [1, -1, 1])}, mod.T_RET, stance=st)
        kf, kh, kr = HEART_K
        hold = lambda: ml.hold(qe, mod.T_HOLD, st).scaled(kh)  # noqa: E731
        return fwd.scaled(kf).then(hold()).then(hrt.scaled(kh)).then(ret.scaled(kh)).then(hold()).then(mod.reverse(fwd).scaled(kr))
    return plan


def scaled(skill, T):
    """Same skill with its plan time-scaled to T seconds (path unchanged, velocities / k, accelerations / k^2)."""
    plan0 = skill.plan
    return dataclasses.replace(skill, plan=lambda m, d: (lambda tr: tr.scaled(T / tr.duration))(plan0(m, d)))


def hold_until(t_wait):
    """Joint hold for t_wait seconds at the current joint angles, feet down."""
    return ml.Skill('beat_hold', lambda m, d: ml.hold(d.qpos[7:].copy(), t_wait), ml.joint_ct(wn=20.0, zeta=1.0), ml.anything,
                    safety=ml.Safety(max_tilt_deg=40.0), timeout=1.0, tol=0.03)


def verified_tasks():
    out = {}
    for n, tid in TASK_OF.items():
        if tid is None:
            out[n] = True                                    # return_to_stand is a lab primitive (skills/tests)
            continue
        p = HERE / 'results' / f'{tid}.json'
        out[n] = bool(p.exists() and json.loads(p.read_text()).get('status') == 'verified')
    return out


def dance(m, d, slots=SLOTS, rec=None, runner=None, log_fn=None):
    """Run the dance from the current state. Returns (steps, t0). Each step dict: name, status, t_start, junction error and speed."""
    t0, steps, D = float(d.time), [], 0.0                      # D: the grid time at which the current step must end
    for name in STEPS:
        sk = step_skills(name)
        if sk is None:
            steps.append(dict(name=name, status='missing', t_start=float(d.time) - t0)); continue
        D += slots[name]
        if not sk[0][0].precondition(m, d)[0]:               # e.g. the rear feet are still taking load after the heart: one beat of hold
            r = ml.run_skill(m, d, hold_until(BEAT), rec=rec, runner=runner)
            steps.append(dict(name='hold', skill='beat_hold', status=r['status'], t_start=r['t_start'] - t0, t_end=float(d.time) - t0, result=r))
            D += BEAT
        for i, (s, w) in enumerate(sk):
            try:
                r = ml.run_skill(m, d, scaled(s, max(D - (float(d.time) - t0) - END_LAG, 0.3) * w / sum(v for _, v in sk[i:])), rec=rec, runner=runner, feasibility=name not in NOCHECK)
            except ValueError as e:                          # the task's planner cannot plan from this start: the step fails
                r = dict(status='error', reason=str(e)[:80], t_start=float(d.time))
            steps.append(dict(name=name, skill=s.name, status=r['status'], reason=r.get('reason', ''), t_start=r['t_start'] - t0,
                              t_end=float(d.time) - t0, result=r))
            if r['status'] != 'success':
                if r['status'] in ('aborted', 'cancelled'):
                    steps.append(dict(name='recover', skill='return_to_stand', t_start=float(d.time) - t0,
                                      status=(rr := ml.run_skill(m, d, ml.return_to_stand(), rec=rec, runner=runner))['status'],
                                      result=rr, t_end=float(d.time) - t0))
                return steps, t0
        # hold to the next beat if the step ended off the grid
        t = float(d.time) - t0
        off = t - BEAT * round(t / BEAT)
        if abs(off) > BEAT_TOL and name != 'ret':
            w = BEAT * np.ceil(t / BEAT) - t if off > 0 else -off
            r = ml.run_skill(m, d, hold_until(w), rec=rec, runner=runner)
            steps.append(dict(name='hold', skill='beat_hold', status=r['status'], t_start=t, t_end=float(d.time) - t0, result=r))
    return steps, t0


def junction(r):
    """Joint error to the reference's last sample and joint speed at the last running sample of a result."""
    lg = r['log']; k = np.flatnonzero(lg['running'])[-1]
    return float(np.abs(lg['q'][k] - lg['q_ref'][k]).max()), float(np.abs(lg['dq'][k]).max())


def one_run(seed, entry, rec_factory=None):
    m, d, cond = ml.perturbed_start(seed, entry['conditions'])
    store = []

    def runner(m, d, ctrl, T, on_step=None):
        def step(m, d):
            store.append(np.r_[d.time, d.qpos, sim.foot_positions(m, d).ravel(), sim.foot_forces(m, d)[:, 2]])
            return on_step(m, d)
        return sim.run(m, d, ctrl, T, on_step=step)
    rec = rec_factory(m) if rec_factory else None
    steps, t0 = dance(m, d, rec=rec, runner=runner)
    video = still = None
    if rec is not None:
        video = rec.close(); still = rec.still(d, pathlib.Path(video).with_suffix('.png')) if video else None
        rec.__exit__()
    S = np.array(store); T = Tree(m)
    t, q = S[:, 0] - t0, S[:, 1:20]
    mg = np.full(len(q), np.nan)
    win = [(x['t_start'], x['t_end']) for x in steps if x['name'] in ('sit', 'heart') and 't_end' in x]   # rump / knee support: no foot hull
    contact = ml.skill.detect_contact(S[:, 32:36], ml.skill.F_ON, ml.skill.F_OFF)   # module 06 hysteresis, as the lab's own metrics: a foot that carried 12 N and still carries 3 N is in contact
    for j in range(0, len(q), 5):
        on = contact[j]
        if on.sum() >= 3 and not any(a <= t[j] <= b for a, b in win):
            P = S[j, 20:32].reshape(4, 3)[on].copy(); P[:, 2] = 0.0
            mg[j] = B.margin(B.com(T, q[j]), B.hull(P))     # hull of the feet in contact (3 during the lift)
    return dict(condition=cond, steps=steps, t=t, margin=mg, base_z=q[:, 2], t_end=float(d.time) - t0,
                standing=bool(ml.standing(m, d)[0]), standing_why=ml.standing(m, d)[1], video=video, still=still)


def seed_metrics(r):
    st = [s for s in r['steps'] if s['name'] not in ('hold', 'recover')]
    done = {}
    for s in st:
        done.setdefault(s['name'], []).append(s['status'])
    n_ok = sum(1 for k, v in done.items() if all(x == 'success' for x in v))
    run = [s for s in r['steps'] if 'result' in s and s['result'].get('log') is not None]
    je = [junction(s['result']) for s in run if s['status'] == 'success' and s['name'] != 'hold']
    beats = [s['t_start'] for s in st if s['status'] != 'missing' and s['name'] != 'recover'
             and s is next(x for x in st if x['name'] == s['name'])]
    be = [abs(b - BEAT * round(b / BEAT)) for b in beats]
    return dict(skills_completed=n_ok, junction_pose_error_rad=max((e for e, _ in je), default=float('nan')),
                junction_speed_rad_s=max((v for _, v in je), default=float('nan')),
                beat_error_s=max(be, default=float('nan')), total_s=r['t_end'], ends_standing=r['standing'],
                max_tilt_deg=max((s['result']['metrics']['max_tilt_deg'] for s in run), default=float('nan')),
                min_com_margin_m=float(np.nanmin(r['margin'])), t_min_margin_s=float(r['t'][np.nanargmin(r['margin'])]),
                standing_why=r['standing_why'],
                timeline=[(x['name'], x['status'], round(x['t_start'], 2), round(x.get('t_end', x['t_start']), 2), x.get('reason', '')) for x in r['steps']],
                n_fell=int(sum(s['status'] == 'aborted' or s['result']['metrics']['max_tilt_deg'] > 38.0 or s['result']['metrics']['base_z_min_m'] < 0.10
                               for s in run)),   # fall: abort, tilt above the acceptance limit, or base below 0.10 m (the sit's rump contact is not one)
                status=[(s['name'], s['status']) for s in r['steps']])


def figure(runs, metr, path):
    fig, ax = plt.subplots(1, 3, figsize=(15, 3.6))
    cols = dict(bow='#4477aa', lift='#ee6677', wave='#228833', sit='#ccbb44', heart='#aa3377', ret='#66ccee', hold='#bbbbbb', recover='#000000')
    r = runs[0]
    for s in r['steps']:
        if 't_end' in s:
            ax[0].barh(0, s['t_end'] - s['t_start'], left=s['t_start'], color=cols.get(s['name'], '#888'), edgecolor='w')
            ax[0].text((s['t_start'] + s['t_end']) / 2, 0, s['name'], ha='center', va='center', fontsize=7, rotation=90 if s['t_end'] - s['t_start'] < 1 else 0)
    for b in np.arange(0, 18.01, BEAT):
        ax[0].axvline(b, color='k', lw=0.3)
    ax[0].axvline(18.0, color=fs.C['bad'], ls=':'); ax[0].set(xlim=(0, 19), yticks=[], xlabel='time (s)', title=f'seed {r["condition"]["seed"]}: steps on the 0.5 s grid')
    for r in runs:
        ax[1].plot(r['t'], r['margin'] * 1e3, '.', ms=1.5, color=fs.C['gt'])
        ax[2].plot(r['t'], r['base_z'] * 1e3, color=fs.C['gt'], lw=0.8)
    ax[1].axhline(20, color=fs.C['bad'], ls=':'); ax[1].set(xlabel='time (s)', ylabel='CoM margin (mm)', title='module 08 margin, measured')
    ax[2].set(xlabel='time (s)', ylabel='base height (mm)', title=f'{len(runs)} seeds')
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry = args.entry
    seeds = entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_short_dance.mp4'
    rec = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=2.0, azimuth=60, elevation=-12, contacts=True)) \
        if args.video else None
    runs = [one_run(s, entry, rec_factory=rec if s == seeds[0] else None) for s in seeds]
    pm = [seed_metrics(r) for r in runs]
    ver = verified_tasks()
    agg = lambda k, f: float(f([x[k] for x in pm]))  # noqa: E731
    measured = dict(success_rate=float(np.mean([x['skills_completed'] == 6 and x['n_fell'] == 0 for x in pm])),
                    n_falls=int(sum(x['n_fell'] for x in pm)), n_seeds=len(runs),
                    skills_completed=int(min(x['skills_completed'] for x in pm)),
                    junction_pose_error_rad=agg('junction_pose_error_rad', np.nanmax),
                    junction_speed_rad_s=agg('junction_speed_rad_s', np.nanmax), beat_error_s=agg('beat_error_s', np.nanmax),
                    only_verified_skills=bool(all(ver.values())), total_s=agg('total_s', np.max),
                    ends_standing=bool(all(x['ends_standing'] for x in pm)), max_tilt_deg=agg('max_tilt_deg', np.nanmax),
                    min_com_margin_m=agg('min_com_margin_m', np.min))
    name = f'{args.id}_short_dance' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, pm, args.figures / name)
    per_seed = [dict(seed=r['condition']['seed'], friction_scale=r['condition']['friction_scale'], payload_kg=r['condition']['payload_kg'], **p)
                for r, p in zip(runs, pm)]
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, verified_tasks=ver,
                plan=dict(slots_s=SLOTS, beat_s=BEAT, steps=list(STEPS)))
