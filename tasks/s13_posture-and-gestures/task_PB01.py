"""PB01 lying to standing: joint control through the contact transition.

Start scenes.lying_start(seed) (rest posture on the floor under a soft PD). Plan: start angles clipped to the joint range, then
a rest-to-rest quintic of every joint to sim.Q_STAND in T_RISE s. Controller: module 07 stance computed torque (joint_ct),
stance flags true for the whole plan: the feet stay where they are while the legs unfold and push the trunk up, which is what
the contact-consistent dynamics assume. motionlab.check is applied for joint limit, joint speed and self-collision only:
stance_slip, com_margin and grf assume a base pose fitted to the stance feet, which is wrong while the trunk lies on the floor.
run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec', 'feasibility'}."""
import pathlib
import sys

import numpy as np

ROOT = next(p for p in pathlib.Path(__file__).resolve().parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules'), str(pathlib.Path(__file__).resolve().parent)]
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import scenes  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from common import G  # noqa: E402

STATUS = 'built'
T_RISE = 2.5                                  # s, quintic rest -> stand
FOOT_R = 0.022                                # m, foot sphere radius: loaded centre sits 9 mm above the floor (README)
H_PRED = 0.26637 + 0.009                      # m, kinematic height of Q_STAND + loaded foot-centre height (stage 3, 3.02)
KIND_CHECKS = ('joint_limit', 'joint_speed', 'self_collision')       # the checks that apply while the trunk lies on the floor
SAFETY = ml.Safety(max_tilt_deg=25.0, min_base_height=0.05, body_ground=False)   # the trunk starts on the floor
SPEC = dict(name='lying_to_standing', kind='samples', controller=dict(type='joint_ct', wn=20.0, zeta=1.0),
            precondition='lying', t_rise=T_RISE, safety=dict(max_tilt_deg=25.0, min_base_height=0.05, body_ground=False),
            timeout=1.0, tol=0.03)


def stand_target(m, d):
    """Standing angles that keep the feet where they are. Base-frame foot targets: the nominal stand's (module 04 fk of Q_STAND)
    with its x, y shifted by the one offset that best maps them onto the measured world feet (least squares: the mean), height
    kept. Module 04 closed-form IK, branch nearest to Q_STAND. Joint-space interpolation to Q_STAND itself would need the feet
    to slide by the start posture's offset from the nominal pattern (5 to 8 mm), which the stance computed torque cannot do."""
    L = ml.legs(m)
    F = np.array([Li.fk(sim.Q_STAND[3 * i:3 * i + 3]) for i, Li in enumerate(L)])
    P = sim.foot_positions(m, d)
    shift = (P[:, :2] - F[:, :2]).mean(0)               # world xy of the base that plants the pattern best
    F[:, :2] = P[:, :2] - shift
    q = sim.Q_STAND.copy()
    for i, Li in enumerate(L):
        sol = Li.ik_closed_form(F[i])
        if len(sol):
            q[3 * i:3 * i + 3] = sol[np.argmin(np.abs(sol - q[3 * i:3 * i + 3]).sum(1))]
    return q


def plan(m, d):
    lim = ml.feasibility.Limits.from_model(m)
    q0 = np.clip(d.qpos[7:], lim.lo, lim.hi)                 # soft PD presses a calf past its stop: start from the stop
    return ml.keyframes(q0, [(stand_target(m, d), T_RISE)])


def skill():
    return ml.Skill('lying_to_standing', plan, controller=ml.joint_ct(20.0, 1.0), precondition=ml.skill.anything,
                    safety=SAFETY, timeout=1.0, tol=0.03)


def restricted_check(m, d, traj):
    """motionlab.check restricted to KIND_CHECKS: (ok, failures of those checks, worst values)."""
    rep = ml.check(m, d, traj)
    bad = [f for f in rep['failures'] if f['check'] in KIND_CHECKS]
    return not bad, [dict(check=f['check'], value=f['value'], t=f['t']) for f in bad], {k: rep['worst'][k] for k in KIND_CHECKS}


def non_foot_contacts(m, d):
    idx = sim.index(m)
    return sum(1 for c in d.contact[:d.ncon] if 0 in (c.geom1, c.geom2) and (c.geom1 + c.geom2) not in idx.feet)


def one_run(seed, cond, rec_factory=None, rec_seed=None):
    m, d, c = scenes.lying_start(seed, cond)
    rec = rec_factory(m) if rec_factory and seed == rec_seed else None
    s = skill()
    t_plan = s.plan(m, d)
    ok, fails, worst = restricted_check(m, d, t_plan)
    fast_ok, fast_fails, _ = restricted_check(m, d, t_plan.scaled(0.05 / T_RISE))     # same plan in 0.05 s
    h0, Fz0 = float(d.qpos[2]), sim.foot_forces(m, d)[:, 2].copy()
    r = ml.run_skill(m, d, s, rec, feasibility=False) if ok else dict(status='infeasible', reason=str(fails))
    out = dict(condition=dict(c, seed=int(seed)), status=r['status'], reason=r['reason'], log=r.get('log'),
               check=dict(ok=ok, failures=fails, worst=worst), too_fast=dict(ok=fast_ok, failures=fast_fails),
               start_height_m=h0, start_foot_load_N=Fz0.tolist())
    if rec is not None:
        out['video'] = rec.close(); out['still'] = rec.still(d, pathlib.Path(out['video']).with_suffix('.png')) if out['video'] else None
        rec.__exit__()
    if r.get('log') is not None:
        lg, mt = r['log'], r['metrics']
        weight = float(m.body_subtreemass[sim.index(m).base]) * G
        Fz_end = lg['Fz'][-1]
        stand_ok, why = ml.standing(m, d)
        tilt_end = float(lg['tilt'][-1])
        n_other = non_foot_contacts(m, d)
        mt = dict(mt,
                  final_height_error_m=float(lg['base'][-1, 2] - H_PRED), final_tilt_deg=tilt_end,
                  max_tilt_deg=float(lg['tilt'].max()), min_final_foot_load_frac=float(Fz_end.min() / weight),
                  final_non_foot_contacts=int(n_other), ends_standing=bool(stand_ok), standing_why=why,
                  fell=bool(r['status'] != 'success' or lg['tilt'].max() > SAFETY.max_tilt_deg or n_other > 0 or not stand_ok),
                  weight_N=weight)
        out['metrics'] = mt
    return out


def figure(runs, path):
    fig, ax = plt.subplots(1, 4, figsize=(15, 3.4))
    cols = list(fs.LEGS.values())
    for r in runs:
        lg = r['log']
        ax[0].plot(lg['t'], lg['base'][:, 2], color=fs.C['gt'], lw=0.8)
        ax[1].plot(lg['t'], lg['tilt'], color=fs.C['est'], lw=0.8)
        w = r['metrics']['weight_N']
        for i, c in enumerate(cols):
            ax[2].plot(lg['t'], lg['Fz'][:, i] / w, color=c, lw=0.6, alpha=0.7)
    ax[0].axhline(H_PRED, color=fs.C['plan'], ls='--', lw=0.9, label='prediction 0.2754 m'); ax[0].legend(loc='lower right', fontsize=7)
    ax[0].set(xlabel='time (s)', ylabel='base height (m)', title=f'{len(runs)} seeds')
    ax[1].axhline(8.0, color=fs.C['bad'], ls=':', lw=0.8); ax[1].set(xlabel='time (s)', ylabel='tilt (deg)', title='tilt during the rise, limit 8')
    for c, n in zip(cols, fs.LEGS):
        ax[2].plot([], [], color=c, label=n)
    ax[2].axhline(0.15, color=fs.C['bad'], ls=':', lw=0.8); ax[2].legend(ncol=2, fontsize=7)
    ax[2].set(xlabel='time (s)', ylabel='foot normal force / weight', title='load changes hands')
    keys = [('final_height_error_m', 0.005), ('final_tilt_deg', 3.0), ('max_tilt_deg', 8.0), ('max_foot_slip_m', 0.01),
            ('peak_torque_frac', 0.8), ('joint_rms_error_rad', 0.03), ('completion_s', 3.0)]
    for i, (k, thr) in enumerate(keys):
        v = np.array([abs(r['metrics'][k]) for r in runs]) / thr
        ax[3].scatter(np.full(len(v), i) + np.linspace(-0.15, 0.15, len(v)), v, s=12, color=[fs.C['good'] if x <= 1 else fs.C['bad'] for x in v])
    ax[3].axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax[3].set_xticks(range(len(keys)), ['height', 'final tilt', 'max tilt', 'foot slip', 'torque', 'joint RMS', 'time'], rotation=20)
    ax[3].set(ylabel='value / threshold', title='per seed, 1 = threshold')
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    entry = args.entry
    seeds = entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_lying_to_standing.mp4'
    rec = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.5, azimuth=150, elevation=-10, contacts=True)) \
        if args.video else None
    runs = [one_run(s, entry['conditions'], rec, seeds[0]) for s in seeds]
    got = [r for r in runs if 'metrics' in r]
    measured = dict(success_rate=float(np.mean([r['status'] == 'success' for r in runs])),
                    n_falls=int(sum(r['metrics']['fell'] for r in got)) + (len(runs) - len(got)), n_seeds=len(runs))
    for k, hi in (('final_height_error_m', 1), ('final_tilt_deg', 1), ('max_tilt_deg', 1), ('max_foot_slip_m', 1),
                  ('peak_torque_frac', 1), ('joint_rms_error_rad', 1), ('completion_s', 1), ('final_non_foot_contacts', 1)):
        measured[k] = float(max(abs(r['metrics'][k]) for r in got)) if k != 'completion_s' else float(max(r['metrics'][k] or 99 for r in got))
    measured['final_non_foot_contacts'] = int(measured['final_non_foot_contacts'])
    measured['min_final_foot_load_frac'] = float(min(r['metrics']['min_final_foot_load_frac'] for r in got))
    measured['ends_standing'] = bool(all(r['metrics']['ends_standing'] for r in got) and len(got) == len(runs))
    measured['too_fast_rejected'] = bool(all(not r['too_fast']['ok'] for r in runs))
    name = f'{args.id}_lying_to_standing' + ('' if args.split == 'heldout' else '_tuning')
    if got:
        figure(got, args.figures / name)
    per_seed = [dict(seed=r['condition']['seed'], friction_scale=r['condition']['friction_scale'], payload_kg=r['condition']['payload_kg'],
                     status=r['status'], reason=r['reason'], start_height_m=r['start_height_m'], start_foot_load_N=r['start_foot_load_N'],
                     check_ok=r['check']['ok'], check_worst=r['check']['worst'], too_fast_failures=r['too_fast']['failures'],
                     metrics=r.get('metrics')) for r in runs]
    outputs = ([f'figures/{name}.png'] if got else []) + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs, skill_spec=None,
                feasibility=dict(checks_applied=list(KIND_CHECKS), too_fast_failures=runs[0]['too_fast']['failures']))
