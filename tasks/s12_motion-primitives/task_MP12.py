"""MP12 reject an infeasible movement (constraint checking).

Ten plans, each built to break one check of ml.check (joint_limit, joint_speed, reachable, stance_slip, touchdown,
self_collision, body_ground, com_margin, grf, torque), are given to run_skill: each must come back 'infeasible' with the intended
check among the failures and with the robot untouched. Five plans that are feasible by construction must pass. The speed check
is compared with 1.875 max(|dq| / qd_max) / T, and the shortest crouch the feet can support with sqrt(5.774 dc / g)."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import mp_common as mc  # noqa: E402
mc.pin('29f6f0013635')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
ml, fs = mc.ml, mc.fs
from common import G  # noqa: E402
from diffik import QD_MAX  # noqa: E402

CHECKS = ('joint_limit', 'joint_speed', 'reachable', 'stance_slip', 'touchdown', 'self_collision', 'body_ground', 'com_margin', 'grf', 'torque')
UP3 = (False, True, True, True)
FLIP = np.array([1.0, -1.0, 1.0])
T_FAST = [0.0]                                                       # duration of the joint_speed plan, set by infeasible_plans
RULES = dict(n_infeasible_rejected='min', intended_check_hit_rate='min', false_reject_count='max', moved_before_reject_m='max',
             speed_formula_error='max', grf_bound_error='max')


def foot(m, q, i):
    return ml.legs(m)[i].fk(q[3 * i:3 * i + 3])


def infeasible_plans(m, q):
    """{intended check: plan}, all built from the measured posture q."""
    f, FR = foot(m, q, 0), foot(m, q, 1)
    q_lim = q.copy(); q_lim[5] = -3.2                                             # FR calf at -3.2 rad, the range ends at -2.7227
    q_fast = q.copy(); q_fast[1] += 0.6; q_fast[2] -= 0.8                         # FL thigh and calf
    T_fast = 2 * ml.DT * np.floor(0.5 * ml.min_duration(q_fast - q, np.tile(QD_MAX, 4)) / (2 * ml.DT))   # below half the shortest
    # speed-limited time, a whole number of 2 DT so that the peak of the quintic (tau = 1/2) is a sample
    q_slip = q.copy(); q_slip[[1, 4]] += 0.3; q_slip[[7, 10]] -= 0.3                   # joint keyframes, not body_shift: feet drag
    q_deep = q.copy(); q_deep[[1, 4, 7, 10]] += 0.9; q_deep[[2, 5, 8, 11]] -= 1.0       # belly on the floor
    up = ml.foot_paths(m, q, {'FL': ml.line(f, f + [0, 0, 0.05])}, 0.8)
    land = ml.foot_paths(m, up.q[-1], {'FL': ml.line(f + [0, 0, 0.05], f + [0, 0, 0.02])}, 0.8, stance=UP3)
    T_FAST[0] = T_fast
    return {'joint_limit': ml.interpolate(q, q_lim, 2.0), 'joint_speed': ml.interpolate(q, q_fast, T_fast),
            'reachable': ml.foot_paths(m, q, {'FL': ml.line(f, f + [0.45, 0, 0])}, 1.5),
            'stance_slip': ml.interpolate(q, q_slip, 1.5),
            'touchdown': up.then(land).then(ml.hold(land.q[-1], 0.3)),                  # FL lands 20 mm above the floor
            'self_collision': ml.foot_paths(m, q, {'FL': ml.line(f, FR + [0, 0.02, 0])}, 1.5),   # FL foot onto the FR foot
            'body_ground': ml.interpolate(q, q_deep, 2.0),
            'com_margin': up.then(ml.hold(up.q[-1], 0.3, UP3)),                         # lift FL with no CoM shift
            'grf': ml.body_shift(m, q, [((0, 0, -0.10), 0.20)]),
            'torque': ml.body_shift(m, q, [((0, 0, -0.10), 0.09)])}


def feasible_plans(m, d):
    """[(name, ok)] for five plans that are feasible by construction; the robot executes com_shift and return_to_stand between."""
    q = d.qpos[7:19].copy()
    c, s = np.cos(np.radians(10)), np.sin(np.radians(10))
    Ry = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    F = [foot(m, q, i) for i in range(4)]
    out = [('crouch 0.10 m in 1.2 s', ml.body_shift(m, q, [((0, 0, -0.10), 1.2)])),
           ('pitch 10 deg', ml.foot_paths(m, q, {l: ml.line(F[i], Ry.T @ F[i]) for i, l in enumerate(mc.LEGS)}, 1.5, stance=(True,) * 4))]
    res = [(n, ml.check(m, d, tr)['ok']) for n, tr in out]
    shifted = ml.run_skill(m, d, ml.com_shift('FL'))
    if shifted['status'] == 'success':
        for name, make, T in (('FL lift 0.05 m, step 0.01 m', lambda p0: ml.line(p0, p0 + [0.01, 0, 0]), 0.5), ('FL circle', lambda p0: ml.circle(p0, 0.03), 2.0)):
            tr, _ = mc.gesture_plan(m, d.qpos[7:19].copy(), 'FL', make, T)
            res.append((name, ml.check(m, d, tr)['ok']))
        ml.run_skill(m, d, ml.return_to_stand())
    else:
        res += [('FL lift 0.05 m, step 0.01 m', False), ('FL circle', False)]
    shifted = ml.run_skill(m, d, ml.com_shift('FR'))
    if shifted['status'] == 'success':
        tr, _ = mc.gesture_plan(m, d.qpos[7:19].copy(), 'FR', lambda p0: ml.mirror_curve(ml.circle(p0 * FLIP, 0.03)), 2.0)
        res.append(('FR circle (mirror)', ml.check(m, d, tr)['ok']))
        ml.run_skill(m, d, ml.return_to_stand())
    else:
        res.append(('FR circle (mirror)', False))
    return res


def seed_fn(m, d, cond, rec, entry):
    q = d.qpos[7:19].copy()
    plans, hit, rejected, moved, hits = infeasible_plans(m, q), 0, 0, 0.0, np.zeros((10, 10), int)
    for j, (name, tr) in enumerate(plans.items()):
        before, t_before = d.qpos.copy(), float(d.time)
        r = ml.run_skill(m, d, ml.Skill(f'bad_{name}', lambda m, d, tr=tr: tr))
        moved = max(moved, float(np.abs(d.qpos - before).max()), abs(float(d.time) - t_before))
        got = r.get('reason', '').split(', ') if r['status'] == 'infeasible' else []
        rejected += r['status'] == 'infeasible'
        hit += name in got
        hits[j] = [c in got for c in CHECKS]
    # the speed check against the closed form, on the joint_speed plan
    rep = ml.check(m, d, plans['joint_speed'])
    q_fast = plans['joint_speed'].q[-1]
    speed_formula = 1.875 * np.max(np.abs(q_fast - q) / np.tile(QD_MAX, 4)) / T_FAST[0]
    # shortest crouch the feet support: bisect the duration of the 0.10 m crouch on the grf check
    lo, hi, curve = 0.10, 0.50, []
    for _ in range(12):
        T = 0.5 * (lo + hi); r = ml.check(m, d, ml.body_shift(m, q, [((0, 0, -0.10), T)]))
        curve.append((T, r['worst']['grf']))
        lo, hi = (T, hi) if r['worst']['grf'] > 0.02 else (lo, T)
    dc = float(r['com'][0, 2] - r['com'][:, 2].min())
    T_formula = float(np.sqrt(5.774 * dc / G))
    ok = feasible_plans(m, d)
    return dict(n_infeasible_rejected=int(rejected), intended_check_hit_rate=hit / len(plans), false_reject_count=int(sum(not o for _, o in ok)),
                moved_before_reject_m=moved, speed_formula_error=float(abs(rep['worst']['joint_speed'] / speed_formula - 1)),
                grf_bound_error=float(abs(0.5 * (lo + hi) / T_formula - 1)), T_bisect_s=0.5 * (lo + hi), T_formula_s=T_formula,
                false_rejects=[n for n, o in ok if not o], _hits=hits, _curve=np.array(sorted(curve)), _T=T_formula)


def figure(rows, entry, measured, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.8))
    r = rows[0]
    ax[0].imshow(r['_hits'], cmap='Blues', vmin=0, vmax=1.5, aspect='auto')
    for j in range(10):
        ax[0].add_patch(plt.Rectangle((j - 0.5, j - 0.5), 1, 1, fill=False, ec=fs.C['plan'], lw=1.4))
    ax[0].set_xticks(range(10), CHECKS, rotation=70, ha='right', fontsize=6.5); ax[0].set_yticks(range(10), [f'plan {c}' for c in CHECKS], fontsize=6.5)
    ax[0].set(title=f'seed {r["seed"]}: checks that failed (box = intended)')
    ax[2].semilogy(r['_curve'][:, 0], np.maximum(r['_curve'][:, 1], 1e-4), 'o-', color=fs.C['est'], ms=3, lw=0.8, label='check: grf residual')
    ax[2].axhline(0.02, color=fs.C['bad'], lw=0.8, ls=':'); ax[2].axvline(r['_T'], color=fs.C['plan'], lw=1.2, label='$\\sqrt{5.774\\,dc/g}$')
    ax[2].set(xlabel='crouch duration (s)', ylabel='wrench residual / m g', title='shortest crouch the feet support'); ax[2].legend(fontsize=7)
    mc.ratio_panel(ax[1], rows, entry, measured)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    args.video = False                                    # a rejected plan does not move the robot: nothing to record
    return mc.seed_loop(args, seed_fn, RULES, figure, 'reject_infeasible')
