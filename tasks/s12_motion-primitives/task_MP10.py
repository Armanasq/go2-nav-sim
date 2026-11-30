"""MP10 blend two movements smoothly (trajectory blending).

a: body down 0.06 m in 1.2 s; b: body sideways 0.04 m from a's end posture in 1.2 s, both with the feet planted (body_shift);
blended with a 0.5 s quintic overlap (ml.blend). Plan numbers: endpoints, the largest velocity step per sample against
max|qdd| DT for the quintic weight and for a linear weight (positive control), the joint speed at the middle of the overlap.
Robot numbers: the blended execution against a, then b as two separate skills (stop and go)."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import mp_common as mc  # noqa: E402
mc.pin('29f6f0013635')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
ml, fs = mc.ml, mc.fs

DOWN, SIDE, T_MOVE, OVERLAP = (0, 0, -0.06), (0, 0.04, 0), 1.2, 0.5
RULES = dict(success_rate='min', n_falls='sum', blend_endpoint_error_rad='max', blend_velocity_jump_ratio='max',
             linear_blend_jump_ratio='min', junction_speed_ratio='min', plan_stance_slip_m='max', time_saved_s='min',
             joint_rms_error_rad='max', max_foot_slip_m='max', peak_torque_frac='max', contact_consistency='min')


def plans(m, q):
    a = ml.body_shift(m, q, [(DOWN, T_MOVE)])
    return a, ml.body_shift(m, a.q[-1], [(SIDE, T_MOVE)])


def jump(tr):
    return float(np.abs(np.diff(tr.qd, axis=0)).max())


def seed_fn(m, d, cond, rec, entry):
    a, b = plans(m, d.qpos[7:19].copy())
    bl, lin = ml.blend(a, b, OVERLAP), ml.blend(a, b, OVERLAP, kind='linear')
    bound = float(np.abs(bl.qdd).max() * ml.DT)
    speed = np.linalg.norm(bl.qd, axis=1)
    mid = int(np.argmin(np.abs(bl.t - (a.duration - OVERLAP / 2))))
    row = dict(blend_endpoint_error_rad=float(max(np.abs(bl.q[0] - a.q[0]).max(), np.abs(bl.q[-1] - b.q[-1]).max())),
               blend_velocity_jump_ratio=jump(bl) / bound, linear_blend_jump_ratio=jump(lin) / bound,
               junction_speed_ratio=float(speed[mid] / speed.max()))
    fb = lambda m, d: ml.blend(*plans(m, d.qpos[7:19].copy()), OVERLAP)                          # noqa: E731
    fa = lambda m, d: ml.body_shift(m, d.qpos[7:19].copy(), [(DOWN, T_MOVE)])                    # noqa: E731
    fs_ = lambda m, d: ml.body_shift(m, d.qpos[7:19].copy(), [(SIDE, T_MOVE)])                   # noqa: E731
    res = [ml.run_skill(m, d, ml.Skill('blend', fb), rec)]
    if res[0]['status'] == 'success':
        res.append(ml.run_skill(m, d, ml.return_to_stand()))
    for name, f in (('a', fa), ('b', fs_)):
        if all(r['status'] == 'success' for r in res):
            res.append(ml.run_skill(m, d, ml.Skill(f'stop_and_go_{name}', f)))
    if all(r['status'] == 'success' for r in res):
        res.append(ml.run_skill(m, d, ml.return_to_stand()))
    ok, fell = mc.run_ok(res)
    if not ok or len(res) < 5:
        return dict(row, success_rate=0.0, n_falls=int(fell), reason=[f"{r['skill']}: {r['status']} {r['reason']}" for r in res])
    ks = [r['metrics'] for r in res]
    row.update(success_rate=1.0, n_falls=int(fell), plan_stance_slip_m=float(res[0]['feasibility']['worst']['stance_slip']),
               time_saved_s=float(ks[2]['completion_s'] + ks[3]['completion_s'] - ks[0]['completion_s']),
               joint_rms_error_rad=max(k['joint_rms_error_rad'] for k in ks), max_foot_slip_m=max(k['max_foot_slip_m'] for k in ks),
               peak_torque_frac=max(k['peak_torque_frac'] for k in ks), contact_consistency=min(k['contact_consistency'] for k in ks),
               completion_blend_s=ks[0]['completion_s'], completion_stop_and_go_s=ks[2]['completion_s'] + ks[3]['completion_s'],
               _plan=(bl.t, bl.qd[:, 5], lin.qd[:, 5], a.duration - OVERLAP, a.duration),
               _run=mc.stitch(res[:1], lambda g: g['base'][:, 1]) + mc.stitch(res[2:4], lambda g: g['base'][:, 1]))
    return row


def figure(rows, entry, measured, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    r = next((r for r in rows if '_plan' in r), None)
    if r is not None:
        t, qd, ql, t0, t1 = r['_plan']
        ax[0].axvspan(t0, t1, color=fs.C['plan'], alpha=0.15, label='overlap')
        ax[0].plot(t, ql, color=fs.C['bad'], lw=0.9, label='linear weight'); ax[0].plot(t, qd, color=fs.C['est'], lw=1.2, label='quintic weight')
        ax[0].set(xlabel='time (s)', ylabel='FL knee reference speed (rad/s)', title=f'seed {r["seed"]}: planned speed'); ax[0].legend(fontsize=7)
        (tb, yb), (ts, ys) = r['_run'][:2], r['_run'][2:]
        ax[2].plot(tb, yb * 1e3, color=fs.C['est'], lw=1.0, label='blended'); ax[2].plot(ts, ys * 1e3, color=fs.C['gt'], lw=1.0, label='stop and go')
        ax[2].set(xlabel='time since the first skill (s)', ylabel='base y (mm)', title='measured body motion'); ax[2].legend(fontsize=7)
    mc.ratio_panel(ax[1], rows, entry, measured)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    return mc.seed_loop(args, seed_fn, RULES, figure, 'blend')
