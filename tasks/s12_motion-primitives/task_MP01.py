"""MP01 save and restore a joint configuration (keyframes).

Per seed: capture the standing posture A, lower the body 0.06 m (body_shift) and capture the posture B the robot reached,
save both as named keyframes to a JSON file, load the file again, restore 'stand' by a joint-space move from the measured
posture (motionlab.keyframes), hold 0.5 s. Also: a file with a wrong frame must be refused on load, and a name that is not in
the file must be refused on use."""
import json
import pathlib
import sys
import tempfile

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import mp_common as mc  # noqa: E402
mc.pin('29f6f0013635')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
ml, sim, fs = mc.ml, mc.sim, mc.fs

DROP, T_MOVE, T_HOLD = 0.06, 1.2, 0.5
RULES = dict(success_rate='min', n_falls='sum', keyframe_roundtrip_error_rad='max', restore_joint_error_rad='max',
             restore_height_error_m='max', restore_stance_slip_m='max', max_foot_slip_m='max', joint_rms_error_rad='max',
             contact_consistency='min', bad_file_rejected='all', unknown_name_rejected='all')


def seed_fn(m, d, cond, rec, entry):
    A, zA = ml.capture(m, d), float(d.qpos[2])
    lower = ml.Skill('lower', lambda m, d: ml.body_shift(m, d.qpos[7:19].copy(), [((0, 0, -DROP), T_MOVE)]))
    r1 = ml.run_skill(m, d, lower, rec)
    B = ml.capture(m, d)
    with tempfile.TemporaryDirectory() as tmp:
        f = pathlib.Path(tmp) / 'frames.json'
        ml.save_keyframes(f, {'stand': A, 'low': B})
        frames = ml.load_keyframes(f)
        roundtrip = max(np.abs(frames['stand'] - A).max(), np.abs(frames['low'] - B).max())
        raw = json.loads(f.read_text()); raw['frames']['low'] = raw['frames']['low'][:11]    # one angle missing
        f.write_text(json.dumps(raw))
        try:
            ml.load_keyframes(f); bad = False
        except ValueError:
            bad = True
    try:
        ml.keyframes(B, [('sit', 1.0)], frames); unknown = False
    except KeyError:
        unknown = True
    restore = ml.Skill('restore', lambda m, d: ml.keyframes(d.qpos[7:19].copy(), [('stand', T_MOVE), ('stand', T_HOLD)], frames))
    nominal = ml.check(m, d, ml.keyframes(d.qpos[7:19].copy(), [(sim.Q_STAND, T_MOVE)]))['worst']['stance_slip']
    r2 = ml.run_skill(m, d, restore, rec)
    if r2['status'] != 'success':
        return dict(success_rate=0.0, n_falls=int(r2.get('metrics', {}).get('fell', False)), reason=r2['reason'])
    k = r2['metrics']
    ok, fell = mc.run_ok([r1, r2])
    return dict(success_rate=float(ok), n_falls=int(fell), keyframe_roundtrip_error_rad=float(roundtrip),
                restore_joint_error_rad=float(np.abs(ml.capture(m, d) - A).max()),
                restore_height_error_m=abs(float(d.qpos[2]) - zA),
                restore_stance_slip_m=float(r2['feasibility']['worst']['stance_slip']),
                max_foot_slip_m=k['max_foot_slip_m'], joint_rms_error_rad=k['joint_rms_error_rad'],
                contact_consistency=k['contact_consistency'], bad_file_rejected=bad, unknown_name_rejected=unknown,
                nominal_restore_slip_m=float(nominal),                       # reported, not judged (README, failure analysis)
                _t=mc.stitch([r1, r2], lambda g: g['t'])[1], _z=mc.stitch([r1, r2], lambda g: g['base'][:, 2])[1],
                _err=np.abs(ml.capture(m, d) - A))


def figure(rows, entry, measured, path):
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    for r in rows:
        if '_z' in r:
            ax[0].plot(np.arange(len(r['_z'])) * ml.DT, r['_z'], color=fs.C['gt'], lw=0.8)
            ax[2].scatter(np.arange(12) + np.random.default_rng(r['seed']).uniform(-0.2, 0.2), r['_err'] * 1e3, s=8, color=fs.C['est'])
    ax[0].set(xlabel='time since the first skill (s)', ylabel='base height (m)', title='lower, then restore from the file')
    ax[2].axhline(entry['checks']['restore_joint_error_rad']['max'] * 1e3, color=fs.C['bad'], lw=0.8, ls=':')
    ax[2].set_xticks(range(12), [f'{l} {j}' for l in ('FL', 'FR', 'RL', 'RR') for j in 'htc'], fontsize=6.5)
    ax[2].set(ylabel='|q - q saved| (mrad)', title='restored joint error after 0.5 s hold')
    mc.ratio_panel(ax[1], rows, entry, measured)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def run(args):
    return mc.seed_loop(args, seed_fn, RULES, figure, 'save_restore')
