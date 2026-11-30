"""FR07 Recover from a belly-down posture: stand up from scenes.fallen(seed, "prone"), then hold the stand for 3 s.

Two motionlab skills in sequence. 'getup': quintic joint move from the measured joints to Q_STAND (module 04 joint space, 2 s)
under joint_pdg (module 07), handed over when a gate (the standing predicate with a 0.25 m height) has held 0.3 s to the module 09 stand gait
(module 08 GRF QP) which holds the stand; recovery_s is when the full predicate (four feet above 12 N, tilt below 5 deg, speed below 0.05 m/s,
base at least 0.27 m) has held for 1 s; the run ends 3 s later. Scored from the simulator true state.
Standalone: python task_FR07.py --split tuning|heldout [--video]   (or run.py FR07)"""
import argparse
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills')); sys.path.insert(0, str(HERE))
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import scenes as S  # noqa: E402
from common import quat_to_R  # noqa: E402

T_UP, HOLD_S, HOLD_AFTER_S, MAX_STAND_S = 2.0, 1.0, 3.0, 9.0   # s: lie-to-stand plan, predicate hold that defines recovery_s, scored hold after it, cap
Z_GATE, GATE_S = 0.25, 0.3             # the get-up hands over to the stand gait when the gate (height 0.25 m) has held 0.3 s
Z_MIN, F_ON, V_MAX = 0.27, 12.0, 0.05  # standing predicate: base height (m), foot force (N), base speed (m/s)
KP, KD = 120.0, 3.0                     # joint PD gains (module 07 defaults 60, 2; doubled, see notes)

MEASURED = {
    "success_rate": "fraction of seeds whose skill returned status success and whose true posture is standing at the end",
    "final_height_m": "base height at the end of the run, worst seed, m (minimum over seeds)",
    "final_tilt_deg": "true tilt at the end, degrees (maximum over seeds)",
    "final_min_foot_force_N": "smallest of the four vertical foot forces at the end, N (minimum over seeds)",
    "final_speed_ms": "base speed at the end, m/s (maximum over seeds)",
    "hold_max_tilt_deg": "largest true tilt in the 3 s after done, degrees",
    "recovery_s": "time from the start of the skill to the first instant the standing predicate holds for 1 s (maximum over seeds)",
    "peak_torque_frac": "largest |tau| / tau_max over the run and joints, maximum over seeds",
    "n_refalls": "seeds in which the true posture was not standing at some time after the first standing instant"
}


class Tracker:
    """Per-step ground-truth record (rec callback of run_skill). Two timers on the standing predicate: `since` for the full
    predicate (acceptance), `since_gate` for the weaker gate that ends the get-up (height 0.25 m, not 0.27 m)."""
    def __init__(self):
        self.rows, self.since, self.since_gate, self.t_first, self.t_done = [], None, None, None, None

    def __call__(self, m, d):
        Fz = sim.foot_forces(m, d)[:, 2]
        tilt, speed = S.true_tilt_deg(d), float(np.linalg.norm(d.qvel[:3]))
        base = bool(Fz.min() > F_ON and tilt < S.STAND_TILT_DEG and speed < V_MAX)
        ok, gate = base and d.qpos[2] >= Z_MIN, base and d.qpos[2] >= Z_GATE
        self.since = (d.time if self.since is None else self.since) if ok else None
        self.since_gate = (d.time if self.since_gate is None else self.since_gate) if gate else None
        if ok and self.t_first is None:
            self.t_first = d.time
        if ok and self.t_done is None and d.time - self.since >= HOLD_S:
            self.t_done = d.time
        self.rows.append([d.time, d.qpos[2], tilt, speed, Fz.min(), ok, S.true_posture(d) == 'standing'])


def skills(tr, kp=KP, kd=KD):
    def plan(m, d):
        q0 = d.qpos[7:].copy()
        return ml.interpolate(q0, sim.Q_STAND, T_UP)
    getup = ml.Skill('fr07_getup', plan, ml.joint_pdg(kp, kd), precondition=ml.anything, timeout=3.0,
                     done=lambda m, d, info: tr.since_gate is not None and d.time - tr.since_gate >= GATE_S,
                     safety=ml.Safety(max_tilt_deg=25.0, min_base_height=0.03, body_ground=False, max_speed_frac=1.0))
    stand = ml.Skill('fr07_stand', None, ml.locomotion('stand'), precondition=ml.anything, duration=MAX_STAND_S, timeout=0.0,
                     done=lambda m, d, info: tr.t_done is not None and d.time - tr.t_done >= HOLD_AFTER_S,
                     safety=ml.Safety(max_tilt_deg=25.0, min_base_height=0.15, body_ground=False))
    return getup, stand


def trial(seed, entry, rec=None, kp=KP, kd=KD):
    m, d, cond = S.fallen(seed, 'prone', entry.get('conditions'))
    tr = Tracker()
    def both(m, d):
        tr(m, d)
        if rec is not None:
            rec(m, d)
    getup, stand = skills(tr, kp, kd)
    t0 = d.time
    r1 = ml.run_skill(m, d, getup, both, feasibility=False)
    t_handover = d.time
    r2 = ml.run_skill(m, d, stand, both, feasibility=False) if r1['status'] == 'success' else None
    A = np.array(tr.rows)
    stood = tr.t_done is not None
    after = A[A[:, 0] >= (tr.t_first if tr.t_first is not None else np.inf)]
    end = A[A[:, 0] > A[-1, 0] - 0.1]                    # last 0.1 s
    hold = A[A[:, 0] > tr.t_done] if stood else A[:0]
    pk = max(r['metrics']['peak_torque_frac'] for r in (r1, r2) if r is not None)
    last = r1 if r2 is None else r2
    met = dict(status=last['status'], reason=last['reason'], getup_status=r1['status'], standing_at_end=bool(A[-1, 6]),
               final_height_m=float(end[:, 1].min()), final_tilt_deg=float(end[:, 2].max()),
               final_min_foot_force_N=float(end[:, 4].min()), final_speed_ms=float(end[:, 3].max()),
               hold_max_tilt_deg=float(hold[:, 2].max()) if len(hold) else float('nan'),
               recovery_s=float(tr.t_done - t0) if stood else float('inf'),
               handover_s=float(t_handover - t0), t_first_stand_s=None if tr.t_first is None else float(tr.t_first - t0),
               peak_torque_frac=float(pk), refall=bool(len(after) and not after[:, 6].all()))
    return dict(m=m, d=d, cond=cond, A=A, t0=t0, t_done=tr.t_done, t_handover=t_handover, metrics=met, r1=r1, r2=r2)


def run(args):
    entry, seeds = args.entry, args.entry[f'{args.split}_seeds']
    res = []
    vname = 'FR07_belly_down_getup' + ('' if args.split == 'heldout' else '_tuning')
    for s in seeds:
        rec = None
        if args.video and s == seeds[0]:
            m0, _, _ = S.scene(s)
            rec = sim.Recorder(m0, args.media / f'{vname}.mp4', width=960, height=540, distance=1.7, azimuth=150,
                               elevation=-18, contacts=True)
        r = trial(s, entry, rec=rec)
        if rec is not None:
            rec.m = r['m']; rec.close(); rec.still(r['d'], args.media / f'{vname}.png'); rec.__exit__()
        res.append(r)
    k = [r['metrics'] for r in res]
    measured = dict(
        success_rate=float(np.mean([x['status'] == 'success' and x['standing_at_end'] for x in k])),
        final_height_m=min(x['final_height_m'] for x in k), final_tilt_deg=max(x['final_tilt_deg'] for x in k),
        final_min_foot_force_N=min(x['final_min_foot_force_N'] for x in k), final_speed_ms=max(x['final_speed_ms'] for x in k),
        hold_max_tilt_deg=max(x['hold_max_tilt_deg'] for x in k), recovery_s=max(x['recovery_s'] for x in k),
        peak_torque_frac=max(x['peak_torque_frac'] for x in k), n_refalls=int(sum(x['refall'] for x in k)))
    per_seed = [dict(seed=int(s), friction_scale=r['cond']['friction_scale'], payload_kg=r['cond']['payload_kg'], yaw=r['cond']['yaw'],
                     attempts=r['cond']['attempts'], metrics=r['metrics']) for s, r in zip(seeds, res)]
    out = []
    try:
        name = 'FR07_belly_down_getup' + ('' if args.split == 'heldout' else '_tuning')
        figure(res, args.figures / name); out.append(f'figures/{name}.png')
    except Exception as e:  # noqa: BLE001
        print('figure failed:', e)
    if args.video:
        out += [f'media/{vname}.mp4', f'media/{vname}.png']
    return dict(measured=measured, per_seed=per_seed, outputs=out)


def figure(res, path):
    import matplotlib.pyplot as plt
    import figstyle as fs
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.6))
    for r in res:
        A = r['A']; t = A[:, 0] - r['t0']
        ax[0].plot(t, A[:, 1], color=fs.C['gt'], lw=0.8); ax[1].plot(t, A[:, 2], color=fs.C['est'], lw=0.8)
        ax[2].plot(t, A[:, 4], color=fs.C['est2'], lw=0.8)
    for a in ax:
        a.axvline(T_UP, color=fs.C['plan'], ls=':', lw=1)
    ax[0].axhline(Z_MIN, color=fs.C['bad'], ls=':', lw=0.8); ax[1].axhline(5, color=fs.C['bad'], ls=':', lw=0.8)
    ax[2].axhline(F_ON, color=fs.C['bad'], ls=':', lw=0.8)
    ax[0].set(xlabel='time (s)', ylabel='base height (m)', title=f'base height, {len(res)} seeds')
    ax[1].set(xlabel='time (s)', ylabel='tilt (deg)', title='true tilt', ylim=(0, 15))
    ax[2].set(xlabel='time (s)', ylabel='smallest foot force (N)', title='weakest foot (12 N = loaded)')
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


if __name__ == '__main__':
    import json
    ap = argparse.ArgumentParser(); ap.add_argument('--split', default='tuning'); ap.add_argument('--video', action='store_true')
    a = ap.parse_args()
    acc = json.loads((HERE / 'acceptance.json').read_text())['FR07']
    out = run(argparse.Namespace(id='FR07', split=a.split, video=a.video, entry=acc, figures=HERE / 'figures', media=HERE / 'media'))
    print(json.dumps(out['measured'], indent=1)); print(ml.judge(acc['checks'], out['measured'])[1])
