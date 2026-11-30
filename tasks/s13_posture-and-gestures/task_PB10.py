"""PB10 handshake gesture: impedance control. The front-left foot is a spring (K_c, D) that reaches a compliant "hand", pushes
delta beyond the touching position, holds 2 s, withdraws and lowers; the other three legs carry the robot (module 07 stance
computed torque on a module 08 centre-of-mass shift).

Plan (a motionlab Traj, checked by ml.check before anything moves): com shift 1.0 s, raise the FL foot to P0 (30 mm short of the
touching position, on the hand's centre line) 1.0 s, a hold of 3.4 s during which the impedance controller drives the FL foot,
lower 0.7 s, body back 0.9 s. During the hold segment the FL joint rows of the stance computed torque are replaced by

    tau_FL = g(q) + b dq + J^T [ K_c (x_d - x) - D xdot ]          (module 07 impedance, leg level)

x_d(t) moves from P0 to the touching position + delta and back (quintic), x_d,y,z fixed on the hand's centre line. D is the
critical damping of the foot's operational-space inertia, D = 2 zeta sqrt(K_c) Lambda^(1/2) (module 07 opspace inertia).
The joints carry Coulomb friction (0.2 N m each, about 1.7 N at the foot along x), so the impedance law alone settles at 1.8 N, not
3 N (results/PB10_delta_sweep.json). Two outer terms close the gap while holding: a force feedback kf (F_ref - F_sensed) added to the
commanded foot force, and a slow trim ki that integrates the force error into delta. The 'no hand' report is the controller's own
flag: the filtered foot force never exceeded 1 N. The commanded push never exceeds STROKE (0.05 m) beyond the touching position.

run(args) -> {'measured', 'per_seed', 'outputs', 'feasibility', 'details'}. Thresholds, seeds, conditions: acceptance.json['PB10']."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(HERE), str(ROOT / 'skills'), str(ROOT / 'modules')]
import motionlab as ml  # noqa: E402  (puts the module folders on sys.path)
import balance as B  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import scenes  # noqa: E402
import sim  # noqa: E402
from dynamics import Tree  # noqa: E402
from motionlab.trajectory import com_offset, foot_paths, hold, line  # noqa: E402

STATUS = 'built'
# ---- design numbers (README, PB10 Theory) -------------------------------------------------------------------------------
K_C, ZETA = 300.0, 1.0                         # N/m foot stiffness (cartesian, isotropic), damping ratio of the foot spring
DELTA, PRE, STROKE = 0.03, 0.03, 0.05          # m: push beyond the touching position, start short of it, stroke limit beyond it
F_REF = 3.0                                    # N, the regulated force K_c k_h delta / (K_c + k_h)
KF = 1.0                                       # force feedback gain (commanded force += kf (F_ref - F_measured)) while holding
KI = 0.02                                      # m / (N s), outer force trim gain (0 = pure impedance)
T_COM, T_RAISE, T_APP, T_HOLD, T_WD, T_LOWER, T_BACK = 1.0, 1.0, 0.8, 2.0, 0.6, 0.7, 0.9
T_IMP = T_APP + T_HOLD + T_WD
F_TOUCH = 1.0                                  # N, contact = foot force above this (the acceptance threshold for continuity)
B_JOINT = 2.0                                  # joint damping the stance computed torque cancels (joint_ct default b)
CT = dict(wn=20.0, zeta=1.0)                   # module 07 STANCE_CT for the three stance legs
FOOT_R = 0.022


def quintic(u):
    u = np.clip(u, 0.0, 1.0)
    return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5


class Handshake:
    """One run's geometry, plan and controller. world = 'handshake' (hand present) or 'plain' (no hand)."""

    def __init__(self, m, d, with_hand=True, ki=KI, k_c=K_C, delta=DELTA, kf=KF):
        self.m, self.with_hand, self.ki, self.k_c, self.delta, self.kf = m, with_hand, ki, k_c, delta, kf
        self.p0, _, self.R0 = sim.base_pose(d)
        self.q0 = d.qpos[7:].copy()
        self.hand_home = scenes.HAND0.copy()
        self.r_foot = float(m.geom_size[sim.index(m).feet[0], 0])
        # touching position of the foot centre, world frame, approach along +x on the hand's centre line
        self.touch_w = self.hand_home - np.array([self.r_foot + scenes.HAND_R, 0.0, 0.0])
        self.disp = com_offset(m, self.q0, 'FL', margin=0.04)
        self.log = None

    # ---- plan ----------------------------------------------------------------------------------------------------------
    def plan(self, m, d):
        L = ml.trajectory.legs(m)
        seg1 = ml.body_shift(m, self.q0, [(self.disp, T_COM)])
        p_shift = self.p0 + self.R0 @ self.disp                              # base origin after the shift (feet planted)
        self.base_after = p_shift
        P0 = self.R0.T @ (self.touch_w - np.array([PRE, 0, 0]) - p_shift)    # base frame
        f1 = L[0].fk(seg1.q[-1][:3])
        seg2 = foot_paths(m, seg1.q[-1], {'FL': line(f1, P0)}, T_RAISE)
        seg3 = hold(seg2.q[-1], T_IMP, stance=(False, True, True, True))
        seg4 = foot_paths(m, seg3.q[-1], {'FL': line(P0, f1)}, T_LOWER)
        seg5 = ml.body_shift(m, seg4.q[-1], [(-self.disp, T_BACK)])
        self.P0, self.f_plant = P0, f1
        self.t_a = T_COM + T_RAISE                                           # impedance phase starts
        return seg1.then(seg2).then(seg3).then(seg4).then(seg5)

    # ---- controller ------------------------------------------------------------------------------------------------------
    def controller(self, aux):
        ct_factory = ml.joint_ct(**CT)

        def make(m, ref):
            T, idx = Tree(m), sim.index(m)
            L = ml.trajectory.legs(m)[0]
            st = dict(t0=None, delta=self.delta, Ff=0.0)
            s_dir = self.R0.T @ np.array([1.0, 0.0, 0.0])                    # stroke direction in the (start) base frame

            def phase(d):
                if st['t0'] is None:
                    st['t0'] = d.time
                tr = d.time - st['t0'] - self.t_a
                return tr, 0.0 <= tr <= T_IMP

            def ref_ct(d):
                """The plan's reference, except that while the impedance law drives FL the stance computed torque is told FL is
                where it is (zero error, zero acceleration): the plan's P0 hold would otherwise be taken as a large FL acceleration."""
                q_d, v_d, a_d, stn = ref(d)
                if phase(d)[1]:
                    q_d, v_d, a_d = q_d.copy(), v_d.copy(), a_d.copy()
                    q_d[0:3], v_d[0:3], a_d[0:3] = d.qpos[7:10], d.qvel[6:9], 0.0
                return q_d, v_d, a_d, stn
            ct = ct_factory(m, ref_ct)

            def target(t_rel):
                """Base-frame impedance target at time t_rel into the impedance phase."""
                s = quintic(t_rel / T_APP) * (1.0 - quintic((t_rel - T_APP - T_HOLD) / T_WD))
                return self.P0 + s * (PRE + st['delta']) * s_dir

            def ctrl(m, d):
                tau = ct(m, d)
                t = d.time
                tr, on = phase(d)
                if not on:
                    return tau
                q_full = d.qpos.copy(); q = d.qpos[7:10]; dq = d.qvel[6:9]
                # force the foot feels (sensor): magnitude of the contact force on the FL foot sphere
                F = sim.foot_forces(m, d)[0]
                Fn = float(np.linalg.norm(F))
                st['Fs'] = float(-F @ np.array([1.0, 0, 0]))
                st['Ff'] += (Fn - st['Ff']) * 0.01
                aux['reported'] = aux.get('reported', False) or st['Ff'] > F_TOUCH   # the skill's own contact report
                                           # 20 ms low pass at the 2 ms step
                if self.ki and tr >= T_APP and tr <= T_APP + T_HOLD and st['Ff'] > F_TOUCH:
                    st['delta'] += self.ki * (F_REF - st['Ff']) * m.opt.timestep
                    st['delta'] = float(np.clip(st['delta'], 0.0, STROKE))
                xd = target(tr)
                # impedance
                J = L.jacobian(q)
                x = L.fk(q)
                Lam = np.linalg.inv(J @ np.linalg.inv(T.crba(q_full)[6:9, 6:9]) @ J.T)
                w, V = np.linalg.eigh(Lam)
                D = 2 * ZETA * np.sqrt(self.k_c) * (V * np.sqrt(w)) @ V.T
                g = T.gravity_torque(q_full)[6:9]
                tau = tau.copy()
                f_cmd = self.k_c * (xd - x) - D @ (J @ dq)
                if self.kf and tr >= T_APP and tr <= T_APP + T_HOLD and st['Ff'] > F_TOUCH:
                    f_cmd = f_cmd + self.kf * (F_REF - st['Fs']) * s_dir
                tau[0:3] = g + B_JOINT * dq + J.T @ f_cmd
                aux['xd'].append((t, *xd)); aux['x'].append((t, *x))
                return tau
            return ctrl
        return make

    def skill(self, aux):
        return ml.Skill('handshake', self.plan, self.controller(aux), safety=ml.Safety(max_tilt_deg=25.0, min_base_height=0.10),
                        timeout=1.0, tol=0.03)


def run_one(seed, conditions, with_hand=True, rec_factory=None, ki=KI, k_c=K_C, delta=DELTA, kf=KF):
    """One handshake from perturbed_start(seed) in world handshake (hand) or plain. Returns (result, aux, extra metrics)."""
    if with_hand:
        with scenes.world('handshake'):
            m, d, cond = ml.perturbed_start(seed, conditions)
    else:
        m, d, cond = ml.perturbed_start(seed, conditions)
    hs = Handshake(m, d, with_hand, ki, k_c, delta, kf)
    aux = dict(xd=[], x=[], hand=[], t=[], Ffoot=[], Fhand=[], pfoot=[], Fz=[], com=[], margin=[], Tcom=Tree(m))
    hand = scenes.Hand(m, d) if with_hand else None
    idx = sim.index(m)

    def runner(m_, d_, ctrl, dur, on_step=None):
        t0 = d_.time

        def step(m_, d_):
            Fh = hand.step(m_, d_) if hand else np.zeros(3)
            aux['t'].append(d_.time - t0); aux['Ffoot'].append(sim.foot_forces(m_, d_)[0].copy())
            aux['Fhand'].append(Fh.copy()); aux['hand'].append(hand.x.copy() if hand else np.zeros(3))
            aux['pfoot'].append(sim.foot_positions(m_, d_)[0].copy()); aux['Fz'].append(sim.foot_forces(m_, d_)[:, 2].copy())
            if len(aux['t']) % 5 == 0:
                c = B.com(aux['Tcom'], d_.qpos)
                on = aux['Fz'][-1] > 12.0
                mg = B.margin(c, B.hull(sim.foot_positions(m_, d_)[on])) if on.sum() >= 3 else -1.0
                aux['margin'].append((d_.time - t0, mg, on.sum()))
            return on_step(m_, d_)
        return sim.run(m_, d_, ctrl, dur, on_step=step)
    skill = hs.skill(aux)
    rec = rec_factory(m) if rec_factory else None
    res = ml.run_skill(m, d, skill, rec, runner=runner)
    if rec is not None:
        res['video'] = rec.close(); res['still'] = rec.still(d, pathlib.Path(res['video']).with_suffix('.png')) if res['video'] else None
        rec.__exit__()
    return res, aux, hs, cond


def imp_w(t, hs):
    return (t >= hs.t_a) & (t <= hs.t_a + T_IMP)


def analyse(res, aux, hs, with_hand=True):
    """Handshake measures from one run (README, Measurement)."""
    t = np.array(aux['t']); out = {}
    Ff = np.linalg.norm(np.array(aux['Ffoot']), axis=1); Fh = np.linalg.norm(np.array(aux['Fhand']), axis=1)
    hx = np.linalg.norm(np.array(aux['hand']), axis=1)
    t_h0 = hs.t_a + T_APP                                                # hold window starts when the approach ends
    win = (t >= t_h0) & (t < t_h0 + T_HOLD)
    last = (t >= t_h0 + T_HOLD - 1.0) & (t < t_h0 + T_HOLD)
    out['contact_established'] = bool(aux.get('reported', False))        # reported by the controller from the foot force
    out['sensor_vs_hand_max_diff_N'] = float(np.abs(Ff - Fh)[imp_w(t, hs)].max())
    out['steady_force_N'] = float(Ff[last].mean()); out['steady_hand_force_N'] = float(Fh[last].mean())
    out['steady_force_error_frac'] = abs(out['steady_force_N'] - F_REF) / F_REF
    imp = (t >= hs.t_a) & (t <= hs.t_a + T_IMP)                          # foot in the air, impedance law active
    out['peak_force_N'] = float(Ff[imp].max()); out['peak_hand_force_N'] = float(Fh.max())
    out['hand_displacement_m'] = float(hx[last].mean())
    out['hand_displacement_error_m'] = abs(out['hand_displacement_m'] - F_REF / scenes.HAND_K)
    out['contact_continuity_frac'] = float((Ff[win] > F_TOUCH).mean())
    mg = np.array(aux['margin'])
    lifted = mg[:, 2] == 3
    out['min_com_margin_m'] = float(mg[lifted, 1].min()) if lifted.any() else float('nan')
    Fz = np.array(aux['Fz'])
    sw = (Fz[:, 0] < 12.0)
    out['stance_foot_min_Fz_N'] = float(Fz[sw][:, 1:].min()) if sw.any() else float('nan')
    out['total_s'] = res['metrics']['completion_s'] if res.get('metrics') else None
    # reach beyond the touching position along +x (foot centre), over the impedance phase
    px = np.array(aux['pfoot'])[:, 0] - hs.touch_w[0]
    out['max_reach_beyond_touch_m'] = float(px.max())
    return out


def figure(runs, miss, path):
    """Four panels: force on the hand, foot reach with and without the hand, hand displacement, CoM margin (all seeds, 1 = target)."""
    fig, ax = plt.subplots(1, 4, figsize=(15, 3.4))
    r0 = runs[0]; hs = r0['hs']; ta = hs.t_a
    for r in runs:
        t = np.array(r['aux']['t']); a = r['aux']
        F = np.linalg.norm(np.array(a['Ffoot']), axis=1)
        ax[0].plot(t, np.where(imp_w(t, r['hs']), F, np.nan), color=fs.C['gt'], lw=0.8)      # floor contacts before and after are not the hand's
        ax[2].plot(t, np.linalg.norm(np.array(a['hand']), axis=1) * 1e3, color=fs.C['est'], lw=0.8)
        mg = np.array(a['margin']); ax[3].plot(mg[:, 0], np.where(mg[:, 2] == 3, mg[:, 1], np.nan) * 1e3, color=fs.C['gt'], lw=0.8)
    for x in ax[:3]:
        x.axvspan(ta, ta + T_APP, color=fs.C['fill']); x.axvspan(ta + T_APP + T_HOLD, ta + T_IMP, color=fs.C['fill'])
    ax[0].axhline(F_REF, color=fs.C['plan'], ls='--', lw=0.8); ax[0].axhline(6.0, color=fs.C['bad'], ls=':', lw=0.8)
    ax[0].text(0.1, F_REF + 0.15, '3 N target', fontsize=7, color=fs.C['plan']); ax[0].text(0.1, 6.15, '6 N limit', fontsize=7, color=fs.C['bad'])
    ax[0].set(xlabel='time (s)', ylabel='force on the foot (N)', title=f'foot force while reaching, {len(runs)} seeds', ylim=(0, 7))
    for lab, rr, col in (('hand present', r0, fs.C['est']), ('no hand', miss[0], fs.C['gt'])):
        a = rr['aux']; ax[1].plot(a['t'], (np.array(a['pfoot'])[:, 0] - rr['hs'].touch_w[0]) * 1e3, color=col, lw=1.0, label=lab)
    ax[1].axhline(0, color=fs.C['plan'], ls='--', lw=0.8); ax[1].axhline(60, color=fs.C['bad'], ls=':', lw=0.8)
    ax[1].text(0.1, 2, 'touching position', fontsize=7, color=fs.C['plan']); ax[1].text(0.1, 62, '60 mm overshoot limit', fontsize=7, color=fs.C['bad'])
    ax[1].set(xlabel='time (s)', ylabel='foot beyond touching (mm)', title='reach, seed 0', ylim=(-45, 75)); ax[1].legend(loc='center left', fontsize=7)
    ax[2].axhline(1e3 * F_REF / scenes.HAND_K, color=fs.C['plan'], ls='--', lw=0.8)
    ax[2].set(xlabel='time (s)', ylabel='hand displacement (mm)', title='hand about its home (20 mm target)')
    ax[3].axhline(25, color=fs.C['bad'], ls=':', lw=0.8)
    ax[3].set(xlabel='time (s)', ylabel='CoM margin (mm)', title='margin, three feet down', ylim=(0, None))
    fs.save(fig, path); plt.close(fig)


def run(args):
    entry = args.entry; cond = entry['conditions']; seeds = entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_handshake.mp4'
    rec = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.3, azimuth=130, elevation=-10, contacts=True)) \
        if args.video else None
    runs, miss = [], []
    for s in seeds:
        res, aux, hs, c = run_one(s, cond, True, rec if s == seeds[0] else None)
        res.update(an=analyse(res, aux, hs, True), aux=aux, hs=hs, cond=c); runs.append(res)
        res2, aux2, hs2, c2 = run_one(s, cond, False)
        res2.update(an=analyse(res2, aux2, hs2, False), aux=aux2, hs=hs2, cond=c2); miss.append(res2)
        print(s, res['status'], res['reason'], {k: round(v, 4) if isinstance(v, float) else v for k, v in res['an'].items()},
              '| miss', res2['status'], round(res2['an']['max_reach_beyond_touch_m'], 4), flush=True)
    an = [r['an'] for r in runs]
    meas = dict(success_rate=float(np.mean([r['status'] == 'success' for r in runs])),
                n_falls=int(sum(r['metrics']['fell'] for r in runs if r.get('metrics'))), n_seeds=len(runs),
                contact_established=all(a['contact_established'] for a in an),
                steady_force_error_frac=max(a['steady_force_error_frac'] for a in an),
                peak_force_N=max(a['peak_force_N'] for a in an),
                hand_displacement_error_m=max(a['hand_displacement_error_m'] for a in an),
                contact_continuity_frac=min(a['contact_continuity_frac'] for a in an),
                min_com_margin_m=min(a['min_com_margin_m'] for a in an),
                stance_foot_min_Fz_N=min(a['stance_foot_min_Fz_N'] for a in an),
                no_contact_reported=all(not r['an']['contact_established'] for r in miss) and all(r['status'] == 'success' for r in miss),
                miss_overshoot_m=max(r['an']['max_reach_beyond_touch_m'] for r in miss),
                total_s=max(a['total_s'] for a in an if a['total_s'] is not None))
    name = f'{args.id}_handshake' + ('' if args.split == 'heldout' else '_tuning')
    figure(runs, miss, args.figures / name)
    per_seed = [dict(seed=r['cond']['seed'], friction_scale=r['cond']['friction_scale'], payload_kg=r['cond']['payload_kg'],
                     status=r['status'], reason=r['reason'], **r['an']) for r in runs]
    outputs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=meas, per_seed=per_seed, outputs=outputs, details=dict(
        miss=[dict(seed=r['cond']['seed'], status=r['status'], **r['an']) for r in miss]))
