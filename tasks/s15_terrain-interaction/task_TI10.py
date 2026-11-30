"""TI10 recover from foot slip (contact estimation). Scene of our own: a split-friction lane (scenes/TI10_ice.xml, the right half
of the lane from x = 0.30 m to 1.60 m at a friction coefficient drawn from 0.10 to 0.20; scenes/TI10_dry.xml is the same lane
without the ice, the control). The robot trots at 0.20 m/s (module 09 gait through motionlab.locomotion). A detector reads encoders,
the gyro and the foot forces only: for the two stance feet of a trot pair, the base-frame foot velocity u_i = J_i dq_i + w x f_i
(the same for both feet when neither slips, equal to minus the base velocity), flagged when |u_i - u_j| > V_SLIP for 20 ms
after both feet have carried more than 12 N for 50 ms. On a flag the skill is cancelled and the abort controller is module 09's
'stand' gait with its friction pyramid set to the friction measured at the flag, min over the two feet of |f_t| / f_n."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402
import motionlab as ml  # noqa: E402
import mujoco  # noqa: E402
import sim  # noqa: E402

REUSES = ('motionlab.locomotion', 'motionlab.run_skill', 'module 09 gaits stand and trot', 'module 04 Leg.jacobian')
V_CMD, T_RUN, ABORT_HOLD_S = 0.20, 4.0, 2.5      # m/s trot command, s of the run, s of the stand after the flag
MU_ICE = (0.10, 0.20)
V_SLIP, T_SLIP, T_LOAD, F_LOAD = 0.10, 0.020, 0.050, 12.0   # m/s, s, s, N (module 06 F_ON)
X_ICE = (0.30, 1.60)


def lane_scene(mu_ice=None, name='TI10_dry'):
    """Left half (y > 0) and the approach: the stage default friction (the foot's, 0.8). Right half from X_ICE[0] to X_ICE[1]: ice."""
    box = lambda n, x0, x1, y0, y1, fr='': (f'<geom name="{n}" type="box" size="{(x1 - x0) / 2:.3f} {(y1 - y0) / 2:.3f} 0.25" '  # noqa: E731
                                              f'pos="{(x0 + x1) / 2:.3f} {(y0 + y1) / 2:.3f} -0.25" rgba="0.55 0.5 0.42 1"{fr}/>')
    geoms = [box('left', -2, 3.5, 0, 1.5), box('right_in', -2, X_ICE[0], -1.5, 0), box('right_out', X_ICE[1], 3.5, -1.5, 0)]
    geoms.append(box('right_mid', *X_ICE, -1.5, 0, ti.friction_attr(mu_ice) if mu_ice else ''))
    return ti.write_scene(name, geoms, floor_z=-0.5)


def nominal_scene():
    lane_scene(None)
    return lane_scene(0.15, 'TI10_ice')


class Detector:
    """monitor(m, d, name, t): the slip flag, the truth onset of a slip, and the friction estimate. Cancels the skill on the flag."""

    def __init__(self, m, est):
        self.legs, self.idx, self.est = ml.legs(m), sim.index(m), est
        self.age, self.hot, self.t_flag, self.t_truth, self.truth_age = np.zeros(4), 0.0, None, None, np.zeros(4)
        self.feet = self.idx.feet

    def __call__(self, m, d, name, t):
        dt = m.opt.timestep
        F = sim.foot_forces(m, d)
        on = F[:, 2] > F_LOAD
        self.age = np.where(on, self.age + dt, 0.0)
        q, qd, w = d.qpos[7:19], d.qvel[6:18], d.qvel[3:6]
        u = np.array([self.legs[i].jacobian(q[3 * i:3 * i + 3]) @ qd[3 * i:3 * i + 3] + np.cross(w, self.legs[i].fk(q[3 * i:3 * i + 3]))
                      for i in range(4)])
        st = np.flatnonzero(self.age > T_LOAD)
        bad = len(st) >= 2 and max(np.linalg.norm(u[a] - u[b]) for a in st for b in st if a < b) > V_SLIP
        self.hot = self.hot + dt if bad else 0.0
        if self.t_truth is None:                                  # truth: contact-point speed of a loaded foot
            v6 = np.zeros(6)
            for i in np.flatnonzero(self.age > T_LOAD):
                mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_GEOM, int(self.feet[i]), v6, 0)
                if np.hypot(v6[3] - v6[1] * ti.R_FOOT, v6[4] + v6[0] * ti.R_FOOT) > V_SLIP / 2:   # v + w x (0, 0, -R), world frame; a flag needs |s_i - s_j| > V_SLIP, so one of the two feet slips faster than V_SLIP / 2
                    self.truth_age[i] += dt
                    if self.truth_age[i] > T_SLIP:
                        self.t_truth = t
                else:
                    self.truth_age[i] = 0.0
        if self.hot > T_SLIP and self.t_flag is None:
            self.t_flag = t
            r = [np.hypot(*F[i, :2]) / F[i, 2] for i in st]
            self.est['mu'] = float(max(0.05, min(r)))
            return 'cancel'
        return None


def trial(scene, seed, entry, rec=None):
    with ti.in_scene(scene):
        m, d, cond = ml.perturbed_start(seed, entry['conditions'])
    est = dict(mu=0.57)
    det = Detector(m, est)
    skill = ml.Skill('trot_on_split_mu', None, ml.locomotion('trot', (V_CMD, 0.0, 0.0)), duration=T_RUN,
                     abort=lambda m_, ref: ml.locomotion('stand', (0.0, 0.0, 0.0), mu=est['mu'] / np.sqrt(2))(m_, ref),
                     safety=ml.Safety(abort_hold_s=ABORT_HOLD_S))
    r = ml.run_skill(m, d, skill, rec, monitor=det)
    R = sim.base_pose(d)[2]
    k = r['metrics']
    row = dict(status=r['status'], flagged=det.t_flag is not None, t_flag_s=det.t_flag, t_truth_s=det.t_truth, mu_hat=est['mu'],
               fell=bool(k['fell']), max_tilt_deg=k['max_tilt_deg'], final_speed_m_s=float(np.linalg.norm(d.qvel[:2])),
               yaw_deviation_deg=float(abs(np.degrees(np.arctan2(R[1, 0], R[0, 0])))),
               friction_scale=cond['friction_scale'], payload_kg=cond['payload_kg'])
    if det.t_flag is not None:
        j = int(np.searchsorted(r['log']['t'], det.t_flag))
        row['stop_distance_m'] = float(r['log']['base'][j:, 0].max() - r['log']['base'][j, 0])   # peak forward excursion after the flag
    return row


def run(args):
    entry, seeds = args.entry, args.entry[f'{args.split}_seeds']
    dry = lane_scene(None)
    rows, per_seed = [], []
    for s in seeds:
        mu = round(float(np.random.default_rng(s).uniform(*MU_ICE)), 3)
        ice = trial(lane_scene(mu, f'TI10_ice_s{s}'), s, entry)
        ctl = trial(dry, s, entry)
        lat = (ice['t_flag_s'] - ice['t_truth_s']) if ice['flagged'] and ice['t_truth_s'] is not None else None
        early = bool(ice['flagged'] and (ice['t_truth_s'] is None or ice['t_flag_s'] < ice['t_truth_s']))
        rows.append(dict(detected=ice['flagged'] and not early, latency=lat, false_alarms=int(ctl['flagged']) + int(early),
                         fell=ice['fell'] or ctl['fell'], **{k: ice.get(k) for k in ('max_tilt_deg', 'final_speed_m_s', 'yaw_deviation_deg',
                                                                                       'stop_distance_m')}))
        per_seed.append(dict(seed=int(s), mu_ice=mu, ice=ice, control=ctl))
        print(f'  seed {s}: mu {mu}: flagged {ice["flagged"]} at {ice["t_flag_s"]}, truth onset {ice["t_truth_s"]}, control flagged {ctl["flagged"]}', flush=True)
    measured = ti.worst([dict(r, detection_latency_s=r['latency']) for r in rows],
                        lower=('detection_latency_s', 'max_tilt_deg', 'stop_distance_m', 'final_speed_m_s', 'yaw_deviation_deg'))
    measured.update(detection_rate=float(np.mean([r['detected'] for r in rows])), n_false_alarms=int(sum(r['false_alarms'] for r in rows)),
                    n_falls=int(sum(r['fell'] for r in rows)))
    name = f'{args.id}_{args.split}'
    ti.threshold_figure([dict(r, detection_latency_s=r['latency']) for r in rows], entry, args.figures / name,
                        f'{args.id} per seed, 1 = threshold ({args.split})')
    return dict(measured=measured, per_seed=per_seed, outputs=[f'figures/{name}.png'])
