"""Module 11 experiment: proprioceptive estimation on the trotting MuJoCo Go2 (module 09's controller).

1. record(): MuJoCo runs the module 09 trot over a fixed command profile. Every physics step logs the state the sensors saw
   (MuJoCo computes sensors, contacts and geom poses before it integrates, so they are paired with the state *before* the
   step), the IMU readings at the `imu` site, foot forces and foot-sphere positions.
2. sensors(): module 06's noise models turn the log into what an estimator receives (gyro and accelerometer with bias random
   walk at 250 Hz, 14-bit encoders with backward-difference rates, noisy foot forces through a hysteresis contact detector).
3. The estimators of estimation.py run offline on that stream and are scored against the log.
Writes results.json, figures/ and media/."""
import contextlib, fcntl, importlib.util, json, pathlib, sys, time
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
sys.path += [str(HERE.parent / 'm09_locomotion'), str(HERE.parent / 'm06_sensors')]
import sim  # noqa: E402
import mujoco  # noqa: E402
from common import LEGS, quat_to_R  # noqa: E402
import estimation as E  # noqa: E402
import locomotion as L  # noqa: E402                                     (module 09)
import sensors as S  # noqa: E402                                        (module 06)
_spec = importlib.util.spec_from_file_location('m09_validate', HERE.parent / 'm09_locomotion' / 'validate.py')
V09 = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V09)

FIG, MEDIA = HERE / 'figures', HERE / 'media'
DT = 0.002                         # physics step
CTRL_DT = 0.004                    # module 09 control rate
IMU_DIV = S.IMU_RATE_DIV           # IMU every 2nd step: 250 Hz (module 06)
SETTLE = 0.5
# command profile of the main course (vx, vy, wz in the heading frame), rate limited by module 09's profile()
COURSE = [(3.0, (0.4, 0.0, 0.0)), (5.0, (0.4, 0.0, 0.5)), (3.0, (0.2, 0.2, 0.0)), (4.0, (0.5, 0.0, -0.4)),
          (3.0, (0.0, 0.0, 0.8)), (2.0, (0.0, 0.0, 0.0))]
SLIP = dict(t0=3.0, t1=5.0, mu=0.3, cmd=[(8.0, (0.4, 0.0, 0.0))])     # foot friction 0.8 -> 0.3 for 2 s (0.2 falls)
CALIB = [(5.0, (0.5, 0.0, 0.0))]   # straight trot used only to fit the rolling radius
# module 06's configured sensors (its validate.py): MEMS-class densities, 14-bit encoders, 3 N force noise, 12/3 N hysteresis
GYRO = dict(N=1.0e-4, K=2.0e-5, q=np.deg2rad(2000) / 32768, limit=np.deg2rad(2000))
ACC = dict(N=1.0e-3, K=1.0e-4, q=16 * 9.81 / 32768, limit=16 * 9.81)
ENC_RES = 2 * np.pi / 2 ** 14
SIGMA_F, F_ON, F_OFF = 3.0, 12.0, 3.0
B0_SD = (5e-3, 0.1)                # initial bias sd (rad/s, m/s^2): sampled per seed, and the filters' prior


def render_lock():
    return V09.render_lock()


# ---- 1. simulation log ------------------------------------------------------------------------------------------------------

def record(segments, friction=None, gait='trot'):
    """Module 09 trot over `segments`; returns a dict of arrays at the 500 Hz physics rate. friction = (t0, t1, mu): foot
    friction lowered to mu between t0 and t1 (times after the trot starts)."""
    m, d = S.build_model()
    sim.place_on_ground(m, d)
    c = L.Locomotion(m, L.gaits()['stand'])
    sim.run(m, d, c, SETTLE, CTRL_DT)
    t0 = d.time
    c.gait = V09.shifted(L.gaits()[gait], t0)
    cmd = V09.profile(segments)
    dur = sum(s for s, _ in segments)
    sl = S.sensor_slices(m)
    idx = sim.index(m)
    mu0 = m.geom_friction[idx.feet, 0].copy()
    prev = [d.qpos.copy(), d.qvel.copy(), d.time]
    rows, v6 = [], np.zeros(6)

    def foot_vel():
        out = []
        for g in idx.feet:                                   # world velocity of the sphere centre, from MuJoCo's cvel
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_GEOM, int(g), v6, 0); out.append(v6[3:].copy())
        return np.concatenate(out)

    def ctrl(m, d):
        t = d.time - t0
        c.cmd[:] = cmd(t)
        if friction is not None:
            m.geom_friction[idx.feet, 0] = friction[2] if friction[0] <= t < friction[1] else mu0
        return c(m, d)

    def on_step(m, d):
        q, v, tk = prev
        # sensordata, contacts and geom_xpos belong to the state before this step (q, v), not to d.qpos
        rows.append(np.concatenate([[tk - t0], q, v, d.sensordata[sl['gyro']], d.sensordata[sl['acc']],
                                    sim.foot_forces(m, d).ravel(), d.geom_xpos[idx.feet].ravel(), foot_vel(), c.stance,
                                    [m.geom_friction[idx.feet[0], 0]]]))
        prev[:] = [d.qpos.copy(), d.qvel.copy(), d.time]
    sim.run(m, d, ctrl, dur, CTRL_DT, on_step)
    a = np.array(rows); out, k = {}, 0
    for name, n in (('t', 1), ('qpos', 19), ('qvel', 18), ('gyro', 3), ('acc', 3), ('F', 12), ('foot', 12),
                    ('foot_v', 12), ('stance', 4), ('mu', 1)):
        out[name] = a[:, k] if n == 1 else a[:, k:k + n]; k += n
    for key in ('F', 'foot', 'foot_v'):
        out[key] = out[key].reshape(-1, 4, 3)
    out['stance'] = out['stance'].astype(bool)
    out['R'] = np.array([quat_to_R(x[3:7]) for x in out['qpos']])
    legs = E.Legs(m)
    # ground truth of the IMU frame: p_imu = p + R r_imu, v_imu = v + R (w x r_imu)
    out['p'] = out['qpos'][:, :3] + out['R'] @ legs.r_imu
    out['w'] = out['qvel'][:, 3:6]
    out['v'] = out['qvel'][:, :3] + np.einsum('kij,kj->ki', out['R'], np.cross(out['w'], legs.r_imu))
    out['q'], out['dq'] = out['qpos'][:, 7:], out['qvel'][:, 6:]
    out['model'] = m
    return out


# ---- 2. sensors ---------------------------------------------------------------------------------------------------------------

def hold_after(flags, n):
    """Contact accepted only after n consecutive samples of detected contact (the settling delay)."""
    out = np.zeros_like(flags)
    run = np.zeros(flags.shape[1], int)
    for k in range(len(flags)):
        run = np.where(flags[k], run + 1, 0); out[k] = run > n
    return out


def decimate(x, imu):
    """IMU sample j from the physics samples of its interval [j, j + IMU_DIV): 'mean' integrates them (what a delta-velocity
    output does), 'pick' keeps the first one (sampling without an anti-alias filter)."""
    n = len(x) // IMU_DIV * IMU_DIV
    if imu == 'pick':
        return x[:n:IMU_DIV]
    return x[:n].reshape(-1, IMU_DIV, *x.shape[1:]).mean(1)


def sensors(log, seed, settle=0.0, contact='force', imu='mean'):
    """What the estimator receives, at the IMU rate (every IMU_DIV-th physics sample). Truth is subsampled alongside.
    contact: 'force' (noisy foot force, module 06 hysteresis 12 / 3 N), 'schedule' (the gait clock), 'truth' (Fz > 1 N).
    settle: seconds of detected contact before a foot is used. imu: see decimate()."""
    rng = np.random.default_rng(seed)
    k = np.arange(0, len(log['t']) // IMU_DIV * IMU_DIV, IMU_DIV)
    dt = IMU_DIV * DT
    bg0, ba0 = rng.normal(0, B0_SD[0], 3), rng.normal(0, B0_SD[1], 3)
    gy, bg = S.Inertial(N=GYRO['N'], K=GYRO['K'], q=GYRO['q'], limit=GYRO['limit'], b0=bg0).corrupt(
        decimate(log['gyro'], imu), dt, rng)
    ac, ba = S.Inertial(N=ACC['N'], K=ACC['K'], q=ACC['q'], limit=ACC['limit'], b0=ba0).corrupt(
        decimate(log['acc'], imu), dt, rng)
    qm, dqm = S.encoder(log['q'], ENC_RES, DT)                       # 500 Hz encoders, backward difference
    dqm[0] = 0.0
    Fz = log['F'][:, :, 2]
    Fm = Fz + SIGMA_F * rng.standard_normal(Fz.shape)                # measured foot force (drawn last: other streams unchanged)
    if contact == 'force':
        flags = S.detect_contact(Fm, F_ON, F_OFF)
    elif contact == 'schedule':
        flags = log['stance'].copy()
    else:
        flags = Fz > 1.0
    flags = hold_after(flags, int(round(settle / DT)))
    return dict(t=log['t'][k], dt=dt, gyro=gy, acc=ac, q=qm[k], dq=dqm[k], contact=flags[k], bg=bg, ba=ba,
                R=log['R'][k], p=log['p'][k], v=log['v'][k], foot=log['foot'][k], Fz=Fz[k], Fz_meas=Fm[k], foot_v=log['foot_v'][k],
                w=log['w'][k], q_true=log['q'][k], dq_true=log['dq'][k])


# ---- 3. estimators on the stream --------------------------------------------------------------------------------------------

def init_state(s, seed, sd_att=np.deg2rad([2, 2, 2]), sd_v=0.1):
    """Initial estimate = truth perturbed by a draw from the prior (so that NEES is meaningful), biases zero."""
    rng = np.random.default_rng(10_000 + seed)
    R0 = s['R'][0] @ E.exp_so3(rng.normal(0, 1, 3) * sd_att)
    v0 = s['v'][0] + rng.normal(0, sd_v, 3)
    return R0, v0, s['p'][0].copy()


def run_legodo(legs, s, R0=None, r_roll=0.0, true_inputs=False, kappa=0.0):
    """Leg odometry along the stream. true_inputs: exact gyro, joint angles, rates and foot force (the model error alone)."""
    R0 = s['R'][0] if R0 is None else R0
    lo = E.LegOdometry(legs, R0, s['p'][0].copy(), r_roll, kappa=kappa)
    n = len(s['t']); P, Rs = np.zeros((n, 3)), np.zeros((n, 3, 3))
    for k in range(n):
        P[k], Rs[k] = lo.p, lo.R
        if true_inputs:
            lo.step(s['w'][k], s['q_true'][k], s['dq_true'][k], s['contact'][k], s['dt'], s['Fz'][k])
        else:
            lo.step(s['gyro'][k], s['q'][k], s['dq'][k], s['contact'][k], s['dt'], s['Fz_meas'][k])
    return dict(p=P, R=Rs)


def run_filter(cls, legs, s, seed=0, noise=None, r_roll=0.0, slip_chi2=None, init=None, P0=None, ba0=np.zeros(3)):
    """Filter along the stream: estimate at sample k uses the IMU up to k - 1 and the kinematics at k. Returns estimates,
    1-sigma diagonals, errors in the filter's coordinates and NEES per block."""
    noise = noise or E.Noise()
    R0, v0, p0 = init or init_state(s, seed)
    kind = 'qekf' if cls is E.QEKF else 'inekf'
    flt = cls(legs, noise, R0, v0, p0, E.make_P0(kind) if P0 is None else P0, ba0=ba0, r_roll=r_roll, slip_chi2=slip_chi2)
    n = len(s['t'])
    out = {k: np.zeros((n, 3)) for k in ('p', 'v', 'bg', 'ba')}
    out['R'] = np.zeros((n, 3, 3)); out['sd'] = np.zeros((n, E.NS)); out['e'] = np.zeros((n, E.NS))
    out['slip'] = np.zeros((n, 4), bool); out['active'] = np.zeros((n, 4), bool)
    out['nees'] = {b: np.zeros(n) for b in ('att', 'v', 'p', 'bg', 'ba', 'attv', 'base')}
    out['yaw_sd'] = np.zeros(n)
    B = flt.blocks()
    for k in range(n):
        if k:
            flt.step(s['gyro'][k - 1], s['acc'][k - 1], s['q'][k], s['dq'][k], s['contact'][k], s['dt'])
        out['p'][k], out['v'][k], out['R'][k], out['bg'][k], out['ba'][k] = flt.p, flt.v, flt.R, flt.bg, flt.ba
        out['sd'][k] = np.sqrt(np.diag(flt.P)); out['slip'][k] = flt.slip; out['active'][k] = flt.active
        e = flt.error(s['R'][k], s['v'][k], s['p'][k], s['foot'][k], s['bg'][k], s['ba'][k]); out['e'][k] = e
        for b, ix in (('att', B['att']), ('v', B['v']), ('p', B['p']), ('bg', B['bg']), ('ba', B['ba'])):
            out['nees'][b][k] = E.nees(e[ix], flt.P[ix, ix])
        ix = np.r_[np.arange(9)]
        out['nees']['base'][k] = E.nees(e[ix], flt.P[np.ix_(ix, ix)])
        ix = np.r_[np.arange(B['att'].start, B['att'].stop), np.arange(B['v'].start, B['v'].stop)]
        out['nees']['attv'][k] = E.nees(e[ix], flt.P[np.ix_(ix, ix)])
        # yaw variance about world z: QEKF error is body-frame, so map it with R
        Pa = flt.P[B['att'], B['att']]
        if kind == 'qekf':
            Pa = flt.R @ Pa @ flt.R.T
        out['yaw_sd'][k] = np.sqrt(Pa[2, 2])
    out['flt'] = flt
    return out




# ---- acceptance -------------------------------------------------------------------------------------------------------------
# Set after the prototype runs on the same physics logs with sensor-noise seed 0 (README, Experiment); the reported numbers
# use seed 1 (single runs) and seeds 1..MC (Monte Carlo). Not moved after the final run.
MC = 8
SEED = 1
SETTLE_S = 0.06                    # contact settling delay (Theory: the soft foot rebounds for about 60 ms)
NOISE = dict(contact=0.03, fk=0.004)
SLIP_CHI2 = 9.21                   # chi-square 2 dof (horizontal foot velocity), 99 %; was 11.34 (3 dof) before the test went horizontal
ACCEPT = {
    # fundamental
    'pairing_gyro_max': ('<', 1e-12),                 # rad/s, gyro vs the state it was computed from
    'legvel_identity_max_mps': ('<', 1e-9),           # v = R^T v_foot - w x f - J dq against MuJoCo's foot velocity
    'umeyama_known_err': ('<', 1e-10),                # recovered (s, R, t) of an exact similarity
    'umeyama_vs_scipy_rot': ('<', 1e-10),             # rotation vs scipy Rotation.align_vectors, noisy points
    'umeyama_reflection_det': ('==', 1.0),            # det R on a mirrored point set
    'rolling_radius_m': ('in', (0.009, 0.022)),       # between the sphere-centre height and the sphere radius
    'rolling_speed_reduction': ('>', 0.2),            # settled-stance foot xy speed rms removed by the rolling term
    'legodo_settle_ate_ratio': ('<', 0.7),            # ATE with / without the 60 ms settling delay
    'legodo_rolling_ate_ratio': ('<', 0.8),           # ATE with / without the rolling term
    'legodo_best_xy_drift_pct': ('<', 3.0),           # final horizontal error / horizontal path length
    'legodo_best_z_drift_m': ('<', 0.05),             # |final z error|, best variant (delay + rolling + compliance), exact inputs
    # intermediate: QEKF
    'qekf_F_fd_rel': ('<', 1e-6),
    'qekf_H_fd_rel': ('<', 1e-4),
    'qekf_ate_m': ('<', 0.06),
    'qekf_vel_rmse_mps': ('<', 0.05),
    'qekf_tilt_rms_deg': ('<', 0.5),
    'qekf_bg_xy_err_max': ('<', 5e-4),                # rad/s at the end of the course
    'qekf_bg_z_err': ('<', 1e-3),
    'qekf_ba_xy_err_max': ('<', 0.03),                # m/s^2
    'qekf_ba_z_err': ('<', 0.02),
    'qekf_anees_attv_ratio': ('in', (0.5, 2.0)),      # Monte Carlo mean NEES / 6
    'imu_pick_ba_z_err': ('>', 0.05),                 # failure case: decimating by picking samples biases b_az
    # advanced: InEKF, consistency, observability, slip
    'inekf_loglinear_dev_max': ('<', 1e-10),          # 200 steps from a 0.6 rad error, no biases
    'inekf_F_fd_rel': ('<', 2e-4),
    'inekf_F_fd_order': ('in', (1.8, 2.2)),           # slope of the one-step error over dt: local error of a first-order scheme, dt^2
    'inekf_ate_m': ('<', 0.06),
    'inekf_vel_rmse_mps': ('<', 0.05),
    'inekf_tilt_rms_deg': ('<', 0.5),
    'inekf_anees_attv_ratio': ('in', (0.5, 2.0)),
    'inekf_yaw_drift_deg': ('<', 2.0),
    'large_init_inekf_tilt_1s_deg_max': ('<', 1.0),   # 3 draws with 30 deg roll/pitch, 1 m/s initial error
    'large_init_qekf_slower_all': ('==', 1.0),        # QEKF takes longer than the InEKF to get (and stay) under 1.2 deg in every draw
    'obs_stand_inekf': ('==', 6), 'obs_turn_inekf': ('==', 4), 'obs_turn_qekf': ('==', 3),
    'slip_precision': ('>', 0.7), 'slip_recall': ('>', 0.7), 'slip_fp_rate_normal': ('<', 0.03),
    'slip_vel_rmse_ratio': ('<', 0.7),                # velocity RMSE in the low-friction window, with / without the test
    'media_under_6MB': ('==', 1.0),
}

# Changes of an acceptance criterion after the first run (key: old criterion, new criterion, reason). The README derives each.
ACCEPT_CHANGES = {
    'inekf_F_fd_order': dict(old=('in', (0.8, 1.2)), new=('in', (1.8, 2.2)),
                             reason='the one-step error of a first-order accurate scheme is O(dt^2) (global error O(dt)); the old '
                                    'band asked for the global order of a quantity that is a local error'),
    'slip_chi2': dict(old=11.34, new=9.21, reason='setting, not a check: the slip statistic is the 2-dof horizontal one'),
}


def check(key, val):
    """True / False, or None when the check was not run (value None): a check that measured nothing cannot pass."""
    if val is None:
        return None
    op, thr = ACCEPT[key]
    if op == 'in':
        return bool(thr[0] <= val <= thr[1])
    return bool({'<': val < thr, '<=': val <= thr, '>=': val >= thr, '>': val > thr, '==': val == thr}[op])


def sub(s, k0=0, k1=None):
    n = len(s['t'])
    return {k: (v[k0:k1] if isinstance(v, np.ndarray) and len(v) == n else v) for k, v in s.items()}


def yaw_of(R):
    return np.unwrap(np.arctan2(R[..., 1, 0], R[..., 0, 0]))


def tilt_err_deg(Re, Rt):
    ge, gt = Re[:, 2, :], Rt[:, 2, :]                       # world z in body coordinates (row 2 of R)
    return np.degrees(np.arccos(np.clip((ge * gt).sum(1), -1, 1)))


def path_xy(p):
    return float(np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1).sum())


def metrics(o, s, lag=250):
    a, _ = E.ate(o['p'], s['p'])
    out = dict(ate_m=a, xy_final_m=float(np.linalg.norm(o['p'][-1, :2] - s['p'][-1, :2])),
               z_final_m=float(o['p'][-1, 2] - s['p'][-1, 2]),
               xy_drift_pct=100 * float(np.linalg.norm(o['p'][-1, :2] - s['p'][-1, :2])) / path_xy(s['p']))
    out['rpe_1s_m'], out['rpe_1s_rad'] = E.rpe(o['R'], o['p'], s['R'], s['p'], lag)
    if 'v' in o:
        out['vel_rmse_mps'] = float(np.sqrt(((o['v'] - s['v']) ** 2).sum(1).mean()))
        out['tilt_rms_deg'] = float(np.sqrt((tilt_err_deg(o['R'], s['R']) ** 2).mean()))
        ye = np.degrees(yaw_of(o['R']) - yaw_of(s['R']))
        out['yaw_final_deg'] = float(ye[-1])
        out['yaw_drift_deg'] = float(ye[-1] - ye[0])        # change of the yaw error: the initial offset is the prior's, not drift
        out['bg_err'] = (o['bg'][-1] - s['bg'][-1]).tolist(); out['ba_err'] = (o['ba'][-1] - s['ba'][-1]).tolist()
        out['anees'] = {b: float(v.mean()) for b, v in o['nees'].items()}
    return out


# ---- fundamental ------------------------------------------------------------------------------------------------------------

def pairing_checks(log):
    return dict(pairing_gyro_max=float(np.abs(log['gyro'] - log['w']).max()),
                pairing_gyro_next_state_max=float(np.abs(log['gyro'][:-1] - log['w'][1:]).max()))


def identity_check(log, legs, stride=5):
    err = 0.0
    for k in range(0, len(log['t']), stride):
        f, J, Z = legs(log['q'][k]); R = log['R'][k]
        V = E.leg_velocity(log['w'][k], f, J, log['dq'][k])
        err = max(err, float(np.abs(R.T @ log['v'][k] - (V + (R.T @ log['foot_v'][k].T).T)).max()))
    return dict(legvel_identity_max_mps=err)


def worked_example(log, legs, t=2.122, leg=0, r_roll=None):
    """The README's worked example: every term of the stance-foot velocity for one foot at one instant of the course."""
    k = int(np.searchsorted(log['t'], t)); R = log['R'][k]; i = leg; sl = slice(3 * i, 3 * i + 3)
    f, J, Z = legs(log['q'][k]); w, dq = log['w'][k], log['dq'][k]
    Om = w + Z[i] @ dq[sl]
    out = dict(t=float(log['t'][k]), Fz=float(log['F'][k, i, 2]), q=log['q'][k, sl], dq=dq[sl], f=f[i], J=J[i], w=w,
               w_cross_f=-np.cross(w, f[i]), J_dq=-J[i] @ dq[sl], v_leg=-np.cross(w, f[i]) - J[i] @ dq[sl],
               v_true=R.T @ log['v'][k], foot_v_world=log['foot_v'][k, i], Omega=Om, H_theta=E.skew(f[i]))
    if r_roll:
        out['v_roll'] = E.rolling_velocity(r_roll, w, Z[i], dq[sl], R.T @ E.EZ)
    return {k_: (v.tolist() if isinstance(v, np.ndarray) else v) for k_, v in out.items()}


def umeyama_checks(rng):
    from scipy.spatial.transform import Rotation
    X = rng.normal(size=(200, 3))
    R = Rotation.random(random_state=7).as_matrix(); t = rng.normal(size=3); s = 1.7
    s_, R_, t_ = E.umeyama(X, s * X @ R.T + t, scale=True)
    known = max(abs(s_ - s), np.abs(R_ - R).max(), np.abs(t_ - t).max())
    Y = X @ R.T + t + 0.05 * rng.normal(size=X.shape)
    _, R2, _ = E.umeyama(X, Y)
    Rs = Rotation.align_vectors(Y - Y.mean(0), X - X.mean(0))[0].as_matrix()
    Xm = X.copy(); Ym = X * [1, 1, -1]                         # a mirror image: the best proper rotation, never a reflection
    _, R3, _ = E.umeyama(Xm, Ym)
    a0, _ = E.ate(X, X @ R.T + t)
    return dict(umeyama_known_err=float(known), umeyama_vs_scipy_rot=float(np.abs(R2 - Rs).max()),
                umeyama_reflection_det=float(round(np.linalg.det(R3), 12)), ate_of_rigid_copy_m=a0)


def rebound_stats(log):
    Fz, fz, fv = log['F'][:, :, 2], log['foot'][:, :, 2], log['foot_v']
    st = Fz > F_ON
    age = np.zeros(st.shape)
    run = np.zeros(4)
    for k in range(len(st)):
        run = np.where(st[k], run + 1, 0); age[k] = run * DT
    td = np.argwhere(st[1:] & ~st[:-1]); lo = np.argwhere(~st[1:] & st[:-1])
    zmin = []
    for k, i in td:
        k1 = min(k + 40, len(fz)); zmin.append(fz[k + 1:k1, i].min())
    bins = [0, 0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.08, 0.1, 0.15, 0.25]
    table = []
    for a, b in zip(bins[:-1], bins[1:]):
        sel = st & (age > a) & (age <= b)
        table.append([a, b, int(sel.sum()), *np.sqrt((fv[sel] ** 2).mean(0)).tolist(), float(fv[sel][:, 2].mean())])
    return dict(rebound_td_z_mm=1e3 * float(np.median([fz[k + 1, i] for k, i in td])),
                rebound_min_z_mm=1e3 * float(np.median(zmin)), rebound_lo_z_mm=1e3 * float(np.median([fz[k, i] for k, i in lo])),
                rebound_table=table, touchdowns=st[1:].__and__(~st[:-1]).sum(0).tolist(),
                schedule_vs_force_agreement=float((log['stance'] == st).mean()))


def rolling_fit(log, legs, r=None):
    """Least-squares r in v_c,xy = r (Omega x e_z)_xy over settled stance samples (Fz > 12 N for 60 ms). With r given,
    no fit: the before / after speeds measure that r on this log (out of sample when r came from another log)."""
    st = hold_after(log['F'][:, :, 2] > F_ON, int(SETTLE_S / DT))
    X = np.zeros(log['foot_v'].shape)
    for k in range(len(log['t'])):
        f, J, Z = legs(log['q'][k]); R = log['R'][k]
        for i in range(4):
            X[k, i] = np.cross(R @ (log['w'][k] + Z[i] @ log['dq'][k, 3 * i:3 * i + 3]), E.EZ)
    x, y = X[st][:, :2], log['foot_v'][st][:, :2]
    r = float((x * y).sum() / (x ** 2).sum()) if r is None else r
    before, after = np.sqrt((y ** 2).sum(1).mean()), np.sqrt(((y - r * x) ** 2).sum(1).mean())
    return dict(rolling_radius_m=r, rolling_rms_before_mps=float(before), rolling_rms_after_mps=float(after),
                rolling_speed_reduction=float(1 - after / before),
                rolling_corr_x=float(np.corrcoef(x[:, 0], y[:, 0])[0, 1]), rolling_samples=int(st.sum()))


def compliance_fit(log):
    """Least-squares foot compliance kappa and rest height z0 in z_c = z0 - kappa Fz over settled stance samples (Fz > 12 N
    for 60 ms; true centre height and force). Residual rms is reported so the line can be judged."""
    st = hold_after(log['F'][:, :, 2] > F_ON, int(SETTLE_S / DT))
    z, F = log['foot'][:, :, 2][st], log['F'][:, :, 2][st]
    A = np.c_[np.ones_like(F), F]; c = np.linalg.lstsq(A, z, rcond=None)[0]
    return dict(compliance_m_per_N=float(-c[1]), compliance_rest_height_m=float(c[0]),
                compliance_resid_rms_m=float(np.sqrt(((A @ c - z) ** 2).mean())), compliance_samples=int(st.sum()))


def legodo_z_by_seed(log, legs, r_roll, kappa, seeds=(1, 2, 3, 4)):
    """Final height error of the compliant leg odometry per sensor seed, with the sensors and with exact inputs: the first
    moves with the gyro bias drawn for the seed (the attitude is integrated from the gyro alone), the second does not."""
    out = {}
    for sd in seeds:
        s = sensors(log, sd, settle=SETTLE_S)
        out[str(sd)] = dict(bg0_norm=float(np.linalg.norm(s['bg'][0])),
                            sensors_m=metrics(run_legodo(legs, s, r_roll=r_roll, kappa=kappa), s)['z_final_m'],
                            true_inputs_m=metrics(run_legodo(legs, s, r_roll=r_roll, true_inputs=True, kappa=kappa), s)['z_final_m'])
    return out


def legodo_budget(log, legs, r_roll, kappa):
    variants = {'true inputs, no delay': dict(settle=0.0, true_inputs=True, r=0.0),
                'sensors, no delay': dict(settle=0.0, r=0.0),
                'sensors, 60 ms delay': dict(settle=SETTLE_S, r=0.0),
                'sensors, delay + rolling': dict(settle=SETTLE_S, r=r_roll),
                'schedule contact, delay + rolling': dict(settle=SETTLE_S, r=r_roll, contact='schedule'),
                'sensors, delay + rolling + compliance': dict(settle=SETTLE_S, r=r_roll, kappa=kappa)}
    res, traj = {}, {}
    for name, v in variants.items():
        s = sensors(log, SEED, settle=v['settle'], contact=v.get('contact', 'force'))
        o = run_legodo(legs, s, r_roll=v['r'], true_inputs=v.get('true_inputs', False), kappa=v.get('kappa', 0.0))
        res[name] = metrics(o, s); traj[name] = o['p']
    # the model error alone: exact gyro, joints and force, so the gyro bias (which tilts the integrated attitude and turns
    # horizontal travel into height) is out of the picture
    s = sensors(log, SEED, settle=SETTLE_S)
    for name, kp in (('true inputs, delay + rolling', 0.0), ('true inputs, delay + rolling + compliance', kappa)):
        res[name] = metrics(run_legodo(legs, s, r_roll=r_roll, true_inputs=True, kappa=kp), s)
    return res, traj


# ---- intermediate and advanced: filter checks -------------------------------------------------------------------------------

def _rand_filter(cls, legs, rng):
    f = cls(legs, E.Noise(), E.exp_so3(rng.normal(size=3) * 0.5), rng.normal(size=3), rng.normal(size=3), np.eye(E.NS) * 1e-2,
            rng.normal(size=3) * 0.01, rng.normal(size=3) * 0.1)
    f.d = rng.normal(size=(4, 3))
    return f


def jacobian_checks(legs, rng, eps=1e-6):
    import copy
    out = {}
    for cls, key in ((E.QEKF, 'qekf'), (E.InEKF, 'inekf')):
        F_rel, H_rel = [], []
        for _ in range(5):
            f = _rand_filter(cls, legs, rng)
            gyro, acc = rng.normal(size=3), rng.normal(size=3) * 3 + [0, 0, 9.81]
            e0 = rng.normal(size=E.NS) * eps
            t = copy.deepcopy(f); t.correct(e0 if cls is E.QEKF else e0)     # QEKF: true = est (+) e; InEKF: est = Exp(e) true
            f.predict(gyro, acc, 0.004); t.predict(gyro, acc, 0.004)
            e1 = f.error(t.R, t.v, t.p, t.d, t.bg, t.ba)
            F_rel.append(np.abs(e1 - f._F @ e0).max() / np.abs(e0).max())
            f = _rand_filter(cls, legs, rng); fm = rng.normal(size=3) * 0.2
            r0, H, _ = f.measurement(1, fm, np.eye(3))
            t = copy.deepcopy(f); t.correct(e0)
            if cls is E.QEKF:
                rt = t.measurement(1, fm, np.eye(3))[0]; H_rel.append(np.abs((r0 - rt) - H @ e0).max() / np.abs(e0).max())
            else:
                ft = t.R.T @ (t.d[1] - t.p); z = f.measurement(1, ft, np.eye(3))[0]
                H_rel.append(np.abs(z - H @ e0).max() / np.abs(e0).max())
        out[f'{key}_F_fd_rel'] = float(max(F_rel)); out[f'{key}_H_fd_rel'] = float(max(H_rel))
    # InEKF transition error is first order in dt (bias coupling); measure the slope over dt
    errs = []
    for dt in (0.008, 0.004, 0.002, 0.001):
        r = np.random.default_rng(5); f = _rand_filter(E.InEKF, legs, r)
        gyro, acc = r.normal(size=3), r.normal(size=3) * 3 + [0, 0, 9.81]
        e0 = r.normal(size=E.NS) * eps
        t = copy.deepcopy(f); t.correct(e0)
        f.predict(gyro, acc, dt); t.predict(gyro, acc, dt)
        de = f.error(t.R, t.v, t.p, t.d, t.bg, t.ba) - f._F @ e0
        errs.append(np.abs(de).max() / np.abs(e0).max())
    out['inekf_F_fd_vs_dt'] = errs
    out['inekf_F_fd_order'] = float(np.polyfit(np.log([0.008, 0.004, 0.002, 0.001]), np.log(errs), 1)[0])
    return out


def loglinear_checks(legs, sizes=(1e-3, 1e-2, 0.1, 0.3, 0.6, 1.0), steps=200):
    """Propagate an estimate and a 'truth' with the same IMU inputs, no biases, no noise. The InEKF error after k steps
    equals (prod F) xi_0 for any size of xi_0; the QEKF error only to first order."""
    import copy
    res = {}
    for cls, key in ((E.InEKF, 'inekf'), (E.QEKF, 'qekf')):
        dev = []
        for size in sizes:
            rng = np.random.default_rng(11)
            f = _rand_filter(cls, legs, rng); f.bg[:] = 0; f.ba[:] = 0
            xi0 = np.r_[rng.normal(size=21), np.zeros(6)]; xi0 *= size / np.linalg.norm(xi0[:3])
            t = copy.deepcopy(f); t.correct(xi0)
            Fp = np.eye(E.NS)
            for k in range(steps):
                gyro, acc = rng.normal(size=3), rng.normal(size=3) * 3
                f.predict(gyro, acc, 0.004); t.predict(gyro, acc, 0.004); Fp = f._F @ Fp
            e = f.error(t.R, t.v, t.p, t.d, t.bg, t.ba)
            dev.append(float(np.abs(e - Fp @ xi0).max() / np.abs(xi0).max()))
        res[key] = dev
    return dict(loglinear_sizes_rad=list(sizes), loglinear_rel_dev=res,
                inekf_loglinear_dev_max=float(max(res['inekf'][:5])))          # sizes up to 0.6 rad


def observability(legs):
    """Empirical observability: noise-free sensors, near-zero process noise, a unit prior on every base and bias state.
    Directions whose posterior variance stays above 0.1 after the window are unobservable over that window."""
    cases = {'stand': record([(2.0, (0, 0, 0))], gait='stand'),
             'straight': record([(3.0, (0.4, 0, 0))]), 'turn': record([(3.0, (0.3, 0, 0.8))])}
    out = {}
    for name, log in cases.items():
        log.pop('model')
        s = sensors(log, 0, settle=SETTLE_S, contact='truth')
        s['gyro'], s['acc'] = decimate(log['gyro'], 'mean'), decimate(log['acc'], 'mean')
        s['bg'][:] = 0; s['ba'][:] = 0; s['q'], s['dq'] = s['q_true'], s['dq_true']
        s = sub(s, len(s['t']) // 3)
        for cls, key in ((E.InEKF, 'inekf'), (E.QEKF, 'qekf')):
            P0 = E.make_P0(key, sd_att=np.full(3, 1.0), sd_v=1.0, sd_p=1.0, sd_bg=1.0, sd_ba=1.0)
            nz = E.Noise(gyro=1e-6, acc=1e-6, gyro_rw=1e-9, acc_rw=1e-9, contact=1e-4, fk=1e-3)
            o = run_filter(cls, legs, s, 0, noise=nz, init=(s['R'][0], s['v'][0], s['p'][0]), P0=P0)
            ix = np.r_[np.arange(0, 9), np.arange(21, 27)]
            ev, U = np.linalg.eigh(o['flt'].P[np.ix_(ix, ix)])
            names = (['R'] * 3 + ['v'] * 3 + ['p'] * 3 if key == 'inekf' else ['p'] * 3 + ['v'] * 3 + ['R'] * 3) + ['bg'] * 3 + ['ba'] * 3
            dirs = []
            for j in np.flatnonzero(ev > 0.1):
                u = U[:, j]; top = np.argsort(-np.abs(u))[:2]
                dirs.append(' '.join(f'{u[t]:+.2f} {names[t]}{"xyz"[t % 3]}' for t in top))
            out[f'obs_{name}_{key}'] = int((ev > 0.1).sum())
            out[f'obs_{name}_{key}_eigs'] = np.sort(ev)[::-1].tolist()
            out[f'obs_{name}_{key}_dirs'] = dirs
    return out


def large_init(s, legs, r_roll, trials=3, sd_att=np.deg2rad([30, 30, 5]), sd_v=1.0, dur=5.0):
    s = sub(s, 0, int(dur / s['dt']))
    rng = np.random.default_rng(3)
    res, curves = [], []
    for j in range(trials):
        dth, dv = rng.normal(0, 1, 3) * sd_att, rng.normal(0, 1, 3) * sd_v
        init = (s['R'][0] @ E.exp_so3(dth), s['v'][0] + dv, s['p'][0])
        row = dict(init_tilt_deg=float(tilt_err_deg(init[0][None], s['R'][:1])[0]))
        cv = {}
        for cls, key in ((E.QEKF, 'qekf'), (E.InEKF, 'inekf')):
            o = run_filter(cls, legs, s, SEED, noise=E.Noise(**NOISE), r_roll=r_roll, init=init,
                           P0=E.make_P0(key, sd_att=sd_att, sd_v=sd_v))
            te = tilt_err_deg(o['R'], s['R']); ve = np.linalg.norm(o['v'] - s['v'], axis=1)
            k1 = int(1.0 / s['dt'])
            # control: the same start with the accelerometer-bias estimate set to the truth (README, Failure analysis)
            o_ba = run_filter(cls, legs, s, SEED, noise=E.Noise(**NOISE), r_roll=r_roll, init=init,
                              P0=E.make_P0(key, sd_att=sd_att, sd_v=sd_v), ba0=s['ba'][0])
            # time from which the tilt stays below 1.2 deg to the end of the 5 s run; None if it is above 1.2 deg at 5 s
            above = np.flatnonzero(te > 1.2); k12 = above[-1] + 1 if above.size else 0
            row[key] = dict(tilt_1s_deg=float(te[k1]), tilt_end_deg=float(te[-1]), v_err_1s=float(ve[k1]),
                            t_tilt_below_1_2deg_s=float(s['t'][k12] - s['t'][0]) if k12 < len(te) else None,
                            tilt_2s_deg=float(te[2 * k1]), tilt_2_9s_deg=float(te[int(2.9 / s['dt'])]),
                            tilt_1s_true_ba0_deg=float(tilt_err_deg(o_ba['R'][k1:k1 + 1], s['R'][k1:k1 + 1])[0]),
                            v_err_end=float(ve[-1]), nees_attv_first_s=float(o['nees']['attv'][:k1].mean()),
                            nees_attv_rest=float(o['nees']['attv'][k1:].mean()),
                            ba_err_end=(o['ba'][-1] - s['ba'][-1]).tolist(), yaw_end_deg=float(np.degrees(
                                yaw_of(o['R'])[-1] - yaw_of(s['R'])[-1])))
            cv[key] = dict(t=s['t'].copy(), tilt=te, v=ve)
        res.append(row); curves.append(cv)
    return res, curves


def slip_trial(legs, r_roll):
    log = record(SLIP['cmd'], friction=(SLIP['t0'], SLIP['t1'], SLIP['mu']))
    s = sensors(log, SEED, settle=SETTLE_S)
    truth = (s['Fz'] > F_ON) & (np.linalg.norm(s['foot_v'][:, :, :2], axis=2) > 0.1)
    acc = s['contact']
    win = (s['t'] >= SLIP['t0']) & (s['t'] < SLIP['t1'] + 0.5)
    runs = {}
    for name, chi in (('no slip test', None), ('slip test', SLIP_CHI2)):
        runs[name] = run_filter(E.InEKF, legs, s, SEED, noise=E.Noise(**NOISE), r_roll=r_roll, slip_chi2=chi)
    det = runs['slip test']['slip']
    tp = int((det & truth & acc).sum()); fp = int((det & ~truth & acc).sum()); fn = int((~det & truth & acc).sum())
    out = dict(slip_precision=tp / max(tp + fp, 1), slip_recall=tp / max(tp + fn, 1),
               slip_fp_rate_normal=float((det & acc & ~win[:, None]).sum() / max((acc & ~win[:, None]).sum(), 1)),
               slip_true_frac_window=float((truth & acc)[win].sum() / max(acc[win].sum(), 1)),
               slip_true_frac_normal=float((truth & acc)[~win].sum() / max(acc[~win].sum(), 1)),
               slip_foot_speed_p95_window=float(np.percentile(np.linalg.norm(s['foot_v'][:, :, :2], axis=2)[win][acc[win]], 95)),
               slip_foot_speed_p95_normal=float(np.percentile(np.linalg.norm(s['foot_v'][:, :, :2], axis=2)[~win][acc[~win]], 95)))
    for name, o in runs.items():
        k = 'with' if name == 'slip test' else 'without'
        out[f'slip_vel_rmse_window_{k}'] = float(np.sqrt(((o['v'][win] - s['v'][win]) ** 2).sum(1).mean()))
        out[f'slip_xy_err_end_{k}'] = float(np.linalg.norm(o['p'][-1, :2] - s['p'][-1, :2]))
        out[f'slip_nees_v_window_{k}'] = float(o['nees']['v'][win].mean())
    out['slip_vel_rmse_ratio'] = out['slip_vel_rmse_window_with'] / out['slip_vel_rmse_window_without']
    return out, log, s, runs, truth


# ---- figures ----------------------------------------------------------------------------------------------------------------

def fig_diagrams():
    import figstyle as fs
    from matplotlib.patches import Circle
    C = fs.C
    # 1. stance-foot kinematics in the sagittal plane, with the rolling sphere
    fig, ax = fs.diagram(6.6, 3.9, (-0.05, 1.25), (-0.12, 0.62))
    ax.plot([-0.05, 1.25], [0, 0], color=C['muted'], lw=1.0)
    for x in np.arange(-0.03, 1.25, 0.05):
        ax.plot([x, x - 0.03], [0, -0.03], color=C['grid'], lw=0.8)
    body = np.array([[0.15, 0.42], [0.75, 0.42], [0.75, 0.52], [0.15, 0.52], [0.15, 0.42]])
    ax.plot(*body.T, color=C['ink'], lw=1.2)
    imu = (0.42, 0.47); hip = (0.62, 0.45); knee = (0.70, 0.24); foot = (0.58, 0.035)
    ax.plot([hip[0], knee[0], foot[0]], [hip[1], knee[1], foot[1]], color=C['ink'], lw=2.2, solid_capstyle='round')
    ax.add_patch(Circle(foot, 0.035, fc=C['fill'], ec=C['ink'], lw=1.0))
    fs.frame_axes(ax, imu, length=0.09, names=('x_B', 'z_B'))
    fs.label(ax, (imu[0], imu[1] - 0.012), 'IMU frame B', xytext=(-70, -22), color=C['muted'], fontsize=8)
    fs.arrow(ax, imu, foot, color=C['ink'], lw=1.2)
    fs.label(ax, (0.50, 0.25), r'$f_i(q)$', color=C['ink'], fontsize=10)
    fs.arrow(ax, foot, (foot[0] - 0.17, foot[1]), color=C['ink'], lw=1.4)
    fs.label(ax, (foot[0] - 0.33, foot[1] + 0.045), r'$J_i(q)\dot q_i$  (foot sweeps back)', color=C['ink'], fontsize=8.5)
    fs.arrow(ax, (0.80, 0.47), (1.0, 0.47), color=C['gt'], lw=1.6)
    fs.label(ax, (0.80, 0.53), r'$R^\top v = -\omega\times f_i - J_i\dot q_i$', color=C['ink'], fontsize=9.5)
    ax.annotate('', xy=(0.47, 0.565), xytext=(0.37, 0.565),
                arrowprops=dict(arrowstyle='-|>', color=C['ink'], connectionstyle='arc3,rad=-0.5', lw=1.0))
    fs.label(ax, (0.36, 0.60), r'$\omega$ (gyro)', color=C['ink'], fontsize=8.5)
    # rolling inset
    cx, cy, r = 1.03, 0.2, 0.09
    ax.add_patch(Circle((cx, cy), r, fc=C['fill'], ec=C['ink'], lw=1.0))
    ax.plot([0.88, 1.20], [cy - r, cy - r], color=C['muted'], lw=0.8)
    ax.plot([cx, cx], [cy, cy - r], color=C['muted'], lw=0.8, ls=':')
    fs.label(ax, (cx + 0.01, cy - r / 2), r'$r$', fontsize=9)
    fs.arrow(ax, (cx, cy), (cx + 0.12, cy), color=C['ink'], lw=1.3)
    fs.label(ax, (cx + 0.03, cy + 0.035), r'$v_c = r\,\Omega\times e_z$', color=C['ink'], fontsize=8.5)
    ax.annotate('', xy=(cx + 0.05, cy + r + 0.02), xytext=(cx - 0.05, cy + r + 0.02),
                arrowprops=dict(arrowstyle='-|>', color=C['ink'], connectionstyle='arc3,rad=-0.4', lw=1.0))
    fs.label(ax, (cx - 0.07, cy + r + 0.06), r'calf rate $\Omega$', color=C['ink'], fontsize=8.5)
    fs.label(ax, (0.88, -0.07), 'rolling foot: centre moves at $v_c$', color=C['muted'], fontsize=8)
    ax.set_title('Stance-foot velocity seen from the body')
    fs.save(fig, FIG / 'diagram_leg_velocity')
    # 2. filter block diagram
    fig, ax = fs.diagram(7.6, 3.4, (0, 1.70), (0, 0.66))
    fs.box(ax, (0.01, 0.46), 0.32, 0.13, 'IMU 250 Hz\n' + r'$\tilde\omega,\ \tilde a$, mean of 2 steps', fontsize=8)
    fs.box(ax, (0.01, 0.24), 0.32, 0.13, 'encoders 500 Hz\n' + r'$q$, $\dot q$ by backward difference', fontsize=8)
    fs.box(ax, (0.01, 0.03), 0.32, 0.13, 'foot force\nhysteresis 12 / 3 N', fontsize=8)
    fs.box(ax, (0.42, 0.46), 0.38, 0.13, 'predict\n' + r'$X^+ = G\,\Phi(X)\,U(\tilde\omega - b_g,\ \tilde a - b_a)$', fontsize=8)
    fs.box(ax, (0.42, 0.24), 0.38, 0.13, r'leg FK  $f_i(q)$, $J_i(q)$' + '\n(module 04)', fontsize=8)
    fs.box(ax, (0.42, 0.03), 0.38, 0.13, 'settle 60 ms, slip test\n' + r'$\chi^2_3 > 11.3$: drop the foot', fontsize=8)
    fs.box(ax, (0.90, 0.20), 0.46, 0.42, r'contact slots $d_1 \ldots d_4$' + '\n\ntouchdown: ' + r'$d_i = p + R f_i$' + '\nupdate: '
           + r'$z = R f_i + p - d_i$' + '\n' + r'$H = [\,0\ \ 0\ \ I\ \ {-I}\,]$', fontsize=8)
    fs.box(ax, (1.44, 0.30), 0.25, 0.22, r'$R, v, p$' + '\n' + r'$b_g, b_a$' + '\nand $P$', fontsize=8.5)
    for y in (0.525, 0.305, 0.095):
        fs.arrow(ax, (0.33, y), (0.42, y))
    fs.arrow(ax, (0.80, 0.525), (0.90, 0.52)); fs.arrow(ax, (0.80, 0.305), (0.90, 0.36)); fs.arrow(ax, (0.80, 0.095), (0.90, 0.24))
    fs.arrow(ax, (1.36, 0.41), (1.44, 0.41))
    ax.set_title('Contact-aided filter: the IMU drives the prediction, each settled stance foot is an anchor')
    fs.save(fig, FIG / 'diagram_filter')


def fig_rebound(log, rb):
    import figstyle as fs
    import matplotlib.pyplot as plt
    C = fs.C
    k0 = np.searchsorted(log['t'], 1.98); k1 = np.searchsorted(log['t'], 2.24)
    t = (log['t'][k0:k1] - log['t'][k0]) * 1e3
    fig, ax = plt.subplots(1, 2, figsize=(7.4, 3.0))
    a2 = ax[0].twinx()
    ax[0].plot(t, log['foot'][k0:k1, 0, 2] * 1e3, color=C['gt'], label='FL sphere centre z')
    ax[0].axhline(22, color=C['muted'], lw=0.6, ls=':'); ax[0].text(t[-1], 22.5, 'radius 22 mm', ha='right', fontsize=7.5, color=C['muted'])
    # colours carry meaning only (MODULE_SPEC): truth is grey, so the force and the per-axis speeds (all ground truth)
    # are told apart by line style and marker, not by hue
    a2.plot(t, log['F'][k0:k1, 0, 2], color=C['ink'], lw=0.9, ls='--', label='FL normal force')
    a2.axhline(F_ON, color=C['muted'], lw=0.6, ls=':')
    a2.set_ylabel('normal force [N] (dashed)', color=C['ink']); a2.spines['right'].set_visible(True); a2.grid(False)
    ax[0].set_ylabel('foot centre height [mm] (solid)')
    ax[0].set(xlabel='time from t = 1.98 s [ms]', title='One stance of the soft foot')
    tb = np.array(rb['rebound_table'])
    mid = 1e3 * (tb[:, 0] + tb[:, 1]) / 2
    ax[1].plot(mid, tb[:, 3], 'o-', color=C['gt'], mfc='white', label='x')
    ax[1].plot(mid, tb[:, 4], 's--', color=C['gt'], mfc='white', label='y')
    ax[1].plot(mid, tb[:, 5], '^-', color=C['ink'], label='z')
    ax[1].axvline(1e3 * SETTLE_S, color=C['muted'], ls='--', lw=0.8); ax[1].text(1e3 * SETTLE_S + 3, 1.2, 'delay 60 ms', fontsize=7.5, color=C['muted'])
    ax[1].set_yscale('log')
    ax[1].set(xlabel='time since force > 12 N [ms]', ylabel='foot centre speed rms [m/s]', title='Stance foot is not still at first')
    ax[1].legend()
    fs.save(fig, FIG / 'foot_rebound')


def fig_legodo(s, res, traj):
    import figstyle as fs
    import matplotlib.pyplot as plt
    C = fs.C
    # colours carry meaning only (MODULE_SPEC): every variant is leg odometry, so all are C['est'] blue and are told apart by
    # line style, width and marker; the bars share one neutral fill and carry their name and style swatch directly
    sty = [dict(ls=':', lw=1.2), dict(ls=(0, (5, 2)), lw=1.0), dict(ls='-.', lw=1.0), dict(ls='-', lw=1.8),
           dict(ls='-', lw=0.8, marker='o', ms=2.6, mfc='white', markevery=0.06), dict(ls=(0, (3, 1, 1, 1)), lw=1.6)]
    fig, ax = plt.subplots(1, 2, figsize=(7.6, 3.4))
    ax[0].plot(*s['p'][:, :2].T, color=C['gt'], lw=2.4, label='ground truth')
    for (name, p), st in zip(traj.items(), sty):
        ax[0].plot(*p[:, :2].T, color=C['est'], label=name, **st)
    ax[0].set(xlabel='x [m]', ylabel='y [m]', title='Leg odometry, top view'); ax[0].set_aspect('equal')
    ax[0].set_xlim(-0.1, 4.6); ax[0].legend(fontsize=6.5, loc='upper right', handlelength=3.2)   # the path stays at x < 0.8 m there
    res = {n: v for n, v in res.items() if n in traj}          # the figure shows the sensor variants only
    names = list(res); y = np.arange(len(names)); top = max(res[n]['xy_drift_pct'] for n in names)
    ax[1].barh(y + 0.12, [res[n]['xy_drift_pct'] for n in names], height=0.45, color=C['fill'], edgecolor=C['muted'], lw=0.8)
    for i, (n, st) in enumerate(zip(names, sty)):
        ax[1].plot([0.05 * top, 0.3 * top], [i - 0.3] * 2, color=C['est'], **st)
        ax[1].text(0.34 * top, i - 0.3, n, va='center', fontsize=7.5, color=C['ink'])
        ax[1].text(res[n]['xy_drift_pct'] + 0.02 * top, i + 0.12, f"{res[n]['xy_drift_pct']:.1f} %   z {res[n]['z_final_m']:+.2f} m",
                   va='center', fontsize=7.5)
    ax[1].set_yticks([]); ax[1].set_ylim(len(names) - 0.4, -0.65)
    ax[1].set(xlabel='final horizontal error / path [%]', title='Error budget, one factor at a time')
    ax[1].set_xlim(0, top * 1.9)
    fs.save(fig, FIG / 'legodo_budget')


def fig_course(s, lo, q, i):
    import figstyle as fs
    import matplotlib.pyplot as plt
    C = fs.C
    fig, ax = plt.subplots(1, 2, figsize=(7.6, 3.4), gridspec_kw=dict(width_ratios=[1.1, 1]))
    ax[0].plot(*s['p'][:, :2].T, color=C['gt'], lw=2.4, label='ground truth')
    ax[0].plot(*lo['p'][:, :2].T, color=C['est'], lw=1.0, label='leg odometry')
    ax[0].plot(*q['p'][:, :2].T, color=C['est2'], lw=1.0, ls='--', label='QEKF')
    ax[0].plot(*i['p'][:, :2].T, color=C['est2'], lw=1.2, label='InEKF')
    ax[0].plot(*s['p'][0, :2], 'o', color=C['ink']); ax[0].text(*(s['p'][0, :2] + [0.05, -0.15]), 'start', fontsize=8)
    ax[0].set(xlabel='x [m]', ylabel='y [m]', title='20 s trot course, top view'); ax[0].set_aspect('equal'); ax[0].legend(fontsize=7.5)
    ax[1].plot(s['t'], s['p'][:, 2], color=C['gt'], lw=2.0, label='ground truth')
    ax[1].plot(s['t'], lo['p'][:, 2], color=C['est'], lw=1.0, label='leg odometry')
    ax[1].plot(s['t'], q['p'][:, 2], color=C['est2'], lw=1.0, ls='--', label='QEKF')
    ax[1].plot(s['t'], i['p'][:, 2], color=C['est2'], lw=1.2, label='InEKF')
    ax[1].set(xlabel='time [s]', ylabel='IMU height z [m]', title='Height: the unobserved direction drifts')
    fs.save(fig, FIG / 'course_trajectories')


def fig_errors(s, q, i):
    import figstyle as fs
    import matplotlib.pyplot as plt
    C = fs.C
    fig, ax = plt.subplots(2, 2, figsize=(7.6, 4.6), sharex=True)
    t = s['t']
    for o, ls, name in ((q, '--', 'QEKF'), (i, '-', 'InEKF')):
        ax[0, 0].plot(t, np.linalg.norm(o['p'][:, :2] - s['p'][:, :2], axis=1) * 100, color=C['est2'], ls=ls, label=name)
        ax[0, 1].plot(t, (o['v'] - s['v'])[:, 0], color=C['est2'], ls=ls, lw=0.8, label=name)
        ax[1, 0].plot(t, tilt_err_deg(o['R'], s['R']), color=C['est2'], ls=ls, lw=0.8, label=name)
        ax[1, 1].plot(t, np.degrees(yaw_of(o['R']) - yaw_of(s['R'])), color=C['est2'], ls=ls, label=name)
        ax[1, 1].fill_between(t, -3 * np.degrees(o['yaw_sd']), 3 * np.degrees(o['yaw_sd']), color=C['est2'], alpha=0.08 if ls == '-' else 0.0,
                              lw=0)
    sdv = i['sd'][:, E.JV][:, 0]
    ax[0, 1].fill_between(t, -3 * sdv, 3 * sdv, color=C['est2'], alpha=0.12, lw=0, label=r'InEKF $\pm 3\sigma$')
    ax[0, 0].set(ylabel='horizontal error [cm]', title='Position (unobservable: grows)')
    ax[0, 1].set(ylabel=r'$v_x$ error [m/s]', title='Velocity (observable: bounded)'); ax[0, 1].legend(fontsize=7)
    ax[1, 0].set(xlabel='time [s]', ylabel='tilt error [deg]', title='Roll and pitch'); ax[1, 0].legend(fontsize=7)
    ax[1, 1].set(xlabel='time [s]', ylabel='yaw error [deg]', title=r'Yaw with InEKF $\pm 3\sigma$')
    fs.save(fig, FIG / 'course_errors')


def fig_bias(s, i, pick):
    import figstyle as fs
    import matplotlib.pyplot as plt
    C = fs.C
    fig, ax = plt.subplots(2, 3, figsize=(7.8, 4.2), sharex=True)
    t = s['t']
    for r, (key, sl, unit, scale) in enumerate((('bg', E.IBG, 'mrad/s', 1e3), ('ba', E.IBA, 'm/s²', 1.0))):
        for c in range(3):
            a = ax[r, c]
            a.plot(t, s[key][:, c] * scale, color=C['gt'], lw=2.0, label='truth')
            a.plot(t, i[key][:, c] * scale, color=C['est2'], lw=1.1, label='InEKF')
            sd = i['sd'][:, sl][:, c] * scale
            a.fill_between(t, (i[key][:, c] - 3 * i['sd'][:, sl][:, c]) * scale, (i[key][:, c] + 3 * i['sd'][:, sl][:, c]) * scale,
                           color=C['est2'], alpha=0.12, lw=0)
            if key == 'ba' and c == 2:
                a.plot(t, pick['ba'][:, 2], color=C['bad'], lw=1.0, ls='--', label='QEKF, IMU picked not averaged')
            a.set_title(f'{key}_{"xyz"[c]} [{unit}]', fontsize=9)
            if r == 1:
                a.set_xlabel('time [s]')
    ax[0, 0].legend(fontsize=7); ax[1, 2].legend(fontsize=6.5, loc='lower right')
    fs.save(fig, FIG / 'bias_convergence')


def fig_nees(mc, t, dof=6):
    import figstyle as fs
    import matplotlib.pyplot as plt
    from scipy.stats import chi2
    C = fs.C
    fig, ax = plt.subplots(1, 2, figsize=(7.6, 3.1))
    lo, hi = chi2.ppf(0.025, MC * dof) / MC, chi2.ppf(0.975, MC * dof) / MC
    for key, ls in (('qekf', '--'), ('inekf', '-')):
        a = np.mean([r['nees']['attv'] for r in mc[key]], 0)
        w = int(round(0.4 / (t[1] - t[0])))                     # one trot cycle
        ax[0].plot(t, a, color=C['est2'], ls=ls, lw=0.4, alpha=0.5)
        ax[0].plot(t, np.convolve(a, np.ones(w) / w, 'same'), color=C['est2'], ls=ls, lw=1.4,
                   label=key.upper().replace('INEKF', 'InEKF') + ', 0.4 s mean')
        ax[1].plot(t, np.degrees(np.mean([r['yaw_sd'] for r in mc[key]], 0)), color=C['est2'], ls=ls,
                   label=key.upper().replace('INEKF', 'InEKF'))
    ax[0].axhspan(lo, hi, color=C['good'], alpha=0.12, lw=0, label='95 % band')
    ax[0].axhline(dof, color=C['good'], lw=0.8)
    ax[0].set_yscale('log'); ax[0].set(xlabel='time [s]', ylabel=f'average NEES ({MC} runs)', title='Attitude + velocity NEES (6 dof)')
    ax[0].legend(fontsize=7)
    ax[1].set(xlabel='time [s]', ylabel=r'yaw $\sigma$ [deg]', title='Yaw uncertainty (unobservable: should grow)')
    ax[1].legend(fontsize=7)
    fs.save(fig, FIG / 'nees_consistency')


def fig_loglinear(ll):
    import figstyle as fs
    import matplotlib.pyplot as plt
    C = fs.C
    fig, ax = plt.subplots(figsize=(5.2, 3.0))
    x = np.degrees(ll['loglinear_sizes_rad'])
    ax.loglog(x, ll['loglinear_rel_dev']['qekf'], 's--', color=C['est2'], label='QEKF')
    ax.loglog(x, np.maximum(ll['loglinear_rel_dev']['inekf'], 1e-17), 'o-', color=C['est2'], label='InEKF')
    ax.set(xlabel='initial attitude error [deg]', ylabel='|error - linear prediction| / |error|',
           title='200 steps of the linearised error dynamics')
    ax.legend()
    fs.save(fig, FIG / 'loglinear')


def fig_large_init(curves):
    import figstyle as fs
    import matplotlib.pyplot as plt
    C = fs.C
    fig, ax = plt.subplots(1, 2, figsize=(7.6, 3.0), sharex=True)
    for cv in curves:
        for key, ls in (('qekf', '--'), ('inekf', '-')):
            ax[0].semilogy(cv[key]['t'], cv[key]['tilt'], color=C['est2'], ls=ls, lw=0.9)
            ax[1].semilogy(cv[key]['t'], cv[key]['v'], color=C['est2'], ls=ls, lw=0.9)
    ax[0].plot([], [], color=C['est2'], ls='--', label='QEKF'); ax[0].plot([], [], color=C['est2'], label='InEKF')
    ax[0].set(xlabel='time [s]', ylabel='tilt error [deg]', title='From 30° roll/pitch sd, 3 draws'); ax[0].legend()
    ax[1].set(xlabel='time [s]', ylabel='velocity error [m/s]', title='From 1 m/s velocity sd')
    fs.save(fig, FIG / 'large_initial_error')


def fig_observability(obs):
    import figstyle as fs
    import matplotlib.pyplot as plt
    C = fs.C
    fig, ax = plt.subplots(figsize=(6.4, 3.0))
    for j, case in enumerate(('stand', 'straight', 'turn')):
        for k, (key, mk) in enumerate((('qekf', 's'), ('inekf', 'o'))):
            ev = np.array(obs[f'obs_{case}_{key}_eigs'])[:9]
            ax.semilogy(j * 3 + k * 1.1 + np.linspace(0, 0.8, len(ev)), np.maximum(ev, 1e-12), mk, color=C['est2'],
                        mfc='none' if key == 'qekf' else C['est2'], ms=4)
            ax.text(j * 3 + k * 1.1 + 0.4, 3, f"{key.upper().replace('INEKF', 'InEKF')}\n{obs[f'obs_{case}_{key}']}", ha='center', fontsize=7.5)
        ax.text(j * 3 + 0.95, 1e-11, case, ha='center', fontsize=9)
    ax.axhline(0.1, color=C['muted'], ls='--', lw=0.8)
    ax.set_xticks([]); ax.set_ylim(1e-12, 30)
    ax.set(ylabel='posterior variance (prior 1)', title='Largest posterior variances of the 15 base + bias states; count above 0.1')
    fs.save(fig, FIG / 'observability')


def fig_slip(s, runs, truth):
    import figstyle as fs
    import matplotlib.pyplot as plt
    C = fs.C
    t = s['t']
    fig, ax = plt.subplots(2, 1, figsize=(7.4, 4.0), sharex=True)
    sp = np.linalg.norm(s['foot_v'][:, 0, :2], axis=1)
    ax[0].plot(t, sp, color=C['gt'], lw=0.8, label='FL foot speed, truth')
    det = runs['slip test']['slip'][:, 0]; acc = s['contact'][:, 0]
    ax[0].plot(t[acc & ~det], np.full((acc & ~det).sum(), 1.05), '|', color=C['good'], ms=6, label='used as anchor')
    ax[0].plot(t[det], np.full(det.sum(), 1.15), '|', color=C['bad'], ms=6, label='slip test fired')
    ax[0].axvspan(SLIP['t0'], SLIP['t1'], color=C['plan'], alpha=0.1, lw=0); ax[0].text(SLIP['t0'] + 0.05, 0.85, 'friction 0.3', fontsize=8)
    ax[0].set(ylabel='speed [m/s]', title='Slip on a low-friction stretch'); ax[0].set_ylim(0, 1.25); ax[0].legend(fontsize=7, ncol=3)
    for name, ls in (('no slip test', '--'), ('slip test', '-')):
        ax[1].plot(t, np.linalg.norm(runs[name]['v'] - s['v'], axis=1), color=C['est2'], ls=ls, lw=0.8, label=f'InEKF, {name}')
    ax[1].axvspan(SLIP['t0'], SLIP['t1'], color=C['plan'], alpha=0.1, lw=0)
    ax[1].set(xlabel='time [s]', ylabel='|velocity error| [m/s]'); ax[1].legend(fontsize=7)
    fs.save(fig, FIG / 'slip')


# ---- media: replays with estimate trails ------------------------------------------------------------------------------------

class TrailRecorder(sim.Recorder):
    """sim.Recorder plus trails drawn on the floor (truth grey, leg odometry blue, InEKF violet) up to the current time and
    discs under the feet: green when the estimator uses the foot as an anchor, red when the slip test rejected it."""
    trails, feet = (), None

    def render(self, d):
        if not self.ok:
            return None
        self.renderer.update_scene(d, camera=self.cam, scene_option=self.opt)
        scn = self.renderer.scene

        def add(kind, a, b, width, rgba):
            if scn.ngeom >= scn.maxgeom:
                return
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, kind, np.zeros(3), np.zeros(3), np.zeros(9), np.array(rgba, np.float32))
            mujoco.mjv_connector(g, kind, width, np.asarray(a, float), np.asarray(b, float)); scn.ngeom += 1
        k = self.k
        for P, rgba, z in self.trails:
            pts = P[:k + 1:10]
            for a, b in zip(pts[:-1], pts[1:]):
                add(mujoco.mjtGeom.mjGEOM_CAPSULE, [a[0], a[1], z], [b[0], b[1], z], 0.008, rgba)
        if self.feet is not None:
            for i, state in enumerate(self.feet[k]):
                if state:
                    p = self.foot_pos[k, i].copy(); p[2] = 0.003
                    rgba = (0.11, 0.50, 0.28, 0.9) if state == 1 else (0.72, 0.21, 0.18, 0.95)
                    add(mujoco.mjtGeom.mjGEOM_CYLINDER, p, p + [0, 0, 0.002], 0.03, rgba)
        return self.renderer.render()


def replay(log, s, mp4, still, trails, feet=None, fps=25, still_at=None, **cam):
    """Play the logged states back through mj_forward (no new physics) and record them with trails."""
    m, d = sim.load()
    m.mat_reflectance[:] = 0.0
    rec = TrailRecorder(m, mp4, fps=fps, **cam)
    if not rec.ok:
        return None
    rec.trails, rec.feet, rec.foot_pos = trails, feet, s['foot']
    with render_lock():
        for k in range(len(s['t'])):
            j = k * IMU_DIV
            d.qpos[:] = log['qpos'][j]; d.qvel[:] = log['qvel'][j]; d.time = s['t'][k]
            mujoco.mj_forward(m, d)
            rec.k = k
            rec(m, d)
            if still_at is not None and abs(s['t'][k] - still_at) < 0.5 * s['dt']:
                rec.still(d, still)
        rec.close()
        rec.__exit__()
    return mp4


# ---- main -------------------------------------------------------------------------------------------------------------------

def jsonable(x):
    if isinstance(x, dict):
        return {k: jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [jsonable(v) for v in x]
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    if isinstance(x, np.ndarray):
        return x.tolist()
    return x


def main(media=True):
    t_start = time.time()
    m, _ = sim.load(); legs = E.Legs(m)
    rng = np.random.default_rng(0)
    R = dict(settings=dict(seed=SEED, mc_runs=MC, settle_s=SETTLE_S, noise=NOISE, slip_chi2=SLIP_CHI2, course=COURSE,
                           slip=SLIP, calib=CALIB, gyro=GYRO, acc=ACC, enc_res=ENC_RES, force_noise=SIGMA_F,
                           hysteresis=[F_ON, F_OFF], bias0_sd=B0_SD), accept_changes=ACCEPT_CHANGES)
    print('recording the course, the calibration trot and the slip trial ...', flush=True)
    log = record(COURSE); log.pop('model')
    calib = record(CALIB); calib.pop('model')
    # fundamental
    R.update(pairing_checks(log)); R.update(identity_check(log, legs)); R.update(umeyama_checks(rng))
    rb = rebound_stats(log); R.update(rb)
    rf = rolling_fit(calib, legs); R.update(rf); r_roll = rf['rolling_radius_m']
    rc = rolling_fit(log, legs, r=r_roll)                    # out of sample: the calibration r on the course log
    R['rolling_speed_reduction_course'] = rc['rolling_speed_reduction']
    R['rolling_rms_course_before_mps'], R['rolling_rms_course_after_mps'] = rc['rolling_rms_before_mps'], rc['rolling_rms_after_mps']
    R['worked_example'] = worked_example(log, legs, r_roll=r_roll)
    acc_all = np.einsum('kij,kj->ki', log['R'], log['acc'])[:, 2] - 9.81
    R['acc_world_z_mean_even'] = float(acc_all[0::2].mean()); R['acc_world_z_mean_odd'] = float(acc_all[1::2].mean())
    R['acc_world_z_mean_all'] = float(acc_all.mean())
    R['dvz_over_T'] = float((log['v'][-1, 2] - log['v'][0, 2]) / (log['t'][-1] - log['t'][0]))
    print('leg odometry budget ...', flush=True)
    cf = compliance_fit(calib); R.update(cf); kappa = cf['compliance_m_per_N']
    cc = compliance_fit(log); R['compliance_m_per_N_course'] = cc['compliance_m_per_N']      # out of sample, information only
    lo_res, lo_traj = legodo_budget(log, legs, r_roll, kappa)
    R['legodo'] = lo_res
    base = lo_res['sensors, no delay']['ate_m']
    R['legodo_settle_ate_ratio'] = lo_res['sensors, 60 ms delay']['ate_m'] / base
    R['legodo_rolling_ate_ratio'] = lo_res['sensors, delay + rolling']['ate_m'] / lo_res['sensors, 60 ms delay']['ate_m']
    best = lo_res['sensors, delay + rolling + compliance']
    R['legodo_best_xy_drift_pct'] = best['xy_drift_pct']
    # height is judged on the model error alone (exact gyro, joints and force): with the sensors the integrated attitude
    # carries the gyro bias, which tilts horizontal travel into height and moves the number with the seed (README)
    R['legodo_best_z_drift_m'] = abs(lo_res['true inputs, delay + rolling + compliance']['z_final_m'])
    R['legodo_best_z_drift_sensors_m'] = abs(best['z_final_m'])
    R['legodo_z_by_seed'] = legodo_z_by_seed(log, legs, r_roll, kappa)
    R['legodo_z_drift_before_compliance_m'] = abs(lo_res['sensors, delay + rolling']['z_final_m'])
    R['course_path_xy_m'] = path_xy(log['p'])
    # filter checks
    R.update(jacobian_checks(legs, rng))
    ll = loglinear_checks(legs); R.update(ll)
    # Monte Carlo on the course: both filters, seeds 1..MC
    print('Monte Carlo ...', flush=True)
    mc = {'qekf': [], 'inekf': []}; keep = {}
    for seed in range(SEED, SEED + MC):
        s = sensors(log, seed, settle=SETTLE_S)
        for cls, key in ((E.QEKF, 'qekf'), (E.InEKF, 'inekf')):
            o = run_filter(cls, legs, s, seed, noise=E.Noise(**NOISE), r_roll=r_roll)
            mt = metrics(o, s); mt['nees'] = o['nees']; mt['yaw_sd'] = o['yaw_sd']
            mc[key].append(mt)
            if seed == SEED:
                keep[key] = o
        if seed == SEED:
            s1 = s
    for key in ('qekf', 'inekf'):
        r1 = {k: v for k, v in mc[key][0].items() if k not in ('nees', 'yaw_sd')}
        R[key] = r1
        R[f'{key}_ate_m'] = r1['ate_m']; R[f'{key}_vel_rmse_mps'] = r1['vel_rmse_mps']; R[f'{key}_tilt_rms_deg'] = r1['tilt_rms_deg']
        anees = {b: float(np.mean([np.mean(r['nees'][b]) for r in mc[key]])) for b in mc[key][0]['nees']}
        R[f'{key}_anees'] = anees
        R[f'{key}_anees_attv_ratio'] = anees['attv'] / 6
        from scipy.stats import chi2
        A = np.mean([r['nees']['attv'] for r in mc[key]], 0)
        lo_b, hi_b = chi2.ppf(0.025, MC * 6) / MC, chi2.ppf(0.975, MC * 6) / MC
        R[f'{key}_nees_attv_frac_in_band'] = float(((A > lo_b) & (A < hi_b)).mean())
        R[f'{key}_yaw_drift_deg'] = abs(r1['yaw_drift_deg'])
        R[f'{key}_yaw_err_end_deg'] = abs(r1['yaw_final_deg'])      # the former value of *_yaw_drift_deg
        R[f'{key}_yaw_err_start_deg'] = abs(r1['yaw_final_deg'] - r1['yaw_drift_deg'])
        R[f'{key}_mc_ate_m'] = [r['ate_m'] for r in mc[key]]
        R[f'{key}_mc_bg_z_err'] = [r['bg_err'][2] for r in mc[key]]
        R[f'{key}_yaw_sd_end_deg'] = float(np.degrees(np.mean([r['yaw_sd'][-1] for r in mc[key]])))
    R['qekf_bg_xy_err_max'] = float(max(abs(x) for x in R['qekf']['bg_err'][:2])); R['qekf_bg_z_err'] = abs(R['qekf']['bg_err'][2])
    R['qekf_ba_xy_err_max'] = float(max(abs(x) for x in R['qekf']['ba_err'][:2])); R['qekf_ba_z_err'] = abs(R['qekf']['ba_err'][2])
    # accelerometer-bias 1-sigma (seed 1): at 20 s per axis, and its range over t >= 5 s (README, overconfident bias)
    k5 = int(5.0 / s1['dt'])
    for key in ('qekf', 'inekf'):
        sd = keep[key]['sd'][:, E.IBA]
        R[f'{key}_ba_sd_end'] = sd[-1].tolist(); R[f'{key}_ba_sd_range_after_5s'] = [float(sd[k5:].min()), float(sd[k5:].max())]
    # the tilt / b_a floor of the nominal start (seed 1): tilt error before the first turn at 3 s, b_a error at 5 s
    te = tilt_err_deg(keep['qekf']['R'], s1['R'])
    R['seed1_ba_true'] = s1['ba'][0].tolist()
    R['seed1_ba_xy_over_g_deg'] = float(np.degrees(np.linalg.norm(s1['ba'][0, :2]) / 9.81))
    R['qekf_tilt_at_1_2_3s_deg'] = [float(te[int(x / s1['dt'])]) for x in (1, 2, 3)]
    R['qekf_ba_err_5s'] = (keep['qekf']['ba'][k5] - s1['ba'][k5]).tolist()
    R['qekf_tilt_at_5s_deg'] = float(te[k5])
    R['inekf_tilt_at_5s_deg'] = float(tilt_err_deg(keep['inekf']['R'][k5:k5 + 1], s1['R'][k5:k5 + 1])[0])
    R['qekf_tilt_rms_after_5s_deg'] = float(np.sqrt((te[k5:] ** 2).mean()))     # information only, not a check
    # contact noise sweep and the IMU decimation failure (QEKF, seed 1)
    sweep = {}
    for cn in (0.01, 0.1):
        o = run_filter(E.QEKF, legs, s1, SEED, noise=E.Noise(contact=cn, fk=NOISE['fk']), r_roll=r_roll); sweep[cn] = metrics(o, s1)
    sweep[NOISE['contact']] = R['qekf']
    R['contact_noise_sweep'] = {str(k): dict(ate_m=v['ate_m'], anees_attv=v['anees']['attv'], bg_z_err=v['bg_err'][2],
                                             vel_rmse=v['vel_rmse_mps']) for k, v in sorted(sweep.items())}
    # the slip test on the full-friction course (information only, not a check): how often it fires and what it changes
    o = run_filter(E.QEKF, legs, s1, SEED, noise=E.Noise(**NOISE), r_roll=r_roll, slip_chi2=SLIP_CHI2); mt = metrics(o, s1)
    R['qekf_course_slip_test'] = dict(fire_rate=float((o['slip'] & s1['contact']).sum() / s1['contact'].sum()),
                                      vel_rmse_mps=mt['vel_rmse_mps'], tilt_rms_deg=mt['tilt_rms_deg'], ate_m=mt['ate_m'])
    s_pick = sensors(log, SEED, settle=SETTLE_S, imu='pick')
    pick = run_filter(E.QEKF, legs, s_pick, SEED, noise=E.Noise(**NOISE), r_roll=r_roll)
    R['imu_pick'] = metrics(pick, s_pick); R['imu_pick_ba_z_err'] = abs(R['imu_pick']['ba_err'][2])
    print('large initial error, observability, slip ...', flush=True)
    li, curves = large_init(s1, legs, r_roll); R['large_init'] = li
    R['large_init_inekf_tilt_1s_deg_max'] = max(r['inekf']['tilt_1s_deg'] for r in li)
    # the tilt error at 1 s compares two filters on their way to the same 0.93 deg floor (README, Failure analysis), so it is kept
    # as a count; "slower" is the time after which the tilt stays below 1.2 deg (None: still above it at 5 s = never)
    R['large_init_qekf_tilt_1s_larger_count'] = int(sum(r['qekf']['tilt_1s_deg'] > r['inekf']['tilt_1s_deg'] for r in li))
    t_set = lambda r: np.inf if r['t_tilt_below_1_2deg_s'] is None else r['t_tilt_below_1_2deg_s']
    R['large_init_qekf_slower_all'] = float(all(t_set(r['qekf']) > t_set(r['inekf']) for r in li))
    obs = observability(legs); R.update(obs)
    sl, slog, ss, sruns, struth = slip_trial(legs, r_roll); R.update(sl)
    # leg odometry for the course figure: the best variant
    s_lo = sensors(log, SEED, settle=SETTLE_S)
    lo_best = run_legodo(legs, s_lo, r_roll=r_roll, kappa=kappa)
    print('figures ...', flush=True)
    fig_diagrams(); fig_rebound(log, rb); fig_legodo(s_lo, lo_res, lo_traj)
    fig_course(s1, lo_best, keep['qekf'], keep['inekf']); fig_errors(s1, keep['qekf'], keep['inekf'])
    fig_bias(s1, keep['inekf'], pick); fig_nees(mc, s1['t']); fig_loglinear(ll); fig_large_init(curves)
    fig_observability(obs); fig_slip(ss, sruns, struth)
    sizes = {}
    if media:
        print('videos ...', flush=True)
        trails = ((s1['p'], (0.48, 0.51, 0.57, 0.9), 0.004), (lo_best['p'], (0.04, 0.45, 0.66, 0.9), 0.006),
                  (keep['inekf']['p'], (0.48, 0.27, 0.84, 0.9), 0.008))
        feet = keep['inekf']['active'].astype(int)
        replay(log, s1, MEDIA / 'course.mp4', MEDIA / 'course.png', trails, feet, still_at=12.0, distance=3.4, elevation=-50)
        o_ns, o_s = sruns['no slip test'], sruns['slip test']
        feet = np.where(o_s['slip'], 2, o_s['active'].astype(int))
        trails = ((ss['p'], (0.48, 0.51, 0.57, 0.9), 0.004), (o_ns['p'], (0.04, 0.45, 0.66, 0.9), 0.006),
                  (o_s['p'], (0.48, 0.27, 0.84, 0.9), 0.008))
        replay(slog, ss, MEDIA / 'slip.mp4', MEDIA / 'slip.png', trails, feet, still_at=4.0, distance=1.6, elevation=-25,
               azimuth=110)
        for p in sorted(MEDIA.glob('*.mp4')):
            sizes[p.name] = p.stat().st_size
    R['media_bytes'] = sizes
    # no video written (--no-media or no display): the row is 'not run', never a pass
    R['media_under_6MB'] = float(all(v < 6e6 for v in sizes.values())) if sizes else None
    R['wall_time_s'] = time.time() - t_start
    R['checks'] = {k: dict(value=R[k], op=ACCEPT[k][0], threshold=ACCEPT[k][1], passed=check(k, R[k])) for k in ACCEPT}
    run = [c for c in R['checks'].values() if c['passed'] is not None]
    R['passed'] = sum(c['passed'] for c in run); R['total'] = len(run)
    R['not_run'] = [k for k, c in R['checks'].items() if c['passed'] is None]
    (HERE / 'results.json').write_text(json.dumps(jsonable(R), indent=1))
    for k, c in R['checks'].items():
        st = 'NOT RUN' if c['passed'] is None else 'PASS' if c['passed'] else 'MISS'
        print(f"{st:7s}  {k:34s} {c['value']}  ({c['op']} {c['threshold']})")
    print(f"{R['passed']} / {R['total']} checks pass ({len(R['not_run'])} not run of {len(ACCEPT)}), "
          f"wall {R['wall_time_s']:.0f} s")
    return R


if __name__ == '__main__':
    main(media='--no-media' not in sys.argv)
