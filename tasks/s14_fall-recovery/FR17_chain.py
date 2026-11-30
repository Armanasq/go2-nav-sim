"""FR17 supervisor: the module 15 box mission with a shove, and the chain that finishes it.

States (one loop, the controller of each state reads what its stage's task reads):
  walk      module 15 mission: InEKF estimate -> Navigator (10 Hz) -> module 09 trot. FR06 FallMonitor on the IMU.
  down      the monitor fires (true tilt is only logged): the filter is frozen, the gyro keeps integrating the attitude.
  recover   FR11 Runner (FR05 posture label, FR07 get-up / FR08-FR09 roll / FR10 flip), on the same Proprioception.
  reinit    FR15: module 09 'stand' gait balance (state from the simulator, as in FR15), gate = standing for 0.3 s.
  reassess  FR16: gravity from the accelerometer, yaw from the integrated gyro, position and yaw fixed by a MAP scan-to-map match
            against the box outline with the prior inflated; a new InEKF is started at that pose.   (naive run: no match)
  resume    module 15 Navigator re-plans from the estimated pose to the original goal; trot restarts from a new Locomotion.
The simulator state is read only to apply the shove, to score, and where FR15/FR11 read it (stand-gait balance, standing predicate)."""
import pathlib
import sys
import copy
import time

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from FR17_world import mission_model, navigator, S, N, sim, mujoco  # noqa: E402
import FR06_arbiter as A  # noqa: E402
import FR11_recover as R11  # noqa: E402
import FR17_reassess as RA  # noqa: E402
import task_FR15 as F15  # noqa: E402
import locomotion as L9  # noqa: E402
from common import quat_to_R  # noqa: E402

T_SHOVE, SHOVE_S = 8.0, 0.12                # s after the trot start, s (a blow of 430 to 480 N x 0.12 s)
SHOVE_N = (430.0, 480.0)                    # N for 0.12 s (52 to 58 N s), drawn per seed
SHOVE_ARM = 0.0                             # m, height of the push above the centre of mass
SHOVE_DIRS = [(0, -1)]                     # a side blow from the box side, away from the box: the fall has free floor (+y and -x are in FR06 FALL_DIRS)
T_MAX = 70.0                                # s of mission after the trot start
REFLEX = dict(kp=10.0, rate=4.0, cap=0.8, max_s=3.0, quiet_s=0.3)   # FR06 Arbiter reflex: tuck toward Q_LIE
STAND_S = 1.0                               # s of still stand averaged for the gyro bias and gravity
SD_POS, SD_YAW = 1.0, np.radians(10.0)      # prior of the match: the position error bound over a fall (v_max T_f), the gyro-integrated yaw
GOAL = np.array(S.NAV['goal'], float)


class Tap(N.Proprioception):
    """Proprioception that remembers the last sample it returned (the supervisor and the Bridge read the same IMU tick)."""
    last = None
    shadow = None                                        # the control's filter: fed every sample, never corrected

    def read(self):
        self.last = super().read()
        if self.shadow is not None and self.last[0] is not None:
            gy, ac, q, dq, contact = self.last
            self.shadow.step(gy, ac, q, dq, contact, N.CTRL_DT)
        return self.last


class Scorer:
    """Called after every physics step (ground truth, never fed back): shove, path length, tilt onset, contacts with the box."""

    def __init__(self, m, d, seed, shove=True, force=None, direction=None, dur=None, arm=None):
        self.m, self.d = m, d
        self.base = sim.index(m).base
        self.obst = set(int(g) for g in N.obstacle_geoms(m)); self.feet = set(int(g) for g in sim.index(m).feet)
        N.robot_geoms(m)
        cb = set(int(v['calf']) for v in sim.index(m).legs.values())
        self.calves = set(int(g) for g in N.robot_geoms(m) if int(m.geom_bodyid[g]) in cb)
        rng = np.random.default_rng(seed + 1700)
        f_, d_ = rng.uniform(*SHOVE_N), SHOVE_DIRS[rng.integers(len(SHOVE_DIRS))]
        self.force = (f_ if force is None else force) if shove else 0.0
        self.dir = d_ if direction is None else direction
        self.dur = SHOVE_S if dur is None else dur
        self.arm = SHOVE_ARM if arm is None else arm
        self.t_shove = None                              # absolute sim time of the shove start, set at the trot start
        self.rows = []                                   # t, x, y, tilt
        self.t_tilt45 = None; self._above = None
        self.n_collide = 0; self._in_contact = False; self.shin = 0; self.first_hit = None
        self.min_clear = np.inf; self.k = 0
        self.path_len = 0.0; self._last = None; self.t_trot = None
        self.driven_len = 0.0; self.driving = True      # path while the Navigator commands the walk (not the fall and the recovery)

    def __call__(self, m, d):
        t = d.time
        if self.t_shove is not None and self.force > 0:
            on = self.t_shove <= t < self.t_shove + self.dur
            f3 = np.array([self.dir[0], self.dir[1], 0.0]) * self.force if on else np.zeros(3)
            d.xfrc_applied[self.base, :3] = f3
            d.xfrc_applied[self.base, 3:] = np.cross([0.0, 0.0, self.arm], f3)      # the push acts `arm` m above the centre of mass
        self.k += 1
        if self.k % 25 == 0:                             # 20 Hz
            tilt = S.true_tilt_deg(d)
            self.rows.append((t, d.qpos[0], d.qpos[1], tilt, d.qpos[2]))
            if self.t_trot is not None:
                if self._last is not None:
                    dl = float(np.hypot(*(d.qpos[:2] - self._last)))
                    self.path_len += dl
                    self.driven_len += dl if self.driving else 0.0
                self._last = d.qpos[:2].copy()
                if self.t_tilt45 is None and self.t_shove is not None and t >= self.t_shove and tilt >= 45.0:
                    self.t_tilt45 = t
                cl = N.true_footprint_clearance(m, d, np.array(sorted(self.obst)))
                self.min_clear = min(self.min_clear, cl)
        if self.t_trot is not None:
            hit = False; hit_geoms = []
            for i in range(d.ncon):
                g1, g2 = int(d.contact[i].geom1), int(d.contact[i].geom2)
                if (g1 in self.obst) != (g2 in self.obst):
                    r = g2 if g1 in self.obst else g1
                    if r in self.feet or m.geom_bodyid[r] == 0:
                        continue
                    if r in self.calves:
                        self.shin += 1; continue
                    hit = True; hit_geoms.append(r)
            if hit and not self._in_contact:
                self.n_collide += 1
                if self.first_hit is None:
                    self.first_hit = (float(t - self.t_trot), d.qpos[:2].tolist(), [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, int(r_)) or f'body {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.geom_bodyid[r_]))}' for r_ in hit_geoms])
            self._in_contact = hit


def run_mission_chain(seed, shove=True, reassess=True, rec=None, t_max=T_MAX, verbose=False, force=None, direction=None, dur=None, probe=False, arm=None, running=False):
    """reassess=False, running=False: the control, FR15 restarts the filter at the dead-reckoned pose of the fall. running=True: the control whose filter is never restarted."""
    """One mission. shove=False: the same seed with no disturbance (the path-length reference). reassess=False: the control."""
    out = dict(seed=int(seed), shove=shove, reassess=reassess, stage='start')
    m, d, cond = mission_model(seed)
    out['cond'] = cond
    nav = navigator()
    yaw0 = S.NAV['start'][2]
    sim.place_on_ground(m, d, xy=S.NAV['start'][:2])
    d.qpos[3:7] = [np.cos(yaw0 / 2), 0, 0, np.sin(yaw0 / 2)]
    mujoco.mj_forward(m, d)
    sc = Scorer(m, d, seed, shove, force, direction, dur, arm)
    out['shove_N'] = sc.force; out['shove_dir'] = sc.dir

    def hook(m_, d_):
        sc(m_, d_)
        if rec is not None:
            rec(m_, d_)
    c = N.make_controller(m)
    sens = Tap(m, seed)
    br = N.Bridge(m, d, sens, 'inekf')
    br.t_avg = N.SETTLE_STAND - 1.0
    idx = sim.index(m)
    lo, hi = m.actuator_ctrlrange.T
    mon = A.FallMonitor()
    dec = round(N.CTRL_DT / N.DT)
    st = dict(phase='settle', t_nav=-1.0, cmd=np.zeros(3), t_start=None, carrot=None)
    est = []                                             # t, x, y, yaw of the estimate (walk phases)
    plans = []
    n_steps = round((N.SETTLE_STAND + t_max) / N.DT)
    detected = None
    # ---------------- phase A: settle, walk, until the monitor fires ----------------
    for k in range(n_steps):
        t = d.time
        if k % dec == 0:
            if st['phase'] == 'settle' and t >= N.SETTLE_STAND:
                R0 = quat_to_R(np.r_[np.cos(yaw0 / 2), 0, 0, np.sin(yaw0 / 2)])
                F0, _, _ = br.legs(sens.q)
                p0 = np.r_[S.NAV['start'][:2], N.FOOT_Z - np.mean((F0 + br.r_imu) @ R0.T, 0)[2]]
                br.start(R0, p0)
                st['phase'] = 'drive'; st['t_start'] = t; sc.t_trot = t; sc.t_shove = t + T_SHOVE
                c.gait = N.shifted(L9.gaits()['trot'], t)
            es = br.tick(d)
            if st['phase'] == 'settle':
                tau = N.KP_STAND * (sim.Q_STAND - es.qpos[7:]) - N.KD_STAND * es.qvel[6:]
            else:
                gy, ac = sens.last[0], sens.last[1]
                if gy is not None and mon.update(t, gy, ac) and detected is None:
                    detected = t
                    break
                if t - st['t_nav'] >= N.NAV_DT - 1e-9:
                    st['t_nav'] = t
                    pose = br.pose2d()
                    v, w, car = nav.step(pose)
                    st['cmd'] = np.array([v, 0.0, w]); st['carrot'] = car
                    est.append((t, *pose))
                    if nav.path is not None and (not plans or plans[-1][1] is not nav.path):
                        plans.append((t, nav.path))
                    if nav.done and st['phase'] != 'arrived':
                        st['phase'] = 'arrived'; st['t_done'] = t
                    if st['phase'] == 'arrived':
                        st['cmd'] = np.zeros(3)
                c.cmd[:] = st['cmd']
                try:
                    tau = c(m, es)
                except ValueError:                                   # module 08 QP has no feasible start: the gait is lost (FR06 'gait fault')
                    detected = t; out['gait_fault'] = True; break
            d.ctrl[idx.act] = np.clip(tau, lo[idx.act], hi[idx.act])
        mujoco.mj_step(m, d)
        sens.physics_step(m, d, getattr(c, 'stance', None))
        hook(m, d)
        if st['phase'] == 'arrived' and d.time - st['t_done'] >= 1.0:
            break
        if st['phase'] != 'settle' and d.qpos[2] < 0.12:                 # fell without the monitor: should not happen
            out['stage'] = 'fell_undetected'; break
    t_trot = st['t_start']
    out['t_trot'] = t_trot
    if detected is None:
        out['all_interrupted'] = False
        out.update(_final(m, d, sc, br, nav, st, est, plans, out, t_trot))
        return out
    # ---------------- phase B: takeover, recovery ----------------
    out['t_detect'] = detected - t_trot
    sc.driving = False
    R_fall = br.flt.R.copy(); p_fall = (br.flt.p - br.flt.R @ br.r_imu).copy(); bg = br.flt.bg.copy()
    yaw_fall = RA.yaw_of(R_fall)
    att = RA.GyroAttitude(R_fall, bg, N.CTRL_DT)
    if running:
        sens.shadow = copy.deepcopy(br.flt)             # control: the module 15 filter keeps running through the fall and the recovery
    out['prior_at_fall'] = [float(p_fall[0]), float(p_fall[1]), float(yaw_fall)]
    out['true_at_detect'] = [float(d.qpos[0]), float(d.qpos[1])]
    r = R11.Runner(m, d, seed, rec=hook)
    r.prop = sens
    upd = r.clf.update

    def clf_update(gy, ac, q):
        att.update(gy)
        return upd(gy, ac, q)
    r.clf.update = clf_update
    # reflex (FR06): tuck the legs toward the lying posture with a damped, torque-capped joint law until the body is at rest
    q_hold = d.qpos[7:].copy(); kp = REFLEX['kp']
    M = np.zeros((m.nv, m.nv)); mujoco.mj_fullM(m, d, M)
    kd = 2.0 * np.sqrt(kp * np.diag(M)[6:])
    quiet_s, t_reflex = 0.0, d.time
    for _ in range(round(REFLEX['max_s'] / m.opt.timestep)):
        q_hold = q_hold + np.clip(S.Q_LIE - q_hold, -REFLEX['rate'] * m.opt.timestep, REFLEX['rate'] * m.opt.timestep)
        tau = np.clip(kp * (q_hold - d.qpos[7:]) - kd * d.qvel[6:], -REFLEX['cap'] * A.TAU_MAX, REFLEX['cap'] * A.TAU_MAX)
        r.step(tau)
        g_ = sens.last
        if r.k % 2 == 0 and g_ is not None and g_[0] is not None:
            quiet = np.linalg.norm(g_[0]) < 0.2 and abs(np.linalg.norm(g_[1]) - 9.81) < 0.5
            quiet_s = quiet_s + 2 * m.opt.timestep if quiet else 0.0
        if quiet_s >= REFLEX['quiet_s']:
            break
    out['t_rest'] = float(d.time - t_trot)
    if probe:
        out['stage'] = 'probe'; out['rest_xy'] = d.qpos[:2].tolist(); out['posture'] = S.true_posture(d)
        out.update(_final(m, d, sc, br, nav, st, est, plans, out, t_trot)); return out
    r.t0 = d.time
    tw = time.time()
    ok = r.run()
    out['recovered'] = bool(ok)
    out['recovery_phases'] = [(round(t + r.t0 - t_trot, 2), n) for t, n, _ in r.phases]
    out['recovery_wall_s'] = time.time() - tw
    out['t_stood'] = float(r.tr.t_done - t_trot) if r.tr.t_done is not None else None
    out['attempts'] = [(round(t, 2), lab, tru) for t, lab, tru in r.attempts]
    if not ok:
        out['stage'] = 'recovery_failed'
        out.update(_final(m, d, sc, br, nav, st, est, plans, out, t_trot))
        return out
    # ---------------- phase C: reinit (FR15) and reassess (FR16) ----------------
    loc = L9.Locomotion(m, L9.gaits()['stand'])
    gate = F15.Gate()
    gy_s, ac_s, n_s = np.zeros(3), np.zeros(3), 0
    t_ready = None
    for _ in range(round(6.0 / m.opt.timestep)):
        tau = loc(m, d)
        r.step(tau)
        if r.k % 2 == 0 and sens.last is not None and sens.last[0] is not None:
            if t_ready is not None:
                gy_s += sens.last[0]; ac_s += sens.last[1]; n_s += 1
        if t_ready is None and gate(m, d):
            t_ready = d.time
        if t_ready is not None and d.time - t_ready >= STAND_S:
            break
    if n_s == 0:
        out['stage'] = 'no_stand'; out.update(_final(m, d, sc, br, nav, st, est, plans, out, t_trot)); return out
    bg_new = gy_s / n_s; g_body = ac_s / n_s
    yaw_prior = RA.yaw_of(att.R)
    Rlev = RA.level_R(g_body, 0.0)                     # roll and pitch from gravity
    sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, 'imu')
    rng = np.random.default_rng(seed + 4242)
    pts = RA.lidar(m, d, rng)
    src = (pts @ Rlev.T)[:, :2]
    p_prior_imu = p_fall[:2] + (R_fall @ br.r_imu)[:2]
    x0 = np.r_[p_prior_imu, yaw_prior]
    o = d.site_xpos[sid].copy(); R_true = d.site_xmat[sid].reshape(3, 3)
    truth = np.r_[o[:2], RA.yaw_of(R_true)]
    info = dict(n_pts=len(src), tilt_deg=S.true_tilt_deg(d), g_body=(g_body / np.linalg.norm(g_body)).tolist(), truth=truth.tolist(), x0=x0.tolist())
    if reassess and len(src) >= 20:
        P0 = np.diag([SD_POS ** 2, SD_POS ** 2, SD_YAW ** 2])
        xs, cov, mi = RA.match(src, x0, P0)
        info.update(mi)
        info['sd'] = np.sqrt(np.diag(cov)).tolist()
        fix = xs
    else:
        fix = x0
    out['reassess'] = dict(prior_err=[float(np.hypot(*(x0[:2] - truth[:2]))), float(np.degrees(RA.wrap(x0[2] - truth[2])))],
                           fix_err=[float(np.hypot(*(fix[:2] - truth[:2]))), float(np.degrees(RA.wrap(fix[2] - truth[2])))],
                           info=info, used_match=bool(reassess and len(src) >= 20))
    # new filter at the fixed pose
    R0 = RA.level_R(g_body, float(fix[2]))
    br2 = N.Bridge(m, d, sens, 'inekf')
    if not running:
        F0, _, _ = br2.legs(sens.q)
        p0_base = np.r_[fix[:2] - (R0 @ br2.r_imu)[:2], N.FOOT_Z - np.mean((F0 + br2.r_imu) @ R0.T, 0)[2]]
        br2.start(R0, p0_base, bg0=bg_new)
    else:
        br2.flt = sens.shadow; sens.shadow = None
    br = br2
    # ---------------- phase D: resume ----------------
    c = N.make_controller(m)
    t_res = d.time
    c.gait = N.shifted(L9.gaits()['trot'], t_res)
    nav.path = None; nav.i = 0; nav.vel = (0.0, 0.0); nav.hist = []; nav.back = 0; nav.done = False; nav.k = 0; nav.k_last = 0
    st.update(phase='drive', t_nav=-1.0, cmd=np.zeros(3), t_resume=None)
    out['t_resume_loop'] = t_res - t_trot
    sc.driving = True; sc._last = d.qpos[:2].copy()
    n_left = round(max(t_max - (d.time - t_trot), 1.0) / N.DT)
    for k in range(n_left):
        t = d.time
        if k % dec == 0:
            es = br.tick(d)
            if t - st['t_nav'] >= N.NAV_DT - 1e-9:
                st['t_nav'] = t
                pose = br.pose2d()
                v, w, car = nav.step(pose)
                if st.get('t_resume') is None:
                    st['t_resume'] = t
                st['cmd'] = np.array([v, 0.0, w]); st['carrot'] = car
                est.append((t, *pose))
                if nav.path is not None and (not plans or plans[-1][1] is not nav.path):
                    plans.append((t, nav.path))
                if nav.done and st['phase'] != 'arrived':
                    st['phase'] = 'arrived'; st['t_done'] = t
                if st['phase'] == 'arrived':
                    st['cmd'] = np.zeros(3)
            c.cmd[:] = st['cmd']
            try:
                tau = c(m, es)
            except ValueError:
                out['stage'] = 'fault_resume'; break
            tau = np.clip(tau, lo[idx.act], hi[idx.act])
        d.ctrl[idx.act] = tau
        mujoco.mj_step(m, d)
        sens.physics_step(m, d, getattr(c, 'stance', None))
        hook(m, d)
        if d.qpos[2] < 0.12 or d.xmat[1][8] < np.cos(np.radians(50)):
            out['stage'] = 'fell_again'; break
        if st['phase'] == 'arrived' and d.time - st['t_done'] >= 1.0:
            break
    out['t_first_cmd'] = (st['t_resume'] - sc.t_tilt45) if (st.get('t_resume') is not None and sc.t_tilt45 is not None) else None
    out['resume_delay_s'] = out['t_first_cmd']
    out.update(_final(m, d, sc, br, nav, st, est, plans, out, t_trot))
    return out


def _final(m, d, sc, br, nav, st, est, plans, out, t_trot):
    p = d.qpos[:2]
    pe = br.pose2d() if br.flt is not None else np.full(3, np.nan)
    out['first_hit'] = sc.first_hit
    res = dict(final_err=float(np.hypot(*(p - GOAL))), est_goal_err=float(np.hypot(*(pe[:2] - GOAL))), est_err_end=float(np.hypot(*(p - pe[:2]))),
               arrived=bool(st['phase'] == 'arrived'), n_collisions=int(sc.n_collide), shin=int(sc.shin),
               min_clear=float(sc.min_clear), path_len=float(sc.path_len), driven_len=float(sc.driven_len), t_tilt45=None if sc.t_tilt45 is None else float(sc.t_tilt45 - t_trot),
               fell_at_end=bool(d.qpos[2] < 0.12), t_end=float(d.time - t_trot),
               shove_interrupted=sc.t_tilt45 is not None)
    out.update(res)
    out['trace'] = np.array(sc.rows)
    out['est'] = np.array(est)
    out['plans'] = [(t - t_trot, p_.copy()) for t, p_ in plans]
    return out


KEEP = ('t_trot', 'seed', 'stage', 'arrived', 'final_err', 'est_goal_err', 'n_collisions', 'shin', 'min_clear', 'path_len', 'driven_len', 'resume_delay_s', 't_detect',
        't_rest', 't_stood', 't_resume_loop', 't_end', 'attempts', 'shove_N', 'shove_dir', 'reassess', 'fell_at_end', 'shove_interrupted', 'first_hit', 'trace', 'est', 'recovered', 'cond')


def job(a):
    """Pool worker: (seed, mode) with mode base (no shove), fix (the chain) or naive (the chain without FR16); keeps what the task scores and plots."""
    seed, mode = a
    t0 = time.time()
    o = run_mission_chain(seed, shove=(mode != 'base'), reassess=(mode == 'fix' or mode == 'base'), running=(mode == 'running'))
    o = {k: o.get(k) for k in KEEP}; o['mode'] = mode; o['wall_s'] = time.time() - t0
    return o


