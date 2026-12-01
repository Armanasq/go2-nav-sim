"""Project 15: a composite skill mission in MuJoCo, assembled from what the stages built.

    navigate to a target -> stop and stabilise -> greet -> return to standing -> navigate to a step -> turn to face it ->
    assess traversability -> climb -> back down -> resume navigation -> return to the start

One supervisor, one owner of the motors at a time (locomotion | skill | terrain | recovery), every handover logged. Reused, not
rewritten: module 15 (Proprioception, InEKF Bridge, Navigator on the module 14 costmap), module 09 (trot and stand gaits),
skills/library (stretch_front_legs, the PB06 play bow, as the greeting; return_to_stand), stage 11 terrain.detect_step and
classify with TI14's depth-ray sensor model, stage 5 lib_step.cross_edge (TI04 up, 5.09 down), FR06 FallMonitor, FR11 Runner,
FR15 Gate and FR16/FR17 re-localisation (lidar scan matched to the box outline).

usage: .venv-modules/bin/python projects/p15_skill-mission/mission.py tuning|heldout|shove|one SEED [STEP_HEIGHT_M]
       DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python projects/p15_skill-mission/mission.py video SEED [shove]"""
import concurrent.futures as cf
import json
import pathlib
import subprocess
import sys
import time

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
S14, S15 = ROOT / 'tasks' / 's14_fall-recovery', ROOT / 'tasks' / 's15_terrain-interaction'
sys.path[:0] = [str(S14), str(S15)]
import FR17_chain as C17  # noqa: E402  (brings module 15 navigation, scenes, sim, mujoco, FR11, FR06, FR15, FR17_reassess)
from FR17_chain import N, S, sim, mujoco, A, R11, RA, F15, L9  # noqa: E402
from FR17_world import RES  # noqa: E402
import ti_common as ti  # noqa: E402
import motionlab as ml  # noqa: E402
from common import quat_to_R  # noqa: E402

S5 = ti.stage('s05_terrain')                        # stage 5: lib (G), lib_step (S)
T11 = ti.ROOT / 'tasks' / 's11_perceptive-locomotion'
import importlib.util  # noqa: E402
_spec = importlib.util.spec_from_file_location('s11_terrain', T11 / 'terrain.py')
_m12 = sys.modules.pop('perception', None)          # module 12's perception is loaded by navigation; terrain.py needs stage 6's
T = importlib.util.module_from_spec(_spec); sys.modules['s11_terrain'] = T; _spec.loader.exec_module(T)
sys.modules['perception'] = _m12
import task_TI14 as TI14  # noqa: E402  (sensor constants: camera offset, ray fan, range noise, sigma_h, k)

LANDMARK = S.NAV['world'].boxes[0]                  # (2.0, 0.3, 0.4 x 0.6, 0.5 m): the box FR17 re-localises against
STEP_X, STEP_Y, STEP_L, STEP_W = 3.3, -1.0, 0.70, 1.2   # m: edge x, centre y, platform length and width
TARGET = np.array([1.0, 1.0])
X_HAT = 0.49                                        # m, edge ahead of the base before the crawl (TI04's range 0.45 to 0.53)                      # greeting spot
APPROACH = np.array([STEP_X - 1.10, STEP_Y])       # where the robot looks at the step: TI14's sensing distance (1.07 to 1.13 m);
#                                                    nearer, the riser is inside the fan's blind zone (first floor hit 0.85 m ahead)
H_LIMIT = json.loads((ROOT / 'tasks/s05_terrain/results/5.08.json').read_text())['measured']['max_successful_height_m']
CONDITIONS = dict(friction_scale=[0.7, 1.0], payload_kg=[0.0, 1.0], height_m=[0.05, 0.09],
                  start_x=[-0.4, 0.2], start_y=[-0.5, 0.5], start_yaw=[-0.6, 0.6])
TUNING, HELDOUT = [0, 1], [2000, 2001, 2002, 2003, 2004]
MAX_RECOVERIES = 2
MARGINS = (0.03, 0.02)                              # m, CoM margins tried when a placement is refused for reach (stage 5 uses 0.04)
MAX_CLIMBS = 2                                      # approach-and-climb attempts per mission


def draw(seed):
    rng = np.random.default_rng(seed); c = CONDITIONS
    return dict(seed=int(seed), friction_scale=float(rng.uniform(*c['friction_scale'])), payload_kg=float(rng.uniform(*c['payload_kg'])),
                h=round(float(rng.uniform(*c['height_m'])), 3),
                start=(float(rng.uniform(*c['start_x'])), float(rng.uniform(*c['start_y'])), float(rng.uniform(*c['start_yaw']))))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class Mission:
    def __init__(self, cfg, shove=None, rec=None):
        self.cfg, self.shove, self.rec = cfg, shove, rec
        box = (STEP_X + STEP_L / 2, STEP_Y, STEP_L, STEP_W, cfg['h'])
        self.world = N.World(boxes=[LANDMARK, box])
        m, d = N.build_model(self.world)
        m.geom_friction[:, 0] *= cfg['friction_scale']
        m.body_mass[sim.index(m).base] += cfg['payload_kg']
        mujoco.mj_setConst(m, d)
        self.m, self.d = m, d
        self.idx = sim.index(m); self.lo, self.hi = m.actuator_ctrlrange[self.idx.act].T
        self.occ, self.org = N.occupancy(self.world, RES, (-1.0, 5.5), (-3.0, 3.0))
        self.owner, self.log, self.events, self.k = None, [], [], 0
        self.recoveries, self.scan_rng = 0, np.random.default_rng(cfg['seed'] + 99)
        self.relocalisations, self.relocalised, self.margin_relaxed = [], None, []
        self.energy, self.peak = 0.0, 0.0
        x, y, yaw = cfg['start']
        sim.place_on_ground(m, d, xy=(x, y)); d.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]; mujoco.mj_forward(m, d)
        self.sens = C17.Tap(m, cfg['seed']); self.br = N.Bridge(m, d, self.sens, 'inekf'); self.br.t_avg = N.SETTLE_STAND - 1.0
        self.es = self.br.tick(d)

    # ---- one physics step, whoever owns the motors -------------------------------------------------------------------------
    def take(self, who, why):
        """Hand the motors to `who`. The previous owner has already brought the robot to rest (each phase ends that way)."""
        self.events.append((round(float(self.d.time), 3), self.owner, who, why)); self.owner = who

    def after_step(self, m, d, sense=True):
        """After every physics step: sensors and estimator (sense=False while the FR11 runner, which reads the same IMU, owns
        them; the filter is frozen then, as in FR17), energy and peak torque, the scripted shove, the log, the recorder."""
        self.k += 1
        if sense:
            self.sens.physics_step(m, d)
            if self.k % 2 == 0:
                self.es = self.br.tick(d)
        tau = d.actuator_force[self.idx.act]
        self.energy += float(np.abs(tau * d.qvel[6:]).sum()) * m.opt.timestep
        self.peak = max(self.peak, float(np.max(np.abs(tau) / self.hi)))
        if self.shove and self.shove['t0'] <= d.time < self.shove['t0'] + self.shove['dur']:
            d.xfrc_applied[self.idx.base, :2] = self.shove['F']
        else:
            d.xfrc_applied[self.idx.base, :2] = 0.0
        if self.k % 25 == 0:
            pe = self.br.pose2d() if self.br.flt is not None else np.full(3, np.nan)
            self.log.append([d.time, *d.qpos[:3], *pe, ['locomotion', 'skill', 'terrain', 'recovery', None].index(self.owner)])
        if self.rec is not None:
            self.rec(m, d)

    def step(self, tau, who):
        assert who == self.owner, f'{who} commanded the motors while {self.owner} owns them'
        self.d.ctrl[self.idx.act] = np.clip(tau, self.lo, self.hi)
        mujoco.mj_step(self.m, self.d)
        self.after_step(self.m, self.d)

    def runner(self, m, d, ctrl, T, on_step=None):
        """sim.run's signature for motionlab.run_skill, with the sensors, the estimator and the log kept running."""
        def hook(m, d):
            self.after_step(m, d)
            if on_step:
                on_step(m, d)
        return sim.run(m, d, ctrl, T, on_step=hook)

    # ---- phases ------------------------------------------------------------------------------------------------------------
    def settle(self):
        """Joint-PD stand for 2 s (the gyro is averaged), then the filter starts at the known start pose (module 15)."""
        self.take('locomotion', 'settle')
        while self.d.time < N.SETTLE_STAND:
            self.step(N.KP_STAND * (sim.Q_STAND - self.es.qpos[7:]) - N.KD_STAND * self.es.qvel[6:], 'locomotion')
        x, y, yaw = self.cfg['start']
        R0 = quat_to_R(np.r_[np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
        F0, _, _ = self.br.legs(self.sens.q)
        self.br.start(R0, np.r_[x, y, N.FOOT_Z - np.mean((F0 + self.br.r_imu) @ R0.T, 0)[2]])
        self.es = self.br.tick(self.d)                      # the controller must not see the pre-start (all-zero) base state

    def backoff(self, v=-0.25, T=2.0):
        """Trot straight back for T s (the Navigator cannot start with the footprint inside the step's margin), then stop."""
        self.take('locomotion', 'back off from the step')
        c = N.make_controller(self.m); c.gait = N.shifted(L9.gaits()['trot'], self.d.time); c.cmd[:] = [v, 0.0, 0.0]
        t0, j = self.d.time, 0
        while self.d.time - t0 < T:
            if j % 2 == 0:
                tau = c(self.m, self.es)
            self.step(tau, 'locomotion'); j += 1
        return self.stop('arrived')

    def line_up(self, x_hat, want=X_HAT, v=0.15):
        """Trot straight until the measured edge distance becomes `want`: the start distance stage 5 verified the crawl from
        (edge 0.45 to 0.53 m ahead of the base, TI04). Progress is read from the estimate; then stop and stabilise."""
        move = x_hat - want
        if abs(move) < 0.02:
            return 'arrived'
        self.take('locomotion', f'line up: {move:+.3f} m')
        c = N.make_controller(self.m); c.gait = N.shifted(L9.gaits()['trot'], self.d.time); c.cmd[:] = [np.sign(move) * v, 0.0, 0.0]
        p0, j = self.br.pose2d(), 0
        while abs(np.hypot(*(self.br.pose2d()[:2] - p0[:2]))) < abs(move) - 0.01 and j < 20000:
            if j % 2 == 0:
                tau = c(self.m, self.es)
            self.step(tau, 'locomotion'); j += 1
        return self.stop('arrived')

    def walk(self, goal=None, yaw=None, t_max=40.0):
        """Module 09 trot driven by the module 15 Navigator to `goal`, or turned in place to `yaw`, from the InEKF estimate.
        FR06's monitor reads the IMU every tick. Returns 'arrived', 'fell', 'fault' or 'timeout'."""
        self.take('locomotion', f'walk to {np.round(goal, 2).tolist()}' if goal is not None else f'turn to {np.degrees(yaw):.0f} deg')
        c = N.make_controller(self.m); c.gait = N.shifted(L9.gaits()['trot'], self.d.time)
        nav = N.Navigator(self.occ, RES, self.org, goal) if goal is not None else None
        mon = A.FallMonitor(); cmd, t_nav, t0, t_ok, j = np.zeros(3), -1.0, self.d.time, None, 0
        while self.d.time - t0 < t_max:
            t = self.d.time
            if j % 2 == 0:
                gy, ac = (self.sens.last or (None, None))[:2]
                if gy is not None and mon.update(t, gy, ac):
                    return 'fell'
                if t - t_nav >= N.NAV_DT - 1e-9:
                    t_nav = t; pose = self.br.pose2d()
                    if nav is not None:
                        v, w, _ = nav.step(pose); cmd = np.array([v, 0.0, w])
                        if nav.done:
                            return self.stop('arrived')
                    else:
                        e = wrap(yaw - pose[2]); cmd = np.array([0.0, 0.0, float(np.clip(1.5 * e, -0.6, 0.6))])
                        t_ok = (t_ok or t) if abs(e) < np.radians(1.5) else None
                        if t_ok is not None and t - t_ok >= 0.5:
                            return self.stop('arrived')
                c.cmd[:] = cmd
                try:
                    tau = c(self.m, self.es)
                except ValueError:
                    return 'fault'
            self.step(tau, 'locomotion'); j += 1
        return 'timeout'

    def stop(self, status, t_max=6.0):
        """Stop and stabilise: module 09's stand gait until FR15's gate (standing, base above 0.27 m, 0.3 s)."""
        loc = L9.Locomotion(self.m, L9.gaits()['stand']); gate = F15.Gate(); t0 = self.d.time; j = 0
        while self.d.time - t0 < t_max:
            if j % 2 == 0:
                try:
                    tau = loc(self.m, self.es)
                except ValueError:
                    return 'fault'
            self.step(tau, self.owner); j += 1
            if gate(self.m, self.d):
                return status
        return 'not stable'

    def skill(self, sk):
        self.take('skill', sk.name)
        r = ml.run_skill(self.m, self.d, sk, runner=self.runner)
        if r['status'] in ('aborted', 'cancelled'):
            self.take('skill', f'return_to_stand after {r["status"]}')
            ml.run_skill(self.m, self.d, ml.return_to_stand(), runner=self.runner)
        return r['status'], r.get('reason', '')

    def assess(self):
        """TI14's depth-ray sensor from the robot's real pose (2000 rays against group 0, range noise 3 mm + 0.2 %), stage 11
        detect_step on the cloud in the robot's frame, then classify with h + 2 sigma_h <= the stage 5 limit."""
        d = self.d; R = quat_to_R(d.qpos[3:7]); pe = self.br.pose2d()
        yaw = np.arctan2(R[1, 0], R[0, 0])
        R = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])   # level camera, as in TI14
        org = np.r_[d.qpos[:2], 0.0] + R @ TI14.CAM                                 # CAM: 0.30 m ahead, 0.32 m above the floor
        P, gid = [], np.zeros(1, np.int32)
        for az in np.deg2rad(np.linspace(*TI14.AZ_DEG, TI14.NAZ)):
            for el in np.deg2rad(np.linspace(*TI14.EL_DEG, TI14.NEL)):
                v = R @ np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
                r = mujoco.mj_ray(self.m, d, org, v, np.array([1, 0, 0, 0, 0, 0], np.uint8), 1, -1, gid)
                if r > 0:
                    r += self.scan_rng.normal(0, TI14.SIGMA_ABS + TI14.SIGMA_REL * r)
                    P.append(R.T @ (org + r * v - np.r_[d.qpos[:2], 0.0]))     # the sensor measures in its own frame
        det = T.detect_step(np.array(P), z_floor=0.0)
        if not det['detected']:
            return dict(detected=False, decision='not traversable')
        x_hat = det['offset'] / np.cos(det['yaw'])                                  # measured edge distance ahead of the base
        return dict(detected=True, height=float(det['height']), x_hat=float(x_hat), x_edge_map=float(pe[0] + x_hat * np.cos(pe[2])),
                    x_edge_crawl=float(d.qpos[0] + x_hat * np.cos(yaw)), n_points=len(P),
                    decision=T.classify(det['height'], TI14.SIGMA_H, H_LIMIT, TI14.K_SIGMA))

    def approach(self, note):
        """Walk to the sensing distance (the walk recovers and re-localises if the robot falls), face the step, assess it and, if it
        is traversable, line up. The assessment is the one taken at the sensing distance: after the line-up the edge is inside the
        fan's blind zone, so there is no second measurement. Returns the assessment, or None if the robot did not get there."""
        if note('navigate to the step', self.leg('step', APPROACH)) != 'arrived' or note('face the step', self.leg('face', yaw=0.0)) != 'arrived':
            return None
        a = self.assess(); note('assess', a['decision'], **{k: v for k, v in a.items() if k != 'decision'})
        if a['decision'] == 'traversable':
            note('line up', self.line_up(a['x_hat']))
        return a

    def climb(self, x_e):
        """Stage 5's crawl over the edge (TI04), then back down walking backwards (5.09). The crawl plans on the known terrain
        (ray casts of the model, stage 5's limitation) and reads the base pose from the simulator."""
        self.take('terrain', f'cross_edge up at x = {x_e:.3f}')
        pose = S5.G.TerrainPosture(self.m, self.d, S5.G.Terrain(self.m), rec=self.after_step)
        try:
            S5.S.prepare(pose, self.m); pose.H0 = pose.p[2] - S5.G.ground_plane(pose.P, pose.p[:2])[0]
        except S5.G.Rejected as e:                 # the standing posture is outside the leg's reach: refused before any motion
            return f'rejected: {e}', None
        ev, marks = [], {}
        place, relaxed = S5.S.place, self.margin_relaxed

        def place_or_relax(pose, leg, x, ev, gait=S5.S.GAIT, **kw):
            """Stage 5's crawl step. If the planned posture is out of the leg's reach, the same step with a smaller CoM margin: the
            body shifts less far over the other three feet, at the price of stability margin. The robot stands throughout."""
            try:
                return place(pose, leg, x, ev, gait, **kw)
            except S5.G.Rejected as e:
                if e.reason != 'too_far':
                    raise
                for mg in MARGINS:
                    try:
                        place(pose, leg, x, ev, dict(gait, margin=mg), **kw)
                        relaxed.append(dict(t=round(float(self.d.time), 2), leg=leg, x=round(float(x), 3), margin=mg)); return
                    except S5.G.Rejected as e2:
                        if e2.reason != 'too_far':
                            raise
                raise e
        S5.S.place = place_or_relax
        try:
            up = S5.S.run_safely(S5.S.cross_edge, pose, x_e, ev, marks, 'up')
            on_top = float(self.d.qpos[2])
            if up != 'done':
                return up, None
            self.take('terrain', 'cross_edge down, backwards')
            down = S5.S.run_safely(S5.S.cross_edge, pose, x_e, ev, marks, 'down', **S5.S.DESCENT)
        finally:
            S5.S.place = place
        return up, dict(down=down, base_z_on_top=on_top)

    def recover(self):
        """FR17 after a fall: FR11 runner (posture label, primitive, retries, safe stop), then the re-localisation below."""
        self.recoveries += 1
        self.take('recovery', f'fall #{self.recoveries}')
        r, att = self._runner()
        r.t0 = self.d.time
        return r.run() and self._reinit(r, att)

    def relocalise(self):
        """The same re-localisation for a robot that is standing but may not be where its estimate says (a climb that was
        refused or abandoned after the crawl moved it): stand gate, still second, lidar scan match, new InEKF."""
        self.take('recovery', 're-localise after a failed climb')
        r, att = self._runner()
        return self._reinit(r, att)

    def _runner(self):
        """FR11 runner on the shared sensors, plus a gyro-integrated attitude started from the frozen filter's state."""
        flt = self.br.flt
        R_f, p_f, bg = flt.R.copy(), (flt.p - flt.R @ self.br.r_imu).copy(), flt.bg.copy()
        att = RA.GyroAttitude(R_f, bg, N.CTRL_DT)
        r = R11.Runner(self.m, self.d, self.cfg['seed'], rec=lambda m, d: self.after_step(m, d, sense=False)); r.prop = self.sens
        upd = r.clf.update
        r.clf.update = lambda gy, ac, q: (att.update(gy), upd(gy, ac, q))[1]
        r.R_f, r.p_f = R_f, p_f
        return r, att

    def _reinit(self, r, att):
        """FR15 reinit as in FR17: module 09 stand gait (on the simulator state, FR15's limitation) through the runner's step,
        which keeps the IMU feeding; after the gate, STAND_S of still stand averaged for the gyro bias and gravity; FR16 scan
        match (prior inflated to 1 m and 10 deg); new InEKF at the matched pose."""
        R_f, p_f = r.R_f, r.p_f
        loc, gate = L9.Locomotion(self.m, L9.gaits()['stand']), F15.Gate()
        gy_s, ac_s, n, t_ready = np.zeros(3), np.zeros(3), 0, None
        for _ in range(round(6.0 / self.m.opt.timestep)):
            r.step(loc(self.m, self.d))
            if r.k % 2 == 0 and t_ready is not None and self.sens.last is not None and self.sens.last[0] is not None:
                gy_s += self.sens.last[0]; ac_s += self.sens.last[1]; n += 1
            if t_ready is None and gate(self.m, self.d):
                t_ready = self.d.time
            if t_ready is not None and self.d.time - t_ready >= C17.STAND_S:
                break
        if n == 0:
            return False
        g_body = ac_s / n
        src = (RA.lidar(self.m, self.d, np.random.default_rng(self.cfg['seed'] + 4242 + len(self.relocalisations))) @ RA.level_R(g_body, 0.0).T)[:, :2]
        x0 = np.r_[p_f[:2] + (R_f @ self.br.r_imu)[:2], RA.yaw_of(att.R)]
        fix, _, _ = RA.match(src, x0, np.diag([C17.SD_POS ** 2, C17.SD_POS ** 2, C17.SD_YAW ** 2]))
        R0 = RA.level_R(g_body, float(fix[2]))
        br = N.Bridge(self.m, self.d, self.sens, 'inekf'); F0, _, _ = br.legs(self.sens.q)
        br.start(R0, np.r_[fix[:2] - (R0 @ br.r_imu)[:2], N.FOOT_Z - np.mean((F0 + br.r_imu) @ R0.T, 0)[2]], bg0=gy_s / n)
        self.br = br; self.es = br.tick(self.d)
        err = float(np.hypot(*(br.pose2d()[:2] - self.d.qpos[:2])))
        self.relocalisations.append(dict(t=round(float(self.d.time), 2), err_m=err))
        self.relocalised = self.relocalisations[0]
        return True

    def leg(self, name, goal=None, yaw=None):
        """One walk with the recovery loop around it."""
        while True:
            st = self.walk(goal, yaw)
            if st != 'fell':
                return st
            if self.recoveries >= MAX_RECOVERIES or not self.recover():
                return 'fell, not recovered'

    def run(self):
        out = dict(cfg=self.cfg, shove=self.shove, steps=[])
        t_wall = time.time()

        def note(name, status, **kw):
            out['steps'].append(dict(step=name, status=status, t=round(float(self.d.time), 2), **kw))
            return status
        self.settle()
        ok = note('navigate to target', self.leg('target', TARGET)) == 'arrived'
        if ok:
            note('greet', *self.skill(ml.build(ml.load_skill('stretch_front_legs')))[:1])
            note('return to standing', self.skill(ml.return_to_stand())[0])
        climbed, tries = False, 0
        while ok and not climbed and tries < MAX_CLIMBS:
            tries += 1
            a = self.approach(note)
            if a is None:
                ok = False
                break
            if a['decision'] != 'traversable':
                break
            up, info = self.climb(a['x_edge_crawl'])
            note('climb', up); climbed = up == 'done'
            if info:
                note('descend', info['down'], base_z_on_top=info['base_z_on_top'])
            if up.startswith('fell') or (info and info['down'].startswith('fell')):
                ok = self.recoveries < MAX_RECOVERIES and self.recover()
            elif info and info['down'] != 'done':      # descent refused: the robot is on the step, stop and report
                ok = False
            elif not climbed and tries < MAX_CLIMBS:   # climb refused: it may have moved the robot, so re-localise first
                ok = self.relocalise()
            if ok:
                ok = note('back off and stabilise', self.backoff()) == 'arrived'
        if ok:
            note('return to start', self.leg('home', np.array(self.cfg['start'][:2])))
        home = float(np.hypot(*(self.d.qpos[:2] - np.array(self.cfg['start'][:2]))))
        stood = ml.standing(self.m, self.d)[0]
        out.update(success=bool(ok and out['steps'][-1]['status'] == 'arrived' and climbed and stood),
                   climbed=climbed, home_error_m=home, ends_standing=bool(stood), recoveries=self.recoveries,
                   relocalised=self.relocalised, relocalisations=self.relocalisations, margin_relaxed=self.margin_relaxed, events=self.events, mission_s=float(self.d.time),
                   energy_J=self.energy, peak_torque_frac=self.peak, wall_s=time.time() - t_wall,
                   est_error_end_m=float(np.hypot(*(self.br.pose2d()[:2] - self.d.qpos[:2]))),
                   overlap=self.check_ownership(), log=np.array(self.log).round(4).tolist())
        return out

    def check_ownership(self):
        """Every step was taken by the owner of that moment (step() asserts it); report the handover count."""
        return dict(handovers=len(self.events), owners=sorted({e[2] for e in self.events}))


def one(seed, shove=None, h=None):
    cfg = draw(seed)
    if h is not None:                                # a chosen step height, e.g. above stage 5's limit
        cfg['h'] = h
    try:
        return Mission(cfg, shove).run()
    except AssertionError as e:                      # Mission.step: a caller that does not own the motors
        return dict(cfg=cfg, shove=shove, steps=[], success=False, ownership_violation=str(e))


def judge(rows, checks):
    ok = lambda r: r['success']  # noqa: E731
    step = lambda r, name: any(s['step'] == name and s['status'] in ('success', 'done') for s in r['steps'])  # noqa: E731
    m = dict(mission_success_rate=float(np.mean([ok(r) for r in rows])), climb_success_rate=float(np.mean([step(r, 'climb') for r in rows])),
             greet_success_rate=float(np.mean([step(r, 'greet') for r in rows])),
             home_error_max_m=float(max(r.get('home_error_m', np.inf) for r in rows)), mission_s_max=float(max(r.get('mission_s', np.inf) for r in rows)),
             ownership_violations=int(sum('ownership_violation' in r for r in rows)),
             recovered_rate=float(np.mean([r.get('recoveries', 0) > 0 and r['success'] for r in rows])))
    out = {}
    for k, rule in checks.items():
        (op, x), = rule.items(); v = m[k]
        out[k] = dict(value=v, rule=f'{op} {x}', passed=bool(v <= x if op == 'max' else v >= x if op == 'min' else v == x))
    return out, all(c['passed'] for c in out.values())


def batch(seeds, name, shove=None):
    with cf.ProcessPoolExecutor(len(seeds)) as ex:
        rows = list(ex.map(one, seeds, [shove] * len(seeds)))
    (HERE / 'results').mkdir(exist_ok=True)
    acc = json.loads((HERE / 'acceptance.json').read_text())
    checks, passed = judge(rows, acc['shove_checks' if shove else 'checks']) if name != 'tuning' else judge(rows, acc['checks'])
    (HERE / 'results' / f'{name}.json').write_text(json.dumps(dict(status=('verified' if passed else 'failed') if name != 'tuning' else
                                                                    ('tuning-pass' if passed else 'tuning-fail'), checks=checks,
                                                                    date=time.strftime('%Y-%m-%d'), runs=rows), default=float) + '\n')
    print(name, 'passed' if passed else 'FAILED', {k: v['value'] for k, v in checks.items()})
    for r in rows:
        print(r['cfg']['seed'], 'success' if r['success'] else 'FAILED', [(s['step'], s['status']) for s in r['steps']],
              f"home {r['home_error_m']:.3f} m, {r['mission_s']:.0f} s sim, {r['wall_s']:.0f} s wall, recoveries {r['recoveries']}", flush=True)


SHOVE = dict(t0=17.0, dur=0.12, F=[0.0, -450.0])    # FR17's blow (430 to 480 N x 0.12 s), during the walk to the step


def video(seed, shove=''):
    """The whole mission at 10x, with FR17's blow if `shove` is given. sim.Recorder stops at 25 s of sim time (MODULE_SPEC limit) and the mission lasts about 170 s, so
    frames are taken here every 1/3 s of sim time and written as a 30 fps stream."""
    mp4 = HERE / 'media' / 'p15_mission.mp4'; mp4.parent.mkdir(exist_ok=True)
    ms = Mission(draw(int(seed)), SHOVE if shove else None)
    cam = sim.Recorder(ms.m, None, width=960, height=540, distance=3.0, azimuth=135, elevation=-25)
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', '960x540', '-r', '30',
                           '-i', '-', '-c:v', 'libx264', '-crf', '26', '-pix_fmt', 'yuv420p', str(mp4)], stdin=subprocess.PIPE)
    nxt = [0.0]

    def grab(m, d):
        if d.time >= nxt[0]:
            ff.stdin.write(cam.render(d).tobytes()); nxt[0] += 1 / 3
    ms.rec = grab
    out = ms.run(); ff.stdin.close(); ff.wait()
    print(out['success'], out['mission_s'], [(s['step'], s['status'], s['t']) for s in out['steps']], mp4)


if __name__ == '__main__':
    what = sys.argv[1]
    if what == 'one':
        r = one(int(sys.argv[2]), h=float(sys.argv[3]) if len(sys.argv) > 3 else None); r.pop('log', None); print(json.dumps(r, default=float, indent=1))
    elif what == 'video':
        video(*sys.argv[2:])
    else:
        batch(dict(tuning=TUNING, heldout=HELDOUT, shove=HELDOUT)[what], what, SHOVE if what == 'shove' else None)
