"""Controller ownership and skill execution for the bridge (modules/m18_ros2 README, "Skills over ROS 2").

One owner commands the actuators at a time. The sim thread reads the owner once per control tick and runs that owner's
controller and no other; nothing else writes d.ctrl:

    locomotion  module 09 gait controller on the filtered /cmd_vel (and ~/drive_on_heading)   Bridge.step(lag)
    skill       a motionlab skill, run_skill(runner=self.runner), from an /execute_skill goal  skills/motionlab/skill.py
    manual      the joint servo on /joint_commands (the ros2_control hardware interface)       run_manual()
    recovery    after a fault: safe hold, return_to_stand, or a latched joint hold            recover()

Rules. A goal is accepted only while locomotion owns the robot and no goal is active; from acceptance on, /cmd_vel and
drive_on_heading goals are refused (counted in /safety_state), never queued. Before a skill or manual starts, locomotion stops
safely: command ramp to zero, stand gait at a touchdown instant, then the skill's precondition. A skill stops on success,
cancel, goal timeout or a safety fault; cancel and fault end in motionlab's hold (balance with four feet down, else a joint
hold). manual ends in a 0.5 s joint hold. Then locomotion restarts from the stand gait, or, after a fault, recovery runs
return_to_stand; if the feet are not all down, the joints are held and the fault latches until the bridge restarts.

Threads: on_goal, execute and on_joint_cmd run on the executor; everything that touches MuJoCo runs on the sim thread
(serve, recover, the runner). execute awaits an rclpy Future the sim thread completes, so it never blocks the executor and a
cancel request is served even by the single-threaded executor."""
import copy
import dataclasses
import json
import math
import re
import sys
import threading
import time

import numpy as np
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.task import Future
from sensor_msgs.msg import JointState

from go2_mujoco_bridge.action import ExecuteSkill
from builtin_interfaces.msg import Time

from go2_mujoco_bridge.core import F_ON, modules_dir, stamp
from go2_mujoco_bridge.msg import SafetyState, SkillState

QOS_STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATE_EVERY = 25                 # ticks: /skill_state, /safety_state and action feedback at 10 Hz
STOP_LIMIT = 3.0                 # s (sim) for locomotion to stop and meet the skill's precondition
MANUAL_HOLD = 0.5                # s (sim) of joint hold after manual ends
PLAN_DRIFT = 0.02                # rad: joints may move this much under the stand gait while the plan is computed
SPEC_KEYS = {'moves', 'frames', 'interp', 'controller', 'safety', 'timeout', 'tol', 'precondition', 'approach_s'}
OWNERS = ('locomotion', 'skill', 'manual', 'recovery')


def _motionlab():
    root = modules_dir().parent / 'skills'
    if str(root) not in sys.path:
        sys.path.append(str(root))
    import motionlab
    return motionlab


class Goal:
    """One accepted /execute_skill goal. gh and future are set by execute(); the sim thread starts it once both exist."""

    def __init__(self, name, skill, params, timeout):
        self.name, self.skill, self.params, self.timeout = name, skill, params, timeout
        self.gh = self.future = None
        self.why = None                 # 'timeout' when the goal timeout, not a client, cancelled the skill
        self.t0 = self.t_run = None     # sim times: execution start, skill start
        self.wall_accept = time.monotonic()
        self.wall_run = None


class Executive:
    def __init__(self, bridge):
        b = self.b = bridge
        n = b.node
        self.ML = _motionlab()
        self.owner, self.phase, self.goal, self.fault = 'locomotion', 'idle', None, ''
        self.pending_fault, self.latched_hold = '', None
        self.last = ('', '', '')
        self.rejected = dict(cmd_vel=0, joint=0, goals=0)
        self.tilt, self.height = 0.0, 0.0
        self.jcmd, self.jcmd_lat, self.n_runner = None, [], 0
        self.index = {name: i for i, name in enumerate(b.core.joint_names)}
        b.pubs['skill_state'] = b.make_pub(SkillState, '/skill_state', QOS_STATE)
        b.pubs['safety_state'] = b.make_pub(SafetyState, '/safety_state', QOS_STATE)
        self.sub = n.create_subscription(JointState, '/joint_commands', self.on_joint_cmd, qos_profile_sensor_data)
        self.server = ActionServer(n, ExecuteSkill, '/execute_skill', execute_callback=self.execute,
                                   goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)

    def destroy(self):
        self.server.destroy()
        self.b.node.destroy_subscription(self.sub)

    # ---- executor thread ------------------------------------------------------------------------------------------------
    def make_skill(self, name, params):
        """Skill object for a goal, or None for manual. Raises ValueError on anything it cannot run: the goal is refused
        before anything moves. Names are file stems of skills/library, checked against a pattern (no paths)."""
        ML = self.ML
        if not isinstance(params, dict):
            raise ValueError('parameters must be a JSON object')
        if name == 'manual':
            bad = set(params) - {'duration'}
            dur = float(params.get('duration', 10.0))
            if bad or not (math.isfinite(dur) and dur > 0):
                raise ValueError(f'manual takes {{"duration": s > 0}}, got {params}')
            return None
        if name == 'return_to_stand':
            if set(params) - {'T'}:
                raise ValueError('return_to_stand takes {"T": s}')
            return ML.return_to_stand(T=float(params.get('T', 1.5)))
        if not re.fullmatch(r'[a-z0-9_]{1,64}', name):
            raise ValueError(f'bad skill name {name!r}')
        try:
            spec = ML.load_skill(name)
        except FileNotFoundError:
            raise ValueError(f'no skill {name!r} in skills/library') from None
        if set(params) - SPEC_KEYS:
            raise ValueError(f'unknown parameters {sorted(set(params) - SPEC_KEYS)}; allowed {sorted(SPEC_KEYS)}')
        return ML.build({**spec, **params})

    def on_goal(self, req):
        b = self.b
        try:
            params = json.loads(req.parameters or '{}')
            skill = self.make_skill(req.skill, params)
        except (ValueError, TypeError, KeyError) as e:
            return self._refuse(req.skill, f'invalid goal: {e}')
        if b.p['pacing'] != 'thread':
            return self._refuse(req.skill, 'skills need pacing:=thread')
        with b.lock:
            if self.goal is not None or self.owner != 'locomotion':
                busy = self.goal.name if self.goal is not None else self.owner
                return self._refuse(req.skill, f'actuators owned by {self.owner} ({busy})', locked=True)
            self.goal = Goal(req.skill, skill, params, float(req.timeout))
            if skill is None:
                self.goal.duration = float(params.get('duration', 10.0))
            self.owner = 'manual' if skill is None else 'skill'   # /cmd_vel is refused from this line on
            b.filter.set((0.0, 0.0, 0.0), b.core.t)              # locomotion starts ramping down now
        b.node.get_logger().info(f'/execute_skill {req.skill} accepted, owner {self.owner}')
        return GoalResponse.ACCEPT

    def _refuse(self, name, why, locked=False):
        self.rejected['goals'] += 1
        if not locked:
            self.last = (name, 'rejected', why)
        self.b.node.get_logger().warn(f'/execute_skill {name} rejected: {why}')
        return GoalResponse.REJECT

    async def execute(self, gh):
        g = self.goal
        g.future = Future()
        g.gh = gh                                      # the sim thread starts the goal once gh is set
        res = await g.future
        if res.status == 'cancelled' and gh.is_cancel_requested:
            gh.canceled()
        elif res.success:
            gh.succeed()
        else:
            gh.abort()
        return res

    def on_joint_cmd(self, msg):
        """/joint_commands (sensor_msgs/JointState, from the ros2_control hardware interface): all 12 joints by name,
        position required, velocity and effort optional, all finite. Applied only while manual owns the actuators."""
        rx = time.time()
        if self.owner != 'manual':
            self.rejected['joint'] += 1
            return
        n = len(self.index)
        try:
            order = np.array([self.index[nm] for nm in msg.name])
            if len(order) != n or len(set(order.tolist())) != n or len(msg.position) != n:
                raise KeyError
            q = np.empty(n); dq = np.zeros(n); tau = np.zeros(n)
            q[order] = msg.position
            if len(msg.velocity):
                dq[order] = msg.velocity
            if len(msg.effort):
                tau[order] = msg.effort
        except (KeyError, ValueError):
            self.rejected['joint'] += 1
            return
        if not (np.all(np.isfinite(q)) and np.all(np.isfinite(dq)) and np.all(np.isfinite(tau))):
            self.rejected['joint'] += 1
            return
        st = msg.header.stamp
        if st.sec:                                     # wall-clock stamp of the sender (the hardware interface's write())
            self.jcmd_lat.append(rx - (st.sec + 1e-9 * st.nanosec))
        self.jcmd = (q, dq, tau, self.b.core.t)        # swapped whole: the sim thread never sees half an update

    # ---- sim thread -----------------------------------------------------------------------------------------------------
    def ready(self):
        g = self.goal
        return g is not None and g.gh is not None

    def set_phase(self, phase):
        if phase != self.phase:
            self.phase = phase
            self.publish()

    def tick_done(self, k, tilt, height):
        """Called by Bridge.step after every tick: state topics and feedback at 10 Hz, the locomotion fault check."""
        self.tilt, self.height = tilt, height
        if self.owner == 'locomotion' and self.goal is None and tilt > self.b.p['max_tilt_deg'] and not self.pending_fault:
            self.pending_fault = f'tilt {tilt:.1f} deg during locomotion'
        if k % STATE_EVERY == 0:
            self.publish()

    def publish(self):
        b, g = self.b, self.goal
        if 'skill_state' not in b.pubs:
            return
        st = Time(sec=stamp(b.core.t)[0], nanosec=stamp(b.core.t)[1])
        el = b.core.t - g.t0 if g is not None and g.t0 is not None else 0.0
        b.pubs['skill_state'].publish(SkillState(
            stamp=st, owner=self.owner, skill=g.name if g else '', phase=self.phase, elapsed=float(el),
            last_skill=self.last[0], last_status=self.last[1], last_reason=self.last[2]))
        jc = self.jcmd
        b.pubs['safety_state'].publish(SafetyState(
            stamp=st, ok=not self.fault, fault=self.fault, tilt_est_deg=float(self.tilt), height_est=float(self.height),
            cmd_vel_rejected=self.rejected['cmd_vel'], joint_commands_rejected=self.rejected['joint'],
            goals_rejected=self.rejected['goals'], cmd_vel_stale=bool(b.core.t - b.filter.t_rx > b.filter.timeout),
            joint_commands_stale=bool(self.owner == 'manual' and (jc is None or b.core.t - jc[3] > b.p['manual_timeout']))))
        if g is not None and g.gh is not None and g.t0 is not None:
            g.gh.publish_feedback(ExecuteSkill.Feedback(phase=self.phase, elapsed=float(el), owner=self.owner,
                                                        tilt_est_deg=float(self.tilt)))

    def interrupted(self, g):
        t = self.b.core.t - g.t0
        if not self.b.running:
            return 'cancelled', 'bridge stopped'
        if g.gh.is_cancel_requested:
            return 'cancelled', f'cancel requested at {t:.2f} s'
        if g.timeout > 0 and t > g.timeout:
            return 'timeout', f'goal timeout {g.timeout:g} s'
        return None

    def runner(self, m, d, ctrl, duration, on_step=None):
        """sim.run's signature for run_skill: the skill's controller every physics step, paced, topics published."""
        b = self.b
        self.n_runner += 1
        if self.goal is not None:
            self.set_phase('running' if self.n_runner == 1 else 'holding')
            if self.goal.wall_run is None:
                self.goal.wall_run = time.monotonic()
        for _ in range(round(duration / m.opt.timestep) // b.core.dec):
            if not b.running:
                return
            b.step(b.pacer.wait(), ctrl, on_step)

    def monitor(self, m, d, name, t):
        r = self.interrupted(self.goal)
        if r is not None:
            self.goal.why = r[0]
            return 'cancel'
        return None

    def serve(self):
        """Run the accepted goal to its end: stop locomotion, run, result, hand the actuators back."""
        b, c, g, ML = self.b, self.b.core, self.goal, self.ML
        g.t0, self.n_runner, metrics, t_run = c.t, 0, {}, 0.0
        self.set_phase('stopping')
        r = self.stop_locomotion(g)
        t_stop, g.wall_stopped = c.t - g.t0, time.monotonic()
        if r is None:
            g.t_run = c.t
            if g.skill is None:
                status, reason, metrics = self.run_manual(g)
            else:
                skill, r, feas = self.plan(g)
                if r is None:
                    g.t_run = c.t
                    res = ML.run_skill(c.m, c.d, skill, monitor=self.monitor, runner=self.runner, feasibility=False)
                    status, reason, metrics = res['status'], res['reason'], res.get('metrics', {})
                    if status == 'cancelled' and g.why == 'timeout':
                        status, reason = 'timeout', f'goal timeout {g.timeout:g} s'
                else:
                    status, reason = r
                metrics.update(feas)
            t_run = c.t - g.t_run
        else:
            status, reason = r
        metrics['stop_wall_s'] = g.wall_stopped - g.wall_accept          # acceptance to the end of the safe stop
        result = ExecuteSkill.Result(success=status == 'success', status=status, reason=reason, stop_time=float(t_stop),
                                     run_time=float(t_run), metrics=json.dumps(metrics, default=float))
        self.last = (g.name, status, reason)
        b.node.get_logger().info(f'/execute_skill {g.name}: {status} {reason} (stop {t_stop:.3f} s, run {t_run:.3f} s)')
        with b.lock:
            self.goal = None                       # the owner stays until the handback below
        g.future.set_result(result)
        if status == 'aborted':
            self.recover(reason, hold=False)       # motionlab has already held the robot for abort_hold_s
        else:
            self.handback()

    def stop_locomotion(self, g):
        """Mode-dependent safe stop of locomotion: the command filter ramps to zero (module 09's acceleration limits), the
        stand gait takes over at a touchdown instant, then wait for the skill's precondition (four feet down for manual)."""
        b, c, ML = self.b, self.b.core, self.ML
        pre = ML.skill.four_down if g.skill is None else g.skill.precondition
        stage = 0
        while True:
            r = self.interrupted(g)
            if r is not None:
                return r
            if stage == 0 and not np.any(b.filter.u):
                stage = 1
            if stage == 1 and c.stand_when_down():
                stage = 2
            if stage == 2 and pre(c.m, c.d)[0]:
                return None
            if c.t - g.t0 > STOP_LIMIT:
                return 'precondition_failed', f'not ready {STOP_LIMIT:g} s after the stop began: {pre(c.m, c.d)[1]}'
            b.step(b.pacer.wait())

    def plan(self, g):
        """Precondition, plan and feasibility check of a library skill (motionlab.run_skill would do them at its start).
        They take about a second of Python, so they run in a worker thread on a copy of the state while this thread keeps
        holding the joints where they are (joint PD, no gait: the stand gait lets them settle by several hundredths of a
        radian, which would make the plan start somewhere else): /clock, the topics and every watchdog keep going instead
        of freezing for that second.
        Returns (skill with the plan frozen, None, metrics) or (None, (status, reason), metrics)."""
        b, c, ML = self.b, self.b.core, self.ML
        ok, why = g.skill.precondition(c.m, c.d)
        if not ok:
            return None, ('precondition_failed', why), {}
        if g.skill.plan is None:                       # a timed skill: nothing to plan
            return g.skill, None, {}
        d0, out, w0 = copy.copy(c.d), {}, time.monotonic()

        def work():
            try:
                tr = g.skill.plan(c.m, d0)
                out.update(traj=tr, rep=ML.check(c.m, d0, tr, ML.Limits.from_model(c.m)))
            except Exception as e:                     # noqa: BLE001  (reported as the goal's result)
                out['err'] = e
        th = threading.Thread(target=work, daemon=True)
        th.start()
        t0, r = c.t, None
        q0 = d0.qpos[c.idx.qpos].copy()
        hold = ML.joint_pdg()(c.m, lambda d: (q0, np.zeros(12), np.zeros(12), np.ones(4, bool)))
        while th.is_alive():                           # a cancel cannot stop the worker: it is answered when it ends
            r = r or self.interrupted(g)
            b.step(b.pacer.wait(), hold)
        feas = dict(plan_wall_s=time.monotonic() - w0, plan_sim_s=c.t - t0)
        if r is not None:
            return None, r, feas
        if 'err' in out:
            return None, ('infeasible', f'plan failed: {out["err"]!r}'), feas
        rep = out['rep']
        feas['feasibility'] = dict(ok=rep['ok'], failures=rep['failures'], worst=rep['worst'])
        if not rep['ok']:
            return None, ('infeasible', ', '.join(f['check'] for f in rep['failures'])), feas
        drift = float(np.abs(c.d.qpos[c.idx.qpos] - d0.qpos[c.idx.qpos]).max())
        feas['plan_drift_rad'] = drift
        if drift > PLAN_DRIFT:
            return None, ('precondition_failed', f'joints moved {drift:.3f} rad while planning'), feas
        return dataclasses.replace(g.skill, plan=lambda m, d, tr=out['traj']: tr), None, feas

    def _servo(self, q_hold_from):
        """Joint servo of the manual owner, every physics step: tau = tau_ff + kp (q* - q) + kd (dq* - dq) from the newest
        /joint_commands while it is younger than manual_timeout, else a damped hold where the joints were when it went
        stale (the watchdog)."""
        b, c = self.b, self.b.core
        kp, kd, tmo, ix, iv = b.p['manual_kp'], b.p['manual_kd'], b.p['manual_timeout'], c.idx.qpos, c.idx.qvel
        hold = [q_hold_from]

        def ctrl(m, d):
            q, dq = d.qpos[ix], d.qvel[iv]
            j = self.jcmd
            if j is not None and d.time - j[3] <= tmo:
                hold[0] = None
                return j[2] + kp * (j[0] - q) + kd * (j[1] - dq)
            if hold[0] is None:
                hold[0] = q.copy()
            return kp * (hold[0] - q) - kd * dq
        return ctrl

    def run_manual(self, g):
        b, c = self.b, self.b.core
        self.jcmd, self.jcmd_lat = None, []          # a command sent before ownership is stale by definition
        ctrl = self._servo(c.d.qpos[c.idx.qpos].copy())
        self.set_phase('running')
        g.wall_run = time.monotonic()
        while True:
            r = self.interrupted(g)
            if r is not None:
                status, reason = r
                break
            if c.t - g.t_run >= g.duration:
                status, reason = 'success', f'manual for {g.duration:g} s'
                break
            if self.tilt > b.p['max_tilt_deg']:
                status, reason = 'aborted', f'tilt {self.tilt:.1f} deg'
                break
            b.step(b.pacer.wait(), ctrl)
        lat = np.array(self.jcmd_lat) * 1e3
        metrics = dict(joint_commands=len(lat), rate_hz=len(lat) / max(c.t - g.t_run, 1e-9),
                       latency_ms_median=float(np.median(lat)) if len(lat) else None,
                       latency_ms_p99=float(np.percentile(lat, 99)) if len(lat) else None)
        self.jcmd = None                                # stop applying commands: hold where the joints are now
        self.set_phase('holding')
        self.runner(c.m, c.d, self._servo(c.d.qpos[c.idx.qpos].copy()), MANUAL_HOLD)
        return status, reason, metrics

    def handback(self):
        b, c = self.b, self.b.core
        down, why = self.ML.skill.four_down(c.m, c.d)
        if not down:
            self.recover(f'handback refused: {why}', hold=True)
            return
        c.restart_gait()
        with b.lock:
            b.filter.reset()
            self.owner = 'locomotion'
        self.set_phase('idle')

    def recover(self, reason, hold):
        """Safe stop after a fault, then return_to_stand if all four feet are down, else latch a joint hold."""
        b, c, ML = self.b, self.b.core, self.ML
        m, d = c.m, c.d
        self.owner, self.fault, self.pending_fault = 'recovery', reason, ''
        self.set_phase('recovering')
        b.node.get_logger().warn(f'fault: {reason}; recovering')
        if hold:                                        # locomotion fault: motionlab's abort hold, here
            q, down = d.qpos[c.idx.qpos].copy(), c.sim.foot_forces(m, d)[:, 2] > F_ON
            safe = ML.balance_hold() if down.all() else ML.joint_pdg()
            self.runner(m, d, safe(m, lambda d: (q, np.zeros(12), np.zeros(12), down)), 1.0)
        if ML.skill.four_down(m, d)[0]:
            r = ML.run_skill(m, d, ML.return_to_stand(), runner=self.runner)
            if r['status'] == 'success':
                self.fault = ''
                c.restart_gait()
                with b.lock:
                    b.filter.reset()
                    self.owner = 'locomotion'
                self.set_phase('idle')
                return
            reason = f'{reason}; return_to_stand {r["status"]}: {r["reason"]}'
        q, down = d.qpos[c.idx.qpos].copy(), c.sim.foot_forces(m, d)[:, 2] > F_ON
        self.latched_hold = ML.joint_pdg()(m, lambda d: (q, np.zeros(12), np.zeros(12), down))
        self.fault = f'latched: {reason}'
        self.set_phase('latched')
        b.node.get_logger().error(f'{self.fault}; joints held until the bridge restarts')
