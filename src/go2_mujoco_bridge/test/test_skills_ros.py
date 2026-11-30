"""/execute_skill against a running bridge (modules/m18_ros2 README, "Skills over ROS 2"): success, cancel, timeout,
ownership rejection, safe stop on handover and on a fault, the manual owner. Needs the built package on the ROS
environment and the module venv on PYTHONPATH (README, "Run the skill tests"); skipped otherwise.

    ROS_DOMAIN_ID=61 python3 -m pytest -q src/go2_mujoco_bridge/test/test_skills_ros.py

One bridge process (rtf 1, real time) serves every test in file order; each test leaves the robot to locomotion, which the
next one checks before it starts."""
import json
import os
import shutil
import signal
import subprocess
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
try:
    from go2_mujoco_bridge.action import ExecuteSkill
    from go2_mujoco_bridge.msg import SafetyState, SkillState
except ImportError:
    pytest.skip('go2_mujoco_bridge interfaces not built/sourced', allow_module_level=True)
if shutil.which('ros2') is None:
    pytest.skip('ros2 CLI not on PATH', allow_module_level=True)

from action_msgs.msg import GoalStatus                                          # noqa: E402
from geometry_msgs.msg import Point, Twist, Vector3                                             # noqa: E402
from nav2_msgs.action import DriveOnHeading                                     # noqa: E402
from nav_msgs.msg import Odometry                                               # noqa: E402
from rclpy.action import ActionClient                                           # noqa: E402
from rclpy.executors import MultiThreadedExecutor                               # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data   # noqa: E402
from sensor_msgs.msg import JointState                                          # noqa: E402

QOS_STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Client:
    def __init__(self):
        rclpy.init()
        n = self.node = rclpy.create_node('skill_test')
        self.ac = ActionClient(n, ExecuteSkill, '/execute_skill')
        self.drive = ActionClient(n, DriveOnHeading, '/mujoco_bridge/drive_on_heading')
        self.skill_state, self.safety, self.odom, self.joints = [], [], [], None
        n.create_subscription(SkillState, '/skill_state', lambda m: self.skill_state.append((time.monotonic(), m)), QOS_STATE)
        n.create_subscription(SafetyState, '/safety_state', lambda m: self.safety.append(m), QOS_STATE)
        n.create_subscription(Odometry, '/odom_gt', lambda m: self.odom.append(m), qos_profile_sensor_data)
        n.create_subscription(JointState, '/joint_states', self._js, qos_profile_sensor_data)
        self.cmd = n.create_publisher(Twist, '/cmd_vel', 1)
        self.jcmd = n.create_publisher(JointState, '/joint_commands', qos_profile_sensor_data)
        self.ex = MultiThreadedExecutor(num_threads=2)
        self.ex.add_node(n)
        threading.Thread(target=self.ex.spin, daemon=True).start()

    def _js(self, m):
        self.joints = m

    def wait(self, pred, timeout, what):
        t = time.monotonic()
        while not pred():
            assert time.monotonic() - t < timeout, f'timed out waiting for {what}'
            time.sleep(0.02)

    def state(self):
        return self.skill_state[-1][1] if self.skill_state else None

    def idle(self, timeout=8.0):
        self.wait(lambda: self.state() is not None and self.state().owner == 'locomotion' and self.state().phase == 'idle',
                  timeout, 'locomotion idle')

    def send(self, skill, params=None, timeout=15.0):
        """Returns (goal handle or None if rejected, feedback list, result future)."""
        fb = []
        f = self.ac.send_goal_async(ExecuteSkill.Goal(skill=skill, parameters=json.dumps(params or {}), timeout=timeout),
                                    feedback_callback=lambda m: fb.append(m.feedback))
        self.wait(f.done, 5.0, 'goal response')
        gh = f.result()
        if not gh.accepted:
            return None, fb, None
        return gh, fb, gh.get_result_async()

    def result(self, fut, timeout=30.0):
        self.wait(fut.done, timeout, 'result')
        r = fut.result()
        return r.status, r.result

    def walk(self, vx, seconds):
        """Publish /cmd_vel at 20 Hz for `seconds` (wall)."""
        for _ in range(int(seconds * 20)):
            self.cmd.publish(Twist(linear=Vector3(x=float(vx))))
            time.sleep(0.05)


@pytest.fixture(scope='module')
def cl():
    env = dict(os.environ)
    extra = os.environ.get('BRIDGE_ARGS', '').split()            # e.g. '--ros-args -p log_path:=/tmp/skills.npz'
    # P-cores (cpus 0-15 on this machine): on an E-core the tick with a skill controller exceeds the 4 ms period (README)
    pin = ['taskset', '-c', os.environ.get('BRIDGE_CPUS', '0-15')] if os.environ.get('BRIDGE_CPUS', '0-15') else []
    p = subprocess.Popen([*pin, 'ros2', 'run', 'go2_mujoco_bridge', 'bridge', *extra], env=env, stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL, start_new_session=True)
    c = Client()
    try:
        assert c.ac.wait_for_server(timeout_sec=30), '/execute_skill never appeared'
        c.idle(30)
        yield c
    finally:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
        c.ex.shutdown()
        c.node.destroy_node()
        rclpy.shutdown()


def phases(fb):
    return [f.phase for i, f in enumerate(fb) if i == 0 or fb[i - 1].phase != f.phase]


def test_success(cl):
    cl.idle()
    gh, fb, fut = cl.send('crouch_and_rise')
    assert gh is not None
    status, r = cl.result(fut)
    assert status == GoalStatus.STATUS_SUCCEEDED and r.success and r.status == 'success', r.reason
    assert phases(fb)[:2] == ['stopping', 'running'] and all(f.owner == 'skill' for f in fb)
    cl.idle()
    assert cl.state().last_status == 'success'


def test_ownership_rejection(cl):
    cl.idle()
    n0 = cl.safety[-1]
    gh, _, fut = cl.send('crouch_and_rise')
    assert gh is not None
    cl.wait(lambda: cl.state().owner == 'skill', 3.0, 'skill owner')
    gh2, _, _ = cl.send('crouch_and_rise')                       # a second goal while one runs
    assert gh2 is None
    f = cl.drive.send_goal_async(DriveOnHeading.Goal(target=Point(x=1.0), speed=0.3))
    cl.wait(f.done, 5.0, 'drive response')
    assert not f.result().accepted                                # Nav2's DriveOnHeading refused too
    x0 = cl.odom[-1].pose.pose.position.x
    cl.walk(0.6, 1.0)                                             # /cmd_vel while the skill owns the robot
    # /safety_state is published by the sim thread every 0.1 s of sim time, which runs slower than wall time while a skill
    # is planned (README, measured latencies): wait for the counters to catch up
    cl.wait(lambda: cl.safety[-1].cmd_vel_rejected - n0.cmd_vel_rejected >= 15, 3.0, 'cmd_vel_rejected')
    s = cl.safety[-1]
    assert s.cmd_vel_rejected - n0.cmd_vel_rejected >= 15 and s.goals_rejected - n0.goals_rejected == 2, (
        n0, s, cl.state(), fut.done() and fut.result().result)
    assert abs(cl.odom[-1].pose.pose.position.x - x0) < 0.03     # nothing moved the base forward
    status, r = cl.result(fut)
    assert r.success, r.reason
    cl.idle()
    time.sleep(0.3)                                               # messages published before the handback have arrived
    n1 = cl.safety[-1].cmd_vel_rejected
    cl.walk(0.0, 0.3)                                             # after handback /cmd_vel is accepted again
    time.sleep(0.2)
    assert cl.safety[-1].cmd_vel_rejected == n1


def test_cancel(cl):
    cl.idle()
    gh, fb, fut = cl.send('crouch_and_rise')
    cl.wait(lambda: fb and fb[-1].phase == 'running', 5.0, 'running')
    time.sleep(0.8)
    t_cancel = time.monotonic()
    cf = gh.cancel_goal_async()
    cl.wait(cf.done, 3.0, 'cancel response')
    assert len(cf.result().goals_canceling) == 1
    status, r = cl.result(fut)
    assert status == GoalStatus.STATUS_CANCELED and r.status == 'cancelled' and not r.success
    assert 'holding' in phases(fb)                                # motionlab's safe hold ran before the handback
    cl.idle()
    back = next(t for t, m in cl.skill_state if t > t_cancel and m.owner == 'locomotion')
    assert back - t_cancel < 3.0


def test_timeout(cl):
    cl.idle()
    gh, fb, fut = cl.send('crouch_and_rise', timeout=1.0)
    status, r = cl.result(fut)
    assert status == GoalStatus.STATUS_ABORTED and r.status == 'timeout' and not r.success, r.status
    assert 1.0 <= r.stop_time + r.run_time <= 1.0 + 1.0 + 0.1    # goal timeout, then motionlab's 1 s abort hold
    cl.idle()


def test_safe_stop_on_handover(cl):
    """Walking at 0.5 m/s when the goal arrives: locomotion ramps to zero, stands, and the skill starts only once the
    precondition (standing still) holds. stop_time >= 0.5 s (ramp at 1 m/s^2)."""
    cl.idle()
    cl.walk(0.5, 2.5)
    v = cl.odom[-1].twist.twist.linear.x
    assert v > 0.3, v
    gh, fb, fut = cl.send('crouch_and_rise')
    assert gh is not None
    status, r = cl.result(fut)
    assert r.success, r.reason
    assert r.stop_time >= 0.5, r.stop_time
    cl.idle()


def test_safe_stop_on_fault(cl):
    """A skill whose safety envelope is violated (min base height above the crouch depth): aborted, held, then recovery
    runs return_to_stand and gives the robot back to locomotion; /safety_state reports the fault meanwhile."""
    cl.idle()
    t0 = time.monotonic()
    gh, fb, fut = cl.send('crouch_and_rise', {'safety': {'min_base_height': 0.29}})
    status, r = cl.result(fut)
    assert status == GoalStatus.STATUS_ABORTED and r.status == 'aborted' and 'height' in r.reason, r.reason
    cl.wait(lambda: any(m.owner == 'recovery' for t, m in cl.skill_state if t > t0), 3.0, 'recovery owner')
    cl.idle(10)
    assert cl.safety[-1].ok


def test_manual_owner(cl):
    """manual: /joint_commands (what the ros2_control hardware interface publishes) are applied only while manual owns
    the actuators: the same command is refused before the goal and applied at about 250 Hz during it."""
    cl.idle()
    names = list(cl.joints.name)
    q = list(cl.joints.position)

    def send(qq):
        m = JointState(name=names, position=qq)
        m.header.stamp = cl.node.get_clock().now().to_msg()          # wall time: the bridge measures transport latency
        cl.jcmd.publish(m)
    n0 = cl.safety[-1].joint_commands_rejected
    send(q)
    time.sleep(0.2)
    assert cl.safety[-1].joint_commands_rejected > n0             # locomotion owns: refused
    gh, fb, fut = cl.send('manual', {'duration': 2.0})
    assert gh is not None
    cl.wait(lambda: fb and fb[-1].phase == 'running', 5.0, 'manual running')
    while not fut.done():
        send(q)
        time.sleep(0.004)
    status, r = cl.result(fut)
    assert r.success, r.reason
    m = json.loads(r.metrics)
    assert m['joint_commands'] > 100 and m['latency_ms_median'] < 5, m
    cl.idle()


def test_ros2_control_manual(cl):
    """The C++ hardware interface end to end: controller_manager + Go2BridgeSystem + joint_trajectory_controller. The
    controller is activated only after the manual goal owns the actuators; a 1.5 s trajectory bends thighs and calves and
    the base must go down by more than 3 cm and come back within 4 cm (ground truth, for the test only; kp 60 without gravity
    compensation sags)."""
    from control_msgs.action import FollowJointTrajectory
    from controller_manager_msgs.srv import ListControllers, SwitchController
    from trajectory_msgs.msg import JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    cl.idle()
    p = subprocess.Popen(['ros2', 'launch', 'go2_mujoco_bridge', 'ros2_control.launch.py'], stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL, start_new_session=True)
    n = cl.node
    try:
        lc = n.create_client(ListControllers, '/controller_manager/list_controllers')
        sw = n.create_client(SwitchController, '/controller_manager/switch_controller')
        jt = ActionClient(n, FollowJointTrajectory, '/leg_controller/follow_joint_trajectory')

        def call(cli, req):
            assert cli.wait_for_service(timeout_sec=20)
            f = cli.call_async(req)
            cl.wait(f.done, 10.0, 'service')
            return f.result()
        cl.wait(lambda: any(c.name == 'leg_controller' and c.state == 'inactive'
                            for c in call(lc, ListControllers.Request()).controller), 20.0, 'leg_controller inactive')
        gh, fb, fut = cl.send('manual', {'duration': 6.0})
        assert gh is not None
        cl.wait(lambda: fb and fb[-1].phase == 'running', 5.0, 'manual running')
        assert call(sw, SwitchController.Request(activate_controllers=['leg_controller'], strictness=2)).ok
        names, q0 = list(cl.joints.name), list(cl.joints.position)
        q1 = [q + (0.2 if 'thigh' in nm else -0.4 if 'calf' in nm else 0.0) for nm, q in zip(names, q0)]
        z0 = cl.odom[-1].pose.pose.position.z
        assert jt.wait_for_server(timeout_sec=10)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        goal.trajectory.points = [JointTrajectoryPoint(positions=q1, time_from_start=Duration(sec=1, nanosec=500000000)),
                                  JointTrajectoryPoint(positions=q0, time_from_start=Duration(sec=3))]
        t0 = time.monotonic()
        f = jt.send_goal_async(goal)
        cl.wait(f.done, 5.0, 'trajectory accepted')
        rf = f.result().get_result_async()
        cl.wait(rf.done, 10.0, 'trajectory result')
        zs = [o.pose.pose.position.z for o in cl.odom[-int((time.monotonic() - t0) * 125):]]
        assert z0 - min(zs) > 0.03 and abs(zs[-1] - z0) < 0.04, (z0, min(zs), zs[-1])
        status, r = cl.result(fut)
        assert r.success, r.reason
        m = json.loads(r.metrics)
        assert m['rate_hz'] > 100 and m['latency_ms_median'] < 5, m
        print('ros2_control manual metrics', m)
        cl.idle()
    finally:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
