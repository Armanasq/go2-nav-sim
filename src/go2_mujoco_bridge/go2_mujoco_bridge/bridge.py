"""MuJoCo-to-ROS 2 bridge for the Go2: publishes /clock, /joint_states, /imu/data, /odom_gt, /tf and /tf_static, subscribes to
/cmd_vel and runs module 09's controller on it. Two front ends share the `Bridge` class below:

  ros2 run go2_mujoco_bridge bridge             plain node, starts simulating at once
  ros2 run go2_mujoco_bridge bridge_lifecycle   managed node: configure loads the model, activate starts the clock,
                                                deactivate freezes it, cleanup releases everything

Threads: the physics runs in its own thread paced against CLOCK_MONOTONIC (pacing:=thread, default), or from an rclpy wall
timer on the executor (pacing:=timer, kept for the comparison in modules/m18_ros2). The executor thread only handles /cmd_vel
and, for the lifecycle node, the state-change services. The node's own clock is never used for stamps: every stamp is the
simulation time d.time, so the bridge behaves the same whatever use_sim_time says.

Concurrency (modules/m18_ros2 README, Theory 6 and 8): the sim thread and the executor thread share one Python interpreter, so
a /cmd_vel callback that becomes ready while the controller runs waits for the GIL. gil_switch_us sets
sys.setswitchinterval (0 keeps Python's 5 ms). executor:=multi uses a two-thread MultiThreadedExecutor; the
~/drive_on_heading action (nav2_msgs/DriveOnHeading) is in a reentrant callback group and its execute callback blocks
while the robot walks, so with executor:=single nothing else on the executor (cancel requests, /cmd_vel) runs meanwhile.

QoS: sensor data (best effort, keep last 5, volatile) for the IMU, joint states and ground-truth odometry; /tf reliable depth
100 and /tf_static reliable + transient local depth 1, the profiles tf2_ros uses; /clock reliable depth 1, which both
reliable and best-effort clock subscribers accept; /cmd_vel subscribed best effort depth 1, which accepts any publisher."""
import math
import sys
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from builtin_interfaces.msg import Duration
from nav2_msgs.action import DriveOnHeading
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from tf2_msgs.msg import TFMessage

from go2_mujoco_bridge.core import CTRL_DT, CmdFilter, Pacer, SimCore, quat_ros, stamp

QOS_TF = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
QOS_TF_STATIC = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           history=HistoryPolicy.KEEP_LAST)
QOS_CLOCK = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
QOS_CMD = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

PARAMS = dict(gait='trot', rtf=1.0, pacing='thread', rate_clock=250.0, rate_imu=250.0, rate_joint=125.0, rate_odom=125.0,
              cmd_timeout=0.5, accel_limit=[1.0, 1.0, 2.0], odom_frame='odom', base_frame='base_link', imu_frame='imu_link',
              publish_tf=True, log_path='', gil_switch_us=0.0, executor='single')


def tmsg(t):
    s, ns = stamp(t)
    return Time(sec=s, nanosec=ns)


class Bridge:
    """Everything except the node type. make_pub is node.create_publisher or node.create_lifecycle_publisher."""

    def __init__(self, node, make_pub):
        self.node, self.make_pub = node, make_pub
        for k, v in PARAMS.items():
            node.declare_parameter(k, v)
        self.p = {k: node.get_parameter(k).value for k in PARAMS}
        self.core = None
        self.lock = threading.Lock()
        self.thread, self.timer, self.running = None, None, False
        self.log = dict(tick=[], rx=[], odom_pub=[], action=[])   # filled only when log_path is set
        self.pubs, self.sub, self.action = {}, None, None
        self.pose = None                                    # (sim t, x, y, yaw) after the last tick, swapped whole
        if self.p['gil_switch_us'] > 0:
            sys.setswitchinterval(self.p['gil_switch_us'] * 1e-6)

    # ---- lifecycle-shaped steps (the plain node calls configure() and activate() at start) -------------------------------
    def configure(self):
        p, n = self.p, self.node
        t = time.monotonic()
        self.core = SimCore(gait=p['gait'])
        acc = np.array(p['accel_limit'], float)
        self.filter = CmdFilter(accel=np.where(acc > 0, acc, np.inf), timeout=p['cmd_timeout'])
        self.pacer = Pacer(CTRL_DT, p['rtf'])
        rate = 1.0 / self.core.ctrl_dt
        self.div = {k: max(1, int(round(rate / p['rate_' + k]))) for k in ('clock', 'imu', 'joint', 'odom')}
        mp = self.make_pub
        self.pubs = dict(clock=mp(Clock, '/clock', QOS_CLOCK),
                         imu=mp(Imu, '/imu/data', qos_profile_sensor_data),
                         joint=mp(JointState, '/joint_states', qos_profile_sensor_data),
                         odom=mp(Odometry, '/odom_gt', qos_profile_sensor_data))
        if p['publish_tf']:
            self.pubs['tf'] = mp(TFMessage, '/tf', QOS_TF)
            self.pubs['tf_static'] = mp(TFMessage, '/tf_static', QOS_TF_STATIC)
        self.sub = n.create_subscription(Twist, '/cmd_vel', self.on_cmd, QOS_CMD)
        self.action = ActionServer(n, DriveOnHeading, '~/drive_on_heading', self.on_drive,
                                   goal_callback=lambda _: GoalResponse.ACCEPT,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=ReentrantCallbackGroup())
        self._prealloc()
        self.t_configure = time.monotonic() - t
        n.get_logger().info(f'configured in {self.t_configure * 1e3:.0f} ms: gait {p["gait"]}, rtf {p["rtf"]}, '
                            f'pacing {p["pacing"]}, decimation {self.div}')

    def activate(self):
        with self.lock:
            self.filter.reset()                  # a command stored before a pause is stale even if sim time stood still
        self.pacer.restart()                     # re-anchor: no catch-up burst for the wall time spent inactive
        self.publish_static()
        self.running = True
        if self.p['pacing'] == 'timer':
            self.timer = self.node.create_timer(CTRL_DT / self.p['rtf'], self._timer_tick)
        else:
            self.thread = threading.Thread(target=self._loop, daemon=True)
            self.thread.start()

    def deactivate(self):
        self.running = False
        if self.thread is not None:
            self.thread.join()
            self.thread = None
        if self.timer is not None:
            self.node.destroy_timer(self.timer)
            self.timer = None

    def cleanup(self):
        self.deactivate()
        for pub in self.pubs.values():
            (self.node.destroy_lifecycle_publisher if hasattr(pub, 'is_activated') else self.node.destroy_publisher)(pub)
        if self.sub is not None:
            self.node.destroy_subscription(self.sub)
        if self.action is not None:
            self.action.destroy()
        self.pubs, self.sub, self.core, self.action = {}, None, None, None

    # ---- input ----------------------------------------------------------------------------------------------------------
    def on_cmd(self, msg):
        raw = (msg.linear.x, msg.linear.y, msg.angular.z)
        with self.lock:
            t_sim = self.core.t if self.core is not None else float('nan')
            ok = self.filter.set(raw, t_sim) if self.core is not None else False
        if self.p['log_path']:
            self.log['rx'].append((time.monotonic(), t_sim, *raw, ok))

    def on_drive(self, gh):
        """DriveOnHeading: walk target.x metres along the heading at goal start at `speed` m/s. Blocks this executor thread
        until done (polls every 20 ms wall, re-sending the target to the command filter like a 50 Hz publisher), publishes
        the distance as feedback, and stops when the goal is cancelled. Distance is ground truth (MuJoCo base position)."""
        g, fb = gh.request, DriveOnHeading.Feedback()
        while self.pose is None:
            time.sleep(0.004)
        t0, x0, y0, yaw0 = self.pose
        dist_goal, v = abs(g.target.x), math.copysign(min(abs(g.speed), 0.8), g.target.x)
        log = self.log['action'] if self.p['log_path'] else []
        while True:
            t, x, y, _ = self.pose
            dist = (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0)
            cancel = gh.is_cancel_requested
            done = cancel or abs(dist) >= dist_goal or not self.running
            with self.lock:
                self.filter.set((0.0, 0.0, 0.0) if done else (v, 0.0, 0.0), t)
            log.append((time.monotonic(), t, dist, float(cancel), float(done)))
            if done:
                break
            fb.distance_traveled = float(dist)
            gh.publish_feedback(fb)
            time.sleep(0.02)
        res = DriveOnHeading.Result()
        s, ns = stamp(t - t0)
        res.total_elapsed_time = Duration(sec=s, nanosec=ns)
        gh.canceled() if cancel else gh.succeed()
        return res

    # ---- the loop -------------------------------------------------------------------------------------------------------
    def _loop(self):
        while self.running and rclpy.ok():
            lag = self.pacer.wait()
            try:
                self.step(lag)
            except Exception:
                if rclpy.ok():                      # a publish after Ctrl-C fails on the shut-down context: not an error
                    raise
                return

    def _timer_tick(self):
        now = time.monotonic()
        pc = self.pacer
        if pc.t0 is None:
            pc.t0 = now
        lag = now - (pc.t0 + pc.k * pc.period / pc.rtf)
        pc.overruns += lag > pc.period / pc.rtf
        pc.k += 1
        self.step(lag)

    def step(self, lag):
        c = self.core
        ta = time.monotonic()
        with self.lock:
            u = self.filter(c.t, c.ctrl_dt)
        c.tick(u)
        tb = time.monotonic()
        k = c.ticks
        if k % self.div['clock'] == 0:
            self.clock_msg.clock = tmsg(c.t)
            self.pubs['clock'].publish(self.clock_msg)
        if k % self.div['imu'] == 0:
            self.publish_imu()
        if k % self.div['joint'] == 0:
            self.publish_joints()
        if k % self.div['odom'] == 0:
            self.publish_odom()
        q = c.d.qpos
        self.pose = (c.t, float(q[0]), float(q[1]),
                     math.atan2(2 * (q[3] * q[6] + q[4] * q[5]), 1 - 2 * (q[5] ** 2 + q[6] ** 2)))
        if self.p['log_path']:
            tc = time.monotonic()
            _, pb, qb, vb, wb = c.base()
            # columns: wall end, sim t, lag, tick s, publish s, u (3), v_body (3), w_body (3), qpos (19)
            self.log['tick'].append(np.r_[tc, c.t, lag, tb - ta, tc - tb, u, vb, wb, c.d.qpos])

    # ---- messages -------------------------------------------------------------------------------------------------------
    def _prealloc(self):
        p, c = self.p, self.core
        self.clock_msg = Clock()
        self.imu_msg = Imu()
        self.imu_msg.header.frame_id = p['imu_frame']
        self.imu_msg.orientation_covariance[0] = -1.0           # REP 145 / Imu.msg: no orientation estimate provided
        self.joint_msg = JointState(name=list(c.joint_names))
        self.odom_msg = Odometry()
        self.odom_msg.header.frame_id, self.odom_msg.child_frame_id = p['odom_frame'], p['base_frame']
        self.tf_msg = TFMessage(transforms=[TransformStamped()])
        self.tf_msg.transforms[0].header.frame_id = p['odom_frame']
        self.tf_msg.transforms[0].child_frame_id = p['base_frame']

    def publish_static(self):
        if 'tf_static' not in self.pubs:
            return
        c, p = self.core, self.p
        ts = TransformStamped()
        ts.header.stamp, ts.header.frame_id, ts.child_frame_id = tmsg(c.t), p['base_frame'], p['imu_frame']
        ts.transform.translation.x, ts.transform.translation.y, ts.transform.translation.z = map(float, c.imu_pos)
        r = ts.transform.rotation
        r.x, r.y, r.z, r.w = quat_ros(c.imu_quat)
        self.pubs['tf_static'].publish(TFMessage(transforms=[ts]))

    def publish_imu(self):
        t, gyro, acc = self.core.imu()
        m = self.imu_msg
        m.header.stamp = tmsg(t)
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, gyro)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, acc)
        self.pubs['imu'].publish(m)

    def publish_joints(self):
        t, q, dq, tau = self.core.joints()
        m = self.joint_msg
        m.header.stamp = tmsg(t)
        m.position, m.velocity, m.effort = q.tolist(), dq.tolist(), tau.tolist()
        self.pubs['joint'].publish(m)

    def publish_odom(self):
        t, pb, qb, vb, wb = self.core.base()
        st = tmsg(t)
        o = self.odom_msg
        o.header.stamp = st
        pp, qq = o.pose.pose.position, o.pose.pose.orientation
        pp.x, pp.y, pp.z = map(float, pb)
        qq.x, qq.y, qq.z, qq.w = quat_ros(qb)
        tl, ta = o.twist.twist.linear, o.twist.twist.angular
        tl.x, tl.y, tl.z = map(float, vb)
        ta.x, ta.y, ta.z = map(float, wb)
        if self.p['log_path']:
            self.log['odom_pub'].append((t, time.monotonic()))
        self.pubs['odom'].publish(o)
        if 'tf' in self.pubs:
            tr = self.tf_msg.transforms[0]
            tr.header.stamp = st
            tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = pp.x, pp.y, pp.z
            tr.transform.rotation = qq
            self.pubs['tf'].publish(self.tf_msg)

    def save(self):
        if not self.p['log_path']:
            return
        out = {k: np.array(v, float) for k, v in self.log.items()}
        if self.core is not None:
            out['overruns'] = np.array([self.pacer.overruns, self.pacer.reanchors, self.filter.rejected])
            out['t_configure'] = np.array([self.t_configure])
        np.savez(self.p['log_path'], **out)


# ---- the two front ends ----------------------------------------------------------------------------------------------------

class BridgeNode(Node):
    def __init__(self):
        super().__init__('mujoco_bridge')
        self.bridge = Bridge(self, self.create_publisher)
        self.bridge.configure()
        self.bridge.activate()


class BridgeLifecycleNode(LifecycleNode):
    def __init__(self):
        super().__init__('mujoco_bridge')
        self.bridge = Bridge(self, self.create_lifecycle_publisher)
        self.transitions = []                                # (name, wall duration s), saved with the log

    def _timed(self, name, fn, state, parent):
        t = time.monotonic()
        fn()
        ret = parent(state)                                  # enables / disables the lifecycle publishers
        self.transitions.append((name, time.monotonic() - t))
        self.get_logger().info(f'{name} took {self.transitions[-1][1] * 1e3:.1f} ms')
        return ret

    def on_configure(self, state):
        return self._timed('configure', self.bridge.configure, state, super().on_configure)

    def on_activate(self, state):
        # publishers must be enabled before activate() publishes /tf_static, so enable first, then start
        ret = super().on_activate(state)
        t = time.monotonic()
        self.bridge.activate()
        self.transitions.append(('activate', time.monotonic() - t))
        return ret

    def on_deactivate(self, state):
        return self._timed('deactivate', self.bridge.deactivate, state, super().on_deactivate)

    def on_cleanup(self, state):
        return self._timed('cleanup', self.bridge.cleanup, state, super().on_cleanup)

    def on_shutdown(self, state):
        self.bridge.deactivate()
        return TransitionCallbackReturn.SUCCESS


def _spin(node):
    ex = MultiThreadedExecutor(num_threads=2) if node.bridge.p['executor'] == 'multi' else SingleThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.bridge.deactivate()
        node.bridge.save()
        if getattr(node, 'transitions', None) and node.bridge.p['log_path']:
            np.savez(node.bridge.p['log_path'].replace('.npz', '') + '_transitions.npz',
                     names=np.array([n for n, _ in node.transitions]), dt=np.array([d for _, d in node.transitions]))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    _spin(BridgeNode())


def main_lifecycle(args=None):
    rclpy.init(args=args)
    _spin(BridgeLifecycleNode())
