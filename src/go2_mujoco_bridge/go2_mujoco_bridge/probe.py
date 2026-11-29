"""Measurement node for the bridge: logs the arrival time (CLOCK_MONOTONIC) and header stamp of every message on the bridge's
topics, optionally publishes a /cmd_vel schedule, and runs two QoS checks. Writes one .npz and exits after `duration` wall s.

  ros2 run go2_mujoco_bridge probe --ros-args -p use_sim_time:=true -p duration:=20.0 -p out:=/tmp/x.npz \
      -p schedule:="[0.0, 0.0, 0.0, 0.0, 5.0, 0.5, 0.0, 0.0]"      # from t = 0 s: zero; from t = 5 s: vx = 0.5 m/s

QoS checks: a second, RELIABLE subscription to /imu/data (the bridge offers BEST_EFFORT, so it must receive nothing and get
an incompatible-QoS event), and two /tf_static subscriptions created late (at `late_join` s), one VOLATILE and one
TRANSIENT_LOCAL: only the second receives the transform that was published before it existed.

Timers run on the steady clock on purpose: with use_sim_time a default timer would tick in simulation time.

`imu_depth` sets the history depth of the main /imu/data subscription (best effort, keep last; 5 as in
qos_profile_sensor_data). For every /imu/data message the probe also keeps the DDS source and receive timestamps from the
rmw message info (`imu_info`, ns, system clock): the source timestamp is when the publisher wrote the message, so a burst
at the publisher can be told apart from a subscriber that was slow to take its messages."""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.qos_event import SubscriptionEventCallbacks
from rosgraph_msgs.msg import Clock as ClockMsg
from sensor_msgs.msg import Imu, JointState
from tf2_msgs.msg import TFMessage

from go2_mujoco_bridge.bridge import QOS_TF


def secs(st):
    return st.sec + st.nanosec * 1e-9


class _InfoExecutor(SingleThreadedExecutor):
    """SingleThreadedExecutor that also records the message info of one subscription. rclpy's executor takes
    (msg, info) from the rmw layer and passes only msg to the callback; this keeps info['source_timestamp'] and
    info['received_timestamp'] in the order the callbacks run."""

    def __init__(self):
        super().__init__()
        self.info_sub, self.info = None, []

    def _take_subscription(self, sub):
        with sub.handle:
            r = sub.handle.take_message(sub.msg_type, sub.raw)
        if r is None:
            return None
        if sub is self.info_sub:
            self.info.append((r[1]['source_timestamp'], r[1]['received_timestamp']))
        return r[0]


def main(args=None):
    rclpy.init(args=args)
    n = rclpy.create_node('bridge_probe')
    for k, v in dict(duration=20.0, out='/tmp/probe.npz', schedule=[0.0], cmd_rate=20.0, late_join=5.0, imu_depth=5).items():
        n.declare_parameter(k, v)
    P = {k: n.get_parameter(k).value for k in ('duration', 'out', 'schedule', 'cmd_rate', 'late_join', 'imu_depth')}
    sched = np.array(P['schedule'], float)
    sched = sched.reshape(-1, 4) if sched.size >= 4 else np.zeros((0, 4))
    steady = Clock(clock_type=ClockType.STEADY_TIME)
    rec = {k: [] for k in ('clock', 'imu', 'joint', 'odom', 'tf', 'cmd_pub')}
    cnt = dict(imu_reliable=0, imu_incompatible=0, static_volatile=0, static_transient=0)

    def logger(key, get_stamp, extra=None):
        def cb(msg):
            row = [time.monotonic(), get_stamp(msg), n.get_clock().now().nanoseconds * 1e-9]
            if extra:
                row += extra(msg)
            rec[key].append(row)
        return cb

    sd = qos_profile_sensor_data
    n.create_subscription(ClockMsg, '/clock', logger('clock', lambda m: secs(m.clock)), QoSProfile(depth=10,
                          reliability=ReliabilityPolicy.BEST_EFFORT))
    imu_qos = QoSProfile(depth=int(P['imu_depth']), history=HistoryPolicy.KEEP_LAST, reliability=sd.reliability,
                         durability=sd.durability)
    imu_sub = n.create_subscription(Imu, '/imu/data', logger('imu', lambda m: secs(m.header.stamp)), imu_qos)
    n.create_subscription(JointState, '/joint_states', logger('joint', lambda m: secs(m.header.stamp)), sd)
    n.create_subscription(Odometry, '/odom_gt', logger('odom', lambda m: secs(m.header.stamp),
                                                       lambda m: [m.twist.twist.linear.x, m.twist.twist.linear.y,
                                                                  m.twist.twist.angular.z]), sd)
    n.create_subscription(TFMessage, '/tf', logger('tf', lambda m: secs(m.transforms[0].header.stamp)), QOS_TF)

    def inc(key):
        def cb(*_):
            cnt[key] += 1
        return cb
    n.create_subscription(Imu, '/imu/data', inc('imu_reliable'), QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
                          event_callbacks=SubscriptionEventCallbacks(incompatible_qos=inc('imu_incompatible')))

    pub = n.create_publisher(Twist, '/cmd_vel', 10)      # what `ros2 topic pub` offers: reliable, volatile, depth 10
    t0 = time.monotonic()
    state = dict(late=False)

    def tick():
        t = time.monotonic() - t0
        if sched.shape[0]:
            k = np.searchsorted(sched[:, 0], t, side='right') - 1
            if k >= 0:
                msg = Twist()
                msg.linear.x, msg.linear.y, msg.angular.z = map(float, sched[k, 1:])
                rec['cmd_pub'].append([time.monotonic(), *sched[k, 1:]])
                pub.publish(msg)
        if not state['late'] and t >= P['late_join']:
            state['late'] = True
            for key, dur in (('static_volatile', DurabilityPolicy.VOLATILE), ('static_transient', DurabilityPolicy.TRANSIENT_LOCAL)):
                n.create_subscription(TFMessage, '/tf_static', inc(key), QoSProfile(depth=1, durability=dur,
                                                                                    reliability=ReliabilityPolicy.RELIABLE))
    n.create_timer(1.0 / P['cmd_rate'], tick, clock=steady)
    ex = _InfoExecutor()                                # one executor for the whole run (rclpy.spin_once rebuilds one per call)
    ex.info_sub = imu_sub
    ex.add_node(n)
    try:
        while rclpy.ok() and time.monotonic() - t0 < P['duration']:
            ex.spin_once(timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    out = {k: np.array(v, float) for k, v in rec.items()}
    out.update({k: np.array(v) for k, v in cnt.items()})
    out['t0'] = np.array(t0)
    out['imu_info'] = np.array(ex.info, np.int64).reshape(-1, 2)
    np.savez(P['out'], **out)
    n.get_logger().info(f'wrote {P["out"]}: ' + ', '.join(f'{k} {len(v)}' for k, v in rec.items()) + f', {cnt}')
    n.destroy_node()
    rclpy.shutdown()
