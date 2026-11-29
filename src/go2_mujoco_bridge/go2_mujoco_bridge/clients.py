"""Two small client nodes for the experiments of modules/m18_ros2 (README, Theory 8 and 9). Each writes one .npz and exits.

  ros2 run go2_mujoco_bridge tf_check --ros-args -p use_sim_time:=true -p out:=/tmp/tf.npz
      tf2 Buffer + TransformListener; every 50 ms (steady clock) five lookups: odom->base_link at Time() (latest), at now()
      with no timeout, at now() with a 0.1 s timeout, base_link->imu_link (static) at now(), odom->imu_link at now().
      Records which succeed and the exception text of those that fail. own_listener_node:=false shares the node between
      the listener and the blocking lookups (the pitfall of Theory 8).

  ros2 run go2_mujoco_bridge action_check --ros-args -p out:=/tmp/act.npz -p distance:=1.5 -p cancel_after:=1.0
      DriveOnHeading goal to /mujoco_bridge/drive_on_heading, cancel request `cancel_after` s after acceptance, records
      the wall time of acceptance, every feedback, the cancel response and the result with its status."""
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time

CASES = [('latest', 'odom', 'base_link', 'zero', 0.0), ('now', 'odom', 'base_link', 'now', 0.0),
         ('now_timeout', 'odom', 'base_link', 'now', 0.1), ('static_now', 'base_link', 'imu_link', 'now', 0.0),
         ('chain_now', 'odom', 'imu_link', 'now', 0.0)]


def tf_main(args=None):
    from tf2_ros import Buffer, TransformListener
    rclpy.init(args=args)
    n = rclpy.create_node('tf_check')
    for k, v in dict(out='/tmp/tf_check.npz', duration=4.0, warmup=1.0, own_listener_node=True).items():
        n.declare_parameter(k, v)
    P = {k: n.get_parameter(k).value for k in ('out', 'duration', 'warmup', 'own_listener_node')}
    buf = Buffer()
    # own_listener_node: the listener gets a node of its own, spun by its own thread, so /tf keeps arriving while the timer
    # callback below blocks in a lookup with a timeout. False: the listener shares node n, whose only executor is the one
    # blocked in that callback, so nothing new reaches the buffer during the wait (rclpy moves a node to the executor it was
    # added to last; TransformListener's spin thread then has no node to spin).
    ln = rclpy.create_node('tf_check_listener') if P['own_listener_node'] else n
    TransformListener(buf, ln, spin_thread=True)
    t0 = time.monotonic()
    rows, errs = [], {}
    steady = Clock(clock_type=ClockType.STEADY_TIME)

    def attempt():
        if time.monotonic() - t0 < P['warmup']:
            return
        now = n.get_clock().now()
        for i, (name, tgt, src, when, timeout) in enumerate(CASES):
            a = time.monotonic()
            try:
                tr = buf.lookup_transform(tgt, src, Time() if when == 'zero' else now, Duration(seconds=timeout))
                ok, stamp = 1.0, tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            except Exception as e:                        # LookupException, ExtrapolationException, ...
                ok, stamp = 0.0, np.nan
                errs.setdefault(name, f'{type(e).__name__}: {e}'[:400])
            rows.append((a, i, ok, now.nanoseconds * 1e-9, stamp, time.monotonic() - a))
    n.create_timer(0.05, attempt, clock=steady)
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    while rclpy.ok() and time.monotonic() - t0 < P['duration']:
        ex.spin_once(timeout_sec=0.05)
    np.savez(P['out'], rows=np.array(rows, float), cases=np.array([c[0] for c in CASES]),
             err_cases=np.array(list(errs)), err_text=np.array(list(errs.values())),
             use_sim_time=np.array(n.get_parameter('use_sim_time').value), own_listener_node=np.array(P['own_listener_node']))
    n.get_logger().info(f'wrote {P["out"]}: {len(rows)} lookups, errors {list(errs)}')
    n.destroy_node()
    rclpy.shutdown()


def action_main(args=None):
    from nav2_msgs.action import DriveOnHeading
    rclpy.init(args=args)
    n = rclpy.create_node('action_check')
    for k, v in dict(out='/tmp/action_check.npz', distance=1.5, speed=0.4, cancel_after=1.0, duration=12.0).items():
        n.declare_parameter(k, v)
    P = {k: n.get_parameter(k).value for k in ('out', 'distance', 'speed', 'cancel_after', 'duration')}
    cli = ActionClient(n, DriveOnHeading, '/mujoco_bridge/drive_on_heading')
    ev = []                                               # (wall, code, value): 0 sent, 1 accepted, 2 feedback, 3 cancel sent,
    st = dict(gh=None, res=None, cancel=None, status=-1)  # 4 cancel response (goals canceling), 5 result (status)
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    t0 = time.monotonic()
    if not cli.wait_for_server(timeout_sec=10.0):
        raise SystemExit('no action server')
    g = DriveOnHeading.Goal()
    g.target.x, g.speed = float(P['distance']), float(P['speed'])
    g.time_allowance.sec = 30
    ev.append((time.monotonic(), 0, 0.0))
    fut = cli.send_goal_async(g, feedback_callback=lambda f: ev.append((time.monotonic(), 2, f.feedback.distance_traveled)))
    while rclpy.ok() and time.monotonic() - t0 < P['duration']:
        ex.spin_once(timeout_sec=0.005)
        now = time.monotonic()
        if st['gh'] is None and fut.done():
            st['gh'] = fut.result()
            st['t_acc'] = now
            ev.append((now, 1, float(st['gh'].accepted)))
            st['res'] = st['gh'].get_result_async()
        if st['gh'] is not None and st['cancel'] is None and now - st['t_acc'] >= P['cancel_after']:
            st['cancel'] = st['gh'].cancel_goal_async()
            ev.append((now, 3, 0.0))
        if st['cancel'] is not None and st['cancel'].done() and not st.get('cancel_logged'):
            st['cancel_logged'] = True
            ev.append((now, 4, float(len(st['cancel'].result().goals_canceling))))
        if st['res'] is not None and st['res'].done():
            r = st['res'].result()
            st['status'] = r.status
            el = r.result.total_elapsed_time
            ev.append((now, 5, float(r.status)))
            ev.append((now, 6, el.sec + el.nanosec * 1e-9))
            break
    np.savez(P['out'], ev=np.array(ev, float), status=np.array(st['status']))
    n.get_logger().info(f'wrote {P["out"]}: status {st["status"]}, {len(ev)} events')
    n.destroy_node()
    rclpy.shutdown()
