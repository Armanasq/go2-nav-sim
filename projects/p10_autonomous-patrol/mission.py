#!/usr/bin/env python3
"""Capstone patrol. Localise on the map that Nav2 has loaded, patrol project 8's four waypoints while a box that is not on the
map is dropped on the plan, with every Nav2 command going through project 2's safety node.
usage: python3 projects/p10_autonomous-patrol/mission.py NAME [--no-box] [--freeze S] [--direct] [--limit 400]
Needs scripts/up.sh, scripts/stop.sh nav and capstone.launch.py (run_patrol.sh does all three), the robot standing on marker A.
--freeze S: S simulated seconds into the patrol, pause velocity_smoother (SIGSTOP) for FREEZE_S, as if it had hung, to see the
safety node's dead-man stop the robot. Writes results/NAME.json and results/NAME.npz (world frame)."""
import argparse, json, math, os, pathlib, signal, sys, threading, time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from gazebo_msgs.srv import SpawnEntity
from rcl_interfaces.srv import GetParameters
from nav2_simple_commander.robot_navigator import BasicNavigator

HERE = pathlib.Path(__file__).resolve().parent
for p in (HERE, HERE.parent / 'p08_navigate-with-nav2', HERE.parent / 'p02_teleop-and-safety'):
    sys.path.insert(0, str(p))
import mission_logic as ml  # noqa: E402
import patrol_logic as pl  # noqa: E402   project 8: waypoints, box placement and scoring
from patrol import call, pose, yaw_tolerance  # noqa: E402   project 8: service call, goal pose, goal-checker yaw tolerance
from measure_stop import stop_time  # noqa: E402   project 2: time to standstill from the true track

A = (-4.5, -3.5)                       # /odom_gt starts at zero on marker A; add A to get world coordinates
LATCHED = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
FREEZE_S, FREEZE_WALL_MAX = 2.5, 3.5   # pause length in simulated s; never longer than 3.5 wall s (lifecycle bond timeout is 4 s)


def twist_row(t, m):
    return (t, m.linear.x, m.linear.y, m.angular.z)


class Log(Node):
    """Records truth, estimates, plans and both ends of the safety node, on the simulated clock. Spun in its own thread.
    It publishes only /initialpose: nothing in this script may drive the robot except through the chain."""
    def __init__(self, nav_topic='/nav/cmd_vel'):
        super().__init__('p10_log', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.gt, self.amcl, self.odom, self.plans, self.nav_cmd, self.cmd = [], [], [], [], [], []
        sub = self.create_subscription
        sub(Odometry, '/odom_gt', lambda m: self.gt.append((self.now(), m.pose.pose.position.x + A[0], m.pose.pose.position.y + A[1],  # type: ignore[reportAttributeAccessIssue]
                                                             2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w))), 50)  # type: ignore[reportAttributeAccessIssue]
        sub(PoseWithCovarianceStamped, '/amcl_pose', lambda m: self.amcl.append(                               # map frame, scan stamp
            (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y)), LATCHED)  # type: ignore[reportAttributeAccessIssue]
        sub(Odometry, '/odom', lambda m: self.odom.append((self.now(), m.pose.pose.position.x + A[0], m.pose.pose.position.y + A[1])), 20)  # type: ignore[reportAttributeAccessIssue]
        sub(Path, '/plan', lambda m: self.plans.append(
            (self.now(), np.array([[p.pose.position.x, p.pose.position.y] for p in m.poses]).reshape(-1, 2))), 10)  # type: ignore[reportAttributeAccessIssue]
        sub(Twist, nav_topic, lambda m: self.nav_cmd.append(twist_row(self.now(), m)), 50)   # into the safety node
        sub(Twist, '/cmd_vel', lambda m: self.cmd.append(twist_row(self.now(), m)), 50)           # out of it, to CHAMP
        self.init = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9


def localise(log, T):
    """Set AMCL to the true pose, expressed in the map's frame, and wait until /amcl_pose agrees (the course's simulation
    shortcut). A zero stamp makes AMCL use the latest transform; one message can be lost to a TF race, so repeat."""
    for _ in range(40):
        t, *p = log.gt[-1]
        x, y, yaw = ml.to_map(T, *p)
        m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.05; m.pose.covariance[35] = 0.03
        log.init.publish(m); time.sleep(0.75)
        if log.amcl and log.amcl[-1][0] >= t - 0.5 and math.hypot(log.amcl[-1][1] - x, log.amcl[-1][2] - y) < 0.15:
            return True
    return False


def publishers(log, topic):
    """Node name of every publisher on topic; a list, not a set, so two nodes with the same name both show."""
    return sorted(i.node_name for i in log.get_publishers_info_by_topic(topic))


def pid_of(pattern):
    """PID of the process of this ROS domain whose command line contains pattern (never a process of another stack)."""
    dom = f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}"
    for d in pathlib.Path('/proc').glob('[0-9]*'):
        try:
            if pattern in (d / 'cmdline').read_bytes().replace(b'\0', b' ').decode() and dom in (d / 'environ').read_bytes().decode(errors='ignore').split('\0'):
                return int(d.name)
        except OSError:
            continue
    return None


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('name'); ap.add_argument('--no-box', action='store_true')
    ap.add_argument('--freeze', type=float, help='pause velocity_smoother this many simulated seconds into the patrol')
    ap.add_argument('--direct', action='store_true', help='experiment only: allow Nav2 to drive /cmd_vel with no safety node')
    ap.add_argument('--limit', type=float, default=400.0, help='cancel the patrol after this many simulated seconds')
    a = ap.parse_args()
    res_dir = HERE / 'results'
    if (res_dir / f'{a.name}.json').exists():
        sys.exit(f'results/{a.name}.json exists; choose another NAME')
    rclpy.init()
    log = Log('/cmd_vel' if a.direct else '/nav/cmd_vel'); ex = SingleThreadedExecutor(); ex.add_node(log)
    threading.Thread(target=ex.spin, daemon=True).start()
    nav = BasicNavigator()                             # spins itself inside isTaskComplete(); keep it off the executor
    nav.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    nav._waitForNodeToActivate('amcl')
    map_file = call(log, GetParameters, '/map_server/get_parameters', GetParameters.Request(names=['yaml_filename'])).values[0].string_value
    try:
        T = ml.map_pose(map_file)
    except KeyError:
        sys.exit(f'{map_file}: unknown map frame; add its pose in the world to MAP_POSES in mission_logic.py')
    time.sleep(2.0)                                    # let discovery see every publisher before the chain check
    chain = {'/cmd_vel': publishers(log, '/cmd_vel'), '/nav/cmd_vel': publishers(log, '/nav/cmd_vel')}
    if chain['/cmd_vel'] != ['cmd_safety'] and not a.direct:
        sys.exit(f"/cmd_vel publishers {chain['/cmd_vel']}: exactly one cmd_safety may drive the robot. "
                 "Two: an old safety node is still running (stop_capstone.sh). Other names: start capstone.launch.py")
    while not log.gt:
        time.sleep(0.1)
    out = dict(name=a.name, map=pathlib.Path(map_file).name, map_pose=T, box=not a.no_box, chain=chain, localised=localise(log, T))
    nav._waitForNodeToActivate('bt_navigator')
    yaw_tol_before = yaw_tolerance(log)
    yaw_tolerance(log, math.pi)                        # project 8: a patrol does not care about the heading at a waypoint
    nav.info(f"map {out['map']} at {T[0]:.3f}, {T[1]:.3f}, {math.degrees(T[2]):.2f} deg; chain {chain}; localised {out['localised']}")

    goals = [pose(nav, *ml.to_map(T, *w)) for w in pl.WAYPOINTS]
    t0 = log.now(); arrivals, box, leg_start, freeze = [], {}, None, {}
    smoother = pid_of('nav2_velocity_smoother/velocity_smoother') if a.freeze else None
    nav.followWaypoints(goals)
    nav.info(f'patrol started, {len(goals)} waypoints, box={not a.no_box}, freeze={a.freeze}')
    try:
        while not nav.isTaskComplete():
            fb, (t, *g) = nav.getFeedback(), log.gt[-1]
            x, y, _ = ml.to_map(T, *g)                                          # robot in the map frame, like the plans
            if fb is not None and fb.current_waypoint > len(arrivals):
                arrivals.append(t); nav.info(f'waypoint {len(arrivals) - 1} done at {t - t0:.1f} s')
            if len(arrivals) == pl.SPAWN_LEG and leg_start is None:
                leg_start = (x, y)
            if not a.no_box and not box and leg_start and math.hypot(x - leg_start[0], y - leg_start[1]) > pl.SPAWN_AFTER and log.plans:
                bx, by, _ = ml.to_world(T, *pl.point_ahead(log.plans[-1][1], (x, y), pl.SPAWN_AHEAD))
                req = SpawnEntity.Request(name='surprise_box', xml=pl.box_sdf('surprise_box'))
                req.initial_pose.position.x, req.initial_pose.position.y, req.initial_pose.position.z = bx, by, pl.BOX / 2
                r = call(log, SpawnEntity, '/spawn_entity', req)
                box = dict(x=round(bx, 2), y=round(by, 2), t=log.now(), ok=r.success, robot=[round(g[0], 2), round(g[1], 2)])
                nav.info(f'box spawned at world ({bx:.2f}, {by:.2f}): {r.status_message}')
            if smoother and not freeze and t - t0 > a.freeze:
                os.kill(smoother, signal.SIGSTOP); w0 = time.time(); freeze = dict(t=log.now(), pid=smoother)
                nav.warn(f'velocity_smoother (pid {smoother}) paused at {freeze["t"] - t0:.1f} s')
                while log.now() - freeze['t'] < FREEZE_S and time.time() - w0 < FREEZE_WALL_MAX:
                    time.sleep(0.02)
                os.kill(smoother, signal.SIGCONT); freeze.update(t_resume=log.now(), wall_s=round(time.time() - w0, 2))
                nav.warn(f"velocity_smoother resumed after {freeze['t_resume'] - freeze['t']:.2f} s ({freeze['wall_s']} s wall)")
            if log.now() - t0 > a.limit:
                nav.cancelTask(); nav.warn('time limit, patrol cancelled')
    except KeyboardInterrupt:                          # Ctrl-C: a goal left active keeps Nav2 driving after this script exits
        nav.cancelTask(); nav.warn('interrupted, patrol cancelled')
    finally:
        if freeze and 't_resume' not in freeze:
            os.kill(freeze['pid'], signal.SIGCONT)
    t_end = log.now()
    time.sleep(1.5)                                    # the dead-man's zeros and the last /cmd_vel messages arrive
    yaw_tolerance(log, yaw_tol_before)
    res = nav.result_future.result().result if nav.result_future else None

    gt = np.array(log.gt); odom = np.array(log.odom)
    am = np.array(log.amcl); am = am[am[:, 0] >= t0]
    amw = np.c_[am[:, 0], np.stack(ml.to_world(T, am[:, 1], am[:, 2])[:2], 1)]     # AMCL in the world frame
    walk = gt[(gt[:, 0] >= t0) & (gt[:, 0] <= t_end)]
    i = np.searchsorted(gt[:, 0], am[:, 0]).clip(0, len(gt) - 1)                  # nearest later true sample to each AMCL pose
    err = np.hypot(*(amw[:, 1:3] - gt[i, 1:3]).T); err_raw = np.hypot(*(am[:, 1:3] - gt[i, 1:3]).T)
    plans = [(t, np.stack(ml.to_world(T, xy[:, 0], xy[:, 1])[:2], 1)) for t, xy in log.plans if len(xy)]
    nin, nout = np.array(log.nav_cmd).reshape(-1, 4), np.array(log.cmd).reshape(-1, 4)
    moving = nout[(nout[:, 0] >= t0) & (nout[:, 0] <= t_end) & (np.abs(nout[:, 1:]).max(1) > 0)]
    age = ml.hold_age(nin[:, 0], moving[:, 0]); age = age[~np.isnan(age)]
    out.update(result=nav.getResult().name, missed_waypoints=list(res.missed_waypoints) if res else None,
               time_s=round(t_end - t0, 1), leg_times_s=pl.leg_times(t0, arrivals, t_end), path_m=round(pl.path_length(walk[:, 1:3]), 2),
               final_error_m=round(math.hypot(walk[-1, 1] - A[0], walk[-1, 2] - A[1]), 2),
               amcl_rmse_m=round(float(np.sqrt(np.mean(err ** 2))), 3), amcl_max_m=round(float(err.max()), 3),
               amcl_rmse_no_frame_fix_m=round(float(np.sqrt(np.mean(err_raw ** 2))), 3), plans=len(plans),
               cmd=dict(n_in=len(nin), n_out=len(nout), vx_max_in=round(float(np.abs(nin[:, 1]).max()), 3) if len(nin) else None,
                        vx_max_out=round(float(np.abs(nout[:, 1]).max()), 3) if len(nout) else None,
                        wz_max_in=round(float(np.abs(nin[:, 3]).max()), 3) if len(nin) else None,
                        wz_max_out=round(float(np.abs(nout[:, 3]).max()), 3) if len(nout) else None,
                        age_ms_median=round(1000 * float(np.median(age)), 1) if len(age) else None,
                        age_ms_p95=round(1000 * float(np.percentile(age, 95)), 1) if len(age) else None,
                        age_ms_max=round(1000 * float(age.max()), 1) if len(age) else None),
               t_start=t0, arrivals=arrivals, t_end=t_end)
    if box:
        c = (box['x'], box['y'])
        before = [p for p in plans if p[0] <= box['t']][-1]
        k = pl.first_clear_plan(plans, box['t'], c)
        box.update(plan_before_clear_m=round(pl.box_clearance(before[1], c), 2), plan_before_len_m=round(pl.path_length(before[1]), 2))
        if k is not None:
            box.update(replan_after_s=round(plans[k][0] - box['t'], 1), plan_after_clear_m=round(pl.box_clearance(plans[k][1], c), 2),
                       plan_after_len_m=round(pl.path_length(plans[k][1]), 2), t_replan=plans[k][0])
        box['robot_clear_m'] = round(pl.box_clearance(gt[gt[:, 0] >= box['t'], 1:3], c), 2)    # true body centre vs box faces
        out['box_run'] = box
    if freeze:
        tf = freeze['t']; last_in = nin[nin[:, 0] <= tf]
        t_last = float(last_in[-1, 0]); v_last = float(nout[nout[:, 0] <= tf][-1, 1])
        # only zeros sent during the pause: after it, Nav2's own stop at the next waypoint would be found instead
        zero = nout[(nout[:, 0] > t_last) & (nout[:, 0] <= freeze['t_resume']) & (np.abs(nout[:, 1:]).max(1) == 0)]
        rows = [tuple(r[:3]) for r in gt if t_last - 1.0 <= r[0] <= freeze['t_resume']]
        t_stop, _ = stop_time(rows, t_last)
        seg = gt[(gt[:, 0] >= t_last) & (gt[:, 0] <= (t_stop or freeze['t_resume']))]
        freeze.update(t_last_in=t_last, v_out_at_freeze=round(v_last, 3),
                      zero_out_after_s=round(float(zero[0, 0]) - t_last, 2) if len(zero) else None,
                      standstill_after_s=round(t_stop - t_last, 2) if t_stop else None,
                      walked_m=round(pl.path_length(seg[:, 1:3]), 3), predicted=[round(v, 3) for v in ml.ramp_stop(v_last, 0.6, 0.5)])
        out['freeze'] = freeze
    res_dir.mkdir(exist_ok=True)
    (res_dir / f'{a.name}.json').write_text(json.dumps(out, indent=1))
    pl_arr = np.vstack([np.c_[np.full(len(p), t), p] for t, p in plans]) if plans else np.zeros((0, 3))
    np.savez_compressed(res_dir / f'{a.name}.npz', gt=gt, amcl=amw, odom=odom, plans=pl_arr, nav_cmd=nin, cmd=nout)
    print(json.dumps({k: v for k, v in out.items() if k not in ('arrivals', 't_start', 't_end')}))
    ex.shutdown(); nav.destroy_node(); log.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
