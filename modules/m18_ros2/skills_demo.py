"""Module 18, Skills over ROS 2: the measured run behind the README section and its video.

  /usr/bin/python3 skills_demo.py run OUT_DIR      (ROS environment sourced, package built, domain 61)
  .venv-modules/bin/python skills_demo.py render OUT_DIR    (MUJOCO_GL=glfw, a display)

run starts the bridge (pinned to the P-cores, tick log on), then: walk at 0.4 m/s and send crouch_and_rise while walking
(safe stop on handover, /cmd_vel refused meanwhile), a cancelled goal, a timed-out goal, DriveOnHeading 1 m measured with
module 11's odometry (compared with ground truth afterwards). It writes OUT_DIR/skills_demo.json (wall-clock latencies,
results, /skill_state transitions) and OUT_DIR/bridge.npz (the bridge's per-tick log). render replays the logged qpos of
the first goal into media/skill_action.mp4 with the owner and phase written on each frame."""
import json
import os
import pathlib
import signal
import subprocess
import sys
import threading
import time

HERE = pathlib.Path(__file__).resolve().parent


def run(out):
    import rclpy
    from geometry_msgs.msg import Point, Twist, Vector3
    from nav2_msgs.action import DriveOnHeading
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from go2_mujoco_bridge.action import ExecuteSkill
    from go2_mujoco_bridge.msg import SafetyState, SkillState

    bridge = subprocess.Popen(['taskset', '-c', '0-15', 'ros2', 'run', 'go2_mujoco_bridge', 'bridge', '--ros-args', '-p',
                               f'log_path:={out / "bridge.npz"}'], start_new_session=True,
                              stdout=open(out / 'bridge.log', 'w'), stderr=subprocess.STDOUT)
    rclpy.init()
    n = rclpy.create_node('skills_demo')
    qs = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    states, safety, odom, est = [], [], [], []
    sec = lambda st: st.sec + 1e-9 * st.nanosec                                  # noqa: E731

    def on_state(m):
        if not states or (states[-1][2], states[-1][3]) != (m.owner, m.phase):
            states.append((time.monotonic(), sec(m.stamp), m.owner, m.phase))
    n.create_subscription(SkillState, '/skill_state', on_state, qs)
    n.create_subscription(SafetyState, '/safety_state', lambda m: safety.append(m), qs)
    n.create_subscription(Odometry, '/odom_gt', lambda m: odom.append(m), qos_profile_sensor_data)
    n.create_subscription(Odometry, '/odom', lambda m: est.append(m), qos_profile_sensor_data)
    cmd = n.create_publisher(Twist, '/cmd_vel', 1)
    ac = ActionClient(n, ExecuteSkill, '/execute_skill')
    dr = ActionClient(n, DriveOnHeading, '/mujoco_bridge/drive_on_heading')
    ex = MultiThreadedExecutor(2)
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()

    def wait(pred, tmo):
        t = time.monotonic()
        while not pred():
            if time.monotonic() - t > tmo:
                raise TimeoutError
            time.sleep(0.002)

    def idle():
        wait(lambda: states and states[-1][2:] == ('locomotion', 'idle'), 30)
        time.sleep(1.0)

    def goal(skill, timeout=15.0, cancel_after=None, walk=0.0):
        """Send a goal (keep publishing /cmd_vel `walk` meanwhile), return the timings and the result."""
        rec = {}

        def on_fb(m):
            rec.setdefault('t_fb_' + m.feedback.phase, time.monotonic())
        t0 = time.monotonic()
        f = ac.send_goal_async(ExecuteSkill.Goal(skill=skill, parameters='{}', timeout=timeout), feedback_callback=on_fb)
        while not f.done():
            if walk:
                cmd.publish(Twist(linear=Vector3(x=walk)))
            time.sleep(0.05 if walk else 0.001)
        gh = f.result()
        rec.update(t_send=t0, t_accept=time.monotonic())
        rf = gh.get_result_async()
        while not rf.done():
            if walk:
                cmd.publish(Twist(linear=Vector3(x=walk)))
            if cancel_after and 't_cancel' not in rec and 't_fb_running' in rec and \
                    time.monotonic() - rec['t_fb_running'] > cancel_after:
                rec['t_cancel'] = time.monotonic()
                gh.cancel_goal_async()
            time.sleep(0.05 if walk else 0.001)
        rec['t_result'] = time.monotonic()
        r = rf.result()
        res = dict(status=r.result.status, goal_status=r.status, success=r.result.success, reason=r.result.reason,
                   stop_time=r.result.stop_time, run_time=r.result.run_time, metrics=json.loads(r.result.metrics or '{}'))
        return {k: v - t0 if k.startswith('t_') else v for k, v in rec.items()} | dict(result=res, t0=t0)

    try:
        ac.wait_for_server(timeout_sec=30)
        idle()
        out_j = dict(started=time.strftime('%Y-%m-%d %H:%M:%S'), load_avg=os.getloadavg()[0])
        # 1. walking, then the goal: safe stop on handover, /cmd_vel keeps coming and is refused
        t = time.monotonic()
        while time.monotonic() - t < 2.5:
            cmd.publish(Twist(linear=Vector3(x=0.4)))
            time.sleep(0.05)
        out_j['v_before'] = odom[-1].twist.twist.linear.x
        rej0 = safety[-1].cmd_vel_rejected
        out_j['crouch'] = goal('crouch_and_rise', walk=0.4)
        idle()
        out_j['cmd_vel_rejected_during_goal'] = safety[-1].cmd_vel_rejected - rej0
        # 2. cancel 0.8 s after running starts; 3. goal timeout 1 s
        out_j['cancel'] = goal('crouch_and_rise', cancel_after=0.8)
        idle()
        c = out_j['cancel']
        c['t_back'] = next(tw for tw, _, o, _ in states if tw > c['t0'] + c['t_cancel'] and o == 'locomotion') - c['t0']
        out_j['timeout'] = goal('crouch_and_rise', timeout=1.0)
        idle()
        # 4. DriveOnHeading 1 m at 0.3 m/s, distance from the estimate; ground truth only for the comparison here
        p0, e0 = odom[-1].pose.pose.position, est[-1].pose.pose.position
        f = dr.send_goal_async(DriveOnHeading.Goal(target=Point(x=1.0), speed=0.3))
        wait(f.done, 5)
        rf = f.result().get_result_async()
        wait(rf.done, 30)
        time.sleep(1.5)                                     # let the command ramp to zero and the base stop
        p1, e1 = odom[-1].pose.pose.position, est[-1].pose.pose.position
        out_j['drive'] = dict(status=rf.result().status, gt_m=((p1.x - p0.x) ** 2 + (p1.y - p0.y) ** 2) ** 0.5,
                              est_m=((e1.x - e0.x) ** 2 + (e1.y - e0.y) ** 2) ** 0.5)
        out_j['states'] = [(round(tw - out_j['crouch']['t0'], 4), round(ts, 4), o, ph) for tw, ts, o, ph in states]
        (out / 'skills_demo.json').write_text(json.dumps(out_j, indent=1, default=float))
        print(json.dumps({k: v for k, v in out_j.items() if k != 'states'}, indent=1, default=float)[:3000])
    finally:
        os.killpg(bridge.pid, signal.SIGINT)
        bridge.wait(20)
        ex.shutdown()
        rclpy.shutdown()


def render(out):
    import numpy as np
    from PIL import Image, ImageDraw
    sys.path.insert(0, str(HERE.parent))
    sys.path.append(str(HERE.parent / 'm06_sensors'))
    import mujoco
    import sensors
    import sim
    j = json.loads((out / 'skills_demo.json').read_text())
    tick = np.load(out / 'bridge.npz')['tick']
    t_sim, qpos = tick[:, 1], tick[:, 14:33]
    st = [(ts, o, ph) for _, ts, o, ph in j['states']]
    # the first goal: from 1.5 s before acceptance (walking) to 1 s after the handback
    i_goal = next(k for k, s in enumerate(st) if s[1] == 'skill')
    t_a = st[i_goal][0] - 1.5
    t_b = next(s[0] for s in st[i_goal:] if s[1:] == ('locomotion', 'idle')) + 1.0
    m, d = sensors.build_model()
    fps, frames = 30, []
    mp4 = HERE / 'media' / 'skill_action.mp4'
    with sim.Recorder(m, None, width=960, height=540, distance=1.6, azimuth=120.0, elevation=-15.0) as rec:
        for t in np.arange(t_a, t_b, 1 / fps):
            k = min(np.searchsorted(t_sim, t), len(t_sim) - 1)
            d.qpos[:] = qpos[k]
            mujoco.mj_forward(m, d)
            img = Image.fromarray(rec.render(d))
            o, ph = next(((s[1], s[2]) for s in reversed(st) if s[0] <= t_sim[k]), ('locomotion', 'idle'))
            dr = ImageDraw.Draw(img)
            dr.rectangle((0, 0, 960, 34), fill=(20, 20, 20))
            dr.text((12, 10), f'sim t {t_sim[k]:6.2f} s    owner: {o:<10}  phase: {ph:<10}  /execute_skill crouch_and_rise',
                    fill=(235, 235, 235))
            frames.append(np.asarray(img))
    p = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', '960x540', '-r',
                          str(fps), '-i', '-', '-c:v', 'libx264', '-crf', '26', '-pix_fmt', 'yuv420p', '-movflags',
                          '+faststart', str(mp4)], stdin=subprocess.PIPE)
    for f in frames:
        p.stdin.write(f.tobytes())
    p.stdin.close()
    p.wait()
    Image.fromarray(frames[int(len(frames) * 0.45)]).save(HERE / 'media' / 'skill_action.png', optimize=True)
    print(mp4, len(frames) / fps, 's', mp4.stat().st_size // 1024, 'KB')


if __name__ == '__main__':
    o = pathlib.Path(sys.argv[2])
    o.mkdir(parents=True, exist_ok=True)
    {'run': run, 'render': render}[sys.argv[1]](o)
