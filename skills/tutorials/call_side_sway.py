"""Chapter 14, last step: call the saved skill side_sway (skills/library/side_sway.json) through /execute_skill on the MuJoCo
bridge of module 18, three goals: plain, cancelled at 1.0 s (wall), and with a 2.0 s timeout. Records feedback, /skill_state
transitions and results to skills/tutorials/results/call_side_sway.json.

    source env.sh; ROS_DOMAIN_ID=61 /usr/bin/python3 skills/tutorials/call_side_sway.py

Starts and stops its own bridge process (pinned to cpus 0-15 as in test_skills_ros.py)."""
import json
import os
import pathlib
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from go2_mujoco_bridge.action import ExecuteSkill
from go2_mujoco_bridge.msg import SkillState

HERE = pathlib.Path(__file__).resolve().parent
QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def main():
    bridge = subprocess.Popen(['taskset', '-c', '0-15', 'ros2', 'run', 'go2_mujoco_bridge', 'bridge'], stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL, start_new_session=True)
    rclpy.init(); n = rclpy.create_node('call_side_sway')
    states = []
    n.create_subscription(SkillState, '/skill_state', lambda m: states.append((time.monotonic(), m.owner, m.phase, m.skill)), QOS)
    ac = ActionClient(n, ExecuteSkill, '/execute_skill')
    ex = MultiThreadedExecutor(2); ex.add_node(n); threading.Thread(target=ex.spin, daemon=True).start()
    out = []
    try:
        assert ac.wait_for_server(timeout_sec=30)
        t = time.monotonic()
        while not (states and states[-1][1] == 'locomotion' and states[-1][2] == 'idle') and time.monotonic() - t < 30:
            time.sleep(0.05)
        for name, cancel_at, timeout in (('plain', None, 15.0), ('cancel', 1.0, 15.0), ('timeout', None, 2.0)):
            fb, t0 = [], time.monotonic()
            f = ac.send_goal_async(ExecuteSkill.Goal(skill='side_sway', parameters='{}', timeout=timeout),
                                   feedback_callback=lambda m: fb.append((round(time.monotonic() - t0, 3), m.feedback.phase,
                                                                          round(m.feedback.elapsed, 3), m.feedback.owner,
                                                                          round(m.feedback.tilt_est_deg, 2))))
            while not f.done():
                time.sleep(0.01)
            gh = f.result(); rf = gh.get_result_async()
            if cancel_at is not None:
                while time.monotonic() - t0 < cancel_at:
                    time.sleep(0.01)
                gh.cancel_goal_async()
            while not rf.done():
                time.sleep(0.01)
            r = rf.result().result
            out.append(dict(goal=name, wall_s=round(time.monotonic() - t0, 3), success=r.success, status=r.status, reason=r.reason,
                            stop_time=r.stop_time, run_time=r.run_time, metrics=json.loads(r.metrics or '{}'),
                            n_feedback=len(fb), feedback=fb))
            print(name, r.status, r.reason, f'run {r.run_time:.2f} s, stop {r.stop_time:.2f} s, {len(fb)} feedback msgs', flush=True)
            t = time.monotonic()
            while not (states[-1][1] == 'locomotion' and states[-1][2] == 'idle') and time.monotonic() - t < 20:
                time.sleep(0.05)
    finally:
        os.killpg(bridge.pid, signal.SIGINT)
        try:
            bridge.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(bridge.pid, signal.SIGKILL)
        ex.shutdown(); n.destroy_node(); rclpy.shutdown()
    t0 = states[0][0] if states else 0
    trans = [(round(t - t0, 3), o, p, s) for i, (t, o, p, s) in enumerate(states) if i == 0 or states[i - 1][1:3] != (o, p)]
    (HERE / 'results' / 'call_side_sway.json').write_text(json.dumps(dict(goals=out, skill_state=trans), indent=1) + '\n')


if __name__ == '__main__':
    main()
