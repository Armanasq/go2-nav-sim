#!/usr/bin/env python3
"""Record a camera topic to MP4; Ctrl-C (or SIGTERM) closes the file and prints 'OUT.mp4: N frames'.
usage: python3 projects/p10_autonomous-patrol/record.py OUT.mp4 [--topic /spectator/cam/image_raw] [--fps 10] [--width 960]
The recorder of projects/common/record_cam.py with three changes (README step 5 shows what each one fixes):
- a reliable subscription, as project 2's record_reliable.py, which loses fewer large images on a loaded machine;
- rclpy does not install its signal handlers; Ctrl-C only sets a flag, the loop returns, and close() runs;
- ffmpeg runs in its own session, so the terminal's Ctrl-C does not reach it; it ends when this script closes its input, after
  encoding every frame it was given. Otherwise ffmpeg can exit first and the next write fails with BrokenPipeError."""
import argparse, functools, os, signal, subprocess, sys, types

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'common'))
import record_cam  # noqa: E402

record_cam.qos_profile_sensor_data = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)   # read by Rec at subscribe time
record_cam.subprocess = types.SimpleNamespace(PIPE=subprocess.PIPE,                                 # read by Rec when it starts ffmpeg
                                              Popen=functools.partial(subprocess.Popen, start_new_session=True))
ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('--topic', default='/spectator/cam/image_raw')
ap.add_argument('--fps', type=int, default=10); ap.add_argument('--width', type=int, default=960)
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
node, stop = record_cam.Rec(ap.parse_args()), []
for s in (signal.SIGINT, signal.SIGTERM):
    signal.signal(s, lambda *_: stop.append(1))
while not stop:
    rclpy.spin_once(node, timeout_sec=0.1)
node.close()
