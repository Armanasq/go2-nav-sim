# Project 10. Capstone: an autonomous patrol mission

## Goal

Put the pieces of the earlier projects into one mission and check every link of it on ground truth. The robot localises with
AMCL on the map you built in project 7, patrols project 8's four waypoints with Nav2, and goes round a box that appears on its
path and is not on the map. Every velocity command Nav2 sends passes through your project 2 safety node before it reaches
CHAMP, and the mission refuses to start if anything else can drive the robot. The whole run goes into a rosbag, which you
score with `bag_metrics.py` and turn into a dashboard video with `render_dashboard.py`. Then you break the chain on purpose:
you pause Nav2's last node in the middle of a leg, as a hung process would, and measure how far the robot walks with and
without the safety node. In my runs the robot stood still 1.18 s and 0.23 m after the last Nav2 command with the safety node
(1.42 s and 0.26 m in a repeat), and walked 0.62 m through a pause of the same length without it (the pauses were 2.3 to
2.5 s).

<video controls muted playsinline src="media/patrol_chase.mp4"></video>

*Run `patrol_1`, chase camera, the whole 175 s recording (the 157 s patrol and the seconds around it) at 7.5 times speed: from marker A (green) east along the south wall,
past the orange box that appears on the way up the east side, to marker B's corner (red), back along the south wall and home
to A.*

Time: about 2 h of your own work, and about 4 min of wall-clock time per patrol on a machine that runs Gazebo near real time.

## What you will learn

- Putting your own node into the command path of a stack you did not write, by remapping topics in a launch file
  (`SetRemap`), and checking from code that the chain is the one you meant.
- Using a map that is not in the world frame: the SE(2) transform between project 7's map frame and the arena, derived and
  tested, and what each part of it costs if you leave it out.
- How much delay a sample-and-hold node such as the safety node adds, why the simple answer (half a period) was wrong on
  this simulator, and why it does not matter to Nav2's path follower while CHAMP's own lag does: a delay margin derived for
  pure pursuit, then measured by adding delay until the robot weaves.
- Fault injection on a running stack: pausing one process with `SIGSTOP`, and predicting the stop from the dead-man's timeout
  and ramp before you measure it.
- Reading a scoring tool's assumptions before trusting its numbers: `bag_metrics.py` assumes the map frame is the world
  frame and that the goal is marker B; on this mission both are wrong, and you see by how much.
- Finishing the loop from a run to evidence: bag, metrics, figures, dashboard video under 25 s and 4 MB.

## Before you start

This project uses what you built or measured in:

| Project | What this project takes from it |
|---|---|
| [1. First steps](../p01_first-steps/README.md) | starting and stopping the stack, `/odom_gt`, a zero twist is the only way to stop CHAMP |
| [2. Teleoperation with a safety layer](../p02_teleop-and-safety/README.md) | `safety_node.py` and `limiter.py`, used unchanged; the stop-time formula and `measure_stop.stop_time` |
| [4. Your own go-to-pose controller](../p04_go-to-pose/README.md) | the hand-written version of what Nav2's controller does |
| [7. Build a map with SLAM](../p07_build-a-map/README.md) | `maps/arena_slam.yaml` and its fitted pose in the world, (-4.498, -3.513, +0.59°) |
| [8. Navigate with Nav2](../p08_navigate-with-nav2/README.md) | the four waypoints, the box spawn and its scoring (`patrol_logic.py`), the service helpers in `patrol.py`, the yaw tolerance of π |

Chapter 3 ([install and first run](../../docs/03-install-and-first-run.md)) shows `run_mission.sh`, `record_bag.sh` and
`bag_metrics.py` on the A-to-B mission; chapter 4 ([ROS 2 from scratch](../../docs/04-ros2-from-scratch.md)) covers launch
arguments, remapping and bags.

Every terminal starts with:

```bash
cd go2-nav-sim
source env.sh
```

Nothing is built and nothing outside this folder is changed. The scripts run with `python3 projects/p10_autonomous-patrol/<script>`.

| File | What it does |
|---|---|
| `capstone.launch.py` | Nav2 + AMCL on a map you choose (`nav.launch.py`, unchanged) with its two velocity outputs remapped to `nav/cmd_vel`, and project 2's `safety_node.py` from `nav/cmd_vel` to `cmd_vel` |
| `mission.py` | checks the chain, localises AMCL in the map's frame, runs the patrol with the box, optionally pauses `velocity_smoother` (`--freeze`), writes `results/NAME.json` and `.npz` |
| `mission_logic.py` | the parts without ROS: map poses, world/map transforms, command age and its model, lateral error, the predicted dead-man stop |
| `test_mission_logic.py` | 8 unit tests for `mission_logic.py` |
| `delay_node.py` | experiment only: a pure delay before the safety node, started by `capstone.launch.py delay:=D` (Try this 4) |
| `record.py` | the camera recorder of `projects/common/record_cam.py`, changed so that Ctrl-C closes the file and prints its frame count (step 5) |
| `run_patrol.sh` | the whole mission in one command: fresh stack, the chain, bag and chase-camera recorders, `mission.py`, `bag_metrics.py` |
| `stop_capstone.sh` | stops the capstone, then the stack (`scripts/stop.sh` alone leaves the safety node running, see "If it goes wrong") |
| `plot.py` | the figures and the results table |
| `results/`, `logs/` | my runs: `patrol_1`, `patrol_2`, `freeze_safety`, `freeze_amax08`, `patrol_arena`, `freeze_direct`, the repeats `freeze_safety_2` and `freeze_direct_2`, `try1_no_frame_fix` (Try this 1), `delay_000` to `delay_080` (Try this 4), and the console logs of the two failures in "If it goes wrong". Name your runs `my_...`; both scripts refuse a name that is already in `results/` |

A bag takes about 10 MiB per second (my 188 s bag of `patrol_1` is 1.9 GB), so check `df -h .` before you record.

## Steps

### 1. Run the unit tests

```bash
/usr/bin/python3 -m pytest -q projects/p10_autonomous-patrol
```

```
........                                                                 [100%]
8 passed in 0.15s
```

The tests check that marker A lands at (-0.002, 0.013) in project 7's map (the number project 7 printed), that the transform
and its inverse round-trip, that skipping the rotation part costs θ·|d| at a waypoint, that an unknown map is refused, the
command-age function and its model (uniform when Nav2 publishes exactly every 50 ms, shorter when it publishes more often), the
signed lateral error against a path, the pure-pursuit pole with a delay (it must reach the stability limit at the delay
margin derived in "How the code works"), and the dead-man prediction against project 2's numbers.

Check: `8 passed`.

### 2. Start the stack and put the safety node in the chain

`scripts/up.sh` starts Nav2 publishing straight to `/cmd_vel`. Stop that Nav2 and start the capstone's, on project 7's map:

```bash
scripts/up.sh                                   # prints "stack up"
scripts/stop.sh nav                             # stops Nav2 + AMCL; Gazebo and the estimator keep running
ros2 launch projects/p10_autonomous-patrol/capstone.launch.py map:=$PWD/projects/p07_build-a-map/maps/arena_slam.yaml
```

Leave the launch running in this terminal. Among its output:

```
[cmd_safety]: teleop/cmd_vel -> cmd_vel  v_max [0.3, 0.25, 0.5]  a_max [0.5, 0.5, 1.0]  timeout 0.6 s  20.0 Hz
[lifecycle_manager_localization]: Managed nodes are active
[lifecycle_manager_navigation]: Managed nodes are active
```

In a second terminal, check who publishes where:

```bash
ros2 topic info /cmd_vel -v | grep -E "count|Node name"
ros2 topic info /nav/cmd_vel -v | grep -E "count|Node name"
```

```
Publisher count: 1
Node name: cmd_safety
Node namespace: /
Subscription count: 1
Node name: quadruped_controller_node
Node namespace: /
Publisher count: 6
Node name: velocity_smoother
Node namespace: /
Node name: behavior_server
Node namespace: /
...
Subscription count: 1
Node name: cmd_safety
Node namespace: /
```

The `cmd_safety` line still says `teleop/cmd_vel -> cmd_vel`. That is not the remap failing: `safety_node.py` logs a fixed
string with the names it was written with, and a remap changes the topic the node talks to without changing its log text. The
test of the remap is the `ros2 topic info` output above: `cmd_safety` subscribes to `/nav/cmd_vel`.

The pattern also matches the `Node namespace` lines. `behavior_server` appears five times on `/nav/cmd_vel`, once per
behaviour plugin, and I cut four of them above.

Check: `/cmd_vel` has exactly one publisher, `cmd_safety`, and `ros2 param get /map_server yaml_filename` ends in
`arena_slam.yaml`.

### 3. Start the recorders

In a third terminal the bag, in a fourth the chase camera (this project's `record.py`; step 5 says why not project 2's
`record_reliable.py`):

```bash
mkdir -p ~/p10_runs
scripts/record_bag.sh ~/p10_runs/my_patrol                                                                  # terminal 3
python3 projects/p10_autonomous-patrol/record.py ~/p10_runs/my_patrol_chase.mp4 --topic /chase/cam/image_raw --width 640   # terminal 4
```

Check: `ls ~/p10_runs/my_patrol` shows an `.mcap` file that grows.

### 4. Run the mission

The robot must be standing on A, which it is after `scripts/up.sh`. In the second terminal:

```bash
python3 projects/p10_autonomous-patrol/mission.py my_patrol
```

```
[basic_navigator]: map arena_slam.yaml at -4.498, -3.513, 0.59 deg; chain {'/cmd_vel': ['cmd_safety'], '/nav/cmd_vel': [...]}; localised True
[basic_navigator]: patrol started, 4 waypoints, box=True, freeze=None
[basic_navigator]: waypoint 0 done at 36.4 s
[basic_navigator]: box spawned at world (3.89, -0.37): SpawnEntity: Successfully spawned entity [surprise_box]
[basic_navigator]: waypoint 1 done at 71.9 s
[basic_navigator]: waypoint 2 done at 135.6 s
{"name": "my_patrol", "map": "arena_slam.yaml", ..., "result": "SUCCEEDED", "missed_waypoints": [], "time_s": 157.1,
 "leg_times_s": [36.4, 35.5, 63.7, 21.5], "path_m": 30.2, "final_error_m": 0.23, "amcl_rmse_m": 0.046, "amcl_max_m": 0.085, ...
 "cmd": {..., "vx_max_in": 0.25, "vx_max_out": 0.25, "age_ms_median": 20.0, "age_ms_p95": 45.0, "age_ms_max": 65.0},
 "box_run": {..., "plan_before_clear_m": 0.0, "replan_after_s": 0.4, "plan_after_clear_m": 0.59, "robot_clear_m": 0.72}}
```

This is my run `patrol_1`. Times are simulated seconds from the start of the patrol.

Check: `"localised": true`, `"result": "SUCCEEDED"` and `"missed_waypoints": []` (project 8 showed that `SUCCEEDED` alone
does not mean the waypoints were reached), and a `replan_after_s` value in `box_run`.

Know what each of these proves. `"localised": true` only says that AMCL accepted the pose `mission.py` gave it: `localise()`
publishes the true pose, converted with the map pose it looked up, and waits until `/amcl_pose` echoes that pose back. If the
map pose itself is wrong, AMCL echoes the wrong pose just as readily, so this check cannot see a wrong frame. I ran exactly
that case (Try this 1): with the frame transform switched off, 5.7 m wrong, the JSON still said `"localised": true` and
`"result": "SUCCEEDED"`. Two fields do catch it. `"missed_waypoints"` was `[0, 1, 2, 3]` and `"plans"` was 0, because no goal
could be planned to; and `amcl_rmse_m`, which compares AMCL with the ground truth after the transform, was 1.83 m instead of a
few centimetres. On a real robot, with no ground truth, the equivalent check is whether the scan lines up with the map at the
AMCL pose (in RViz, the laser points on the walls).

### 5. Stop the recorders and score the bag

Press Ctrl-C in terminals 3 and 4 and wait for both to exit. The bag recorder ends with `Recording stopped`, the camera
recorder with one line, mine `/home/arman/p10_runs/my_patrol_chase.mp4: 1881 frames` in the rerun I made for this page. Check
the file:

```bash
ffprobe -v error -count_frames -select_streams v -show_entries stream=nb_read_frames,width,height:format=duration \
        -of csv=p=0 ~/p10_runs/my_patrol_chase.mp4
```

```
640,360,1881
188.100000
```

The decoder counted the same 1881 frames the recorder printed, and the length is frames / 10 frames per second. The number
of frames is set by simulated time, not wall-clock time: the recorder writes frame $n$ while $n \le \lfloor (t - t_0)\,f
\rfloor$, where $t$ is the stamp of the newest image, $t_0$ that of the first and $f = 10$ s⁻¹, so after $T$ simulated
seconds it has written $\lfloor T f \rfloor + 1$ frames and repeats an image when the camera falls behind. 1881 frames is
188.0 s of simulated time, close to the bag's 187.2 s (`duration_s` below). A file with far fewer frames than 10 per simulated second means images were lost, not that the robot was slow.

Why `record.py` and not project 2's `record_reliable.py`: Ctrl-C in a terminal sends SIGINT to every process in the
terminal's foreground process group, and that includes the `ffmpeg` the recorder started. With `record_reliable.py` two
things then race. rclpy's own SIGINT handler shuts the ROS context down while `rclpy.spin()` runs, and the next pass of the
executor fails, either with `ExternalShutdownException` or, when the signal lands while the image callback runs, with
`RCLError: failed to initialize wait set: the given context is not valid` from `record_cam.py` line 47. Either way the
`except KeyboardInterrupt` never runs and the frame count is not printed. Project 2's "If it goes wrong" describes the same
handler. I measured how often: 8 times out of 8 on the 640 × 360 chase camera of a standing robot, `record_reliable.py`
stopped cleanly, and so did it at the end of my 188 s rerun. On the 960 × 540 spectator camera at `--fps 30`, which keeps
the recorder busy in its callback, it failed 11 times out of 12 (4 `RCLError`, 7 `ExternalShutdownException`). So a
recorder that worked in a short test can still fail at the end of the patrol. Project 5's `record.py` keeps rclpy's handler
out (`SignalHandlerOptions.NO`) and only sets a flag on Ctrl-C. Under the same load it failed 2 times out of 12, with a new
error, `BrokenPipeError` in `record_cam.py` line 32: `ffmpeg` had received the same Ctrl-C, finished its file and exited,
and the callback was still writing an image into its input. This project's `record.py` adds one change: it starts `ffmpeg`
in its own session (`start_new_session=True`), so Ctrl-C reaches only the Python script, which stops the loop, closes
`ffmpeg`'s input, and waits for it to encode everything it was given. Under the same load it stopped cleanly 12 times out of
12, and the printed count equalled `ffprobe`'s count every time. `kill -TERM` (what `run_patrol.sh` sends) stopped it in
0.31 s with the same result, and after `kill -9` of the script alone `ffmpeg` read the end of its input and still left a
playable 63-frame file.

If you used another recorder and see one of these tracebacks, the MP4 is usually still complete, because `ffmpeg` finished
it on its own Ctrl-C: in all 13 failures above `ffprobe` read the file (109 to 214 frames). Run the `ffprobe` line above
before you record again. The file is lost only when `ffmpeg` itself dies before it closes the file: it writes the MP4 index
(the `moov` atom, which `+faststart` moves to the front) only at the end. When I killed `ffmpeg` with `kill -9` 7 s into a
recording, it left 48 bytes that `ffprobe` rejected with `moov atom not found`.

Then score the bag:

```bash
python3 src/go2_nav_sim/scripts/bag_metrics.py ~/p10_runs/my_patrol
```

My `patrol_1` bag gave (`results/patrol_1_bag.json`, abridged):

```
"duration_s": 174.2,  "path_m": 30.3,
"odom_ate_aligned_cm": 3.8,  "odom_final_err_cm": 21.0,  "odom_yaw_final_deg": -2.83,  "odom_rpe_1m_pct": 2.28,
"amcl_rmse_cm": 564.2,
"goal_error_m": 10.54
```

The rerun I made for this page (`mission.py` reported `SUCCEEDED`, nothing missed, 148.0 s, legs 36.5, 37.5, 52.9, 21.2 s)
gave 187.2 s, 30.03 m, ATE 4.6 cm, final error 8.9 cm and -1.97°, RPE 3.89 %, `amcl_rmse_cm` 563.2 and `goal_error_m`
10.52.

The odometry numbers are valid: `/odom` lives in its own frame, which `bag_metrics.py` aligns. The last two are not.
`bag_metrics.py` compares `/amcl_pose` with the ground truth without any transform, so on project 7's map it measures the
5.7 m between the two frames' origins, not AMCL. And `goal_error_m` is the distance to marker B, the goal of chapter 3's
mission; this patrol ends at A. `mission.py` scores AMCL after the transform (`amcl_rmse_m` 0.046 m) and the end against A
(`final_error_m` 0.23 m). On the arena map, whose frame is the world frame, the two tools agree: `patrol_arena` gave 5.6 cm
from `bag_metrics.py` and 0.056 m from `mission.py`.

Check: your `odom_ate_aligned_cm` is a few centimetres, and `amcl_rmse_cm` is about 564, which tells you the bag was
recorded on project 7's map.

### 6. Draw the figures and the table

```bash
python3 projects/p10_autonomous-patrol/plot.py patrol my_patrol.png my_patrol
python3 projects/p10_autonomous-patrol/plot.py chain my_chain.png my_patrol freeze_safety
python3 projects/p10_autonomous-patrol/plot.py table my_patrol patrol_1
```

The first writes the trajectories on the arena, the second the command-age histogram next to my dead-man stop, the third
prints your row of the results table next to mine. `plot.py ages my_patrol` prints the command-age numbers and tests of
"How the code works" for your run. Your run needs a `results/my_patrol_bag.json` for the odometry column; the
table prints `-` without it (`run_patrol.sh` in step 8 writes it for you).

Check: in `figures/my_patrol.png` the violet AMCL dots lie on the grey true track. If they sit 5.7 m off, see "If it goes wrong".

### 7. Render the dashboard video and cut it

The renderer draws every frame at 1920 × 1080 from the bag; on my machine the 2819 frames of `patrol_1` took 12 min 53 s. Run one render at a
time:

```bash
python3 src/go2_nav_sim/scripts/render_dashboard.py ~/p10_runs/my_patrol ~/p10_runs/my_dashboard.mp4
ffmpeg -y -v error -i ~/p10_runs/my_dashboard.mp4 -vf "setpts=PTS/9,fps=15,scale=1280:-2" -c:v libx264 -preset slow -crf 28 \
       -pix_fmt yuv420p -movflags +faststart -an ~/p10_runs/my_dashboard_cut.mp4
ffprobe -v error -show_entries format=duration -of csv=p=0 ~/p10_runs/my_dashboard_cut.mp4; ls -l ~/p10_runs/my_dashboard_cut.mp4
```

`setpts=PTS/9` plays it 9 times faster; pick the factor as (length in seconds) / 24. My 209 s render of `patrol_arena` became
23.3 s and 3.6 MB.

<video controls muted playsinline src="media/patrol_dashboard.mp4"></video>

*Dashboard of `patrol_arena` (the run on the arena map), 9 times speed. The map panel draws the AMCL pose and the plan in the
world frame, which is why this video comes from the arena-map run; the "distance to goal" card is the distance to B.*

The same render of `patrol_1`, on project 7's map, draws the plan several metres east of the arena and reports a localisation error of
562.5 cm, because the dashboard makes the same assumption as `bag_metrics.py`:

![Dashboard frame of the run on project 7's map: the amber plan and the robot's pose are drawn outside the arena on the right, and the localisation error card reads 562.5 cm](figures/dashboard_wrong_frame.png)

The chase video at the top of this page is the step 3 recording cut the same way. The recorder writes 10 frames per second
for as long as it ran, so pick the factor from your file's length:

```bash
D=$(ffprobe -v error -show_entries format=duration -of csv=p=0 ~/p10_runs/my_patrol_chase.mp4)
F=$(python3 -c "print(round($D / 24, 2))"); echo "length $D s, speed-up $F"
ffmpeg -y -v error -i ~/p10_runs/my_patrol_chase.mp4 -vf "setpts=PTS/$F,fps=20" -c:v libx264 -preset slow -crf 28 \
       -pix_fmt yuv420p -movflags +faststart -an ~/p10_runs/my_patrol_chase_cut.mp4
```

My 175 s recording of `patrol_1` became `media/patrol_chase.mp4` with a factor of 7.5: 23.35 s, 640 × 360, 20 frames per
second, 1.15 MB. A 210 s recording needs a factor of 8.8. `fps=20` keeps every third or fourth source frame; without it the
file would keep every frame and play at 75 frames per second or more. On the 64 s chase recording of a later run
(`delay_000`) the cut took 1.9 s and gave 24.0 s and 0.7 MB.

Check: both cuts are under 25 s and under 4 MB.

### 8. Do the whole mission in one command

Steps 2 to 5 are what `run_patrol.sh` does. Stop what is running (Ctrl-C in the launch terminal, then
`projects/p10_autonomous-patrol/stop_capstone.sh`), then:

```bash
projects/p10_autonomous-patrol/run_patrol.sh my_patrol2
```

```
stack: ROS_DOMAIN_ID=42 GAZEBO_MASTER_URI=http://localhost:11345
stack up
chain up on arena_slam.yaml
[basic_navigator]: map arena_slam.yaml at -4.498, -3.513, 0.59 deg; ...
...
wrote projects/p10_autonomous-patrol/results/my_patrol2_bag.json
bag bags/p10_my_patrol2, chase video bags/p10_my_patrol2_chase.mp4; the stack is still up (stop it with projects/p10_autonomous-patrol/stop_capstone.sh)
```

A second argument picks another map, for example `install/go2_nav_sim/share/go2_nav_sim/maps/arena_fine.yaml` (my
`patrol_arena`); `BAG=dir` puts the bag elsewhere.

Check: the last line appears and `results/my_patrol2.json` and `results/my_patrol2_bag.json` exist.

### 9. Break it on purpose: hang Nav2 in the middle of a leg

`--freeze 20` makes `mission.py` send `SIGSTOP` to `velocity_smoother`, the last Nav2 node before the safety node, 20 s into
the patrol, while the robot walks east along the south wall at 0.25 m/s, and `SIGCONT` 2.5 simulated seconds later. Predict
the stop first ("How the code works"), then run it with the safety node and without:

```bash
projects/p10_autonomous-patrol/run_patrol.sh my_freeze "" --freeze 20                     # with the safety node
DIRECT=1 projects/p10_autonomous-patrol/run_patrol.sh my_freeze_direct "" --freeze 20     # up.sh's Nav2, no safety node
```

My runs printed (`results/freeze_safety.json`, `results/freeze_direct.json`; the repeats `freeze_safety_2` and
`freeze_direct_2` are in the pause table under "Results"):

```
freeze_safety  "freeze": {..., "v_out_at_freeze": 0.25, "zero_out_after_s": 1.08, "standstill_after_s": 1.18, "walked_m": 0.23, "predicted": [1.1, 0.212]}
freeze_direct  "freeze": {..., "v_out_at_freeze": 0.25, "zero_out_after_s": null, "standstill_after_s": null, "walked_m": 0.624}
```

Both patrols then finished with every waypoint reached. `DIRECT=1` is for this experiment only: it lets `mission.py` run
with Nav2 driving `/cmd_vel` directly.

What the fields mean, all counted from the last Nav2 command before the pause:

| Field | Meaning |
|---|---|
| `zero_out_after_s` | the first all-zero `/cmd_vel` message sent during the pause; `null` if none came before the smoother resumed |
| `standstill_after_s` | when the true speed stayed below 0.02 m/s over a 0.5 s window (project 2's criterion); `null` if it never did during the pause |
| `walked_m` | true distance walked until the standstill, or until the smoother resumed |
| `predicted` | $T + v_0/a$ and $v_0T + v_0^2/2a$ with the safety node's defaults, $T$ = 0.6 s and $a$ = 0.5 m/s² |

Without the safety node nothing sends a zero during the pause, so `zero_out_after_s` is `null`. In my first version the
search for the zero ran to the end of the patrol, and in `freeze_direct` it found Nav2's own stop at waypoint 0, 15.71 s
later, which looked like a result. It now stops at the resume.

Check, with the safety node: `zero_out_after_s` between 1.05 and 1.10 s (the prediction, 1.10 s, rounded down to the node's
50 ms ticks, "How the code works"), `standstill_after_s` between 1.1 and 1.5 s, and `walked_m` between 0.21 and 0.27 m. The
standstill range is wide because the robot's side of the stop varies from run to run: my two runs with the defaults stood
after 1.18 and 1.42 s, having walked 0.230 and 0.259 m. A value below 1.1 s, or no standstill at all, means the dead-man did
not stop the robot. Without the safety node: `zero_out_after_s` and `standstill_after_s` are `null`, and `walked_m` is close
to 0.25 m/s times the pause (0.624 and 0.595 m in my two runs, for 0.63 m predicted).

Stop everything when you are done:

```bash
projects/p10_autonomous-patrol/stop_capstone.sh
```

## How the code works

### The chain: remapping someone else's launch file

Nav2's bring-up (`nav2_bringup/launch/navigation_launch.py`) wires its velocity outputs like this: `controller_server`
publishes `cmd_vel_nav`, `velocity_smoother` reads it and publishes `cmd_vel_smoothed`, which the bring-up remaps to
`cmd_vel`; `behavior_server` (spin, back up, wait) publishes `cmd_vel` itself. Two nodes, two topics to catch.
`capstone.launch.py` does not edit that file. It wraps it:

```python
GroupAction([
    SetRemap('cmd_vel_smoothed', 'nav/cmd_vel'),
    SetRemap('behavior_server:cmd_vel', 'nav/cmd_vel'),
    IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share('go2_nav_sim'), 'launch/nav.launch.py')),
                             launch_arguments={'map': LaunchConfiguration('map')}.items()),
]),
ExecuteProcess(cmd=['python3', SAFETY, '--ros-args', '-r', 'teleop/cmd_vel:=nav/cmd_vel', '-p', ['a_max:=', LaunchConfiguration('a_max')]],
               output='screen'),
```

A `SetRemap` inside a `GroupAction` is added in front of every remap rule of every node launched in the group, and ROS
applies the first rule that matches a name. So `cmd_vel_smoothed` becomes `nav/cmd_vel` before the bring-up's own rule
could turn it into `cmd_vel`. The `behavior_server:` prefix limits the second rule to that node. My reading of the rule order is that an
unprefixed `cmd_vel` rule would also win over the bring-up's own rules in `controller_server` and `velocity_smoother`, so the
controller's raw output would land on `nav/cmd_vel` next to the smoothed one; I did not run that variant. The safety node keeps every project 2 default and only moves its input.

A remap that silently misses leaves the robot driven directly, and nothing looks wrong until the safety node is needed. So
`mission.py` checks the result before it sends a goal:

```python
chain = {'/cmd_vel': publishers(log, '/cmd_vel'), '/nav/cmd_vel': publishers(log, '/nav/cmd_vel')}
if chain['/cmd_vel'] != ['cmd_safety'] and not a.direct:
    sys.exit(...)
```

`publishers()` returns a sorted list of node names, not a set. My first version used a set, and a second `cmd_safety` left over
from an earlier run would have collapsed into one name and passed. With a list, the check caught exactly that case in my
first run (`logs/fail_two_safety.mission.log`). `Log`, the recording node, publishes only `/initialpose`; nothing in
`mission.py` publishes velocity, so the check stays true while the mission runs.

### Frames: patrolling on a map that is not in the world frame

Project 7's map has its origin where the robot stood when `slam_toolbox` started, which is marker A, slightly turned. The
waypoints, the box and the ground truth are in the world frame of `make_arena.py`. Picture the map as a transparent sheet laid
on the arena: to find a world point on the sheet you slide the sheet's origin to the point and undo the sheet's turn.

Let the map frame M sit in the world W at position $t = (t_x, t_y)$, turned by $\theta$. A point with map coordinates
$p_M$ is at

$$p_W = R(\theta)\,p_M + t, \qquad R(\theta) = \begin{pmatrix}\cos\theta & -\sin\theta\\ \sin\theta & \cos\theta\end{pmatrix}.$$

$R$ is orthogonal, $R(\theta)^{-1} = R(\theta)^\top = R(-\theta)$, so solving for $p_M$:

$$p_M = R(-\theta)\,(p_W - t), \qquad \psi_M = \psi_W - \theta ,$$

where $\psi$ is a heading. Written out, with $d = p_W - t$: $x_M = \cos\theta\,d_x + \sin\theta\,d_y$ and
$y_M = -\sin\theta\,d_x + \cos\theta\,d_y$. That is `to_map` in `mission_logic.py`; `to_world` is the first equation.
Both sides are in metres; $\theta$ in radians.

Worked numbers, with project 7's fit $t = (-4.498, -3.513)$ m and $\theta = 0.59° = 0.010297$ rad ($\cos\theta = 0.999947$,
$\sin\theta = 0.010297$):

- Marker A, $p_W = (-4.5, -3.5)$: $d = (-0.002, 0.013)$, so $x_M = -0.0020 + 0.0001 = -0.0019$ and
  $y_M = 0.00002 + 0.0130 = 0.0130$. That is (-0.002, 0.013), the value project 7 printed; the first unit test checks it.
- Waypoint 1, $p_W = (4.0, 1.5)$: $d = (8.498, 5.013)$, $|d| = 9.866$ m, $p_M = (8.549, 4.925)$.

What each part of the transform is worth: leaving out the rotation moves a point by
$|R(-\theta)d - d| = 2|d|\sin(\theta/2) \approx \theta|d|$, which at waypoint 1 is $0.010297 \times 9.866 = 0.10$ m. That is
almost half of the 0.25 m goal tolerance, from a turn too small to see on the map. Leaving out the translation costs
$|t| = \sqrt{4.498^2 + 3.513^2} = 5.71$ m, and puts waypoint 0, (4.0, -3.8), at world (-0.46, -7.27) once the map is read
in its own frame: 2.3 m outside the south wall. The `amcl_rmse_no_frame_fix_m` field (5.64 to 5.65 m in my four runs on this
map) is that offset seen in the data, and it is what `bag_metrics.py` reports.

`mission.py` reads the map file name from `map_server` and looks its pose up in `MAP_POSES`; a name it does not know stops
the mission with a message instead of a guess:

```python
map_file = call(log, GetParameters, '/map_server/get_parameters', GetParameters.Request(names=['yaml_filename'])).values[0].string_value
try:
    T = ml.map_pose(map_file)
except KeyError:
    sys.exit(f'{map_file}: unknown map frame; add its pose in the world to MAP_POSES in mission_logic.py')
```

Everything that talks to Nav2 is converted to the map frame (the initial pose for AMCL, the four goals, the robot's position
when the box is placed on the plan). Everything that talks to Gazebo or to the scoring is converted back (the box's spawn
pose, AMCL and the plans in `results/*.npz`).

Expert notes. The map pose is a fit with its own error: project 7's map comparison reports 3.8 cm RMS over the matched cells for
this map (`projects/p07_build-a-map/results/analyze_output.txt`), so a few centimetres of the 4.4 to 4.6 cm AMCL RMSE on this map can be the fit, not AMCL. The box is spawned with yaw 0
in the world, which in the map is turned by -0.59°; `box_clearance` treats it as axis-aligned, an error of at most
0.4 m × 0.0103 = 4 mm. On a real robot there is no ground truth to fit the map to; the map frame is wherever mapping started,
and the transform to anything else (a building plan, GPS, a previous session) has to be estimated and carries uncertainty
that ends up in every waypoint.

### What the safety node costs in delay

The safety node is a sample-and-hold: `on_cmd` stores the newest Nav2 command, a 20 Hz timer publishes it. Picture a
conveyor that only leaves the station on the tick: a parcel that arrives just after a departure waits almost a full period.

Let the output timer tick at $t_k = k\Delta$, $\Delta = 1/f = 0.05$ s, and let the newest input before tick $k$ have arrived
at $s$. Its age when it leaves is $a = t_k - s$. The first model I wrote down assumed that Nav2 also publishes every
$\Delta$ and that the phase between the two timers wanders, so that $s$ is anywhere in the period before $t_k$ with equal
probability and $a$ is uniform on $[0, \Delta)$:

$$E[a] = \int_0^\Delta \frac{a}{\Delta}\,da = \frac{\Delta}{2} = 25\ \text{ms}, \qquad a_{95} = 0.95\,\Delta = 47.5\ \text{ms}.$$

`hold_age` measures the age on the recorded messages: for every non-zero `/cmd_vel` message, the time since the newest
`/nav/cmd_vel` message, both on the simulated clock of my recording node. The uniform model does not fit the data, and
finding out why took two measurements.

The first is the clock itself. Gazebo publishes `/clock` at 200 Hz of simulated time: in a 35 s probe during `delay_000` all
6624 steps of the stamp were exactly 5.0 ms, arriving at 189 Hz of wall-clock time at a real-time factor of 0.946. A node on
simulated time sees time advance only in those steps, so every time `mission.py` records, and every age, is a multiple of
5 ms (in `patrol_1` the 3089 ages took 12 distinct values, 0 to 65 ms). Medians and 95th percentiles therefore move in
5 ms steps; read them as ±5 ms. The same grid decides how to draw the histogram: put the bin edges halfway between grid
values (-2.5 to 2.5 ms, 2.5 to 7.5 ms, and so on). With edges on the multiples of 5 ms, a value stored as 19.99999 ms falls
into one bin and 20.00001 ms into the next, and the histogram grows a comb that is not in the data. My first version of
`plot.py` used 2.5 ms bins and showed exactly that comb.

The second is that Nav2's `velocity_smoother` does not tick on simulated time, although its `use_sim_time` is true. In the
same probe its output, `/nav/cmd_vel`, arrived at 19.8 Hz of wall-clock time and 20.9 Hz of simulated time, while the safety
node's `/cmd_vel` arrived at 20.0 Hz of simulated time and 19.0 Hz of wall-clock time. The smoother keeps a 20 Hz wall-clock
period, so in simulated time its gaps are about $50\ \text{ms} \times$ the real-time factor: 47.8 ms in `delay_000`, 46.3 ms
in `patrol_1`, 35.2 ms in `patrol_arena`, which ran at a real-time factor of 0.70. A shorter gap means a fresher command.

So the general question is: if inputs arrive with gaps $G$ of any distribution, mean $\mu$, how old is the newest one at a
tick that falls at a random moment? A tick is more likely to land in a long gap than a short one, in proportion to the
gap's length: a gap of length $g$ catches it with probability density $g f(g)/\mu$. Inside that gap the age is uniform on
$[0, g)$, with density $1/g$. Adding over every gap longer than $a$:

$$f_A(a) = \int_a^\infty \frac{g f(g)}{\mu}\cdot\frac{1}{g}\,dg = \frac{P(G > a)}{\mu}, \qquad
E[A] = \int_0^\infty a\,\frac{P(G>a)}{\mu}\,da = \frac{E[G^2]}{2\mu}.$$

The last step integrates by parts ($\int_0^\infty a\,P(G>a)\,da = E[G^2]/2$). Units: s²/s = s. On the 5 ms grid ($h$) the
same argument gives $P(A = kh) = P(G > kh)\,h/\mu$ and $E[A] = E[G^2]/(2\mu) - h/2$; that is `age_pmf` in
`mission_logic.py`. Two checks: if every gap is $\Delta$, $P(G > a) = 1$ for $a < \Delta$, the age is uniform again, and the
mean is $\Delta/2 - h/2 = 22.5$ ms on the grid. If every gap is 35 ms, the ages are 0 to 30 ms and the mean is 15 ms (both
are unit tests). This is the "inspection paradox" of renewal theory: the bus you wait for comes from a longer-than-average
gap.

`plot.py ages` tests both models on each run. Chi-square compares the counts $O_i$ in each 5 ms bin with the counts $E_i$ a
model predicts, $\chi^2 = \sum_i (O_i - E_i)^2/E_i$, and has (number of bins − 1) degrees of freedom when nothing is fitted
to the counts: the total is shared, so the last bin follows from the others. The two tests use different bins. The uniform
test has 10 bins, 0 to 45 ms, each expecting a tenth of the ages below 50 ms; it leaves out the ages of 50 ms and more (24 of
the 3089 in `patrol_1`), so it has 9 degrees of freedom and its 95 % point is 16.9. The renewal test (`age_test` in
`plot.py`) has 11 bins, the same ten plus one for 50 ms and more, so 10 degrees of freedom and a 95 % point of 18.3 (`plot.py
ages` prints `(10 dof)`); its expected counts $E_i$ come from the gaps between Nav2's commands measured in the same run, with
`age_pmf`, and a bin expecting fewer than 5 would be dropped with its degree of freedom (none was in these four runs). To
recompute a p-value by hand, take the observed and expected lists `plot.py ages` prints and
`scipy.stats.chi2.sf(chi2, dof)`. I did it for `patrol_1`: the uniform test gives 79.7 and p 1.8e-13 again; the renewal test
gives 39.4 and p 2.1e-5 from the printed expected counts, which are rounded to whole numbers, against 39.1 and 2.4e-5 from the
unrounded ones.

```bash
python3 projects/p10_autonomous-patrol/plot.py ages patrol_1 patrol_2 patrol_arena delay_000
```

| Run | Ages | Nav2 gap mean (ms) | Mean age, measured / renewal model (ms) | Median / 95 % (ms) | Uniform: χ² (p) | Renewal: χ² (p) |
|---|---|---|---|---|---|---|
| patrol_1 | 3089 | 46.3 | 21.4 / 21.5 | 20 / 45 | 79.7 (2e-13) | 39.1 (2e-5) |
| patrol_2 | 2919 | 43.9 | 19.9 / 20.2 | 20 / 40 | 176.7 (2e-33) | 12.6 (0.24) |
| patrol_arena | 2631 | 35.2 | 15.2 / 16.8 | 15 / 35 | 751.1 (7e-156) | 82.9 (1e-13) |
| delay_000 | 886 | 47.8 | 20.9 / 21.9 | 25 / 45 | 156.3 (4e-29) | 143.1 (1e-25) |

The uniform model fails in every run. The renewal model predicts the mean to within 1.6 ms in all four, and the shape in
one (`patrol_2`). What it still misses, I think, is that the two timers are not independent: when the real-time factor is
near 1 the smoother's period in simulated time is near 50 ms, the phase between the timers drifts slowly, and a run spends
long stretches at one age (in `patrol_1` the age stayed at 20 ms for 44 ticks in a row, 2.2 s, and runs of 30 or more equal ages occurred six times). The 45 s run
`delay_000` shows it most: its histogram has two humps, at 0 and at 25 ms. The left panel of the figure below shows
`patrol_1`, with both models.

For the rest of this section the shape does not matter. The age is bounded: below one smoother gap plus transport, 65 ms in
the worst of my runs; median 15 to 25 ms depending on the real-time factor, 95th percentile 35 to 45 ms.

Is 25 ms a problem? Nav2's controller here is Regulated Pure Pursuit, so look at pure pursuit's own loop. Picture a dog
on a lead that always walks towards a point a fixed distance ahead on the path: the further ahead the point, the gentler
the turns.

Take a straight path along $x$, a robot at lateral error $e$ (to the left of the path, positive) with heading error
$\psi$, walking at constant speed $v$, and the lookahead point on the path at distance $L$ ahead of the robot. Assume small
angles and $e \ll L$.

The lookahead point in the robot's frame. In the path frame the robot is at $(x_r, e)$ and the lookahead point at
$(x_r + \sqrt{L^2 - e^2},\ 0) \approx (x_r + L,\ 0)$. Subtract the robot's position, $d = (L, -e)$, then rotate by $-\psi$
into the robot's frame:

$$\begin{pmatrix}x_L\\ y_L\end{pmatrix} = \begin{pmatrix}\cos\psi & \sin\psi\\ -\sin\psi & \cos\psi\end{pmatrix}
\begin{pmatrix}L\\ -e\end{pmatrix} = \begin{pmatrix}L\cos\psi - e\sin\psi\\ -L\sin\psi - e\cos\psi\end{pmatrix}
\approx \begin{pmatrix}L\\ -(e + L\psi)\end{pmatrix},$$

using $\sin\psi \approx \psi$, $\cos\psi \approx 1$ and dropping the product $e\psi$. A robot left of the path ($e > 0$)
or pointing left ($\psi > 0$) sees the point to its right ($y_L < 0$).

The arc through it. Pure pursuit drives the circle that leaves the robot along its heading (the $x$ axis of its frame) and
passes through the lookahead point. Such a circle has its centre on the robot's $y$ axis, at $(0, R)$. The point lies on it:

$$x_L^2 + (y_L - R)^2 = R^2 \;\Rightarrow\; x_L^2 + y_L^2 = 2R\,y_L \;\Rightarrow\; L^2 = 2R\,y_L
\;\Rightarrow\; \kappa = \frac{1}{R} = \frac{2y_L}{L^2},$$

because the point is at distance $L$ from the robot, $x_L^2 + y_L^2 = L^2$. The curvature is in 1/m and its sign follows
$y_L$: positive turns left. At walking speed $v$ the yaw rate is $\dot\psi = v\kappa$, so

$$\dot\psi = v\kappa = -\frac{2v}{L^2}(e + L\psi), \qquad \dot e = v\sin\psi \approx v\psi .$$

Differentiate $\dot e$ once and substitute: $\ddot e = v\dot\psi = -\frac{2v^2}{L^2}e - \frac{2v}{L}\dot e$. With
$a \equiv v/L$ (units 1/s) the characteristic equation is

$$s^2 + 2a\,s + 2a^2 = 0 \quad\Rightarrow\quad \omega_n = \sqrt{2}\,a,\qquad \zeta = \frac{2a}{2\omega_n} = \frac{1}{\sqrt 2}\approx 0.71 ,$$

the same damping at every speed. To see how much delay the loop tolerates, open it at the steering command. The plant from
yaw rate $\omega$ to $e$ is $v/s^2$; the controller is $\omega = -(2v/L^2)e - (2/L)\dot e$ (a PD law, using
$\psi = \dot e / v$). The open-loop gain is

$$G(s) = \frac{2a^2 + 2a\,s}{s^2}, \qquad |G(j\omega)| = \frac{2a\sqrt{a^2 + \omega^2}}{\omega^2}.$$

Setting $|G| = 1$ gives $\omega^4 - 4a^2\omega^2 - 4a^4 = 0$, so $\omega_c^2 = (2 + 2\sqrt2)\,a^2$ and
$\omega_c = 2.197\,a$. The phase of $G$ at $\omega_c$ is $\arctan(\omega_c/a) - 180°$, so the phase margin is
$\arctan(2.197) = 65.5°$. A pure delay $\tau$ removes $\omega_c\tau$ of phase, so the loop goes unstable at the delay margin

$$\tau_{\max} = \frac{65.5° \cdot \pi/180}{\omega_c} = \frac{1.143}{2.197\,a} = 0.520\,\frac{L}{v}.$$

Worked numbers for this stack (`config/nav2_params.yaml`): `desired_linear_vel` 0.25 m/s, velocity-scaled lookahead
$L = v \cdot$ `lookahead_time` $= 0.25 \times 1.5 = 0.375$ m (inside the 0.3 to 0.9 m limits). Then $a = 0.667$ s⁻¹,
$\omega_c = 1.47$ rad/s and $\tau_{\max} = 0.78$ s. The safety node's 95th-percentile 45 ms takes $1.47 \times 0.045 = 0.066$ rad,
3.8° of the 65.5°. CHAMP is the larger delay in the loop: project 2 measured 0.35 to 0.39 s from a zero command to a standing
robot, about half of the 0.78 s margin.

A detail of the velocity-scaled lookahead: since $L = v\,t_{la}$, $a = v/L = 1/t_{la}$ and $\tau_{\max} = 0.520\,t_{la}$,
whatever the speed, as long as $L$ stays between its limits (here for 0.2 to 0.6 m/s). Below 0.2 m/s $L$ stays at 0.3 m,
$a$ falls with $v$ and the margin grows. Lengthening `lookahead_time` buys margin and costs corner cutting.

The margin says where the loop stops being stable, not how it degrades on the way. `mission_logic.pursuit_pole` solves the
loop with the delay in it, $s^2 + (2as + 2a^2)e^{-s\tau} = 0$, for the slowest pole. At $a = 0.667$ s⁻¹:

| Total delay τ (s) | 0 | 0.2 | 0.4 | 0.5 | 0.6 | 0.7 | 0.8 |
|---|---|---|---|---|---|---|---|
| Damping ratio ζ | 0.71 | 0.71 | 0.60 | 0.37 | 0.20 | 0.08 | -0.02 |
| Oscillation period (s) | 9.4 | 7.9 | 4.8 | 4.0 | 3.9 | 4.1 | 4.3 |

Up to about 0.3 s a delay costs almost nothing; between 0.4 and 0.8 s the damping collapses and a weave with a period near
4 s appears. Try this 4 adds a known delay in front of the safety node and measures it: at 445 ms of chain lag the yaw rate
sent to CHAMP had a 3.2 s weave on top of the gait's 0.5 s sway, at 635 ms a 4.4 s weave, and at 840 ms a 5.3 s weave that
swung between about -0.3 and +0.3 rad/s, and the robot did not finish leg 0 in 45 s. It did not diverge: the yaw rate
flattened at about ±0.3 rad/s (I did not track down which of Regulated Pure Pursuit's limits sets that level), and Nav2
replans about once per second from where the robot is, which keeps the lateral error to the plan it is following small
(1.7 cm RMS without delay, 3.2 cm at 840 ms). A real robot weaving at ±0.3 rad/s on a corridor would still be a fault.

![Left: yaw rate sent to CHAMP on leg 0 for five runs with 30, 240, 445, 635 and 840 ms of lag between Nav2 and CHAMP; the trace changes from a fast small sway to a slow square-topped weave of about 5 s period. Right: the yaw-rate RMS grows from 0.09 to 0.24 rad/s and the lateral error to the followed plan from 1.7 to 3.2 cm as the lag grows](figures/delay.png)

*`python3 projects/p10_autonomous-patrol/plot.py delay delay.png delay_000 delay_020 delay_040 delay_060 delay_080`.*

Expert notes. The model assumes constant speed, small angles and a robot that turns exactly at the commanded rate. Regulated
Pure Pursuit slows down on tight curves and turns on the spot when the heading error is above 0.6 rad, and CHAMP's gait adds a
lag and a sway at the step frequency (the 0.5 s ripple in the yaw rate without delay), so the measured weave appeared at a
smaller added delay than 0.78 s: by my reading, CHAMP's own response is the rest of the loop's delay. The estimate also sits
in the loop. AMCL updates after 0.05 m or 0.1 rad of motion (`update_min_d`, `update_min_a`) and post-dates the map → odom
transform it publishes by its `transform_tolerance`, 1.0 s (`nav2_params.yaml` line 33), so that other nodes can use it until
the next update; the controller accepts a transform up to its own `transform_tolerance`, 0.2 s, old (line 139). On hardware
the network between the computer and the robot adds its own delay and, worse, jitter, which is why a dead-man belongs as close
to the motors as possible.

### What the safety node changes in a stop

Picture the dead-man as a stopwatch that restarts with every command: when it runs out, the node brakes at its own
deceleration, not at whatever Nav2 had in mind.

With the last command at $t = 0$ and speed $v_0$, the output stays at $v_0$ for the timeout $T$, then falls at $a_{\max}$:

$$v(t) = \begin{cases} v_0 & 0 \le t < T\\ v_0 - a_{\max}(t - T) & T \le t \le T + v_0/a_{\max}\end{cases}
\qquad\Rightarrow\qquad t_0 = T + \frac{v_0}{a_{\max}},\quad d_0 = \int_0^{t_0} v\,dt = v_0T + \frac{v_0^2}{2a_{\max}} .$$

Units: s + (m/s)/(m/s²) = s, and m/s · s + (m/s)²/(m/s²) = m. This is `ramp_stop` in `mission_logic.py`. For the frozen
smoother, $v_0 = 0.25$ m/s (Nav2's desired speed; both ends of the chain read 0.25 at the pause), $T = 0.6$ s,
$a_{\max} = 0.5$ m/s²: $t_0 = 0.6 + 0.5 = 1.1$ s and $d_0 = 0.15 + 0.0625 = 0.21$ m. CHAMP then needs its own 0.35 to 0.39 s and
0.035 to 0.041 m (project 2), which puts the true standstill near 1.5 s and 0.25 m.

Measured in `freeze_safety` (middle panel below): the zero left the safety node 1.08 s after the last Nav2 command, and the
robot was standing (true speed below 0.02 m/s over a 0.5 s window, project 2's criterion) after 1.18 s, having walked 0.23 m.
The zero came on time. The tick explains the 0.02 s: the node notices the timeout on the first tick after 0.6 s and already
takes the first 0.025 m/s step on that tick, so the zero follows 9 ticks later, between 1.05 and 1.10 s. The standstill came
0.3 s earlier than "command time plus CHAMP's delay", as in project 2: CHAMP walks slower than commanded at low speed, so the
robot drops below 0.02 m/s before the command reaches zero.

The repeat, `freeze_safety_2`, sent the zero after 1.07 s and stood after 1.42 s, having walked 0.259 m. The command side
repeated to within one tick; the robot side moved by 0.24 s between two identical runs, and this time came close to
"command time plus CHAMP's delay". Two runs are not enough to say which is typical. What they do show is where to look for
variation: the safety node's output is deterministic up to its tick, and the spread comes from the legs (my guess, which I did not
test: where in its gait cycle CHAMP receives the ramp).

Without the safety node (`freeze_direct`) CHAMP walked on at its last command for the whole pause. Predicted:
0.25 m/s × 2.5 s = 0.625 m; measured 0.624 m, and no standstill (right panel). The repeat walked 0.595 m in a 2.52 s
pause, 5 % short of the prediction.

The ramp also works in the other direction, and this I had not planned for. When `velocity_smoother` resumed, it published
0.25 m/s at once: it runs open loop (`feedback: OPEN_LOOP`) and still held its last output, although the robot was standing.
The blue `/cmd_vel` line in the middle panel climbs from 0 to 0.25 m/s in 0.5 s instead: the safety node turned a step into a
ramp. Without it, CHAMP received the step.

![Left: histogram of how old each Nav2 command was when the safety node passed it on, in 5 ms bins centred on the clock's grid values from 0 to 45 ms plus a last bin for 50 ms and more; the counts lie between about 300 and 400 up to 25 ms and fall to 220 at 45 ms; the flat uniform line misses them and the renewal model built from Nav2's gaps follows them more closely. Middle: Nav2's command, the safety node's output and the true speed around the pause; the output ramps to zero 1.08 s after the last Nav2 command and the robot stands after 1.18 s. Right: true speed in the three pause runs; with the safety node the speed falls to zero near 1.2 to 1.3 s, without it the robot keeps walking at about 0.25 m/s through the pause](figures/chain.png)

*`python3 projects/p10_autonomous-patrol/plot.py chain chain.png patrol_1 freeze_safety freeze_direct freeze_amax08`. Times
are simulated seconds after the last Nav2 command my recorder received.*

The symmetric limit has a cost in normal driving too: Nav2's smoother may brake at 0.8 m/s² (`max_decel`), the safety node
only at 0.5. A stop from 0.25 m/s that Nav2 asks for takes $0.25/0.5 = 0.5$ s and $0.25^2/(2 \cdot 0.5) = 0.063$ m through the
safety node, instead of 0.31 s and 0.039 m. On this mission 2.4 cm more is harmless; next to a person it is the wrong
direction. Real safety layers therefore brake harder than they accelerate (Try this 2).

### The patrol loop

The loop is project 8's, run in the map frame, with the fault injection added. `mission.py` reuses project 8's helpers
(`patrol_logic` for the waypoints, the box placement and the plan scoring; `call`, `pose` and `yaw_tolerance` from
`patrol.py`) and project 2's `stop_time`:

```python
goals = [pose(nav, *ml.to_map(T, *w)) for w in pl.WAYPOINTS]
nav.followWaypoints(goals)
try:
    while not nav.isTaskComplete():
        fb, (t, *g) = nav.getFeedback(), log.gt[-1]
        x, y, _ = ml.to_map(T, *g)                                          # robot in the map frame, like the plans
        ...
        if smoother and not freeze and t - t0 > a.freeze:
            os.kill(smoother, signal.SIGSTOP); ...
            while log.now() - freeze['t'] < FREEZE_S and time.time() - w0 < FREEZE_WALL_MAX:
                time.sleep(0.02)
            os.kill(smoother, signal.SIGCONT); ...
except KeyboardInterrupt:                          # Ctrl-C: a goal left active keeps Nav2 driving after this script exits
    nav.cancelTask(); nav.warn('interrupted, patrol cancelled')
finally:
    if freeze and 't_resume' not in freeze:
        os.kill(freeze['pid'], signal.SIGCONT)
```

Three details matter. The `except` cancels the goal: Nav2 is a server, and a goal outlives the script that sent it, so a
Ctrl-C without a cancel leaves the robot walking the patrol. The `finally` resumes the paused process whatever happens, or
Nav2 stays frozen. And the pause is measured in simulated seconds but capped at 3.5 s of wall time: Nav2's lifecycle managers
exchange heartbeats ("bonds") with their nodes and treat a node that has been silent for `bond_timeout` as dead and take
the stack down; Nav2's configuration guide gives 4.0 s as the default, and `nav2_params.yaml` does not change it. I kept below that and did not test what happens above it.

`pid_of` finds the smoother by reading `/proc/<pid>/cmdline` and `/proc/<pid>/environ`, and takes only a process with the same
`ROS_DOMAIN_ID`; on a machine with two stacks a pause by name would hit the other one too.

The time of a patrol is set mainly by the route. Leg 2, from waypoint 1 back to waypoint 2, can go through the gap between the
brick box and the pallet or round the pallet along the south wall (project 8). The true track went round the south side in
five of the eight runs in "Results", `patrol_1`, `patrol_2`, `freeze_amax08`, `freeze_safety_2` and `freeze_direct_2` (leg 2:
63.7, 51.3, 52.9, 56.8, 52.2 s), and through the gap in the other three, `freeze_safety`, `patrol_arena` and `freeze_direct` (36.7 to 38.0 s).
Over the whole patrol the mean speed was 0.19 m/s in `patrol_1` (30.2 m in 157.1 s) against the 0.25 m/s that Regulated
Pure Pursuit asks for on a straight: it slows on curves tighter than 0.9 m radius and turns on the spot when the path turns
by more than 0.6 rad.

## Results

All runs: fresh stack from `scripts/up.sh` per run, robot starting on A, box on the way up the east side, yaw tolerance π,
started with `run_patrol.sh`. Real-time factor from the bag's wall-clock length and its simulated length: 0.88 to 0.93, except
`freeze_safety` (0.73) and `patrol_arena` (0.70), which ran while I rendered a dashboard. `freeze_safety_2` and
`freeze_direct_2` are repeats I ran later with the fixed `zero_out_after_s` (real-time factor 0.93 and 0.98, from the wall-clock
stamps of their mission logs). Times are simulated seconds.

```bash
python3 projects/p10_autonomous-patrol/plot.py table patrol_1 patrol_2 freeze_safety freeze_amax08 patrol_arena freeze_direct freeze_safety_2 freeze_direct_2
```

| Run | Map | Result | Missed | Time (s) | Legs 0-3 (s) | Walked (m) | End error (m) | AMCL RMSE / max (m) | AMCL RMSE, no frame fix (m) | Replan after (s) | Robot clearance to box (m) | Odometry ATE / RPE 1 m (bag) | Command age median / 95 % (ms) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| patrol_1 | arena_slam.yaml | SUCCEEDED | [] | 157.1 | 36.4, 35.5, 63.7, 21.5 | 30.2 | 0.23 | 0.046 / 0.085 | 5.642 | 0.4 | 0.72 | 3.8 cm / 2.28 % | 20.0 / 45.0 |
| patrol_2 | arena_slam.yaml | SUCCEEDED | [] | 148.6 | 36.5, 39.5, 51.3, 21.3 | 29.82 | 0.22 | 0.044 / 0.107 | 5.646 | 0.9 | 0.71 | 6.4 cm / 2.81 % | 20.0 / 40.0 |
| freeze_safety | arena_slam.yaml | SUCCEEDED | [] | 133.5 | 38.3, 35.0, 36.7, 23.6 | 27.01 | 0.28 | 0.044 / 0.089 | 5.649 | 0.3 | 0.76 | 5.4 cm / 2.81 % | 15.0 / 40.0 |
| freeze_amax08 | arena_slam.yaml | SUCCEEDED | [] | 153.6 | 38.6, 40.6, 52.9, 21.5 | 30.29 | 0.26 | 0.046 / 0.107 | 5.641 | 0.9 | 0.73 | 6.5 cm / 3.2 % | 20.0 / 45.0 |
| patrol_arena | arena_fine.yaml | SUCCEEDED | [] | 134.0 | 36.1, 36.3, 37.6, 24.0 | 26.91 | 0.33 | 0.056 / 0.121 | 0.056 | 0.9 | 0.76 | 4.2 cm / 3.65 % | 15.0 / 35.0 |
| freeze_direct | arena_xfine.yaml | SUCCEEDED | [] | 140.5 | 36.6, 40.7, 38.0, 25.3 | 27.32 | 0.3 | 0.056 / 0.098 | 0.056 | 0.5 | 0.75 | 2.1 cm / 2.12 % | 0.0 / 0.0 |
| freeze_safety_2 | arena_slam.yaml | SUCCEEDED | [] | 155.9 | 38.6, 39.3, 56.8, 21.2 | 30.41 | 0.25 | 0.045 / 0.098 | 5.642 | 1.0 | 0.72 | 5.0 cm / 2.72 % | 20.0 / 45.0 |
| freeze_direct_2 | arena_xfine.yaml | SUCCEEDED | [] | 144.1 | 36.1, 35.5, 52.2, 20.3 | 29.4 | 0.3 | 0.06 / 0.109 | 0.06 | 0.6 | 0.75 | 2.8 cm / 2.24 % | 0.0 / 0.0 |

"End error" is the true distance from A at the end; Nav2 stops once its own estimate is inside the 0.25 m goal tolerance,
so values near 0.25 m are the tolerance plus localisation error. "Replan after" is the time from the box's spawn to the first
plan that keeps the 0.33 m robot radius off it; "robot clearance" is the true body centre's closest distance to the box's
faces, so the body (radius 0.33 m) cleared the box by 0.38 to 0.43 m. In the two `freeze_direct` runs Nav2 drives `/cmd_vel` itself, so the
command age is 0 by construction. Its map is `arena_xfine.yaml` because the default map of `nav.launch.py` changed between my
runs ("If it goes wrong").

The pauses, from `results/freeze_*.json`:

| Run | Safety node a_max (m/s²) | Pause (s) | Predicted zero output, $T + v_0/a$ (s) | Zero output after (s) | Standstill after (s) | Walked from the last command (m) | Predicted $v_0T + v_0^2/2a$ (m) |
|---|---|---|---|---|---|---|---|
| freeze_safety | 0.5 | 2.29 | 1.10 | 1.08 | 1.18 | 0.230 | 0.212 |
| freeze_amax08 | 0.8 | 2.52 | 0.91 | 0.95 | 1.29 | 0.249 | 0.189 |
| freeze_direct | none | 2.51 | never | never (`null`) | none during the pause | 0.624 | 0.625 ($v_0 \times$ pause) |
| freeze_safety_2 | 0.5 | 2.52 | 1.10 | 1.07 | 1.42 | 0.259 | 0.212 |
| freeze_direct_2 | none | 2.52 | never | never (`null`) | none during the pause | 0.595 | 0.629 ($v_0 \times$ pause) |

![Three top-down views of the arena with the four numbered waypoints: patrol_1 and freeze_safety on project 7's map, patrol_arena on the arena map. Ground truth grey, odometry blue, AMCL violet, the box hatched with the plan before and after it in amber; in freeze_safety a red square marks where velocity_smoother was paused on the south leg](figures/patrol.png)

*`python3 projects/p10_autonomous-patrol/plot.py patrol patrol.png patrol_1 freeze_safety patrol_arena`. AMCL is drawn in
the world frame after the transform; on project 7's map it lies on the true track.*

What the numbers say, and what they do not:

- All eight patrols reached all four waypoints and went round the box; the first clear plan came 0.3 to 1.0 s after the
  spawn, within the 1.3 s worst case derived in project 8.
- AMCL on project 7's map (4.4 to 4.6 cm RMSE, five runs) was no worse than on the arena's drawn maps (5.6 to 6.0 cm, three
  runs). Eight runs cannot rank the maps; they show that a map you built yourself is good enough to localise on in this arena.
- The odometry's final error was 21.0, 32.9 and 34.0 cm in the first three runs whose leg 2 went the south way, and 3.0 to
  8.2 cm in the three that went through the gap; the final heading error was -2.8° to -4.5° against -1.4° to +0.2°
  (`results/*_bag.json`, `odom_final_err_cm`, `odom_yaw_final_deg`). The south route is about 3 m longer and has more
  turning, and heading error times distance walked becomes position error. The two repeats I ran later both went south:
  `freeze_safety_2` fits the pattern (24.7 cm, -4.14°), `freeze_direct_2` does not (9.4 cm, -1.31°, inside the gap runs'
  heading range). So the route explains part of the spread at most; it is a hypothesis from eight runs, not a finding. The test that would refute it: force the route (put a waypoint in the gap, or one
  on the south wall) for five runs each and compare the final heading error; if it does not differ, the route is not the cause.
  AMCL does not care: it corrects the drift against the map.
- Raising the safety node's deceleration to 0.8 m/s² brought the zero output 0.13 s earlier, as predicted, but in this single
  run the robot stood 0.11 s later and 0.019 m further than with 0.5. Project 2's four identical stops spread over 0.15 s, so
  one run each cannot separate the two; the command-side number agrees with the formula, the robot-side number needs repeats.

## Try this

1. Run the patrol on project 7's map with the frame transform switched off, and predict what happens first. This one-liner
   sets the `arena_slam.yaml` entry of `MAP_POSES` to (0, 0, 0) in memory and runs `mission.py` with it, so no file changes
   (start the chain as in step 2 first; `--limit 90` cancels after 90 simulated seconds):

   ```bash
   python3 -c "import sys, runpy; sys.path.insert(0, 'projects/p10_autonomous-patrol'); import mission_logic as m; m.MAP_POSES['arena_slam.yaml'] = (0.0, 0.0, 0.0); sys.argv = ['mission.py', 'my_no_frame_fix', '--limit', '90']; runpy.run_path('projects/p10_autonomous-patrol/mission.py', run_name='__main__')"
   ```

   Answer, from my run (`results/try1_no_frame_fix.json`, `logs/try1_no_frame_fix.*.log`). I expected `localise` to fail;
   it did not. The JSON said `"localised": true`, `"result": "SUCCEEDED"`, `"missed_waypoints": [0, 1, 2, 3]`, `"plans": 0`,
   `path_m` 4.36 in 80.8 s and `amcl_rmse_m` 1.826.

   - `localise()` passes because it only checks that `/amcl_pose` echoes the pose it was just given. It gave AMCL the robot's
     world coordinates, (-4.5, -3.5), as if they were map coordinates, and AMCL accepted them. On the map that point is 5.7 m
     from where the robot stands (the robot is at about (0, 0) in project 7's map), but nothing in the check compares the
     pose with the scan.
   - Every goal was read in the map frame too, so waypoint 0, (4.0, -3.8), lay at world (-0.46, -7.27), 2.3 m outside the
     south wall (`python3 -c "import sys; sys.path.insert(0, 'projects/p10_autonomous-patrol'); import mission_logic as m; print(m.to_world(m.MAP_POSES['arena_slam.yaml'], 4.0, -3.8))"`
     with the transform in place). The planner logged `failed to create plan with tolerance 0.30` 56 times, so no plan was
     ever published (`"plans": 0`). The waypoint follower skipped each waypoint after its recoveries and then reported
     `SUCCEEDED` with all four missed, as project 8 showed it does.
   - The robot never left A by more than about 0.6 m. Its 4.36 m were recoveries: `behavior_server` ran spin, back-up and
     wait 6 times each. Spin asked for 1.0 rad/s, the safety node passed on 0.5 rad/s (`wz_max_in` 1.0, `wz_max_out` 0.5),
     and the forward speed never exceeded the back-up's 0.05 m/s.
   - AMCL did not stay on its wrong pose. Compared with the true position in the map frame, it was 5.70 m off at the start
     and 3.17 m off after 80 s: the scan kept pulling the particles towards where the walls fit, but 80 s was not enough.
     `amcl_rmse_m` (1.83 m) measures the same drift from the other side, because with the transform switched off it compares
     AMCL with the world coordinates it was seeded with. Expect a different value in your run: it depends on how far the
     filter drifts in the time allowed.

   The lesson for step 4: `"localised": true` cannot detect a wrong frame; `"missed_waypoints"`, `"plans"` and AMCL against
   the truth (or, on a real robot, the scan against the map) can.
2. Give the safety node a deceleration limit equal to Nav2's and predict the commanded stop of the pause test:
   `LAUNCH_ARGS="a_max:=[0.8,0.5,1.0]" projects/p10_autonomous-patrol/run_patrol.sh my_amax08 "" --freeze 20`.
   Answer: $t_0 = 0.6 + 0.25/0.8 = 0.91$ s and $d_0 = 0.15 + 0.25^2/1.6 = 0.19$ m to the zero output; my run (`freeze_amax08`)
   sent the zero after 0.95 s, within one 0.05 s tick of the prediction. Compare `standstill_after_s` with `freeze_safety`'s 1.18 s
   and with `freeze_safety_2`'s 1.42 s, and decide how many repeats you would need before you believe a difference. (The `predicted` field in the JSON always uses
   0.5 m/s²; compute the 0.8 value by hand.) A real safety layer would use separate acceleration and deceleration limits;
   adding that to `limiter.py` is a two-line change plus a unit test.
3. Compute the delay margin of pure pursuit at the shortest lookahead the parameters allow, $L = 0.3$ m, at 0.25 m/s, and say
   which link of the chain uses most of it.
   Answer: $a = v/L = 0.833$ s⁻¹, $\omega_c = 2.197 \times 0.833 = 1.83$ rad/s, $\tau_{\max} = 1.143/1.83 = 0.62$ s. The safety
   node's 45 ms (95th percentile) is 7 % of it; CHAMP's 0.35 to 0.39 s stop response is more than half. Check your algebra
   against `0.520 * L / v`.
4. Measure the delay margin instead of trusting it. `capstone.launch.py delay:=D` starts `delay_node.py`, which holds every
   Nav2 command for D simulated seconds before the safety node sees it (the safety node itself is unchanged). Run leg 0
   without the box for each delay, a fresh stack each time:

   ```bash
   for d in 0.0 0.2 0.4 0.6 0.8; do
     LAUNCH_ARGS="delay:=$d" projects/p10_autonomous-patrol/run_patrol.sh my_delay_${d/./} "" --no-box --limit 45
   done
   python3 projects/p10_autonomous-patrol/plot.py delay my_delay.png my_delay_00 my_delay_02 my_delay_04 my_delay_06 my_delay_08
   ```

   Predict first, from the table of damping ratios in "How the code works": at which delay does the yaw rate start to weave,
   and with what period? Then check `figures/my_delay.png`. Before trusting the result, check that the delay was applied:
   `plot.py delay` prints the chain's lag, found by shifting the yaw rate that reached CHAMP until it best matches Nav2's.
   `cmd.age_ms_median` in the JSON does not show the delay, because by the time a held command leaves, a newer one has
   always arrived; this took me a run to notice (`delay_020` printed a median age of 20 ms).

   Answer, from my runs `delay_000` to `delay_080` (`results/delay_*.json`):

   | Added delay (s) | Measured lag Nav2 to CHAMP (ms) | Yaw rate RMS (rad/s) | Strongest yaw-rate period (s) | Lateral error to the plan, RMS / max (cm) | Leg 0 (s) |
   |---|---|---|---|---|---|
   | 0 | 30 | 0.089 | 0.5 (gait sway) | 1.7 / 4.5 | 36.6 |
   | 0.2 | 240 | 0.096 | 2.6 | 1.9 / 5.5 | 36.2 |
   | 0.4 | 445 | 0.126 | 3.2 | 2.9 / 7.7 | 36.3 |
   | 0.6 | 635 | 0.185 | 4.4 | 2.9 / 8.0 | 38.7 |
   | 0.8 | 840 | 0.238 | 5.3 | 3.2 / 7.7 | not done in 45 s |

   The weave the model predicts was there: its period grew from 3 to 5 s, near the model's 3.9 to 4.8 s, and the yaw rate
   RMS grew 2.7 times. It came at a smaller added delay than the 0.78 s margin because CHAMP's response is part of the loop
   (my inference; I did not measure CHAMP's turning lag separately). Past the margin the loop did not blow up: the yaw rate
   flattened at about ±0.3 rad/s and the once-a-second replan from the robot's pose kept the lateral error to the followed
   plan near 3 cm. A path follower that weaves with constant amplitude is in a limit cycle; on a real robot, look for it as a
   slow square-topped yaw rate in a log, as in the 840 ms trace. One run per delay cannot say how repeatable the RMS values
   are; the trend across five delays is the result.

## If it goes wrong

| Symptom | Cause | Fix |
|---|---|---|
| `mission.py` exits at once: `/cmd_vel publishers ['cmd_safety', 'cmd_safety']` (my first run, `logs/fail_two_safety.mission.log`; the message has been made clearer since) | `scripts/stop.sh` stops the Nav2 nodes but neither `capstone.launch.py` nor the `safety_node.py` it started match its patterns. I had stopped the stack with it, and the old safety node was still running when the next capstone started a second one | stop with `projects/p10_autonomous-patrol/stop_capstone.sh`; `run_patrol.sh` calls it before it starts anything |
| `mission.py` exits: `.../maps/arena_xfine.yaml: unknown map frame` (`logs/fail_unknown_map.mission.log`) | between two of my runs the default map of `nav.launch.py` changed from `arena_fine.yaml` to `arena_xfine.yaml` (1.25 cm cells), and `mission.py` refuses a map whose pose in the world it does not know | if the new map is drawn from `make_arena.py` (its YAML has origin (-6.5, -5.5) like the others), add it to `MAP_POSES` with pose (0, 0, 0), as I did. Never add a SLAM map with (0, 0, 0) without fitting it first |
| `bag_metrics.py` says `amcl_rmse_cm` ≈ 564 and the dashboard draws the plan outside the arena | both tools assume the map frame is the world frame; on project 7's map it is 5.71 m and 0.59° away | expected on this map; read AMCL from `results/NAME.json` (`amcl_rmse_m`), and use an arena-map run for the dashboard video |
| `goal_error_m` is about 10.5 m although every waypoint was reached | `bag_metrics.py` measures the distance to marker B, the goal of chapter 3's mission; the patrol ends at A | use `final_error_m` from `results/NAME.json` |
| a `terminate called without an active exception` line after `mission.py` exits on a check | `sys.exit` from the main thread while the recording node's executor thread is still spinning | harmless; the message before it is the one that matters |
| `bag_metrics.py` fails with `IndexError` after a mission that stopped early | the bag holds a few seconds and no AMCL update | `run_patrol.sh` only scores the bag when `mission.py` succeeded; rerun the mission |
| the robot keeps walking the patrol after you press Ctrl-C in a terminal running another script | a Nav2 goal belongs to the server, not to the script; only `mission.py` cancels its goal on Ctrl-C | `ros2 action send_goal` cannot cancel another client's goal; stop Nav2 (`stop_capstone.sh`), and the safety node's dead-man stops the robot 0.6 s after Nav2 goes silent |

## What you can now do on your own

- Start, inspect and stop the simulated Go2 stack, and stop the robot with a zero twist ([project 1](../p01_first-steps/README.md)).
- Write a node in the command path with velocity limits and a dead-man, test its logic without ROS, and predict its stopping
  distance ([project 2](../p02_teleop-and-safety/README.md)).
- Drive shapes open loop and closed loop, and tell the two apart in the data ([project 3](../p03_move-in-shapes/README.md)).
- Write a go-to-pose controller and tune its gains ([project 4](../p04_go-to-pose/README.md)).
- Read the lidar scan and stop before an obstacle ([project 5](../p05_sense-and-stop/README.md)).
- Avoid obstacles without a map ([project 6](../p06_avoid-obstacles/README.md)).
- Build a map with SLAM, save it, score it and place it in the world ([project 7](../p07_build-a-map/README.md)).
- Send Nav2 goals and waypoint patrols from Python and check whether each waypoint was reached ([project 8](../p08_navigate-with-nav2/README.md)).
- Find a target in the camera image and walk to it ([project 9](../p09_see-and-reach/README.md)).
- Combine all of it into one mission on your own map, keep your safety node between the planner and the robot and prove it,
  record the run, score it with the right frame, render it, and break it on purpose to see that the safety layer works (this
  project).
