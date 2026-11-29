# 3. Install and first run

| | |
|---|---|
| Goal | The workspace built, the full stack running with every check passed, and one mission from A to B read and scored. |
| Time | 1.5 h. Chapters 2 and 3 together: 2 h. |
| Before you start | [Chapter 2](02-prerequisites.md) done: every package in its version check is installed, natively or in the dev container. The clone from [chapter 0](00-overview.md), task 1.1. |
| You will learn | what `setup.sh` changes in the upstream code; how `up.sh` decides the stack is ready; how to check rates in simulated time; how to read the result line of a mission and score the run against ground truth. |

## Task 1: Build the workspace

### 1.1 Run setup.sh

Objective: fetch the pinned upstream code, patch it and build everything.

Work in the clone you made in [chapter 0](00-overview.md), task 1.1. If you skipped that chapter, clone first with
`git clone https://github.com/Armanasq/go2-nav-sim.git` in the directory that should hold the repository.

```bash
cd go2-nav-sim
scripts/setup.sh
```

```
patch applied
plugins unpacked into overlay/
Starting >>> champ
...
Finished <<< champ_base [2min 1s]
Starting >>> champ_bringup
Finished <<< champ_bringup [3.28s]
Starting >>> go2_nav_sim
Finished <<< go2_nav_sim [1.67s]

Summary: 13 packages finished [2min 48s]
done. next:  source env.sh && scripts/up.sh
```

The build took 2 min 51 s of wall time on a 32-thread machine that was running other simulations at the same time; the download
of the upstream repository comes on top. `setup.sh` does three things:

1. Fetches [anujjain-dev/unitree-go2-ros2](https://github.com/anujjain-dev/unitree-go2-ros2) (Go2 description and CHAMP gait
   controller for Humble) at commit `fdac259` into `src/third_party/` and applies `patches/upstream.patch`.
2. Unpacks the Gazebo sensor plugins into `overlay/` if `/opt/ros/humble/lib/libgazebo_ros_camera.so` is missing. On a machine
   that has them, the second line of the output is absent.
3. Runs `colcon build --symlink-install`.

```bash
source env.sh
ros2 pkg prefix go2_nav_sim
```

Common mistakes: running `setup.sh` a second time prints `patch already applied`; that is expected. A build that stops with
`No module named 'em'` has a virtualenv on `PATH` ([chapter 2](02-prerequisites.md), task 3.2).

![Flowchart of setup.sh: fetch upstream, apply the patch, install sensor plugins into overlay if missing, colcon build](img/c00-03-setup-flow.png)

*`scripts/setup.sh` as a flowchart; the plugin branch runs only when `/opt/ros/humble/lib/libgazebo_ros_camera.so` is missing.*

Check: the last command prints `<repository>/install/go2_nav_sim`.

### 1.2 Read what the patch changes

Objective: know which upstream lines this stack depends on.

```bash
git -C src/third_party/unitree-go2-ros2 diff --stat
```

```
 champ/champ_bringup/launch/bringup.launch.py | 10 +++++++++-
 champ/champ_gazebo/launch/gazebo.launch.py   | 14 +++-----------
 2 files changed, 12 insertions(+), 12 deletions(-)
```

Upstream targets a teleoperation demo. Three things had to change for this stack:

- `champ_gazebo/launch/gazebo.launch.py` loaded controllers with `ros2 control load_controller`. That command comes from
  `ros2controlcli`, which is often not installed, and without it the legs never receive commands. The patch uses the
  `controller_manager` spawner instead.
- The same file started a `contact_sensor` node that used over 200% of a core for a feature that is switched off. Removed.
- `champ_bringup/launch/bringup.launch.py` gets a `gt_odom` argument that disables CHAMP's leg-odometry EKF, so another source can
  own the `odom` transform.

![Before and after the patch for each of the three changes](img/c00-03-patch.png)

*The three changes in `patches/upstream.patch`, upstream behaviour on the left.*

Check: two files changed, both launch files.

## Task 2: Start the stack and check it

### 2.1 Run up.sh

Objective: start simulator, estimation and navigation in order, each only after the previous one is ready.

```bash
source env.sh
scripts/up.sh
```

```
stack: ROS_DOMAIN_ID=42 GAZEBO_MASTER_URI=http://localhost:11345
stack up
```

It printed `stack up` after 40 s here. `up.sh` starts three launch files and waits for each:

| Step | Launch file | Provides |
|---|---|---|
| 1 | `sim.launch.py` | Gazebo arena, Go2 with CHAMP, lidar, RGB-D camera, IMU, ground-truth pose |
| 2 | `estimation.launch.py` | `/scan`, lidar odometry, EKF, the `odom` to `base_footprint` transform |
| 3 | `nav.launch.py` | Nav2, AMCL on the arena map, a passive `slam_toolbox` |

The first readiness check runs `gz stats -w arena -d 1`; `-w arena` names the world, because without it `gz stats` reads the
first world the Gazebo master lists. Run the check yourself:

```bash
gz stats -w arena -d 2
```

It prints a line every 0.2 s. The last line:

```
Factor[0.76] SimTime[258.62] RealTime[348.07] Paused[F]
```

`Factor` is the real-time factor; 0.76 means one simulated second took 1.3 s. If `up.sh` stops with
`TIMEOUT waiting for: gazebo` while this command prints `Factor` lines, the machine is too busy to answer within the 5 s
timeout of the check; the troubleshooting table of [p01](../projects/p01_first-steps/README.md) has the way around it.

![Sequence of up.sh: each launch file followed by the readiness check that must pass before the next starts](img/c00-03-up-sequence.png)

*The readiness checks in `scripts/up.sh`. Each check is retried the number of times shown, 2 s apart; only the Nav2 step is restarted on failure.*

Check: the last line is `stack up`. The launch output is in `logs/up_sim.log`, `logs/up_est.log` and `logs/up_nav.log`.

### 2.2 Check the sensor rates

Objective: confirm each sensor publishes at its configured rate.

```bash
ros2 topic hz -s /lidar/points
ros2 topic hz -s /imu/data
ros2 topic hz -s /scan
ros2 topic hz -s /odom
```

Stop each with Ctrl-C after a few lines. The last line of each:

```
average rate: 10.027
average rate: 97.925
average rate: 9.984
average rate: 50.000
```

Common mistakes: without `-s`, `ros2 topic hz` measures in wall-clock time, so every rate is multiplied by the real-time factor.
At a factor of about 0.58 the lidar showed 5.99 Hz instead of 10.03 Hz. Every rate and time in this course is in simulated time.

![Left: configured and measured rate of each topic on a log axis. Right: the lidar rate measured with and without -s](img/c00-03-sensor-rates.png)

*Measured rates from the outputs above and, for the camera, the Check, against the configured ones in `gazebo.xacro` (IMU), `ekf.yaml` and `sensors.xacro`. The camera is the one topic far below its setting.*

Check: about 10 Hz for the lidar and `/scan`, about 100 Hz for the IMU, 50 Hz for the EKF's `/odom`. The camera,
`/camera/image_raw`, is set to 10 Hz in `sensors.xacro`; it is the first sensor to drop frames on a busy machine. With other
simulations running on the same GPU it delivered one image every 0.29 s of simulated time on average.

### 2.3 Check that the robot is localised

Objective: see a transform from the map to the robot, which needs Gazebo, the EKF and AMCL all running.

```bash
ros2 run tf2_ros tf2_echo map base_footprint
```

```
[INFO] [...] [tf2_echo]: Waiting for transform map ->  base_footprint: Invalid frame ID "map" passed to canTransform argument target_frame - frame does not exist
At time 57.276000000
- Translation: [-4.504, -3.446, 0.000]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, -0.008, 1.000]
```

Check: the translation is close to A at (-4.5, -3.5). The first `Waiting for transform` line is normal for a second or two; if it
repeats, AMCL has not received an initial pose.

### 2.4 Look at it in RViz

Objective: see the robot, the map, the costmaps and the scan in one window.

```bash
rviz2 -d src/go2_nav_sim/rviz/go2.rviz --ros-args -p use_sim_time:=true
```

![RViz with fixed frame map and Global Status Ok: the Go2 model with its TF frames and footprint circle, the lidar scan in yellow, and the costmaps around the obstacles](img/c00-03-rviz-stack.png)

*RViz with `src/go2_nav_sim/rviz/go2.rviz`, taken from the stack started in 2.1: the robot at A with its footprint, the scan, and the inflated obstacles of the costmaps.*

Check: `Global Status: Ok` and the robot model standing on the map. [p01](../projects/p01_first-steps/README.md) explains each
display. Gazebo itself runs without a window; to see it, launch `sim.launch.py headless:=False` yourself instead of `up.sh`.

## Task 3: Run the first mission

### 3.1 Run run_mission.sh

Objective: drive from A to B with Nav2 while recording a rosbag.

`bags/first` must not exist yet: `ros2 bag record` refuses to write into a folder that is already there. To repeat the run,
remove the old bag first (`rm -r bags/first`) or give a new name such as `bags/second`.

```bash
scripts/run_mission.sh bags/first; echo "exit code $?"
```

`run_mission.sh` restarts the stack with `up.sh`, starts `record_bag.sh`, runs `go_to_goal.py` and stops the recording; it
stops only its own recorder. The output, with most progress lines left out:

```
stack: ROS_DOMAIN_ID=42 GAZEBO_MASTER_URI=http://localhost:11345
stack up
[INFO] [...] [basic_navigator]: goal -> (4.00, 3.00, yaw 0.65)
[INFO] [...] [basic_navigator]: Navigating to goal: 4.0 3.0...
[INFO] [...] [basic_navigator]: distance remaining 11.75 m, recoveries 0
...
[INFO] [...] [basic_navigator]: distance remaining 1.67 m, recoveries 0
[INFO] [...] [basic_navigator]: distance remaining 0.47 m, recoveries 0
RESULT SUCCEEDED  sim_time 54.5 s  ground-truth final error 0.25 m  final pos (3.79, 2.85)
exit code 0
```

That is my run n2 of 2026-11-29 on the current defaults; it took 91 s of wall time at a real-time factor near 1. An earlier
run on a busier machine (factor about 0.55) took 161 s and needed one recovery, and Nav2 still reached B. The robot starts on
the green disc A and walks to the red disc B at (4.0, 3.0).

Check: the last two lines are `RESULT SUCCEEDED ...` and `exit code 0`, and the last line of `logs/bag.log`, the recorder's
output, ends in `Recording stopped`.

Common mistakes: if `bags/first` already exists, the recorder stops at once and the mission still runs and still ends with
`exit code 0`. The only sign in the terminal is `scripts/run_mission.sh: line 9: kill: (-<pid>) - No such process` just
before it (the recorder had already exited). `logs/bag.log` then holds one line:

```
[ERROR] [ros2bag]: Output folder 'bags/first' already exists.
```

Task 3.3 would then score the old bag. Remove the folder or pick a new name and run the mission again.

### 3.2 Read the result line

Objective: know what each field measures and who measured it.

| Field | Value above | Source |
|---|---|---|
| `SUCCEEDED` | | Nav2's result. It means Nav2's own estimate of the robot was inside `xy_goal_tolerance` (0.25 m), not that the real robot was. Other values: `FAILED`, `CANCELED`. |
| `sim_time` | 54.5 s | simulated time from sending the goal to the result |
| `ground-truth final error` | 0.25 m | distance from B to the true final position on `/odom_gt` |
| `final pos` | (3.79, 2.85) | the true final position, in map coordinates |

The same line is in `logs/mission.log`. Recorded runs on the test machine took 54.4, 54.8 and 83.1 s; yours will vary from run
to run.

![Run w2 seen from above with Nav2 plans, ground truth, odometry and AMCL, and a close-up of the goal with its tolerance circle](img/c00-03-goal-run.png)

*A recorded run to the same goal (run w2, `site/data/runs/w2/run.json` and `results/run_w2.json`): it stopped 0.21 m from B, inside the 0.25 m tolerance.*

<video controls muted playsinline src="../media/c00-03-goal-reached.mp4"></video>

*The last 15 s of the dashboard video (`media/go2_a2b_dashboard.mp4` from 1:28): the status changes from NAVIGATING to ARRIVED, then the summary card.*

Check: you can say whether your run stopped inside the 0.25 m tolerance according to ground truth.

### 3.3 Score the run

Objective: compute the odometry and AMCL errors of your run from its bag.

```bash
python3 src/go2_nav_sim/scripts/bag_metrics.py bags/first
```

```
{
  "duration_s": 67.1,
  "path_m": 11.42,
  "mean_speed_ms": 0.17,
  "odom_ate_aligned_cm": 2.2,
  "odom_ate_anchored_cm": 2.3,
  "odom_final_err_cm": 8.3,
  "odom_drift_pct": 0.72,
  "odom_yaw_rmse_deg": 0.87,
  "odom_yaw_final_deg": 1.59,
  "odom_rpe_1m_pct": 1.87,
  "amcl_rmse_cm": 4.7,
  "amcl_max_cm": 10.1,
  "amcl_updates": 164,
  "amcl_along_mean_cm": -2.23,
  "amcl_across_mean_cm": 1.95,
  "amcl_x_mean_cm": -2.71,
  "amcl_y_mean_cm": -0.17,
  "amcl_yaw_rmse_deg": 0.96,
  "amcl_rmse_first2m_cm": 7.9,
  "goal_error_m": 0.24,
  "goal_tolerance_m": 0.25
}
```

The bag was 761.7 MiB (`ros2 bag info` of my bag), 11.4 MiB per simulated second over the 67.1 s of `duration_s`. The keys from
`odom_yaw_rmse_deg` on (heading errors, and AMCL's mean error split along and across the track) are explained in
[chapter 9](09-state-estimation.md#42-from-a-bag-for-a-whole-mission). [Chapter 11](11-record-and-visualise.md) explains each number and renders the dashboard video
from the same bag.

![One frame of the dashboard: external camera, onboard RGB, depth, lidar sweep, map with plan and trajectories, run metrics and three IMU plots](img/dashboard.png)

*One frame of the dashboard that `render_dashboard.py` makes from a bag. The run metrics panel is evaluation only.*

Check: `goal_error_m` agrees with the ground-truth final error of the result line to within 0.01 m. Both come from `/odom_gt`,
but `go_to_goal.py` reads it when Nav2 reports the result and `bag_metrics.py` takes the last pose in the bag, which ends at
least 4 s later. Here they were 0.25 m and 0.24 m; in an earlier run 0.32 m and 0.32 m.

## Task 4: Stop the stack

### 4.1 Run stop.sh

Objective: leave no simulator running in the background.

```bash
scripts/stop.sh
ros2 node list --no-daemon
```

Check: `ros2 node list` prints nothing. `stop.sh` also closes the RViz window of 2.4, and it stops only processes in your
`ROS_DOMAIN_ID`. CHAMP keeps walking on the last
`/cmd_vel` it received, so stopping the stack is also the way out when a robot walks off with no one commanding it.

## Exercise

Run w3 of [chapter 0](00-overview.md) reported `SUCCEEDED`, yet the robot stopped 0.34 m from B, outside the 0.25 m
tolerance (`results/run_w3.json`). Use its metrics, in the same format as the output of 3.3, to explain how both can be true.

Answer: Nav2 checks the tolerance against its own pose estimate, which comes from AMCL on top of the odometry. The odometry was
good (`odom_ate_aligned_cm` 1.7), but AMCL was off by 18.7 cm RMSE and up to 26.9 cm (`amcl_rmse_cm`, `amcl_max_cm`). An AMCL
error of about 0.1 m in the direction of B is enough to move a stop that Nav2 sees inside 0.25 m to 0.34 m from B in reality.
Run n2 of 3.1 and 3.3 shows the other side: AMCL at 4.7 cm RMSE, and the true stop 0.24 to 0.25 m from B.
Localisation, not odometry, limits how close to B the robot stops.

![Close-up of goal B for the recorded runs w1, w2 and w3: in w3 the last AMCL pose is inside the tolerance circle and the true stop is outside](img/c00-00-final-approach.png)

*The same effect in the recorded runs (`site/data/runs/wN/run.json`): in w3 the last `/amcl_pose` was 0.23 m from B and the robot 0.34 m.*

## Pitfalls and checks

Clocks. Every rate in this course is per simulated second. A wall-clock rate is the simulated rate times the real-time factor
$r$:

$$
f_{\mathrm{wall}} = r\,f_{\mathrm{sim}}, \qquad r = \frac{\Delta t_{\mathrm{sim}}}{\Delta t_{\mathrm{wall}}} .
$$

The lidar at 5.99 Hz instead of 10.03 Hz in 2.2 is $r \approx 0.6$. When I halved Gazebo's update rate (`gz physics -u 500`,
`gz stats` factor 0.50), `ros2 topic hz /imu/data` read 49.855 and `ros2 topic hz -s /imu/data` 100.000. The
[derivation in chapter 4](04-ros2-from-scratch.md#25-predict-how-old-a-queued-sample-is) also gives the largest factor Gazebo
can reach: `max_step_size` × `real_time_update_rate` = 0.001 s × 1000 /s = 1 in `arena.world`.

Disk. A mission bag grows at 9.9 to 11.4 MiB per simulated second ([chapter 0](00-overview.md), Task 2.2): 761.7 MiB over the
67.1 s of run n2 in 3.3 is 11.35 MiB/s. Multiply before you record a long run.

A run that looks fine and is not:

| Symptom | Healthy | Broken, and the cause |
|---|---|---|
| last line of `up.sh` | `stack up` | `TIMEOUT waiting for: ...` names the layer that did not start; its log is in `logs/` |
| `ros2 topic hz -s` | 10, 100, 10 and 50 Hz for lidar, IMU, scan and odometry (2.2) | the same four numbers scaled by one common factor: `-s` left out |
| `run_mission.sh` | a bag in `bags/<name>` | `exit code 0` but `logs/bag.log` has one line: the bag folder already existed (3.1) |
| result line | true final error near or below 0.25 m | `SUCCEEDED` with a true error above 0.25 m: AMCL was off, not Nav2 (Exercise) |
| after `stop.sh` | `ros2 node list --no-daemon` prints nothing (4.1) | nodes listed: ones you started by hand, such as `ros2 topic pub` or your own scripts, which `stop.sh` does not match; stop them with Ctrl-C |

`stop.sh` stops only processes whose environment has the caller's `ROS_DOMAIN_ID`. Run it from a shell with the same domain as
the stack you started. For a second stack, export a domain and a Gazebo port of its own first, for example
`ROS_DOMAIN_ID=91` and `GAZEBO_MASTER_URI=http://localhost:11391`; with those, after `scripts/stop.sh` from that shell the
Gazebo port 11391 was free again (`ss -ltn | grep -c 11391` printed 0).

## Go deeper

- [Module 03, simulation](../modules/m03_simulation/README.md): the integrator and soft contact behind every Gazebo and MuJoCo
  step, including a steady foot penetration of 12.6 mm on the MuJoCo Go2, the same order as the 12 mm Gazebo foot sink of
  [chapter 1](01-legged-robot-foundations.md#42-measure-base_footprint-to-base_link).
- [Module 17, validation](../modules/m17_validation/README.md#how-sure-is-20-out-of-20): how many missions you need before a
  success rate means something; one run of 3.1 proves only that the stack can reach B.
- [Module 11, estimation](../modules/m11_estimation/README.md): the Umeyama alignment behind the aligned ATE of 3.3, derived and
  checked against scipy.

## Further reading

- Nav2, "Simple Commander API" (https://docs.nav2.org/rolling/configuration_and_development/simple_commander_api/simple_commander_api/):
  `go_to_goal.py` in 3.1 uses its `BasicNavigator` (`goToPose`, `isTaskComplete`, `getFeedback`, `getResult`);
  `basic_navigator` in the log lines of 3.1 is the name of its node.
- The `rosbag2_storage_mcap` package in `ros2/rosbag2` (branch `humble`): the MCAP storage plugin that `record_bag.sh` selects
  with `-s mcap`, and the storage options that `src/go2_nav_sim/config/mcap_zstd.yaml` sets (Zstd compression, 4 MiB chunks).
- J. Sturm, N. Engelhard, F. Endres, W. Burgard and D. Cremers, "A benchmark for the evaluation of RGB-D SLAM systems", IROS
  2012: the definitions of absolute trajectory error (ATE) and relative pose error (RPE). `bag_metrics.py` in 3.3 computes a
  planar version of both (its docstring says so).

Next: [4. ROS 2 from scratch](04-ros2-from-scratch.md)
