# 0. What you will build

A simulated Unitree Go2 that walks across a room to a goal, using a 3D lidar, an IMU and Nav2. The pose estimate that Nav2
uses is computed from the robot's own sensors. The simulator's ground truth is used once, to initialise AMCL, and after that
only recorded to score the run, so every run ends with numbers as well as a video.

| | |
|---|---|
| Goal | Know what the finished stack does, how its result is scored, which chapters and projects to do in which order, and where the optional task stages fit. |
| Time | 0.5 h |
| Before you start | Nothing. Task 1 reads files in a clone of the repository; no ROS needed. |
| You will learn | what each part of the stack does; how a run is scored against ground truth; the core path and the optional deep dives, with hours. |

![The Unitree Go2 rendered in MuJoCo, three-quarter and side view](img/c00-00-go2-render.png)

*The Go2 as modelled in MuJoCo Menagerie (`modules/assets/unitree_go2`, used by the modules); the ROS stack simulates the URDF from `unitree-go2-ros2` in Gazebo.*

<video controls muted playsinline src="../media/c00-00-a2b-start.mp4"></video>

*From 0:03 to 0:15 of the dashboard video `media/go2_a2b_dashboard.mp4`: the robot stands at A, Nav2 publishes a plan (amber) and the robot starts to walk.*

## Task 1: Look at a finished run

### 1.1 Read the score of a recorded run

Objective: see what "scored against ground truth" means before you build anything.

```bash
git clone https://github.com/Armanasq/go2-nav-sim.git && cd go2-nav-sim
python3 -c "import json; r = json.load(open('results/run_w2.json')); print({k: r[k] for k in ('duration_s', 'path_m', 'odom_ate_aligned_cm', 'amcl_rmse_cm', 'goal_error_m', 'goal_tolerance_m')})"
```

```
{'duration_s': 63.5, 'path_m': 11.59, 'odom_ate_aligned_cm': 1.1, 'amcl_rmse_cm': 10.8, 'goal_error_m': 0.21, 'goal_tolerance_m': 0.25}
```

The file was written by `bag_metrics.py` from the rosbag of run w2. `duration_s` is the length of the recording in simulated
time, `path_m` the distance the robot really walked, `odom_ate_aligned_cm` the odometry error and `amcl_rmse_cm` the AMCL error,
both against ground truth, and `goal_error_m` how far from B the robot really stopped. Run w2 is the run in the video, made
before the stack's last changes to the trunk transform, the EKF heading and AMCL; the same script on the current defaults gives
AMCL errors of 4.2 to 5.3 cm instead of 10.8 cm (the README's table, files in `docs/runs/`).

![Top view of the arena with obstacles, start A, goal B and the ground-truth path](img/c00-00-arena.png)

*The room, from `site/data/runs/w2/run.json`: start A at (-4.5, -3.5), goal B at (4.0, 3.0), six obstacles, and the path the robot walked in run w2.*

![Pipeline after a run: record_bag.sh writes one MCAP bag; bag_metrics.py, render_dashboard.py and export_run.py read it into the metrics file, the dashboard video and the website data](img/c00-00-scoring-pipeline.png)

*How a run becomes numbers, a video and website data, from the usage lines of the three scripts and the topic list in `scripts/record_bag.sh`. `/odom_gt` is in the bag only so that it can be scored.*

Check: `goal_error_m` (0.21) is smaller than `goal_tolerance_m` (0.25).

### 1.2 Read the stack

Objective: know which parts you will run unmodified and which were written for this course.

Gazebo Classic simulates the robot, its CHAMP gait controller and the sensors. A lidar odometry node registers each lidar scan
against a local map, with yaw taken from the gyro. An EKF fuses that with the IMU and publishes the `odom` frame. AMCL localises
on a known map and Nav2 plans and drives. A second mapper, `slam_toolbox`, builds its own map in the background so you can
compare it with the real layout. Every run is recorded to a rosbag, scored against ground truth and rendered to a video.

```bash
ls src/go2_nav_sim/scripts/*.py | xargs -n1 basename | paste -sd' '
```

```
bag_metrics.py export_run.py go_to_goal.py gt_odom.py lidar_odom.py make_arena.py make_nav2_params.py odom_eval.py registration.py render_dashboard.py
```

| | |
|---|---|
| Simulated | the robot, its gait, the sensors and the room. Nothing here drives a physical Go2. |
| Used unmodified | Nav2, AMCL, `robot_localization`, `slam_toolbox`, `pointcloud_to_laserscan` |
| Written for this project | the lidar odometry (`lidar_odom.py` and `registration.py`), the launch and bring-up scripts, the evaluation and the dashboard. The registration has unit tests that run without ROS. |
| Shortcuts | AMCL is started from the true pose, and navigation uses a map that is known in advance. [Chapter 10](10-mapping-and-navigation.md) explains both. |

![ROS 2 graph of the stack: Gazebo, CHAMP, lidar odometry, EKF, AMCL, slam_toolbox, Nav2 and the topics between them](img/c00-00-ros-graph.png)

*The nodes and topics of the running stack, read from `src/go2_nav_sim/launch/*.py`; the fill says where each node comes from. `scripts/record_bag.sh` records the sensor, odometry, map, plan and command topics.*

Check: `lidar_odom.py` and `registration.py` are in the list; there is no gait or planner code, because those come from CHAMP
and Nav2.

## Task 2: Plan your route

### 2.1 Pick the core path

Objective: decide how far to go and in which order.

```bash
ls -d docs/[0-9]*.md projects/p*/
ls projects/*/README.md
```

```
docs/00-overview.md
docs/01-legged-robot-foundations.md
docs/02-prerequisites.md
docs/03-install-and-first-run.md
docs/04-ros2-from-scratch.md
docs/05-frames-and-tf2.md
docs/06-import-the-go2.md
docs/07-make-it-walk.md
docs/08-robot-and-sensors.md
docs/09-state-estimation.md
docs/10-mapping-and-navigation.md
docs/11-record-and-visualise.md
docs/12-troubleshooting.md
docs/13-toward-the-real-go2.md
projects/p01_first-steps/
projects/p02_teleop-and-safety/
projects/p03_move-in-shapes/
projects/p04_go-to-pose/
projects/p05_sense-and-stop/
projects/p06_avoid-obstacles/
projects/p07_build-a-map/
projects/p08_navigate-with-nav2/
projects/p09_see-and-reach/
projects/p10_autonomous-patrol/
projects/p11_command-arbitration/
projects/p12_tune-nav2/
projects/p13_behaviour-trees/
projects/p14_test-the-stack/
projects/p01_first-steps/README.md
projects/p02_teleop-and-safety/README.md
projects/p03_move-in-shapes/README.md
projects/p04_go-to-pose/README.md
projects/p05_sense-and-stop/README.md
projects/p06_avoid-obstacles/README.md
projects/p07_build-a-map/README.md
projects/p08_navigate-with-nav2/README.md
projects/p09_see-and-reach/README.md
projects/p10_autonomous-patrol/README.md
projects/p11_command-arbitration/README.md
projects/p12_tune-nav2/README.md
projects/p13_behaviour-trees/README.md
projects/p14_test-the-stack/README.md
```

Fourteen chapters and fourteen project folders, each with a `README.md`. Work through the steps in this order. The Learn path on
the website has the same order, except that it moves the optional chapter 11 to the end and adds the task stages. Hours are estimates for a beginner from `research/gap-plan.md`. The one marked * was not in
that plan and is my estimate: p04, by comparison with p03. p08, p09, p10 and p11 were not in the plan either; their 1, 1, 2 and
2 h are the times their own READMEs give. p10 is the capstone; the plan had budgeted 3 h for one. p06 and p07 give no time in
their README, so they have no hours here and are left out of the totals.

| Step | Chapter or project | You end with | Hours | Total |
|---|---|---|---|---|
| 1 | [0. What you will build](00-overview.md) | this plan | 0.5 | 0.5 |
| 2 | [1. Legged robot foundations](01-legged-robot-foundations.md) | the layers between a URDF and a walking robot | 1.5 | 2 |
| 3 | [2. Prerequisites](02-prerequisites.md) and [3. Install and first run](03-install-and-first-run.md) | the stack built, running and reaching the goal | 2 | 4 |
| 4 | [4. ROS 2 from scratch](04-ros2-from-scratch.md) | the running graph inspected, a node of your own built and tested | 4 | 8 |
| 5 | [p01 First steps](../projects/p01_first-steps/README.md) | the robot walked and stopped from the command line, measured | 2 | 10 |
| 6 | [5. Frames and TF2](05-frames-and-tf2.md) | the TF tree read, one wrong transform found | 2.5 | 12.5 |
| 7 | [6. Import the Go2](06-import-the-go2.md) | how the description, ros2_control and CHAMP fit together | 2 | 14.5 |
| 8 | [7. Make it walk](07-make-it-walk.md) | velocity limits and gait parameters measured | 2 | 16.5 |
| 9 | [p02 Teleop and safety](../projects/p02_teleop-and-safety/README.md) | a dead-man timeout of your own, measured | 3 | 19.5 |
| 10 | [p03 Move in shapes](../projects/p03_move-in-shapes/README.md) | open loop vs closed loop, scored | 2 | 21.5 |
| 11 | [p04 Go to pose](../projects/p04_go-to-pose/README.md) | a polar-coordinate pose controller | 2* | 23.5 |
| 12 | [8. Robot and sensors](08-robot-and-sensors.md) | lidar, RGB-D and IMU checked in their frames | 2 | 25.5 |
| 13 | [p05 Sense and stop](../projects/p05_sense-and-stop/README.md) | a stop in front of an obstacle from `/scan` | 2 | 27.5 |
| 14 | [p06 Avoid obstacles](../projects/p06_avoid-obstacles/README.md) | A to B without a map, by potential field and by free corridor | not given | 27.5 |
| 15 | [9. State estimation](09-state-estimation.md) and [11. Record and visualise](11-record-and-visualise.md) | odometry scored against ground truth; a bag and its dashboard | 4 | 31.5 |
| 16 | [10. Mapping and navigation](10-mapping-and-navigation.md) | Nav2 driving A to B, a map built alongside | 4.5 | 36 |
| 17 | [p07 Build a map](../projects/p07_build-a-map/README.md) | a slam_toolbox map of the arena, scored against the true map | not given | 36 |
| 18 | [p08 Navigate with Nav2](../projects/p08_navigate-with-nav2/README.md) | goals and a waypoint patrol sent from Python, with a detour round a new box | 1 | 37 |
| 19 | [p09 See and reach](../projects/p09_see-and-reach/README.md) | a goal found in the camera image and walked to, five trials scored on ground truth | 1 | 38 |
| 20 | [p11 Command arbitration](../projects/p11_command-arbitration/README.md) | teleop above Nav2 through `twist_mux`, a Collision Monitor and an e-stop lock | 2 | 40 |
| 21 | [p12 Tune Nav2](../projects/p12_tune-nav2/README.md) | Nav2 settings justified by measured runs | 2.5 | 42.5 |
| 22 | [p13 Behaviour trees](../projects/p13_behaviour-trees/README.md) | a recovery reordered in Nav2's tree, and a waypoint patrol | 1.5 | 44 |
| 23 | [p10 Autonomous patrol](../projects/p10_autonomous-patrol/README.md) | the capstone: a patrol on your own map through your safety node, round a box that is not on the map, scored from a bag | 2 | 46 |
| 24 | [p14 Test the stack](../projects/p14_test-the-stack/README.md) | a ROS-level smoke test | 1.5 | 47.5 |
| 25 | [13. Toward the real Go2](13-toward-the-real-go2.md) | the network recipe, the safety page and a `cmd_vel` bridge whose clamp and timeout logic is tested with pure-Python unit tests (`unitree_mujoco` has no sport-mode service, so it cannot test the bridge); no hardware needed | 2.5 | 50 |
| any | [12. Troubleshooting](12-troubleshooting.md) | a lookup table, not read front to back | | |

The plan's 45 h are these steps without p04, p08, p09, p11, p06 and p07, and with its 3 h capstone in place of p10's 2 h; with
the projects that give hours the route is 50 h.

![The core path as bars on a cumulative-hours axis, chapters in blue and projects in amber, the first 10 h shaded, p06 and p07 as markers without hours](img/c00-00-route.png)

*The table above on one time axis. Hatched: the estimate marked \*. Diamonds: p06 and p07, whose README gives no time.*

The website (`PATH` in `site/build.py`) also places the optional task stages of `tasks/` between these steps; they give no
hours for the learner and are outside the 50 h. `tasks/` is still being written, so the stages are not listed here; the
website shows the ones that are published.

Deep dives are outside these hours and no core chapter depends on them. Each [module](../modules/README.md) solves one problem
on the Go2 model in MuJoCo and checks the result against an established library: [m00 maths](../modules/m00_math/README.md),
[m01 anatomy](../modules/m01_anatomy/README.md), [m04 kinematics](../modules/m04_kinematics/README.md). The derivations the
chapters skip live there.

Check: `ls projects/*/README.md` lists fourteen projects, p01 to p14, and the table links each of them; the hours add up to
50 h. Steps 1 to 5 (10 h) already give you a running stack that you can inspect and drive.

### 2.2 Check the hardware

Objective: know before installing whether your machine can run the stack.

You need about 5 GB of disk, 8 or more CPU threads, and a GPU for the cameras and the GPU lidar. Ten recorded runs from A
to B (w1 to w3 and four runs of `scripts/run_mission.sh` on the earlier stack, and my three runs n1 to n3 on the current
defaults, [chapter 3](03-install-and-first-run.md), task 3) wrote 9.9 to 11.4 MiB per simulated second: bag size from
`ros2 bag info` over `duration_s` from `bag_metrics.py`. The largest bag, w3, is 909.7 MiB for 91.7 s (9.9 MiB/s;
`ros2 bag info` gives its duration in wall-clock time, 137.9 s). The highest rate, 752.1 MiB for 66.0 s in run n1, is 0.67 GiB
per simulated minute; n2 and n3 wrote 761.7 MiB in 67.1 s and 743.9 MiB in 65.7 s. Plan for 0.7 GiB per simulated minute.

```bash
nproc; df -h . | tail -1
```

On the test machine:

```
32
/dev/nvme1n1p2  1.9T  1.5T  281G  85% /
```

Check: `nproc` prints 8 or more, and the fourth column of `df` (free space, in GiB) is above 5 G plus 0.7 G for each simulated
minute you plan to record. With fewer than 8 threads the simulator runs slower than real time. Every rate and time in this course is
in simulated time, so results stay comparable; only the wall-clock wait grows. [Chapter 2](02-prerequisites.md), task 1,
checks the operating system and the GPU.

## Exercise

Run 1.1 for all three recorded runs. Which run stopped outside the goal tolerance, and how far was AMCL off on average in that
run?

```bash
python3 -c "
import json, glob
for f in sorted(glob.glob('results/run_w*.json')):
    r = json.load(open(f)); print(f, r['goal_error_m'], r['goal_tolerance_m'], r['amcl_rmse_cm'])"
```

Answer:

```
results/run_w1.json 0.25 0.25 8.3
results/run_w2.json 0.21 0.25 10.8
results/run_w3.json 0.34 0.25 18.7
```

Run w3 stopped 0.34 m from B, outside the 0.25 m tolerance, and it has the largest AMCL error (18.7 cm RMSE). Nav2 stops when
its own estimate, which comes from AMCL, is inside the tolerance, so an AMCL error moves the real stopping point. Nav2 still
reported success in all three runs.

![Close-up of goal B for runs w1, w2 and w3: ground-truth path, AMCL path, the 0.25 m tolerance circle, and the final points](img/c00-00-final-approach.png)

*The last metres of each run (`site/data/runs/wN/run.json`). The last `/amcl_pose` of every run lies inside the circle; the true stop of w3 lies 0.34 m from B.*

## Pitfalls and checks

Read the unit from the key. Every number in `results/run_*.json` ends in its unit: `_cm`, `_m`, `_s`. `amcl_rmse_cm` 10.8
and `goal_error_m` 0.21 are 10.8 cm and 21 cm.

Two clocks. `duration_s` is simulated time; the duration in `ros2 bag info` is wall-clock time. For w3 they are 91.7 s and
137.9 s (Task 2.2). Rates, speeds and bag sizes in this course are per simulated second unless a section says otherwise.

Aligned and anchored errors differ, and the difference is the drift. `bag_metrics.py` scores the odometry two ways. With
estimated positions $p_k$ and true positions $g_k$ at the same stamps,

$$
\mathrm{ATE}_{\mathrm{aligned}} = \min_{R \in SO(2),\ t \in \mathbb{R}^2} \sqrt{\frac{1}{n}\sum_{k=1}^{n} \lVert R\,p_k + t - g_k \rVert^2},
$$

the error left after the one rigid motion that fits the whole run best (Umeyama's closed form, no scale). The anchored error
uses the same formula with $R$ and $t$ fixed by the first pose alone, so a heading error at the start grows into a position
error along the path and is counted. For w2:

```bash
python3 -c "import json; r = json.load(open('results/run_w2.json')); print(r['odom_ate_aligned_cm'], r['odom_ate_anchored_cm'])"
```

```
1.1 2.5
```

The aligned error is the standard one for comparing estimators (Sturm et al., IROS 2012); the anchored one is closer to what a
robot that trusts its odometry from the start would suffer. Quote which one you mean.

Success is judged on the robot's own estimate. Nav2 stops when its AMCL pose is within `goal_tolerance_m` of B. In the
exercise, w3 reported success and stopped 0.34 m from B with an AMCL RMSE of 18.7 cm. A healthy run on the current defaults
has an AMCL RMSE of 4.2 to 5.3 cm (Task 1.1) and a true final error of about 0.24 to 0.26 m, at the 0.25 m tolerance
(`docs/runs/run_n1.json` to `run_n3.json`: `goal_error_m` 0.25, 0.24, 0.24 m; the mission lines give 0.26, 0.25, 0.24 m).
Check the ground-truth number, not the Nav2 result.

## Go deeper

Each module derives and tests, on the MuJoCo Go2, a piece that a chapter uses. The core chapters do not depend on them.

| Chapter | What it uses | Module that derives it |
|---|---|---|
| [1](01-legged-robot-foundations.md) foundations | floating base, leg kinematics | [m01 anatomy](../modules/m01_anatomy/README.md), [m04 kinematics](../modules/m04_kinematics/README.md) |
| [2](02-prerequisites.md), [3](03-install-and-first-run.md) set-up, first run | simulator time step, contact, real-time factor | [m03 simulation](../modules/m03_simulation/README.md) |
| [4](04-ros2-from-scratch.md) ROS 2 | QoS, clocks, executors, bags | [m18 ROS 2 integration](../modules/m18_ros2/README.md) |
| [5](05-frames-and-tf2.md) frames | rotations, quaternions, SE(3) chains | [m00 maths](../modules/m00_math/README.md) |
| [6](06-import-the-go2.md) URDF | inertias, mass, mirror symmetry | [m02 description](../modules/m02_description/README.md), [m05 dynamics](../modules/m05_dynamics/README.md) |
| [7](07-make-it-walk.md) walking | joint PD, balance, gait, MPC | [m07](../modules/m07_control/README.md), [m08](../modules/m08_balance/README.md), [m09](../modules/m09_locomotion/README.md), [m10](../modules/m10_mpc/README.md) |
| [8](08-robot-and-sensors.md) sensors | IMU noise, time offsets, contact | [m06 sensors](../modules/m06_sensors/README.md) |
| [9](09-state-estimation.md) estimation | leg odometry, EKF and InEKF | [m11 estimation](../modules/m11_estimation/README.md) |
| [10](10-mapping-and-navigation.md) mapping, navigation | elevation maps, pose graphs, planners | [m12](../modules/m12_perception/README.md), [m13](../modules/m13_slam/README.md), [m14](../modules/m14_planning/README.md), [m15](../modules/m15_navigation/README.md) |
| [13](13-toward-the-real-go2.md) real Go2 | randomised validation, delay margins | [m17 validation](../modules/m17_validation/README.md) |

[m16](../modules/m16_learning/README.md) (learned policies) has no chapter; it replaces the controller of chapter 7. Chapters
11 (recording and plotting) and 12 (troubleshooting) have no module.

## Further reading

- F. Rico, *A Concise Introduction to Robot Programming with ROS 2*, 2025, code in `fmrico/book_ros2`: the order this course
  follows from reactive behaviour to behaviour trees to Nav2.
- Nav2, first-time robot setup guide: https://docs.nav2.org/rolling/configuration_and_development/first_time_robot_setup_guide/

Next: [1. Legged robot foundations](01-legged-robot-foundations.md)
