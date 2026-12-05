# go2-nav-sim

A Unitree Go2 in Gazebo that walks to a goal using only its own sensors: a 3D lidar, an IMU and an RGB-D camera, with Nav2
for planning. ROS 2 Humble, Ubuntu 22.04. The repo is also a step-by-step tutorial; every failure I hit along the way is
documented.

[![Go2 walking from A to B: camera, depth, lidar, map and IMU](media/preview.gif)](media/go2_a2b_dashboard.mp4)

Click the preview for the full 103 s, 1080p video, or see the [dashboard still](docs/img/dashboard.png).

## What it does

The robot starts at marker A and walks about 11.4 m around obstacles to marker B. The pose estimate that Nav2 uses comes from lidar and
IMU, not from the simulator. Simulator ground truth is used once, to initialise AMCL (`go_to_goal.py` reads `/odom_gt`), and
after that only recorded to score the run.

Three consecutive runs from a fresh start (`scripts/run_mission.sh`), same machine, current code with its default launch
arguments, on 2026-11-29:

| Run | Nav2 result | Time | Path | Distance to B at end | Odometry ATE, aligned | Odometry RPE per 1 m | Odometry heading (RMSE) | AMCL error (RMSE / max) |
|---|---|---|---|---|---|---|---|---|
| n1 | succeeded | 53.3 s | 11.4 m | 0.25 m | 1.8 cm | 1.8 % | 1.1° | 4.2 / 10.1 cm |
| n2 | succeeded | 54.5 s | 11.4 m | 0.24 m | 2.2 cm | 1.9 % | 0.9° | 4.7 / 10.1 cm |
| n3 | succeeded | 53.1 s | 11.4 m | 0.24 m | 2.1 cm | 1.6 % | 1.1° | 5.3 / 12.1 cm |

Time is the simulated time `go_to_goal.py` printed with the Nav2 result; the other columns are from `bag_metrics.py`, which
pairs every estimate with ground truth interpolated at its own timestamp. All three files are in `docs/runs/run_n*.json`, with
`trunk_eval.py`'s check of the trunk transform: `base_footprint` to `base_link` read 0.225 to 0.226 m against 0.213 m of true
trunk height (the feet sink 12 mm into Gazebo's floor), with roll and pitch errors of 0.07 to 0.11° RMSE.

Distance to B is not an accuracy figure: Nav2 stops once its own estimate is inside `xy_goal_tolerance` (0.25 m in
`nav2_params.yaml`), so all three runs stopped at its edge. Localisation is still the weakest part of the stack: AMCL is 4 to
5 cm off (RMSE) and up to 12 cm, against about 2 cm for the odometry. A large part of it is a constant offset, not noise: on
average AMCL sat 2.2 to 3.2 cm behind the true pose along the track and 1.1 to 3.3 cm to one side (`amcl_along_mean_cm` and
`amcl_across_mean_cm` in the run files; causes in `research/stack-improvements.md`, "AMCL, third pass"). Three runs is a small
sample.

These numbers come from a stack that differs from the one in the video in four defaults, each tested with interleaved
missions in `research/stack-improvements.md`: `base_footprint` to `base_link` now comes from the IMU and the leg kinematics
(`base_tf:=legs`) instead of CHAMP's constant 0.426 m, the EKF takes its heading from the lidar odometry (`ekf_yaw:=lidar`),
AMCL uses smaller odometry noise, and Nav2 and AMCL run on a 1.25 cm map (`maps/arena_xfine.yaml`). The video and the website's
run replay are run w2 of the earlier stack, which with w1 and w3 reached B in 54.4 to 83.1 s with 1.1 to 1.7 cm odometry ATE and
8.3 to 18.7 cm AMCL RMSE (`results/run_w*.json`, `site/evidence/missions.txt`). Earlier versions of the estimator failed about
one run in three; what went wrong is in [chapter 9](docs/09-state-estimation.md#failures-worth-knowing-about).

## Quick start

```bash
git clone https://github.com/Armanasq/go2-nav-sim.git && cd go2-nav-sim
scripts/setup.sh                       # fetch upstream, patch, build (about 5 minutes)
source env.sh
scripts/up.sh                          # Gazebo + estimation + Nav2
python3 src/go2_nav_sim/scripts/go_to_goal.py
```

Install the dependencies first: [chapter 2](docs/02-prerequisites.md). Unit tests: `python3 -m pytest -q src/go2_nav_sim/test`. Without ROS
it gives 19 passed and 8 skipped: the launch-file, bag, TF and Simple Commander tests need ROS, so run it after `source env.sh`
for 37 passed and 3 skipped. The 3 are the REP-103 sign test, which drives the robot and runs only when called directly
([chapter 9](docs/09-state-estimation.md#task-3-test-the-rep-103-signs)).

## Tutorial

Website: **https://armanasq.github.io/go2-nav-sim/**, built from this repository by `site/build.py`, checked by
`tools/check_site.py` and published with `scripts/publish_site.sh`. It has three sections:

- Learn: one path through chapters, projects and practical-task stages, in the order you do them, and a status page that
  counts each stage's tasks as verified, failed or spec (read from `tasks/sNN_*/results/`). The run replay and the measured
  runs sit in chapter 10, the 3D lidar viewer in chapter 8 and the architecture explorer in chapter 0.
- Deep dives: the first-principles [modules](modules/README.md), in dependency order.
- Reference: topics, frames, parameters, commands and [troubleshooting](docs/12-troubleshooting.md).

The path, in order:

| Part | Chapters, projects and task stages |
|---|---|
| Start | [0 What you will build](docs/00-overview.md), [1 Legged robot foundations](docs/01-legged-robot-foundations.md), [2 Prerequisites](docs/02-prerequisites.md), [3 Install and first run](docs/03-install-and-first-run.md), [4 ROS 2 from scratch](docs/04-ros2-from-scratch.md), [project 1](projects/p01_first-steps/README.md) |
| The robot | [5 Frames and TF2](docs/05-frames-and-tf2.md), [6 Import the Go2](docs/06-import-the-go2.md), [stage 1](tasks/s01_import-and-inspect/README.md), [stage 2](tasks/s02_joint-and-leg-control/README.md), [stage 3](tasks/s03_posture-and-balance/README.md), [7 Make it walk](docs/07-make-it-walk.md), [stage 4](tasks/s04_basic-locomotion/README.md), [stage 5](tasks/s05_terrain/README.md) |
| Move it | [project 2](projects/p02_teleop-and-safety/README.md), [project 3](projects/p03_move-in-shapes/README.md), [project 4](projects/p04_go-to-pose/README.md), [stage 8](tasks/s08_feedback-movement/README.md) |
| Sense and avoid | [8 Robot and sensors](docs/08-robot-and-sensors.md), [stage 6](tasks/s06_sensors-and-perception/README.md), [project 5](projects/p05_sense-and-stop/README.md), [project 6](projects/p06_avoid-obstacles/README.md) |
| Estimate and map | [9 State estimation](docs/09-state-estimation.md), [stage 7](tasks/s07_state-estimation/README.md), [10 Mapping and navigation](docs/10-mapping-and-navigation.md), [project 7](projects/p07_build-a-map/README.md), [stage 9](tasks/s09_mapping-and-localization/README.md) |
| Navigate | [project 8](projects/p08_navigate-with-nav2/README.md), [project 9](projects/p09_see-and-reach/README.md), [stage 10](tasks/s10_autonomous-navigation/README.md), [project 11](projects/p11_command-arbitration/README.md), [project 12](projects/p12_tune-nav2/README.md), [project 13](projects/p13_behaviour-trees/README.md), [stage 11](tasks/s11_perceptive-locomotion/README.md), [project 10](projects/p10_autonomous-patrol/README.md) |
| Beyond simulation | [project 14](projects/p14_test-the-stack/README.md), [11 Record and visualise](docs/11-record-and-visualise.md), [13 Toward the real Go2](docs/13-toward-the-real-go2.md) |

The order is the `PATH` list in `site/build.py`. A project or stage missing from that list joins the end of the "Navigate"
part, and the build prints a warning; project 10 is placed that way at present. Chapter 12, troubleshooting, is in the
Reference section. [Chapter 0](docs/00-overview.md#21-pick-the-core-path) gives the hours of each step.

## How it fits together

```mermaid
flowchart LR
  subgraph Gazebo
    R[Go2 + CHAMP gait controller]
    S[3D lidar · RGB-D · IMU]
  end
  S -->|/lidar/points| P[pointcloud_to_laserscan]
  S -->|/lidar/points, /imu/data| O[lidar_odom.py<br/>point-to-line ICP]
  O --> E[EKF<br/>robot_localization]
  S -->|/imu/data| E
  E -->|odom → base_footprint| N[Nav2 + AMCL]
  S -->|/imu/data, /joint_states| T[trunk_tf.py]
  T -->|base_footprint → base_link| P
  P -->|/scan| N
  P -->|/scan| M[slam_toolbox<br/>passive map]
  N -->|/cmd_vel| R
  R -. /odom_gt .-> V[bag_metrics.py<br/>evaluation only]
```

## What this adds, and what it does not

The Go2/CHAMP description repo this builds on gives a Gazebo model you can teleoperate. Its own checklist marks the SLAM and
Nav2 demos as not working. This repo adds:

- a 3D lidar and an RGB-D camera on the robot, with REP-103 frames and an optical camera frame;
- the trunk transform `base_footprint` → `base_link` from the IMU's roll and pitch and the height of the stance feet, in place
  of CHAMP's constant, which assumes straight legs because it gets no foot contacts in Gazebo;
- a lidar-inertial odometry node and an EKF that replace CHAMP's leg odometry, which is badly wrong in Gazebo (measured in
  [chapter 9](docs/09-state-estimation.md)), scored against ground truth;
- Nav2 with AMCL and a passive `slam_toolbox` running together on a Go2;
- runs recorded to a bag and a dashboard rendered from it, so results can be re-checked without the simulator;
- a launcher with readiness checks that retries the Nav2 bring-up on a busy machine, and a troubleshooting table of the
  failures behind it.

Limits you should know about:

- Simulation only. Nothing here talks to a real Go2.
- Navigation uses a known map. Reaching a goal in unexplored space needs exploration, which is not included
  ([why](docs/10-mapping-and-navigation.md#part-b-localise-and-navigate-without-ground-truth)).
- The odometry is planar and has no loop closure. The centimetre-level figures come from a small room; expect more drift elsewhere.
- AMCL is started from the true pose, as a simulation shortcut.
- The gyro bias is not estimated by default (`gyro_bias:=false`): a robot left standing turns its estimated heading by
  about 0.05 to 0.5 °/s, either sign, in Gazebo ([chapter 9](docs/09-state-estimation.md#41-live-while-you-drive)).
- Tested on one machine. The dependency list is not verified on a clean install.

## Layout

```
src/go2_nav_sim/     ROS 2 package: launch files, URDF, world, configs, nodes, tools
  scripts/           lidar_odom.py, go_to_goal.py, bag_metrics.py, render_dashboard.py, generators
patches/             small patch to the upstream Go2/CHAMP repo
scripts/             setup.sh, up.sh, stop.sh, record_bag.sh, run_mission.sh
config/              Cyclone DDS configuration
docs/                the tutorial
media/, results/     the video, and the numbers behind this README
```

The upstream repo is fetched at a pinned commit by `scripts/setup.sh` and is not copied here.

## Author and maintainer

**Arman Asgharpoor Golroudbari**

[ORCID](https://orcid.org/0000-0001-6271-4533) · [Google Scholar](https://scholar.google.com/citations?user=IlAgF9UAAAAJ) · [Academic website](https://armanasq.github.io/) · [GitHub](https://github.com/Armanasq) · [Academic email](mailto:A.Asgharpoor@ut.ac.ir)

## Citation

Cite this simulation and tutorial for its own implementation and recorded experiments. Cite ROS 2, Nav2, Gazebo and the upstream Go2/CHAMP implementation separately as applicable. Machine-readable citation metadata: [CITATION.cff](CITATION.cff).

```bibtex
@software{asgharpoor2026go2nav,
  author = {Asgharpoor Golroudbari, Arman},
  title = {{Go2 Nav Sim: ROS 2 Navigation and State Estimation for a Simulated Unitree Go2}},
  year = {2026},
  url = {https://github.com/Armanasq/go2-nav-sim},
  note = {Computer software; specify the revision used}
}
```
