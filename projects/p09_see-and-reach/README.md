# Project 9. See the goal and walk to it

## Goal

Walk the Go2 to the red marker B using only its onboard RGB-D camera. A node finds the marker in each colour image with an
HSV threshold, takes its bearing from the image column and the camera intrinsics in `/camera/camera_info`, measures its
range from `/camera/depth/image_raw`, and steers on those two numbers: turn on the spot until the marker is in view, turn
until it is centred, walk towards it, stop when the camera is 0.5 m from its centre. No map, no Nav2 and no odometry are
used for the approach; Nav2 only walks the robot to each start pose. You run it from five start poses (and a sixth, recorded
for the video) and score the final distance on ground truth.

<video controls muted playsinline src="media/see_and_reach.mp4"></video>

*Run `s2_video`, chase camera, 25 s of simulated time at real speed: the robot starts with B 71 deg to its left, turns
until the marker is in view, walks to it and stops with the camera 0.492 m from its centre.*

Time: about 1 h of your own work and 6 to 20 min of simulation for the five trials (5 min 37 s in my latest run).

## What you will learn

- Thresholding a colour in HSV with OpenCV, and choosing the thresholds from pixel counts on saved frames instead of by eye.
- Keeping the largest connected region of a mask, so that single stray pixels do not move the target.
- The pinhole model: the bearing of an image column is `atan2(cx - u, fx)`.
- Back-projecting depth pixels into metric points, and measuring the range to an object that is only partly in view.
- Pairing two image topics by timestamp with `message_filters`, and why a best-effort subscription loses large images.
- Visual servoing: a proportional turn on the bearing, a proportional walk on the range, and a stop condition.
- Telling a measurement from a bound: when the part of the marker that defines the range is outside the image, and how a
  wrong test for that (touching the image side) stalled the robot 0.75 m from the goal, and why a test on where a maximum
  lies breaks under depth noise.
- Why asking Nav2 for a goal heading made most walks of a trotting robot fail, and what to do instead.

## Before you start

You need [project 1](../p01_first-steps/README.md) (starting the stack, `/odom_gt`, why only a zero twist stops CHAMP),
[project 4](../p04_go-to-pose/README.md) (a proportional controller on bearing and distance, `wrap`, yaw from a quaternion),
[project 5](../p05_sense-and-stop/README.md) (the depth image, the camera 0.28 m ahead of `base_link`, the reliable
subscription to depth) and [project 8](../p08_navigate-with-nav2/README.md) (Nav2 goals from Python; this project uses
`go_to_goal.py` to reach each start pose).

Every terminal starts with:

```bash
cd go2-nav-sim
source env.sh
```

Start the full stack (simulator, estimation, Nav2 with AMCL on the arena map):

```bash
scripts/up.sh
```

It prints `stack up` after 1 to 3 minutes. Nav2 is used only between trials to walk to a start pose; once a goal is done it
stops publishing on `/cmd_vel`, so it does not fight the servo node (check below). Then, once per stack start:

```bash
ros2 param set /controller_server general_goal_checker.yaw_goal_tolerance 3.14
```

prints `Set parameter successful`. In this project Nav2 only has to bring the robot to a start position; `face.py` sets the
heading afterwards on ground truth. With the stack's default of 0.3 rad, a walk from B to s5 ended `RESULT FAILED` after
338 s of simulated time, the robot 0.36 m from the goal and turning back and forth; with 3.14 the same walk succeeded in 39 s
(step 7 has the trace). `trials.sh` sets it too. The setting lasts until `scripts/stop.sh`.

The marker B is a red disc on the floor, radius 0.4 m, centre (4.0, 3.0), drawn emissive so it is the same colour in light
and shade (`marker()` in `src/go2_nav_sim/scripts/make_arena.py`). The camera is 640 × 360 pixels with a 1.2 rad (69 deg)
horizontal field of view and looks straight ahead, level, about 0.25 m above the floor (step 2 measures it).

| File | What it is |
|---|---|
| `seek.py` | the pure logic, no ROS: red mask, largest region, bearing, range, whether the range is cut by the image side, the command |
| `test_seek.py` | 11 unit tests on synthetic images of a red disc on a flat floor (two of them with the camera's 7 mm depth noise), and on the command |
| `cut_sweep.py` | sweeps synthetic views near the image side and counts cut ranges the tests miss and stops they would cause (`results/cut_sweep.txt`) |
| `see_and_reach.py` | the node: pairs RGB and depth images, steers on `/cmd_vel`, logs every pair to `~/p09/NAME.csv` (`--dir` to change), prints a `RESULT` line |
| `snapshot.py` | saves one RGB image, the depth image with the same stamp, the intrinsics and the true pose to an `.npz` file |
| `detect.py` | runs the detector on saved frames and prints bearing and range next to the truth |
| `thresholds.py` | counts the pixels that pass the red test for a grid of saturation and value thresholds |
| `qos_check.py` | counts the images that arrive in 20 s with a best-effort or a reliable subscription |
| `face.py` | turns the robot on the spot to a heading on ground truth; `trials.sh` uses it after Nav2 to set the start heading |
| `trials.sh` | for each start pose: Nav2 to the pose, `face.py`, snapshot, `see_and_reach.py`, snapshot; all into `~/p09` |
| `plot.py` | scores the runs on ground truth and draws `runs.png` and `detection.png` (`--dir ~/p09` for yours) |
| `results/` | my logs: `runs/*.csv`, `frames/*.npz`, `trials.txt` (RESULT lines), and the printed output of each command below; `results/latest/` holds my latest run with the current code: the CSVs, RESULT lines, the Nav2 walks I ran by hand (`walks.txt`; the walks of `trials.sh` are in `trials_output.txt`) and the 5 Hz pose traces of the two walks from B to s5; `results/cutfix/` holds the Gazebo runs that check the cut-range fix (Try this 1) |

Your own runs, frames, figures and video all go to `~/p09`. Nothing in the steps below writes into `results/` or `figures/`,
so you can compare your numbers with mine at any point.

## Steps

### 1. Run the unit tests

```bash
python3 -m pytest -q projects/p09_see-and-reach
```

Expected:

```
11 passed in 0.75s
```

Check: the tests need no ROS graph, so they pass with the stack down.

### 2. Read the camera intrinsics and the camera height

```bash
ros2 topic echo --once /camera/camera_info --field k
```

Expected (on Humble, `--field` prints the array as one numpy row; the line break depends on your terminal width):

```
[467.74270306   0.         320.5          0.         467.74270306
 180.5          0.           0.           1.        ]
---
```

The nine numbers are the 3 × 3 matrix K row by row, so fx = fy = 467.74 px and the optical centre is (cx, cy) = (320.5,
180.5). The focal length follows from the field of view: fx = 320 / tan(0.6) = 467.7 px. The bottom image row looks down at
an angle whose tangent is (359 - 180.5) / 467.74 = 0.382. In my first depth image at A (`results/frames/at_A.npz`) that row
read 0.656 m across the whole width, so the camera is 0.656 × 0.382 = 0.25 m above the floor and the floor is visible from
0.66 m ahead of the camera. The transform tree agrees to 1 cm:

```bash
ros2 run tf2_ros tf2_echo base_footprint camera_optical
```

prints, after one or two `Waiting for transform` lines,

```
- Translation: [0.280, -0.000, 0.260]
```

so the camera is 0.28 m ahead of and 0.26 m above `base_footprint`, which is on the floor under the robot.

Check: `fx` is 467.74, `cx` and `cy` are half the image size plus 0.5, and the third translation component is 0.26 ± 0.01 m.

### 3. Check that the images arrive

```bash
python3 projects/p09_see-and-reach/qos_check.py best_effort
python3 projects/p09_see-and-reach/qos_check.py reliable
```

Expected (mine, `results/qos.txt`, robot standing, other simulators running on the machine):

```
best_effort: 37 RGB, 48 depth, 17 pairs with the same stamp in 20 s
reliable: 193 RGB, 191 depth, 187 pairs with the same stamp in 20 s
```

The camera plugin's writer is RELIABLE (`ros2 topic info -v /camera/depth/image_raw`) and publishes at 10 Hz of simulated
time. A 640 × 360 depth image is 0.9 MB (4 bytes a pixel) and travels as many fragments; a best-effort reader drops the
whole image when one fragment is lost, so on a loaded machine most images never arrive.

Check: with `reliable`, the pair count is close to 10 per second of simulated time (the real-time factor was 0.98 here).

### 4. Walk to a start pose and look at one frame

```bash
python3 src/go2_nav_sim/scripts/go_to_goal.py 4.0 -1.0 1.5708
mkdir -p ~/p09
python3 projects/p09_see-and-reach/snapshot.py ~/p09/s1.npz
python3 projects/p09_see-and-reach/detect.py ~/p09/s1.npz
```

The first command walks to (4.0, -1.0) facing north, with B about 4 m ahead. It prints one `RESULT` line; mine, from A, was

```
RESULT SUCCEEDED  sim_time 48.6 s  ground-truth final error 0.19 m  final pos (3.95, -1.18)
```

(I ran this one before setting the yaw tolerance; it arrived facing +81 deg, close to the goal heading, so the default
did no harm.)

Read `final pos` before you go on. Nav2 declares success within 0.25 m of the goal on AMCL's estimate, so some true error
is normal: with the yaw tolerance from "Before you start", all 10 of my walks in that session succeeded (lines 4 to 8 of
`results/latest/walks.txt` and the five in `results/latest/trials_output.txt`), with true final errors of 0.21 to 0.36 m,
and so did the 12 walks of my later check (`results/cutfix/results.txt`, 0.09 to 0.31 m). With the stack's default of
0.3 rad a learner saw 13 of 15 walks end `RESULT FAILED`, with true final errors of 0.30 to 3.77 m (step 7 explains
why). A failed walk leaves the robot wherever it gave up. That is fine for
this project as long as the robot is more than 1.5 m from B = (4.0, 3.0), and, for a start that is meant to search, the
marker is not already in view. If not, run the same `go_to_goal.py` line again.

My frame from this walk:

```
s1.npz: 674 px, bearing +9.0 deg, range 3.875 m   true: bearing +8.8 deg, range 3.898 m
```

and my earlier frame in `results/frames/s1_start.npz`, taken after two failed Nav2 attempts left the robot at
(4.45, -1.29) facing 127 deg, which `detect.py results/frames/s1_start.npz` reproduces:

```
s1_start.npz: 617 px, bearing -31.1 deg, range 4.033 m   true: bearing -32.6 deg, range 4.072 m
```

Check: bearing within about 2 deg and range within about 0.15 m of the truth while the marker is 3 to 4 m away ("Range
from the depth image" below explains the range error). If you get `no marker`, B is outside the 69 deg field of view:
`true: bearing` tells you which way. With a yaw tolerance of 3.14 Nav2 never turns to the goal heading, so the robot
faces the way it arrived (mine: +81 deg for a goal of +90). `python3 projects/p09_see-and-reach/face.py 1.5708` turns it
on the spot to face north on ground truth, and you can take the snapshot again. `face.py` also prints the distance to B,
with a `WARNING` when it is under 1.5 m. Also check that Nav2 has gone quiet:

```bash
timeout 5 ros2 topic hz /cmd_vel
```

prints nothing.

### 5. Choose the colour thresholds from pixel counts

```bash
python3 projects/p09_see-and-reach/thresholds.py projects/p09_see-and-reach/results/frames/{at_A,bricks,s1_start,s1_end}.npz
```

Expected (`results/thresholds.txt`):

```
frame            S120/V100 S120/V140 S120/V160 S120/V180 S150/V100 S150/V140 S150/V160 S150/V180 S170/V100 S170/V140 S170/V160 S170/V180
at_A.npz               511         0         0         0        73         0         0         0         0         0         0         0
bricks.npz           69909       279         0         0     45158        17         0         0     17103         0         0         0
s1_start.npz         14758       707       617       617      6201       682       617       617      1163       647       609       609
s1_end.npz           22840     22686     22525     22525     22685     22685     22524     22524     22525     22525     22521     22521
```

Each number is the count of pixels with hue in the red band (OpenCV hue ≤ 10 or ≥ 170) and saturation and value at least
the column's thresholds. `at_A` and `bricks` contain no marker, only the brick-textured boxes; `bricks` was taken 1.2 m from
the brick box. `s1_start` has the marker 4 m away and the brick box in view; `s1_end` has the marker 0.48 m away. Every
column with value ≥ 160 is 0 on both brick frames and keeps the marker (617 pixels at 4 m), so `seek.red_mask` uses
saturation ≥ 150 and value ≥ 160. My first choice, saturation ≥ 170 and value ≥ 100, came from `at_A` alone and passed
17103 brick pixels in `bricks` ("If it goes wrong").

Check: the S150/V160 column is 0, 0, 617, 22524. These are my frames in `results/frames/`; your runs write to `~/p09`, so
the table stays the same after steps 6 to 9.

### 6. Run the servo once

From where step 4 left the robot:

```bash
python3 projects/p09_see-and-reach/see_and_reach.py --name my_s1
```

Expected (my latest run, from (3.85, -1.10) facing +72 deg with B 17 deg to the left):

```
[INFO] [...] [see_and_reach]: looking for the red marker; stop at 0.5 m from its centre; log -> /home/you/p09/my_s1.csv
RESULT REACHED my_s1  time 17.8 s  estimated range at stop 0.495 m  true range 0.496 m  error -0.004 m  true bearing -4.6 deg  base at (3.95, 2.23)
```

The node exits by itself and writes its log to `~/p09/my_s1.csv`. `time` is simulated seconds from the first image pair to
the stop; `true range` is measured from ground truth 2 s after the stop, once the gait has settled; `error` is
`true range - 0.5`. The CSV has one row per image pair with the phase (`search`, `turn`, `approach`, `stop`), the measured
bearing and range, the command, and the true pose, bearing and range.

Check: `RESULT REACHED`, error within ±3 cm and true bearing within ±5 deg. The bearing tolerance is wide because the body
yaws with every step. In `my_s1.csv` the true heading inside 2 m of B, minus its straight-line trend, has a standard
deviation of 2.2 deg and swings 7.7 deg peak to peak at 2.0 Hz (the trot), and the robot stops wherever in that swing the
range crosses 0.5 m. The bearing the camera measured at the stop was -0.5 deg; the -4.6 deg is the body settling 2 s later.

### 7. Run all five start poses

```bash
bash projects/p09_see-and-reach/trials.sh
```

It walks to s2, s1, s5, s4 and s3 in that order. The first walk starts wherever the robot stands; every later walk starts
next to B, where the previous run stopped, and crosses the arena. `trials.sh` first sets the yaw tolerance of "Before you
start", then tries Nav2 up to three times per pose. Then `face.py` turns the robot on the spot to the start heading, because
Nav2 leaves it facing the way it arrived. Before `trials.sh` had that step, a learner's s5 started at (4.18, 0.17) facing
+106 deg with B 14 deg to its right, already in view, and did no search. After the turn it takes a snapshot, prints the
`detect.py` line for it, runs the servo and takes a second snapshot. Everything goes to `~/p09`: `s1.csv` to `s5.csv`,
`s1_start.npz`, `s1_end.npz` and so on, and the RESULT lines are appended to `~/p09/trials.txt`. Set `P09_DIR` to use
another directory.

My latest run, with the code as it is now, took 5 min 37 s of wall time for the five starts; every walk succeeded at the
first try. The lines it printed, without the snapshot lines (`results/latest/trials_output.txt`):

```
== s2: walk to 2.0 -1.0 0.0
RESULT SUCCEEDED  sim_time 24.0 s  ground-truth final error 0.28 m  final pos (2.23, -0.85)
face: yaw -2.0 deg (asked +0.0), 4.13 m from B
s2_start.npz: no marker   true: bearing +70.3 deg, range 4.033 m
RESULT REACHED s2  time 22.1 s  estimated range at stop 0.499 m  true range 0.504 m  error +0.004 m  true bearing +1.4 deg  base at (3.61, 2.32)
== s1: walk to 4.0 -1.0 1.5708
RESULT SUCCEEDED  sim_time 29.5 s  ground-truth final error 0.26 m  final pos (3.88, -0.78)
face: yaw +88.4 deg (asked +90.0), 3.85 m from B
s1_start.npz: 847 px, bearing -2.2 deg, range 3.513 m   true: bearing -2.3 deg, range 3.569 m
RESULT REACHED s1  time 16.3 s  estimated range at stop 0.500 m  true range 0.497 m  error -0.003 m  true bearing -3.9 deg  base at (3.91, 2.23)
== s5: walk to 4.8 0.0 3.1416
RESULT SUCCEEDED  sim_time 27.0 s  ground-truth final error 0.29 m  final pos (4.63, 0.24)
face: yaw -178.1 deg (asked +180.0), 2.74 m from B
s5_start.npz: no marker   true: bearing -82.2 deg, range 2.689 m
RESULT REACHED s5  time 25.4 s  estimated range at stop 0.497 m  true range 0.490 m  error -0.010 m  true bearing +0.2 deg  base at (4.21, 2.26)
== s4: walk to 1.0 2.5 -1.5708
RESULT SUCCEEDED  sim_time 22.2 s  ground-truth final error 0.28 m  final pos (1.25, 2.37)
face: yaw -91.1 deg (asked -90.0), 2.69 m from B
s4_start.npz: no marker   true: bearing +108.5 deg, range 2.766 m
RESULT REACHED s4  time 17.4 s  estimated range at stop 0.497 m  true range 0.492 m  error -0.008 m  true bearing +0.5 deg  base at (3.24, 2.85)
== s3: walk to -1.0 1.0 3.1416
RESULT SUCCEEDED  sim_time 37.3 s  ground-truth final error 0.24 m  final pos (-0.81, 1.15)
face: yaw -177.1 deg (asked +180.0), 5.07 m from B
s3_start.npz: no marker   true: bearing -163.2 deg, range 5.343 m
RESULT REACHED s3  time 30.4 s  estimated range at stop 0.495 m  true range 0.493 m  error -0.007 m  true bearing -0.5 deg  base at (3.28, 2.72)
```

Check: five `RESULT REACHED` lines in `~/p09/trials.txt` (and no `SKIP` left unrepeated), every `face:` line more than
1.5 m from B, and `no marker` for s2, s3, s4 and s5: B starts outside the field of view there, so the node has to search.
If one of them shows a marker, Nav2 stopped far enough from the pose that the start heading points at B; run that start
again with `bash projects/p09_see-and-reach/trials.sh s5` (any names, in any order).

A start closer than 1.5 m to B is skipped with a `SKIP` line. Close to B the marker can enter the view at the image side
with its far rim still outside the image, which is the case the cut rule in "Range from the depth image" handles; the run
would still work, but it measures nothing about searching. In an earlier version, before the cut rule, Nav2 left the robot
0.71 m from B and the servo printed `RESULT REACHED s4  time 0.9 s ... true range 0.621 m ... true bearing +69.0 deg`.

Why the walks failed with the default yaw tolerance. A learner's session with the 0.3 rad default had 13 of 15 walks end
`RESULT FAILED` and 156 `GridBased: failed to create plan with tolerance 0.30` lines in the Nav2 log; s3 started 2.40 m
from B instead of 5.3 m, and one s5 was skipped. Every walk that started next to B failed. I recorded `/odom_gt` and
`/cmd_vel` at 5 Hz during one such walk, B to s5 with the default (`results/latest/walk_B_to_s5_yawtol0.3.csv`). The
robot reached (4.58, 0.28), 0.36 m from the goal, after 35 s. For the next 309 s it stayed 0.16 to 0.54 m from the goal
while the commanded turn rate changed sign 518 times; its heading never came closer than 74 deg to the goal heading of
180 deg. The controller logged `Failed to make progress` 14 times between spin, back-up and wait recoveries, and the
walk ended `RESULT FAILED  sim_time 338.3 s`. My reading is the mechanism of project 8: the goal needs both the position
(0.25 m, on AMCL's estimate) and the heading (0.3 rad). Close to the goal, Regulated Pure Pursuit turns on the spot
towards the goal heading; a trotting robot drifts while it turns (`face.py` moved the robot 0.18 m in one turn), so it
leaves the 0.25 m circle, the controller steers back along the path, and turning on the spot never counts as progress
(0.2 m in 20 s). Walks from B arrive heading roughly south or west, and the start headings four of the five starts ask
for differ from that by 90 deg or more. My Nav2 log for the whole session has 22 `Failed to make progress` lines, all
from the two slow walks with the default, and no `failed to create plan` line, so I cannot say where the learner's
planner failures came from; the walks that failed there had the same final symptom. Setting the tolerance to 3.14
removes the heading from the goal: the same walk from B to s5 then succeeded in 39.3 s. `face.py` does the turn
afterwards with a plain on-the-spot controller on ground truth, which does not care about a 0.25 m circle.

### 8. Score the runs and draw the figures

```bash
python3 projects/p09_see-and-reach/plot.py --dir ~/p09
```

It scores `s1` to `s5` and `s2_video` (after step 9) in `~/p09` and writes `~/p09/runs.png` and `~/p09/detection.png`; with
run names (`plot.py --dir ~/p09 my_s1`) it only prints their rows. Without `--dir` it reads my runs in `results/` and
rewrites `figures/` from them. My latest run (step 7 and step 9) printed

```
run       start x, y (m), yaw (deg)  B: range bearing  end   found(s) time(s) pairs  range err mean/RMS (m)  bearing err mean/RMS (deg)  closing speed at v_min (m/s)
s1              (+3.70, -0.84)  +88      3.57      -2  stop       0.0    16.3   158          +0.001 / 0.028                  +0.4 / 2.5                        0.042
s2              (+2.16, -0.70)   -3      4.03     +70  stop       1.5    22.1   205          -0.006 / 0.044                  +0.0 / 1.7                        0.033
s3              (-0.74, +1.17) -177      5.34    -163  stop       7.8    30.4   221          -0.009 / 0.059                  +0.6 / 2.3                        0.035
s4              (+1.36, +2.49)  -92      2.77    +109  stop       3.1    17.4   139          -0.007 / 0.037                  +0.3 / 2.4                        0.039
s5              (+4.75, +0.36) -178      2.69     -82  stop      11.6    25.4   140          -0.004 / 0.022                  +0.6 / 2.5                        0.039
s2_video        (+2.22, -0.63)   -1      3.93     +69  stop       1.4    21.8   203          -0.009 / 0.035                  +0.2 / 2.0                        0.033
```

and my first run, the one behind every figure on this page, is in [Results](#results). Check: every run ends in `stop`, and
the left panel of `~/p09/runs.png` shows each track ending on the dashed circle. In the right panel, a healthy run has its
points within a few centimetres of zero inside 2 m and fanning out beyond 3 m (mine: one s3 point at +0.53 m near 4.6 m, one
s4 point at -0.30 m near 2.5 m). Points well below zero close in mean the range was cut: the far rim was outside the image.
In my run from 0.92 m (Try this 1) the first three readings were 0.29, 0.16 and 0.10 m short at a true 0.75 m.

### 9. Record a video

First walk to the start and turn to its heading, in the first terminal, and wait until both commands have returned:

```bash
python3 src/go2_nav_sim/scripts/go_to_goal.py 2.0 -1.0 0.0
python3 projects/p09_see-and-reach/face.py 0.0
```

Then start the recorder in a second terminal:

```bash
python3 projects/common/record_cam.py ~/p09/see_and_reach.mp4 --topic /chase/cam/image_raw
```

run the servo in the first:

```bash
python3 projects/p09_see-and-reach/see_and_reach.py --name s2_video
```

and when it has printed its RESULT line, press Ctrl-C in the recorder's terminal. The recorder prints one line and exits:

```
/home/you/p09/see_and_reach.mp4: 229 frames
```

Check: `ffprobe -v error -show_entries format=duration -of csv=p=0 ~/p09/see_and_reach.mp4` prints a duration about 2 s
longer than the `time` in the RESULT line (the node holds a zero twist for 2 s before it prints), plus the seconds between
starting the recorder and starting the servo. My latest: 28.6 s for a `time` of 21.8 s with 5 s between the two starts,
960 × 540 at 10 fps (`RESULT REACHED s2_video  time 21.8 s ... error -0.002 m  true bearing -1.7 deg`). If you record
through the Nav2 walk as well, the video is mostly the walk: one learner got 128.1 s for a `time` of 17.9 s. If you start
the recorder from a script instead of a terminal, stop it with `kill -TERM`: I sent SIGINT to a recorder started with `&`
in a script, and it exited with an `RCLError` traceback instead of its one line (the file was still complete).

The video at the top of this page is an earlier recording, 31.5 s long for the 22.4 s run in Results, from which I cut the
first 4 s of standing with `ffmpeg -ss 4 -i in.mp4 -t 25 -c:v libx264 -crf 26 -pix_fmt yuv420p out.mp4`. I used the chase
camera because my first recording, from the spectator camera, was 10.7 s long for a 22.6 s run and showed the robot too
small to follow.

## How the code works

### Finding the marker

```python
def red_mask(rgb, s_min=150, v_min=160):
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    return ((h <= 10) | (h >= 170)) & (s >= s_min) & (v >= v_min)
```

OpenCV stores hue as 0 to 179 (degrees halved), and red is at both ends of that circle, so the test needs two hue bands. The
marker's pixels have hue 3 to 4, saturation about 200 and value 255 apart from the rim, where they blend with the dark
floor. The brick texture has red pixels with saturation up to 233 but value at most 142, which is why value separates them
and saturation does not (step 5).

```python
def largest_blob(mask, min_area=20):
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    ...
    return np.nonzero(labels == best)
```

The largest 8-connected region is the marker; anything smaller is ignored, and a region under 20 pixels counts as no marker.

### Bearing from the image column

Picture the image as a window 1 focal length (467.74 px) in front of the lens. A ray to the marker crosses the window at
column u; how far that column is from the centre column cx, measured in focal lengths, is the tangent of the angle to the
left.

In the optical frame (x right, y down, z forward) the pinhole model maps a point (X, Y, Z) to the column

$$u = c_x + f_x \frac{X}{Z}.$$

The point is L = -X to the left and Z ahead, so its bearing b (positive to the left, the ROS convention) satisfies

$$\tan b = \frac{L}{Z} = \frac{-X}{Z} = \frac{c_x - u}{f_x}
\quad\Rightarrow\quad b = \operatorname{atan2}(c_x - u,\ f_x).$$

Both arguments are in pixels, so b is a pure angle; no metric quantity is needed. At the left edge (u = 0) this gives
atan(320.5 / 467.74) = +34.4 deg, half the field of view. `see_and_reach.py` uses the mean column of the region's pixels.
The bearing is measured from the camera, 0.28 m ahead of `base_link`; the two bearings differ by less than a degree once the
marker is roughly ahead. Sign check that catches most bugs: put the marker on the left of the image (small u) and the
bearing must be positive, and the robot must turn left (positive `angular.z`).

### Range from the depth image

```python
def far_pixel(vs, us, depth, K):
    z = depth[vs, us]
    ok = np.isfinite(z)
    if not ok.any():
        return None
    z, us = z[ok], us[ok]
    dist = np.hypot(z, (K[0, 2] - us) * z / K[0, 0])
    i = int(np.argmax(dist))
    return float(dist[i]), int(us[i])

def marker_range(vs, us, depth, K, radius=R_MARKER):
    fp = far_pixel(vs, us, depth, K)
    return None if fp is None else fp[0] - radius
```

The depth image stores, per pixel, the distance z along the optical axis (not along the ray), and the optical axis is
horizontal here. From the bearing equation the same pixel lies L = (cx - u) z / fx to the left, so its horizontal distance
from the camera is

$$r(u, z) = \sqrt{z^2 + \left(\frac{(c_x - u)\, z}{f_x}\right)^2}.$$

The marker's pixels lie on a disc of known radius R = 0.4 m with centre C at horizontal distance d from the camera P. For
any point Q of the disc, the triangle inequality gives |PQ| ≤ |PC| + |CQ| ≤ d + R, with equality only for the point on the
ray from P through C, on the far side of C. So

$$d = \max_{\text{marker pixels}} r - R,$$

whatever the bearing, as long as that far point is in the image. The mean or the middle of the region would not work close
up, because the near half of the disc leaves the bottom of the image first.

Where the camera sees the floor. The bottom row (v = 359) looks down at an angle α with
tan α = (359 - 180.5) / 467.74 = 0.3816 (α = 20.9 deg). A ray at angle α below the horizontal meets a plane h below the
camera at the distance

$$z_{\min} = \frac{h}{\tan\alpha}.$$

For the floor, h = 0.25 m (step 2) and z_min = 0.66 m. The disc is not paper-thin: `marker()` in `make_arena.py` makes it a
cylinder 0.02 m tall, so its top face is 0.23 m below the camera and the bottom row meets it at 0.23 / 0.3816 = 0.60 m. I
missed this at first and wrote 0.26 m in Try this 2; the depth image settled it: row 359 reads 0.656 m on the floor in
`results/frames/at_A.npz`, and 0.594 to 0.604 m on the disc (median over the disc pixels of row 359) in
`results/frames/s1_end.npz` to `s4_end.npz`, taken with the camera 0.5 m from B.

The near half of the disc is cut off once d < 0.60 + 0.4 = 1.0 m (right panel of the figure below). The far rim stays in
view while d + R ≥ 0.60, that is down to d = 0.20 m, so the farthest pixel gives a true range all the way to the stop at
0.5 m. The body is not perfectly level: differentiating z_min with respect to the angle,

$$\frac{\partial z_{\min}}{\partial \alpha} = -\frac{h}{\sin^2\alpha} = -\frac{0.23}{0.127} = -1.81\ \text{m/rad} \approx -3.2\ \text{cm per degree},$$

so the 0.13 to 0.37 deg nose-up pitch I read from `/odom_gt` on the standing robot (four readings) moves the limit out by 0.4
to 1.2 cm. A learner's run lost the far rim at 0.213 m.

The same argument fails at the sides of the image, and this is where the code went wrong twice. If the far point of the disc
is outside the image, the maximum over the visible pixels is short: a learner's run started 0.93 m from B with only the edge
of the disc in view, read 0.305 m against a true 0.387 m and stopped there. `test_seek.py` has the synthetic version: a
disc 0.75 m away and 53 deg to the right reads 0.621 m. A range like this is only a lower bound, and the node must not walk
or stop on it.

My first fix flagged the range whenever the region touched the left or right column. It broke the normal approach: in my
step 6 run the robot stopped walking at 0.775 m and turned left and right at 0.2 rad/s for 186 s; in that time the true
range fell only from 0.78 to 0.74 m, and I stopped it with Ctrl-C.
The geometry shows why. At the bottom row the image is z_min cx / fx = 0.60 × 320.5 / 467.74 = 0.411 m wide on each side
of the axis. A disc centred d ahead and y to the side cuts the plane of that row in a chord that reaches

$$|y| + \sqrt{R^2 - (d - z_{\min})^2}$$

from the axis. With y = 0 the widest chord is R = 0.40 m, only 1.1 cm inside the image. With y = 0.05 m (3.7 deg of bearing
at 0.77 m, less than the gait's yaw swing in step 6) the chord touches the side whenever

$$\sqrt{0.16 - (d - 0.60)^2} \ge 0.361 \quad\Leftrightarrow\quad 0.43\ \text{m} \le d \le 0.77\ \text{m},$$

which starts exactly where my robot stalled. Touching the side was the wrong test. The right one follows from the
triangle-inequality argument: the distance r is largest at the far point, and if that point is outside the image the largest
visible r sits on the image border. My first version of `range_is_cut` therefore checked whether the farthest pixel itself
is in the first or last column. A centred disc at 0.72 m touches both sides but has its farthest pixel near column 320, and
`test_seek.py` checks both cases. A far point below the bottom row is not tested; for a centred disc it happens only inside
0.20 m, where the node stops with `RESULT LOST` (Try this 2).

That test passed on noise-free synthetic views and failed in Gazebo. A reader ran the near case of Try this 1 six times and
two runs stopped on a cut range: 0.514 m read for a true 0.581 m at a true bearing of -45 deg, and 0.688 m for 0.723 m at
-37 deg. In the stop frame of the second the region spans columns 428 to 639, but its farthest pixel was in column 629:
r was 1.0876 m there and 1.0873 m in column 639, 0.3 mm apart, against 7 mm of depth noise. The reason is geometric. Where
the far rim leaves the image, r along the region's far boundary is close to a maximum that is just out of view, so it is
almost flat: a flat function plus noise has its largest sample anywhere on the flat part. Even without noise the pixel
grid does it: in `cut_sweep.py` (`results/cut_sweep.txt`) the farthest-pixel test missed 176 of the 872 noise-free cut
views, because on the flat part a pixel short of the side can win by rounding. With 7 mm noise it missed 2002 of 2616
noisy cut views (three noise draws per view), and the old command would have stopped on a short range 267 times in 8433
noisy views at stop distances of 0.5 and 0.7 m.

Two changes fix it, and the first is the one that matters:

1. `command()` tests the bearing before the stop distance, so the robot never stops while the marker is more than
   0.25 rad off centre. That is enough because a cut range always comes with a large bearing. The far point lies on the
   bearing θ of the disc centre, at the column u = c_x - f_x tan θ, which is outside the image when

   $$|\tan\theta| > \frac{c_x}{f_x} = \frac{320.5}{467.74} = 0.685
   \quad\Leftrightarrow\quad |\theta| > 0.601\ \text{rad}\ (34.4\ \text{deg}).$$

   The bearing the node uses is that of the region's mean column, which is smaller, because only the part of the disc
   between the image side and its near edge is in view; the near half is also below the bottom row inside 1.0 m. Over the
   872 cut views of the sweep (0.4 to 1.6 m, bearings -60 to +60 deg in 1 deg steps) the smallest mean-column bearing was
   0.374 rad (21.4 deg), well above the 0.25 rad of `turn_first`, and the sweep counted no stop on a cut range.
2. `range_is_cut` compares the region's largest r in the side column with its largest r overall, and calls the range cut
   when they are within 3 cm. Two maxima of noisy samples differ by up to a few noise sigmas, and 3 cm is about four
   sigmas of the 7 mm noise. It flags all but 40 of the 2616 noisy cut views. Its only jobs now are the 0.2 rad/s floor
   on the turn and keeping a short range out of the `LOST` rule (The command, below), so a missed flag costs little.

`test_cut_region_is_flagged_with_depth_noise` adds the noise to three cut views (0.6, 0.75 and 0.9 m) and fails with the
old test or the old command. The general lesson: a test on the location of a maximum is only as stable as the maximum is
sharp. Test whether the boundary value comes close to the maximum, and do not let a decision depend on a flag that noise can
flip when a second, geometric condition can carry it.

The price of using the far rim is resolution at long range. A floor point at distance D is seen at the angle atan(h / D)
below the horizon, so at the row

$$v = c_y + f_y \frac{h}{D}, \qquad \left|\frac{dv}{dD}\right| = \frac{f_y h}{D^2}
\quad\Rightarrow\quad \Delta D \approx \frac{D^2}{h f_y}\ \text{per row}.$$

That is 7 mm at D = 0.9 m (the far rim at the stop), 0.17 m at 4.4 m and 0.39 m at 6.8 m. The far rim is one or two rows,
so the range is coarse far away and fine near the stop, where it matters. I first used the 98th percentile of the pixel
distances instead of the maximum, to ignore single noisy pixels; on synthetic views it read 4 to 8 cm short, because it threw
away the rim. The maximum is within 3 cm on the same views (`test_seek.py`), and the 7 mm depth noise moves it by about 1 cm.

On a real robot the picture changes in three ways. A real depth camera (stereo or time of flight) has holes and flying pixels
at edges, so the single farthest pixel is not trustworthy; you would fit the rim (a circle in the floor plane) to the
boundary pixels instead. The camera is not level on a walking body, so the back-projection needs the camera's attitude from
the IMU or from a fitted floor plane. And a real camera exposes colour and depth at different instants, so the stamps differ
(next section).

![Two camera frames with the detected region outlined in yellow, its mean column dashed and the farthest pixel marked with a cross. Left: B 4.07 m away at the right edge of the image, 617 pixels, bearing -31.1 deg against -32.6 true, range 4.03 m against 4.07; the brick box on the left passes no pixels. Right: B 0.48 m away, the near half cut off by the bottom of the image, bearing +0.5 deg, range 0.48 m](figures/detection.png)

*`figures/detection.png`: the start and end frames of run `s1` (`results/frames/s1_start.npz`, `s1_end.npz`).*

### Pairing the images

```python
img_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
self.sync = ApproximateTimeSynchronizer([Subscriber(self.n, Image, '/camera/image_raw', qos_profile=img_qos),
                                         Subscriber(self.n, Image, '/camera/depth/image_raw', qos_profile=img_qos)],
                                        queue_size=5, slop=0.02)
```

The colour and depth images come from the same Gazebo sensor and carry the same stamp, but they arrive as two messages and
not always together. The synchroniser calls `on_images` only with a colour and a depth image stamped within 0.02 s of each
other, so the depth pixels looked up for the red region belong to the same instant. Without it, a depth image 0.8 s older
than the colour image is possible: that is what my first snapshot got (stamps 146.037 and 146.837).

### The command

```python
def command(b, rng, stop=0.5, k_w=1.0, k_v=0.4, v_max=0.3, w_max=0.5, v_min=0.08, turn_first=0.25, cut=False):
    w = max(-w_max, min(w_max, k_w * b))
    if cut:
        return 0.0, math.copysign(max(0.2, abs(w)), b), False
    if abs(b) > turn_first:
        return 0.0, w, False
    if rng <= stop:
        return 0.0, 0.0, True
    return max(v_min, min(v_max, k_v * (rng - stop))), w, False
```

This is the v = k_ρ ρ, w = k_α α law of [project 4](../p04_go-to-pose/README.md) without the goal-angle term, with ρ and α
measured by the camera instead of computed from a pose estimate: turn rate proportional to the bearing, forward speed
proportional to the distance still to go. While the marker is more than 0.25 rad (14 deg) off centre the robot only turns,
so it does not walk an arc that takes the marker out of view, and it does not stop either: the bearing test comes before
the stop test because a range cut by the image side always has a bearing above 0.37 rad ("Range from the depth image").
My first version had the stop test first.

What the gains mean in time. Turning on the spot towards a fixed marker changes its bearing at the turn rate, db/dt = -w.
With w = k_w b,

$$\frac{db}{dt} = -k_w b \quad\Rightarrow\quad b(t) = b_0\, e^{-k_w t},$$

so k_w = 1.0 s⁻¹ is a time constant of 1 s, after the first 0.5 rad, where w is clamped at 0.5 rad/s and the bearing falls
linearly. Walking straight at the marker, dρ/dt = -v with ρ the range still to go above the stop:

$$\frac{d(\rho - \rho_s)}{dt} = -k_v (\rho - \rho_s) \quad\Rightarrow\quad \rho(t) - \rho_s = (\rho_0 - \rho_s)\, e^{-k_v t},$$

a time constant of 1 / 0.4 = 2.5 s. The command is clamped above at v_max = 0.3 m/s, which holds while
k_v (ρ - 0.5) ≥ 0.3, that is from ρ = 1.25 m outwards, and below at v_min = 0.08 m/s, reached at ρ - 0.5 = 0.2 m; without
v_min the exponential would never arrive.

Worked example, my step 6 run (`my_s1.csv`) from 3.85 m. The model predicts (3.85 - 1.25) / 0.3 = 8.7 s at full speed,
2.5 ln(0.75 / 0.2) = 3.3 s on the exponential, and 0.2 / 0.08 = 2.5 s at v_min: 14.5 s. The log shows 8.7 s at 0.3 m/s
(closing speed 0.297 m/s, so CHAMP tracks its top speed), 4.1 s on the exponential and 4.6 s at v_min, plus 0.4 s of
turning: 17.8 s. The gap is the slow end. At 0.08 m/s the true range closed at 0.043 m/s; it was 0.032 to 0.041 m/s over
the runs in Results and 0.033 to 0.042 m/s over my latest runs in step 8 (last column of both tables). A trotting gait
does not scale its stride down smoothly to nothing, so small commands are under-delivered; raising v_min would shorten
the approach and lengthen the coast after the zero twist.

`cut` is `range_is_cut()` from the range section: the region's largest distance is reached in the first or last image
column, so the far rim is outside the image. Then the robot only turns towards the marker, at no less than 0.2 rad/s so
that CHAMP does not stand still on a tiny command, and never walks or stops on that range. Once the far point is in view
the range is the real one and the normal law takes over. In a normal search this changes nothing: the marker enters at
the image side with a bearing of about 34 deg, where the turn rate is clamped at 0.5 rad/s either way.

Tuning order, if you change this robot or camera: first the search rate (slow enough that a marker crossing the view is
caught by at least two frames: at 0.4 rad/s and 10 Hz it moves 2.3 deg per frame through a 69 deg view), then k_w alone with
v = 0 until the turn settles without overshoot, then k_v and v_min with the marker straight ahead, and the stop distance
last.

`see_and_reach.py` adds three cases around `command`:

- no marker and none seen yet, or last seen more than 1 m away: turn left on the spot at 0.4 rad/s (`--search-w`), and give up
  after 40 s with `RESULT NOT_FOUND`;
- the marker vanishes when the last range was under 1 m: stop with `RESULT LOST` rather than walk on blind (a range from a
  region cut by the image side does not count as the last range);
- no image pair for 0.5 s of simulated time: a 10 Hz timer publishes a zero twist, because CHAMP keeps walking on the last
  command.

`rclpy.init(signal_handler_options=SignalHandlerOptions.NO)` keeps the ROS context alive on Ctrl-C, so the zero twist in the
`finally` block still goes out (project 1).

## Results

Five start poses and the video run, stack started once with `scripts/up.sh`. These runs are older than the cut rule in
`command` and the yaw tolerance in "Before you start". The cut rule and the bearing test before the stop change the
command only while the marker is more than 0.25 rad off centre with its far rim at the image side, or inside the stop
distance; in these runs that happens only when the marker enters the view during a search, more than 2 m away and about
34 deg off centre, where the old code also turned at the 0.5 rad/s limit. My latest run with the current
code (steps 7 to 9) ended all six runs `RESULT REACHED`, with errors of -0.010 to +0.004 m. The start poses are
where the robot actually stood (Nav2 did not always reach the pose, and this run was made before `trials.sh` called
`face.py`, so the headings are where Nav2 left them). The final range is ground truth, from the RESULT lines in
`results/trials.txt`. That file has two `s1` lines: the first (17.9 s, error -0.003 m) is from the first pass of
`trials.sh`; I ran s1 again later, which replaced `runs/s1.csv` and `frames/s1_*.npz`, so the table and every figure use the
last line (19.7 s, error -0.016 m), the one that matches `runs/s1.csv`.

| Run | Start (x, y), heading | B at start: range, bearing | Found after | Time to stop | True range at the end | Error | True bearing at the end |
|---|---|---|---|---|---|---|---|
| s1 | (4.45, -1.29), 127 deg | 4.07 m, -33 deg | 0.0 s (in view) | 19.7 s | 0.484 m | -0.016 m | +0.5 deg |
| s2 | (2.18, -0.70), -11 deg | 4.06 m, +78 deg | 1.9 s | 22.6 s | 0.491 m | -0.009 m | -1.6 deg |
| s3 | (-1.53, 0.44), -165 deg | 6.37 m, -170 deg | 7.2 s | 34.1 s | 0.499 m | -0.001 m | +1.7 deg |
| s4 | (0.92, 2.75), -105 deg | 3.19 m, +114 deg | 3.5 s | 18.9 s | 0.475 m | -0.025 m | -0.2 deg |
| s5 | (5.50, -0.14), -126 deg | 3.62 m, -122 deg | 9.6 s | 27.5 s | 0.495 m | -0.005 m | +0.4 deg |
| s2_video | (2.05, -0.78), -4 deg | 4.15 m, +71 deg | 1.5 s | 22.4 s | 0.492 m | -0.008 m | +0.2 deg |

All six runs reached the marker. The robot stopped 0.475 to 0.499 m from the centre of B, 0.1 to 2.5 cm closer than asked
(mean 1.1 cm closer), facing it within 1.7 deg. In s4 the last measurement was 0.489 m and the truth 2 s later 0.475 m; the
difference is the measurement error plus the distance walked after the zero twist, and I did not separate the two. Six runs
on one machine is a small sample.

`plot.py` also compares every image pair used for control with ground truth:

```
run       start x, y (m), yaw (deg)  B: range bearing  end   found(s) time(s) pairs  range err mean/RMS (m)  bearing err mean/RMS (deg)  closing speed at v_min (m/s)
s1              (+4.45, -1.29) +127      4.07     -33  stop       0.0    19.7   168          +0.011 / 0.048                  -0.1 / 3.6                        0.040
s2              (+2.18, -0.70)  -11      4.06     +78  stop       1.9    22.6   192          +0.011 / 0.055                  -0.1 / 2.6                        0.033
s3              (-1.53, +0.44) -165      6.37    -170  stop       7.2    34.1   269          +0.017 / 0.152                  +0.4 / 1.7                        0.032
s4              (+0.92, +2.75) -105      3.19    +114  stop       3.5    18.9   134          +0.016 / 0.037                  +0.4 / 3.7                        0.041
s5              (+5.50, -0.14) -126      3.62    -122  stop       9.6    27.5   157          +0.003 / 0.046                  +1.2 / 3.3                        0.033
s2_video        (+2.05, -0.78)   -4      4.15     +71  stop       1.5    22.4   183          +0.001 / 0.040                  +0.4 / 2.6                        0.035
```

The range error has an RMS of 3.7 to 5.5 cm in the runs that start within 4.2 m and 15 cm in s3, which starts 6.4 m
away. The right panel of the figure shows why: the error is a few centimetres inside 2 m and grows with the square of
the range, as ΔD ≈ D² / (h fy) predicts: -0.22 to +0.1 m at 4 m and up to +0.66 m at 5.8 m. The truth is taken from
`/odom_gt` at the moment the image pair is processed, not at its stamp, so some of the spread is image age. The bearing
error has a mean under 1.2 deg; its RMS of 1.7 to 3.7 deg is mostly, I think, the body yawing with each step (I did not
measure the gait's yaw separately).

![Left: the arena from above with the walls, boxes and cylinders in grey, marker B in red and the 0.78 m stop circle for base_link dashed; six ground-truth tracks from their start poses, each with an arrow for the start heading, all ending on the stop circle. Right: estimated minus true range against true range for every image pair; near zero inside 2 m, spreading to plus or minus 0.2 m at 4 m and up to +0.66 m at 5.8 m](figures/runs.png)

*`figures/runs.png`: ground-truth tracks of `base_link` (left) and the range error of every image pair (right). The camera
stops 0.5 m from the centre of B, so `base_link` stops on the dashed circle 0.78 m from it.*

The tracks are nearly straight once the marker is centred: the servo turns on the spot first and then walks a line. s3
starts with B 170 deg to its right; the search turns left, and B enters the field of view after about 190 - 34 = 156
deg. None of the starts has an obstacle between the robot and B; this node has no obstacle avoidance.

## Try this

1. Search towards the shorter side. In my latest s5 (step 7) B started 82 deg to the right. Turning left, the search had to
   turn 360 - 82 - 34 = 244 deg (4.26 rad) before B entered the 69 deg view, and it took 11.6 s: a real rate of
   0.37 rad/s against the commanded 0.4. Turning right it needs only 82 - 34 = 48 deg (0.84 rad), 2.3 s at that rate. Run
   it from s5, wherever the previous run stopped:

   ```bash
   python3 src/go2_nav_sim/scripts/go_to_goal.py 4.8 0.0 3.1416
   python3 projects/p09_see-and-reach/face.py 3.1416
   python3 projects/p09_see-and-reach/see_and_reach.py --name ex_s5_right --search-w -0.4
   python3 projects/p09_see-and-reach/plot.py --dir ~/p09 s5 ex_s5_right
   ```

   Before the third command, read the `face:` line. It must say more than 1.5 m from B and must not end in
   `WARNING: closer than 1.5 m`; if it does, the walk did not get away from B, and you repeat the first two commands. A
   learner who ran these lines with the default yaw tolerance got `RESULT FAILED ... final pos (3.23, 2.97)`, 0.93 m from
   B; the search then found only the edge of the disc and the run meant nothing. With the tolerance set, mine printed

   ```
   RESULT SUCCEEDED  sim_time 25.9 s  ground-truth final error 0.26 m  final pos (4.61, 0.17)
   face: yaw -178.1 deg (asked +180.0), 2.79 m from B
   RESULT REACHED ex_s5_right  time 16.9 s  estimated range at stop 0.498 m  true range 0.494 m  error -0.006 m  true bearing +0.6 deg  base at (4.24, 2.26)
   ```

   and `plot.py` found B after 2.2 s turning right against 11.6 s turning left for s5, from nearly the same start (B at -84
   and -82 deg). The 0.37 rad/s rate came from the left turn, so only the right turn tests it: (84 - 34) deg = 0.87 rad
   at 0.37 rad/s predicts 2.4 s, and the run took 2.2 s. Then make the node pick the side
   itself, for example from the sign of the last bearing it saw.

   To see why the 1.5 m rule exists, break it on purpose. I sent the robot to (3.5, 2.2), 0.92 m from B, faced it west and
   ran `see_and_reach.py --name ex_near_stop0.7 --stop 0.7 --search-w -0.4`. The marker entered at the right side of the
   image; the first five ranges read 0.471 to 0.674 m while the truth was 0.747 to 0.762 m, all inside the 0.7 m stop.
   The node turned on those frames and stopped only once the far rim was in view, at an estimated 0.699 m (true 0.700 m).
   A reader repeated this six times with the first version of the code, and two runs stopped on a cut range, 3.5 and
   6.7 cm short at true bearings of -37 and -45 deg ("Range from the depth image" has the cause). With the current code I
   ran it six more times (`results/cutfix/results.txt`; Nav2 left the robot 0.97 to 1.24 m from B): all six `REACHED`,
   errors -0.012 to +0.005 m, true bearings -3.3 to +0.4 deg. In five of them two or three frames inside the 0.7 m stop
   read 3 cm or more short of the truth, all at bearings of 29 to 34 deg, and the node turned on every one (column
   `phase` in `results/cutfix/near1.csv` to `near6.csv`).

   Those six began farther out than the reader's two wrong stops (about 0.75 and 0.90 m), so I ran four more (`near7` to
   `near10`, same file). `go_to_goal.py 3.6 2.3 3.1416` left the robot 1.13 and 1.07 m from B, and both runs ended
   `REACHED` within 4 mm of 0.7 m. Nav2 stops up to 0.25 m short on the near side, so I sent it to (3.75, 2.45) instead:
   it stopped 0.81 and 0.82 m from B. Both ended `REACHED` with the estimate within 1 cm of the truth (0.634 m for 0.634
   m, 0.624 m for 0.633 m), but 6.6 and 6.7 cm inside the stop. That is not a range error: in the first frame with the
   marker in view the true range was already 0.671 and 0.673 m, because the turn on the spot swings the camera, 0.28 m
   ahead of `base_link`, towards B. Before stopping, `near10` read eight cut ranges of 0.39 to 0.61 m (true 0.64 to 0.68
   m) at bearings of 0.42 to 0.58 rad; the node turned on every one and stopped on the first frame inside 0.25 rad. With
   the base closer than 0.7 + 0.28 = 0.98 m to B, turning alone can bring the camera inside the stop distance, so a
   start there can end inside it with no range error. The run still measures nothing about searching from a real start.

2. Stop closer than the camera can see. From where any run stopped 0.5 m from B (step 6 or 9), run

   ```bash
   python3 projects/p09_see-and-reach/see_and_reach.py --name ex_stop0.1 --stop 0.1
   ```

   You do not need to back the robot off first: it starts with the camera 0.5 m from the centre and walks forward. The far
   rim of the disc leaves the bottom of the image when the camera is about 0.20 m from the centre ("Range from the depth
   image" derives it), so the node can never measure 0.1 m. Mine printed

   ```
   RESULT LOST ex_stop0.1  time 5.2 s  estimated range at stop nan m  true range 0.198 m  error +0.098 m  true bearing -2.5 deg  base at (3.55, 2.83)
   ```

   and the last rows of `~/p09/ex_stop0.1.csv` read 0.218, 0.216 and 0.210 m (true 0.219, 0.214, 0.211 m) before the
   marker was gone. `estimated range at stop` is `nan` in a LOST line because the stopping image had no marker. The LOST
   rule stopped it; without that rule it would have searched by turning on the spot over the marker.

   Watch the pixel counts in the 12 rows before the final `lost` row (which has 0 pixels): 5813, 3491, 465, 2630, 2561,
   5410, 2989, 420, 4390, 498, 4567, 1037. The region flickers because the body pitches with each step; I logged
   `/odom_gt` at 20 Hz during this run and the pitch swung from 2.9 deg nose up to 1.0 deg nose down. At 3.2 cm per
   degree that moves the edge of the visible floor by about 12 cm, which is why runs end LOST anywhere from 0.21 m (mine
   and a learner's) to 0.25 m (my two earlier runs, with `--stop 0.2`). With `--stop 0.2` the margin is about 1 cm, and
   one nose-down frame could end the run `REACHED`; 0.1 m leaves no doubt.

3. Reproduce the brick false positive without the simulator:

   ```bash
   cd projects/p09_see-and-reach
   python3 -c "
   import numpy as np, seek
   z = np.load('results/frames/bricks.npz')
   for s_min, v_min in [(170, 100), (150, 160)]:
       blob = seek.largest_blob(seek.red_mask(z['rgb'], s_min, v_min))
       print(s_min, v_min, 'no blob' if blob is None else (len(blob[1]), round(seek.marker_range(*blob, z['depth'], z['K']), 2)))"
   ```

   Expected: `170 100 (1032, 0.39)` and `150 160 no blob`. With the old thresholds the node sees a 1032-pixel "marker"
   0.39 m away, already inside the stop distance, so it would stop on the spot and report REACHED 4.6 m from B. Then add
   a check that does not depend on colour: the marker lies on the floor, so each of its pixels should be at height h -
   (v - cy) z / fy ≈ 0 above it (h = 0.25 m). Reject a region whose median height is above 0.08 m. Answer: the brick
   region in `bricks.npz` has median height 0.142 m; the marker has 0.024 m in `s1_start.npz` (4 m away) and 0.020 m in
   `s1_end.npz`. The 0.02 m is real: the disc's top face is 0.02 m above the floor. Testing only that the region is
   below the centre row does not work: the brick region spans rows 233 to 259, all below row 180. Far away, a 1 deg
   pitch of the body moves the height of a point 4 m out by 7 cm, so keep the threshold loose.

## If it goes wrong

| Symptom | Cause | Fix |
|---|---|---|
| The node prints its first log line and then nothing; the CSV stays empty | The image subscriptions used `qos_profile_sensor_data` (best effort). In 20 s one test received 31 colour images and 1 depth image, so the synchroniser never had a pair | Subscribe RELIABLE, as `see_and_reach.py` does; check with `qos_check.py` (step 3) |
| `RESULT REACHED ... true range 4.708 m` with the robot standing at the brick box | My first thresholds (saturation ≥ 170, value ≥ 100) passed the brick texture seen from close up; the node walked to the box and stopped when the "marker" read 0.5 m | Value ≥ 160, chosen from `thresholds.py` on frames with and without the marker (step 5) |
| The range reads 3 to 9 cm short along the approach, and the robot stops further away than asked (+1.9 cm in my first run) | Range from the 98th percentile of the pixel distances instead of the maximum: it drops the far rim | Use the maximum (`marker_range`); `test_seek.py` fails at its 3 cm tolerance with the 98th percentile |
| `go_to_goal.py` prints `RESULT FAILED` after several minutes, often with the robot 0.2 to 0.5 m from the goal and turning back and forth; a learner saw true final errors of 0.30 to 3.77 m in 13 of 15 walks | The goal heading: with `yaw_goal_tolerance` 0.3 rad, Regulated Pure Pursuit turns towards it near the goal, drifts out of the 0.25 m circle and steers back, and turning never counts as progress (step 7) | `ros2 param set /controller_server general_goal_checker.yaw_goal_tolerance 3.14` ("Before you start"; `trials.sh` does it) and `face.py` for the heading. All 22 of my walks with it succeeded (`results/latest/`, `results/cutfix/`) |
| A start that should search finds B after 0.0 s | Nav2 stopped short and left the robot facing B; Nav2 sets the goal heading only at the goal | `face.py YAW` before the servo, as `trials.sh` does |
| `RESULT REACHED` after under 1 s with `true range` 0.6 m and `true bearing` near 70 deg | Code without the cut rule. The run started 0.71 m from B; only the edge of the disc was in view, its far rim was outside the image, so its range read 0.27 m | `range_is_cut` in `command`; start at least 1.5 m from B (`face.py` warns, `trials.sh` skips with a `SKIP` line) |
| `RESULT REACHED` with `estimated range at stop` 3 to 7 cm below `true range` and `true bearing` 35 to 45 deg, started within about 1 m of B | The first fix tested the column of the single farthest pixel. With 7 mm depth noise that pixel lands a few columns inside the image side, so the cut range was not flagged, and the stop test came before the bearing test. A reader got it in 2 of 6 runs of the Try this 1 near case | Test the bearing before the stop (`command`) and compare the side column's largest distance with the region's (`range_is_cut`); `test_cut_region_is_flagged_with_depth_noise` and `cut_sweep.py` show the old code failing |
| The robot stops walking about 0.75 m from B and turns left and right at 0.2 rad/s until you press Ctrl-C | My first cut rule flagged every region that touched the left or right column. Close to B a centred disc's near chord fills the bottom row and touches the sides ("Range from the depth image") | Test the farthest pixel, not the region: `range_is_cut`. `test_centred_disc_touching_the_sides_is_not_cut` fails with the old test |
| `RESULT REACHED` in Try this 2 instead of `LOST` | `--stop 0.2` is within about 1 cm of where the far rim leaves the image, and the gait's pitch moves that edge by about 12 cm | `--stop 0.1` |
| The robot turns on the spot for 40 s and prints `RESULT NOT_FOUND` | B is hidden behind an obstacle from that pose, or more than 8 m away (the depth camera's far clip; no depth means no range) | Start within 6.5 m of B with a clear line of sight |
| The video from `/spectator/cam/image_raw` is 10.7 s long for a 22.6 s run and the robot is hard to see | The recorder writes frames by their simulated time, so the spectator camera (960 × 540) cannot have delivered frames for the whole run; I did not measure its rate. The robot is small in its view of the whole arena | Record `/chase/cam/image_raw` (step 9) |
| `tee` in a script empties your log file | `tee /dev/stderr` reopens the file that stderr points to and truncates it | Capture the line in a variable and `echo` it, as `trials.sh` does |
