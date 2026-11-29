# 9. State estimation

| | |
|---|---|
| Goal | Estimate where the robot is without the simulator's help, check that the estimate has the right signs, and score it against ground truth. |
| Time | 3 h |
| Before you start | [Chapter 5](05-frames-and-tf2.md) (REP-103, `tf2_echo`) and [chapter 8](08-robot-and-sensors.md). Start the stack with `bash scripts/up.sh`; Tasks 1.2, 1.4, 2.1, 3.2, 3.3 and 4.1 need it running; the others work offline. |
| You will learn | the leg-odometry model and why CHAMP's version fails here; how the lidar odometry and the EKF build `odom` → `base_footprint`; a sign test you can rerun after any change; how to read ATE, RPE and AMCL error. |

Nav2 needs an `odom` to `base_footprint` transform that is smooth and does not jump. Simulation tutorials usually take it from
the simulator. This stack estimates it from the lidar and the IMU. The odometry never reads simulator ground truth; the stack
uses it once, to initialise AMCL ([chapter 10](10-mapping-and-navigation.md#33-the-ground-truth-shortcut-optional)), and otherwise only
to score the result.

## Task 1: Model leg odometry from the joints

### 1.1 Write down the stance-foot model

Objective: one equation for the base velocity from a foot on the ground.

A foot in stance does not move in the world. Its position in `base_link`, $\mathbf p_f(\mathbf q)$, comes from the joint angles
by forward kinematics, and it changes only because the base moves. Setting the foot's world velocity to zero gives the base
velocity in `base_link`:

$$
\mathbf v_b = -\boldsymbol\omega \times \mathbf p_f(\mathbf q) - J(\mathbf q)\,\dot{\mathbf q}
$$

where $\boldsymbol\omega$ is the gyro reading and $J = \partial\mathbf p_f/\partial\mathbf q$ is the 3 × 3 foot Jacobian of that
leg (column $i$ is $\mathbf z_i \times (\mathbf p_f - \mathbf o_i)$ for joint axis $\mathbf z_i$ at origin $\mathbf o_i$; module
[04](../modules/m04_kinematics/README.md) derives and tests it). With two or more feet down, average their estimates. The model
needs one more input: which feet are in stance. Real robots read it from foot force sensors or estimate it; nothing measures it
in this simulation.

`docs/img/c09-leg-odometry.py` guesses stance from geometry: CHAMP trots, so one diagonal pair (left-front with right-hind, or
right-front with left-hind) is on the ground at a time, and it is the pair whose feet are lower in `base_link`.

Check: in the equation, a foot that sweeps backwards under the body ($\dot{\mathbf p}_f$ along -x) gives a forward base
velocity.

### 1.2 Record joints, IMU and ground truth during a mission

Objective: one bag for the leg model and one for the scoring in Task 4.

```bash
scripts/record_bag.sh bags/mission                         # terminal 1: the full bag (Task 4.2, chapter 11)
ros2 bag record -o bags/legs /joint_states /imu/data /odom_gt /odom/raw /robot_description   # terminal 2
python3 src/go2_nav_sim/scripts/go_to_goal.py              # terminal 3: drive A to B with Nav2
```

```
[INFO] [1795849472.409316134] [basic_navigator]: distance remaining 1.12 m, recoveries 0
RESULT SUCCEEDED  sim_time 77.7 s  ground-truth final error 0.28 m  final pos (3.80, 2.80)
```

Stop both recorders with Ctrl-C after the result line.

```bash
ros2 bag info bags/legs | grep Topic:
```

```
Topic information: Topic: /robot_description | Type: std_msgs/msg/String | Count: 1 | Serialization Format: cdr
                   Topic: /odom_gt | Type: nav_msgs/msg/Odometry | Count: 4647 | Serialization Format: cdr
                   Topic: /odom/raw | Type: nav_msgs/msg/Odometry | Count: 5006 | Serialization Format: cdr
                   Topic: /joint_states | Type: sensor_msgs/msg/JointState | Count: 23230 | Serialization Format: cdr
                   Topic: /imu/data | Type: sensor_msgs/msg/Imu | Count: 9268 | Serialization Format: cdr
```

`/robot_description` is published once with Transient Local durability, so a recorder started after the robot still receives
it. This mission took 77.7 s, longer than the 54.8 s of run w2: for about the first 40 s Nav2 turned the robot and started and
stopped it before it walked steadily (left plot in Task 1.3).

Check: `/robot_description` count 1 and `/joint_states` about 250 per simulated second.

### 1.3 Compute leg odometry offline and compare

Objective: run the model of Task 1.1 on the bag and plot it against ground truth.

```bash
python3 docs/img/c09-leg-odometry.py bags/legs legs.png
```

```
standing, first 5 s: mean J(q)dq from the velocity field 0.279 m/s, from differentiated positions 0.020 m/s
samples 23228  duration 92.9 s  ground-truth path 13.50 m
leg forward velocity: mean 0.206 m/s vs ground truth 0.233 m/s while walking; RMSE 0.035 m/s (0.1 s bins)
leg + gyro path: final error 1.60 m (11.9 % of path), max 1.60 m
CHAMP /odom/raw: 5006 messages, path 0.00 m
```

![Left: forward velocity over the 93 s recording from ground truth and from the stance legs, which track each other at about 0.2 m/s once the robot walks, and CHAMP's /odom/raw flat at zero. Right: the paths from ground truth and from legs plus gyro yaw; the leg path drifts about 0.7 m backwards during the turns in place at the start, then runs parallel to the truth and ends 1.60 m away](img/c09-leg-odometry.png)

*The A-to-B mission of Task 1.2. Leg velocity is averaged over 0.1 s bins; the path integrates it with the integrated gyro yaw,
anchored on the true start. CHAMP's `/odom/raw` never leaves the origin.*

The legs read 12 % slow while walking (0.206 against 0.233 m/s). The guessed contact timing and foot slip during stance both
shorten the measured stride; this bag cannot separate the two. Integrated, the path ends 1.60 m from the truth after 13.50 m.
Most of that error comes from the first 40 s, while Nav2 turned the robot: by then the leg path is about 0.7 m behind the start,
and the true path is not.

A constant scale error like this is what VILENS (Further reading) models as a velocity bias on the leg-odometry factor and
estimates online.

Check: on the `standing, first 5 s` line, the value from differentiated positions is under 0.05 m/s.

Common mistakes: using the `velocity` field of `/joint_states` for $\dot{\mathbf q}$. The effort controller makes the joints
chatter, and with the robot standing still $J\dot{\mathbf q}$ from that field averaged 0.279 m/s, against 0.020 m/s from
differentiating the foot positions. The script differentiates positions. The leg-odometry chapter of the SLAM Handbook (2025) notes
that joint velocities are usually differentiated from encoders and are a noise source.

### 1.4 See why CHAMP's leg odometry fails here

Objective: find the missing input.

```bash
ros2 topic info /foot_contacts
```

```
Type: champ_msgs/msg/ContactsStamped
Publisher count: 0
Subscription count: 1
```

CHAMP's `state_estimation_node` subscribes to `/foot_contacts` and integrates the stance legs it is told about. Nothing publishes
contacts here: `sim.launch.py` sets `publish_foot_contacts:=false`, and the Gazebo contact node that would provide them used over
200 % of a core, so the patch removes it ([chapter 3](03-install-and-first-run.md#12-read-what-the-patch-changes)). With no
stance leg, `/odom/raw` stays at the origin (path 0.00 m in Task 1.3). The same missing contacts leave CHAMP's own
`base_footprint` to `base_link` at a constant 0.426 m, which is why this stack publishes that edge itself from the IMU and the
joint angles (`trunk_tf.py`, [chapter 8](08-robot-and-sensors.md), Task 1.2). Task 1.3 shows that the joints carry the motion;
what is missing is contact. Fixing that is a project of its own, so this stack uses the lidar.

Check: `Publisher count: 0`.

<a id="lidar-odometry"></a>

## Task 2: Run the lidar odometry

### 2.1 Find the estimator in the running graph

Objective: see the two nodes that produce `odom` → `base_footprint`.

```bash
ros2 topic hz -s /lidar_odom          # average rate: 9.796
ros2 topic hz -s /odom                # average rate: 50.000
ros2 param get /odom_ekf publish_tf   # Boolean value is: True
```

![Data flow of the estimator: lidar and IMU into lidar_odom.py, its six steps, the EKF and the consumers](img/c09-ch09-dataflow.png)
*Data flow from the sensors to the `odom` to `base_footprint` transform; ground truth only reaches the scoring scripts. EKF inputs as in `src/go2_nav_sim/config/ekf.yaml`.*

`src/go2_nav_sim/scripts/lidar_odom.py` registers each scan against a local map at the 10 Hz lidar rate. The EKF
(`robot_localization`, `src/go2_nav_sim/config/ekf.yaml`) fuses x, y and yaw from `/lidar_odom` with the gyro yaw rate from
`/imu/data` at 50 Hz and publishes the transform. The yaw in `/lidar_odom` is itself the integrated gyro (step 3 below), so the
gyro enters twice: once as a rate and once as an angle, which the EKF treats as independent. That alone would make its heading
covariance too small; the published one is in fact three to four times too large (median 3.5° against a real 0.9° to 1.1°
RMS), because `ekf.yaml` sets no process noise and robot_localization's default adds 0.06 rad² per second between lidar
updates. Either way the covariance says nothing about the heading. Nothing in this stack reads it (AMCL uses its own motion
noise, Nav2's controller ignores covariances), but a second filter or a pose graph that did would be misled
(`research/stack-improvements.md`, "What fusing the gyro twice costs"). Fusing the angle is what keeps the heading of `/odom` on
the one its x, y track was built with (`estimation.launch.py ekf_yaw:=lidar`, the default). With `ekf_yaw:=imu`, the setup of
earlier versions, no input measured yaw and the x and y updates moved it through the filter's correlations: over 9 missions
each, the EKF heading error was 4.4° RMSE against 0.82° with the lidar yaw, and AMCL's error 11.0 against 6.9 cm (the comment
in `estimation.launch.py`, from `research/stack-improvements.md`).

Check: `/lidar_odom` near 10 Hz and `/odom` at 50 Hz in simulation time.

### 2.2 Read the six steps

Objective: know what each step does and where its numbers come from.

1. The cloud is transformed into `base_footprint` through TF. With the default `base_tf:=legs` that frame is levelled by the
   IMU's roll and pitch and lies 1.2 cm under the real floor ([chapter 8](08-robot-and-sensors.md), Task 1.2), so a point's z
   is its height above the floor plus 1.2 cm, at every range, while the real trunk rocks by −2 to +3.6 degrees.
2. Points between 0.09 and 0.79 m in `base_footprint` (0.078 to 0.778 m above the real ground) and 0.5 to 12 m away are kept,
   then voxel-downsampled to 15 cm. With `base_tf:=champ` the frame is 0.21 m under the floor and not levelled, and
   `estimation.launch.py` uses 0.30 to 1.0 m instead; a level-only band then loses its 9 cm floor margin at
   $d = 0.09 / \tan\delta$, 1.4 m at the 3.6° of roll above.
3. Translation is predicted at constant velocity; the yaw increment is the integrated gyro. To check it on the bags of Task 4.1,
   I cut each bag into phases at the receive times of the `/cmd_vel` changes, turned each boundary into simulated time by taking
   the header stamp of the first `/odom` message received at or after it, and integrated `/imu/data` `angular_velocity.z` with the
   trapezoid rule over its header stamps (simulated time) inside each turn phase. Ground truth is the change of the unwrapped
   `/odom_gt` yaw, interpolated at the two boundaries. The gyro matched each turn in place to within 0.3°: 65.92° against
   65.89° and −63.64° against −63.67° in bag b, 108.66° against 108.41° and −111.79° against −111.56° in bag c. Over the 19 turns
   in bags a to h the largest gap was 0.50° (−76.14° against −75.64° in bag h). While the robot stands it does not stay that
   close (Task 4.1).
4. Gauss-Newton on point-to-line residuals against the local map, with Geman-McClure weights, solves for translation only and
   keeps yaw at the gyro prediction (`fix_yaw:=false` gives a full SE(2) solve). A prior toward the prediction is added only
   along directions the scan barely constrains (Task 2.3).
5. An update that implies more than 0.6 m/s or 0.8 rad/s (plus 5 cm or 0.05 rad of slack per scan) is rejected and the
   prediction is kept. After eight rejections in a row the local map is rebuilt from the next scan.
6. Points are added to the map only after 15 cm or 0.1 rad of motion, and only points within 12 m are kept.

![Side view of the Go2 with base_link, the lidar mount, base_footprint from trunk_tf.py 1.2 cm under the floor, CHAMP's constant base_footprint 0.426 m under base_link for comparison, and the crop band](img/c09-ch09-heights.png)
*Steps 1 and 2 in metres: the Menagerie Go2 posed by the closed-form IK of module 04 at the 0.216 m standing height; the lidar mount is from `urdf/go2_nav.xacro`, the 0.228 m from `tf2_echo` in chapter 8.*

Two threading details matter on a busy machine. The TF listener runs in its own thread, because a blocking lookup inside a
subscriber callback would starve the thread that delivers the transform. If a transform is slightly late, the node falls back to
the latest one instead of dropping the scan.

Check: you can say which step removes the floor rings of [chapter 8](08-robot-and-sensors.md), Task 2.2 (step 2, the 0.09 m lower bound),
and why it only works because of step 1 (the bound is in `base_footprint`, so it is a height above the floor only when TF puts
that frame on the floor).

### 2.3 Run the registration on a corridor

Objective: see the one case where step 4 needs its prior.

Each scan point is matched to a map point, and its residual is the distance along that map point's normal (point-to-line).
Geman-McClure weights with σ = 0.12 m limit the pull of outliers, and points on walls count more than points on blobs. With yaw
held at the gyro prediction, Gauss-Newton solves only for the translation. A prior toward the predicted translation is added
only along a direction that carries less than 0.02 of information per matched point. In the arena both directions carry about
0.13 per point, so the prior is off. Between two parallel walls the along-wall direction carries 0, and without the prior the
pose could slide along the corridor. The equations, the line of `registration.py` that computes each term, and the figures are
in [module 11's appendix](../modules/m11_state_estimation/README.md); the derivation is also below, under "Derivations behind the
estimator".

```bash
python3 -m pytest -q src/go2_nav_sim/test/test_registration.py -k corridor
```

```
.                                                                        [100%]
1 passed, 10 deselected in 0.70s
```

The test starts 0.3 m off along the corridor and 0.2 m across it. Registration corrects the across offset to under 2 cm and
keeps the along offset at the prediction to within 2 cm.

Check: `1 passed`. Then name the direction in which the scan alone cannot correct the pose (along the walls).

### 2.4 Run the unit tests

Objective: test the estimator's pieces without a simulator.

```bash
source env.sh
python3 -m pytest -q src/go2_nav_sim/test
```

```
.................................sss....                                 [100%]
37 passed, 3 skipped in 2.37s
```

`test_registration.py` (11 tests) checks that a 25 cm offset is recovered to under 2 cm from three poses, that a full SE(2)
solve recovers 0.05 rad, that 20 % clutter moves the result by at most 3 cm, that a scan with no overlap is reported as a
failure, that the corridor prior holds the along-wall estimate while correcting across, that the gyro integration is
independent of callback timing, the registration covariance, the tilt-compensated yaw rate and the gyro bias estimate.
`test_trunk_tf.py` checks the trunk height from the two stance feet at several tilts, that swing feet are left out, and the
rotation against SciPy. `test_estimation_launch.py` checks which inputs the EKF fuses for each `ekf_yaw` and `gyro_bias`, and
`test_frames_and_maps.py` that `lidar_odom.py` warns for each mismatched `base_tf` pair. The three skipped tests are the sign
test of Task 3, which drives the robot or reads a bag and runs only when asked.

Without `source env.sh` the same command prints 19 passed and 8 skipped: the tests that import `rclpy`, `rosbag2_py`, Nav2 or
the launch files skip themselves.

Check: 37 passed, 3 skipped.

## Task 3: Test the REP-103 signs

### 3.1 Read what the test checks

Objective: know the three conventions a wrong sign would break.

`src/go2_nav_sim/test/test_rep103_signs.py` reads `/cmd_vel`, `/odom`, `/odom_gt`, `/imu/data`, `/tf` and `/tf_static` from one
of two sources. Live, it drives the robot itself: 4 s forward at 0.25 m/s and 4 s counter-clockwise at 0.5 rad/s, with pauses,
and ends with zero velocity. From a bag, it reads the same topics, and each message takes the phase of the last `/cmd_vel`
before it: forward when only x is commanded, turn when only z is. The same three tests then run on either source:

| Test | REP-103 / REP-105 rule | Asserted |
|---|---|---|
| `test_forward_walk_raises_x` | x points forward | on `/odom` and `/odom_gt`: displacement along the heading > 0.3 m and mean forward velocity in the body > 0.1 m/s |
| `test_ccw_turn_raises_yaw` | z up, so a turn to the left is positive | unwrapped yaw change > 0.5 rad and mean `twist.angular.z` > 0.2 rad/s on both; mean gyro z > 0.2 rad/s |
| `test_only_the_ekf_publishes_odom_to_base_footprint` | each frame has one parent and one publisher | `odom` is the only parent of `base_footprint`; live, `odom_ekf` is the only `/odom` publisher; every `odom` → `base_footprint` transform equals the `/odom` pose with the same stamp in x, y (1 mm) and yaw (1 mrad) |

`/odom` carries its twist in the child frame `base_footprint` (REP-105), so its `twist.linear.x` is the forward speed. `/odom_gt`
does not: `gazebo_ros_p3d` publishes its twist in `world` (`<frame_name>world</frame_name>` in `sensors.xacro`). The test
rotates it into the body by the yaw before it averages. Without that, a robot walking forward while facing +y reads a world
x velocity near zero.

The last test compares transforms, not node names on `/tf`, because several nodes publish on `/tf` here (`ros2 topic info /tf -v`
lists them) and only one of them may publish this edge. It checks only transforms stamped at or before the last `/odom` message:
the EKF can put a transform on `/tf` before the `/odom` message with the same stamp arrives, and the run may end between the two.

Check: you can say which assertion a gyro mounted upside down would break (the gyro z in `test_ccw_turn_raises_yaw`).

### 3.2 Run it against the running stack

Objective: a pass in under a minute, with the robot standing in the open.

```bash
time python3 src/go2_nav_sim/test/test_rep103_signs.py
```

```
odom  forward: moved +0.87 m along its heading, mean body forward velocity +0.20 m/s

gt    forward: moved +0.89 m along its heading, mean body forward velocity +0.23 m/s
.
odom  ccw turn: yaw changed +1.84 rad, mean twist.angular.z +0.47 rad/s

gt    ccw turn: yaw changed +1.84 rad, mean twist.angular.z +0.46 rad/s
imu   ccw turn: mean angular_velocity.z +0.46 rad/s
.
parents of base_footprint: ['odom']; /odom publishers: ['odom_ekf']; odom->base_footprint transforms 599, not matching an /odom pose 0
.
3 passed in 13.72s

real	0m16.612s
```

The robot needs about 1 m of free space ahead. From A after `scripts/up.sh` there is room for this task, Task 3.3 and the
exercise in a row without reaching an obstacle.

Check: `3 passed`.

Common mistakes: running it through plain `pytest`. That collects it, finds neither a bag nor `GO2_LIVE_TEST=1`, and skips it
(the 3 skipped in Task 2.4), so a "pass" there tests nothing. Run the file directly.

### 3.3 Run it on a bag

Objective: the same test without a running robot, for example on a bag from another machine or from the real Go2.

Record while the live test drives (two terminals), stop the recorder with Ctrl-C, then point the test at the bag:

```bash
ros2 bag record -s mcap -o bags/signs /cmd_vel /odom /odom_gt /imu/data /tf /tf_static   # terminal 1
python3 src/go2_nav_sim/test/test_rep103_signs.py                                         # terminal 2
python3 src/go2_nav_sim/test/test_rep103_signs.py bags/signs                              # after Ctrl-C in terminal 1
```

```
odom  forward: moved +0.93 m along its heading, mean body forward velocity +0.20 m/s

gt    forward: moved +0.90 m along its heading, mean body forward velocity +0.23 m/s
.
odom  ccw turn: yaw changed +1.90 rad, mean twist.angular.z +0.48 rad/s

gt    ccw turn: yaw changed +1.90 rad, mean twist.angular.z +0.48 rad/s
imu   ccw turn: mean angular_velocity.z +0.47 rad/s
.
parents of base_footprint: ['odom']; /odom publishers: not in a bag; odom->base_footprint transforms 1631, not matching an /odom pose 0
.
3 passed in 7.63s
```

The live run during that recording printed +0.93, +0.90, +1.88 and +1.90 for the same four quantities. The bag holds 1631
transforms against 601 live because the recorder ran for 36 s, before and after the test.

Check: `3 passed` and the same signs as the live run.

Common mistakes: using a Nav2 mission bag. `bags/mission` from Task 1.2 has every topic, but Nav2's turns in place go both ways,
so the turn phase averages +0.08 rad/s and `test_ccw_turn_raises_yaw` fails although the signs are right. The bag needs one
forward walk and one left turn, commanded separately.

## Task 4: Score against ground truth

### 4.1 Live, while you drive

Objective: one line with ATE, yaw error and drift.

Restart the stack with `bash scripts/up.sh` first, even if it is already running: it puts the robot back at A and starts the
EKF from zero (a second run without the restart is shown under Common mistakes). Each `timeout` stops one `ros2 topic pub` after
that many wall-clock seconds, and the last line publishes zero, because CHAMP keeps walking on the last command:

```bash
python3 src/go2_nav_sim/scripts/odom_eval.py 30 &        # scores for 30 s: the moves, the stop and about 10 s of standing
timeout 4 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"    # turn left
timeout 10 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.25}}"   # walk forward
timeout 4 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: -0.5}}"   # turn back
ros2 topic pub -t 5 -r 10 /cmd_vel geometry_msgs/msg/Twist "{}"                         # stop
wait
```

```
samples 148  path 2.80 m  ATE RMSE 0.044 m  max 0.105 m  final 0.104 m  yaw err RMSE 1.39 deg  drift 3.72 % of path
```

That is run q1, the first of five I made on 2026-11-29, each from a fresh `scripts/up.sh` on the default stack (real-time
factor 0.96 to 1.00 by `gz stats` before and after, load average 14 to 35 on 32 threads, no `registration rejected` in
`logs/up_est.log`). The five printed ATE RMSE 0.044, 0.085, 0.047, 0.044 and 0.056 m and yaw err RMSE 1.39° to 1.97°. The
moves take about 19 s of wall clock in my bags (the three `timeout`s plus the start-up of each `ros2 topic pub`, from the
`/cmd_vel` receive times), so the 30 s window ends about 10 s after the stop command.

Why 30 s and not longer. In the same five runs a second `odom_eval.py 45`, started at the same moment, printed 0.122, 0.084,
0.113, 0.092 and 0.164 m and 1.80° to 4.81°. The extra 15 s are the robot standing while the gyro drifts (below), and that
alone pushed two of the five over 0.15 m. Run r, a fresh stack on the same machine on 2026-11-29, scored over 45 s at a real-time factor of 0.99 to 1.01
with no `registration rejected`, printed 0.182 m and 4.73° while its gyro drifted at −0.447 °/s. A 45 s window measures the
standing drift as much as the odometry; the 30 s window measures the walk.

0.5 rad/s is also the most the robot can turn: CHAMP clips yaw commands to 0.5 rad/s ([chapter 7](07-make-it-walk.md), Task 3).
At a factor of 0.5 the same 4 s command turns about half as far, so expect a different path length.

I recorded each run (`ros2 bag record -s mcap -o bags/q1 /cmd_vel /imu/data /odom /odom_gt /lidar_odom` in a second terminal,
kept running about 27 s past the stop) and split it into the motion and the standing after the stop command. Runs t41a and
t41b are two earlier fresh-stack runs of the same sequence, scored only over 45 s. The error has two parts, and they behave
very differently:

| Run | ATE RMSE, 30 s / 45 s window | Yaw error while moving, `/odom` / `/lidar_odom` (RMS) | Gyro while standing | `/odom_gt` yaw while standing | `/lidar_odom` position error while standing |
|---|---|---|---|---|---|
| q1 | 0.044 / 0.122 m | 1.10° / 0.23° | −7.30° in 28.2 s (−0.259 °/s) | −0.13° | 0.029 → 0.382 m |
| q2 | 0.085 / 0.084 m | 1.38° / 0.87° | +8.38° in 27.4 s (+0.306 °/s) | +0.16° | 0.171 → 0.218 m |
| q3 | 0.047 / 0.113 m | 1.79° / 0.49° | −9.19° in 27.2 s (−0.338 °/s) | −0.10° | 0.011 → 0.347 m |
| q4 | 0.044 / 0.092 m | 1.72° / 0.27° | −8.08° in 27.1 s (−0.298 °/s) | −0.07° | 0.024 → 0.301 m |
| q5 | 0.056 / 0.164 m | 1.23° / 0.26° | −12.16° in 28.0 s (−0.434 °/s) | −0.25° | 0.033 → 0.467 m |
| t41a | − / 0.072 m | 1.43° / 0.20° | −6.02° in 23.8 s (−0.253 °/s) | −0.03° | 0.039 → 0.198 m |
| t41b | − / 0.043 m | 1.32° / 0.37° | −5.01° in 25.8 s (−0.194 °/s) | +0.05° | 0.014 → 0.168 m |
| r | − / 0.182 m | − / 0.56° | −14.36° in 32.1 s (−0.447 °/s) | −0.23° | 0.018 → 0.581 m |

The standing columns integrate `/imu/data` from 2 s after the stop command to the end of the bag; the snippet further down
measures the same rate live.

- While the robot moves, the heading is mostly good. The integrated gyro in `/lidar_odom` stays within 0.2° to 0.5° RMS of
  ground truth in six of my seven runs. In q2 it counted 4° more turn than ground truth in the last turn: between 37.5 and
  39.5 s of simulated time its error went from −0.2° to −4.1° while ground truth turned 35°. That run had the largest 30 s
  score of the five (0.085 m, `max` 0.200 m). I did not trace the cause. `/odom` follows the lidar yaw with a lag. Its RMS error while moving was 1.1° to 1.8°,
  but at full rate (every message, not samples every 0.5 s) it peaked in the turns at −7.45° to +4.05° in t41a, −2.80° to
  +4.27° in t41b and −5.35° to +6.03° in q3; in t41a `/odom` minus `/lidar_odom` spanned −7.44° to +3.75°. Expect peak lags of
  about 2° to 7° in a 0.5 rad/s turn, which the RMS hides. Before the EKF fused the lidar yaw (`ekf_yaw:=imu`), the drift
  while moving was the large part: in the recorded bags a to c below, the EKF's yaw left the gyro as soon as the walk started
  and peaked at 7° to 10°, while the integrated gyro stayed within 1° of ground truth.
- While the robot stands after the stop, the gyro reads a rate that ground truth does not show, and both `/lidar_odom` and
  `/odom` turn with it. The scans are then matched at a drifting yaw, so the position drifts too: 0.05 to 0.43 m of growth in
  24 to 28 s in runs q1 to q5, 0.56 m in 32 s in run r. In a 45 s window the `final` and `max` of `odom_eval.py` are
  set in those seconds, not during the walk, which is why this task scores 30 s. The gyro bias estimator
  that would remove this (`estimation.launch.py gyro_bias:=true`) is off by default; the next paragraphs and
  "Failures worth knowing about" say why.

The standing rate was measured the same way on the older recordings, which are in `bags/` (not committed). Each holds
`/cmd_vel`, `/imu/data`, `/odom` and `/odom_gt`, and all but a also `/lidar_odom`; they were made with the earlier
`ekf_yaw:=imu` and `base_tf:=champ`, which do not change the gyro. The table integrates `/imu/data` from 2 s after the stop
command to the end of each bag (to the next turn in bag h), with the trapezoid rule over the header stamps. Stack age is the
simulated time at the first message of the bag: Gazebo starts its clock at zero when `scripts/up.sh` launches it.

| Bag | Stack age at start (s) | Standing (s) | Gyro yaw change | Gyro rate | `/odom_gt` yaw change |
|---|---|---|---|---|---|
| a | 31 | 26.9 | +1.93° | +0.072 °/s | +0.02° |
| b | 14 | 17.4 | +0.89° | +0.051 °/s | −0.05° |
| c | 13 | 26.6 | −3.01° | −0.113 °/s | +0.10° |
| e | 13 | 53.4 | −17.71° | −0.332 °/s | −0.01° |
| f | 14 | 119.2 | −24.86° | −0.209 °/s | −0.07° |
| g | 15 | 122.6 | −13.00° | −0.106 °/s | −0.06° |
| h | 15 | 118.5 | +33.16° | +0.280 °/s | −0.10° |

On a fresh stack the standing gyro rate, averaged over each standing period, was 0.05 to 0.33 °/s in size in these bags,
0.19 to 0.43 °/s in my seven runs of this task and 0.45 °/s in run r, with either sign (over the first 14 s in
bag h it was +0.42 °/s, and −0.509 °/s after one of its turns). Plan for about 0.05 to 0.5 °/s. After the first seconds it
held roughly steady while the robot stood: the three 30 s probes below read −0.226, −0.220 and −0.226 °/s after run f and
+0.291, +0.256 and +0.251 °/s after run h. In bag e, the fastest drift, the `/lidar_odom` position error grew from 0.053 m to
0.63 m over the 53.4 s the robot stood (my rescoring of the bag); replaying the pairing of `odom_eval.py` over a 45 s
window, which ends part-way through, gives a final error of 0.29 m.

To measure the standing rate on your own stack, leave the robot standing after the scored run and integrate the gyro over
30 s of simulated time:

```bash
python3 - 30 <<'EOF'
import sys, math, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
rclpy.init(); n = rclpy.create_node('stand_probe'); imu, gt = [], []
n.create_subscription(Imu, '/imu/data', lambda m: imu.append((st(m), m.angular_velocity.z)), qos_profile_sensor_data)
n.create_subscription(Odometry, '/odom_gt', lambda m: gt.append((st(m), yaw(m.pose.pose.orientation), m.twist.twist.angular.z)), 10)
while len(imu) < 2 or imu[-1][0] - imu[0][0] < float(sys.argv[1]): rclpy.spin_once(n, timeout_sec=0.1)
i, g = np.array(imu), np.array(gt); T = i[-1, 0] - i[0, 0]; d = math.degrees(np.trapz(i[:, 1], i[:, 0]))
print(f'sim {i[0,0]:.0f} to {i[-1,0]:.0f} s: gyro {d:+.2f} deg ({d/T:+.3f} deg/s, std {i[:,1].std():.4f} rad/s)  '
      f'/odom_gt yaw {math.degrees(np.unwrap(g[:,1])[-1] - g[0,1]):+.2f} deg, twist.angular.z mean {math.degrees(g[:,2].mean()):+.3f} deg/s')
EOF
```

```
sim 55 to 85 s: gyro -6.78 deg (-0.226 deg/s, std 0.0153 rad/s)  /odom_gt yaw -0.00 deg, twist.angular.z mean -0.249 deg/s
```

That is the first probe after run f. The last two fields come up again under Failures worth knowing about.

Expect the yaw error to differ by a few degrees from run to run.

Check: on a fresh stack, with the 30 s window, ATE RMSE under 0.12 m and yaw err RMSE under 3°. My five runs printed 0.044
to 0.085 m and 1.39° to 1.97°. Scored over 45 s the spread is wider: 0.043 to 0.164 m in my seven runs, 0.017 to 0.124 m and
2.35° to 5.75° in the seven older fresh-stack bags (a to c, e to h; printed, or replayed for bags a and e), and 0.182 m in run r. Where in that range a 45 s score lands depends on the standing seconds inside the
window (11.0 to 23.0 s in bags a to h) and on the rate the gyro settles at after the stop: bag b stood 14.3 s of the window
at +0.05 °/s and scored 0.017 m; bag e stood 23.0 s at −0.37 °/s (its rate from 2 s to 25 s after the stop; −0.332 °/s over all 53.4 s in
the table) and scored 0.124 m. If a 30 s score is above 0.12 m, first count `registration rejected` in `logs/up_est.log` (a
starved estimator, below); if there are none, record a bag and compare `/lidar_odom` with `/odom_gt` in the turns, as in run
q2.

Common mistakes: running the task twice on one stack. On one stack the first run, scored over a 45 s window,
printed ATE RMSE 0.019 m and drift 1.38 %. A second run without `scripts/up.sh` in between (`bags/ch09-task41-d`), from where the first had stopped, started with `/odom` 7.5°
off ground truth,
stood at 0.10 °/s of gyro drift, and printed

```
samples 216  path 1.76 m  ATE RMSE 0.087 m  max 0.192 m  final 0.143 m  yaw err RMSE 6.90 deg  drift 8.12 % of path
```

Its `/lidar_odom` position error grew from 0.06 m to 0.24 m in the 17.5 s it stood. Restart before each scored run.

A second mistake is trusting a number from a starved estimator. The same sequence scored over 45 s, in another session (real-time factor 0.56,
load average 113 on 32 threads), gave

```
samples 211  path 1.96 m  ATE RMSE 0.637 m  max 0.834 m  final 0.708 m  yaw err RMSE 11.54 deg  drift 36.12 % of path
```

Load alone does not cause this: run b had a similar factor and load (110 to 113) and scored 0.017 m. A starved estimator does
(see "Other processes starved the estimator" below), and its log then shows `registration rejected`; run b logged none. Check
`top` and `grep -c "registration rejected" logs/up_est.log` before trusting a bad number.

### 4.2 From a bag, for a whole mission

Objective: the standard numbers for the mission you recorded in Task 1.2.

```bash
python3 src/go2_nav_sim/scripts/bag_metrics.py bags/mission --json results/mission.json
```

```
{
  "duration_s": 66.0,
  "path_m": 11.38,
  "mean_speed_ms": 0.172,
  "odom_ate_aligned_cm": 1.8,
  "odom_ate_anchored_cm": 6.8,
  "odom_final_err_cm": 17.6,
  "odom_drift_pct": 1.55,
  "odom_yaw_rmse_deg": 1.1,
  "odom_yaw_final_deg": 2.42,
  "odom_rpe_1m_pct": 1.75,
  "amcl_rmse_cm": 4.2,
  "amcl_max_cm": 10.1,
  "amcl_updates": 163,
  "amcl_along_mean_cm": -2.35,
  "amcl_across_mean_cm": 1.13,
  "amcl_x_mean_cm": -2.34,
  "amcl_y_mean_cm": -1.02,
  "amcl_yaw_rmse_deg": 0.97,
  "amcl_rmse_first2m_cm": 7.8,
  "goal_error_m": 0.25,
  "goal_tolerance_m": 0.25
}
```

That is my mission n1 of 2026-11-29 (`scripts/run_mission.sh bags/n1`, which records the full bag and runs `go_to_goal.py`
as terminals 1 and 3 of Task 1.2 do), on the current defaults. The file is `docs/runs/run_n1.json`.

`bag_metrics.py` pairs every estimate with ground truth interpolated at the estimate's own timestamp. ATE aligned is the RMSE
after the best rigid SE(2) fit; ATE anchored aligns only the first pose and so keeps the drift; RPE is the error over 1 m
segments of travel (Sturm et al., IROS 2012, in their planar form). `odom_yaw_rmse_deg` is the heading error of `/odom` after
aligning the first pose. The `amcl_along` and `amcl_across` means split AMCL's average error into the direction of travel and
across it: a filter with no bias has both near zero, and here AMCL sat 2.35 cm behind the robot. Run w2 is the run the videos
show, recorded on the stack before its last changes (`base_tf:=champ`, `ekf_yaw:=imu`, stock AMCL noise, the 5 cm map); its
numbers are in `results/run_w2.json`, and the Nav2 output in `site/evidence/missions.txt`:

| Metric | Run w2, earlier stack | Run n1, current defaults |
|---|---|---|
| Time to goal (Nav2 result) | 54.8 s | 53.3 s |
| Path length | 11.6 m | 11.38 m |
| Distance to B at the end of the recording | 0.21 m | 0.25 m |
| Odometry ATE, SE(2)-aligned / anchored on the first pose | 1.1 cm / 2.5 cm | 1.8 cm / 6.8 cm |
| Odometry relative error over 1 m of travel | 1.6 % | 1.75 % |
| AMCL error at its updates | 10.8 cm RMSE, 21.8 cm maximum | 4.2 cm RMSE, 10.1 cm maximum |

![Run w2 trajectories of ground truth, odometry and AMCL in the arena, and position error over time](img/c09-ch09-run-w2.png)
*Run w2 from `site/data/runs/w2/run.json` (10 Hz, odometry anchored on the first pose): odometry 2.6 cm RMSE and 7.7 cm maximum, AMCL 12.0 cm RMSE at its 171 updates. `bag_metrics.py`, which interpolates ground truth at each estimate's stamp, reports 2.5 cm and 10.8 cm.*

![Bar charts of odometry error, AMCL error and final distance to B for runs w1 to w3](img/c09-ch11-runs.png)
*The three runs of the earlier stack, from `results/run_w1.json` to `run_w3.json`; run w3 ends 0.34 m from B, outside the 0.25 m tolerance drawn dashed. The current defaults are in the table above.*

Over my three runs on the current defaults (n1 to n3, `docs/runs/`) the odometry ATE after alignment is 1.8 to 2.2 cm over
11.4 m of path, the relative error over 1 m of travel 1.6 to 1.9 %, and the heading error 0.9° to 1.1° RMSE; the three runs
of the earlier stack gave 1.1 to 1.7 cm and 1.6 to 2.4 %. Read those numbers with care: the arena is small, so the 12 m local
map covers the whole room and the estimator behaves partly like localisation against a fixed map. Expect more drift in larger
or featureless spaces. The method has no loop closure, and its degeneracy threshold was chosen from two synthetic cases rather
than calibrated on real data. AMCL is 4.2 to 5.3 cm RMSE now, against 8.3 to 18.7 cm on the earlier stack; it is still the
larger error of the two. Most of the gain came from the EKF heading (11.0 to 6.9 cm over 9 missions each), the rest from AMCL's
smaller odometry noise and the finer maps (`research/stack-improvements.md`, "AMCL, open issue 3" and "AMCL, third pass"). The end distance to B mostly reflects Nav2's `xy_goal_tolerance` of 0.25 m: all three
runs stopped 0.24 to 0.25 m from B. In run w3 of the earlier stack it was 0.34 m: Nav2 stopped when AMCL, then about 10 cm
off, put the robot inside the tolerance.

Holding the last AMCL pose between updates and comparing it with a moving ground truth overstates AMCL's error, so
`bag_metrics.py` compares AMCL only at its own stamps.

![Six seconds of run w2: ground-truth x, the held AMCL pose as a staircase, and the error compared at every sample versus only at updates](img/c09-ch11-pairing.png)
*Why the pairing matters. On the 10 Hz export of run w2 (time axis: wall-clock seconds since the bag started), the held pose gives 13.1 cm RMSE over the run against 12.0 cm at the updates; `bag_metrics.py`, which interpolates ground truth at each AMCL stamp, reports 10.8 cm.*

<video controls muted playsinline src="../media/c09-ch09-lidar-odometry.mp4"></video>

*Run w2, lidar sweep and map panels of the dashboard (14 s): the robot turns in place toward the first plan, then starts walking while the SLAM map fills in.*

Check: your `odom_ate_aligned_cm` is a few centimetres, and `goal_error_m` is close to `goal_tolerance_m` (0.25). Above it means
AMCL was off when Nav2 stopped, as in run w3 above.

## Failures worth knowing about

- The gyro bias is not estimated by default. Yaw comes from the integrated gyro and the scan matching does not correct it, so any
  offset turns into heading drift, and while the robot stands that is the largest error left (Task 4.1). On fresh stacks
  the standing robot's gyro averaged about 0.05 to 0.5 °/s in size after a walk, with either sign, while ground truth moved
  0.25° or less: 0.05 to 0.33 °/s in bags a to c and e to h, 0.19 to 0.43 °/s in my seven runs of Task 4.1, 0.45 °/s in
  run r, and up to 0.51 °/s in bag h after a turn. It depends on what the robot did before it
  stood, not on the age of the stack. In one run I recorded 30 s of standing before any command and 19 s after the walk of
  Task 4.1: +0.023 °/s before, −0.124 °/s after (`bags/ba1`, 2026-11-29). In bag h the rate changed each time the robot came to
  rest and stayed put in between: +0.25 to +0.29 °/s over 90 s of standing, then after each 3 s turn and a stop +0.084, −0.509
  and −0.327 °/s over the next 32 to 40 s. The `/odom_gt` `twist.angular.z`, the body rate Gazebo reports for `base_link`, has
  the same mean as the gyro (−0.249 against −0.226 °/s after run f) while the `/odom_gt` yaw changes by 0.14° or less, and the
  IMU plugin adds only zero-mean noise of 2e-4 rad/s. So the offset is in the simulated trunk velocity, which shakes while the
  robot stands. `research/stack-improvements.md` ("The standing gyro offset has the same cause") tested one possible cause, but
  only for a robot standing before any command: the calf's collision box touches and leaves the floor many times a second,
  and when the foot contact was changed so that the box stayed off the floor, that before-motion offset dropped from up to
  2.9e-4 rad/s (0.017 °/s, the size of the +0.023 °/s of `bags/ba1` before the walk) to 0.7e-5 to 2.2e-5 rad/s (two starts
  per setting, so support rather than proof). The after-walk drift that dominates Task 4.1, 0.12 to 0.45 °/s, is 7 to 27 times
  that largest before-motion offset. It was not tested with the calf box off the floor, and its cause is still unexplained.

  An online estimator exists, off by default: `estimation.launch.py gyro_bias:=true` has `lidar_odom.py` compare the
  integrated gyro with the scan-matched yaw while the robot is still and subtract the difference per second. With a bias of
  0.005 rad/s injected on purpose it cut the odometry ATE of a mission from 32 to 2.6 cm. On Gazebo's own gyro it brought no
  gain over 3+3 missions (lidar heading error 0.64° against 0.32° RMSE, Welch p = 0.23), because the offset it learns standing
  is not the 1.0e-4 to 2.4e-4 rad/s seen while walking. On a real IMU, whose bias is a property of the sensor and drifts with
  temperature, the same test should be run again before choosing. Until then, restart with `bash scripts/up.sh` before Task
  4.1 and before recording a mission, and do not leave the robot standing longer than you need to: in bag e the drift moved
  the `/lidar_odom` position by 0.57 m in 53 s.
- The trunk tilt did not reach TF, now fixed. With CHAMP's estimator (`sim.launch.py base_tf:=champ`, the default of earlier
  versions) `tf2_echo base_footprint base_link` prints a constant (0, 0, 0.426), against a ground-truth base height of
  0.216 m, because CHAMP gets no foot contacts. A tilt of 3.6° then moves a point 3 m away by about 0.19 m in height. The fix is
  `trunk_tf.py`, the default since: roll and pitch from the IMU, height from the two lowest feet
  ([chapter 1](01-legged-robot-foundations.md#42-measure-base_footprint-to-base_link) derives it). Over interleaved missions it
  took the height error from 21.3 to 1.2 cm and the tilt error from about 0.8° to 0.07°, and put 3 more points of every
  hundred scan points on the mapped walls (`research/stack-improvements.md`, change 2). A gain in odometry ATE seen in the
  first six runs with it did not replicate over 36 later missions, so the transform is kept for what it does to the frame, not
  for the odometry.
- IMU samples arrived late. The IMU and point-cloud callbacks shared one thread. While a registration ran, IMU samples queued up and
  were then dropped from the next scan's integration window, so yaw was under-integrated during turns and the odometry
  diverged. The fix: integrate the gyro continuously into a cumulative yaw history, look it up by timestamp, and run the
  two callbacks in separate groups of a multi-threaded executor (ROS 2 guide: [Using callback groups](https://docs.ros.org/en/humble/How-To-Guides/Using-callback-groups.html)). Runs w1 to w3 use this version.
- Other processes starved the estimator. Orphaned `lifecycle_manager` processes from earlier runs ignore SIGTERM and spin at
  100 % CPU each. Scans then arrive late, the TF lookups fall back to stale data, registration is rejected and the odometry
  diverges. `scripts/stop.sh` escalates to SIGKILL. If the odometry log shows `registration rejected`, check `top` first.
  Task 4.1 shows a starved run.
- The rotation flipped. With a full SE(2) solve, the registration can jump to the 180-degree-flipped solution of the rectangular
  room when Nav2's spin recovery turns the robot (figure below). The recovery asks for up to 1.0 rad/s
  (`max_rotational_vel` in `nav2_params.yaml`); CHAMP clips that to 0.5 rad/s. The gyro was right all along, hence the
  translation-only solve. The cost: gyro bias is not corrected, which gives the standing drift of the first bullet in simulation
  and would need handling on hardware.
- A uniform prior biased every solution. The first version added the translation prior in all directions. A unit test showed
  the cost: with the prediction 25 cm off, the result landed 2.5 cm short of the truth, against 1 to 2 mm without the prior. The
  degeneracy-aware version removes that bias where the scan is informative.
- Planar ICP can slide along parallel walls. The first degeneracy test used an absolute eigenvalue threshold of 10, so the same
  geometry passed or failed depending on how many points the scan had. It is now per matched point (0.02), still a hand-picked
  number; a real deployment would add a second source such as the leg odometry of Task 1.

![Timeline of scan registrations and IMU samples, before with one thread and after with two callback groups](img/c09-ch09-callbacks.png)
*The late-IMU failure. Before, IMU callbacks waited behind registration in one thread; after, each sample goes into the yaw history at once. Schematic, durations not to scale.*

![Arena scan at the true yaw and turned 180 degrees, and the robust cost over yaw offsets with a second minimum at 180 degrees](img/c09-ch09-yaw-flip.png)
*The flipped rotation. Mean robust cost of the synthetic scan at (0, 0) over yaw offsets: 0.007 at the truth, 0.24 at 180°, and 0.004 at 180° for the outer walls alone, so a full SE(2) solve can settle in the flipped minimum.*

## Derivations behind the estimator

The tasks above use four results: the stance-foot velocity, the translation-only registration step, the way a heading error
turns into a position error, and the alignment inside ATE. Each is derived here with this robot's numbers. Values marked "my
run" come from two fresh starts of `sim.launch.py` and `estimation.launch.py` in a separate ROS domain (`ROS_DOMAIN_ID=92`) on
2026-11-29, real-time factor 0.99 to 1.01, no `registration rejected` in either log.

### The stance-foot velocity, step by step

A foot on the ground is a fixed point the body swings around. If you know where that point is relative to the body and how it
moves in the body, you know how the body moves. Write the foot's world position through the base pose $(\mathbf p_b, R)$:

$$
\mathbf p_f^{\,w} = \mathbf p_b + R\,\mathbf p_f(\mathbf q).
$$

Differentiate, with $\dot R = R\,[\boldsymbol\omega]_\times$ for the body-frame rate $\boldsymbol\omega$ that the gyro measures
and $\dot{\mathbf p}_f(\mathbf q) = J(\mathbf q)\,\dot{\mathbf q}$ by the chain rule:

$$
\dot{\mathbf p}_f^{\,w} = \dot{\mathbf p}_b + R\left(\boldsymbol\omega\times\mathbf p_f + J\,\dot{\mathbf q}\right).
$$

A stance foot that neither slips nor rolls has $\dot{\mathbf p}_f^{\,w} = \mathbf 0$. Multiply by $R^\top$ and write
$\mathbf v_b = R^\top\dot{\mathbf p}_b$ for the base velocity in `base_link`:

$$
\mathbf v_b = -\boldsymbol\omega\times\mathbf p_f(\mathbf q) - J(\mathbf q)\,\dot{\mathbf q}.
$$

Both terms are in m/s: rad/s times m, and m/rad times rad/s. The equation holds only if three things are true: the foot is
really in stance, the contact point does not move (no slip, and no rolling; module 11 measures a 12.5 mm rolling radius on the
MuJoCo foot), and $\dot{\mathbf q}$ is clean, which is why Task 1.3 differentiates positions.

Worked example, a turn in place at 0.5 rad/s. The front-left foot stands under its hip, at about
$\mathbf p_f = (0.1934,\ 0.142,\ -0.216)$ m in `base_link`: in the upstream URDF the hip joint is at (0.1934, 0.0465, 0) and the
thigh joint 0.0955 m further out, and the base stands 0.216 m high (the foot radius is ignored here). With
$\boldsymbol\omega = (0, 0, 0.5)$ rad/s,

$$
\boldsymbol\omega\times\mathbf p_f = \begin{bmatrix}-\omega\,p_y\\ \omega\,p_x\\ 0\end{bmatrix}
= \begin{bmatrix}-0.071\\ 0.097\\ 0\end{bmatrix}\ \mathrm{m/s}.
$$

The base does not translate, so $\mathbf v_b = \mathbf 0$ and the leg sweeps
$J\dot{\mathbf q} = -\boldsymbol\omega\times\mathbf p_f = (0.071, -0.097, 0)$ m/s, 0.12 m/s in size, half the 0.233 m/s of the walk in Task 1.3. Drop the gyro term and this foot alone
reports the base moving at 0.12 m/s while it turns on the spot. The right-hind foot of the same trot pair stands at about
$-p_x$, $-p_y$, so its term has the opposite sign, and the pair average cancels the gyro term. A pair-averaged estimate
therefore hides a missing or wrongly signed gyro term. Comparing the two feet of the pair shows it, because they then disagree
by $2\cdot 0.12 = 0.24$ m/s in every turn.

### The translation-only registration step

Each scan point is pulled toward the wall it lies on, but only across that wall, never along it. For a scan point
$\mathbf s_i$, its matched map point $\mathbf m_i$ with unit normal $\mathbf n_i$, the yaw $\hat\psi$ held at the gyro's and
the translation $\mathbf t$, the residual is the distance across the wall:

$$
r_i(\mathbf t) = \mathbf n_i^\top\left(R(\hat\psi)\,\mathbf s_i + \mathbf t - \mathbf m_i\right),
\qquad \frac{\partial r_i}{\partial\mathbf t} = \mathbf n_i^\top .
$$

Minimise $E(\mathbf t) = \tfrac12\sum_i w_i\,r_i^2$. Because $r_i$ is linear in $\mathbf t$, setting the gradient to zero gives
the step directly:

$$
\nabla E = \sum_i w_i\,\mathbf n_i\,r_i = \mathbf 0
\quad\Longrightarrow\quad
\underbrace{\Big(\sum_i w_i\,\mathbf n_i\mathbf n_i^\top\Big)}_{H}\,\Delta\mathbf t = -\sum_i w_i\,\mathbf n_i\,r_i .
$$

`registration.py` repeats this up to 12 times, each time with new matches and weights. The weight is Geman-McClure,
$w_i = \left(\sigma^2/(\sigma^2 + r_i^2)\right)^2$ with $\sigma = 0.12$ m, times a wall-likeness weight from the PCA of the map
neighbourhood: a point 0.12 m off its line counts 0.25, one 0.30 m off counts 0.019.

$H$ is the information about the translation. Its eigenvectors are directions and its eigenvalues say how strongly the scan
fixes each one. In a corridor every normal is $\pm\mathbf e_y$, so $H = \big(\sum_i w_i\big)\,\mathbf e_y\mathbf e_y^\top$ has
eigenvalue 0 along x, and nothing in the scan stops the pose sliding along the walls. The code adds the prior only along an
eigenvector whose eigenvalue divided by the number of matches is below 0.02; the arena gives about 0.13 per matched point in
both directions (Task 2.3), so the prior stays off.

Worked example, the covariance. The code returns $\Sigma_t = \mathrm{rms}^2 H^{-1}$. The first `pose=` line of chapter 10's
Task 1.1 had 280 matches and rms 0.013 m; with 0.13 per point, $H \approx 280\cdot 0.13 = 36.4$ in each direction and
$\sigma_t = 0.013/\sqrt{36.4} = 2.2$ mm. The real error is larger. Module 13 found the same kind of estimate, from its own scan matcher's Hessian, 3 to 6
times optimistic on this stack's bags, because the residuals of neighbouring points are correlated and the matches are
not exact.

### How a heading error becomes a position error

Walk a straight line with the compass a degree off and you end up beside the target, by about one part in 57 of the distance.
Over a segment of length $s$ with a constant heading error $\delta\psi$ the end lands $s\sin\delta\psi \approx s\,\delta\psi$
to the side: 1.75 cm per metre for 1°. Run n1's `odom_yaw_rmse_deg` of 1.1° and `odom_rpe_1m_pct` of 1.75 % (Task 4.2) are of
that size, $100\sin 1.1° = 1.9$ %, which suggests the heading carries most of the relative error there (my inference; splitting
the RPE into along-track and across-track parts would test it).

A constant gyro offset $b$ makes the heading error grow, $\delta\psi(t) = bt$, and for dead reckoning at speed $v$ the
cross-track error integrates to

$$
e(t) = \int_0^t v\,\sin(b\tau)\,d\tau \;\approx\; \frac{v\,b\,t^2}{2}.
$$

With the 1.0e-4 to 2.4e-4 rad/s seen while walking ("Failures worth knowing about") over run n1's 53.3 s and 11.38 m
($v = 0.214$ m/s) this is 3 to 7 cm. The lidar corrects the translation against its map, but it holds the yaw at the gyro's, so
a standing robot still drifts: every scan is turned by $\delta\psi$, and a wall point $r$ away is drawn $r\tan\delta\psi$ off,
0.42 m at 5 m after the 4.81° that the gyro integrated in 25 s of standing in my second run. The translation-only solve cannot
turn the scan back and settles where the turned scan fits best. In that run `/lidar_odom` went from (−0.89, 2.00, −15°) to
(−1.00, 2.21, −20°) in the 30 s the robot stood, 0.24 m, while its `rms=` grew from 0.037 to 0.102 m.

### The alignment inside ATE

Before measuring how far two trajectories differ, turn and slide one onto the other so that the start-up offset is not
counted. Find $R(\theta)$ and $\mathbf t$ that minimise $\sum_i\lVert R\mathbf p_i + \mathbf t - \mathbf q_i\rVert^2$ for
estimates $\mathbf p_i$ and ground truth $\mathbf q_i$ paired by time. The derivative in $\mathbf t$ vanishes at
$\mathbf t = \bar{\mathbf q} - R\bar{\mathbf p}$. With the centred points $\mathbf p_i' = \mathbf p_i - \bar{\mathbf p}$ and
$\mathbf q_i' = \mathbf q_i - \bar{\mathbf q}$ the cost becomes

$$
\sum_i\lVert R\mathbf p_i' - \mathbf q_i'\rVert^2
= \sum_i\left(\lVert\mathbf p_i'\rVert^2 + \lVert\mathbf q_i'\rVert^2\right) - 2\sum_i\mathbf q_i'^\top R\,\mathbf p_i',
$$

and since $\mathbf q'^\top R\,\mathbf p' = \cos\theta\,(\mathbf p'\cdot\mathbf q') + \sin\theta\,(p'_x q'_y - p'_y q'_x)$, the
best angle is

$$
\theta^\star = \operatorname{atan2}\Big(\sum_i\left(p'_{i,x}\,q'_{i,y} - p'_{i,y}\,q'_{i,x}\right),\ \sum_i\mathbf p_i'\cdot\mathbf q_i'\Big),
\qquad
\mathrm{ATE} = \sqrt{\frac1N\sum_i\lVert R(\theta^\star)\,\mathbf p_i + \mathbf t - \mathbf q_i\rVert^2}.
$$

"Anchored" skips the fit and lines up the first pose only. For scale: a heading error $\delta$ at the start, alone, on a straight
path of length $L$ gives errors growing from 0 to $L\delta$, an anchored RMSE of $L\delta/\sqrt3$ and an aligned RMSE of 0. Run
n1's 6.8 cm anchored over 11.38 m is what a start error of $0.068\sqrt3/11.38 = 0.010$ rad (0.59°) would give on its own, against
1.8 cm aligned. The anchored number is the one that matters for a robot that has to reach a goal; the aligned one isolates the
shape of the drift.

## Pitfalls and checks

Sign and frame conventions:

- REP-103: x forward, z up, a left turn raises yaw. Run the sign test of Task 3 after any change to a frame, a mount or a launch
  file, and keep a version that can fail (the Exercise).
- `/odom` gives its twist in `base_footprint`, `/odom_gt` in `world`. Compared without rotating ground truth by its yaw, a
  robot walking along +y looks stopped.
- A height in `base_footprint` is a height above the floor only with `base_tf:=legs` in both launch files. `lidar_odom.py`
  prints the band and the trunk height it found at start-up; read that line.

Units:

- Gyro rates are rad/s in the messages and `gyro_bias=` in the log; the tables here use °/s. −0.1925 °/s is
  −3.36e-3 rad/s.
- `odom_eval.py` prints ATE in metres, `bag_metrics.py` in centimetres (the `_cm` keys).

What healthy and broken look like:

| Signal | Healthy | Broken, and the usual cause |
|---|---|---|
| `/odom` yaw error against time | within about ±1° while walking, peaks of 2° to 7° in 0.5 rad/s turns (the EKF's lag, Task 4.1) | a straight ramp while standing (gyro offset; −0.19 °/s in my run); a jump near 180° (the flipped solution of a full SE(2) solve); a sawtooth (rejections and map rebuilds) |
| `/lidar_odom` position error | a few centimetres, slowly growing with the path | steps at each `registration rejected`; growth while standing (yaw drift, above) |
| `rms=` in the estimator log | 0.012 to 0.017 m standing at A, 0.042 to 0.053 m once the robot had walked away from it, in my two runs | elevated and jumping while the robot stands (between 0.037 and 0.102 m over 30 s in my run): the yaw is drifting |
| leg forward velocity (Task 1.3) | follows ground truth with a scale near 1 (0.206 against 0.233 m/s) | 0.28 m/s while standing (the joint `velocity` field used); zero (no stance detected) |

Quick sanity checks:

- `grep -c "registration rejected" logs/up_est.log` prints 0, and the `pose=` lines show `fails=0`.
- `ros2 topic hz -s /lidar_odom` is near 10 and `/odom` 50.
- On a fresh stack the 30 s score of Task 4.1 stays under 0.12 m and 3°. My run in domain 92, with the same moves, printed

  ```
  samples 148  path 2.86 m  ATE RMSE 0.036 m  max 0.070 m  final 0.006 m  yaw err RMSE 1.09 deg  drift 0.22 % of path
  ```

How to debug a bad score, in this order:

1. Check that the stack was fresh and the `gz stats` factor near 1.
2. Count `registration rejected`; if there are any, look for starved processes with `top`.
3. Run the sign test (Task 3.2).
4. Probe the standing gyro rate with the snippet of Task 4.1. A rate above about 0.1 °/s explains a drift while standing.
5. Record a bag and compare the `/lidar_odom` yaw with `/odom_gt` turn by turn, as for run q2.

## Exercise

Copy the sign test, change its turn to clockwise (`FORWARD, TURN = 0.25, -0.5`), and run the copy. Which test fails, and with
what numbers?

Answer: `test_ccw_turn_raises_yaw` fails at its first assertion; the other two pass.

```
odom  ccw turn: yaw changed -1.81 rad, mean twist.angular.z -0.45 rad/s
E           assert -1.808391551068846 > 0.5
1 failed, 2 passed in 15.43s
```

A clockwise turn lowers yaw under REP-103, so the failure shows that the test can tell the two directions apart. A test that
also passed with the sign flipped would check nothing.

## Go deeper

- [Module 11 · State estimation](../modules/m11_estimation/README.md) derives [the stance-foot velocity](../modules/m11_estimation/README.md#the-stance-foot-velocity)
  and checks it against MuJoCo's foot velocity to 1.0e-14 m/s, adds the rolling foot, and builds a contact-aided EKF with
  online gyro and accelerometer biases and the invariant EKF on the Go2's trot. Its section
  [what the legs and the IMU cannot tell](../modules/m11_estimation/README.md#what-the-legs-and-the-imu-cannot-tell) shows that
  absolute position and yaw are unobservable from legs and IMU alone, which is why this chapter's gyro offset needs the lidar
  or a bias estimate, and [its scoring section](../modules/m11_estimation/README.md#scoring-ate-with-umeyama-alignment-rpe) is
  the 3-D version of the ATE and RPE above.
- [Module 11's appendix](../modules/m11_state_estimation/README.md) writes step 4 of Task 2.2 out term by term against
  `registration.py`.
- [Module 13 · Localization and mapping](../modules/m13_slam/README.md) adds what this estimator lacks: keyframes, a pose graph,
  loop closure and robust kernels, run on bags w1 to w3, with the information of each scan match checked by NEES.
- [Module 06](../modules/m06_sensors/README.md#static-gyro-bias) works out how long to average a static gyro bias, and
  [module 15](../modules/m15_navigation/README.md#gyro-bias-at-rest-and-what-it-does-to-the-route) what that average does to a
  route walked on the estimate.

## Further reading

- Bloesch et al., "State estimation for legged robots: consistent fusion of leg kinematics and IMU", RSS 2012: https://www.roboticsproceedings.org/rss08/p03.html
- Camurri et al., "Pronto: a multi-sensor state estimator for legged robots in real-world scenarios", Frontiers in Robotics and AI 2020: https://doi.org/10.3389/frobt.2020.00068, code in `ori-drs/pronto`
- Wisth et al., "VILENS: visual, inertial, lidar, and leg odometry for all-terrain legged robots": https://arxiv.org/abs/2107.07243

Next: [10. Mapping and navigation](10-mapping-and-navigation.md)
