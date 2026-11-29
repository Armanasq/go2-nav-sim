# Stage 7. State estimation

At the end of this stage the Go2 knows how far it has turned and walked from its own sensors: the gyro, the commands it sent,
its leg joints and its lidar. Each source is tried on its own first, then the scan registration of the stack is taken apart
step by step (two still scans, a translation, a rotation, scans while walking), then the running estimator is scored as a
whole: the lidar odometry, a Kalman filter written from scratch, the EKF, the published TF, a Nav2 mission, two laps back to
the start, and a corridor where the lidar cannot see along the walls. Every number is scored on Gazebo's ground truth
(`/odom_gt`), which no estimator here reads.

Most of the machinery exists already and is reused, not copied: the leg model of
[chapter 9, Task 1](../../docs/09-state-estimation.md#task-1-model-leg-odometry-from-the-joints), the registration of
[module 11](../../modules/m11_state_estimation/README.md) (`src/go2_nav_sim/scripts/registration.py`), the lidar odometry and
EKF of `estimation.launch.py`, the sign test and `bag_metrics.py` of chapter 9, and the p03 `Follower` for the laps. This stage
adds the experiments around them, a Kalman filter, two worlds and one acceptance test per task.

Run everything from the repository root:

```bash
cd go2-nav-sim
source env.sh
python3 -m pytest -q tasks/s07_state-estimation/tests       # 12 tests, no simulator
python3 tasks/s07_state-estimation/run.py all               # every task; or one id, e.g. run.py 7.08
```

`run.py` starts the simulator and `estimation.launch.py` when they are not running (logs in `logs/`), restarts them when a task
needs the robot fresh on marker A or another world, and starts Nav2 only for 7.13. Each task writes `results/<id>.json` with
its metrics, the thresholds from `acceptance.json` (written before the first run, never loosened) and the verdict. Stop the
stack with `bash scripts/stop.sh`. A full run takes about 25 to 34 min including the simulator restarts: the tasks' own times
(`wall_s` in `results/<id>.json`) add up to 33.9 min, and another full run took about 25 min with 7.15 run once (3 runs of
7.15 take 2.8 min against 0.8 min for one). 7.01, 7.06, 7.10, 7.11, 7.14 and 7.15 each run 3 times on fresh simulators. On a
machine shared with other simulators a run takes longer.

| Id | Capability | Status | Key number | Where it lives |
|---|---|---|---|---|
| 7.01 | rotation from the gyro | failed | 1 of 3 runs within 1 deg (1.30, 0.90, 1.79 deg after 160-deg turns); a re-run batch passed 3 of 3 (0.21 to 0.52 deg) | `run.py` |
| 7.02 | displacement from commanded velocity | verified | 0.146 m off after 3.22 m (4.5 %) | `estimation.dead_reckon` |
| 7.03 | base velocity from stance legs | failed | legs read 13.7 % slow; CHAMP's `/odom/raw` moved 0.00 m | [chapter 9, 1.3](../../docs/09-state-estimation.md#13-compute-leg-odometry-offline-and-compare) model |
| 7.04 | effect of foot slip | verified | leg distance error -13.1 % → -2.8 % on mu 0.2; robot slides 0.03 m/s standing | `worlds/low_friction.world` |
| 7.05 | register two stationary scans | verified | 0.9 mm, 0.006 deg (re-run 0.6 mm, 0.011 deg) | `registration.register` |
| 7.06 | translation between scans | verified | 0.5 to 1.9 cm for 0.58 m over 5 runs (guess 4.7 to 5.2 cm off) | same |
| 7.07 | rotation between scans | verified | 0.004 deg for 30.8 deg (re-run 0.023 deg); 30.4 to 34.7 deg off from a zero guess | same |
| 7.08 | motion while walking | verified | 0.70 cm RMS per 2.5 cm step | `run.scan_pairs` |
| 7.09 | continuous odometry | verified | 10.0 Hz, 0 rejections, 1.5 % of an 8.7 m lap | `lidar_odom.py` |
| 7.10 | simple Kalman filter | failed | 0, 0, 1, 2 and 0 of 3 runs in five batches: KF 0.90 to 2.73 times the RMS error of the accepted measurements (0.5 to 1.0 cm in 14 of 15 runs); 0.90 to 1.12 with up to 12 % of readings gated, 1.10 to 2.73 with 13 % or more | `estimation.KF1D` |
| 7.11 | fuse IMU and lidar | failed | 1 of 3, then 0 of 3 runs: EKF 4.9 to 11.9 cm, lidar 4.4 to 11.7 cm RMS, EKF within -0.18 to +0.99 cm of the lidar; EKF yaw 1.4 to 4.5 deg RMS | `src/go2_nav_sim/config/ekf.yaml` |
| 7.12 | publish odometry and TF | verified | sign test 3 of 3; 601 transforms, 0 off `/odom` | [chapter 9, Task 3](../../docs/09-state-estimation.md#task-3-test-the-rep-103-signs) |
| 7.13 | compare with ground truth | verified | ATE 2.5 cm, RPE 2.09 % on a Nav2 mission | [chapter 9, 4.2](../../docs/09-state-estimation.md#42-from-a-bag-for-a-whole-mission) |
| 7.14 | drift after returning to the start | failed | 0 of 3 runs: 0.27 to 1.05 % of 17.1 m, but yaw 3.7 to 17.5 deg off | p03 `Follower` |
| 7.15 | feature-poor corridor | verified | 3 of 3 runs in two batches; degenerate in 98 to 100 % of scans; in the 8 recorded runs 2.80 to 5.60 m along error, 1.2 to 10.3 mm across | `worlds/corridor.world` |

Files: `estimation.py` (the logic, no ROS), `tests/test_estimation.py`, `run.py` (ROS side and the acceptance tests),
`acceptance.json`, `worlds/make_worlds.py` (writes both worlds from `arena.world`), `results/`, `figures/`. No video: in these
tasks the result is a number on a plot, not a motion.

Two findings run through the stage. The EKF's yaw is worse than the gyro it integrates (7.11: 1.4 to 4.5 deg RMS against 0.9
to 2.9 deg for the gyro alone, worse in all 6 recorded runs), and the heading error of `/odom` varies a lot from run to run: 3.7 to 17.5 deg after the two laps of
7.14 in 3 runs, and 1.7 deg (a pass) in a single run recorded in the `changes` of `acceptance.json`. So the return to the start fails on yaw in most runs but not
all; see also [8.11](../s08_feedback-movement/README.md#811-return-to-the-start). And the registration reports success in two cases where
it is wrong: from a zero guess after a 31 deg turn (7.07), and in the corridor, where it claims 1.1 to 1.6 cm of uncertainty
while 2.8 to 5.6 m off in the 8 recorded runs (7.15).

### 7.01 Rotation from the gyro

**Objective.** Measure how far the robot has turned by integrating the gyro.

**Prerequisites.** [6.04](../s06_sensors-and-perception/README.md#604-integrate-the-gyro-for-heading), which found the
standing drift; this task scores the turns.

**Theory.** With the trunk nearly level, the yaw change is the integral of the body z rate minus its bias $b$, estimated as the
mean reading while standing:

$$\Delta\psi = \int_{t_0}^{t_1} \left(\omega_z(t) - b\right) dt, \qquad b = \overline{\omega_z}\big|_\text{standing}$$

The gyro measures the body's angular velocity $\boldsymbol\omega = (\omega_x, \omega_y, \omega_z)$ in the body frame; yaw is
an angle about the world vertical. The two agree only when the trunk is level. The stack's `GyroYaw` uses the exact relation,
derived here for the ZYX (yaw $\psi$, pitch $\theta$, roll $\phi$) convention of REP-103, $R = R_z(\psi)\,R_y(\theta)\,R_x(\phi)$.
Each Euler rate turns the body about its own axis, and that axis has to be expressed in the body frame. Roll is last, so
$\dot\phi$ is about body x as it is. Pitch acts before roll, so its axis $\hat y$ is seen through $R_x(\phi)^\top$. Yaw acts
first, so its axis $\hat z$ is seen through $R_x(\phi)^\top R_y(\theta)^\top$:

$$\boldsymbol\omega = \dot\phi\,\hat x + R_x(\phi)^\top\,\dot\theta\,\hat y + R_x(\phi)^\top R_y(\theta)^\top\,\dot\psi\,\hat z .$$

With $R_y(\theta)^\top \hat z = (-\sin\theta,\ 0,\ \cos\theta)^\top$, $R_x(\phi)^\top \hat y = (0,\ \cos\phi,\ -\sin\phi)^\top$ and
$R_x(\phi)^\top (a, b, c)^\top = (a,\ b\cos\phi + c\sin\phi,\ -b\sin\phi + c\cos\phi)^\top$:

$$\omega_x = \dot\phi - \sin\theta\,\dot\psi, \qquad
\omega_y = \cos\phi\,\dot\theta + \sin\phi\cos\theta\,\dot\psi, \qquad
\omega_z = -\sin\phi\,\dot\theta + \cos\phi\cos\theta\,\dot\psi .$$

$\dot\theta$ appears in $\omega_y$ and $\omega_z$ with weights $\cos\phi$ and $-\sin\phi$. Multiply $\omega_y$ by $\sin\phi$,
$\omega_z$ by $\cos\phi$ and add: the $\dot\theta$ terms cancel and $\sin^2\phi + \cos^2\phi = 1$ leaves

$$\sin\phi\,\omega_y + \cos\phi\,\omega_z = \cos\theta\,\dot\psi
\quad\Longrightarrow\quad
\dot\psi = \frac{\sin\phi\,\omega_y + \cos\phi\,\omega_z}{\cos\theta}.$$

It is singular at $\theta = \pm 90°$ (gimbal lock), far from anything a walking Go2 does. For small angles it is
$\dot\psi \approx \omega_z + \phi\,\omega_y$, plus terms of second order in $\phi$ and $\theta$: using $\omega_z$ alone misses
roll times the body y rate.

Numeric check with this robot. In the turns of 6.02 (batch 3, `results/6.02_batch3.json` in stage 6) the trunk's roll or
pitch reached 2.9 to 3.3 deg. With $\theta$ = 3 deg and $\dot\psi$ = 0.49 rad/s the pitch term alone is
$(1/\cos\theta - 1)\,\dot\psi = 0.00137 \times 0.49 = 6.7 \times 10^{-4}$ rad/s, an upper bound because the tilt is at its peak
only briefly. The measured mean of the whole correction over a turn, with the true roll and pitch, was 0.0002 to 0.0005 rad/s
(the larger turn of each run, `tilt_term_abs_max_rads`). Over the 6 s turns of this task that is 0.07 to 0.18 deg. In run 3
below the correction moved the two errors by 0.05 and 0.03 deg, the same order. Both are small against the 0.2 to 1.8 deg the
bias leaves, so tilt compensation is not where this task's error comes from.


**Implementation.** `t701` in `run.py`: stand 5 s, turn at +0.5 rad/s for 6 s, stand 3 s, turn back, stand 3 s;
`estimation.integrate` (trapezoid) on `/imu/data`.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.01` (3 runs, each on a fresh simulator).

**Demonstration.** ![Integrated gyro yaw against ground truth over two turns of about 160 degrees](figures/7.01_gyro_heading.png)

**Measurement.** Turns of 160 to 164 deg (CHAMP turns slower than commanded). Worst error per run, with the standing bias
removed and without:

| Run | bias removed | raw | standing bias | gyro minus true rate, standing / turn + / turn − |
|---|---|---|---|---|
| 1 | 1.30 deg | 1.30 deg | -0.0000 rad/s | |
| 2 | 0.90 deg | 0.35 deg | +0.0011 rad/s | |
| 3 | 1.79 deg | 0.97 deg | +0.0016 rad/s | +0.0017 / -0.0016 / -0.0019 rad/s |

The tilt-compensated rate of `GyroYaw` changed run 3's errors from -0.83 / -0.97 deg to -0.78 / -0.94 deg. Single runs
of the same check disagreed with each other (1.24, 1.63 and 0.84 deg, in the `changes` of `acceptance.json`; no result files
were kept), which is why the task requires 3 runs. Every run's scalars are in `per_run` of `results/7.01.json`.

A second batch of 3 with the same code (`results/7.01_rerun.json`) passed all 3:

| Run | bias removed | raw | standing bias |
|---|---|---|---|
| 4 | 0.28 deg | 0.69 deg | -0.0009 rad/s |
| 5 | 0.52 deg | 0.86 deg | -0.0007 rad/s |
| 6 | 0.21 deg | 0.65 deg | -0.0008 rad/s |

**Acceptance.** `turn_error_deg <= 1.0` with the bias removed, in each of 3 runs: 1.30, 0.90 and 1.79 deg, failed (1 of 3).
The second batch passed (0.28, 0.52 and 0.21 deg), so the verdict of one batch of 3 does not reproduce; over the 6 runs 4
passed, and the task stays failed because the rule needs every run.

**Failure analysis.** Whether removing the standing bias helps depends on the run. In batch 1 it made the worst error larger
or left it unchanged (run 1 1.30 deg both ways, run 2 0.35 to 0.90 deg, run 3 0.97 to 1.79 deg); in batch 2 it made it smaller
every time (0.69 to 0.28, 0.86 to 0.52, 0.65 to 0.21 deg). The standing bias had a different sign in the two batches
(0 to +0.0016 rad/s, then -0.0007 to -0.0009 rad/s). The offset while standing is
not the offset while turning: in run 3 the gyro read 0.0017 rad/s high standing and 0.0016 to 0.0019 rad/s low in both turns,
whichever the direction. An offset with the same sign for both turn directions is not a scale error, and a few
thousandths of a rad/s over 9 s is the 0.2 to 1.8 deg seen here. The raw integral was within 1 deg in 5 of the 6 runs and the
corrected one in 4 of 6, so neither passes reliably; no single bias value calibrates this gyro, which 6.03 found far noisier than its configuration. Turns of a few seconds are still
measured to about 1 %; over minutes the heading needs a second source (7.11, 7.14).

**Next task.** The integrated gyro is the yaw prediction of every registration below (7.06 to 7.08) and the yaw of
`lidar_odom.py`.

### 7.02 Displacement from commanded velocity

**Objective.** Predict the pose from the commands alone (dead reckoning) and see how far it is off.

**Prerequisites.** 7.01; [4.05](../s04_basic-locomotion/README.md#405-walk-1-m) and
[4.10](../s04_basic-locomotion/README.md#410-turn-90) measured how well CHAMP follows a command.

**Theory.** The unicycle model, each command held until the next:

$$\dot x = v\cos\psi,\qquad \dot y = v\sin\psi,\qquad \dot\psi = \omega$$

**Implementation.** `estimation.dead_reckon` integrates the commands `run.py` sent (midpoint rule, 5 ms steps of simulated
time) from the true start pose.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.02`

**Demonstration.** ![Commanded path, an L of two 1.5 m legs, against the true path that turned 9 degrees short](figures/7.02_dead_reckoning.png)

**Measurement.** 6 s at 0.25 m/s, a left turn at 0.5 rad/s for π s, 6 s at 0.25 m/s: the robot walked 93 % and 96 % of the
commanded distance and turned 81.0 deg for a commanded 90. The dead-reckoned pose ended 0.146 m from the true one after
3.22 m, with 2.09 deg of yaw error.

**Acceptance.** `final_error_pct_of_path <= 10`: 4.5 %, verified.

**Failure analysis.** The error is systematic: CHAMP walks a few percent slow and turns short, so it grows with every metre
and every turn. The robot also kept turning after the turn command ended: 81.0 deg while it was
commanded, yet the final yaw error is only 2.1 deg. A timed command reaching a point ([8.01](../s08_feedback-movement/README.md#801-reach-a-point-with-timed-commands))
ends 0.228 m off for the same reason.

**Next task.** The dead-reckoned displacement is the translation guess of 7.06.

### 7.03 Base velocity from stance-leg kinematics

**Objective.** Estimate the forward velocity of the trunk from the leg joints, and see why CHAMP's own leg odometry does not
move.

**Prerequisites.** [2.07](../s02_joint-and-leg-control/README.md#207-foot-position-from-joint-angles) (forward kinematics),
[module 04](../../modules/m04_kinematics/README.md) (the foot Jacobian).

**Theory.** A foot in stance does not move in the world, so the trunk velocity in `base_link` follows from the foot position
$\mathbf p_f(\mathbf q)$ and the gyro $\boldsymbol\omega$
([chapter 9, 1.1](../../docs/09-state-estimation.md#11-write-down-the-stance-foot-model)):

$$\mathbf v_b = -\boldsymbol\omega \times \mathbf p_f - \dot{\mathbf p}_f$$

Nothing measures contact in this simulation, so the stance pair is guessed: of the two trot diagonals, the one whose feet are
lower.

**Implementation.** `estimation.leg_velocity`, using `leg_chains` and `foot_and_jacobian` from
`docs/img/c09-leg-odometry.py` on the URDF read from `/robot_description`. $\dot{\mathbf p}_f$ is differentiated from
positions, not taken from the chattering `velocity` field of `/joint_states`.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.03`

**Demonstration.** ![Forward velocity from the stance legs following ground truth about 14 percent low while walking](figures/7.03_leg_velocity.png)

**Measurement.** Walking 10 s at 0.25 m/s, `/joint_states` at 250 Hz: the legs read 0.215 m/s against 0.249 m/s true
(-13.7 %), and 2.13 m against 2.43 m walked (-12.4 %). Standing, $|\dot{\mathbf p}_f|$ averaged 0.021 m/s. CHAMP's
`/odom/raw` published 706 messages and moved 0.00 m; `/foot_contacts` has 0 publishers. The two later walks on the same floor
in 7.04 read -13.7 % and -14.2 %, so the offset repeats.

**Acceptance.** `leg_speed_error_pct_abs <= 10` and `standing_leg_speed_ms <= 0.05`: 13.7 % and 0.021 m/s, failed on the
first.

**Failure analysis.** The legs see the motion; the scale is 14 % short and the same in three runs, which is the shape of a
calibration error, not noise. Chapter 9 got 12 % on a Nav2 mission. Two causes fit and these runs cannot separate them: the
guessed stance (a foot counted while it is already lifting reads a shorter stroke) and feet that slide forward while loaded.
CHAMP's own estimator integrates only the legs it is told are in contact, and the patch removed the Gazebo contact node
([chapter 9, 1.4](../../docs/09-state-estimation.md#14-see-why-champs-leg-odometry-fails-here)), so it integrates nothing. A
constant scale like this is what a leg-velocity bias state in a filter would absorb.

**Next task.** 7.04 changes the floor to see how slip moves this number.

### 7.04 Effect of foot slip

**Objective.** Show what a slippery floor does to leg odometry.

**Prerequisites.** 7.03.

**Theory.** Leg odometry assumes $\mathbf v_\text{foot} = 0$ in stance. With slip the true trunk velocity is
$\mathbf v_b = -\boldsymbol\omega\times\mathbf p_f - \dot{\mathbf p}_f + \mathbf v_\text{slip}$, and the slip term is invisible to
the joints. Gazebo applies the smaller friction coefficient of the two surfaces in contact: the Go2 feet have $\mu = 0.6$, the
arena floor 100, so the arena walks on 0.6.

**Implementation.** `worlds/make_worlds.py` writes `low_friction.world`: the arena with the floor at $\mu = 0.2$. `t704` runs
the 7.03 walk on the arena, restarts on the low-friction world and runs it again.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.04`

**Demonstration.** ![Leg and true forward velocity on mu 0.6 and on mu 0.2; on mu 0.2 the true velocity is about 0.03 m/s while the robot stands and the legs read zero](figures/7.04_slip.png)

**Measurement.** Two runs gave the same picture; the second:

| | μ = 0.6 | μ = 0.2 |
|---|---|---|
| true distance in the walk | 2.402 m | 2.405 m |
| leg distance error | -13.1 % | -2.8 % |
| true trunk speed while standing | 0.010 m/s | 0.030 m/s |
| leg speed while standing | 0.007 m/s | 0.004 m/s |

**Acceptance.** `leg_error_change_pp >= 5`: +10.3 percentage points (first run +10.4), verified.

**Failure analysis.** The threshold was written for one mechanism, stance feet sliding backwards so the legs over-read, and
the sign came out as predicted. The plot shows a second one the check did not anticipate: on μ = 0.2 the whole robot drifts
forward at 0.03 m/s while it stands, and the legs read nothing, because no joint moves. Walking speed did not change (2.40 m in
both). So a lower friction made the walking estimate closer to the truth and the standing estimate worse; slip is invisible to
leg odometry in both directions. Detecting it needs a second sensor: the lidar (7.09) or the IMU's acceleration.

**Next task.** The lidar replaces the legs from here on.

### 7.05 Register two stationary scans

**Objective.** Align two scans taken from the same place and get zero motion.

**Prerequisites.** [6.08](../s06_sensors-and-perception/README.md) (the point cloud), [module 11](../../modules/m11_state_estimation/README.md).

**Theory.** Each scan point $\mathbf s_i$, moved by the pose $(R(\psi), \mathbf t)$, is matched to the nearest map point
$\mathbf p_j$ with normal $\mathbf n_j$; Gauss-Newton minimises the Geman-McClure weighted sum of point-to-line residuals

$$r_i = \mathbf n_j^\top\left(R(\psi)\,\mathbf s_i + \mathbf t - \mathbf p_j\right), \qquad w_i = \left(\frac{\sigma^2}{\sigma^2 + r_i^2}\right)^2,\ \sigma = 0.12\ \text{m}$$

**Implementation.** `estimation.crop` applies the height band, range band and 15 cm voxels of `lidar_odom.py`; the first scan
becomes a `LineMap`, the second is registered onto it with `register(..., fix_yaw=False)` from a zero guess.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.05`

**Demonstration.** ![Two standing scans of the arena on top of each other](figures/7.05_stationary.png)

**Measurement.** 271 and 280 points after cropping, 267 matched, residual RMS 0.96 cm. The result is 0.9 mm and 0.006 deg from
the true relative pose (the robot crept 1.1 mm between the scans). Information per matched point 0.41 and 0.48, far above the
0.02 at which the stack adds its prior. This is one run; a re-run (`results/7.05_rerun.json`) gave 0.6 mm and 0.011 deg with
270 matches and residual RMS 1.27 cm.

**Acceptance.** `translation_error_m <= 0.01` and `yaw_error_deg <= 0.2`: 0.0009 m and 0.006 deg, verified; the re-run passed too.

**Failure analysis.** None here. The residual RMS of 0.96 to 1.27 cm is close to the configured 1 cm range noise: this is the
floor of what registration can resolve per point.

**Next task.** 7.06 moves the robot between the scans.

### 7.06 Translation between scans

**Objective.** Measure a 0.6 m forward step by registration.

**Prerequisites.** 7.02, 7.05.

**Theory.** With the yaw held at the gyro value, only $\mathbf t$ is solved: $\Delta\mathbf t = -H^{-1}\mathbf g$ with
$H = \sum w_i \mathbf n_j\mathbf n_j^\top$, $\mathbf g = \sum w_i r_i \mathbf n_j$. The association gate shrinks from 0.8 m to
0.25 m over the iterations, so the guess has to be within a few tens of centimetres.

**Implementation.** Scan, walk 2.5 s at 0.25 m/s, stand 3 s, scan. Guess: 7.02's dead reckoning for the translation and 7.01's
integrated gyro for the yaw; `register(..., fix_yaw=True)`. The same solve from a zero translation guess is reported.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.06` (3 runs, each on a fresh simulator).

**Demonstration.** ![Second scan at the command guess, slightly offset, and after registration, on top of the first](figures/7.06_translation.png)

**Measurement.** Three runs on fresh simulators (`per_run` in `results/7.06.json`; the figure is run 3):

| Run | True step | Guess error | Registered error | Matches | Zero guess: ended at | Zero guess: error | Matches |
|---|---|---|---|---|---|---|---|
| 1 | 0.584 m | 4.7 cm | 0.48 cm | 261 | 0.007 m | 0.577 m | 114 |
| 2 | 0.578 m | 5.2 cm | 0.46 cm | 268 | 0.006 m | 0.573 m | 113 |
| 3 | 0.581 m | 4.8 cm | 1.09 cm | 261 | 0.327 m | 0.254 m | 125 |

Two single runs of the same code gave 0.74 cm and 1.90 cm (the second is recorded in the `changes` of `acceptance.json`). That
spread is why the task takes 3 runs.

**Acceptance.** `translation_error_m <= 0.02` in each of 3 runs: 0.48, 0.46 and 1.09 cm, verified (3 of 3). The margin is
thin: the single run at 1.90 cm was within 1 mm of the limit.

**Failure analysis.** From the zero guess the solve never reached the step, and where it stopped changed from run to run:
twice it stayed at the start (0.6 cm from zero), once it ended a third of a metre out. Each time it still reported
success: `register` returns `ok` whenever 25 or more points match, and it kept 113 to 125. With the true step 0.58 m away and
an association gate that shrinks from 0.8 to 0.25 m, the points pair with the nearest wrong surface and the solve settles
there. Registration is local and needs the prediction. That is why `lidar_odom.py` predicts with constant
velocity and registers 10 times per second, so each step is a few centimetres.

**Next task.** 7.07 does the same for a turn.

### 7.07 Rotation between scans

**Objective.** Measure a 30 deg turn on the spot by registration.

**Prerequisites.** 7.01, 7.06.

**Theory.** The full SE(2) step adds the yaw column $\partial r_i/\partial\psi = \mathbf n_j^\top \frac{\partial R}{\partial\psi}\mathbf s_i$
to the Jacobian and solves for $(\mathbf t, \psi)$ together.

**Implementation.** Scan, turn 1.2 s at 0.5 rad/s, stand 3 s, scan; `register(..., fix_yaw=False)` from the integrated-gyro yaw,
and again from zero.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.07`

**Demonstration.** ![Left: from a zero guess the second scan settles rotated 35 degrees off; right: from the gyro guess it lands on the first scan](figures/7.07_rotation.png)

**Measurement.** True turn 30.78 deg. The gyro predicted 31.05 deg (0.27 deg off); registration from there ended 0.004 deg and
1.2 mm from the truth. From a zero guess it settled 34.7 deg off, with 58 matches, and returned `ok = True`. This is one run;
a re-run (`results/7.07_rerun.json`) turned 30.65 deg, the gyro predicted it 0.89 deg off, registration ended 0.023 deg and
4.3 mm from the truth, and the zero-guess solve settled 30.4 deg off with 44 matches, again with `ok = True`.

**Acceptance.** `yaw_error_deg <= 0.3` and `translation_error_m <= 0.02`: 0.004 deg and 0.0012 m, verified; the re-run passed
with 0.023 deg and 0.0043 m.

**Failure analysis.** The zero-guess solve is the dangerous case: it is wrong by 35 deg and the function still reports
success, because 58 matches (44 in the re-run) exceed its minimum of 25. A real check has to compare the result with the prediction, which is
what `lidar_odom.py` does after the solve (a step over 0.6 m/s or 0.8 rad/s is rejected). The flipped-room failure in
[chapter 9](../../docs/09-state-estimation.md#failures-worth-knowing-about) is the same effect at 180 deg.

**Next task.** 7.08 registers while the robot walks.

### 7.08 Motion while walking

**Objective.** Register every consecutive pair of scans while walking and compare each step with the truth.

**Prerequisites.** 7.06.

**Theory.** Between scans $k-1$ and $k$ the prediction is the previous step (constant velocity) with the yaw from the gyro.
Chaining the steps gives a path, $T_k = T_{k-1}\,\Delta T_k$, whose error grows with every step.

**Implementation.** `run.scan_pairs`: 10 s of clouds while walking 8 s at 0.25 m/s, each registered onto the previous one
(`fix_yaw=True`), and the smallest information per matched point (`estimation.info_per_point`) at each pair.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.08`

**Demonstration.** ![Per-pair translation error over time and the chained path against ground truth](figures/7.08_walking_pairs.png)

**Measurement.** 100 pairs, 78 of them while walking. True step 2.46 cm per pair; per-pair error 0.70 cm RMS, 2.0 cm worst (at
the start, while the robot accelerates and the constant-velocity guess is wrong). Chained over 1.99 m the pairs drift 4.75 cm
(2.4 %). Smallest information per point 0.34: never near the 0.02 degeneracy threshold in the arena.

**Acceptance.** `pair_translation_rmse_m <= 0.01`: 0.0070 m, verified.

**Failure analysis.** 0.7 cm on a 2.5 cm step is 28 % per step, and the chain only stays at 2.4 % because the errors partly
cancel. The trunk rocks by -3 to +1.4 deg while walking (IMU, 7.10) and the scans are not levelled, so wall points move up and
down the 15 cm voxels from one scan to the next. Registering against a map built from many scans averages that out: 7.09.

**Next task.** 7.09 runs the stack's scan-to-map odometry.

### 7.09 Continuous odometry

**Objective.** Run `lidar_odom.py` over a full lap and check that it never drops out.

**Prerequisites.** 7.08; [chapter 9, Task 2](../../docs/09-state-estimation.md#task-2-run-the-lidar-odometry).

**Theory.** Scan-to-map: each scan is registered against a local map of keyframes (added every 15 cm or 0.1 rad, kept within
12 m) instead of the previous scan, so the error does not add up per scan but per keyframe.

**Implementation.** Nothing new: `estimation.launch.py`. `run.square` drives one lap of a 1.8 m square from A with the p03
`Follower` on `/odom` (no ground truth in the loop). A failed registration is published with a 1 m position standard deviation;
`run.py` counts those messages, and the `registration lost` lines in `logs/est.log`.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.09`

**Demonstration.** ![One lap of the square: lidar odometry against ground truth, 13 cm apart at the end](figures/7.09_lap.png)

**Measurement.** 601 messages at 10.0 Hz of simulated time, 0 rejected registrations, 0 map re-seeds, real-time factor 0.97.
Anchored on the start pose, `/lidar_odom` was 0.129 m off after 8.70 m (1.49 %). The largest single-step disagreement with
the truth was 3.6 cm.

**Acceptance.** `lidar_odom_rate_hz >= 9`, `rejected_registrations <= 0`, `final_error_pct_of_path <= 3`: 10.0 Hz, 0, 1.49 %,
verified.

**Failure analysis.** Most of the 13 cm is along the top edge of the square, where the odometry runs about 10 cm inside the
truth: a small yaw error early in the lap carried through the straight. Yaw comes from the gyro and the scans never correct
it (7.11).

**Next task.** 7.10 builds a filter by hand before 7.11 looks at the EKF.

### 7.10 Simple Kalman filter

**Objective.** Write a Kalman filter for position and speed along a straight walk, and check whether it beats its measurement.

**Prerequisites.** [6.07](../s06_sensors-and-perception/README.md#607-distance-to-a-wall-from-depth-and-from-the-scan), 7.02.

**Theory.** The picture: the filter keeps a guess of where the robot is and how fast it moves, rolls the guess forward
between scans, and when a scan arrives moves the guess part of the way towards it. How far it moves is the gain $K$, set by
how much the filter believes its own roll-forward ($P^-$) against the scan ($r$).

State $\mathbf s = (p, v)$, measurement $z = p + n$ with $n \sim \mathcal N(0, r)$. The motion model is constant velocity
disturbed by a white acceleration $w(t)$ of spectral density $q$, $E[w(t)\,w(t')] = q\,\delta(t - t')$:

$$\dot p = v, \qquad \dot v = w(t).$$

Over one step of length $\Delta t$ the deterministic part gives $F$. The noise enters through the velocity and is integrated
once more into the position; an impulse of acceleration at time $s$ inside the step adds $w(s)\,ds$ to $v$ and
$(\Delta t - s)\,w(s)\,ds$ to $p$ by the end of the step:

$$\mathbf s_{k+1} = F\mathbf s_k + \int_0^{\Delta t} \begin{pmatrix}\Delta t - s\\ 1\end{pmatrix} w(s)\,ds, \qquad F = \begin{pmatrix}1 & \Delta t\\ 0 & 1\end{pmatrix}.$$

$Q$ is the covariance of that integral. Because $w$ is white, the double integral of $E[w(s)w(s')]$ collapses to a single one:

$$Q = q\int_0^{\Delta t}\begin{pmatrix}(\Delta t - s)^2 & \Delta t - s\\ \Delta t - s & 1\end{pmatrix} ds
= q\begin{pmatrix}\Delta t^3/3 & \Delta t^2/2\\ \Delta t^2/2 & \Delta t\end{pmatrix}.$$

Units check: $q$ in m²/s³, so $q\,\Delta t$ is m²/s² (a velocity variance) and $q\,\Delta t^3$ is m² (a position variance).
The velocity picks up a random walk of standard deviation $\sqrt{q\,\Delta t}$ per step. The rest is the standard filter:

$$\mathbf s^- = F\mathbf s,\quad P^- = FPF^\top + Q,\quad S = HP^-H^\top + r,\quad K = P^-H^\top/S,\quad
\mathbf s = \mathbf s^- + K(z - H\mathbf s^-),\quad P = (I - KH)P^-,$$

with $H = (1\ \ 0)$. The normalised innovation $\epsilon = (z - H\mathbf s^-)^2/S$ is $\chi^2_1$ when the filter is consistent;
an update with $\epsilon > 9$ (3σ) is skipped.

Choosing $q$. The value used, $q$ = 0.1 m²/s³, is sized to the gait, not tuned on the result. In the right plot of the
figure the true speed swings between about 0.15 and 0.33 m/s within a stride, and CHAMP's stance phase lasts 0.25 s
(`stance_duration` in `go2_config/config/gait/gait.yaml`). Assuming one speed swing per stance phase (my inference from the
trot, not measured), a swing of $\pm$0.09 m/s with a 0.25 s period has acceleration
amplitude $2\pi/0.25 \times 0.09 = 2.3$ m/s², RMS 1.6 m/s². Matching the per-step velocity spread, $q\,\Delta t \approx
(1.6 \times 0.1)^2$, gives $q \approx 0.26$ m²/s³; 0.1 is the same order. A white-noise model of a periodic acceleration
can only be right in its size, not in its timing, and that matters below.

Worked example with this robot's numbers: $\Delta t$ = 0.1 s (lidar at 10 Hz), $r = (4\ \text{mm})^2$ (the standing standard
deviation was 3.1 to 5.1 mm in the 14 runs with a wall reference), $q$ = 0.1. Iterating $P \to P^- \to P$ to its fixed point
(the discrete Riccati equation) converges in a few dozen steps:

```python
import numpy as np
dt, r, q = 0.1, 0.004 ** 2, 0.1
F = np.array([[1, dt], [0, 1]]); Q = q * np.array([[dt**3 / 3, dt**2 / 2], [dt**2 / 2, dt]])
P = np.diag([1e-4, 0.01])
for _ in range(2000):
    Pm = F @ P @ F.T + Q; K = Pm[:, 0] / (Pm[0, 0] + r); P = Pm - np.outer(K, Pm[0])
print(np.sqrt(Pm[0, 0]), K, np.sqrt(P[0, 0] / r))     # 0.0115 m, [0.892 8.20], 0.945
```

It gives

$$P^-_{pp} = (11.5\ \text{mm})^2, \qquad K = \begin{pmatrix}0.892\\ 8.20\ \text{s}^{-1}\end{pmatrix}, \qquad
\frac{\sqrt{P_{pp}}}{\sqrt r} = \sqrt{K_p} = 0.945 .$$

The last step uses $P_{pp} = (1 - K_p)P^-_{pp}$ and $K_p = P^-_{pp}/(P^-_{pp} + r)$, so $P_{pp} = K_p\,r$ and
$P_{pp}/r = K_p$. Check: $\sqrt{0.892} = 0.945$. So with these numbers the filter's own covariance says it is about 5 % better than a
single scan at the instants it updates: the prediction over 0.1 s ($\pm$11.5 mm) is three times less certain than the scan ($\pm$4 mm),
and the filter follows the scan almost completely ($K_p$ = 0.89). Smaller $q$ trusts the prediction more:

| $q$ [m²/s³] | $K_p$ | $K_v$ [1/s] | prior sd | posterior sd / scan sd |
|---|---|---|---|---|
| 0.001 | 0.507 | 1.76 | 4.1 mm | 0.712 |
| 0.01 | 0.716 | 4.22 | 6.3 mm | 0.846 |
| 0.1 | 0.892 | 8.20 | 11.5 mm | 0.945 |
| 1 | 0.979 | 11.6 | 27.1 mm | 0.989 |

The model's promise of up to 29 % gain at $q$ = 0.001 holds only if the robot really moves at constant velocity to within
$\sqrt{q\,\Delta t}$ = 1 cm/s per step, which it does not (the gait swings it by 9 cm/s). The measured effect of $q$ is under
Failure analysis.

**Implementation.** `estimation.KF1D` and `run_kf`, about 40 lines. Measurement: distance walked since the start, as the start
distance to the east wall minus the current one. The wall distance is the median of lidar points within 0.15 m of the forward
axis, levelled with the IMU roll and pitch (`estimation.front_distance`). $v_0$ = the commanded 0.25 m/s,
$r$ = the variance while standing, $q$ = 0.1 m²/s³.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.10` (3 runs, each on a fresh simulator).

**Demonstration.** ![Position error of the measurement, the commanded speed and the Kalman filter, and the filter's velocity with its 2-sigma band](figures/7.10_kalman.png)

Run 6 below. The scattered points between 1.5 and 4 m are the measurements the gate rejected; the title's "measurement" RMS
includes them.

**Measurement.** Five batches of 3 runs, 100 measurements in 10 s each (batch 1 in `results/7.10_batch1_failed.json`, batch 2
in `results/7.10.json`, batch 3 in `results/7.10_rerun.json`, batch 4 in `results/7.10_batch4.json`, batch 5 in
`results/7.10_batch5.json`). "Accepted" is the RMS error of the measurements the gate let
through; "KF at accepted" is the filter's RMS error at those same instants (recorded from batch 2 on).

| Run | Start distance | Gated | Gated offsets | Accepted | KF | KF at accepted | KF / accepted | Speed error | `/scan` beam > 1 m off |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 10.33 m | 4 | 0.003 to 1.45 m | 0.88 cm | 0.98 cm | | 1.12 | 1.6 % | 1 |
| 2 | 10.37 m | 38 | 1.52 to 3.99 m | 0.57 cm | 1.54 cm | | 2.73 | 4.0 % | 33 |
| 3 | 10.36 m | 21 | 2.90 to 3.98 m | 0.53 cm | 0.65 cm | | 1.23 | 0.9 % | 19 |
| 4 | 10.31 m | 17 | 1.47 to 3.98 m | 0.51 cm | 0.57 cm | 0.47 cm | 1.10 | 0.4 % | 13 |
| 5 | 6.66 m | 66 | 0.26 to 3.73 m | 30.3 cm | 44.7 cm | 27.5 cm | 1.48 | 40.6 % | 65 |
| 6 | 10.32 m | 19 | 0.005 to 3.98 m | 0.60 cm | 0.73 cm | 0.58 cm | 1.22 | 0.002 % | 13 |
| 7 | 10.37 m | 5 | 0.002 to 0.022 m | 0.96 cm | 1.98 cm | 0.92 cm | 2.05 | 0.7 % | 0 |
| 8 | 10.35 m | 12 | 1.62 to 3.98 m | 0.68 cm | 0.69 cm | 0.63 cm | 1.01 | 0.5 % | 11 |
| 9 | 10.34 m | 0 | | 0.74 cm | 0.67 cm | 0.67 cm | 0.90 | 0.3 % | 0 |
| 10 | 10.35 m | 3 | 0.014 to 3.25 m | 0.74 cm | 0.71 cm | 0.68 cm | 0.96 | 0.1 % | 1 |
| 11 | 10.33 m | 36 | 1.43 to 3.98 m | 0.46 cm | 0.67 cm | 0.41 cm | 1.44 | 1.8 % | 34 |
| 12 | 10.38 m | 5 | 1.43 to 3.96 m | 0.66 cm | 0.61 cm | 0.61 cm | 0.93 | 1.6 % | 2 |
| 13 | 10.37 m | 27 | 1.57 to 3.99 m | 0.61 cm | 0.79 cm | 0.59 cm | 1.29 | 0.9 % | 23 |
| 14 | 10.37 m | 43 | 1.57 to 3.99 m | 0.74 cm | 0.83 cm | 0.73 cm | 1.13 | 3.9 % | 39 |
| 15 | 10.34 m | 13 | 0.010 to 3.98 m | 0.48 cm | 0.69 cm | 0.44 cm | 1.44 | 1.9 % | 12 |

The commands alone (dead reckoning) drifted to 7.2 to 10.4 cm RMS in the 14 runs with a wall reference (`dead_reckoning_rmse_m`). Standing standard
deviation 3.1 to 5.1 mm, except 21 cm in run 5.

**Acceptance.** `kf_rmse_over_meas_rmse <= 1.0`, `speed_error_pct_abs <= 5` and `kf_rmse_over_accepted_meas_rmse <= 1.0`
in each of 3 runs: failed. Batches 1 and 2 passed 0 of 3, batch 3 passed 1 of 3 (run 9), batch 4 passed 2 of 3 (runs 10 and
12) and batch 5 passed 0 of 3, so the verdict of one batch does not reproduce; the task stays failed
because no batch passed all 3. The first check passed in 14 of 15 runs (0.003 to 0.90), mostly because its measurement RMS
includes the rejected box hits; it failed in run 7 (2.03), where the gate rejected only good readings. The third check, added
because of the box hits, passed in 3 of 15 (runs 9, 10, 12: 0.90 to 0.96) and failed in 12 (1.01 to 2.73). The speed check
failed in run 5. Two earlier runs with the `/scan` beam as the measurement failed too and are kept:

| Run | Measurement | Gate | KF RMS error | Speed error | File |
|---|---|---|---|---|---|
| a | `/scan` beam at 0 deg | none | 1.54 m | 218 % | `results/7.10_nogate_failed.json`, `figures/7.10_kalman_nogate.png` |
| b | `/scan` beam at 0 deg | 3σ | 0.45 m | 43 % | `results/7.10_gated_scan_failed.json` |

**Failure analysis.** The ratio of the third check follows the fraction of measurements the gate rejected. Sorted by that
fraction over the 15 recorded runs:

| Gated | Runs | KF / accepted | Third check |
|---|---|---|---|
| 0 to 12 % | 9, 10, 1, 12, 8 | 0.90 to 1.12 | passed 3, failed 2 (1.01 and 1.12) |
| 5 %, all good readings | 7 | 2.05 | failed |
| 13 to 66 % | 15, 4, 6, 3, 13, 11, 14, 2, 5 | 1.10 to 2.73 | failed all 9 |

So with few rejections the filter matches the measurement to within about 10 % either way, and the check is decided by a few
percent of noise; with an eighth or more of the readings rejected it lost in every run, by 10 % to a factor of 2.7. Run 7 is the
exception at a low fraction, and its cause differs (below). At the accepted instants the filter was 1 to 11 % better than the
measurement in every run where this was recorded (runs 4 to 15). The worked example's 5.5 % assumes the measurement noise
is $r$, the standing variance (the code's own steady posterior sd was 0.950 to 0.956 of the measurement sd in batch 5,
`posterior_sd_over_meas_sd`). Walking, the accepted measurements were 0.46 to 0.96 cm off (RMS, runs other than 5), more than
the 3.1 to 5.1 mm standing, so the prediction was relatively better than the filter assumed. With $K_p$ = 0.89 the update
is $0.89\,z + 0.11\,p^-$, and even a perfect prediction leaves 0.89 of the measurement error: the 11 % found at best is at
that floor. Over the whole walk it loses that and more when many readings are gated, because during
rejected stretches it coasts on its velocity, and the gait makes the true speed swing between about 0.15 and
0.33 m/s within a stride (right plot), which a constant-velocity model cannot predict to a few millimetres over 0.1 s. The gate
also dropped good readings (3 mm and 5 mm off in runs 1 and 6; all 5 rejections in run 7, 2 to 22 mm off) when the filter
itself had drifted by more than 3σ. How often objects enter the forward band also changes from run to run: 0 to 65 `/scan`
beams more than 1 m off. The outliers are not one kind: the fraction rejected ranged from 0 to 66 %, and the rejected offsets from a few millimetres to 3.99 m. The ones
at 3.9 to 4.0 m are box2 (0.45 m high at (2.5, -2.5)), whose near corner is 6.4 m ahead and 0.4 m left of the line and 3.9 to
4.0 m in front of the wall; the ones at 1.5 to 3.7 m come from other objects that enter the forward band when the heading
wobbles, which I did not identify one by one. In run 5 (and run b) the standing reference itself was such a hit (6.66 m instead of
about 10.3 m), so the walk was measured from the wrong surface and the speed came out 41 % off. A measurement taken along the
start heading (rotating the points by the integrated gyro yaw) should remove both the wobble hits and that dependence on luck;
to add to a measurement this precise the filter would need a motion model that knows the stride, for example from the leg
odometry of 7.03.

What a different $q$ does, measured. Batch 5 refilters each run's series with four values of $q$ and the same 3σ gate (the
`q*` keys of `results/7.10_batch5.json`; runs 13 to 15):

| $q$ [m²/s³] | predicted posterior sd / scan sd | KF at accepted / accepted | KF whole walk / accepted (third check) | gated |
|---|---|---|---|---|
| 0.001 | 0.712 | 0.84 to 0.97 | 11.5 to 35.1 | 43 to 53 |
| 0.01 | 0.846 | 0.89 to 0.96 | 1.06 to 1.42 | 14 to 43 |
| 0.1 (used) | 0.945 | 0.92 to 0.99 | 1.13 to 1.44 | 13 to 43 |
| 1 | 0.989 | 0.98 to 1.00 | 1.28 to 1.69 | 12 to 43 |

At $q$ = 1 and 0.1 the filter behaves as the worked example says: it follows the scans and gains a few percent. Smaller $q$
gains less than predicted, because the gait breaks the constant-velocity model by far more than $\sqrt{q\,\Delta t}$ = 1 cm/s per
step at $q$ = 0.001. At that value the filter grew so sure of its velocity that its own prediction left the 3σ gate and it
rejected 16, 10 and 33 more readings than at $q$ = 0.1; coasting through them, its whole-walk error was 11 to 35 times the
measurement's. $q$ = 0.01 beat 0.1 over the whole walk in runs 14 and 15 and lost in run 13, so the third check does not
reward tuning $q$: no value made this filter beat its 4 mm measurement in all three runs. Tuning tip: change $q$ by factors of
10, watch the number gated and the mean NIS (`nis_mean_used`, 1 for a consistent filter; 0.51 to 1.00 in batch 5) together
with the error, and distrust a $q$ that makes the filter reject readings that a looser one accepted.

**Next task.** 7.11 is the same idea in robot_localization, with more states.

### 7.11 Fuse IMU and lidar

**Objective.** Check what the EKF adds to the lidar odometry.

**Prerequisites.** 7.09, 7.10.

**Theory.** `src/go2_nav_sim/config/ekf.yaml` fuses each quantity once: $x, y$ from `/lidar_odom` with its registration
covariance $\mathrm{rms}^2 H^{-1}$, and the yaw rate from `/imu/data`. The EKF integrates the yaw itself and publishes at 50 Hz.

**Implementation.** Nothing new in the stack. `t711` drives the 7.09 lap and records `/odom` (EKF), `/lidar_odom`, the
integrated gyro, and a second `lidar_odom.py` started with `fix_yaw:=false` on `/lidar_odom_se2`, which takes its yaw from the
scans.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.11` (3 runs, each on a fresh simulator).

**Demonstration.** ![Position and yaw error over one lap for the EKF, the lidar odometry and the scan-yaw variant](figures/7.11_fusion.png)

Run 3 below.

**Measurement.** `/odom` at 50.0 Hz and `/lidar_odom` at 10.0 Hz in every run. Position and yaw errors (`per_run` in
`results/7.11.json` for runs 1 to 3, and in `results/7.11_rerun.json` for runs 4 to 6, a second batch of the same code):

| Run | EKF position RMS | `/lidar_odom` | EKF minus lidar | scan-yaw variant | EKF yaw RMS | gyro alone | EKF yaw at the end | largest `/lidar_odom` jump | Verdict |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 4.88 cm | 4.58 cm | 0.31 cm | 0.39 cm | 4.11 deg | 0.86 deg | 7.82 deg | 3.6 cm at 44 s | passed |
| 2 | 11.91 cm | 11.65 cm | 0.26 cm | 0.54 cm | 4.53 deg | 2.31 deg | 0.21 deg | 3.3 cm at 29 s | failed (EKF) |
| 3 | 5.43 cm | 4.43 cm | 0.99 cm | 0.91 cm | 1.43 deg | 1.17 deg | 3.57 deg | 3.6 cm at 55 s | failed (EKF) |
| 4 | 10.52 cm | 10.69 cm | -0.17 cm | 0.35 cm | 3.06 deg | 2.90 deg | 4.22 deg | 2.5 cm at 37 s | failed (EKF) |
| 5 | 7.82 cm | 8.00 cm | -0.18 cm | 0.35 cm | 1.78 deg | 1.33 deg | 1.92 deg | 2.6 cm at 32 s | failed (EKF) |
| 6 | 7.68 cm | 7.49 cm | 0.19 cm | 0.29 cm | 2.28 deg | 2.11 deg | 2.68 deg | 3.0 cm at 37 s | failed (EKF) |

The jump is the largest difference between one `/lidar_odom` increment (0.1 s) and the true increment over the same time.

**Acceptance.** `odom_rate_hz >= 45`, `ekf_ate_cm <= 5`, `ekf_minus_lidar_ate_cm <= 1` in each of 3 runs: failed, 1 of 3,
and 0 of 3 in the second batch. Every failing run of the two batches failed on `ekf_ate_cm`. Which check fails depends on the run: one single run failed on the difference
(1.28 cm), and another on `ekf_ate_cm` (9.66 cm; both in the `changes` of `acceptance.json`).

**Failure analysis.** The EKF follows the lidar position closely: its RMS error was within -0.18 to +0.99 cm of
`/lidar_odom`'s in the 6 recorded runs (smaller in runs 4 and 5), so the position check fails when `/lidar_odom` itself is off,
and that varies from 4.4 to 11.7 cm RMS. `/lidar_odom` takes its yaw from the integrated
gyro, which drifted 0.9 to 2.9 deg RMS over the lap in these runs, and its error grows in steps: in the figure the gyro yaw
steps by about 1.5 deg near 28 s and the `/lidar_odom` error rises from about 1.5 to 4 cm in the same second; single
increments are up to 2.5 to 3.6 cm off. The scan-yaw variant, which does not use the gyro yaw, stayed at 0.3 to 0.9 cm.

The EKF's own yaw is worse than the gyro it integrates in all 6 runs (1.43 to 4.53 deg RMS against 0.86 to 2.90 deg), though
by only 0.16 and 0.17 deg in runs 4 and 6, and its error at the end of the lap ranged from 0.2 to 7.8 deg. The yaw error jumps within turns, which points at how the filter
integrates the turn rate rather than at the gyro. I did not isolate the cause; the IMU message reports a yaw-rate variance of
4e-8, so it is not a zero covariance. The scan-yaw variant was the best estimate in every run, but chapter 9 records that a
full SE(2) solve flipped by 180 deg during Nav2's fast spin recovery, so it is not a drop-in fix. Two options to try: fuse the
lidar odometry's yaw instead of the raw rate, or the scan yaw with a jump check.

**Next task.** 7.12 checks that what the EKF publishes is self-consistent.

### 7.12 Publish odometry and TF

**Objective.** Check that `odom` → `base_footprint` is published once, matches `/odom`, and has REP-103 signs.

**Prerequisites.** 7.11; [chapter 5](../../docs/05-frames-and-tf2.md).

**Theory.** REP-105: `odom` is continuous and may drift, the odometry message's twist is in the child frame. REP-103: x
forward, z up, so a forward walk raises x and a counter-clockwise turn raises yaw.

**Implementation.** Reuse: `run.py` measures the `/odom` rate for 5 s and runs `src/go2_nav_sim/test/test_rep103_signs.py`
live, unchanged.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.12`

**Demonstration.** Recorded output of the sign test:

```
odom  forward: moved +0.89 m along its heading, mean body forward velocity +0.20 m/s
gt    forward: moved +0.90 m along its heading, mean body forward velocity +0.23 m/s
odom  ccw turn: yaw changed +1.88 rad, mean twist.angular.z +0.47 rad/s
gt    ccw turn: yaw changed +1.88 rad, mean twist.angular.z +0.47 rad/s
imu   ccw turn: mean angular_velocity.z +0.47 rad/s
parents of base_footprint: ['odom']; /odom publishers: ['odom_ekf']; odom->base_footprint transforms 601, not matching an /odom pose 0
3 passed in 13.73s
```

**Measurement.** `/odom` at 49.99 Hz; 601 transforms, every one equal to the `/odom` pose of its stamp within 1 mm and 1 mrad.

**Acceptance.** `sign_tests_passed == 3` and `odom_rate_hz >= 45`: 3 and 49.99 Hz, verified.

**Failure analysis.** The test checks signs and consistency, not accuracy: the forward velocity in `/odom`'s twist (0.20 m/s)
is lower than the truth (0.23 m/s), and the test passes anyway. Accuracy is 7.13.

**Next task.** 7.13 scores a whole mission.

### 7.13 Compare with ground truth

**Objective.** The standard trajectory metrics for a Nav2 mission from A to B.

**Prerequisites.** 7.12; [chapter 10](../../docs/10-mapping-and-navigation.md).

**Theory.** With estimates $\hat{\mathbf p}_i$ and ground truth $\mathbf p_i$ interpolated at the same stamps, ATE is
$\sqrt{\tfrac1N\sum\lVert S\hat{\mathbf p}_i - \mathbf p_i\rVert^2}$ after the best rigid SE(2) alignment $S$ (Umeyama), or after
aligning only the first pose (anchored); RPE compares the displacement over each 1 m of true path (Sturm et al., IROS 2012).

**Implementation.** Reuse: [chapter 9, 4.2](../../docs/09-state-estimation.md#42-from-a-bag-for-a-whole-mission). `run.py` starts
Nav2 (with the retry of `scripts/up.sh`), records `/odom /odom_gt /amcl_pose /lidar_odom` to an MCAP bag, runs `go_to_goal.py`
and scores the bag with `bag_metrics.py`.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.13` (bag in `/tmp/s07_bags`, 5.9 MB; `S07_BAGS` moves it)

**Demonstration.** Recorded output:

```
RESULT SUCCEEDED  sim_time 64.6 s  ground-truth final error 0.25 m  final pos (3.76, 2.93)
{"duration_s": 71.3, "path_m": 12.2, "odom_ate_aligned_cm": 2.5, "odom_ate_anchored_cm": 5.0, "odom_final_err_cm": 10.2,
 "odom_drift_pct": 0.84, "odom_rpe_1m_pct": 2.09, "amcl_rmse_cm": 11.6, "amcl_max_cm": 17.1, "amcl_updates": 178,
 "goal_error_m": 0.25, "goal_tolerance_m": 0.25}
```

**Measurement.** Over 12.2 m: odometry ATE 2.5 cm aligned, 5.0 cm anchored, 10.2 cm at the end (0.84 %), RPE 2.09 % per metre;
AMCL 11.6 cm RMS at 178 updates. The README's three runs had 1.1 to 1.7 cm aligned and 1.6 to 2.4 % RPE.

**Acceptance.** `odom_ate_aligned_cm <= 5` and `odom_rpe_1m_pct <= 5`: 2.5 cm and 2.09 %, verified.

**Failure analysis.** The robot stopped exactly at Nav2's 0.25 m goal tolerance, so the goal error says nothing about
accuracy. Aligned ATE hides drift by construction; the anchored 5.0 cm and the 10.2 cm at the end are the numbers to quote for
odometry. Localisation (AMCL, 11.6 cm) is still the weakest part of the chain.

**Next task.** 7.14 closes a loop.

### 7.14 Drift after returning to the start

**Objective.** Walk two laps back to the start by odometry and measure what the odometry got wrong.

**Prerequisites.** 7.09, 7.13; [8.11](../s08_feedback-movement/README.md#811-return-to-the-start).

**Theory.** Without loop closure the error at the end of a loop is the accumulated drift. Expressed per metre of path it can be
compared between runs: $e = \lVert\hat{\mathbf p}_N - \mathbf p_N\rVert / L$, and for yaw $|\hat\psi_N - \psi_N|$.

**Implementation.** `run.square(n, 2)`: two laps of the 1.8 m square by the p03 `Follower` on `/odom`, ending on the start pose by
odometry.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.14` (3 runs, each on a fresh simulator).

**Demonstration.** ![Run 3 from above: two laps of the 1.8 m square, the /odom path in blue and the true path in grey, both starting at (-4.45, -3.5) m; the two paths stay within about 0.1 m of each other on every side, and at the end the odometry is 17.8 cm and 17.5 deg off](figures/7.14_return.png)

Run 3 below.

**Measurement.** At the end the robot believed it was home on its start heading. Where it really was (`per_run` in
`results/7.14.json`):

| Run | Path | `/odom` position error | of path | `/odom` yaw error | true distance from start | true yaw change |
|---|---|---|---|---|---|---|
| 1 | 17.03 m | 0.046 m | 0.27 % | 3.7 deg | 0.11 m | 0.8 deg |
| 2 | 17.12 m | 0.136 m | 0.79 % | 11.9 deg | 0.19 m | 11.2 deg |
| 3 | 17.05 m | 0.178 m | 1.05 % | 17.5 deg | 0.21 m | 16.8 deg |

**Acceptance.** `final_error_pct_of_path <= 2` and `final_yaw_error_deg <= 3` in each of 3 runs: failed, 0 of 3, every time on
yaw. Two single runs disagreed (recorded in the `changes` of `acceptance.json`): one failed with 11.5 deg, the other passed
with 1.7 deg and 1.09 % of 17.34 m.

**Failure analysis.** The position drift is within the budget in every run; the heading is not, and how far off it ends
varied between 1.7 and 17.5 deg over the five runs seen. It is the yaw of `/odom`, which the EKF integrates: 7.11 shows
that yaw drifting more than the gyro alone and ending one lap anywhere from 0.2 to 7.8 deg off, so two laps can add up or
cancel. Fixing the EKF yaw (7.11) is the next step, then a loop closure (stage 9) to remove what remains.

**Next task.** 7.15 breaks the lidar instead.

### 7.15 Diagnose failure in a feature-poor corridor

**Objective.** Show where scan registration has no information and what the stack does there.

**Prerequisites.** 7.08, 7.09; [chapter 9, 2.3](../../docs/09-state-estimation.md#23-run-the-registration-on-a-corridor).

**Theory.** The translation information $H = \sum_i w_i\,\mathbf n_j\mathbf n_j^\top$ has eigenvalues $\lambda_1 \le \lambda_2$.
Between two flat parallel walls every normal is across the corridor, so $\lambda_1 = 0$ along it. `registration.py` adds a
prior toward the prediction along any eigenvector with $\lambda_k / N < 0.02$ (Zhang et al., ICRA 2016), so the solve holds the
prediction there instead of sliding.

**Implementation.** `worlds/corridor.world` (from `make_worlds.py`): walls 2 m apart along x through A, closed more than 12 m from
every robot position, so the range crop of `lidar_odom.py` leaves only the two walls. `t715` starts a second `lidar_odom.py`
with `trans_prior:=0.0` on `/lidar_odom_noprior`, walks 12 s at 0.25 m/s, and computes $\lambda_1/N$ for every consecutive
cloud pair at the true relative pose.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.15` (3 runs, each on a fresh simulator; 169 s wall).

**Demonstration.** ![Run 3, distance along the corridor: truth climbs to 2.9 m; the stack's estimate stays at zero for about 2 s and then accelerates backwards to -2.7 m; the no-prior estimate wanders between -0.7 and +2.3 m; right: smallest information per point below 0.02 for every scan](figures/7.15_corridor.png)

**Measurement.** Two batches of three runs on fresh simulators (`per_run` in `results/7.15.json`, runs 1 to 3, and
`results/7.15_batch2.json`, runs 4 to 6). Errors at the end of the walk, against
`/odom_gt`, anchored at the walk start; every estimate ended behind the truth. The last three columns are the along-corridor
speed of the stack's estimate (slope of a line fitted to its position) over the 2 s stand before the walk, the first 2 s of
the walk and the last 2 s; the robot walked at 0.24 m/s.

| Run | Walked | Stack along | Stack across | Reported σ along | No prior along | No prior across | No prior rejected | Stack speed: stand / first 2 s / last 2 s |
|---|---|---|---|---|---|---|---|---|
| 1 | 2.92 m | 2.80 m | 1.6 mm | 1.3 cm | 4.79 m | 273 mm | 41 | +0.01 / -0.02 / +0.11 m/s |
| 2 | 2.91 m | 4.92 m | 10.3 mm | 1.3 cm | 3.71 m | 71 mm | 58 | +0.06 / +0.11 / -0.54 m/s |
| 3 | 2.89 m | 5.60 m | 6.4 mm | 1.4 cm | 0.81 m | 49 mm | 57 | +0.00 / -0.01 / -0.30 m/s |
| 4 | 2.89 m | 2.82 m | 1.2 mm | 1.3 cm | 9.14 m | 309 mm | 53 | -0.01 / -0.01 / +0.03 m/s |
| 5 | 2.88 m | 3.02 m | 1.8 mm | 1.4 cm | 2.46 m | 165 mm | 73 | -0.01 / -0.02 / -0.03 m/s |
| 6 | 2.91 m | 3.07 m | 1.2 mm | 1.2 cm | 4.39 m | 84 mm | 69 | +0.00 / +0.01 / -0.10 m/s |

$\lambda_1/N$ was below 0.02 for 100 % of the pairs in all six (largest 0.005); in the arena (7.08) it never fell below 0.34.
The EKF `/odom` ended where `/lidar_odom` did (run 3: 5.60 m along, reporting σ = 7.7 cm). Two single runs agree: `results/7.15_single_run.json` (stack 3.23 m along, 3 mm across, σ 1.2 cm; no prior 2.71 m, 60
rejected; $\lambda_1/N$ below 0.02 for 98 % of the pairs) and `results/7.15_rerun.json` (4.67 m, 10 mm, σ 1.6 cm; no prior
0.74 m along and 0.29 m across, 46 rejected). In these 8 recorded runs the stack's along error was 2.80 to 5.60 m and its across error
1.2 to 10.3 mm; another run will land somewhere near that range, not necessarily inside it.

Pitfall when you repeat a test inside one process: if the probe subscribes to `/lidar_odom_noprior` again on every repeat,
the second and third runs record each message two and three times. That happened to me once: 100 and 195 "rejections" for
about 130 scans, a test bug and not a stack bug. `Probe.watch` subscribes once.

**Acceptance.** `degenerate_fraction >= 0.9`, `across_error_prior_m <= 0.05`, `along_over_across_ratio >= 10`, in each of 3
runs: 1.00, 1.6 to 10.3 mm, 480 to 1722: verified, 3 of 3. The second batch passed 3 of 3 as well (1.00, 1.2 to 1.8 mm,
1689 to 2648), and so did the two single runs (ratios 1002 and 463). The
task verifies the diagnosis: the failure is where the test says it is. The odometry itself fails here.

**Failure analysis.** Along the corridor the scans carry almost no information, so the stack's estimate is whatever its
prediction makes of it. `lidar_odom.py` predicts translation at constant velocity, and the velocity it carries forward is the
last registered increment. Write $x_k$ for the along-corridor estimate, $v_k$ for that velocity and $\Delta t$ = 0.1 s.
The prediction is $x_{k+1}^- = x_k + v_k\,\Delta t$. With $\lambda_1/N$ below the threshold the solve adds a prior that holds
it there, and the scan's little remaining information moves it by a small $\delta_k$:

$$x_{k+1} = x_k + v_k\,\Delta t + \delta_k, \qquad v_{k+1} = \frac{x_{k+1} - x_k}{\Delta t} = v_k + \frac{\delta_k}{\Delta t}.$$

So the velocity is the running sum of the solve's offsets, and the position is the sum of that sum:

$$v_k = v_0 + \frac{1}{\Delta t}\sum_{i<k}\delta_i, \qquad x_k = x_0 + k\,v_0\,\Delta t + \sum_{i<k}(k - i)\,\delta_i .$$

Nothing in the loop measures the true speed, so the estimate never learns that the robot started walking: the speed of the
stack's estimate over the first 2 s of the walk was -0.02 to +0.11 m/s against 0.24 m/s true. A $\delta$ of the same sign scan
after scan then grows into a parabola. Run 3 is that case (figure): flat for 2 s, then bending backwards to -2.7 m. If
$\delta$ were constant, 2.7 m over $k$ = 110 scans would need $\delta = 2x/k^2$ = 2 × 2.7 / 110² = 0.45 mm per scan; this is an order of
magnitude, not a fit, and it shows how little push per scan is enough. What sets the sign and size of $\delta$ I did not
find: it changed between runs (run 1 ended moving forward at +0.11 m/s, run 2 backward at -0.54 m/s). So the along error is
the true 2.9 m the estimate missed, plus or minus whatever the summed offsets did: from 0.1 m ahead of the start (run 1) to 2.7 m
behind it (run 3). The speed carried in from the stand before the walk does not set the sign: over the 6 batch runs it was
-0.01 to +0.06 m/s, backward in runs 4 and 5 and zero or forward in the others, while the estimate ran backward at the end of
runs 2, 3, 5 and 6 and forward at the end of runs 1 and 4.

Without the prior the along-corridor solve is driven by noise: 41 to 73 registrations per run jumped further than the motion
check allows and were replaced by the prediction (which also halves the velocity), and in the 8 recorded runs the no-prior estimate ended 0.74 to
9.14 m off along and up to 0.31 m across. In run 3 and in `7.15_rerun.json` it happened to end within 0.81 m, which is noise,
not tracking. The worse problem is the reported uncertainty: 1.1 to 1.6 cm along the corridor for an error of 2.8 to 5.6 m,
because the prior's information is counted as if it were a measurement. The EKF trusts that covariance. A fix needs both parts:
report a large variance along a degenerate direction instead of the prior's, and fuse a second source that sees along the
corridor (leg odometry with its 14 % scale bias from 7.03 would have been 0.4 m off instead of 2.8 to 5.6 m). A cheaper first
step: hold the velocity at the commanded or leg-odometry value along a degenerate direction instead of feeding the solve's own
increment back, which breaks the running sum above.

**Next task.** Stage 8 closes the loop on this odometry; stage 9 adds the map that removes the drift of 7.14.
