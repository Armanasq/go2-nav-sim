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
python3 -m pytest -q tasks/s07_state-estimation/tests       # 15 tests, no simulator
python3 tasks/s07_state-estimation/run.py all               # every task; or one id, e.g. run.py 7.08
```

`run.py` starts the simulator and `estimation.launch.py` when they are not running (logs in `logs/`), restarts them when a task
needs the robot fresh on marker A or another world, and starts Nav2 only for 7.13. Each task writes `results/<id>.json` with
its metrics, the thresholds from `acceptance.json` (written before the first run, never loosened) and the verdict. Stop the
stack with `bash scripts/stop.sh`. A full run takes about 25 to 34 min including the simulator restarts: the tasks' own times
(`wall_s` in `results/<id>.json`) add up to 33.9 min, and another full run took about 25 min with 7.15 run once (3 runs of
7.15 take 2.8 min against 0.8 min for one). 7.01, 7.10, 7.11, 7.14 and 7.15 each run 3 times and 7.06 runs 6 times on fresh simulators. On a
machine shared with other simulators a run takes longer.

| Id | Capability | Status | Key number | Where it lives |
|---|---|---|---|---|
| 7.01 | rotation from the gyro | verified | 9 of 9 fresh runs in 3 batches of 3 within 1 deg (0.02 to 0.68 deg) with the zero-rate update and scale factor; zero-rate update alone 0.04 to 0.94 deg in 24 runs (1.185 in a blind check); the standing-bias method: 5 of 9 | `fix_7_01.heading_rate` |
| 7.02 | displacement from commanded velocity | verified | 0.146 m off after 3.22 m (4.5 %) | `estimation.dead_reckon` |
| 7.03 | base velocity from stance legs | verified | legs read 5.3 to 5.6 % slow (13.7 to 13.9 % with the foot centre at rest); CHAMP's `/odom/raw` moved 0.00 m | `fix_7_03.py` rolling-foot model |
| 7.04 | effect of foot slip | verified | leg distance error -13.1 % → -2.8 % on mu 0.2; robot slides 0.03 m/s standing | `worlds/low_friction.world` |
| 7.05 | register two stationary scans | verified | 0.9 mm, 0.006 deg (re-run 0.6 mm, 0.011 deg) | `registration.register` |
| 7.06 | translation between scans | verified | 6 of 6 fresh runs 0.08 to 0.27 cm for 0.58 to 0.59 m with the yaw solved too (guess 3.5 to 4.9 cm off); holding the yaw at the gyro value gave 0.18 to 2.61 cm in the same runs (before: 2.76, 1.37, 2.77 cm in a blind re-run) | same |
| 7.07 | rotation between scans | verified | 0.004 deg for 30.8 deg (re-run 0.023 deg); 30.4 to 34.7 deg off from a zero guess | same |
| 7.08 | motion while walking | verified | 0.60 to 0.81 cm RMS per 2.5 cm step in 10 runs (limit 1.0) | `run.scan_pairs`, `fix_7_08.py` clouds levelled at their stamp |
| 7.09 | continuous odometry | verified | 10.0 Hz, 0 rejections, 1.5 % of an 8.7 m lap | `lidar_odom.py` |
| 7.10 | simple Kalman filter | verified | 6 of 6 fresh runs: KF 0.764 to 0.877 times the RMS error of its measurement (1.4 to 1.7 mm), none gated; 8 recorded walks 0.69 to 0.91; with the 3-sigma gate 1 run in 9 failed (1.013); the first version passed 3 of 15 | `est_7_10.py` (`GATE`) |
| 7.11 | fuse IMU and lidar | verified | 3 of 3 runs: EKF 0.91 to 1.04 cm, yaw 0.255 deg RMS (before: 4.9 to 11.9 cm, 1.4 to 4.5 deg); stack `/odom` unchanged at 1.7 to 9.7 cm | `params/7.11_ekf.yaml` |
| 7.12 | publish odometry and TF | verified | sign test 3 of 3; 601 transforms, 0 off `/odom` | [chapter 9, Task 3](../../docs/09-state-estimation.md#task-3-test-the-rep-103-signs) |
| 7.13 | compare with ground truth | verified | ATE 2.5 cm, RPE 2.09 % on a Nav2 mission | [chapter 9, 4.2](../../docs/09-state-estimation.md#42-from-a-bag-for-a-whole-mission) |
| 7.14 | drift after returning to the start | verified | 3 of 3 runs: 0.004 to 0.029 % of 17.2 m, yaw 0.02 to 0.07 deg when steered on the scan-yaw odometry (on `/odom`: 0.27 to 1.05 %, yaw 3.7 to 17.5 deg) | `fix_7_14.py` |
| 7.15 | feature-poor corridor | verified | 3 of 3 runs in two batches; degenerate in 98 to 100 % of scans; in the 8 recorded runs 2.80 to 5.60 m along error, 1.2 to 10.3 mm across | `worlds/corridor.world` |

Files: `estimation.py` (the logic, no ROS), `est_7_10.py`, `fix_7_01.py`, `fix_7_03.py`, `fix_7_11.py`, `fix_7_14.py` (the methods of 7.10, 7.01, 7.03, 7.11, 7.14), `tests/test_estimation.py`, `run.py` (ROS side and the acceptance tests),
`acceptance.json`, `worlds/make_worlds.py` (writes both worlds from `arena.world`), `results/`, `figures/`. No video: in these
tasks the result is a number on a plot, not a motion.

Two findings run through the stage. The yaw of the stack's `/odom` is the integrated gyro and drifts: the EKF's yaw was worse than
the gyro alone (7.11 before the change: 1.4 to 4.5 deg RMS against 0.9 to 2.9 deg), and the heading of `/odom` ended 3.7 to 17.5 deg
off after the two laps of 7.14 (0.27 to 1.05 % in position). Taking the yaw from scan registration against the walls removed this in
7.11 (0.255 deg RMS) and 7.14 (0.02 to 0.07 deg), but only in a variant node: the stack's `/odom` still has the gyro yaw, and
registration is blind along a corridor (7.15). A constant gyro offset also failed 7.01 until the stationary rate was zeroed instead
(see also [8.11](../s08_feedback-movement/README.md#811-return-to-the-start)). And the registration reports success in two cases where
it is wrong: from a zero guess after a 31 deg turn (7.07), and in the corridor, where it claims 1.1 to 1.6 cm of uncertainty
while 2.8 to 5.6 m off in the 8 recorded runs (7.15).

### 7.01 Rotation from the gyro

**Objective.** Measure how far the robot has turned by integrating the gyro.

**Prerequisites.** [6.04](../s06_sensors-and-perception/README.md#604-integrate-the-gyro-for-heading), which found the
standing drift; this task scores the turns.

**Theory.** With the trunk nearly level, the yaw change is the integral of the body z rate, with the rate set to zero while the
robot is known to be stationary (a zero-rate update, the same idea as the zero-velocity update of legged estimators):

$$\Delta\psi = \int_{t_0}^{t_1} \hat\omega(t)\,dt, \qquad
\hat\omega(t)=\begin{cases}0 & \max_{s\in(t-\tau,\,t]} |\omega_z(s)| < \omega_\text{th}\\ \omega_z(t) & \text{otherwise}\end{cases},\quad \tau = 0.5\ \text{s},\ \omega_\text{th}=0.08\ \text{rad/s}.$$

The window is trailing, so only past samples are used. What the gyro adds to the true rate ($e(t)$ below) is not one constant, which is The result is then divided by a calibrated gyro scale factor, 1.00266 (see "What changed and why").
why the first version of this task, subtracting a standing mean, failed (see "What changed and why").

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
(the larger turn of each run, `tilt_term_abs_max_rads`). Over the 6 s turns of this task that is 0.07 to 0.18 deg. In run 3 of the
earlier standing-bias version the correction moved the two errors by 0.05 and 0.03 deg, the same order. Both are small against
the 0.2 to 1.8 deg errors seen there, so tilt compensation is not where this task's error comes from.


**Implementation.** `t701` in `run.py`: stand 5 s, turn at +0.5 rad/s for 6 s, stand 3 s, turn back, stand 3 s;
`fix_7_01.zero_rate_update` and `fix_7_01.heading_rate` (it divides by `GYRO_SCALE` = 1.00266; self-check: `python3 fix_7_01.py`) and `estimation.integrate` (trapezoid) on `/imu/data`.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.01` (3 runs, each on a fresh simulator). `fix_7_01_probe.py` records all three IMU streams (`results/7.01_probe.json`).

**Demonstration.** ![Integrated gyro yaw against ground truth over two turns of about 160 degrees](figures/7.01_gyro_heading.png)

**Measurement.** Turns of 160 to 169 deg (CHAMP turns slower than commanded). Each run is on a fresh simulator. Worst error of the two turns, each measured to the end of the 3 s stand after it, 9 runs (`results/7.01_after_batch1.json` to `_batch3.json`):

| Run | zero-rate update and scale factor | zero-rate update only | standing bias removed | raw |
|---|---|---|---|---|
| 1 | 0.49 deg | 0.22 deg | 0.43 deg | 0.82 deg |
| 2 | 0.13 deg | 0.33 deg | 0.77 deg | 0.70 deg |
| 3 | 0.56 deg | 0.30 deg | 1.14 deg | 0.99 deg |
| 4 | 0.02 deg | 0.46 deg | 0.79 deg | 0.45 deg |
| 5 | 0.20 deg | 0.59 deg | 1.05 deg | 0.36 deg |
| 6 | 0.25 deg | 0.68 deg | 1.05 deg | 1.33 deg |
| 7 | 0.68 deg | 0.62 deg | 1.60 deg | 1.19 deg |
| 8 | 0.40 deg | 0.63 deg | 0.69 deg | 1.19 deg |
| 9 | 0.37 deg | 0.30 deg | 1.00 deg | 0.66 deg |

On the 9 calibration recordings and 6 more, the zero-rate update alone gave 0.04 to 0.94 deg.

**Acceptance.** `turn_error_deg <= 1.0` with the zero-rate update and the scale factor, in each of 3 runs: 0.49, 0.13 and 0.56 deg, verified (3 of 3); two more batches of 3 passed (0.02, 0.20, 0.25 and 0.68, 0.40, 0.37 deg). The largest of the 9 is 0.68 deg.

**Failure analysis (of the first version, kept as the reason for the change).** The first method assumed one constant offset, measured while standing. The standing mean was -4.4 to +1.5 mrad/s over 9 recordings while the true rate was within 0.3 mrad/s of zero, and inside the turns the offset was -0.3 to +1.3 mrad/s regardless of it, so subtracting it moved the answer by up to 0.8 deg in the wrong direction (worst error 1.30, 0.90, 1.79 deg in batch 1 against 0.35 to 1.30 deg raw). After the first turn the gyro averaged about 8 mrad/s below the true rate in 4 of 9 recordings for 3 s, 1.4 deg that no constant can cancel. Remaining limit: on a simulator that has run for minutes under a load average of about 68, four repeated turns gave 1.65 to 2.98 deg with the new method, because the simulated gyro and the simulated pose disagree by 1 to 2 % there (`results/7.01_probe.json`).

**Failure analysis (of the second version, the zero-rate update alone).** The zero-rate update removes what the gyro reads while standing (+1.5 to -9 mrad/s with a true rate of 0, 0.2 to 1.6 deg per stand) but the turn itself carried a second error: over 18 steady turns on 9 fresh simulators the gyro read 1.00266 times the true yaw rate (standard deviation 0.00106). On a 165 deg turn that is +0.44 deg, signed with the turn, and its scatter is 0.18 deg. Added to the stand leftovers the worst error of a run was 0.04 to 0.94 deg in 24 runs and 1.185 deg in a check by someone else, against a limit of 1.0, so a pass of 3 of 3 happened by luck of the draw. Remaining limit: a simulator that has run for minutes (four repeated turns 1.65 to 2.98 deg) and the cause of the factor, which I did not find: it is the same on the 100 Hz sample, the 10 ms mean and the 1 kHz stream, and the tilt correction does not change it.

**What changed and why.** *Picture.* A gyro is a thermometer for rotation that reads slightly wrong even when nothing moves. When the robot is standing we know the rotation is zero, so we should not integrate what the gyro says, and we should not try to guess one correction number for the whole experiment either.

*Derivation.* The integral over a turn plus the stand that follows it, from $t_a$ to $t_b$, with measured rate $\omega_z = \dot\psi + e(t)$ ($e$ is everything the gyro adds, in rad/s):

$$\hat{\Delta\psi} - \Delta\psi = \int_{t_a}^{t_b} e(t)\,dt = \sum_p \bar e_p\,T_p ,$$

with phases $p$ (turn, stand) of duration $T_p$ and mean error $\bar e_p$. Removing a standing mean $b=\bar e_\text{stand0}$ changes it to

$$\sum_p (\bar e_p - b)\,T_p ,$$

which is smaller only if $\bar e_p \approx b$ in every phase. With $T_\text{turn} = 6$ s, $T_\text{stand} = 3$ s and $b = 1.5\times10^{-3}$ rad/s the term $b\,(T_\text{turn}+T_\text{stand}) = 0.0135$ rad $= 0.77$ deg is added to the error whenever $\bar e_\text{turn}\neq b$. The zero-rate update sets the integrand to zero where the robot is known to be stationary:

$$\hat\omega(t)=\begin{cases}0 & \max_{s\in(t-\tau,\,t]} |\omega_z(s)| < \omega_\text{th}\\ \omega_z(t) & \text{otherwise}\end{cases},\qquad \tau = 0.5\ \text{s},\ \omega_\text{th}=0.08\ \text{rad/s}.$$

Then the stand phases contribute $\bar e_\text{stand}\cdot 0$ and only the turn phases contribute $\bar e_\text{turn}T_\text{turn}$. The window is trailing, so only past samples are used and it can run online. Its price is lag: after the last large sample the update stays off for $\tau$, so up to $\tau\,\bar e_\text{stand}\approx 0.5\times 8\times10^{-3} = 4\times10^{-3}$ rad $=0.23$ deg of stand offset is still integrated.

*Choosing the threshold.* It has to be above the stand noise and below the lowest rate in a turn that is sustained over $\tau$. In the first recording I looked at, the largest $|\omega_z|$ while standing was 0.037 rad/s before the turns and 0.050 rad/s after the first, while the turn at 0.5 rad/s read between -0.23 and 1.41 rad/s step by step. $\omega_\text{th}=0.08$ sits above the first and below the swing; if a 0.5 s window of a turn ever held only samples under 0.08 the method would zero real rotation, which the 9 passes did not show.

*Worked example (probe recording 8, `results/7.01_probe.json`).* Standing before the turns the gyro read $+1.50$ mrad/s with a true rate of $+0.08$ mrad/s. The + turn read $469.17$ against a true $468.17$ mrad/s (+1.0 mrad/s, 0.2 %); over 6 s that is 0.34 deg. Subtracting the standing 1.50 mrad/s moved the integral by $1.5\times10^{-3}\times 9 = 0.77$ deg, and the post-turn stand read $-7.22$ against $+1.22$ mrad/s. The worst error was 1.82 deg with the standing bias removed and 0.54 deg with the zero-rate update.

*What I saw.* I first suspected tilt (roll times the y rate). With the roll and pitch of the IMU message the Euler-rate yaw rate changed the turn means by at most 0.5 mrad/s, and with the `/odom_gt` quaternion rotating the body rate into the world frame the errors moved by 0.0 to 0.4 deg: not the cause. I then recorded the 100 Hz sample (`/imu/data`), the 10 ms mean of a 1 kHz IMU (`/imu/avg`) and the 1 kHz stream on the same runs: the 100 Hz sample and the 10 ms mean agreed on the stand offsets and on the turn means within 1 to 2 mrad/s in the recordings I compared, so aliasing of trunk vibration is not the cause either (the raw 1 kHz topic lost about 40 % of its messages in my subscriber, so I did not score it). Shifting `/odom_gt` by up to 60 ms in 10 ms steps did not reduce the residual (best shift 0.00 s in 4 recordings). What did explain the errors was the phase table above. In 5 of 9 recordings the zero-rate update was within 0.2 to 0.6 deg; in the series on the long-running simulator it was not, and I report that as the limit.

*Second change: a scale factor.* *Picture.* A speedometer that always reads 0.3 % high is wrong by the same fraction on every trip, whatever you do at the traffic lights. Zeroing the stands fixed the traffic lights; the turn needed the speedometer corrected.

*Derivation.* Let the measured rate be $\omega_z = (1+\epsilon)\,\dot\psi + b(t)$ with a scale error $\epsilon$ and an offset $b$ that matters only while the robot stands. The integral over a turn of angle $\Delta\psi$ plus the stand after it is

$$\hat{\Delta\psi}-\Delta\psi=\epsilon\,\Delta\psi+\int_\text{stand} b\,dt+\int_\text{turn} b\,dt .$$

The zero-rate update removes the second term (up to the 0.5 s window). The first term grows with the turn: it is $\epsilon\,\Delta\psi$, with sign. Estimating $\epsilon$ against a reference rotation, as on a rate table, from $n$ steady turns,

$$1+\hat\epsilon=\frac1n\sum_{k}\frac{\int\omega_z\,dt}{\Delta\psi_k},\qquad \hat\omega=\frac{\omega_z}{1+\hat\epsilon}$$

removes it up to the scatter $\sigma_\epsilon\,\Delta\psi$ of the factor between turns. Here $1+\hat\epsilon=1.00266$ and $\sigma_\epsilon=0.00106$, so the first term falls from $0.00266\times165^\circ=0.44^\circ$ to a scatter of $0.00106\times165^\circ=0.18^\circ$.

*Worked example (a recording of the `run.py` stack, +0.5 rad/s turn of 165.57 deg, -0.5 rad/s turn of -165.41 deg).* Raw gyro: +0.57 and -0.64 deg off. Zero-rate update: +0.61 and -0.46 deg. With the factor: $0.61-0.00266\times165.57=+0.17$ deg and $-0.46+0.00266\times165.41=-0.02$ deg (the code gives +0.17 and -0.02). Worst error 0.61 deg without the factor and 0.17 deg with it.

*What I saw (scale factor).* The yaw in the IMU message and the yaw in `/odom_gt` agree to 0.00 deg over a turn, so the gap is between the gyro and the simulator's own pose. It is the same size on the 100 Hz sample, the 10 ms mean and the 1 kHz stream (0.1 to 0.6 % in every recording), and the Euler-rate yaw rate with the IMU roll and pitch (0.8 and 0.6 deg rms) does not change it. The 1 kHz stream loses 12 % of its messages even with a reliable subscriber (775 per simulated second at load average 57), so it is not a cleaner reference. The factor measured on the 1 kHz-IMU simulator (1.00266, 18 turns) and on the `run.py` stack (1.0026, 12 turns) agree, and the 15 runs that were not used for it gave 0.02 to 0.68 deg with it (0.15 to 0.42 on 6 of them, 0.02 to 0.68 on the 9 above).

*Pitfalls.*
- A bias taken from a short standing window is a valid correction only if the offset is the same later. Here it was not, in size or sign. Compare the standing mean with the mean over the motion before trusting it.
- Compare angles at the end of the settling stand, where the true rate is zero, otherwise a 20 ms time offset between `/odom_gt` (50 Hz) and the IMU alone gives $0.5\ \text{rad/s}\times0.02\ \text{s} = 0.57$ deg.
- (my inference from one recording) The threshold must not be inside the gait's own rate swing: a window shorter than one step cycle (about 0.3 s) would zero the low parts of the swing in the middle of a turn.
- A stand that is not stationary (the robot still coasting in the last second of a turn) is integrated until the gyro drops under the threshold for $\tau$; do not shorten the window to hide this.
- Do not call the result a calibration: it throws information away while standing. Over minutes of walking the heading still needs a second source (7.11, 7.14).
- A scale factor is only valid for the sensor it was measured on and for turns of similar rate (here 0.5 rad/s). I measured one rate; at other rates the factor is unknown.
- Calibrate against a reference rotation, never against the same run you score: here the factor comes from 9 separate recordings and is held fixed.
- Compare angles at the end of the settling stand, where the true rate is zero.
- The zero-rate update lags by its 0.5 s window; at the end of a turn up to 0.25 deg of stand offset is still integrated.
- A scale factor does not replace the zero-rate update: with the factor alone the stand after the first turn (-0.2 to -1.6 deg) remains.
- A 1 kHz message stream is not a lossless integral: count the messages before trusting it (12 % missing here).

*Where it leads.* Every later dead-reckoning task integrates this same rate; the update is the same trick legged estimators use at foot contact (zero-velocity update), applied to the whole trunk.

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
([chapter 9, 1.1](../../docs/09-state-estimation.md#11-write-down-the-stance-foot-model)). The first model took the centre of the
foot sphere as the point at rest, $\mathbf v_b = -\boldsymbol\omega \times \mathbf p_f - \dot{\mathbf p}_f$. The foot is a sphere of
radius $r$ that rolls, so the point at rest is the contact point below the centre and the model needs a rolling term (derived
under "What changed and why"):

$$\mathbf v_b=-\boldsymbol\omega\times\mathbf p_f-\dot{\mathbf p}_f+r\,\boldsymbol\omega_f\times\hat{\mathbf u}$$

Nothing measures contact in this simulation, so the stance pair is guessed: of the two trot diagonals, the one whose feet are
lower.

**Implementation.** `fix_7_03.py`: `foot_radius` reads $r$ from the collision sphere in `/robot_description`,
`leg_velocity_rolling` adds the rolling term and `walk_metrics` is the measurement (called by `t703` in `run.py`), on `leg_chains`
and `foot_and_jacobian` from `docs/img/c09-leg-odometry.py`. $\dot{\mathbf p}_f$ is differentiated from positions, not taken from the
chattering `velocity` field of `/joint_states`. The IMU roll and pitch (not ground truth) give the up vector; ground truth only
scores. `estimation.leg_velocity` and `leg_walk` are unchanged (centre at rest) because 7.04 still uses them.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.03`

**Demonstration.** ![Forward velocity from the stance legs following ground truth about 5 percent low while walking](figures/7.03_leg_velocity.png)

**Measurement.** Walking 10 s at 0.25 m/s, `/joint_states` at 250 Hz, three fresh simulator runs. With the foot centre taken as at rest (the first model) the legs read -13.7 %, -13.9 % and -13.9 % in speed. With the foot as a rolling sphere of radius 0.02 m (read from the URDF) they read -5.3 %, -5.5 % and -5.6 % (0.232, 0.231 and 0.231 m/s against 0.245 m/s true), and -4.9 %, -4.7 % and -4.1 % in distance (2.29 m against 2.41 m in run 1). Standing, $|\dot{\mathbf p}_f|$ was 0.019, 0.014 and 0.017 m/s. CHAMP's `/odom/raw` published 1085, 1209 and 1092 messages and moved 0.00 m in each; `/foot_contacts` has 0 publishers.

**Acceptance.** `leg_speed_error_pct_abs <= 10` and `standing_leg_speed_ms <= 0.05`: 5.3 %, 5.5 % and 5.6 % and at most 0.019 m/s in three runs, passed.

**Failure analysis (of the first version).** The first version failed at 13.7 % in all three runs: a scale error, not noise. The legs saw the motion, but the model put the wrong point at rest. The foot is a sphere of radius 0.02 m centred on the foot frame, and in stance it rolls. The point that does not move is the contact point, 0.02 m below the centre. Taking the centre as fixed misses the forward motion of the centre, $\boldsymbol\omega_f\times r\hat{\mathbf u}$, and that motion is about 8 points of the 14. What remains (-5 %) is not explained: a radius of 0.03 m would remove it on the two walks I tried offline, which suggests the effective rolling radius on this soft contact is larger than the geometric one, or the stance guess (the diagonal whose feet are lower) still counts a lifting foot. CHAMP's own estimator integrates nothing because the patch removed the Gazebo contact node ([chapter 9, 1.4](../../docs/09-state-estimation.md#14-see-why-champs-leg-odometry-fails-here)).

**What changed and why.**

*Picture.* Think of a wheel. If you tracked the hub of a rolling wheel and assumed the hub stays still while the wheel touches the ground, you would conclude the car does not move. The hub moves; the contact point is the one that is at rest. A Go2 foot is a small ball, 4 cm across, and each stance step rolls it forward over a few centimetres.

*Derivation.* Write velocities in `base_link`. Let $\mathbf v_b$ be the trunk velocity, $\boldsymbol\omega$ the gyro, $\mathbf p_f(\mathbf q)$ the foot-sphere centre. The world velocity of the centre, expressed in `base_link`, is

$$\mathbf v_c = \mathbf v_b + \boldsymbol\omega\times\mathbf p_f + \dot{\mathbf p}_f .$$

The old model set $\mathbf v_c=\mathbf 0$ and solved for $\mathbf v_b$. For a sphere of radius $r$ rolling without slipping, the contact point $\mathbf x_c=\mathbf p_f-r\hat{\mathbf u}$ has zero velocity, where $\hat{\mathbf u}$ is the world vertical in `base_link`. A rigid body moves as $\mathbf v_{x}=\mathbf v_c+\boldsymbol\omega_f\times(\mathbf x-\mathbf p_f)$, so

$$\mathbf 0=\mathbf v_c+\boldsymbol\omega_f\times(-r\hat{\mathbf u})\ \Rightarrow\ \mathbf v_c=r\,\boldsymbol\omega_f\times\hat{\mathbf u}.$$

Here $\boldsymbol\omega_f$ is the absolute angular velocity of the foot link, the gyro plus every joint rate along its axis in `base_link`: $\boldsymbol\omega_f=\boldsymbol\omega+\sum_i\dot q_i\,\mathbf a_i$. Solving for the trunk velocity:

$$\boxed{\mathbf v_b=-\boldsymbol\omega\times\mathbf p_f-\dot{\mathbf p}_f+r\,\boldsymbol\omega_f\times\hat{\mathbf u}}$$

The first two terms are the old model; the last is the rolling term. Units: $r$ [m] times rad/s gives m/s. With roll $\phi$ and pitch $\theta$ from the IMU, $\hat{\mathbf u}=(-\sin\theta,\ \sin\phi\cos\theta,\ \cos\phi\cos\theta)^\top$. For level walking $\hat{\mathbf u}\approx\hat{\mathbf z}$ and the term is $r\,\omega_{f,y}$ along $x$ (pitch rate of the shank).

*Worked example.* $r=0.02$ m. In my recorded walks the shank pitch rate of a stance foot (upper plus lower joint rates plus gyro $y$) averaged 1.25 rad/s in magnitude, so the rolling term is at most $0.02\times1.25=0.025$ m/s, about 10 % of the 0.25 m/s command. Averaged over the stance pair, the correction I measured was 8.3 points: -13.65 % became -5.32 % in run 1, that is 0.2321 against 0.2452 m/s true, where the centre model gave about 0.2117 m/s.

*What I observed.* The first thing I checked was whether the error was noise: with the old model I recorded two walks and both read -13.8 % and -13.1 %, and the three fresh runs read -13.7 % to -13.9 %, so it was a constant. I then looked at the per-foot velocities over one second of walking: the stance feet read steadily about +0.19 to +0.21 m/s while the true trunk speed swung between 0.21 and 0.30 m/s, which pointed at a bias of the stance model itself (the stance feet are steady at about 0.2 m/s, the trunk is not). Sweeping the radius offline (walk a: 0, 0.01, 0.02, 0.03 m gave -13.8, -9.7, -5.5, -1.3 %) showed the error falling linearly, about 4.1 points per centimetre, so the sphere is the first-order cause. I did not tune $r$ to the data: the URDF value is used.

*Pitfalls.* (1) Take $r$ from the URDF collision geometry, not the visual: the visual sphere is 0.01 m, the collision sphere is 0.02 m, and the visual radius would give half of the correction (0.01 m gave -9.7 % on walk a, offline). (2) The rolling term needs the foot's absolute angular velocity; adding only the gyro, or only the joint rates, is wrong. (3) $\hat{\mathbf u}$ needs the sign of gravity right: using $-\hat{\mathbf z}$ moves the correction the wrong way and makes the error worse (offline on walk a, radius -0.02 m read -22.1 %). (4) Differentiating the joint positions at 250 Hz with `np.gradient` is fine; the `velocity` field chatters. (5) The correct point still assumes no slip; on mu 0.2 (7.04) it over-reads. (6) A healthy plot: the leg curve rides the ground truth with ripple at the gait period; a constant offset below the truth means a bias in the model, not noise.

*Bigger picture.* A 5 % scale error on leg velocity is 5 % per metre of dead reckoning; the filter later (7.11 onward) can absorb a constant scale as a bias state, but only if it is small and constant, so removing the physical part first leaves the filter less to explain. On hardware the foot is usually a rubber ball with a deformable contact, which is why the effective radius, not the CAD radius, is often what you calibrate.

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

**Theory.** The yaw starts at the gyro value and is solved together with $\mathbf t$. If the yaw were held fixed, only
$\mathbf t$ would be solved, $\Delta\mathbf t = -H^{-1}\mathbf g$ with $H = \sum w_i \mathbf n_j\mathbf n_j^\top$,
$\mathbf g = \sum w_i r_i \mathbf n_j$, and any yaw error would be absorbed into the translation (see What changed and why). The association gate shrinks from 0.8 m to
0.25 m over the iterations, so the guess has to be within a few tens of centimetres.

**Implementation.** Scan, walk 2.5 s at 0.25 m/s, stand 3 s, scan. Guess: 7.02's dead reckoning for the translation and 7.01's
integrated gyro for the yaw; `register(..., fix_yaw=False)`, so the yaw starts at the gyro value and is solved with the
translation. The same solve from a zero translation guess is reported, and so is the earlier method (`fix_yaw=True`, yaw held at
the gyro value) on the same scans.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.06` (6 runs, each on a fresh simulator).

**Demonstration.** ![Second scan at the command guess, slightly offset, and after registration, on top of the first](figures/7.06_translation.png)

**Measurement.** Six runs on fresh simulators (`per_run` in `results/7.06.json`; the figure is run 6). Yaw error is the gyro's
integral over the 6 s between the scans against `/odom_gt`; "yaw held" is the earlier method on the same scans:

| Run | True step | Guess error | Gyro yaw error | Yaw held: error | Registered error | Registered yaw error | Matches | Zero guess: ended at | Zero guess: error |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.594 m | 3.5 cm | 0.21 deg | 1.23 cm | 0.08 cm | 0.007 deg | 278 | 0.066 m | 0.528 m |
| 2 | 0.593 m | 3.9 cm | 0.04 deg | 0.18 cm | 0.16 cm | 0.032 deg | 272 | 0.007 m | 0.586 m |
| 3 | 0.590 m | 4.1 cm | 0.23 deg | 1.39 cm | 0.27 cm | 0.032 deg | 277 | 0.310 m | 0.280 m |
| 4 | 0.583 m | 4.9 cm | 0.19 deg | 1.28 cm | 0.17 cm | 0.009 deg | 302 | 0.269 m | 0.314 m |
| 5 | 0.589 m | 4.5 cm | 0.41 deg | 2.61 cm | 0.14 cm | 0.015 deg | 287 | 0.300 m | 0.289 m |
| 6 | 0.582 m | 4.9 cm | 0.19 deg | 1.14 cm | 0.13 cm | 0.003 deg | 295 | 0.006 m | 0.577 m |

Before the change, a blind re-run of the first method gave 2.76, 1.37 and 2.77 cm (`results/7.06_before_failed.json`; 1 of 3
passing), where the first version had recorded 0.48, 0.46 and 1.09 cm and a single run 1.90 cm. I also recorded six more fresh
runs offline (raw scans, IMU, `/odom_gt`, commands) before editing anything. On those the held-yaw solve gave 0.07 to 4.19 cm
(gyro yaw error 0.01 to 0.68 deg), the yaw-free solve 0.15 to 0.37 cm, and holding the true yaw gave 0.12 to 0.24 cm.

**Acceptance.** `translation_error_m <= 0.02` in each of 6 runs: 0.08, 0.16, 0.27, 0.17, 0.14 and 0.13 cm, verified (6 of 6).
The limit is unchanged; the largest error is 0.27 cm, one tenth of it.

**Failure analysis.** *Of the first version (yaw held at the gyro value).* The error was not noise in the lidar. It was the gyro
yaw error carried into the translation. The 3 s stand and 2.5 s walk between the scans let the gyro drift by 0.01 to 0.68 deg
(offline recordings) while the robot's true heading change was between -0.9 and +0.6 deg (the gait yaws the trunk a little even
for a zero turn command). Holding the yaw wrong by $\delta\psi$ makes the solve shift the translation to compensate: in the six
offline recordings the shift was 0.7, 4.2, 2.1, 0.1, 0.3 and 0.3 cm for a yaw error of 0.12, 0.68, 0.36, 0.01, 0.09 and 0.05 deg,
a ratio of 3.4 to 3.5 m per radian wherever the error was large enough to read. With the yaw error from the table above the same
ratio gives 1.3 cm at 0.21 deg and 2.6 cm at 0.41 deg, which is what the "yaw held" column shows. So the run-to-run spread
(0.07 to 4.19 cm) is the spread of the gyro's yaw error, and a 2 cm limit is crossed at 0.32 deg. *Of the zero guess.* From a
zero translation guess the solve never reached the step: twice it stayed at the start, three times it ended 0.27 to 0.31 m out,
once 0.07 m. It still reported success, because `register` returns `ok` whenever 25 or more points match (112 to 137 here).
With the true step 0.58 m away and an association gate that shrinks from 0.8 to 0.25 m, the points pair with the nearest wrong
surface and the solve settles there. Registration is local and needs the prediction, which is why `lidar_odom.py` predicts with
constant velocity and registers 10 times per second, so each step is a few centimetres.

**What changed and why.** *Picture.* Imagine pinning one photograph of a room on top of another. If you insist that the second
photo is turned by exactly the angle your compass says, and the compass is off by a third of a degree, you can still make the
walls overlap by sliding the photo sideways. The slide is the error, and it is large because the walls are far away.

*Derivation.* For a matched point $\mathbf p_i$ (scan 2, robot frame) with wall normal $\mathbf n_i$, the point-to-line residual of
the pose $(\mathbf t,\psi)$ is $r_i=\mathbf n_i^\top(R(\psi)\mathbf p_i+\mathbf t-\mathbf q_i)$. Its linearisation is
$$r_i\approx r_i^0+\mathbf n_i^\top\delta\mathbf t+\mathbf n_i^\top\,\hat{\mathbf z}\times(R\mathbf p_i+\mathbf t)\,\delta\psi
=r_i^0+\mathbf n_i^\top\delta\mathbf t+j_i\,\delta\psi .$$
Stacking the points, the normal equations are
$$\begin{bmatrix}H_{tt}&\mathbf h_{t\psi}\\\mathbf h_{t\psi}^\top&h_{\psi\psi}\end{bmatrix}
\begin{bmatrix}\delta\mathbf t\\\delta\psi\end{bmatrix}=-\begin{bmatrix}\mathbf g_t\\g_\psi\end{bmatrix},\quad
H_{tt}=\sum w_i\mathbf n_i\mathbf n_i^\top,\ \mathbf h_{t\psi}=\sum w_i j_i\mathbf n_i .$$
Start from the true pose, so $\mathbf g_t\approx 0$, and set the yaw wrong by $\epsilon$ and hold it ($\delta\psi=\epsilon$ is
what the solver is forced to accept). The first block row then gives the translation it settles on:
$$\delta\mathbf t=-H_{tt}^{-1}\mathbf h_{t\psi}\,\epsilon=\mathbf k\,\epsilon .$$
Units: $H_{tt}$ is dimensionless (sum of weights), $\mathbf h_{t\psi}$ is in metres, so $\mathbf k$ is metres per radian. It is the
weighted mean of the lever arms $j_i$ over the wall normals. Solving for $\psi$ as well makes the second row bring $\epsilon$ back
to the value that minimises the residual, and the shift disappears.

*Worked example.* In the six offline recordings I computed $\mathbf k$ at the true pose from the first scan's lines and the
second scan's points: $|\mathbf k|$ = 3.68, 3.69, 3.60, 3.47, 3.42 and 3.81 m per radian, for a mean point range of 5.5 to 5.9 m
and 260 to 293 matches. For recording 2, yaw error 0.68 deg = 11.9 mrad, so $3.69\times0.0119=4.4$ cm predicted against 4.19 cm
measured. For run 5 of the table, 0.41 deg = 7.2 mrad gives 2.6 cm, the measured 2.61 cm.

*What I saw.* Before editing anything I held the true yaw (from `/odom_gt`) in the six recordings: the error fell to 0.12 to 0.24 cm,
the same as solving for the yaw (0.15 to 0.37 cm). That ruled out the lidar, the dead-reckoned guess and the scan timing, and
left the yaw. The first version's pass with 3 runs was a draw of small gyro errors, not a property of the method. Solving the yaw gave 0.08 to
0.27 cm in 6 of 6 fresh runs and left the translation guess and the 2 cm limit as they were. The recovered yaw is within 0.003
to 0.032 deg of the truth, better than the gyro's 0.04 to 0.41 deg.

*Pitfalls.* (1) Fixing an angle to an uncertain sensor value makes the other states absorb its error; whether that is acceptable
depends on the lever arm $\mathbf k$, which here is 3.6 m. (2) A translation-only solve is a good idea only if the yaw is better
than limit / lever = 0.02 / 3.6 = 5.6 mrad = 0.32 deg; the 6 s gyro integral here is not (up to 0.68 deg). (3) The yaw-free solve
needs scene structure in two directions: in a corridor it is blind along the axis and the translation prior of `register`
takes over (7.15).

*Bigger picture.* The yaw from registration here (0.003 to 0.032 deg) is better than the integrated gyro (0.04 to 0.41 deg),
so the estimator that should be trusted for heading between two scans is the scan match, and the gyro is the prediction. 7.07
uses the same order (gyro guess, then a free yaw solve).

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
Chaining the steps gives a path, $T_k = T_{k-1}\,\Delta T_k$, whose error grows with every step. The scans are registered in
`base_footprint`, the frame under the trunk that is gravity-aligned (`base_tf:=legs`: its transform to `base_link` carries
the IMU roll and pitch). Each cloud must therefore be moved into that frame with the transform valid at the cloud's own stamp.

**Implementation.** `run.scan_pairs`: 10 s of clouds while walking 8 s at 0.25 m/s, each registered onto the previous one
(`fix_yaw=True`), and the smallest information per matched point (`estimation.info_per_point`) at each pair. 7.08 gives
`scan_pairs` a converter from `fix_7_08.AtStamp`, which looks the transform up at `msg.header.stamp` in its own tf buffer
(120 s of history), the way `lidar_odom.py` does.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.08` (5 fresh simulators, about 2.5 min)

**Demonstration.** ![Per-pair translation error over time and the chained path against ground truth](figures/7.08_walking_pairs.png)

**Measurement.** Two batches of 5 fresh simulators (`results/7.08_batch1.json`, `results/7.08.json`), 99 or 100 pairs per run,
77 or 78 of them while walking, true step 2.44 to 2.48 cm per pair. Per-pair error, RMS over the walking pairs: 0.81, 0.67,
0.78, 0.63, 0.68 cm and 0.75, 0.71, 0.60, 0.79, 0.76 cm (mean 0.72, standard deviation 0.07, worst 0.81); worst single pair 1.5 to
2.2 cm. Chained over 1.99 m the pairs drift 0.45 to 2.4 cm (0.23 to 1.21 %). Smallest information per point 0.32 to 0.37: never
near the 0.02 degeneracy threshold in the arena. On the same recordings the earlier conversion (latest transform) gives 1.06, 0.99,
1.02, 0.97, 0.94, 0.99, 1.04, 0.83, 1.03 and 1.04 cm (mean 0.99, standard deviation 0.07), recorded in each run as
`pair_translation_rmse_latest_tf_m`: 5 of those 10 are over the limit.

**Acceptance.** `pair_translation_rmse_m <= 0.01` in each of 5 runs: 10 of 10 runs passed, largest 0.0081 m (`results/7.08.json`
is the second batch).

**Failure analysis.** The first version passed once at 0.0070 m and failed on a blind rerun at 0.0108 m. I then ran it on fresh
simulators and got 0.0100, 0.0093 and 0.0094 m, so the check sat on the limit and the verdict was a coin flip (5 of the 10
runs above, same method, were over). The error was not random:

- It was not timing. Shifting the cloud stamps against the ground truth by -0.06 to +0.06 s moved the minimum by at most 0.0004
  m (0.0100 to 0.0096 m at +0.02 s in run 0), `results/7.08_diagnosis.json`.
- It was not a bias. The mean per-pair error in x and y was -0.4 to +0.1 mm, but each axis had 0.63 to 0.72 cm RMS, and its
  autocorrelation was -0.3 to -0.55 at a lag of 2 pairs and +0.4 to +0.5 at a lag of 5 pairs: a ripple with the gait, period about 0.5 to 0.6 s.
- It followed the trunk tilt. Over three recordings the y error correlated -0.74 to -0.80 with the roll change between the two
  scans and the x error +0.64 to +0.74 with the pitch change; the roll and pitch ranged -2.7 to +3.0 deg and -3.2 to +1.2 deg.
  The least-squares slopes were 0.32 to 0.36 m per rad in x and -0.26 to -0.31 m per rad in y, a lever arm of about 0.3 m.

That lever arm is a height: the scan was not levelled. `run.Probe.to_base` asked tf for the latest transform and `run.py`
converts the recorded clouds after the walk, when the robot stands still, so every cloud was levelled with the final standing
tilt instead of its own. The check was not measuring the estimator the task names: `lidar_odom.py` looks the transform up at
the cloud's stamp (its line 139), so the stack levels each scan with the tilt it had and the check did not.

**What changed and why.** *Picture.* Hold a torch against a wall and nod your head slightly. The spot on the wall moves up and
down, but a spot on a wall 3 m away also moves sideways if the torch sits 30 cm in front of your neck's pivot. A scanner on a
rocking trunk does the same to every wall point, and a program that compares two scans reads that shift as the robot having
moved. The cure is to describe both scans with the same gravity-aligned frame, using the tilt each scan actually had.

*Derivation.* Let $\mathbf p=(x,y,z)$ be a point in the tilted `base_link` frame and let $\phi,\theta$ be roll and pitch. The
gravity-aligned frame of `trunk_tf.py` is $\mathbf p_L=R_y(\theta)R_x(\phi)\,\mathbf p$, whose first two rows are
$$x_L=\cos\theta\,x+\sin\theta\sin\phi\,y+\sin\theta\cos\phi\,z,\qquad y_L=\cos\phi\,y-\sin\phi\,z .$$
For angles of a few degrees, $x_L\approx x+z\theta$ and $y_L\approx y-z\phi$. A scan converted with a fixed tilt therefore has
its wall points displaced by $(-z\theta,\,+z\phi)$ relative to the levelled scan, with $\theta,\phi$ the tilt at the scan's time. Two scans
taken $\Delta t=0.1$ s apart differ by $(-z\,\Delta\theta,\,+z\,\Delta\phi)$ and registration, which cannot tell a shifted wall from a moved
robot, returns that as translation error (the robot-motion estimate has the opposite sign to the wall shift, which gives the signs of the slopes above). With $\bar z$ the mean height of the used points above the trunk origin,
$$\sigma_x\approx\bar z\,\sigma_{\Delta\theta},\qquad \sigma_y\approx\bar z\,\sigma_{\Delta\phi}.$$
Units: m = m $\cdot$ rad. The point heights come from the band, 0.30 to 1.0 m above the floor with the trunk origin about 0.22 m
up, so about 0.1 to 0.8 m above the origin.

*Worked example.* Over three recordings the IMU roll and pitch changed between scans by 0.018 to 0.022 and 0.013 to 0.015 rad
RMS (1.1 and 0.8 deg). With the measured lever arms, $0.34\times0.014\approx0.48$ cm in x and $0.28\times0.020\approx0.56$ cm in
y. The two add in quadrature to 0.74 cm. The error I observed beyond what the levelled scans have is
$\sqrt{0.0099^2-0.0072^2}=0.68$ cm (means of the 10 runs of each conversion). That is close enough that I did not look for a second
cause. I did not separate what is left, 0.72 cm RMS on a 2.5 cm step. Candidates (my inference, not tested): the 15 cm voxel grid, and
the gyro yaw, which was 0.08 deg RMS per pair away from ground truth in the old recordings and leaks into translation with the wall
distance (3 m $\times$ 0.0014 rad is 0.4 cm).

*The fix.* In `fix_7_08.AtStamp`, `tf2_ros.Buffer(cache_time=120 s)` plus a `TransformListener` created before the walk, and
`lookup_transform(base_footprint, lidar_frame, msg.header.stamp)` for every cloud. Same registration, same ground truth, same threshold.
Four fresh runs measured both conversions on the same recordings: 0.0089, 0.0104, 0.0092, 0.0095 m with the latest transform and
0.0069, 0.0076, 0.0068, 0.0068 m with the stamp transform.

*Expert notes.* (1) With `base_tf:=champ` the transform is constant and `Time()` is harmless; with `legs` the frame is time-dependent and every lookup
needs a stamp. (2) tf's default cache is 10 s; a
lookup at a stamp older than that fails, so either convert in the callback or enlarge the cache as here. (3) The levelling is only as
good as the IMU attitude: a 0.5 deg error in roll is 0.5 cm at 0.5 m height, but it is a constant, and constants cancel in
the difference of two scans. (4) `scan_pairs` is also called by 7.15 with the old converter; 7.15 uses only its information per point,
which I did not re-measure with stamped clouds. (5) A healthy plot of the per-pair error is a noise band around 0.7 cm with
the first second (robot accelerating, constant-velocity guess wrong) the highest; a plot with a 0.6 s ripple points at tilt
again.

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
an update with $\epsilon$ above a gate is skipped (9, 3σ, in the first two versions; 25, 5σ, in the final one, see "What changed and why").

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
$\sqrt{q\,\Delta t}$ = 1 cm/s per step, which it does not (the gait swings it by 9 cm/s). The measured effect of $q$, and what replaced the
constant-velocity model, is under "What changed and why".

**Implementation.** `est_7_10.py` (`wall_distance`, `forward_accel`, `INSKF`, `run_ins_kf`) and `t710` in `run.py`;
`fix_7_10.py` records and replays walks offline. Measurement: distance walked since the start, as the start distance to the east wall
minus the current one, where the wall distance is a line fit to the levelled lidar points (see below). Filter: state
(position, speed, accelerometer bias) driven by the levelled forward accelerometer, with a 5-sigma innovation gate (`est_7_10.GATE` = 25); $v_0$ = the commanded 0.25 m/s, $r$ and the
start distance from the standing scans, $q_a$ from the standing accelerometer variance. The constant-velocity `estimation.KF1D` of
the first version is kept (the Theory above is its model).

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.10` (3 runs, each on a fresh simulator).

**Demonstration.** ![Position error of the measurement, the commanded speed and the Kalman filter, and the filter's velocity with its 2-sigma band](figures/7.10_kalman.png)

Run 6 below.

**Measurement.** Two batches of 3 runs after the final change, 100 distance measurements in 10 s each (`results/7.10_fix2_batch1.json`, `results/7.10_fix2_batch2.json`), plus 8 recorded walks replayed offline with the same code. Measurement: the perpendicular distance to the east wall from a line fit to the lidar points; filter: position, speed and accelerometer bias driven by the IMU, with a 5-sigma innovation gate.

| Run | Start distance | Gated | Measurement sd (standing) | Measurement RMS | KF RMS | KF / measurement | NIS mean | Speed error |
|---|---|---|---|---|---|---|---|---|
| 1 | 10.35 m | 0 | 2.5 mm | 1.5 mm | 1.2 mm | 0.803 | 0.32 | 0.93 % |
| 2 | 10.35 m | 0 | 1.6 mm | 1.4 mm | 1.2 mm | 0.877 | 0.55 | 0.41 % |
| 3 | 10.36 m | 0 | 1.0 mm | 1.4 mm | 1.2 mm | 0.864 | 1.29 | 0.59 % |
| 4 | 10.32 m | 0 | 1.3 mm | 1.7 mm | 1.3 mm | 0.764 | 1.55 | 0.74 % |
| 5 | 10.33 m | 0 | 1.3 mm | 1.5 mm | 1.3 mm | 0.868 | 0.88 | 0.10 % |
| 6 | 10.35 m | 0 | 1.2 mm | 1.5 mm | 1.3 mm | 0.842 | 1.07 | 1.09 % |

Commanded speed alone drifts 7 to 9 cm RMS over the walk.

**Acceptance.** `kf_rmse_over_meas_rmse <= 1.0`, `speed_error_pct_abs <= 5` and `kf_rmse_over_accepted_meas_rmse <= 1.0` in each of 3 runs: verified. 6 of 6 fresh runs in two batches passed with the 5-sigma gate (KF/measurement 0.764 to 0.877); with the 3-sigma gate, 6 of 6 passed in one series and 2 of 3 in another (one run at 1.013). Eight recorded walks replayed with the 5-sigma gate give 0.69 to 0.91.

**Failure analysis (of the first version, kept as the reason for the change).** Constant-velocity filter on the median of the forward band, five batches, 3 of 15 runs passed the third check. The rejected fraction decided it (0 to 66 %); the rejected readings were box2 hits 3.9 to 4.0 m short, other objects entering the band, and in run 5 a standing reference on the wrong surface (6.66 m instead of 10.3 m, speed 41 % off). The filter's own posterior was only 5 % better than a scan at $q = 0.1$ and the gait ripple (about 3 cm/s sd at 4 Hz) moves the body 3 mm per scan, twice the measurement noise, so the best a constant-velocity model could give was a few percent. Second version (accelerometer-driven filter, 3-sigma gate), 6 of 6 and then 2 of 3 runs: Accelerometer-driven filter with a 3-sigma gate, 6 of 6 and then 2 of 3 runs: the failing run gated 2 readings and scored 1.013. The reference noise $r$ is the variance of 20 standing scans (1.0 mm sd in that run) while the walking error was 1.7 mm, so ordinary readings crossed $\epsilon > 9$.

**What changed and why.**

*1. A measurement of the wall, not of the beam straight ahead.* The wall is a plane. In the levelled base frame its points satisfy $x = a + b\,y$, with $b = -\tan\psi$ when the trunk is yawed by $\psi$ against the wall normal. The distance along the wall normal is
$$D = \frac{a}{\sqrt{1 + b^2}} = a\cos\psi ,$$
which does not depend on $\psi$, whereas the median of $x$ near $y = 0$ is $a \approx D/\cos\psi$; for $\psi = 2^\circ$ at $D = 10$ m that is $6$ mm, bigger than the signal. Fit $a$, $b$ by least squares on the points within 3 cm of the line, starting from the points within 0.3 m of the previous distance (minus the 2.5 cm the robot walks in 0.1 s). Points of the box or the pallet are never in the window, so no outlier gate is needed; with $N$ points of noise $\sigma_p$ the distance has sd about $\sigma_p/\sqrt N$. Worked example: 100 to 1300 points at 6 to 10 m with a few mm to 1 cm of range noise give 1.3 to 1.8 mm standing sd, against 3.1 to 5.1 mm for the median of a narrow band. Reference: both $r_0$ and $x_0$ are means over the same standing scans, so a 1 to 2 mm sway during the stand does not become a bias.

*2. A filter that is told what the body does.* The state is $(p, v, b)$: position and speed along the walk and the accelerometer bias. The levelled forward acceleration $a$ (the first row of the roll-pitch rotation applied to the accelerometer, which removes the part of gravity that leaks into the body $x$ axis when the trunk pitches) is a known input, $u = a - b$:
$$p_{k+1} = p_k + v_k\,\delta + \tfrac12 u\,\delta^2,\quad v_{k+1} = v_k + u\,\delta,\quad b_{k+1} = b_k,\qquad F = \begin{pmatrix}1 & \delta & -\delta^2/2\\ 0 & 1 & -\delta\\ 0&0&1\end{pmatrix},$$
with $\delta = 10$ ms (accelerometer samples; between two scans the filter predicts once per sample, and updates with $H = (1\ 0\ 0)$ at the scan). What is left unknown is the accelerometer's own error, white with spectral density $q_a$: the same $Q$ as in Theory with $q \to q_a$. It is measured, not tuned: standing, the levelled forward accelerometer has sd $\sigma_a = 0.35$ to $0.43$ m/s² (mean within 0.011 m/s² of zero, so the bias starts near zero), and a white sequence sampled every $\delta$ has $q_a = \sigma_a^2\,\delta$:
$$q_a = 0.37^2 \times 0.01 = 1.4\times10^{-3}\ \text{m}^2/\text{s}^3 ,$$
70 times smaller than the $q = 0.1$ of the constant-velocity model, because the gait is now input and not noise. Bias walk $q_b = 10^{-6}$ (sd $\sqrt{q_b T}$ = 3 mm/s² over 10 s; the result does not depend on it between $10^{-6}$ and $10^{-2}$).

*3. A gate sized to how well $r$ is known.* The gate skips an update when the normalised innovation $\epsilon = \nu^2/S$ exceeds a threshold $\gamma$, $\nu = z - H\mathbf s^-$, $S = HP^-H^\top + r$. If $r$ were exact, $\epsilon \sim \chi^2_1$ and $\gamma = 9$ would skip 0.27 % of good readings. But $r$ is a sample variance of $n = 20$ standing scans:
$$\hat r = r\,\frac{\chi^2_{n-1}}{n-1}, \qquad \operatorname{sd}(\hat r)/r = \sqrt{2/(n-1)} = 0.32 .$$
The sd of the standing sd is therefore about 16 %, and the walking noise is not the standing noise (the trunk sways). With $\hat r$ too small by a factor $\rho$, the statistic is inflated by about $1/\rho$, and $\gamma = 9$ is crossed by readings that are $3\sqrt\rho$ true sigma off. A skipped update is not neutral: the filter coasts on an accelerometer with an unmodelled gait error and the position error grows until the next accepted scan. The measurement already rejects wrong surfaces (it fits only points within 3 cm of the line, inside 0.3 m of the previous distance), so the gate has only one job left, catching a jump of centimetres. Taking $\gamma = 25$ (5 sigma) keeps that job and the rate of false skips for $\rho \approx 0.3$ is about that of $\gamma = 9$ for exact $r$.

*Worked example, this robot.* $\Delta t = 0.1$ s, $r = (1.5\text{ mm})^2$, $q_a = 1.4\times10^{-3}$: the Riccati iteration of Theory gives prior sd 2.4 mm, $K = (0.715,\ 4.21\ \text{s}^{-1})$ and $\sqrt{P_{pp}}/\sqrt r = \sqrt{K_p} = 0.846$. The six runs gave a ratio of $0.834$ on average (0.795 to 0.884): the filter does what its covariance says. With $q = 0.1$ and no input the same recursion gave 0.945, and the measured 0.97 to 0.99.

*Worked example, the gate.* Standing scans: $\hat r^{1/2}$ = 1.0 mm; walking measurement error 1.7 mm, so $\rho = (1.0/1.7)^2 = 0.35$. Prior sd of the position at a scan 2.4 mm, so $S^{1/2} = \sqrt{2.4^2 + 1.0^2} = 2.6$ mm. The threshold $\gamma = 9$ skips innovations above $3 \times 2.6 = 7.8$ mm; a reading error of 1.7 mm sd plus a prior error of the same order reaches that in a few percent of scans, and in this run it did twice in 100 (each skip is a 0.1 s coast). With $\gamma = 25$ the skip level is 13 mm; the largest single reading error in the 8 recorded walks was 7.3 mm.

*What I observed.* Scaling $q_a$ by 0.1, 1, 10, 100 changed the KF / measurement ratio to 0.74 to 0.96, 0.80 to 0.88, 0.90 to 0.94 and 0.97 to 0.99 (`qa_x*` keys). The NIS mean at the derived value was 0.54 to 1.15 (consistent, 1 expected). In the six runs the estimated accelerometer bias at the end of the walk was -0.001 to -0.009 m/s². The filter's speed in the last 5 s was within 0.57 % of the true speed in all six runs; dead reckoning on the commanded speed drifted 7.6 to 9.2 cm. Without the accelerometer, a constant-velocity filter on the plane-fit measurement lost the margin (0.97 to 0.99 at $q = 0.1$) and a smaller $q$ made it reject readings and coast (5 to 64 times the measurement error).

*With the 5-sigma gate.* Live: 6 of 6 fresh runs at 0.764 to 0.877 of the measurement RMS, none gated, NIS mean 0.32 to 1.55 (mean about 1), speed error 0.10 to 1.09 %. Offline replay of 8 walks: gate 9 gave 0.69 to 1.26 (one failure at 1.26 with 6 readings skipped), gates 16, 25 and none gave identical 0.69 to 0.91. At fixed gate, scaling $r$ from $\hat r$ to $1.5\hat r$ moved the worst case from 0.909 to 0.900, so the result does not hinge on the value of $r$ once the gate stops firing. Scaling $q_a$ by 0.1 and 10 gave 0.58 to 0.83 and 0.85 to 0.97: the derived value sits between, and the filter does not need tuning to pass.

*Pitfalls.* (1) The accelerometer reads gravity: without levelling, a trunk pitch of 1 deg puts $9.81 \sin 1^\circ = 0.17$ m/s² into $a$, which integrates to $0.17 \times 0.5^2/2 = 2$ cm of position error over a 0.5 s pitch phase, ten times the measurement noise. (2) The filter can beat only the noise it is told about: at $q_a$ 100 times too large it falls back to the scan (0.98). (3) Taking $x_0$ at one instant of the stand instead of the same average as $r_0$ puts about 1 mm of bias into both errors (the mean offset was 1.4 mm in one recorded walk, against a noise of 1.5 mm). (4) With a measurement already at 1.5 mm the 3σ gate is a risk, not a help: one wrongly rejected reading makes the filter coast; the window in the measurement does the rejecting. (5) Keep claims to what was measured: the 4 Hz ripple is the gait of this simulator (CHAMP, `stance_duration` 0.25 s), the filter is tested on a straight walk at 0.25 m/s only. Gate added later: (6) A gate protects only against errors the model does not already exclude: check what the measurement rejects before gating again. (7) A variance estimated from 20 samples is uncertain by 16 % in sd: any test that divides by it needs margin for that, and so does a pass criterion computed from a single run. (8) Judging a filter on three runs hides a 1-in-4 failure: a pass here needs the filter to beat its measurement in every run of at least 5 fresh ones. (9) The ratio to the RMS of all readings (0.9976 in the failing run) can pass when the ratio to the accepted ones fails: the accepted-readings check is the stricter one and is kept.

**Next task.** 7.11 is the same idea in robot_localization, with more states.

### 7.11 Fuse IMU and lidar

**Objective.** Check what the EKF adds to the lidar odometry.

**Prerequisites.** 7.09, 7.10.

**Theory.** `params/7.11_ekf.yaml` fuses the pose of `/lidar_odom_se2` ($x$, $y$ and $\psi$, all three from registering each scan on
the local map, `lidar_odom.py` with `fix_yaw:=false`) and the yaw rate of `/imu/data`, and publishes `/odom_711` at 50 Hz with
`publish_tf: false`. The stack's own `src/go2_nav_sim/config/ekf.yaml` (x, y from `/lidar_odom`, whose yaw is the integrated gyro)
is unchanged and still publishes `/odom`.

**Implementation.** `t711` drives the 7.09 lap and records `/odom_711` (the new EKF, started by `fix_7_11.ekf_proc`), `/odom` (the
stack EKF), `/lidar_odom`, `/lidar_odom_se2` and the integrated gyro.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.11` (3 runs, each on a fresh simulator).

**Demonstration.** ![Position and yaw error over one lap for the EKF, the lidar odometry and the scan-yaw variant](figures/7.11_fusion.png)

Run 3 below.

**Measurement.**

| Run | EKF position RMS | scan-yaw odometry (its input) | EKF minus input | EKF yaw RMS | gyro alone | stack EKF `/odom` | Verdict |
|---|---|---|---|---|---|---|---|
| 1 | 1.01 cm | 0.22 cm | 0.79 cm | 0.255 deg | 0.35 deg | 1.67 cm | passed |
| 2 | 1.04 cm | 0.30 cm | 0.75 cm | 0.256 deg | 1.74 deg | 9.05 cm | passed |
| 3 | 0.91 cm | 0.37 cm | 0.54 cm | 0.256 deg | 1.96 deg | 9.66 cm | passed |

`odom_rate_hz` 50.0 in each run. (Before the change, 6 runs: EKF 4.9 to 11.9 cm RMS, yaw 1.4 to 4.5 deg RMS, 1 of 3 and 0 of 3.)

**Acceptance.** `odom_rate_hz >= 45`, `ekf_ate_cm <= 5`, `ekf_minus_lidar_ate_cm <= 1` in each of 3 runs, where the lidar reference is the odometry the EKF
fuses: passed, 3 of 3 (largest values 1.04 cm and 0.79 cm).

**Failure analysis (of the first version).** The version of this task that fused `/lidar_odom` failed in 5 of 6 runs because the yaw of that input is the integrated gyro (0.9 to
2.9 deg RMS drift) and the position error follows it. See "What changed and why".

**What changed and why.** *Picture.* Two clocks disagree and you must pick which one to believe. The gyro is smooth but wanders; the scans are slightly late but
anchored to the walls. A filter that mixes them must also remember that a scan describes the past.

*Derivation.* Planar state $s=(x,y,\psi,\omega)$ with $\dot\psi=\omega$. Prediction over $\Delta t$: $\psi_{k+1}=\psi_k+\omega\Delta t$,
$P_{k+1}=FP_kF^\top+Q$. A pose measurement stamped $t-\tau$ but processed at $t$ measures $z=\psi(t-\tau)+v$, $v\sim\mathcal N(0,R)$. If the filter
applies it to the current state, the innovation and the correction are

$$\nu=z-\hat\psi(t)=\psi(t-\tau)-\hat\psi(t)\approx-\omega\tau,\qquad \hat\psi^+=\hat\psi+K\nu,\quad K=\frac{P}{P+R}.$$

So during a turn at rate $\omega$ the filter is pulled back by $K\omega\tau$ at every update; the error is a bias proportional to the rate and
the delay, zero on straights, which matches "the yaw error jumps within turns". For an illustration only (not a measured latency):
$\omega=0.5$ rad/s and $\tau=0.1$ s give $\omega\tau=0.05$ rad $=2.9$ deg, and with $K$ near 0.5 about 1.4 deg. The correct update uses the state
at the stamp: roll the filter back to $t-\tau$, apply $z$ there, and re-run the prediction and the later gyro measurements up to $t$:

$$\nu=z-\hat\psi(t-\tau)\approx 0 \text{ in a clean turn}.$$

That is what `smooth_lagged_data: true` with `history_length: 2.0` s does in robot_localization. The scan-yaw input matters for the second
reason: the gyro integral has a random-walk bias term $b$, $\psi_{gyro}(t)=\psi(t)+\int b\,dt$, which grows without bound (1.7 to 2.0 deg RMS
in runs 2 and 3), whereas the scan yaw is measured against the world and has no integral. Fusing the scan yaw gives the filter a measurement
that bounds the gyro error; fusing a yaw built from the gyro (the old setup) only adds the same error a second time.

*Worked example (this robot, run 2).* `/lidar_odom` (gyro yaw) was 9.07 cm RMS, its scan-yaw sibling 0.30 cm, the gyro yaw 1.74 deg RMS.
A 1.74 deg heading error at a mean distance of about 1 m from the start puts the position about $1\,\text{m}\times\sin(1.74^\circ)=3.0$ cm off,
and the error grows along the lap, consistent with the 9 cm RMS. The EKF with the scan yaw ended at 1.04 cm.

*What I saw.* I first only swapped the input (run A): the position error fell to 1.21 cm, but the EKF yaw RMS was 1.21 deg against 0.04 deg for
its own input, and the EKF minus input difference was 0.90 cm, a hair under the 1 cm check. Turning on `smooth_lagged_data` brought the
yaw to 0.26 deg and the difference to 0.64 cm in one run, then to 0.54 to 0.79 cm in the batch of 3. I did not try other values of
`history_length` or of the yaw variance.

*Pitfalls.*
- Check the EKF against the input it fuses. Comparing it with a different odometry (here the gyro-yaw one) says nothing about the filter.
- A good position RMS can hide a bad yaw: run A had 1.2 cm position and 1.2 deg yaw. Always plot both.
- `smooth_lagged_data` costs CPU (the filter replays up to `history_length` seconds); 2 s was cheap here (50 Hz, rate stayed 50.0 Hz).
- Two filters publishing `odom -> base_footprint` fight over the TF. The variant sets `publish_tf: false` and a different topic.
- The scan-yaw registration can flip by 180 deg in a fast spin (chapter 9): keep the Mahalanobis gate, and test it with a deliberate
  bad pose before trusting it on a robot.

Limits. The stack's `/odom` (what Nav2 and the follower use) is still the EKF of `ekf.yaml` and scored 1.7, 9.1 and 9.7 cm in the same
3 runs. This task fixes the method in a variant node and does not switch the stack; doing that is a change to `src/`. `odom0_pose_rejection_threshold: 5.0` (Mahalanobis distance in sigma) is the jump check, set in the yaml; no lap triggered or tested it.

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

**Implementation.** `fix_7_14.py` (`t714` in `run.py` calls it): starts `lidar_odom_se2` (stack code, `fix_yaw:=false`, the node 7.11 also uses),
runs the p03 `Follower` on it for two laps of the 1.8 m square ending on its start pose, and scores it, the stack `/odom` and
`/lidar_odom` against `/odom_gt` anchored on the start pose.

**Execution.** `python3 tasks/s07_state-estimation/run.py 7.14` (3 runs, each on a fresh simulator).

**Demonstration.** ![Run 3 from above: two laps of the 1.8 m square steered on the scan-yaw odometry, ending 0.2 cm and 0.07 deg from the start by that odometry](figures/7.14_return.png)

Run 3 below.

**Measurement.** Two laps of the 1.8 m square, steered by the pose of `lidar_odom_se2` (yaw solved from the scans), ending on its start pose. Where it really was, against `/odom_gt` anchored at the start (`per_run` in `results/7.14.json`; the `odom_*` fields are the stack's EKF `/odom` scored on the same laps):

| Run | Path | Position error | of path | Yaw error | max position error | stack `/odom` error | stack `/odom` yaw |
|---|---|---|---|---|---|---|---|
| 1 | 17.17 m | 0.001 m | 0.004 % | 0.02 deg | 0.9 cm | 0.78 % | 1.1 deg |
| 2 | 17.32 m | 0.005 m | 0.029 % | 0.04 deg | 1.2 cm | 2.02 % | 7.3 deg |
| 3 | 17.13 m | 0.002 m | 0.012 % | 0.07 deg | 1.1 cm | 0.84 % | 2.5 deg |

**Acceptance.** `final_error_pct_of_path <= 2` and `final_yaw_error_deg <= 3` in each of 3 runs: 0.004 to 0.029 % and 0.02 to 0.07 deg: verified, 3 of 3; one further single run gave 0.018 % and 0.01 deg.

**Failure analysis (the earlier version).** With the follower on the EKF `/odom` the position drift was within budget in every run but the heading ended 3.7 to 17.5 deg off (once 1.7 deg): the EKF's yaw is the integrated gyro plus a small correction, so it drifts with path length, and over two laps the two halves add or cancel by chance.

**What changed and why.** *Idea.* A compass that is re-read from the walls every 0.1 s cannot drift; a compass that is only integrated can. *Derivation.* Integrating a gyro with rate bias $b$ and white noise gives $\hat\psi(T) - \psi(T) = bT + \int_0^T n\,dt$, so the error grows linearly in the bias term and as $\sqrt{T}$ in the noise term. Scan registration instead minimises, over $(x, y, \psi)$, the robust cost

$$J(\mathbf x) = \sum_i \rho\!\big(\mathbf n_{j(i)}^\top(R(\psi)\,\mathbf p_i + \mathbf t - \mathbf q_{j(i)})\big),$$

where $\mathbf p_i$ are scan points, $\mathbf q_j$, $\mathbf n_j$ map points and normals and $\rho$ the Geman-McClure loss. The residual of a wall changes with $\psi$ at rate $\lVert\mathbf p_i\rVert$ per radian, so a wall 4 m away turns a 0.1 deg ($1.7\times10^{-3}$ rad) heading error into $4\times1.7\times10^{-3}$ = 7 mm of residual, far above the noise of the lidar; the heading is therefore observable from the scene and its error does not grow with time but stays at the registration noise. *Worked example, this robot.* Run 3: the gyro-integrated yaw (`/lidar_odom`) ended 2.6 deg off and the stack's EKF 2.5 deg; the scan-yaw odometry ended 0.07 deg off, with position error at most 1.1 cm in 17.1 m. *What I saw.* In all 4 runs the position of the scan-yaw odometry stayed within 1.2 cm of the truth for the whole two laps, while the stack's EKF reached 2.0 % and 7.3 deg in run 2. *Pitfalls.* (1) The result depends on walls in view: the arena has them; in the corridor of 7.15 the same registration is blind along one axis and no yaw-from-scans helps there. (2) The odometry is registered to a local keyframe map, so its small return error partly measures that the map is re-observed on each lap; it is not an unbiased estimate of free dead-reckoning drift. (3) Fusing the scan yaw through the EKF of 7.11 was worse in 7.11 (final yaw 3.6 deg against 0.14 deg for the scan yaw alone), so here the follower is steered on the scan odometry directly. (4) Score the estimator that steers: scoring a different one than the follower used mixes two things. (5) The return is not at the true start: the follower stops within its tolerance of the estimated start, truth was 9.5 to 13 cm from it.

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
