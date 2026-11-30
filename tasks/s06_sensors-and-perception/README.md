# Stage 6. Sensors and perception

At the end of this stage the Go2 reads its IMU, RGB-D camera and 3D lidar, turns them into numbers it can act on, and acts:
it finds the obstacles around it, stops 0.5 m before a face that was not there when it started walking, stops when its
range sensor goes quiet, and measures the height and edges of a raised platform from one depth image. Each task has an
acceptance test that runs against the simulator and scores the result on Gazebo's ground truth (`/odom_gt`), which no
algorithm here reads.

Run everything from the repository root:

```bash
cd go2-nav-sim
source env.sh
python3 -m pytest -q tasks/s06_sensors-and-perception/tests          # 11 tests, no simulator
python3 tasks/s06_sensors-and-perception/run.py all                  # every task; or one id, e.g. run.py 6.03
```

`run.py` starts the simulator and the estimation launch (for `/scan`) when they are not running, with logs in `logs/`, and
restarts them when a task needs the robot fresh on marker A or the platform world. Nav2 is not needed. Each task writes
`results/<id>.json` with its metrics, the thresholds from `acceptance.json` (written before the first run, never loosened)
and the verdict. Five tasks whose verdict changed between runs of the same code, or whose numbers vary (6.01, 6.02, 6.03, 6.06, 6.17), run 5 times, each on
a fresh simulator, and count as verified only when all 5 pass. Their results list every run under `per_run`. Stop the stack
with `bash scripts/stop.sh`. The video for 6.14 is recorded only with
`flock /tmp/go2_render.lock python3 tasks/s06_sensors-and-perception/run.py 6.14 --video`.

| Id | Capability | Status | Key number | Where it lives |
|---|---|---|---|---|
| 6.01 | stationary IMU | verified | 5 of 5 runs passed: gyro mean 0.00008 to 0.00031 rad/s (limit 0.005), tilt within 0.007 deg of truth; the course robot's gyro offset (0.0009 to 0.0103 rad/s) came from the calf boxes carrying the trunk, gone with `maxVel` 100 on the feet | `run.py`, `fix_6_01.py`, `launch/fix_6_01.*`, [chapter 8, 2.5](../../docs/08-robot-and-sensors.md#25-imu-gravity-points-up) |
| 6.02 | angular rate while turning | verified | 10 of 10 runs passed: mean rate within 0.64 %, RMS of 1 s block rates 0.0016 to 0.0038 rad/s against 0.02 (the earlier sample-by-sample comparison passed 12 of 20) | `run.py`, `perception.block_rate_error` |
| 6.03 | IMU noise and bias | verified | bench IMU, 5 of 5 runs passed: gyro white noise at the configured value (ratio ~1.0), bias below 1e-5 rad/s; the robot's own IMU in the same windows reads about 100 to 500 times the noise (stance vibration) | `run.py`, `fix_6_03.py`, `perception.allan_deviation` |
| 6.04 | heading from the gyro | verified | 5 of 5 runs passed with the foot contact cap raised: turn error at most 0.317 deg, standing drift 0.0034 to 0.0192 deg in 30 s (limit 0.1; stock stance 0.94 to 6.53 deg in 10 of 10 runs, from the calf box touching the floor) | `run.py`, `launch/contact_6_04.xacro`, `fix_6_04.py` |
| 6.05 | RGB camera | verified | fx = 467.74 px, as 320 / tan(0.6) | `run.py`, [chapter 8, 2.4](../../docs/08-robot-and-sensors.md#24-camera-and-depth-grid-and-distance) |
| 6.06 | depth camera | verified | 5 of 5 runs passed: floor depth 1.16 to 1.44 % off the model (worst of 5 frames per run) | `run.py`, `perception.floor_depth` |
| 6.07 | distance to a wall, depth and scan | verified | depth 0.002 m, scan 0.025 m from the true 2.088 m | [p05 step 4](../../projects/p05_sense-and-stop/README.md#4-walk-to-the-start-of-the-test-lane-and-take-a-snapshot) |
| 6.08 | lidar point cloud | verified | floor ring 1.171 m against 1.179 m predicted | `run.py`, [chapter 8, 2.2](../../docs/08-robot-and-sensors.md#22-lidar-rings-on-the-floor-columns-on-obstacles) |
| 6.09 | cloud into `base_link` with tf2 | verified | floor at z = -0.213 m, true -0.216 m | `run.py`, [chapter 5](../../docs/05-frames-and-tf2.md) |
| 6.10 | floor and body removal | verified | 100 % of floor removed, 98.2 % of obstacle points kept | `perception.remove_floor_and_body` |
| 6.11 | detect one obstacle | verified | pallet face 2 mm, width 10 mm from truth | `perception.cluster` |
| 6.12 | detect several | verified | 6 of 6 visible obstacles, 0 false clusters | `perception.cluster`, `perception.visible` |
| 6.13 | stop before a wall | verified | 0.476 to 0.499 m for a 0.5 m target, 3 runs | [p05 steps 5-6](../../projects/p05_sense-and-stop/README.md#6-measure-the-stop-over-several-runs) |
| 6.14 | stop before a new obstacle | verified | 0.500 m after the box appeared 1.0 m ahead | `run.py`, `worlds/new_box.sdf`, p05 nodes |
| 6.15 | missing measurements | verified | zero sent 0.56 s after the node received the last scan; 0 m walked without readings | p05 `stop_at_obstacle.py` |
| 6.16 | detect a raised platform from depth | verified | top plane found, 7389 pixels, 0.48 deg from the floor | `perception.platform_from_points`, `worlds/platform.world` |
| 6.17 | platform height and edges | verified | 5 of 5 runs passed: height 0.118 m (true 0.12), largest edge error 0.016 m; the far edge was 0.017 to 0.069 m short with one view | `run.py`, `fix_6_17.py` |

Files: `perception.py` (the logic, no ROS), `tests/test_perception.py`, `run.py` (ROS side and the acceptance tests),
`fix_6_03.py` and `fix_6_17.py` (called by `t603` and `t617`), `fix_6_02.py`, `run_6_02.py`, `fix_6_01.py` (called by `t601`), `diag_6_01.py` and `fix_6_04.py` (explorations and
the 6.01 and 6.04 tests, with `launch/`), `launch/contact_6_04.launch.py` and `.xacro` (the simulator `t604` runs on),
`acceptance.json`, `worlds/make_worlds.py` (writes `platform.world` and `new_box.sdf` from one set of dimensions),
`results/`, `figures/`, `media/`.

The robot creeps while it stands: in one session it moved 0.31 m from A in about three minutes with zero commanded. Tasks
that need the robot on A restart the simulator when it is more than 0.3 m or 3 deg away.

### 6.01 Stationary IMU

**Objective.** Read `/imu/data` while the robot stands and check that it measures gravity and no rotation.

**Prerequisites.** Stage 1 (the robot spawns and stands); [chapter 8, 2.5](../../docs/08-robot-and-sensors.md#25-imu-gravity-points-up) reads the same topic by hand.

**Theory.** At rest an accelerometer measures the reaction to gravity in its own frame, $a = R^\top (0, 0, g)^\top$. Roll and
pitch follow without knowing yaw: $\phi = \operatorname{atan2}(a_y, a_z)$, $\theta = \operatorname{atan2}(-a_x, \sqrt{a_y^2 + a_z^2})$.
A gyro at rest should average to zero: the mean rate is the net rotation divided by the time, and a robot that did not turn has none.

**Implementation.** `t601` in `run.py` starts a fresh simulator through `fix_6_01.start` (`launch/fix_6_01.launch.py`: the course's
`sim.launch.py` with the robot from `launch/fix_6_01.xacro`, which sets ODE's `maxVel` to 100 m/s on the four foot links), lets the
robot settle 8 s, then records 20 s of IMU and ground truth and averages; `perception.tilt_from_accel`. The IMU, its noise, its link
and the 1 ms physics step are the course's. `fix_6_01.py` run as a script sweeps `maxVel` (3 fresh simulators per value) and counts
the contacts of the calf boxes with `gz topic -e /gazebo/arena/physics/contacts`; `diag_6_01.py` (with `launch/diag_6_01.launch.py`,
a second IMU at 1 kHz on the same link) holds the earlier gyro-offset tests.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.01` (5 runs, each on a fresh simulator). The next task started
by `run.py` restarts the course simulator, because 6.01 leaves its own running.

**Demonstration.** `results/6.01.json`, last run: mean acceleration (0.152, 0.044, 9.799) m/s², mean gyro
(-0.00013, 0.00022, 0.00003) rad/s, 2000 samples at 99.2 Hz of simulated time; `per_run` holds the checked numbers of all 5 runs.
`figures/6.01_gyro_vs_contact.png`: the gyro mean per run against the contact setting.

![largest gyro mean per run for the course robot, three values of maxVel and the final 5 runs](figures/6.01_gyro_vs_contact.png)

**Measurement.** Before the change (`results/6.01_before.json`, 5 runs on the course robot) the largest gyro mean per run was
0.0044, 0.0085, 0.0037, 0.0009 and 0.0103 rad/s (limit 0.005): 3 of 5 passed. Accelerometer norm and tilt passed in every run. An
earlier batch of 5 (`results/6.01_batch1.json`) had passed all 5 with 0.0005 to 0.0044 rad/s, so the same code flipped between
batches. Three tests that did not remove the offset (`diag_6_01.py`):

| Method | Runs | Largest gyro mean per run [rad/s] (limit 0.005) | Passed |
|---|---|---|---|
| Course method, `/imu/data` 100 Hz, 20 s (`results/6.01_before.json`) | 5 | 0.0044, 0.0085, 0.0037, 0.0009, 0.0103 | 3 of 5 |
| The same stream next to a 1 kHz IMU on the same link (`results/6.01_fast_imu.json`) | 5 | 100 Hz: 0.0015, 0.0038, 0.0091, 0.0007, 0.0031; 1 kHz: 0.0018, 0.0037, 0.0090, 0.0010, 0.0026 | gyro 4 of 5 |
| Bias from the first 10 s, residual on the next 20 s (`results/6.01_calibration.json`) | 5 | bias 0.0041, 0.0096, 0.0028, 0.0011, 0.0036; residual 0.0049, 0.0094, 0.0045, 0.0050, 0.0066 | 3 of 5 |

One run with the engine's own twist (`results/6.01_engine_velocity.json`, `figures/6.01_engine_velocity_vs_pose.png`) gave gyro
mean y 0.0080 rad/s, engine twist mean y 0.0083 rad/s and pose rotation $2\times10^{-5}$ rad/s: the offset is in the engine's
velocity, not in the sensor model. Then the contact. With `fix_6_01.py` (3 fresh simulators per value, 20 s standing at A,
`results/6.01_maxvel_*.json`):

| `maxVel` on the feet [m/s] | Largest gyro mean per run [rad/s] | Gyro std y [rad/s] | Calf box in contact (share of contact messages) | Trunk height [m] |
|---|---|---|---|---|
| 0.01 (SDF default, the course) | 0.00647, 0.00153, 0.00138 | 0.054 to 0.061 | 0.19 | 0.2153 to 0.2161 |
| 1 | 0.00212, 0.00552, 0.00165 | 0.070 to 0.072 | 0.17 | 0.2172 to 0.2174 |
| 100 | 0.00022, 0.00025, 0.00034 | 0.014 to 0.016 | 0.00 | 0.2309 to 0.2312 |

Final acceptance run, `run.py 6.01` with `maxVel` 100 (`results/6.01.json`), 5 fresh simulators: gyro mean 0.00020, 0.00008,
0.00031, 0.00015 and 0.00022 rad/s; $\big||\bar a|-9.8\big|$ 0.0001 to 0.0016 m/s²; tilt within 0.0025 to 0.0068 deg of
`/odom_gt`; rate 98.7 to 99.2 Hz; calf-box share 0 in all; trunk height 0.2310 to 0.2312 m. A 4-run probe of the same launch
before the script existed read 0.00018 to 0.00035 rad/s, so 12 fresh simulators with `maxVel` 100 gave a largest gyro mean
of 0.00035 rad/s, 14 times below the limit.

**Acceptance.** $\big||\bar a| - 9.8\big| \le 0.1$ m/s², tilt within 0.5 deg, every gyro mean $\le 0.005$ rad/s, rate
$\ge 95$ Hz, in each of 5 runs. Verified: 5 of 5 runs passed. The thresholds in `acceptance.json` are unchanged (the gyro limit
0.005 rad/s is 5.7 deg of heading in 20 s). The robot stands at A for 20 s as the basis says, on a robot whose feet carry it as
designed; its trunk stands 1.6 cm higher than on the course robot (0.231 m against 0.2155 m), so the number belongs to this
contact setting.

**Failure analysis.** The first failure was the gyro mean, not body rotation: over 20 s the gyro integrated to 9.5 deg while the
pose pitched 0.02 deg and the accelerometer tilt stayed within 0.01 deg of the pose. It was not aliasing (a 1 kHz IMU shows the
same mean), not a bias that a 10 s calibration removes (2 of 5 residuals failed), and the engine's twist showed it too, so the
IMU model was not the place to look. The place to look was what the robot stands on. `research/stack-improvements.md` ("The
standing gyro offset has the same cause") found that the foot spheres sink 12 mm until the calf link's own collision box carries
the trunk. The box touched the floor in 19 % of contact messages on the course robot and the gyro mean sat between 0.0014 and
0.0065 rad/s in the three control runs here, then 0.0009 to 0.0103 in the five before. Raising `maxVel` to 1 m/s left the box in
contact (17 %) and the offset (0.0017 to 0.0055); 100 m/s took the box off the floor (0 %) and the offset fell to 0.0002 to
0.0003. Gyro standard deviation (the stance chatter) fell by 4 to 5 times with it. Not explained: the trunk rises 15.6 mm
(0.2155 to 0.2311 m) while the foot centres rise 8.5 mm in the contact measurement of the research note, and I did not trace the
other 7 mm. I also did not find the line in ODE that turns the chatter into a velocity offset; the dose-response above is the
evidence for the cause (my inference for the mechanism: a rigid box landing repeatedly adds a velocity at each impact that the
pose update does not keep). A `src/` default change is not proposed as better for every stage: the trunk height moves 1.6 cm and
every other stage's numbers were recorded at the old height. Setting `maxVel` in `go2_nav.xacro` is for the owner to decide.

**What changed and why.** `t601` now runs on a simulator whose foot contact is set by `launch/fix_6_01.xacro` (foot `maxVel`
0.01 to 100 m/s). Everything else (IMU, noise, update rate, physics step, world, thresholds) is the course's.

**Intuition.** A foot is a spring that pushes the body up. If the engine is told it may only fix a penetration slowly, the spring
cannot do its job and a stiff part of the leg (the calf box) catches the body instead, again and again. The body is then standing
on a rattle, and the rattle is in the gyro.

**Derivation.** Gazebo-classic's ODE turns a soft contact with stiffness $k_p$ and damping $k_d$ at step $h$ into a constraint
with error reduction and constraint force mixing
$$\mathrm{ERP}=\frac{h\,k_p}{h\,k_p+k_d},\qquad \mathrm{CFM}=\frac{1}{h\,k_p+k_d},$$
and asks the solver to remove a penetration $\delta$ at the velocity $v_\mathrm{out}=\mathrm{ERP}\,\delta/h$, capped at `maxVel`:
$$v_\mathrm{out}=\min\!\Big(\frac{\mathrm{ERP}\,\delta}{h},\;v_\mathrm{max}\Big).$$
In static equilibrium the spring carries the load $F$ at $\delta=F/k_p$. A load that arrives as an impact has to be stopped
within the cap: the correction in one step is at most $v_\mathrm{max}h$, so a penetration $\delta$ takes at least
$\delta/(v_\mathrm{max}h)$ steps to be removed. The IMU mean is the time mean of the rate, $\bar\omega=\Delta\theta/T$; a rate
that is not the derivative of the pose (here the contact solve's velocity) violates that, so an offset in $\bar\omega$ with no
$\Delta\theta$ is a velocity read-out problem, not a rotation.

**Worked example (this robot).** Foot link $k_p=10^4$ N/m, $k_d=1$ N s/m (`gazebo.xacro`), $h=1$ ms: $\mathrm{ERP}=10/(10+1)=0.91$,
$\mathrm{CFM}=1/11=0.09$. A foot load of about 37 N (the 3.7 mm the spring predicts in the research note, times $k_p$) gives
$\delta=37/10^4=3.7$ mm. The measured sphere depth on the course robot was 12.2 mm, which asks for $0.91\times0.0122/0.001=11$
m/s of push-out; the cap was 0.01 m/s, so the sphere never got there, and the cap allows 0.01 mm of correction per step: 1.2 s to
recover 12 mm. With the cap at 100 m/s the sphere sank 3.7 mm in the research note, and here the calf box left the floor
(share 0.19 to 0.00).

**What I saw.** (1) The control (`maxVel` 0.01) reproduced the course behaviour: 0.0065, 0.0015 and 0.0014 rad/s, and the calf
box in 19 % of contacts. (2) `maxVel` 1 left the box in contact and the offset at 0.0017 to 0.0055: I expected it to help and it
mostly did not, because the box still touches. (3) `maxVel` 100: no box contact, gyro mean 0.0002 to 0.0003, gyro standard
deviation y 0.014 against 0.054 to 0.072. (4) The trunk stood 1.6 cm higher; I had expected 0.9 cm from the contact note. (5) The
first launch failed with a YAML error because I had put an XML comment containing colons in the xacro: ROS reads the
`robot_description` string as YAML first. Comments go in the launch file.

**Pitfalls.** Do not test a gyro mean after a high-pass or a bias tracker; its output has zero mean by construction. Do not
compare the gyro with the p3d twist: both read the same engine variable. Compare with the pose increments. Count the contact
that carries the body before you tune the sensor: `gz topic -e /gazebo/<world>/physics/contacts -d 2` names every contact
(`..._foot_link_collision_1` is the sphere, `..._lower_leg_link_collision` the box). A number from a robot with a different
contact setting (here 1.6 cm of trunk height) is another plant; record the setting with the result.

**Expert notes.** A velocity offset that survives every sensor test and vanishes when one contact is removed is a model artefact,
and a filter that learns it as a bias learns a bias that changes from start to start (-0.0103 to +0.0108 rad/s across the
course runs). Real hardware has a turn-on bias stable for minutes and a stance vibration without a one-sided offset; the
check that separates them is a gyro integral against an independent rotation measurement. Estimators of stage 7 that use the
course robot's IMU standing still should carry the bias as a state with a random walk.

**Next task.** 6.03 measures the sensor's noise on a bench IMU; 6.04 shows what the offset does to heading.

### 6.02 Rotate and measure angular rate

**Objective.** Turn in place and compare the gyro's yaw rate with the true one.

**Prerequisites.** 6.01; stage 4 turning.

**Theory.** For a level body the gyro z axis measures $\dot\psi$. The commanded rate is not what CHAMP delivers, so the
reference is `/odom_gt`: its unwrapped yaw $\psi$ (world frame, 50 Hz). The trunk is
not quite level while it turns: roll or pitch reached 3.0 to 3.5 deg, and the exact Euler-rate yaw of
[7.01](../s07_state-estimation/README.md#701-rotation-from-the-gyro) differed from gyro z by at most 0.0005 rad/s on average over
a turn (`tilt_term_abs_max_rads`), 0.1 % of the rate, so gyro z is the right signal to compare here. The rate is compared
as an angle gained per block of time, not as single samples (see What changed and why).

**Implementation.** `t602`: stand 2 s, $\omega_z = +0.5$ rad/s for 8 s, stand 2 s, $-0.5$ rad/s for 8 s. Mean rate over the
last 5 s of each turn; for the RMS, the last 5 s are cut into five non-overlapping 1 s blocks, and per block the gyro's
trapezoid integral divided by 1 s is compared with the unwrapped `/odom_gt` yaw increment divided by 1 s (`perception.block_rate_error`). The earlier single-sample number is still recorded as `rms_rate_diff_50hz_samples_rads`. `run_6_02.py` runs the task
with its own simulator logs directory, `fix_6_02.py` is the block-length exploration.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.02` (5 runs, each on a fresh simulator).

**Demonstration.**

![Gyro z and true yaw rate during two turns in place, run 5: around the commanded +0.5 rad/s both swing between about -0.3 and 1.5 rad/s, around -0.5 between about -1.3 and 0.3, and the two lines lie on top of each other](figures/6.02_turn_rate.png)

**Measurement.** Ten runs on fresh simulators with the block method (`per_run` in `results/6.02.json` and
`results/6.02_fix_batch1.json`). Each check takes the worse of the two turns.

| Run (`results/6.02.json`) | Mean rate error | RMS of 1 s block rates |
|---|---|---|
| 1 | 0.27 % | 0.00200 rad/s |
| 2 | 0.59 % | 0.00380 rad/s |
| 3 | 0.28 % | 0.00219 rad/s |
| 4 | 0.33 % | 0.00220 rad/s |
| 5 | 0.38 % | 0.00157 rad/s |

Run 5 (the figure): mean rate true 0.4860 and gyro 0.4841 rad/s for +0.5 commanded; CHAMP delivered 97.2 % and 96.1 % of the
command in the two turns. The first batch of 5 (`results/6.02_fix_batch1.json`): RMS 0.00205 to 0.00255 rad/s, mean error
0.14 to 0.64 %. The same turn windows scored with the earlier 50 Hz-sample RMS gave 0.0174 to 0.0199 rad/s in the
`results/6.02.json` runs and 0.0151 to 0.0202 rad/s in the first batch, and the robot standing still gave 0.013 to 0.023
rad/s on that scale against 0.0008 to 0.0028 rad/s with 1 s blocks.

**Acceptance.** Mean relative error $\le 1$ % and RMS of the 1 s block rate differences $\le 0.02$ rad/s, in each of 5 runs.
Verified: 10 of 10 runs passed (two batches of 5), worst RMS 0.0038 rad/s, 5.3 times below the limit. The thresholds are the
ones set before the first run. The earlier method, with the same thresholds, passed 12 of 20 runs (batches of 5 passed 2, 2,
4 and 4): `results/6.02_before_5run.json`, `6.02_rerun.json`, `6.02_batch3.json`, `6.02_before_batch4.json`; RMS 0.0166 to
0.0215 rad/s against 0.02. Only the `basis` text in `acceptance.json` changed (see `changes`).

**Failure analysis (of the earlier method).** It compared single samples at the 50 Hz `/odom_gt` stamps, with the 100 Hz
gyro interpolated linearly to them. With the robot standing still the same comparison already gave 0.013 to 0.023 rad/s
(`rms_standing_rads`; in batch 3, 61 to 96 % of the turning RMS), because the trunk's yaw rate carries a gait-frequency ripple
that the gyro and the 50 Hz reference sample at different instants (6.01 showed the 100 Hz stream is also not a faithful
sample of the 1 kHz physics). 60 to 95 % of the 0.02 limit was ripple that cancels in no estimate, so a run passed or failed on
where the ripple fell. Interpolating the true rate to the gyro stamps instead gave 0.0252 to 0.0261 rad/s
(`rms_rate_diff_imu_stamps_rads`), so the number also depended on the comparison scheme. The mean check was never the problem
(largest error 0.64 %). The measurement compared the wrong quantity; the sensor was right.

**What changed and why.** A turn rate is the angle gained per unit time. Let $\psi(t)$ be the true yaw and $\omega(t)$ the
gyro signal, with $\omega = \dot\psi + v(t) + b + w$: the true rate, a zero-mean ripple $v$ from the gait, bias and white
noise. Over a block $[t_k, t_k + T]$ the gyro's angle gain is $\Theta_k = \int \omega\,dt$, and the true gain is
$\Delta\psi_k = \psi(t_k + T) - \psi(t_k)$, so

$$\hat r_k - r_k = \frac{1}{T}\Big(\int_{t_k}^{t_k+T} \omega\,dt - \Delta\psi_k\Big) = \frac{1}{T}\int_{t_k}^{t_k+T} \big(v + b + w\big)\,dt .$$

For a ripple component $v = a\sin(2\pi f t + \phi)$ the integral over $T$ is at most $a/(\pi f)$, so the block-rate error from
it is at most

$$\frac{a}{\pi f T}\;\;\text{(and zero when } fT \text{ is a whole number)},$$

which falls as $1/T$, while a single sample (what the earlier metric used) keeps the full amplitude $a$. The white noise
($2\times10^{-4}$ rad/s per 100 Hz sample, 6.03) contributes $2\times10^{-4}/\sqrt{100\,T} = 2\times10^{-5}$ rad/s at
$T$ = 1 s, negligible. The reference needs no derivative any more: the unwrapped yaw at the block ends is enough. Choose $T$
long against the gait period yet short against the 5 s steady window (five blocks per turn): 1 s.

Worked example, this robot. Commanded $\omega_z = 0.5$ rad/s, delivered 0.486 rad/s (97.2 %, run 5). One 1 s block turns
0.486 rad = 27.8 deg. The block-rate RMS error 0.0016 to 0.0038 rad/s is 0.09 to 0.22 deg per block, 0.3 to 0.8 % of the
rate. The earlier 0.019 rad/s sample RMS is 1.1 deg/s of ripple that is almost the same standing still.

What I saw: block length matters as the formula says (`results/6.02_explore.json`, `fix_6_02.py`). $T$ = 0.2 s still gave
0.0101 rad/s, 0.5 s gave 0.0032 to 0.0034, 1 s gave 0.0016 to 0.0025, 2 s gave 0.0014 to 0.0023, flattening once the ripple is
averaged out and only the noise floor of the yaw reference remains. The gyro agreed with the reference as before (mean error
at most 0.64 % in 10 runs). Nothing in the sensor, controller, launch files or shared parameters changed.

Pitfalls. (1) Do not low-pass one signal only: filtering the gyro but sampling the reference gives the ripple back as error;
use increments of yaw for both. (2) Blocks must not straddle the start or end of a turn, which is why they sit in the last
5 s. (3) Unwrap the yaw before differencing; across $\pm\pi$ a raw difference is wrong by $2\pi$. (4) A shorter block (0.2 s)
is not stricter, it is blind to the question: it measures the ripple. (5) A mean check cannot replace the RMS: a zero-mean
ripple cancels in the mean but not in the RMS, so both checks stay.

**Next task.** 6.04 integrates the same signal.

### 6.03 IMU noise and bias

**Objective.** Estimate the gyro's white noise and bias from a short stationary record, the way you would on a bench.

**Prerequisites.** 6.01.

**Theory.** The picture: average a gyro that sits still over a window of $\tau$ seconds. White noise shrinks as you average
more samples; a constant bias does not shrink at all, it is just the mean. The Allan deviation $\sigma(\tau)$ is the typical
difference between two neighbouring window averages, plotted against $\tau$. Its slope on a log-log plot tells you what kind
of error dominates at that time scale, and its value at $\tau$ = 1 s is the white-noise density.

Model the samples as $y_i = \omega + b + w_i$, taken every $\Delta t$, with $\omega + b$ constant and $w_i$ independent, zero
mean, variance $\sigma_w^2$. Average $m$ consecutive samples, so $\tau = m\,\Delta t$:

$$\bar y_k = \frac{1}{m}\sum_{i=km}^{km+m-1} y_i, \qquad \operatorname{Var}(\bar y_k) = \frac{1}{m^2}\sum_{i} \operatorname{Var}(w_i) = \frac{m\,\sigma_w^2}{m^2} = \frac{\sigma_w^2}{m}.$$

The Allan variance is half the mean square difference of neighbouring averages. The constant $\omega + b$ cancels in the
difference, and the two averages use different samples, so their variances add:

$$\sigma^2(\tau) = \tfrac12\,E\big[(\bar y_{k+1} - \bar y_k)^2\big] = \tfrac12\left(\frac{\sigma_w^2}{m} + \frac{\sigma_w^2}{m}\right) = \frac{\sigma_w^2}{m} = \frac{\sigma_w^2\,\Delta t}{\tau}.$$

Write $N^2 = \sigma_w^2\,\Delta t$. Then

$$\sigma(\tau) = \frac{N}{\sqrt{\tau}}, \qquad N = \sigma_w\sqrt{\Delta t},$$

a line of slope $-1/2$ on a log-log plot that passes through $N$ at $\tau$ = 1 s. Units: rad/s times $\sqrt{\text{s}}$, written
rad/s/√Hz (the same number in rad/√s is the angle random walk). A constant bias contributes nothing to $\sigma(\tau)$; this test
reads it as the mean.

The code does not form the window averages directly. With $\theta_k = \Delta t \sum_{i<k} y_i$ the integrated rate,
$\theta_{k+m} - \theta_k = \tau\,\bar y$ over that window, so $\theta_{k+2m} - 2\theta_{k+m} + \theta_k = \tau\,(\bar y_\text{second} - \bar y_\text{first})$.
Averaging its square over every start sample $k$ (overlapping windows, $L$ samples in the record) and dividing by $2\tau^2$
gives the same $\sigma^2(\tau)$ with more terms in the mean:

$$\sigma^2(\tau) = \frac{1}{2\tau^2 (L - 2m)} \sum_{k=0}^{L-2m-1} (\theta_{k+2m} - 2\theta_{k+m} + \theta_k)^2 .$$

Worked numbers. The simulated gyro has $\sigma_w = 2 \times 10^{-4}$ rad/s per sample at 100 Hz (`go2_description`
`gazebo.xacro`), so $N = 2 \times 10^{-4} \times \sqrt{0.01} = 2 \times 10^{-5}$ rad/s/√Hz. At $\tau$ = 0.1 s that is
$2 \times 10^{-5} / \sqrt{0.1} = 6.3 \times 10^{-5}$ rad/s, and at the longest $\tau$ tested, 6.7 s, $7.7 \times 10^{-6}$ rad/s.
The code estimates $N$ as $\sigma(0.1\ \text{s}) \times \sqrt{0.1}$, which assumes the $-1/2$ slope holds there.

**Implementation.** `t603` calls `fix_6_03.attach`, which spawns a bench IMU (a static 5 cm box 1 m beside A, carrying the
`<sensor type="imu">` block of `go2_description` `gazebo.xacro`: 100 Hz, gyro 2e-4 rad/s, accelerometer 1.7e-2 m/s², zero-mean
Gaussian, topic `/imu_bench/data`), then records 60 s of it and of the robot's own `/imu/data` and runs
`perception.allan_deviation` on both (tested on synthetic white noise in `tests/`). The checks apply to the bench IMU; the
robot's IMU is reported in `metrics.robot_imu`. The box is deleted after the run.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.03` (5 runs, each on a fresh simulator). `fix_6_03.py [runs]
[out-name]` runs the same measurement on its own.

**Demonstration.**

![Allan deviation of the gyro axes against the configured white-noise line, run 5: left the bench IMU, which follows the line; right the robot's own IMU in the same 60 s, about two decades above it](figures/6.03_allan_bench.png)

**Measurement.** Five runs on fresh simulators (`per_run` in `results/6.03.json`), plus ten from the first version of the
method (`results/6.03_fix.json`, `6.03_fix_b.json`). Each run records 60 s (about 6000 samples at 100 Hz) of two IMUs at once:
the bench IMU and the robot's own, which is on the standing robot. $N$ is the Allan estimate $\sigma(0.1\ \text{s})\sqrt{0.1}$
divided by the configured $2\times10^{-5}$ rad/s/√Hz.

| | Bench IMU | Robot IMU (same windows) |
|---|---|---|
| $N$ / configured, all axes, 15 runs | 0.952 to 1.036 (`6.03.json`: 0.961 to 1.032) | 96 to 477 |
| Gyro bias (largest mean magnitude) | at most 7.4e-6 rad/s (`6.03.json`: 1.9e-6 to 3.3e-6) | 0.0017 to 0.0064 rad/s |
| Allan slope, 0.1 s to 1 s | -0.42 to -0.57 | not white (see 6.01) |
| Accelerometer std | 0.0166 to 0.0174 m/s² (configured 0.017) | 0.33 to 0.88 m/s² in run 5 |

Run 5 (the figure): bench $N$ = 1.95e-5, 2.00e-5, 2.01e-5 rad/s/√Hz for x, y, z (ratios 0.973, 1.002, 1.004); gyro means 7e-7,
-1.9e-6, -1.5e-6 rad/s; per-sample standard deviation 2.01e-4, 2.00e-4, 2.03e-4 rad/s; slopes -0.51, -0.54, -0.48; bench
accelerometer mean z 9.79996 m/s². The robot IMU in the same run: standard deviation 0.095, 0.047, 0.017 rad/s, $N$ 0.0095,
0.0073, 0.0024 rad/s/√Hz (ratios 477, 365, 121), bias 0.0047 rad/s.

**Acceptance.** Bias $\le 0.001$ rad/s and $N$ within a factor of 2 of the configured value (ratio 0.5 to 2.0), on the bench
IMU, in each of 5 runs. Verified: 5 of 5 runs passed, and 10 of 10 in the first version. Thresholds are unchanged; only the
`basis` text in `acceptance.json` changed (see `changes`). With the IMU on the robot, 0 of 11 runs passed ($N$ 88 to 495
times the configured value, bias 0.0016 to 0.0131 rad/s; `results/6.03_single_run.json`, `6.03_rerun.json` and the five runs
that `6.03.json` held before).

**Failure analysis (of the robot-mounted test).** The test put the IMU on the robot. CHAMP holds the robot in stance and the
trunk vibrates: the robot IMU's per-sample standard deviation was 0.071, 0.056, 0.015 rad/s on x, y, z in the first bench run,
against 0.0002 configured. The test measured the stance vibration (6.01), not the sensor. The simulator has no way to hold the
robot still, and the sensor model is correct: the same sensor block on a body that does not move gives the configured noise to
within 5 %.

**What changed and why.** The fix is a corrected setup, not a looser test. A thermometer in a hand that shakes cannot tell you
the thermometer's own noise: to test a sensor you hold it still, or separate it from whatever moves. So the same IMU sits on
something that is still, and the robot's IMU stays in the same window to show the contrast.

**Derivation.** The test is valid only if the record is $c + $ white noise. A disturbance $d(t)$ from the body adds a term whose
variance does not fall as $1/m$. If the trunk vibrates with a standard deviation $\sigma_d$ that is correlated over a time $T_c$,
then for $\tau \lesssim T_c$ the averages of $d$ barely shrink, and $\sigma^2(\tau)$ stays near $\sigma_d^2$, not
$\sigma_w^2\Delta t/\tau$. So the estimate $N = \sigma(0.1\ \text{s})\sqrt{0.1}$ is inflated by at most
$\sigma_d\sqrt{0.1}/(\sigma_w\sqrt{\Delta t}) = 3.16\,\sigma_d/\sigma_w$ (both in rad/s), reached when the disturbance is fully
correlated across 0.1 s. For the robot's x axis in run 5 that bound is $3.16\times0.095/2\times10^{-4}\approx1500$ and the measured
ratio was 477, so the vibration is partly averaged at 0.1 s. A body with $d \equiv 0$ removes the term; the estimator is unchanged.

**Worked example with this robot's numbers.** Configured: $\sigma_w = 2\times10^{-4}$ rad/s, $\Delta t = 0.01$ s, so
$N = 2\times10^{-5}$ rad/s/√Hz and $\sigma(0.1\ \text{s}) = 6.3\times10^{-5}$ rad/s. Bench IMU, run 5: $N$ came out 1.95e-5,
2.00e-5, 2.01e-5, ratios 0.97, 1.00, 1.00. The standard error of a variance from $L \approx 6000$ samples is about
$\sqrt{2/L} = 1.8$ %, so a ratio within a few percent of 1 is what white noise of the configured size gives, and the spread of
0.952 to 1.036 over 15 runs fits. Bias: the mean of 6000 white samples has standard deviation $\sigma_w/\sqrt{L} = 2.6\times10^{-6}$
rad/s, and the measured means (7e-7, -1.9e-6, -1.5e-6) are of that size, about 0.2 % of the 0.001 limit. The robot IMU in the
same run had a gyro-x standard deviation 0.095 rad/s, 475 times $\sigma_w$.

**What I observed.** The first bench run passed straight away and nothing was changed between runs: 15 of 15 passed. The slope
between 0.1 s and 1 s on the bench was -0.42 to -0.57, centred on -0.5, as the derivation says; the robot IMU's curve was about
two decades higher on x and y (the figure, right). The bench accelerometer came out at the configured 0.017 m/s² (std 0.0166 to
0.0174), so the earlier 0.7 to 1.0 m/s² on the robot (chapter 8) was vibration too. I did not test whether the bench IMU still
reads clean when the robot walks past it; the bench is 1 m away and only the robot's own IMU is affected in these runs.

**Pitfalls.** (1) A passing Allan plot only says the record is white noise of that size; read the slope (-0.5) before you read
$N$ off the intercept. (2) A bench IMU confirms the sensor model; it does not say what the robot's IMU delivers. The robot's own
IMU still has the vibration, which 6.04 shows moving the heading by degrees per minute, so any estimator that uses it must model
that noise, not the 2e-4 rad/s value. (3) 60 s limits the longest $\tau$ to about 6.7 s (a ninth of the record); bias instability
and rate random walk need hours, and Gazebo's sensor block here has none of them (zero-mean Gaussian only), so a flat Allan
floor cannot appear in this simulator. (4) Check units: Allan deviation in rad/s, $N$ in rad/s/√Hz, and sample time 0.01 s, not
the 1 kHz physics step.

**Next task.** 6.04 shows that the robot IMU's offset moves heading by degrees per minute.

### 6.04 Integrate the gyro for heading

**Objective.** Turn by a measured angle using only the gyro, then hold still and watch the integrated heading drift.

**Prerequisites.** 6.02, 6.03.

**Theory.** $\psi(t) = \int_0^t \omega_z \, dt$ (trapezoids, `perception.integrate`). A constant bias $b$ adds $b\,t$; white
noise adds a random walk with standard deviation $N \sqrt{t}$.

**Implementation.** `t604`: start the course simulator with the four foot contact velocity caps raised (`launch/contact_6_04.launch.py`,
`launch/contact_6_04.xacro`; see "What changed and why"), turn at +0.5 rad/s until the integrated gyro reads 90 deg, stand 3 s,
turn back until it reads 0, stand 3 s, then stand 30 s; the stock stack is restarted afterwards for the next task. `fix_6_04.py`
is the diagnostic: fresh simulators with a 1 kHz copy of the IMU and the engine's own pose and twist on `base_link`
(`launch/fix_6_04.launch.py`); with `FOOT_MAXVEL=100` in the environment it adds the same foot cap.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.04` (5 runs, each on a fresh simulator, about 12 min).

**Demonstration.**

![Top: integrated gyro and true yaw through a 90 degree turn and back, on top of each other. Bottom: their difference, within 0.22 degree during the turns and flat at -0.09 degree through the 30 s of standing](figures/6.04_heading.png)

**Measurement.** `results/6.04.json` (`run.py`, 5 runs, each on a fresh simulator, foot caps raised). The gyro is the stock 100 Hz
`/imu/data`; the reference is the yaw of `/odom_gt`. Heading error at the end of the two turns, worst of the two, and
heading drift over the 30 s stand, in degrees:

| Run | Turn error | Standing drift |
|---|---|---|
| 1 | 0.262 | 0.0192 |
| 2 | 0.250 | 0.0069 |
| 3 | 0.258 | 0.0102 |
| 4 | 0.317 | 0.0051 |
| 5 | 0.091 | 0.0034 |

On the stock simulator (same protocol, `results/6.04_fix.json`): turn
error 0.23 to 0.75 deg, standing drift 0.94, 1.10, 1.53, 4.71 and 4.81 deg with the 100 Hz stream (1.12 to 4.89 deg with a 1 kHz
copy), and 1.45, 2.57, 3.00, 4.05 and 6.53 deg in five earlier single runs: 0 of 10 under 0.1. The mean gyro z while standing was
-0.00059 to -0.00286 rad/s there (the simulator's own twist z integrated to -0.96 to -4.82 deg while its pose turned 0.17 deg at
most), and it is 3.7e-6 and 5.0e-5 rad/s in the two capped diagnostic runs (`results/6.04_cap_probe.json`, 1 kHz stream), where the
twist z integrates to 0.09 and 0.02 deg against pose changes of 0.10 and 0.05 deg. Contacts, 6 s of `gz topic -e
/gazebo/arena/physics/contacts` with the robot standing: stock 23 224 contact points, 4 477 of them on a calf box (19 %), foot
sphere depth 12.15 mm; capped 17 590 points, 0 on a calf box, foot sphere depth 3.66 mm (spring prediction 3.7 mm).

**Acceptance.** Turn error $\le 1$ deg: passed in 5 of 5 (largest 0.317 deg). Standing drift $\le 0.1$ deg in 30 s: passed in 5
of 5 (largest 0.0192 deg, 5 times under the limit). Thresholds unchanged; `acceptance.json` gains `"runs": 5` and a `changes`
entry that keeps the old basis and the old result.

**Failure analysis.** On the stock simulator the task failed in all 10 runs on record, 0.94 to 6.53 deg against 0.1. The
configured white noise alone would drift $2 \times 10^{-5} \sqrt{30} \approx 0.006$ deg, so the sensor model was not the cause. It
was not aliasing: a 1 kHz copy drifted as much as the 100 Hz stream, and its mean was the same with and without its dropped
samples (-0.00195 against -0.00194 rad/s over the gap-free intervals only). It was not Euler-yaw coupling: the Euler-rate formula
with the true roll and pitch gave -3.31 deg against -3.31 deg for plain z on one run's record. A zero-velocity update from the
first 15 s of the stand left 0.022 to 0.316 deg, 2 of 5 under the limit, and a bias learned over 10 to 60 s left a median
residual of 0.10 to 0.13 deg on a 300 s record: the offset changed by a factor of 25 between runs (-0.0001 to -0.0029 rad/s) and
by 1.1e-4 rad/s from block to block inside one run, so no calibration could reach 0.1 deg. What the simulator's own bookkeeping said
was decisive: the angular velocity it reports (the number the gyro reads) integrated to degrees while its pose did not. That
pointed at the body's contact, not the sensor. The simulator's stance contact had one more collision than the foot: the calf's
own box touched the floor in 19 % of contact points, and with the foot cap raised (below) the offset and the mismatch both
vanished.

**What changed and why.** One thing, stage-local: the foot contact velocity cap `max_vel`, from SDF's default 0.01 m/s to 100 m/s on
`lf_foot_link`, `rf_foot_link`, `lh_foot_link`, `rh_foot_link` (`launch/contact_6_04.xacro`, which includes the course
`go2_nav.xacro` unchanged and adds four `<gazebo reference=...>` blocks; `launch/contact_6_04.launch.py` reads the course
`sim.launch.py` and swaps only the robot description path). `src/` is untouched. `t604` starts that simulator for its own run
and restarts the stock stack when done. No threshold changed.

**Intuition.** A gyro measures how fast the body turns; adding up those rates should give how far it turned. If the body
stands still, the sum of the rates must be zero, because a body that has not moved cannot have turned. On the stock simulator
the sum was not zero. Either the sensor was wrong or the simulated body's "rate" was not the rate of change of its angle. Neither
was a sensor fault: the body's rate disagreed with its own pose, and that disagreement went away when the body stood on its feet
instead of on its feet plus a calf corner.

**Derivation.** Let $\omega(t)$ be the true body rate about z and $\psi(t)$ the yaw, so $\psi(t) = \psi(0) + \int_0^t
\omega\,dt'$. A sensor with bias $b$ and white noise $w$ reports $y = \omega + b + w$ and the integrated heading is

$$\hat\psi(t) - \psi(t) = b\,t + \int_0^t w\,dt', \qquad \operatorname{Var}\!\Big(\int_0^t w\,dt'\Big) = N^2 t,$$

with $N = \sigma_w\sqrt{\Delta t}$ in rad/s/√Hz. For the configured $\sigma_w = 2\times10^{-4}$ rad/s at 100 Hz,
$N = 2\times10^{-5}$ and over $t = 30$ s the noise term is $2\times10^{-5}\sqrt{30} = 1.1\times10^{-4}$ rad $= 0.006$ deg. To
meet the 0.1 deg threshold the bias must satisfy $|b|\,t \le 0.1$ deg, i.e.

$$|b| \le \frac{0.1 \cdot \pi/180}{30} = 5.8\times10^{-5}\ \text{rad/s}.$$

The simulator adds a third term. A rigid body's pose advances as $R_k = R_{k-1}\exp([\omega_k\Delta t]_\times)$, so for a body whose
reported rate is the rate that moved it, $\int\omega\,dt$ equals the change of its yaw. If the reported rate carries an offset
$e$ that did not move the pose, the gyro integral is wrong by

$$\hat\psi(t) - \psi(t) = (b + e)\,t + \int_0^t w\,dt',$$

and $e$ is exactly what the engine's own twist minus the pose derivative measures, with no sensor in the loop. Why a calf corner
resting on the floor produces $e$: SDF's `max_vel` is the largest speed with which the contact solver pushes two penetrating
surfaces apart (default 0.01 m/s). A foot sphere of stiffness $k_p = 10^4$ N/m under its quarter of the trunk's weight should sink
$\delta = F/k_p \approx 3.7$ mm (`research/stack-improvements.md`; I measured 3.66 mm with the cap raised); with the cap at 0.01 m/s the
sphere could not push itself back out fast enough, sank to 12.15 mm, and the calf box's end corner (7 to 8 mm below the foot centre in this stance,
`research/stack-improvements.md`) reached the floor and carried the trunk through a rigid contact that makes and breaks every few
steps. That calf contact is the one thing the capped runs lack, and the offset is the other. I did not find the line inside ODE
that turns the make-and-break into a velocity the pose does not follow (the source is not on this machine), so "the calf contact
causes $e$" is what I measured, not what I derived.

**Worked example (this robot).** Stock, run 1: mean gyro z while standing $-0.0026$ rad/s over 30.2 s gives $-0.0026 \times 30.2
\times 180/\pi = -4.5$ deg, the 4.53 deg measured; the pose turned 0.03 deg and the engine's twist z integrated to $-4.35$ deg,
so $e = (-4.35 - 0.03)\,\pi/180/30.2 = -2.5\times10^{-3}$ rad/s. The bias allowed is $5.8\times10^{-5}$ rad/s, 45 times smaller.
Capped, run 1 of `run.py`: drift 0.0192 deg means a total offset of $0.0192\times\pi/180/30.2 = 1.1\times10^{-5}$ rad/s, 5 times
under the limit and 230 times smaller than $e$. The best stock run (0.94 deg) against the worst capped run (0.019 deg) is a factor 49.

**What I observed.** My first guess, from 6.01, was aliasing; a 1 kHz probe drifted as much as the 100 Hz stream. Then dropped
samples (a loaded machine delivered 72 to 75 % of the 1 kHz samples); the gap-free mean was the same. Next plain z as the wrong
formula: a 3-axis quaternion integration brought the drift to -0.38 deg and I nearly believed it, until I removed the x and y means
(0.009 and 0.013 rad/s, which integrate to 16 and 22 deg of fake tilt) and the error went back to -3.31 deg: they had happened to
cancel the yaw error. A number that comes out small is not a number that is right. What separated sensor from simulator was a second
plugin that published pose and twist at 1 kHz. The turn was never the problem (0.09 to 0.32 deg), and neither was the sensor; what
I had not varied was the robot's contact. `research/stack-improvements.md` found the calf box in contact in 24 % of foot contacts
and a standing offset 4 to 40 times smaller with the foot cap raised, on two starts per setting. I re-ran that on this task's own
protocol: two diagnostic runs with the cap (drift 0.021 and 0.034 deg, both passed), then the real thing, 5 of 5 (0.0034 to 0.0192
deg). One snag on the way: xacro's `$(dirname)` does not work in an included file here ("no file/directory information"), so
the cap is a flag (`FOOT_MAXVEL`) on the diagnostic xacro and a separate small xacro for the task.

**Pitfalls.**
- Compare the integral of a rate with the change of a pose from the same source; if they differ, no filter on the rate can be right.
- Do not accept a drift improvement from a multi-axis integration without checking the other axes: an error in x and y can cancel the error in z.
- A bias estimated while standing only helps up to the fluctuation of the offset itself. Measure that fluctuation (block means over a long record) before promising a calibration.
- Look at everything that touches the ground, not only the feet: a second collision on the leg can carry the body and shake it. Ask the simulator for its contact list (`gz topic -e /gazebo/<world>/physics/contacts`) and count by collision name.
- The cap changes the stance: the feet carry the load, so the trunk stands about 1.5 cm higher (`research/stack-improvements.md`, 0.231 m against 0.215 m). Every other task in this stage uses the stock stance, which is why `t604` restarts the stock stack. Changing the default for all stages would shift every recorded number; that is a proposal for a separate trial, not something this task proves.
- Stamps on a loaded simulator are in simulated time: rates and drop counts depend on machine load, the offset does not.
- Five runs passing is five draws from a population whose stock spread was 25 times; read the largest, not the mean (0.0192 deg here).

**Expert notes.** On real hardware the same experiment is a bias-stability test: a gyro's bias drifts on the scale of minutes
(read it as the Allan minimum, 6.03), so 0.1 deg in 30 s (0.0035 deg/s) asks for a better-than-consumer bias, and a standing
robot with a vibrating trunk needs the zero-velocity update plus an external heading reference (lidar, 7.11) to hold it. The
simulated gyro on the stock stance was worse than that because it disagreed with its own pose; with the feet carrying the load
it agrees, and what is left (1e-5 rad/s) is below the 5.8e-5 rad/s limit, with the pose itself still moving 0.05 to 0.2 deg in 30 s. The same contact is
likely behind the 6.01 offset (my inference; not tested in this task, and 6.01 has its own record).

**Next task.** 7.01 (rotation from the gyro) and 7.11, where the lidar bounds this drift.

### 6.05 RGB camera

**Objective.** Read one image from `/camera/image_raw` and check its geometry.

**Prerequisites.** Stage 1, [chapter 5, 1.6](../../docs/05-frames-and-tf2.md#16-read-the-camera-optical-frame) (optical frame).

**Theory.** A pinhole camera with horizontal field of view $\alpha$ and width $W$ has $f_x = (W/2) / \tan(\alpha/2)$; for
$W = 640$ and $\alpha = 1.2$ rad (`sensors.xacro`) that is 467.74 px.

**Implementation.** `t605` grabs one image and `/camera/camera_info`.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.05`

**Demonstration.**

![The onboard RGB view from A: floor grid, the pallet 6 m ahead, a brick box on the left and the arena wall on the right](figures/6.05_rgb.png)

**Measurement.** 640 × 360, `rgb8`, frame `camera_optical`, $f_x = f_y = 467.74$, $c = (320.5, 180.5)$, 9.1 Hz of simulated
time, pixel standard deviation 71.1 (the image is not blank).

**Acceptance.** All checks passed: verified.

**Failure analysis.** On a loaded machine the camera rate falls (chapter 8 measured 1.6 to 5 Hz); the image itself does not
change.

**Next task.** 6.06 uses the same intrinsics for depth.

### 6.06 Depth camera

**Objective.** Read `/camera/depth/image_raw` and check it against the floor, whose geometry is known.

**Prerequisites.** 6.05.

**Theory.** A floor point on row $v$, with $y_n = (v - c_y)/f_y$, a camera $h$ above the floor and pitched by $\theta$
(positive nose down) has optical depth
$$z = \frac{h}{y_n \cos\theta + \sin\theta} .$$

**Implementation.** `t606`, `perception.floor_depth`. Five consecutive frames; for each, the camera height and pitch come
from `/odom_gt` interpolated at the frame's stamp. Per frame, the median over the 40 centre columns of the rows where the
model predicts 0.7 to 6 m; the checked number is the worst frame.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.06`

**Demonstration.**

![Left: the depth image at A, near floor dark, the pallet 6 m ahead, no return above the horizon. Right: measured floor depth per row on the predicted curve, worst of five frames](figures/6.06_depth.png)

**Measurement.** `32FC1`. Last run: camera height 0.245 to 0.247 m, pitch at the frame stamps -0.02 to -0.24 deg, per-frame
median relative error 1.09 to 1.21 %. Worst frame per run over 5 runs: 1.21, 1.44, 1.16, 1.26 and 1.21 %.

**Acceptance.** Median error $\le 3$ % on every frame, in each of 5 runs: verified, 5 of 5. History (`acceptance.json`,
`changes`): a level camera failed at 3.7 % (`results/6.06_level_model_failed.json`). With pitch added but `/odom_gt`
read after the frame arrived, single runs gave 0.5 %, 3.8 %, 0.6 %, 1.1 %, 1.9 % and 1.5 %, so the verdict depended on the run.

**Failure analysis.** Near the horizon 0.4 deg of pitch moves the floor by 10 to 15 %, so the test checks the camera's
attitude at the image's instant. The trunk pitch swings by about 0.3 deg while standing (-0.39 to -0.01 deg in 3.3 s), and
the old reference sample came from another instant. On 20 consecutive frames the stamp-interpolated reference gave 1.06 to
1.46 %. The remaining 1.1 % is steady: the pitch that fits each frame best is 0.11 to 0.16 deg more nose-down than the
interpolated `/odom_gt` pitch on every frame, an offset between the camera and the trunk that this test does not
resolve. 6.16 avoids the reference altogether by fitting the floor plane in the depth image.

**Next task.** 6.07 (distance), 6.16 (planes).

### 6.07 Distance to a wall from depth and from the scan

**Objective.** Measure the distance to a flat face with both range sensors.

**Prerequisites.** 6.06; [project 5](../../projects/p05_sense-and-stop/README.md) steps 2 and 4 (`front_min`, `centre_depth`).

**Theory.** The scan is in `base_footprint` and the head is 0.28 m ahead of it, so gap $= r_{\min} - 0.28$. The depth
camera is at the head and its pixel value is already the perpendicular distance for a face square to it.

**Implementation.** Reuses project 5: `measure_stops.py --goto-start` walks to a 2.0 ± 0.1 m gap before the pallet's west
face and `snapshot.py` saves one scan and one depth image; `t607` applies p05's `obstacle.py` and scores on `/odom_gt`.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.07`

**Demonstration.** `results/6.07_snapshot.npz` (plot it with p05's `plot.py --snap`).

**Measurement.** True gap 2.088 m. Depth 2.090 m (+0.002), scan 2.063 m (-0.025).

**Acceptance.** Scan $\le 0.05$ m, depth $\le 0.03$ m: verified.

**Failure analysis.** The scan reads short because the minimum over 100 noisy beams picks the most negative noise
([p05, exercise 3](../../projects/p05_sense-and-stop/README.md#try-this)).

**Next task.** 6.13 stops on this number.

### 6.08 Lidar point cloud

**Objective.** Read `/lidar/points` and check it against the floor.

**Prerequisites.** Stage 1; [chapter 8, 2.2](../../docs/08-robot-and-sensors.md#22-lidar-rings-on-the-floor-columns-on-obstacles) shows the same cloud in RViz with `go2.rviz`.

**Theory.** The lowest of the 16 beams points 15 deg down, so on a flat floor it draws a ring of radius $r = h / \tan 15°$,
with $h$ the lidar height.

**Implementation.** `t608`: points of the -15 ± 0.5 deg beam, median horizontal range.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.08`; in RViz: `rviz2 -d src/go2_nav_sim/rviz/go2.rviz --ros-args -p use_sim_time:=true`.

**Demonstration.**

![Top view of one cloud at A coloured by height: floor rings around the robot, walls and obstacles as lines and arcs, the predicted 1.18 m ring dashed](figures/6.08_cloud.png)

**Measurement.** Frame `lidar_link`, fields x, y, z, intensity, 12699 points. Lidar 0.316 m above the floor; ring 1.171 m
against 1.179 m predicted.

**Acceptance.** Ring error $\le 0.03$ m: 0.008, verified.

**Failure analysis.** I did not trace the 8 mm. A tilted trunk moves the ring forward on one side and back on the other,
which the median over all azimuths mostly cancels.

**Next task.** 6.09.

### 6.09 Cloud into the robot frame

**Objective.** Transform the cloud into `base_link` with tf2 and check where the floor lands.

**Prerequisites.** 6.08, [chapter 5](../../docs/05-frames-and-tf2.md).

**Theory.** $p_b = R\,p_l + t$ with $(R, t)$ the transform `base_link` ← `lidar_link` (URDF: $t = (0, 0, 0.10)$, $R = I$).

**Implementation.** `t609`: `tf_buffer.lookup_transform('base_link', 'lidar_link', Time())` and
`tf2_sensor_msgs.do_transform_cloud`; the floor is the median z of points below -0.1 m between 1 and 4 m.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.09`

**Demonstration.**

![Side view of the cloud in base_link: the floor returns on the dashed line of the true floor at -0.216 m](figures/6.09_base_link.png)

**Measurement.** Translation (0, 0, 0.100). Floor at -0.213 m, true base height 0.216 m. In `base_footprint` the same floor
is at +0.213 m: CHAMP publishes `base_footprint` → `base_link` as a constant 0.426 m, so that frame sits under the floor
([chapter 8, 1.2](../../docs/08-robot-and-sensors.md#12-measure-the-base_footprint-to-base_link-offset)).

**Acceptance.** Translation within 1 mm, floor within 0.02 m: verified.

**Failure analysis.** Any height threshold written for `base_footprint` as if it were on the ground is 0.21 m off.

**Next task.** 6.10 removes the floor in this frame.

### 6.10 Remove floor and body returns

**Objective.** Keep only returns from obstacles.

**Prerequisites.** 6.09.

**Theory.** Fit the floor plane $n \cdot p + d = 0$ with RANSAC (normal within 10 deg of up) and keep a point when
$n \cdot p + d > 0.05$ m and it is outside the body footprint $|x| \le 0.40$, $|y| \le 0.20$.

**Implementation.** `perception.ransac_plane`, `perception.remove_floor_and_body`; `filtered_cloud` in `run.py`.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.10`

**Demonstration.**

![Two top views in base_link: all returns with the floor rings grey, and only the kept walls and obstacles](figures/6.10_floor_removed.png)

**Measurement.** Labels from ground truth: 3888 floor points (world z < 0.02 m), 7993 obstacle points (z > 0.10 m). All floor
points removed, 98.2 % of obstacle points kept; 142 returns fell inside the body footprint and none were kept.

**Acceptance.** Floor removed $\ge 99$ %, obstacles kept $\ge 98$ %, no body points: verified, with little margin on the
second check.

**Failure analysis.** The fitted floor normal leans 0.37 deg (x component 0.0064), so 10 m away the plane is 6 cm above
the true floor and the bottom of the far walls falls inside the 0.05 m tolerance; that is my reading of the 1.8 % lost.
A low obstacle of 5 cm or less disappears entirely.

**Next task.** 6.11, 6.12 cluster what is left.

### 6.11 Detect one obstacle

**Objective.** Find the pallet ahead as one cluster and measure its face.

**Prerequisites.** 6.10.

**Theory.** Euclidean clustering: two points closer than 0.15 m belong to the same object (KD-tree neighbour pairs and
connected components, `perception.cluster`). The lidar's 0.4 deg azimuth step puts neighbours 1.6 cm apart at 2.3 m.

**Implementation.** `t611`: p05 lane start, filtered cloud, clusters of at least 5 points whose centroid lies 0.3 to 4 m
ahead and within ±1.0 m sideways.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.11`

**Demonstration.**

![World top view: the detected cluster on the pallet's west face at x = 1.9, the robot 2.4 m before it](figures/6.11_one_obstacle.png)

**Measurement.** 1 cluster in the region, 284 points. Face at x = 1.902 m (true 1.9), width 1.190 m (true 1.2).

**Acceptance.** One cluster, face $\le 0.05$ m, width $\le 0.10$ m: verified.

**Failure analysis.** The lidar sees only the face: the pallet top (0.45 m) is above the lidar's line of sight from 0.32 m.

**Next task.** 6.12.

### 6.12 Detect several obstacles

**Objective.** Cluster the whole room and match clusters to the known obstacles.

**Prerequisites.** 6.11.

**Theory.** An obstacle counts as visible when at least 3 of 720 rays from the lidar hit it first in a 2D ray cast against
the footprints in `make_arena.py` (`perception.visible`). A cluster matches an obstacle when its points' median distance to
that footprint is under 0.15 m.

**Implementation.** `t612`.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.12`

**Demonstration.**

![World top view from A: 18 clusters, each obstacle labelled found](figures/6.12_several.png)

**Measurement.** 18 clusters (the walls split at occlusions). All 6 obstacles visible and found, median point distance to
the footprint under 1 mm, no unmatched cluster. Box 1 was visible to only 4 rays.

**Acceptance.** Recall 1.0, 0 false clusters, and the largest median point distance of a matched cluster to its footprint
$\le 0.05$ m (0.000 m here): verified.

**Failure analysis.** Clusters only separate objects more than 0.15 m apart; a box against a wall would merge with it.

**Next task.** Stage 9 maps with the same filtered cloud; 10.03 navigates among these obstacles.

### 6.13 Stop before a wall

**Objective.** Walk at a face and stop 0.5 m from it.

**Prerequisites.** 6.07; project 5 (the stop rule and its error budget).

**Theory.** Stop when $r - 0.28 \le 0.5$; the error is the scan bias, the distance walked between scans and in transit,
and the coast after the zero ([p05](../../projects/p05_sense-and-stop/README.md#where-the-stopping-error-comes-from)).

**Implementation.** Reuses p05: `sense.py` and `measure_stops.py --speeds 0.2 --runs 3`, on the pallet's flat west face.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.13`

**Demonstration.** `results/6.13_p05_runs/stop.csv`; [p05's video](../../projects/p05_sense-and-stop/media/stop_0.3.mp4).

**Measurement.** Final true gaps 0.476, 0.499, 0.486 m; coast 0.019 to 0.027 m.

**Acceptance.** $|{\rm gap} - 0.5| \le 0.05$ m on every run: verified.

**Failure analysis.** None at 0.2 m/s; p05 shows the error growing to -0.054 m at 0.3 m/s.

**Next task.** 6.14.

### 6.14 Stop before a newly spawned obstacle

**Objective.** Stop for an obstacle that appears while the robot walks.

**Prerequisites.** 6.13.

**Theory.** The stop node has no map: it reacts to whatever is nearest in its ±20 deg sector, so a new object needs no
special handling, only a gap at appearance larger than the 0.5 m target plus the coast (0.02 to 0.03 m at 0.2 m/s, 6.13).

**Implementation.** `t614`: from the p05 lane start, start p05's `stop_at_obstacle.py` at 0.2 m/s, and 1 s after walking
begins call `/spawn_entity` with `worlds/new_box.sdf` (0.4 × 0.6 × 0.5 m, west face at x = 1.2, 0.7 m before the pallet).

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.14`

**Demonstration.**

![Gap to the new box against time: the scan reads the pallet at 1.9 m until the spawn, then the box, and the robot stops on the 0.5 m line](figures/6.14_new_obstacle.png)

<video controls muted playsinline src="media/6.14_new_obstacle.mp4"></video>

*Chase camera, 9.9 s: the red box appears in front of the pallet and the robot stops before it.*

**Measurement.** True gap when the spawn returned 0.999 m. Final gap 0.500 m to the box, 1.200 m to the pallet. STOP line:
`range=0.774 gap=0.494 age=0.107`.

**Acceptance.** Gap at spawn $\ge 0.8$ m, $|{\rm gap} - 0.5| \le 0.06$ m, final gap $\ge 0$ (no contact): verified.

**Failure analysis.** Spawned closer than the stopping distance, the box would be hit; `run.py` reads the gap at spawn so
that case is visible in the result.

**Next task.** 10.08 (replan when blocked) uses the same event with Nav2.

### 6.15 Handle missing measurements

**Objective.** Show that the stop node does not walk without readings, and stops when they end.

**Prerequisites.** 6.13.

**Theory.** "No news is not good news": the node starts in a waiting state and, while walking, stops when no reading has
arrived for 0.5 s ([p05](../../projects/p05_sense-and-stop/README.md#stop_at_obstaclepy-walk-stop-and-stop-anyway-when-the-sensor-goes-quiet)).
At 0.2 m/s that costs at most $0.2 \times (0.5 + 0.1) = 0.12$ m plus the coast.

**Implementation.** `t615`: (a) start `stop_at_obstacle.py` with no `/front_range` for 3 s; (b) with `sense.py` running,
start walking and stop `sense.py` after 2 s.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.15`

**Demonstration.**

![Speed against time from the last scan's stamp: walking at 0.2 m/s while scans arrive; the command drops to zero 0.65 s after that stamp (0.56 s after the node received the scan) and the robot stands](figures/6.15_missing.png)

**Measurement.** (a) 0.3 mm moved, no non-zero command. (b) node output `TIMEOUT ...: no reading for 0.56 s, stopping`,
counted on the node's clock from when it received the last reading. From the last scan's header stamp to the zero: 0.651 s;
the difference is the scan's age on arrival. 0.159 m walked after the last scan's stamp.

**Acceptance.** $\le 0.02$ m without readings, TIMEOUT printed, zero within 0.65 s of the node receiving the last reading
(`zero_after_last_reading_s`, the node's receive clock), $\le 0.25$ m walked: verified, 0.56 s. The 0.65 s limit does not
apply to the stamp clock: measured from the last scan's stamp this run took 0.651 s, and another run 0.705 s (0.59 s from
receipt), which would fail.

**Failure analysis.** The robot walks blind for the timeout. A shorter timeout stops sooner but trips on normal gaps
between messages on a loaded machine ([p05, exercise 2](../../projects/p05_sense-and-stop/README.md#try-this)).

**Next task.** 4.20 (publisher lost) applies the same rule to `/cmd_vel`.

### 6.16 Detect a raised platform from depth

**Objective.** Find a raised horizontal surface in one depth image.

**Prerequisites.** 6.06, 6.10.

**Theory.** Back-project pixels, $p = z\,((u - c_x)/f_x, (v - c_y)/f_y, 1)$; fit the floor plane (RANSAC, normal within
10 deg of up); every point's height above it is $h = n \cdot p + d$. A horizontal surface puts its points into one height
bin, a vertical face spreads them over many, so the top is the most common height between 0.03 and 0.5 m, kept as the
largest connected patch.

**Implementation.** `perception.backproject`, `perception.platform_from_points`; `worlds/platform.world` is the arena plus
a 1.0 × 1.2 × 0.12 m box centred at (-2.2, -3.5), 1.5 m ahead of the camera at A (`worlds/make_worlds.py`).

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.16` (starts the platform world).

**Demonstration.**

![Depth image at A with the floor plane tinted blue and the platform top amber, its front face dark between them](figures/6.16_platform_depth.png)

**Measurement.** Median of 3 frames, points within 4 m: 76804 floor, 7389 top pixels; normals 0.48 deg apart.

**Acceptance.** Detected, $\ge 1000$ pixels, $\le 2$ deg: verified.

**Failure analysis.** The first version took both planes by sequential RANSAC with 300 iterations. The top holds 6 % of the
points, so three random samples land on it with probability $0.06^3$; one run picked a horizontal slice through the walls
at 0.09 m instead (`results/6.17_ransac_failed.json`). The height histogram has no such failure mode.

**Next task.** 6.17; 11.01 (detect a step).

### 6.17 Estimate platform height and edges

**Objective.** Measure the platform's height and its four edges in the world frame.

**Prerequisites.** 6.16.

**Theory.** Height = median of $n \cdot p + d$ over the top points. Near, right and left edges: express the top points in a
frame on the floor (x along the camera axis projected on the floor, z along $n$, `perception.ground_frame`), rotate by the
robot's yaw and add the camera's position from `/odom_gt`, take the 1st and 99th percentiles of world x and y. The far edge
comes from the image rows, not from a percentile: in each column the last row that hits the top bounds the edge from below and
the next row up, which misses, bounds it from above (see What changed and why).

**Implementation.** `t617` calls `fix_6_17.one`: the first view at A gives height, near, right and left edges; the robot then
steps up to 0.5 m toward the platform (6 views, each at the ground-truth pose after 3 s of standing) and the far edge is the
mean of the views' interval midpoints. Stepping stops when a view no longer detects the top at the true height within 0.02 m.

**Execution.** `python3 tasks/s06_sensors-and-perception/run.py 6.17`

**Demonstration.**

![World top view of the top-plane points, the true platform dashed and the estimated rectangle on it](figures/6.17_platform_edges.png)

![Far-edge interval (last row that hits to first row that misses) of each of six views against the true far edge at x = -1.7 m, dashed, and the estimate, the mean of the midpoints, at -1.7074 m; the intervals narrow from 0.089 m at A to 0.059 m at 0.53 m](figures/6.17_far_edge_intervals.png)

**Measurement.** Last run: height 0.1182 m (true 0.12). Edges: near x -2.7006 (true -2.7), far x -1.7074 (-1.7), right y
-4.0855 (-4.1), left y -2.9093 (-2.9). Over 5 runs (`results/6.17.json`, each on a fresh simulator) the height error was 0.0012
to 0.0020 m and the far x edge error -0.0141, -0.0136, -0.0074, -0.0040 and -0.0040 m; the largest edge error in each run was
0.0143 to 0.0160 m. With the first method the same far edge was 0.017, 0.030, 0.033, 0.065 and 0.069 m short, and the largest
height error 0.002 m. Single-view midpoints (the first view at A) were off by 0.002, 0.015 and 0.017 m in three earlier runs
(`results/6.17_try.json`), so the single view alone is not enough: its interval is 0.088 m wide. The views are 0.00 to 0.58 m
from A and their intervals narrow from 0.089 to 0.059 m.

**Acceptance.** Height $\le 0.01$ m, every edge $\le 0.05$ m, in each of 5 runs. Verified: 5 of 5 runs passed (largest edge
error 0.0160 m, largest height error 0.0020 m). Before the change 3 of 5 passed, both failures on the far x edge (0.065 and
0.069 m short); an earlier batch passed 5 of 5 (largest edge error 0.047 m, `results/6.17_batch1.json`), and of four single runs before
the 5-run rule one failed with the far edge 0.093 m short. Thresholds are unchanged; only the `basis` text in `acceptance.json`
changed (see `changes`): the test is no longer a single view at A.

**Failure analysis (of the first method).** The far edge was limited by the depth image's row spacing, not by the estimator.
Seen from A, the top is 0.13 m below the camera and its far edge 2.2 m away, so one image row covers about 0.09 m of it there.
The true edge lies anywhere between the last row that hits the top and the next row, which already misses it, so the far edge
read 0 to one row spacing short, depending on where the rows fell for that start. The 99th percentile is not the cause: the
last row holds 1.6 to 3.1 % of the top points, so the percentile lands inside it. Height is not affected: it is a median over
about 7400 top points. A second version measured the height as the difference of the two planes' offsets, which are taken at
the camera: with normals 0.5 deg apart and the platform 2 m away that read 0.103 m (`results/6.17_offset_failed.json`).
Measure at the platform.

**What changed and why.**

**Intuition.** A depth image is a comb. Each tooth (an image row) lands on the platform top at a different distance, and the
comb's teeth are 9 cm apart at the far edge. The platform's end is somewhere between the last tooth that touched it and the
first that missed it. One comb cannot say where. If the robot steps forward, the comb lands elsewhere on the edge and its teeth
get closer together, so the guesses average out.

**Derivation.** Let the camera be at height $h_c$ above the platform top, looking along $z$ with the row $v$ of a pixel giving
the ray angle $\theta_v=(v-c_y)/f_y$ below the optical axis (small angle). A ray meets a horizontal surface $h_c$ below the
camera at distance $x=h_c/\theta_v$ along the floor. Neighbouring rows differ by $\Delta\theta=1/f_y$, so
$$\Delta x \;=\; \left|\frac{dx}{d\theta}\right|\Delta\theta \;=\; \frac{h_c}{\theta^2}\,\frac{1}{f_y} \;=\; \frac{x^2}{h_c\,f_y}.$$
Row spacing grows with the square of the distance and shrinks with the camera height. For a column whose last hit is row $v$,
the edge is at $x_{lo}$ (row $v$) or beyond it, and not beyond $x_{hi}$ (row $v-1$, a miss), so $x_{lo}\le x_{far}\le x_{hi}$
and the midpoint has error at most $\Delta x/2$. With views $i=1\dots N$ whose row phases differ, the midpoints' errors are
close to independent, so their mean has error of order $\Delta x/(2\sqrt{N})$ at most. A single view at A has $\Delta
x/2\approx0.044$ m, which clears 0.05 m by only 6 mm, so it passes or fails on small noise.

$x_{hi}$ must be computed with the plane through the hit point, not with the plane fitted over the whole top. The difference
is $\delta h$ in plane height, which moves the intersection by $\delta x=\delta h/\theta$. At the far edge $\theta\approx0.05$
rad, so 2 mm of height error moves $x_{hi}$ by 4 cm.

**Worked example (this robot).** The depth camera has $f_y=467.7$ px and sits about 0.13 m above the top at A (measured
floor-to-top 0.12 m and the camera 0.215 m up); the far edge is about 2.2 m ahead. $\Delta x=2.2^2/(0.13\times467.7)=0.080$ m,
which agrees with the measured 0.088 to 0.089 m (the camera is slightly pitched, so the real rows are a bit further apart). At
0.5 m closer, $x=1.7$ m and $\Delta x=0.048$ m; the measured width at 0.52 to 0.53 m walked was 0.058 to 0.059 m. Six views at
0.00, 0.23, 0.23, 0.38, 0.52, 0.53 m had midpoint errors of +0.007, -0.029, -0.015, -0.006, +0.004, -0.005 m and their mean was
-0.0074 m off the true -1.7 m (`results/6.17.json`, last run).

**What I saw.** My first version intersected all the views' intervals, and the widths came out negative (e.g. -0.011 m): the
intervals of different columns disagree by about 1 cm (my inference: the robot is yawed 0.03 rad, so columns sample the edge at
different lateral positions, and the camera pose has small errors). The median over the central columns and the mean of the
views' midpoints avoid relying on a tight intersection. My first $x_{hi}$ used the fitted plane and gave $x_{hi}<x_{lo}$ at the
first view. Stepping 0.9 m toward the platform lost the top completely (the detected height was 0.055 m and the "top" was the
side face of the platform; I did not save that run), so the loop stops when the detected height is off by 0.02 m, and the steps
are limited to about 0.5 m. In 3 of the 8 runs the true edge lay outside at least one view's interval, though the mean of
midpoints stayed within 0.014 m, so I treat the intervals as estimates with noise, not as guarantees. Not proved for a rolled or
pitched camera.

**Pitfalls.**
- Row spacing at grazing angles is the whole problem: it grows with distance squared, so go closer before you buy a better filter.
- Never intersect rays with a plane offset fitted far from the point of interest; use the local surface.
- World $x$ of points in different columns differs by yaw times lateral offset (0.03 rad over 0.25 m is 8 mm); take a robust statistic over columns.
- Stepping changes the pitch of the body slightly (the gait). Use the ground-truth pose of each view, as `t617` does, and stand for 3 s before grabbing.
- On real hardware the hit points carry depth noise (here the simulator is nearly noise-free), so the interval gets wider by the noise at grazing angle.

**Next task.** Stage 5 step trials use the measured height; stage 11 (11.01 to 11.05) turns this into a step detector and
foothold estimate.
