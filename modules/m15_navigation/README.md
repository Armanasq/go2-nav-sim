# Module 15 · Autonomous navigation: closing the loop with no ground truth

## Objective

Every earlier module solved one piece with the simulator's state at hand. Here the Go2 has to walk from A to B around
obstacles with only what it could carry: an IMU, joint encoders, foot-force sensing and, in the last part, a depth camera.
Its own estimator (module 11) says where it is, its own planner (module 14) says where to go, and its own walking controller
(module 09, or module 10's MPC) moves the legs. MuJoCo's state is read only afterwards, to score the run.

| Level | Content | Applied on the Go2 |
|---|---|---|
| Fundamental | the contract between a 10 Hz planner and a 250 Hz walking controller (a unicycle with a lag), what the controller needs from the estimator (attitude, velocity, height from the feet) and what the planner needs (x, y, yaw, which drift), the gyro bias averaged at rest | step responses fitted with a first-order-plus-dead-time model; 1 s unicycle predictions against the walking robot; one mission run with the oracle state and with the InEKF; the 11 m A-to-B mission of the arena with and without the static gyro average, with the height taken from the feet or from the filter |
| Intermediate | the full loop: sensors → InEKF → A* + DWA → trot → physics, a success definition that separates estimation error from planning error | 10 seeded start-goal pairs in the arena of the ROS 2 stack, each run twice (InEKF, oracle): success, time, path length, final error, estimate drift, true clearance; the same mission with module 10's MPC |
| Advanced | perceptive navigation: depth images fused into module 12's elevation map at the estimated pose, traversability with critical values measured on this controller, a cost that trades detours against rough ground, replanning at 1 Hz, a recovery for a planner that has driven itself into its own margin | module 12's course (blocks, 12 cm stairs, platform, slope): what the blind trot can cross, a blind run straight through, the perceptive run, the same without the recovery, the map scored against the true terrain |

After this module a reader can wire an estimator, a planner and a legged controller into one loop, say which of the three a
given error came from, measure the planner-controller contract instead of assuming it, and turn an elevation map into a
route for a controller whose limits were measured first.

![The closed loop and its clocks](figures/loop_diagram.png)

## Prerequisites

- [09 · Locomotion](../m09_locomotion/README.md): `Locomotion`, the trot with Raibert footholds and module 08's force QP. It
  takes a body-velocity command `cmd = (vx, vy, wz)` in the heading frame and reads `d.qpos`, `d.qvel`, `d.time`, nothing else.
  That narrow interface is what lets an estimate stand in for the state.
- [10 · MPC](../m10_mpc/README.md): `MPCLocomotion`, the same interface with the stance forces from a convex MPC.
- [11 · State estimation](../m11_estimation/README.md): `InEKF`, `QEKF`, `Legs`, the 60 ms contact settling delay and the
  12.5 mm rolling radius. Module 11 ran its filters offline on a recorded trot; here they run inside the loop, so their
  errors move the robot.
- [12 · Perception](../m12_perception/README.md): the course, `DepthCamera`, `measure`, `ElevationMap` (aggregation with the
  top-surface gate, scalar Kalman fusion), `features` and `traversability`.
- [14 · Motion planning](../m14_planning/README.md): `astar`, `costmap`, `clearance_field`, `dwa`, `DWA`, `carrot_on`, the
  0.742 × 0.328 m footprint and its 5 cm + 2 cm margin.
- [06 · Sensors](../m06_sensors/README.md): `Inertial` (white noise, bias random walk, quantisation) and `quantise`.
- Maths: a first-order linear ODE and its step response, the unicycle model, the triangle inequality, and what "unobservable"
  means for a Kalman filter (module 11).
- Tutorial: [chapter 10](../../docs/10-mapping-and-navigation.md) runs the same A-to-B task with Nav2, AMCL and slam_toolbox
  in Gazebo; this module replaces each of those parts with one written here, in MuJoCo.

## Theory

Notation: world frame $\mathcal W$ with z up; base pose $(p, R)$; planar pose $(x, y, \psi)$ with yaw $\psi$; commanded body
speed and yaw rate $(v, \omega)$; gyro bias $b$; foot $i$ at $r_i(q)$ in the base frame (module 04's forward kinematics);
navigator period $\Delta = 0.1$ s; DWA horizon $T = 2$ s. Hats are estimates.

### Fundamental level

#### The picture to hold on to

Walk across a dark room you know. Your legs handle balance many times a second without asking you; every few steps you decide
"a little left"; and the whole time you keep a running guess of where you are from how far you think you walked and how much
you think you turned. Three things can go wrong, and they look different. If your legs are slow to obey, you overshoot turns.
If your step counting is off, you arrive at the wrong door while feeling sure you are right. If your picture of the room is
wrong, you walk into a chair. This module builds those three layers for the Go2 and measures each kind of error separately,
by running every mission twice: once with the robot's own estimate in the loop and once with an oracle that hands it the true
state.

#### Three clocks

The controller runs at 250 Hz (module 09), the estimator at the IMU's 250 Hz (module 11), the navigator at 10 Hz (module 14)
and the perceptive map at 1 Hz. The slow loop may treat the fast one as an ideal device only if the fast one has settled before
the slow one acts again. For a planner that thinks in unicycle commands, that is a statement about the walking robot's
response to a step in $(v, \omega)$, which can be measured.

#### The contract: a unicycle behind a lag

The DWA of module 14 predicts with the unicycle

$$
\dot x = v\cos\psi, \qquad \dot y = v\sin\psi, \qquad \dot\psi = \omega .
$$

A trotting robot does not change speed instantly. Model the realised rate $r$ (forward speed or yaw rate) as a first-order lag
with gain $k$, time constant $\tau$ and dead time $t_d$ behind the command $u$:

$$
\tau\,\dot r(t) = k\,u(t - t_d) - r(t).
$$

For a step $u = u_0$ at $t = 0$ from rest, with $s = t - t_d \ge 0$, the solution is $r(s) = k u_0 (1 - e^{-s/\tau})$. The
rate is noisy (the trot rocks the body with every step), so fit its integral, the distance or the heading, which the
gait ripple barely touches:

$$
\psi(t) = \int_{t_d}^{t} r\,dt' = k u_0\left[s - \tau\left(1 - e^{-s/\tau}\right)\right], \qquad s = t - t_d \ge 0,
$$

and $\psi = 0$ before $t_d$. For $s \gg \tau$ the bracket tends to $s - \tau$, so

$$
\psi(t) \to k u_0\,\bigl(t - (t_d + \tau)\bigr):
$$

after the transient the robot follows the ideal ramp delayed by the effective lag $L = t_d + \tau$, scaled by the gain $k$.
Units: $u_0$ in rad/s, times seconds, gives radians. `test_navigation.py` checks this closed form against `solve_ivp` to
1e-6.

The planner commands two channels, $v$ and $\omega$, and the trot answers each with its own lag, so the model has two
pairs, $(t_{d,v}, \tau_v)$ fitted on a speed step and $(t_{d,\omega}, \tau_\omega)$ on a yaw-rate step. The unicycle
behind the lag is then

$$
\tau_v\,\dot v_r = v(t - t_{d,v}) - v_r, \qquad \tau_\omega\,\dot\omega_r = \omega(t - t_{d,\omega}) - \omega_r, \qquad
\dot x = v_r\cos\psi,\ \ \dot y = v_r\sin\psi,\ \ \dot\psi = \omega_r .
$$

Putting one channel's pair on both is a different model, and the first recorded version of this check did exactly that
(Validation, fundamental).

To roll this model forward on a computer, discretise the lag with step $h$. With the command held constant over a step,
the ODE has the exact solution $r(t+h) = u + (r(t) - u)\,e^{-h/\tau}$, so

$$
r_{j+1} = r_j + a\,(u_j - r_j), \qquad a = 1 - e^{-h/\tau}.
$$

The tempting explicit Euler step uses $a = h/\tau$ instead. Its error obeys $e_{j+1} = (1 - h/\tau)\,e_j$, which decays
monotonically only for $h < \tau$ and stops decaying at $h = 2\tau$. With $h$ = 2 ms and the yaw fit's $\tau_\omega$ = 1 ms,
$h/\tau = 2$ exactly: the Euler rollout's yaw rate flips to the other side of the command every step and never settles.
The first version of `validate.unicycle_errors` had this bug, and no plot showed it, because the yaw-rate error averages out
over the 50 steps of one navigator tick. The exact factor costs nothing and is right for any $\tau$.

What the lag costs the planner: a DWA decision changes the yaw rate by at most $\Delta\omega = a_\omega \Delta$ (0.2 rad/s with
$a_\omega$ = 2 rad/s²). The heading then trails the prediction by $\Delta\omega L$, and over the next $d$ metres the position
drifts sideways by about $d\,\Delta\omega\,L$.

Worked example on the Go2 (measured values from `results.json`, fits in `figures/step_response.png`): the forward-speed
step gives $k$ = 1.005, $t_d$ = 34 ms, $\tau$ = 82 ms, so $L_v$ =
117 ms; the yaw-rate step gives $k$ = 1.000 and $L_\omega$ = 25 ms
(the fit puts all of it in the dead time, $\tau$ at its 1 ms bound). With $\Delta\omega$ = 0.2 rad/s and $d$ = 0.5 m (one
second at the speeds used here), the heading lag moves the robot $0.5 \times 0.2 \times 0.025 \approx 2.5$ mm sideways, and a
speed change of $a_v\Delta$ = 0.08 m/s leaves it $0.08 \times 0.117 \approx 9$ mm behind. The trot itself does more: its body
sways sideways at 5.1 cm/s rms and rocks in yaw at 0.117 rad/s rms at
0.4 m/s (`trot_lateral_vel_rms_mps`, `trot_yawrate_rms_rads`). At the 2.5 Hz gait frequency a sinusoid of rms speed $v_\text{rms}$
has amplitude $\sqrt2\,v_\text{rms}/(2\pi f)$: $\sqrt2 \times 0.051 / 15.7 \approx 4.6$ mm sideways and
$\sqrt2 \times 0.117 / 15.7 \approx 0.011$ rad of heading, which over 0.5 m is another 5 mm. So the unicycle should be wrong by
about a centimetre after one second. The lag's 9 mm applies only to windows in which the speed command changes; while the
robot cruises at a constant command the lagged and the plain unicycle agree. The sway is there in every window. So I
expected the lag model to remove some of the error but not most of it, and the measurement below says it removes 17 % of
the median.

#### What the estimator must give, and to whom

The controller and the navigator need different parts of the state, and the parts differ in what the sensors can observe.

| Consumer | Needs | Observable from IMU + legs? | Consequence |
|---|---|---|---|
| walking controller | roll, pitch | yes: gravity in the accelerometer | bounded error |
| walking controller | body velocity | yes: the stance-foot velocity identity (module 11) | bounded error |
| walking controller | body height above the ground | not as the filter's world $z$ | measure it from the feet (below) |
| navigator | $x$, $y$, yaw | no: shifting or yawing the whole world leaves every measurement unchanged | drift that grows with time |

Module 11 counted the unobservable directions: 4 for the InEKF while turning (3 position, 1 yaw; `obs_turn_inekf`, module 11
`results.json`). Navigation lives exactly in those directions.

#### Height from the feet

Module 09 holds the base at a height in the world frame. The filter's $z$ is an integral of its velocity with nothing to
pin it, so it wanders. The legs measure the height directly. A stance foot's sphere centre sits at a known height $z_f$
above the ground and at $p + R\,r_i(q)$ in the world, so for each stance foot $i$ in the contact set $\mathcal C$:

$$
p_z = z_f - \bigl(R\,r_i(q)\bigr)_z
\quad\Rightarrow\quad
\hat p_z = z_f - \frac{1}{|\mathcal C|}\sum_{i\in\mathcal C}\bigl(\hat R\,r_i(q)\bigr)_z .
$$

This is a measurement, not an integral, so it cannot drift. Its error from an attitude error $\delta\theta$ (small, world
frame) is $\delta p_z = -\bigl(\delta\theta \times \bar r\bigr)_z$ with $\bar r$ the mean of $R r_i$ over the stance feet. A
trot stands on a diagonal pair, FL with RR or FR with RL, whose horizontal offsets are nearly opposite, so $\bar r$ points
almost straight down and the tilt error cancels to first order: a 0.5° roll error with $\bar r$ = (0, 0, −0.29) m changes
$\hat p_z$ by nothing at first order and by $0.29\,(1 - \cos 0.5°) \approx 0.01$ mm at second. $z_f$ = 9 mm is the standing
value from `MODULE_SPEC.md`; in a trot two feet carry the weight and sink further into MuJoCo's soft contact, which shows up
as a constant offset (measured below).

#### Gyro bias at rest, and what it does to the route

A gyro reads $y_k = \omega_k + b + n_k$ with white noise $n_k \sim \mathcal N(0, N^2/\delta t)$ per sample ($N$ the noise
density, $\delta t$ the sample period). Averaging $n$ samples over $T = n\,\delta t$ seconds while the robot stands gives

$$
\hat b = \frac1n\sum_k y_k = b + \bar\omega + \frac1n\sum_k n_k,
\qquad
\operatorname{sd}\Bigl(\frac1n\sum_k n_k\Bigr) = \frac{N/\sqrt{\delta t}}{\sqrt n} = \frac{N}{\sqrt T}\ \text{per axis},
$$

with $\bar\omega$ the true mean angular rate over the window. Two terms set the error: white noise ($N/\sqrt T$; for module 06's
$N$ = 1e-4 rad/s/√Hz and $T$ = 1 s, 1e-4 rad/s per axis, about 1.7e-4 for the norm of three axes) and motion leakage
$\bar\omega = \Delta\theta / T$. A robot that pitched by 6 mrad while settling after being dropped onto its feet leaks
6e-3 rad/s into the average, sixty times the noise.

Why it matters: yaw is unobservable, so an uncorrected bias $b_z$ turns the heading at a constant rate,
$\delta\psi(t) = b_z t$, and a robot walking at speed $v$ moves sideways at $v\,\delta\psi$:

$$
\delta p_\perp(t) = \int_0^t v\,b_z t'\,dt' = \tfrac12\,v\,b_z\,t^2 .
$$

The error grows with the square of time. Worked example with the bias the simulated gyro drew for the A-to-B mission,
$b_z$ = 1.65 mrad/s (`ab_true_bias_z_rad_s`), $v$ = 0.4 m/s and $t$ = 25 s: $\delta\psi$ =
0.041 rad (2.4°) and $\delta p_\perp = 0.5 \times 0.4 \times 1.65\text{e-}3 \times 625 \approx 0.21$ m. With the static
average the residual is at the 1e-3 rad/s level or below (measured below), and the same formula gives a few centimetres.

### Intermediate level

#### When is a mission a success

The navigator stops when the estimate is within $\varepsilon$ = 0.15 m of the goal $g$. The true distance then obeys the
triangle inequality

$$
\lVert p - g\rVert \le \lVert \hat p - g\rVert + \lVert p - \hat p\rVert \le \varepsilon + e_\text{est},
$$

plus whatever the robot drifts during the 1 s of trotting in place after the stop. A run counts as a success if the estimate
arrived, the robot did not fall, no body, hip or thigh geom touched an obstacle, and the true final distance is at most
0.30 m (2ε, written before the runs). Running each pair again with the oracle state separates the two terms: the oracle
has $e_\text{est}$ = 0, so its final error is the planner's stopping error alone.

#### Clearance as the physics sees it

Module 14 checked a rectangle against a map. Here the score is MuJoCo's `mj_geomDistance` between every robot collision geom
(trunk, hips, thighs, calves, feet: the legs swing outside the rectangle) and every obstacle geom, sampled every 50 ms. The
planner keeps 7 cm on the looked-up rectangle clearance; the acceptance asks for 5 cm on the true geometry.

#### Drift per distance

A leg-inertial filter accumulates position error from two sources: velocity noise, which adds variance linearly in time
(error growing like $\sqrt{s}$ with the distance $s$), and systematic errors (a scale error of the leg velocity from the soft
feet, the yaw drift above), which grow like $s$ or $s^2$. Module 11 measured 1.19 % of the path for leg odometry alone and
16.7 mm ATE for the filters on a 6.08 m course (`legodo_best_xy_drift_pct`, `qekf_ate_m`, module 11 `results.json`). In the
loop the same filter sees different motion, chosen by the planner, so its drift is measured again here.

### Advanced level

#### From height to cost

Module 12's features over a 7 × 7-cell window (35 cm) give slope $\alpha$, roughness $\rho$ and step $\sigma$. The
traversability

$$
t = 1 - \sum_j w_j \min\!\left(1, \frac{x_j}{x_{j,\text{crit}}}\right), \qquad t = 0 \text{ if any } x_j \ge x_{j,\text{crit}},
$$

is only as good as its critical values, and those belong to the robot and its controller, not to the ground. Module 12 used
a 20 cm step, a value for a robot that climbs. Module 09's blind trot swings its feet 7 cm high and aims every touchdown at
the ground plane, so its critical step is measured here: single steps of 4, 6, 8 and 10 cm and the block field, walked
blind, three sensor-noise seeds each. The planner's $\sigma_\text{crit}$ = 8 cm came from a one-seed prototype of that
test (4 and 6 cm climbed, 8 cm failed); the three-seed test in Validation shows that a long 4 cm ledge is already failed by
two seeds of three, so 8 cm is optimistic for ledges (Failure analysis). Roughness 3 cm and slope 20° sit above the block
field's and the 12° slope's values (`navigation.CRIT15`).

A cell's cost for A* then follows the form Mattamala et al. use for their legged forest robot, a weighted untraversability
plus a fixed price for unknown cells:

$$
c = \begin{cases} w_t\,(1 - t) & \text{observed}, \\ c_u & \text{unknown}, \end{cases}
\qquad w_t = 10,\quad c_u = 0.3,
$$

added to module 14's inflation cost, with cells at $t = 0$ lethal. Module 14's A* edge between cells of cost $c_a, c_b$ and
length $\ell$ costs $\ell\,(1 + (c_a + c_b)/2)$. Crossing a patch of length $\ell$ at cost $c$ therefore costs
$\ell(1 + c)$, and a detour that adds $\Delta$ metres of free ground costs $\ell + \Delta$, so

$$
\text{the planner detours} \iff \Delta < c\,\ell .
$$

Worked example: on module 12's block field the map gives $t$ between about 0.5 and 0.7, so $c$ = 3 to 5, and the planner
accepts a detour up to 3 to 5 times the length of block field it would cross. Unknown cells cost 0.3, so the planner plans
optimistically through what it has not seen and changes its mind when the camera sees it.

#### A step seen in part

Module 12's features need all 49 cells of their window observed. Beside a 36 cm platform the camera, mounted 30 cm up and
pitched 40° down, sees the side face but never the top, so every window that holds the edge also holds unknown cells: the
features are undefined, the cells count as unknown, and unknown is cheap. The planner then routes into the hole. The rule
added here (`Perception.costs`) marks a cell lethal when the height range over the observed cells of its 3 × 3 window,

$$
\max_{j \in \mathcal N_3(i),\ h_j\ \text{known}} h_j \;-\; \min_{j \in \mathcal N_3(i),\ h_j\ \text{known}} h_j \;\ge\; \sigma_\text{crit},
$$

with at least two observed cells. The rule needs no plane fit, so it works on the ragged rim of what has been seen.

Which ramps does it flag? The heights live at cell centres, $\Delta$ = `P12.RES` = 5 cm apart. A 3 × 3 window holds the
centres $i-1, i, i+1$ in each direction, so the two farthest centres are two spacings apart: $2\Delta$ = 10 cm along an
axis and $2\sqrt2\,\Delta$ = 14.1 cm across the diagonal (not three cells, 15 cm: the outer half-cells carry no sample).
On a plane of slope $\alpha$ the height range over the window is the slope times the longest horizontal extent in the
downhill direction,

$$
\text{range} = 2\Delta\tan\alpha \ \ (\text{ramp along } x \text{ or } y), \qquad
\text{range} = 2\sqrt2\,\Delta\tan\alpha \ \ (\text{ramp along a diagonal}),
$$

and the rule fires when that reaches $\sigma_\text{crit}$ = 8 cm:

$$
\alpha_\text{axis} = \arctan\frac{0.08}{0.10} = 38.7°, \qquad \alpha_\text{diag} = \arctan\frac{0.08}{0.141} = 29.5° .
$$

The course's 12° slope runs along $x$, so it gives $0.10 \tan 12° = 2.1$ cm over the window, a quarter of the threshold:
not flagged, and the 20° slope criterion of the features is the one that governs ramps. `test_partial_step_rule_threshold_on_ramps`
puts planes of 12°, 37° and 40° along $x$ and 28° and 31° along the diagonal into the map and checks that only the 40° and 31°
ones are flagged. Two things to keep in mind when you reuse the rule. Its threshold depends on direction by a factor
$\sqrt2$, a property of any square-window test. And the 8 cm is a height difference between neighbouring cells, so the rule
fires on 8 cm of map noise between neighbours as readily as on a real step. Module 12's fused map is far below that (0.28 mm
rms on constant cells, module 12 `results.json`); a map that fused scans taken at two different pose errors could put a
false step at the seam (Failure analysis, map height).

#### A map drawn at the estimated pose

Module 12's `measure` turns a pixel into a height with the base pose. Here that pose is the filter's. A height error of the
pose, $\delta z$, and small tilt errors $\delta\theta_x, \delta\theta_y$ move a point at lever arm $v$ from the base by

$$
\delta h = \delta z + \delta\theta_x\,v_y - \delta\theta_y\,v_x ,
$$

the Jacobian $J$ that `ElevationMap.aggregate` uses to inflate the cell variance with the filter's covariance. The tilt terms
are small (module 11's tilt error is 0.48° rms; at 1.5 m that is 1.3 cm, mostly averaged out over a scan). The first term is
not small for long: the filter's world $z$ is the unobservable, drifting quantity from the fundamental level, and every cell
inherits the $\delta z$ of the moment it was seen. The planner's features are differences inside a 35 cm window, so a slow
common offset leaves slope, roughness and step almost unchanged; an absolute height score does not forgive it.

#### A planner trapped by its own margin

DWA calls a command admissible only if the footprint keeps more than the margin $m$ (7 cm) along the whole rollout, starting
one period ahead. One period moves the footprint by at most $(|v| + a_v\Delta)\Delta + \dots \approx$ 5 cm. So once the robot
is closer than about $m - 5$ cm to a lethal cell, every candidate fails at its first step, including those that move away.
Module 14's recovery reverses in a straight line, which fails when the robot's back is also close; it then replans, the plan
is the same, and the loop repeats. In a static known map that state is rare. With a map that grows as the camera sees more, a
wall can appear inside the margin, and it did in the first full run (Failure analysis). The fix written here (`Navigator.escape`) relaxes the test only when nothing is admissible:
among slow arcs ($v \in \{-0.15, 0, 0.15\}$ m/s, nine yaw rates, held 1 s) take the one that ends with the most clearance among
those whose clearance never drops below its current value. It can only move the robot out of the margin, never further in.

## Implementation

`navigation.py` (no plotting) holds the loop; `validate.py` the experiments; `test_navigation.py` the tests.

| Piece | Function | Notes |
|---|---|---|
| world | `build_model(world, cam)` | Go2 scene + gyro and accelerometer at the `imu` site + collidable boxes, cylinders and module 12 terrain boxes in geom group 0 (the depth rays see group 0 only) + a `depth_cam` site |
| sensors | `Proprioception` | module 06's `Inertial` applied one sample at a time (bias random walk carried between calls), IMU = mean of the two physics steps since the last tick, 14-bit encoders with a 2 ms backward difference, foot normal force + 3 N noise through a 12 / 3 N hysteresis and a 60 ms settling delay; the pairing is module 11's: IMU up to $k-1$, kinematics at $k$ |
| estimator bridge | `Bridge`, `EstimatedState` | runs the InEKF (or QEKF) and fills the three fields module 09 reads: `qpos` = [p, quat, q_enc], `qvel` = [v (world), ω (body), dq_enc]; height from the feet (eq. above), held through the gaps when no foot is accepted; `kind='truth'` is the oracle for the comparison runs only |
| stand before the start | joint PD on the encoders (`KP_STAND`, `KD_STAND`) | needs no base state; the gyro is averaged over its last second; the filter starts at the mission's known start pose with that bias and its $N/\sqrt T$ prior |
| navigator | `Navigator` | module 14's costmap, A* and DWA at 10 Hz on the estimated pose, its back-up recovery and replanning when stuck, plus `escape` (eq. above); the outer ring of the grid is occupied, because DWA's lookup treats everything beyond the grid as an obstacle |
| mission | `run_mission` | the loop of `sim.run` written out, so that sensors, filter, navigator and controller run in the right order; ground truth is logged for scoring only; stops on arrival (+1 s), a fall (base below 0.12 m or tilt over 50°), a body, hip or thigh contact with an obstacle, a controller fault (module 08's QP without a feasible start), or $t_\text{max}$ |
| perception | `Perception` | every 0.2 s a depth image (module 12 `scan`, rays from the true camera pose: that is the sensor) is interpreted at the *estimated* pose with the filter's covariance (`measure`, `aggregate`, `fuse`); every 1 s `features`, `traversability` with `CRIT15`, the step seen in part (3 × 3 range), lethal cells and the extra cost go to `Navigator.set_grid` and A* replans |

Design choices and why:

- The controller is reused untouched. Module 09 reads only `qpos`, `qvel` and `time`, so a small object with those three fields
  is enough to put the estimate in the loop. The same object drives module 10's MPC without a change.
- The pose the navigator uses comes from the same `EstimatedState` the controller sees, never from a second copy. My first
  oracle run walked a 2 m wide loop around a box it should have passed by 30 cm; the pose's yaw came from a filter object
  that the oracle path never stepped, so it stayed at the start heading. One source of truth for the pose removes that class
  of bug.
- Body height comes from the feet. Run with the filter's $z$ instead, the A-to-B mission ends with the base
  -16 mm lower than it started (`height_filter_true_z_change_mm`), and the fed value has
  drifted 29 mm from the truth (`height_filter_drift_mm`).
- Contacts come from the force sensor, not the gait clock, because a stumble on a block is exactly when the two disagree.
- The perceptive map uses the filter's world $z$, not the feet height: on the block field the feet are not at height zero, and
  the map must describe the ground, not the robot's stance.

## Experiment

```bash
DISPLAY=:0 MUJOCO_GL=glfw .venv-modules/bin/python modules/m15_navigation/validate.py      # about 20 min, writes results.json, figures/, media/
DISPLAY=:0 MUJOCO_GL=glfw .venv-modules/bin/python modules/m15_navigation/validate.py --cache runs.pkl   # same run, and keeps the physics runs in runs.pkl
DISPLAY=:0 MUJOCO_GL=glfw .venv-modules/bin/python modules/m15_navigation/validate.py --cache runs.pkl   # again with the file present: post-processing, figures and videos only, no simulation
.venv-modules/bin/python modules/m15_navigation/validate.py --no-media --cache runs.pkl                  # the quickest re-check of the tables from kept runs
.venv-modules/bin/python modules/m15_navigation/validate.py --spread       # 12 s: oracle box mission only, adds the spread of unicycle_lag_model_gain
.venv-modules/bin/python -m pytest -q modules/m15_navigation
```

Physics step 2 ms, controller and filter 250 Hz, navigator 10 Hz, depth images 5 Hz (80 × 60 pixels, module 12's camera),
map and A* replanning 1 Hz. Every mission: place the robot at the start, 1.5 s of joint PD (gyro averaged over the last
1 s), then the trot and the filter start. Sensor noise seed 1 for single runs, seed 1 + i for trial i; start-goal pairs from
`numpy.random.default_rng(15)`: free cells with at least 0.6 m clearance, inside the walls, 4 to 8 m apart, connected on the
costmap, random start heading. Arena: walls, four boxes and two pillars of `src/go2_nav_sim/scripts/make_arena.py`, all
collidable; the navigator's prior map is `arena.yaml` (5 cm), read with module 14's `read_map`.

Timing. The three levels took 112 s, 479 s and 325 s of wall time (`*_wall_s`) in one process on a shared 32-core machine.
`validate.py` samples the 1-minute load average every 10 s while each level runs (`*_load_avg_1min`): median 7.0
(range 5.3 to 9.0) during the fundamental level, 21.6 (5.4 to 39.8) during the intermediate and 33.3 (12.5 to 44.2) during
the advanced. The run this one replaced logged a single value at the end, 94.5, and its fundamental level took 361 s, three
times as long: read every wall-clock number below with the load next to it. One control tick (sensors, filter and module 09)
took a median 3.6 ms of wall time against its 4 ms of simulated time (`trials_ctrl_ms_median`), so the loop runs at about
real time and would need a compiled implementation to leave margin on a robot.

The navigator's 100 ms period is the budget that matters for the planner. On flat ground a decision (DWA and, when stuck,
A*) took 9.6 ms at the 95th percentile (`trials_nav_ms_p95`). In the perceptive run the 1 Hz map, cost and A* update runs
inside the navigator tick that falls due, so that tick is long: the update took a median 63 ms and 250 ms at the
95th percentile over its 21 calls (`percept_plan_ms`), and the navigator ticks took 7.3 ms median, 71 ms at p95 and
291 ms at most, with 3.5 % of the 201 ticks over the 100 ms period (`percept_nav_ms`). In the simulation this costs nothing,
because physics waits for the navigator. On a robot the walking controller would keep executing the last command for up to
three periods; at 0.5 m/s that is 15 cm of travel on a stale decision, twice the 7 cm margin. The run this one replaced, at
a higher load, measured 186 ms for the update at p95 and 110.6 ms for the navigator tick at p95: the long ticks move with the
machine's load, the short ones barely.

## Validation

Thresholds are in `validate.ACCEPT` and were written before the first full run, after prototype runs of the same experiments
during development (the prototype logs were not kept; numbers from them in this README are marked as such). No threshold
changed afterwards. The recorded `results.json` comes from one full run of the final `validate.py` (all three levels in one
process, 917 s for the three levels); its physics logs were cached, and the post-processing, figures and the two
diagnostics added after that run (the detour analysis and the timing breakdown in Experiment) were recomputed from the same logs
with `--cache`. The videos are from the same run. Recorded: 27 of 31 checks pass.

An earlier version of this file was a hybrid: fundamental and intermediate levels from one run, the advanced level from a
later `--redo advanced` run after the grid edge became a wall in `Navigator.set_grid`. I claimed the grid-edge change could
not alter the earlier levels because their paths stayed more than 1 m from the edge. That was wrong. The box mission's grid
is $(-1, 5) \times (-2, 2)$ m and its true paths come within 0.98 m of the edge, inside the 0.75 m inflation radius plus
half the footprint, so the new wall changed its costmap: the oracle box run's final error went from 13.74 to 13.63 cm and its
path from 4.129 to 4.130 m (`box_oracle`), and with them `unicycle_lag_model_gain`. An independent rerun found every
other key reproduced to the last digit, and so did every value I compared. The `--redo` option is gone from
`validate.py`, so a recorded result is always one run of one version of the code.

### Fundamental

| Check | Measured | Acceptance | Status | Source |
|---|---|---|---|---|
| yaw-rate step, effective lag $t_d + \tau$ | 25 ms | ≤ 300 ms | pass | `fopdt_yaw_lag_s` |
| forward-speed step, effective lag | 117 ms | ≤ 500 ms | pass | `fopdt_v_lag_s` |
| yaw-rate gain $k$ | 1.0000 | 0.9 to 1.1 | pass | `fopdt_yaw_gain` |
| speed gain $k$ | 1.0052 | 0.9 to 1.1 | pass | `fopdt_v_gain` |
| yaw fit residual, rms | 0.0087 rad | ≤ 0.02 rad | pass | `fopdt_yaw_fit_rms_rad` |
| 1 s prediction error, plain unicycle over unicycle with the fitted per-channel lags, medians | 1.20 (1.03 / 0.86 cm); spread over the windows 0.87 to 1.31 (5th to 95th percentile, block bootstrap) | ≥ 1.2 | pass by 0.0006, inside its own spread | `unicycle_lag_model_gain`, `unicycle_lag_model_gain_boot_p05`, `_p95` |
| gyro bias error, average from t = 0 over average after the drop, median of 8 seeds | 5.8 | ≥ 2 | pass | `bias_static_err_ratio` |
| gyro bias error after the drop, median norm | 1.07 mrad/s | ≤ 1.0 mrad/s | **missed** | `bias_static_err_settled_rad_s` |
| height from the feet: change of (true − fed) over the A-to-B run | 0.27 mm | ≤ 5 mm | pass | `height_feet_drift_mm` |
| box mission, oracle and InEKF true paths, largest distance between them | 5.1 cm | ≤ 10 cm | pass | `oracle_vs_est_box_dev_max_m` |
| A to B (11 m), InEKF in the loop, arrived | 1 | 1 | pass | `ab_reached_est` |
| A to B, estimate error at the end | 4.2 cm | ≤ 10 cm | pass | `ab_est_err_end_m` |
| A to B, estimate error without / with the static gyro average | 1.84 | ≥ 1.5 | pass | `ab_nobias_est_err_ratio` |

![Step responses of the trot with the fitted first-order-plus-dead-time model](figures/step_response.png)

The two fits in `figures/step_response.png` sit on the measured curves; the inset shows the 24 ms the yaw waits before it moves.
A healthy fit looks like this: residual at the millimetre level (1.5 mm for the distance), gain within
a percent of one, the measured curve parallel to the ideal ramp after the transient. A gain well below one would mean the
controller does not reach the commanded speed (module 09's anti-windup clip does this above 0.8 m/s), and the planner's
unicycle would overestimate progress at every step.

![How far the walking robot is from the planner's unicycle](figures/unicycle_error.png)

The unicycle that DWA assumes is wrong by 1.03 cm (median) and 1.86 cm (p95) after one second of the commands the robot
really received, over the 106 complete one-second windows of the oracle box mission (`unicycle_err_1s_median_m`,
`unicycle_err_1s_p95_m`, `unicycle_n_windows`). Behind the two fitted lags (speed: 34 ms dead time, 82 ms time constant;
yaw rate: 24 ms, 1 ms) the median drops to 0.86 cm and the p95 to 1.79 cm, a gain of 1.2006 against the 1.2 written before
the run. It passes by 0.0006, which is no margin at all, so I checked how much the number depends on choices that the
theory does not fix. Each row is the same navigator log played through a different rollout. The fourth and the last row
are in `results.json`; the others come from a short script I ran on this run's cached logs, which is not kept in the
repository:

| Rollout | Lagged median (cm) | Gain |
|---|---|---|
| yaw-rate lag on both channels, Euler step, lag settled on the last command at each window start (the first recorded version) | 0.91 | 1.137 |
| per-channel lags, Euler step, settled start | 0.84 | 1.222 |
| per-channel lags, exact step, settled start | 0.85 | 1.217 |
| yaw-rate lag on both channels, exact step, lag run over the whole command history (`unicycle_lag_model_gain_yaw_lag_both`) | 0.90 | 1.144 |
| speed lag only, yaw unlagged, exact step, whole history | 0.83 | 1.243 |
| per-channel lags, exact step, whole history (recorded) | 0.86 | 1.201 |

Three readings. The speed lag is what helps: put the yaw lag on both channels and the gain falls to 1.14, put the speed lag
alone and it rises to 1.24. The yaw lag is too short to matter (25 ms of a 1 s window) and the fit's 1 ms time constant is
at its bound, so modelling it adds noise rather than information. And the honest verdict on the criterion: the
recorded rollout is the most faithful of the six (its lag state at each window start is the model's own, not a guess), and
it sits on the threshold; reasonable variants span 1.14 to 1.24. I count it as a pass because that is what the criterion
written beforehand says, and I would not build anything on the difference between 1.20 and 1.2. With a shorter or longer
horizon the gain moves the way the theory predicts (sway is a bounded oscillation, while a longer window holds more speed
changes, each leaving its along-track offset): 1.15 at 0.5 s and 1.26 at 2 s (same script). The practical reading is unchanged: the walking robot
departs from the unicycle by about 1 cm over the first second, mostly sway, and the 2 cm lookup pad module 14 added to its
margin covers it.

The six rollouts vary the model. The spread from the sample alone is a separate question: the 106 windows come from one
10.6 s mission, a window starts every 0.1 s and lasts 1 s, so ten neighbouring windows share most of their commands and are
not independent draws. A moving-block bootstrap respects that. With $e_u$ and $e_\ell$ the plain and lagged errors of the
$n$ = 106 windows, and blocks of $\ell$ = 10 consecutive windows (one window length),

$$
\hat g = \frac{\operatorname{med}(e_u)}{\operatorname{med}(e_\ell)}, \qquad
\hat g^{*(b)} = \frac{\operatorname{med}\big(e_u[I^{(b)}]\big)}{\operatorname{med}\big(e_\ell[I^{(b)}]\big)}, \qquad
I^{(b)} = \bigcup_{j=1}^{\lceil n/\ell \rceil} \{s_j, s_j + 1, \dots, s_j + \ell - 1\}, \quad s_j \sim \mathcal{U}\{0, \dots, n - \ell\},
$$

with the same index set $I^{(b)}$ (cut to $n$ entries) for both errors, so each draw stays paired, and percentiles of
$\hat g^{*}$ over 4000 draws (`gain_spread` in `validate.py`, seed 0). I ran it with

```bash
.venv-modules/bin/python modules/m15_navigation/validate.py --spread   # 12 s: step response and oracle box mission only
```

which reruns only the step response and the oracle box mission, stops unless all seven recorded `unicycle_*` keys come out
equal (they did, to the last digit), and adds the new keys to `results.json` without touching the old ones. The 5th to
95th percentile of the gain is 0.87 to 1.31, the bootstrap median 1.05, and 86 % of the draws fall below 1.2
(`unicycle_lag_model_gain_boot_p05`, `_p50`, `_p95`, `_frac_below_1.2`). Paired window by window, the lagged rollout is
the closer one in 56 % of the windows and the median per-window ratio is 1.04 (`unicycle_lag_better_frac`,
`unicycle_lag_gain_per_window_median`).

The recorded 1.20 sits high in its own spread because the plain unicycle's errors have a gap at their median: sorted, the
52nd and 53rd of the 106 are 0.93 and 1.02 cm (a probe I ran on the same windows, not kept), and the median is the mean of
the 53rd and 54th. A resample that shifts the median down by one window moves the numerator by 5.3 % ((0.93 + 1.02)/2
against 1.03 cm), and by two windows about 10 %. A ratio of two medians is fragile when either sample has a gap at its middle; a paired statistic (the per-window ratio, or the fraction
of windows the model wins) is the steadier one to register next time. What the check can support: the speed lag helps on
average, by an amount one mission does not resolve, and the planner contract does not hang on it, since the 2 cm pad
covers the 1 cm departure either way.

![Gyro bias averaged at rest, and yaw error on A to B with and without it](figures/gyro_bias.png)

Averaging from the moment the robot is placed on the ground gives a median bias error of
6.26 mrad/s over 8 seeds; starting the average 0.5 s later gives
1.07 mrad/s (`bias_static_err_from0_median`, `bias_static_err_settled_rad_s`). The true
mean angular rate over the same windows is 6.29 and
1.11 mrad/s (`bias_static_true_wbar_*`): the error is the motion leakage
$\bar\omega$ of the theory, not noise (the white-noise floor is 0.17 mrad/s). In a
prototype run I averaged from t = 0 and got a pitch-axis bias of the wrong sign (−3.5 mrad/s against a true +4.1); the robot
then tilted up to 21° during the first box mission and touched the box. On the A-to-B mission, without the static average
the yaw error follows $b_z t$ for 11 s, then the filter, which can see part of $b_z$ while the robot turns, overcorrects to
-1.26° at the end; with it the yaw error stays at -0.38°
(`ab_no_bias_yaw_err_end_deg`, `ab_hero_yaw_err_end_deg`). The estimate error at the end is
7.7 cm against 4.2 cm.

![Base height with the controller fed the height from the feet and the filter's z](figures/height_source.png)

Fed the height from the feet, the controller holds the true base at a constant offset of -0.7 mm from
what it is told (`height_feet_offset_mm`, the deeper sinking of two feet in a trot), with 0.27 mm of
drift over 25 s. Fed the filter's $z$, the true base sinks while the fed value rises (`height_filter_*`, above). In the first
full run the bridge fell back to the filter's $z$ whenever no foot was accepted, which in a trot happens for about 60 ms
after every touchdown (the settling delay): the fed height jumped up to 61 mm away from
the truth twice per gait cycle (`height_gap_filter_fed_err_max_mm`, the variant kept in `validate.py`), against
5 mm with the offset held (`height_hero_fed_err_max_mm`). The true height barely showed it,
because the 50 ms spikes are faster than the 12 rad/s height loop; a slower plot would have hidden the bug completely. Look at
the fed signal at the control rate, not only at the robot.

### Intermediate

| Check | Measured | Acceptance | Status | Source |
|---|---|---|---|---|
| success rate, InEKF in the loop, 10 pairs | 1.00 | ≥ 0.9 | pass | `trials_success_rate` |
| true final distance to the goal, max | 15.5 cm | ≤ 30 cm | pass | `trials_final_err_true_max_m` |
| estimate error at the end / true path length, max | 1.43 % | ≤ 2 % | pass | `trials_est_drift_pct_max` |
| true clearance (MuJoCo geom distance), min over all runs | 12.1 cm | ≥ 5 cm | pass | `trials_min_clear_m` |
| time to goal, InEKF over oracle, max | 1.085 | ≤ 1.25 | pass | `trials_time_over_oracle_max` |
| true path length over the first A* path, median | 1.004 | ≤ 1.25 | pass | `trials_path_over_astar_median` |
| navigator decision time, p95 | 9.6 ms | ≤ 100 ms | pass | `trials_nav_ms_p95` |
| A to B with module 10's MPC as the controller, arrived | 1 | 1 | pass | `mpc_ab_reached` |

Per trial (`results.json` key `trials`):

| trial | start (x, y, yaw) | goal | A* length (m) | time InEKF / oracle (s) | path (m) | final error InEKF / oracle (cm) | estimate error (cm) | min clearance (cm) |
|---|---|---|---|---|---|---|---|---|
| 0 | (4.83, -3.52, 1.98) | (2.88, 1.28) | 5.61 | 13.2 / 12.8 | 5.28 | 10.6 / 13.5 | 3.2 | 50.4 |
| 1 | (-0.47, -2.72, -2.22) | (1.38, 2.53) | 6.47 | 21.5 / 21.4 | 9.37 | 10.8 / 13.3 | 3.3 | 37.6 |
| 2 | (5.18, -1.97, -0.97) | (3.12, 2.53) | 5.35 | 15.5 / 14.8 | 5.65 | 11.0 / 13.3 | 2.4 | 12.1 |
| 3 | (2.93, -1.27, 2.99) | (-0.32, 1.12) | 6.24 | 14.1 / 13.9 | 5.67 | 15.5 / 13.2 | 2.1 | 31.7 |
| 4 | (-3.42, 3.08, 2.16) | (3.73, 0.03) | 8.41 | 20.6 / 20.2 | 8.87 | 11.1 / 13.4 | 3.1 | 33.7 |
| 5 | (-4.28, 2.97, 2.77) | (1.12, 4.12) | 6.04 | 16.1 / 15.4 | 6.48 | 10.2 / 13.2 | 4.4 | 23.0 |
| 6 | (4.83, 1.23, -0.69) | (4.53, -4.03) | 5.37 | 14.1 / 13.0 | 5.35 | 11.1 / 13.2 | 3.2 | 64.4 |
| 7 | (-0.62, -0.07, 0.22) | (-3.22, 3.53) | 5.50 | 13.8 / 13.6 | 5.55 | 8.1 / 13.4 | 7.9 | 48.0 |
| 8 | (2.58, 1.28, -1.06) | (4.93, -4.08) | 6.32 | 14.7 / 14.3 | 6.03 | 10.4 / 13.7 | 3.6 | 58.7 |
| 9 | (-4.62, 3.22, 2.94) | (-0.17, -3.27) | 9.41 | 21.6 / 21.3 | 9.38 | 9.6 / 13.2 | 8.2 | 39.3 |

Over the 10 missions: median time 15.1 s, median path 5.85 m, median speed
0.402 m/s against the navigator's 0.5 m/s cap, median true final error
10.7 cm, median estimate error at the end 3.3 cm. The
oracle runs succeeded at 1.0 and kept at least 9.1 cm.

The median path ratio of 1.004 hides one run. Trial 1 walked 9.37 m against a 6.47 m first A* path, a ratio of 1.45, above
the 1.25 that the median is held to; its oracle run walked 9.45 m, so the estimator is not the cause. Failure analysis
("Trial 1: a turn walked as a wide arc") gives the measured cause. A per-run maximum would have caught it; the criterion
written before the run asks for the median, and I left it as it was.

![Ten missions in the arena with the estimate in the loop](figures/arena_trials.png)

![Per-trial final error, time and true clearance](figures/trial_metrics.png)

[Video: A to B in the arena with the plan (amber), true trail (grey) and estimated trail (blue)](media/arena_a_to_b.mp4)

![Still of the A-to-B mission](media/arena_a_to_b.png)

How to read the final errors. The oracle runs end 13 to 14 cm from the goal every time: the 15 cm tolerance, less the
centimetre or two the robot creeps on while it trots in place after the stop. That is the planner's own stopping error. The InEKF runs scatter around it, from
8.1 to 15.5 cm, and the scatter is the estimate
error (purple bars): when the estimate is wrong in the direction of the goal the robot stops short, when it is wrong the other
way it stops closer. That is the triangle inequality of the theory, measured. The time ratio over the oracle stays at or below
1.08: estimation error costs almost nothing in time on these distances.

![Position drift of the InEKF in the loop against distance walked](figures/drift_vs_distance.png)

The drift plot is the one to watch when something changes in the estimator. Healthy: curves near or under the 1 % line after the
first metre, slowly rising; the worst trial ends at 1.43 % (`trials_est_drift_pct_max`). Each curve starts at about 2 cm because the robot slides about 2 cm while it settles after being
placed (the base ends at x = −0.022 m after the stand on the box mission, `box` logs), and the filter starts at the nominal
start pose: the known start is known only to the accuracy of the placement. A curve that bends upward like a
parabola is a yaw-bias problem ($\tfrac12 v b t^2$); a straight steep line is a velocity scale error (module 11's rolling
radius); a jump is a slip or a false contact.

With module 10's MPC in place of module 09's force QP, the A-to-B mission arrives in 24.8 s with a true final
error of 17.5 cm and an estimate error of 4.3 cm (`mpc_ab`), against
25.1 s, 14.7 cm and 4.2 cm with module 09
(`ab_hero`). Swapping the controller needed no change to the loop. One run each, so the 3 cm difference in final error is
not a finding about the controllers; I did not repeat it over seeds.

### Advanced

| Check | Measured | Acceptance | Status | Source |
|---|---|---|---|---|
| blind trot crosses module 12's block field | 1 | 1 | pass | `cap_blocks_crossed` |
| first single-step height the blind trot fails | 4 cm | 5 to 12 cm | **missed** | `cap_step_first_fail_m` |
| blind run straight across the course arrives | 0 | 0 (failure case) | pass | `blind_course_reached` |
| perceptive run arrives | 1 | 1 | pass | `percept_reached` |
| perceptive run, fraction of the true path on stairs or the box | 0.000 | 0 | pass | `percept_stairs_obstacle_frac` |
| perceptive run, true final distance to the goal | 11.4 cm | ≤ 30 cm | pass | `percept_final_err_true_m` |
| elevation map against the true height, cells of constant true height, rms | 5.15 cm | ≤ 2 cm | **missed** | `percept_map_rms_m` |
| map, cost and A* replan, p95 | 250 ms (249.95) | ≤ 250 ms | pass (margin 0.05 ms, load-dependent) | `percept_plan_ms_p95` |
| perceptive run without the escape recovery arrives | 1 | 0 (failure case) | **missed** | `noescape_reached` |
| every video under 6 MB | 1 | 1 | pass | `media_under_6MB` |

![What the blind trot can cross](figures/capability.png)

Seed 1 of the three (`cap_*[0]`): tilt (left) and true base height (right) against base x for each case. The shaded bands
are the terrain under the base: the block field at x = 1.4 to 2.4 m on the left, the top of the single step at x = 1.5 to
3.5 m on the right. A healthy crossing keeps the tilt under about 10° and the height steps up by the step height and stays
there (6 cm, orange). A failure shows as a tilt spike to 30° or more within a few centimetres of the edge (4 cm and 10 cm),
or as a run that stops at x ≈ 1.39 m with a moderate tilt (8 cm, a controller fault, not a fall).

The capability test, three seeds per case (`cap_success_frac`, `cap_*`): the block field was crossed by all three, with peak
tilt 9.9°, 9.4° and 9.2°. Single
steps: 4 cm climbed by 0.33 of the seeds (two falls at x ≈ 1.65 m, tilt
36° and 43°), 6 cm by 1.00,
8 cm by 0.33 (two controller faults at x ≈ 1.39 m, the front feet at the riser: module 08's
QP lost its feasible start because the gravity torques alone exceeded the joint limits) and 10 cm by
0.00. The outcome is not monotonic in the height: the 6 cm ledge is safer than the 4 cm one for
this controller, which says the failure depends on where the feet meet the edge, not on the height alone. The check
`cap_step_first_fail_m` (first height most seeds fail) is 4 cm and misses its 5 to 12 cm band.
In the one-seed prototype of this test the block field cost a 42° tilt that recovered; with three seeds and the final bridge
none exceeded 10°.

![The perceptive run: the map it built, the routes it chose, and the blind run](figures/course.png)

[Video: perceptive run with the current A* plan (amber), lethal cells (red), true trail (grey) and estimated trail (blue)](media/course_perceptive.mp4)

![Still of the perceptive run](media/course_perceptive.png)

The perceptive run (seed 1) reaches the goal in 19.0 s over 7.99 m (`percept_time_s`,
`percept_path_len_m`). Its first plan is the straight line, because everything is unknown and unknown is cheap. As the block
field comes into view the plan bends south; when the stairs appear they turn lethal and the plan goes round the course at
y ≈ −1.7 m. 0.8 % of the true base path lies on the block field (`percept_rough_frac`), none on the
stairs or the box. Seeds 1 to 3 of the same run: 2 of 3 arrive (`percept_seeds_reached`); seed 2
fell at the corner of the block field (Failure analysis). It used the escape recovery
once (`percept_course.n_escape`). The smallest distance between any robot geom and the box,
stairs or platform was 49.1 cm (`percept_min_clear_course_m`). A depth image took 3.3 ms to fuse
(median of 101, `percept_scan_ms_median`). The replan time passes its 250 ms criterion by 0.05 ms in this run and passed
it at 186 ms in the run this one replaced, at a different load; it is a timing on a shared machine, not a property of the
algorithm, and Experiment (timing) says what it would mean on a robot.

![Elevation map error against the true terrain](figures/map_error.png)

Left: map height minus true height for all 7007 scored cells (`percept_map_cells_scored`), over the full range, log scale.
Right: the mean error of the floor cells per metre of x (`percept_map_floor_err_by_x_m`). What to see: the errors run from
−30.5 cm to +17.2 cm, 55 % of the cells lie outside the ±2 cm criterion lines and 24 % are above +6 cm; the second peak near
+10 cm is the floor at x > 5 m, which the camera saw last and the filter's drifting $z$ drew highest (right panel, rising
from −0.7 cm at x = 0 to 1 m to +7.5 cm at 6 to 7 m). A map built from true poses would show one narrow peak at zero (module 12:
0.28 mm rms). An earlier version of this histogram was cut at ±6 cm and hid that quarter of the cells, which is exactly the
drift the next section is about.

## Failure analysis

### Blind run: into the block field nose first

[Video: the blind run](media/course_blind.mp4)

![Still of the blind run at its end](media/course_blind.png)

With an empty map the navigator drives straight at the goal. The robot reached x = 1.44 m, inside the
block field, pitched forward to 32° within its last second and touched a block with the trunk's
front collision sphere (`blind_collide_geoms`, geom 214 of the base). The capability test crossed the same field from a start
0.3 m further on; where the feet land relative to the block edges decides between a stumble and a crossing, and a blind
planner cannot know which it will get. This failure is the reason the advanced level exists.

### Map height: the filter's z leaks into the map

The map misses its 2 cm rms criterion: 5.15 cm with a mean of 2.50 cm
(`percept_map_rms_m`, `percept_map_bias_m`). Split by region (`percept_map_err_by_region`): flat ground
5.3 cm rms (mean 3.3 cm), block field
1.8 cm, stairs 5.6 cm. The floor error
by x (`percept_map_floor_err_by_x_m`, mean over floor cells per metre of x) goes from
-0.7 cm at x ∈ [0, 1) to 5.5 cm at [5, 6) and
7.5 cm at [6, 7): the floor seen later is drawn higher. The filter's world $z$ ends
11.7 cm above the truth (`percept_filter_z_err_end_m`), rising at
6.3 mm/s (`percept_filter_z_rate_mm_s`).

This is not specific to the course. In every flat-ground mission the InEKF's world $z$ rose against the truth: median
5.3 mm/s over the 10 trials, up to 14 cm in one
mission, 3.1 mm/s on A to B (`trials_filter_z_rate_mm_s_median`,
`trials_filter_z_change_max_m`, `ab_hero_filter_z_rate_mm_s`). The controller never saw it, because it is fed the height from
the feet. My hypothesis for the cause: MuJoCo's soft foot keeps sinking after touchdown (module 11 measured the sphere centre
at 16.4 mm at touchdown and 8.6 mm later in stance, `rebound_td_z_mm`, `rebound_lo_z_mm` in module 11's `results.json`), the
filter anchors each new contact 60 ms after touchdown while the foot is still sinking, and a contact model that says "this
point does not move" reads the continuing sink as the body rising. Every step adds a little, always upward. The experiment
that would refute it: anchor at the end of stance instead (or raise the contact noise to the sink rate) and see whether the
rate drops towards zero. On the block field the rate was -1.7 mm/s
(`cap_blocks_filter_z_rate_mm_s`, seed 1), a different sign, which tells me the stance surface matters and that I have not
proved the mechanism.

Module 12 built its map from true poses and got 0.28 mm on constant cells; the difference is this module's estimate. The
planner did not suffer, because slope, roughness and step are differences within 35 cm and the drift is a few millimetres per
second. A longer mission, or a return to a place mapped minutes earlier, would see a false step at the seam. The fix is not in
the map: something has to observe $z$, as a LiDAR or camera does in a SLAM system (module 13), or the map has to be kept
robot-centric with its variance grown as the robot moves (Fankhauser et al. 2018), which this module does not implement.

### Seed 2 fell at the corner of the block field

The perceptive run with sensor seed 2 fell at x ≈ 1.32 m, y ≈ −0.71 m, 5.04 m from the
goal (`percept_s2_course`): the base was on flat ground 8 cm before the block field and tilted to 43° within its last 0.15 s.
The planner scores a path by the cost of the cell under the base centre, inflated only around lethal cells. Block cells are
expensive, not lethal, so a path may pass 10 cm from them, and a trotting Go2 puts its feet 0.19 m ahead of and 0.14 m beside
its base. The traversability cost has to be taken over the footprint, or rough cells inflated like lethal ones; this module
does neither, and one seed in three paid for it.

### Trial 1: a turn walked as a wide arc

![Trial 1 against its first A* plan](figures/detour.png)

Trial 1 of the arena walked 9.37 m to reach a goal whose first A* path was 6.47 m long (ratio 1.45). The oracle run of the
same pair walked 9.45 m, so the estimator is not the cause; the planner and controller are. The figure shows where the
distance went: the robot starts at (−0.47, −2.72) m facing −2.22 rad, almost straight away from the plan, which leaves
north-east. It needs a 160° clockwise turn (`detour_start_turn_deg`) and it walks that turn as an arc of radius 1.35 m to
the west, round the pallet at x = −2.25 to −0.75 m, y = −1.9 to −1.1 m, before it meets the plan again near (−0.1, 1.6) m.

The arc is predictable from the commands. A unicycle at constant $(v, \omega)$ moves on a circle of radius $|R|$, $R = v/\omega$.
Starting at the origin with heading $\psi_0$,

$$
x(t) = R\bigl(\sin(\psi_0 + \omega t) - \sin\psi_0\bigr), \qquad y(t) = -R\bigl(\cos(\psi_0 + \omega t) - \cos\psi_0\bigr),
$$

and after the heading has changed by $\Delta\psi = \omega t$ (signed: negative for a clockwise turn), squaring and adding
the two components gives $R^2\bigl(2 - 2\cos\Delta\psi\bigr)$, so the displacement is

$$
\lVert (x, y) \rVert = |R|\sqrt{2 - 2\cos\Delta\psi} = 2|R|\,\Bigl|\sin\frac{\Delta\psi}{2}\Bigr|,
\qquad \text{in the direction } \psi_0 + \frac{\Delta\psi}{2},
$$

the chord of the arc, after an arc length $|R\,\Delta\psi|$. In trial 1 the oracle run took 8.4 s to bring its heading within
30° of the carrot; over that time the commands averaged $v$ = 0.47 m/s and $|\omega|$ = 0.35 rad/s, so $R$ = 1.35 m, and the
heading turned $\Delta\psi$ = −2.94 rad (`detour_turn` stores the magnitude). The chord is
$2 \times 1.35 \times \sin(1.47) = 2.69$ m, pointing at
$\psi_0 + \Delta\psi/2 = -3.69$ rad, which is 76° away from the plan's direction (1.27 rad): the robot ends the turn about
2.6 m to the side of its plan, after 4.0 m of walking. The largest measured distance between the true path and the plan was
2.84 m. Turned on the spot instead, the same 2.94 rad at the DWA's 1 rad/s limit costs about 3 s and no distance.

Why the arc is so wide. Two terms of module 14's DWA score decide it. Its speed term ($0.6\,v/v_\text{max}$) pays for
walking fast in any direction: with the acceleration window opened so that any command is reachable, the best command at
the start pose is $(v, \omega)$ = (0.5 m/s, −0.8 rad/s); with the speed term set to zero it is (−0.15, −0.2), a slow reverse
turn (`dwa_open_window_*`). So the planner never stops to turn. Then the pallet: a clockwise turn from a south-west heading swings the robot
north, towards it. From 2 s on, the tightest arc at 0.5 m/s whose 2 s rollout keeps the margin is 0.5 to 0.8 rad/s
(`tightest_arc_at_v_max`), and arcs close to that limit score low on the clearance term, which saturates only at 0.6 m. The
one-second means of the commanded yaw rate settle at 0.22 to 0.41 rad/s. In the other trials with large start turns (2, 4
and 5: 175°, 124° and 147°) the commanded yaw rate averaged 0.71 to 0.80 rad/s over the turn, the arcs had radii of 0.41 to
0.64 m, and the paths stayed within 0.9 m of the plan (`trials_detour`; the radii from the same short script on the cached
logs). I did not check which terms limited those turns.

The test of this explanation is in `results.json`: the oracle run of the same pair with the start heading turned to face
the first carrot walks 5.97 m in 14.3 s against 9.45 m in 21.4 s (`detour_aligned_oracle`). The fix I would try next is a
rotate-in-place stage ahead of the DWA when the heading error to the carrot exceeds about 60°, as Nav2's rotation shim
controller does; the experiment that would refute it is trial 1 with that stage, which should walk about 6 m. I have not run
it. The cost moves rather than disappears: the ROS 2 study in `projects/p12_tune-nav2` found that its controller's turn on
the spot was where its runs lost their time. The general lesson for the loop: a local planner scored on speed will trade
heading for distance whenever the two disagree, and a start pose, a goal behind the robot or a replan that reverses the
route all create that disagreement.

### Four runs of the advanced level, and what each one taught

| Run | What happened | Cause | Change |
|---|---|---|---|
| 1 | arrived; the run without `escape` sat beside the platform at (3.86, −1.64) m with 139 inadmissible decisions | the platform's side entered the 7 cm margin as the camera saw it; module 14's straight reverse was blocked | `escape` (Theory) |
| 2 | trunk touched the side of the third stair (geom `terrain203`) at (3.29, −1.35) m | the platform top is never seen, so the side face never fills a 7 × 7 window and stays unknown and cheap; A* routed into it | the step seen in part (Theory) |
| 3 | arrived, with 79 escape decisions; without `escape` stuck at (3.50, −2.33) m, 197 inadmissible decisions | the path ran along the edge of the 5 m wide map: DWA treats beyond-the-grid as an obstacle, A* did not | grid edge as a wall in `Navigator.set_grid` |
| 4 | seed 1 arrives with 1 escape decision; without `escape` it also arrives | the margin trap of runs 1 and 3 no longer occurs on this course | `noescape_reached` is now a miss |

The numbers for runs 1 to 3 come from those runs' console output, which is not kept in the repository. The recorded
`results.json` is a later full run of all three levels on the final code; the advanced-level values I compared with run
4 (the perceptive run's summary, the map error by region and by x, the capability outcomes) were the same to the last digit,
and only the timings differed. The pattern is the lesson: three of the four failures were inconsistencies between two layers that each
looked right alone (what the local planner can check against what the global planner assumes, what the camera can see against
what the features need). `escape` stays in the code because the margin trap is real when a map grows;
`test_escape_moves_away_from_a_wall` builds that case directly. With the planner consistent, run 4 no longer shows it, and
the failure-case row misses.

### The blind trot and ledges

The 4 cm ledge failed in two of three seeds while the 6 cm one never did. I did not find the cause in this module. The next
experiment is to log, for every swing, where the foot meets the ledge relative to its edge and the swing phase at that moment,
over ten or more seeds per height: if the falls cluster where the toe lands within a foot radius of the edge, the failure is
foot placement, and a 4 cm ledge needs the foothold selection of module 14 rather than a lower $\sigma_\text{crit}$. Until
then the planner's 8 cm is a number from one prototype seed, and the course happens to contain no ledge between 4 and 8 cm.

### A miss that is the experiment, not the robot, and a pass that was a modelling error

- `bias_static_err_settled_rad_s` 1.07 mrad/s (> 1.0): the true mean rate over the window is
  1.11 mrad/s, so the standing robot is still moving under joint PD 0.5 s after the
  drop. Module 06 met the same thing (`gyro_bias_mujoco_err_in_sd`, module 06). A longer stand or an average gated on a small
  gyro variance would meet it; I did not change the experiment after the run.
- `unicycle_lag_model_gain` was recorded as a miss (1.12, then 1.14 on a rerun) and this README explained it with "the lag is
  too short to matter; the sway dominates". The check was testing a different model from the one the theory derives: the
  rollout lagged both channels with the yaw-rate fit (24 ms, 1 ms), so the speed channel's 117 ms lag, the one that matters,
  was never in it, and its Euler step rang on the 1 ms time constant (Theory, the contract). With each channel behind its own
  fit the gain is 1.2006 and the check passes, by 0.0006, inside a block-bootstrap spread of 0.87 to 1.31 (Validation,
  fundamental, with the table of rollout variants and the bootstrap). The
  old explanation was half right: the sway is the larger error. It was wrong about the lag: the speed lag is worth 17 % of the
  median error, the yaw lag nothing.

### Tips, pitfalls and what to watch

- Fit integrals, not rates. The trot's yaw rate rocks by 0.12 rad/s rms at a constant command; the
  heading is smooth.
- One lag per channel, and discretise it exactly. $a = 1 - e^{-h/\tau}$ is stable for any $\tau$; $a = h/\tau$ rings when
  $h \ge \tau$, and a fit that runs into its lower bound (here 1 ms) will put $\tau$ below your step. When a check is
  meant to test a model, put a synthetic log made by that model through it first: the rollout must reproduce it exactly
  (`test_unicycle_lag_rollout_recovers_its_own_model`). That test is how I found that the first rollout also started each
  window from a guessed lag state (4.3 mm median error on a log its own model made).
- Before blaming the estimator for a long path, look at the oracle run of the same pair. Trial 1's 1.45 path ratio was the
  same with the oracle; the cause was the local planner's preference for speed over turning on the spot.
- Plot what you score over its full range first. A histogram clipped at ±6 cm hid 25 % of the map cells, the ones that
  carried the finding.
- Start the gyro average only when the robot is still. A drop onto its feet leaks milliradians per second into the bias, which
  becomes a quadratic position error later.
- Take every pose the navigator uses from the same object the controller reads. Two copies of the state diverge in ways that
  look like planner bugs.
- Control the body height from the legs, and hold the last offset through the contact gaps. Then plot the fed height at the
  control rate: a 50 ms glitch is invisible at 20 Hz.
- Separate collisions by body part. A shin brushing a block edge is normal on rough ground
  (10 such samples in the perceptive run, `percept_course.shin_contacts`); a trunk touching a block
  is a failure.
- Catch the controller's own failure. Module 08's QP raises when no force can hold the body; treat it as a fall and record it.
- Measure what the controller can cross before writing a traversability threshold. The 20 cm of module 12 would have sent
  this trot up the stairs.
- Make every layer agree on what is an obstacle: the grid edge, unknown cells, a step whose top the camera cannot see. Three
  of the four advanced-level failures here were two layers disagreeing.
- Run the oracle beside every estimated run. Without it, a 21 cm final error cannot be split into stopping error and
  estimate error.
- Render from logs after the physics, one video at a time (`flock /tmp/go2_render.lock`): the simulation then never waits for
  the GPU, and a crash in rendering never costs a run.

### What changes on a real Go2

Nothing below was measured here; each item says what I would check first.

- Latency. Here the controller reads sensors 2 ms old and acts within the same tick. A real stack adds transport and
  scheduling delay; add it to $t_d$ in the step-response model and redo the unicycle check before trusting the 7 cm margin.
- Replanning cannot share the navigator's thread. In the perceptive run the map, cost and A* update took up to 277 ms and
  pushed 3.5 % of the navigator ticks past their 100 ms period, the longest to 291 ms (`percept_plan_ms`, `percept_nav_ms`).
  The simulation waits; a robot would walk 15 cm on a stale command. Run the map and A* in their own thread or process,
  hand the navigator the newest finished path, and give the DWA a deadline: it is the DWA that keeps the robot off
  obstacles, and its tick is 9.6 ms at p95 on its own (`trials_nav_ms_p95`). Then measure the age of the path the DWA follows,
  not only how long the planner takes.
- The ground is not a plane. Height from the feet measures height above the stance feet. On a slope or stairs that is what a
  walking controller wants, but the map must not be referenced to it (this module keeps the map in the filter's frame for
  that reason, and pays with the $z$ drift).
- The $z$ drift's cause is a hypothesis about MuJoCo's soft contact. Real feet deform too, so expect a drift of some size,
  and measure it the same way: filter $z$ against an external reference over a flat walk.
- Static bias calibration needs the robot still. Gate the average on the gyro's own variance rather than on a timer, so a
  push or a settling sway restarts it.

### Where this sits in the whole robot

The loop here is complete in the sense that nothing reads the simulator, and incomplete in two ways that the measurements
point at. Position and yaw drift at about 1 % of the distance walked, which is fine for 10 m and not for 1 km: the next layer
is exteroceptive localisation, scan matching against a map (module 13, or AMCL in the ROS 2 stack), which turns the
unobservable directions into observed ones. The same missing observation of $z$ is what bent the elevation map. And the
controller is blind: the capability test, not the map, decided where the robot may go. A perceptive controller that places
feet on the map (module 14's footholds, module 10's MPC with terrain) would move the lethal step from 8 cm towards the 20 cm
module 12 assumed, and the planner's cost would then have to come from that controller's measured limits in the same way.

## References

- D. Fox, W. Burgard, S. Thrun, "The dynamic window approach to collision avoidance", IEEE Robotics & Automation Magazine
  4(1), 1997, pp. 23 to 33: the window of reachable velocities and admissible velocities, used through module 14's `dwa`;
  the escape recovery here is this module's.
- P. E. Hart, N. J. Nilsson, B. Raphael, "A formal basis for the heuristic determination of minimum cost paths", IEEE
  Transactions on Systems Science and Cybernetics 4(2), 1968, pp. 100 to 107: A*, through module 14.
- R. Hartley, M. Ghaffari, R. M. Eustice, J. W. Grizzle, "Contact-aided invariant extended Kalman filtering for robot state
  estimation", International Journal of Robotics Research 39(4), 2020 (arXiv:1904.09251): the InEKF run in the loop, through
  module 11, including its unobservable directions (position and yaw).
- M. Bloesch, M. Hutter, M. A. Hoepflinger, S. Leutenegger, C. Gehring, C. D. Remy, R. Siegwart, "State estimation for legged
  robots: consistent fusion of leg kinematics and IMU", Robotics: Science and Systems, 2012: the QEKF of module 11.
- P. Fankhauser, M. Bloesch, M. Hutter, "Probabilistic terrain mapping for mobile robots with uncertain localization", IEEE
  Robotics and Automation Letters 3(4), 2018: pose uncertainty entering the cell height variance through a Jacobian (module 12's
  `aggregate`, fed here with the filter's covariance), and the robot-centric alternative named in the failure analysis.
- M. Wermelinger, P. Fankhauser, R. Diethelm, P. Krüsi, R. Siegwart, M. Hutter, "Navigation planning for legged robots in
  challenging terrain", IEEE/RSJ IROS, 2016: traversability from slope, roughness and step against critical values (module 12);
  the critical values here are measured on this controller.
- M. Mattamala, N. Chebrolu, J. Frey, L. Freissmuth, H. Oh, B. Casseau, M. Hutter, M. Fallon, "Building forest inventories
  with autonomous legged robots: system, lessons, and challenges ahead", arXiv:2506.20315, 2025: the local planner's
  cost-to-go $w_\text{trav}(1 - s_\text{trav}) + w_\text{unkn}s_\text{unkn}$, the form of the cell cost used here (weights here
  are this module's).
- S. Macenski, F. Martín, R. White, J. Ginés Clavero, "The Marathon 2: A Navigation System", IEEE/RSJ IROS, 2020: the
  layered global planner, local controller and recovery-behaviour structure (back up, then replan) that module 14 and this
  module follow.
- Modules [06](../m06_sensors/README.md), [09](../m09_locomotion/README.md), [10](../m10_mpc/README.md),
  [11](../m11_estimation/README.md), [12](../m12_perception/README.md), [14](../m14_planning/README.md), and `MODULE_SPEC.md`
  (soft-contact foot height).
