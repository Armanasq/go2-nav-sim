# Stack improvements: gyro bias, trunk transform, EKF heading and AMCL

Two open issues of the estimator, each changed behind a launch argument and scored with A-to-B missions against runs
without the change. Result: the trunk transform from IMU and legs is kept and is now the default (`base_tf:=legs`), on the
strength of the transform itself (height error 21.3 to 1.2 cm, tilt error about 0.8 to 0.07 degrees, 3 more points of the
scan on the mapped walls); the odometry gain first seen with it did not replicate. The online gyro bias estimate works on
an injected bias but showed no gain on the simulator's own gyro, so it is off by default (`gyro_bias:=false`) and stays
available behind the argument. A second batch (from "AMCL, open issue 3"
on) took AMCL RMSE from 10.1 to 5.9 cm: the EKF now fuses the lidar odometry's yaw, AMCL gets smaller odometry noise (alpha3
from the measured RPE, the other three by hand), and Nav2 and AMCL run on a 2.5 cm map. A third pass (from "AMCL, third pass" on) called AMCL's own motion and
laser models outside ROS, found that most of its remaining error is a constant offset (AMCL reads the map half a cell
off, and the scan ranges are 1 cm short) rather than noise, and moved Nav2 and AMCL to a 1.25 cm map: 4.84 against
5.41 cm AMCL RMSE over 9 and 15 missions; no AMCL parameter group beat the defaults. A fourth pass (from "Fourth pass"
on) found that the transform's last 1.2 cm is Gazebo's foot spheres sinking 12 mm until the calf's collision box carries
the robot, tested `foot_radius:=0.008` (transform exact, missions not better: default unchanged) and AMCL on its own
half-cell-shifted map (`amcl_half_cell`; better in the first 3+3, worse over 6+6: default off), and adds the derivations
and worked examples of changes 1 to 3.

All runs are from 2026-11-28 on one machine shared with six to eight other Gazebo instances (load average 27 to 129 on 32
cores, Gazebo real-time factor 0.49 when checked with `gz stats`). Times and rates below are simulated time.

## How the runs were made

Each run is `scripts/run_mission.sh bags/<run>`: a fresh stack, a recorded bag, Nav2 from marker A to marker B. `up.sh`
starts the launch files without arguments, so the runs used a private copy of it that appends the launch arguments
listed per table to the `sim.launch.py` and `estimation.launch.py` lines. To repeat one run by hand:

```bash
ros2 launch go2_nav_sim sim.launch.py base_tf:=champ
ros2 launch go2_nav_sim estimation.launch.py base_tf:=champ gyro_bias:=false
ros2 launch go2_nav_sim nav.launch.py
scripts/record_bag.sh bags/B6 &
python3 src/go2_nav_sim/scripts/go_to_goal.py
```

The recorder copy left out the four camera topics (they are not scored) and added `/imu/corrected`, `/diagnostics` and
`/joint_states`. Baseline and candidate runs were interleaved (baseline, candidate, baseline, ...) so that both saw the
same load. Every run is scored by three commands:

```bash
python3 src/go2_nav_sim/scripts/bag_metrics.py bags/B6 --json results/B6.json   # EKF odometry (/odom), AMCL, goal
python3 src/go2_nav_sim/scripts/bag_metrics.py bags/B6 --odom /lidar_odom          # the lidar odometry alone
python3 src/go2_nav_sim/scripts/trunk_eval.py bags/B6                             # trunk transform, scan, gyro bias
```

Columns: ATE is the aligned odometry ATE of `/odom`, RPE its error per 1 m of path. "LO yaw" is the heading RMSE of
`/lidar_odom` and "EKF yaw" that of `/odom`, both after aligning the first pose (new `odom_yaw_rmse_deg` in
`bag_metrics.py`). AMCL is the AMCL RMSE, "to B" the distance from B at the end. The baseline of the README (w1-w3:
ATE 1.1-1.7 cm, RPE 1.6-2.4 %, AMCL 8.3-18.7 cm) was measured on a less loaded machine; compare within a table only.

## Change 1: online z-gyro bias

### What

`lidar_odom.py` with `gyro_bias_estimation` (launch argument `gyro_bias:=true`) estimates the z-gyro bias, subtracts
it before the yaw is integrated, republishes the IMU with the corrected rate on `/imu/corrected` (the EKF then reads
that topic instead of `/imu/data`) and publishes the estimate on `/diagnostics` as `lidar_odom: gyro z bias`. The
parameter `gyro_bias_inject` (launch argument `gyro_bias_inject`) adds a constant to the measured rate, for the test
below only.

### Why

The heading of both odometries is the integrated gyro: `lidar_odom.py` solves translation only (`fix_yaw`), and the EKF
fuses the IMU yaw rate. A constant bias b turns into a heading error of b t that nothing corrects.

### How

The robot counts as still when no non-zero `/cmd_vel` arrived for 1 s and the lidar odometry moves slower than
0.1 m/s. While it is still, `registration.GyroBias` compares the integral of the tilt-compensated gyro rate since the
start of the still window with the yaw change the lidar measures, an SE(2) match of the current scan against the scan
at the window start. The bias is (gyro change - lidar change) / still time, pooled over all still windows, and applied
once 2 s of still time exist. In a mission the robot is still for 17 to 23 s: before the goal is sent and after it
stops at B.

Two first versions failed, and they explain the design:

- A plain mean of the rate while still was off by 1.6e-3 rad/s in run G1 of the first batch: the trunk settles and
  sways after spawning, so the true rate is not zero. Subtracting the lidar's yaw change removes that.
- A speed gate of 0.02 m/s rejected most standing scans: standing, the lidar odometry reads 0.033 m/s median from sway
  and registration noise, and 22 % of scans are below 0.02 m/s (first 5 s of run Ion1, `/lidar_odom`). Together with
  scans that arrive before the IMU sample at their stamp (which closed the window), the estimate stayed 0 for a whole run.

Standing still, Gazebo's gyro is not bias-free. Over 46 s of a standing robot the measured z rate averaged
+6.0e-4 rad/s while `/odom_gt` turned at -3.2e-5 rad/s; a second 40 s window gave +3.2e-4 against -7e-6. The IMU noise
in the URDF has mean 0, so this offset comes from the contact simulation. In the scan match over the same 46 s the lidar
yaw change stayed within 4.8e-4 rad of the ground truth at every 6 s sample.

### The estimator, derived

A gyro with a constant bias behaves like a clock that runs fast: every second it adds the same small angle to the heading.
Standing still, the true turn is close to zero, so the added angle is the bias. The lidar says how close to zero, so the
estimate does not have to assume it.

Model of the measured z rate, robot level for now:

$$\omega_m(t) = \dot\psi(t) + b + n(t),$$

with $b$ the bias (rad/s) and $n$ white noise. Gazebo adds $\mathcal N(0, \sigma_g^2)$, $\sigma_g = 2\times10^{-4}$ rad/s, to
every 100 Hz sample (the `<angular_velocity>` noise of the upstream IMU). Over a still window $k$ of length $T_k$ the
integrated gyro and the lidar's scan match give

$$\Delta\psi_{g,k} = \Delta\psi_k + b\,T_k + \nu_k, \qquad \Delta\psi_{l,k} = \Delta\psi_k + e_k ,$$

where $\Delta\psi_k$ is the true yaw change (settling and sway included), $\nu_k = \sum_i n_i\,\Delta t$ the summed gyro
noise and $e_k$ the error of matching the window's last scan against its first. The true motion cancels in the difference:

$$y_k = \Delta\psi_{g,k} - \Delta\psi_{l,k} = b\,T_k + \nu_k - e_k .$$

A window holds $T_k f$ samples, each adding $n_i/f$, so $\operatorname{Var}\nu_k = T_k f \cdot \sigma_g^2/f^2 = \sigma_g^2 T_k/f$.
With $\sigma_l^2 = \operatorname{Var} e_k$, the weighted least-squares estimate from all windows is

$$\hat b = \frac{\sum_k w_k T_k y_k}{\sum_k w_k T_k^2}, \qquad w_k = \frac{1}{\sigma_g^2 T_k/f + \sigma_l^2}.$$

`GyroBias` computes $\hat b = \sum_k y_k / \sum_k T_k$. That is the estimate above when the gyro term dominates
($w_k \propto 1/T_k$); when the lidar term dominates, the best weights favour long windows ($\hat b = \sum T_k y_k/\sum T_k^2$).
For a single window both reduce to $y/T$, with standard deviation

$$\sigma_b = \frac{\sqrt{\sigma_g^2 T/f + \sigma_l^2}}{T} \quad [\mathrm{rad/s}] .$$

If each scan's yaw carries an independent error $\sigma_m$, then $\sigma_l = \sqrt2\,\sigma_m$, because a match compares two
scans.

#### Worked example: how long must the robot stand?

$\sigma_g^2/f = (2\times10^{-4})^2/100 = 4\times10^{-10}$ rad^2/s. For $\sigma_l$ I use the bound from the standing check
above, 4.8e-4 rad. At $T$ = 20 s the gyro term is $\sqrt{4\times10^{-10}\times20} = 8.9\times10^{-5}$ rad and the lidar term
4.8e-4 rad, so $\sigma_b = 4.9\times10^{-4}/20 = 2.4\times10^{-5}$ rad/s. The lidar dominates, so on this robot the pooled
ratio is not the best weighting (it would be with a noisier gyro or longer windows). Seeing a bias of 1e-4 rad/s at three
standard deviations, $3\sigma_b(T) = 10^{-4}$, takes $T \approx$ 15 s. A mission has 17 to 23 s of standing, so 1e-4 rad/s
is just resolvable, and the standing offsets measured below (1.6e-4 to 1.3e-3 rad/s) are clearly resolvable.

What an uncorrected bias costs: the heading error grows as $\delta\psi = b\,t$, and a robot walking at speed $v$ on a heading
off by $\delta\psi$ moves sideways at $v\,\delta\psi$, so

$$\delta y(t) = \int_0^t v\, b\, \tau\, d\tau = \tfrac12\, v\, b\, t^2 .$$

With $b = 10^{-4}$ rad/s, $v$ = 0.25 m/s and $t$ = 60 s: $\delta\psi$ = 0.34 degrees and $\delta y$ = 4.5 cm. With the
injected 5e-3 rad/s below it would be 17 degrees and 2.3 m; the measured ATE in Ioff1-2 is 24-41 cm because the scan
registration corrects the translation and only the heading comes from the gyro (`fix_yaw`).

#### The tilt-compensated yaw rate

The gyro measures body rates $(\omega_x, \omega_y, \omega_z)$, not the rate of the heading. With ZYX Euler angles
($R = R_z(\psi) R_y(\theta) R_x(\phi)$: yaw, then pitch, then roll), each Euler rate turns about an axis that the later
rotations have moved, so in the body frame

$$\boldsymbol\omega = R_x^\top R_y^\top \begin{pmatrix}0\\0\\\dot\psi\end{pmatrix} + R_x^\top \begin{pmatrix}0\\\dot\theta\\0\end{pmatrix} + \begin{pmatrix}\dot\phi\\0\\0\end{pmatrix}.$$

$R_y(\theta)^\top e_z = (-\sin\theta, 0, \cos\theta)^\top$, and $R_x(\phi)^\top$ maps $(a, b, c)$ to
$(a,\ b\cos\phi + c\sin\phi,\ -b\sin\phi + c\cos\phi)$, so

$$\omega_x = \dot\phi - \dot\psi\sin\theta, \qquad \omega_y = \dot\theta\cos\phi + \dot\psi\cos\theta\sin\phi, \qquad \omega_z = -\dot\theta\sin\phi + \dot\psi\cos\theta\cos\phi .$$

Multiplying $\omega_y$ by $\sin\phi$ and $\omega_z$ by $\cos\phi$ and adding removes $\dot\theta$:

$$\sin\phi\,\omega_y + \cos\phi\,\omega_z = \dot\psi\cos\theta \quad\Rightarrow\quad \dot\psi = \frac{\sin\phi\,\omega_y + \cos\phi\,\omega_z}{\cos\theta},$$

which is `GyroYaw.yaw_rate`, and what `GyroBias.add_rate` integrates. Using $\omega_z$ alone errs by $\dot\theta\sin\phi$
(pitching while rolled) and by the factor $\cos\theta\cos\phi$ on every turn. At this robot's tilt of about 1 degree the
factor is $1 - \cos 1° = 1.5\times10^{-4}$; on a 10 degree slope it is 1.5 % of every turn. Check on recorded missions
(scratch `imu_yaw2.py` on base1, base2 and ref1 of the third pass): over a whole run the raw and the compensated integrals
differ by 0.0001 to 0.0028 rad, while both over-count the true turn by 0.012 to 0.022 rad. On this robot the compensation
is not what limits the heading; the offset is.

#### Measured: the offset standing and walking

Same three bags, gyro integral minus the `/odom_gt` yaw change, divided by the time. "Still" is the lidar odometry's rule
(no non-zero `/cmd_vel` for 1 s), minus the last 0.5 s before a command:

| Run | still s | (gyro - true) / T, still | moving s | (gyro - true) / T, moving |
|---|---|---|---|---|
| base1 | 13.1 | +9.4e-4 rad/s | 54.5 | +2.1e-4 rad/s |
| base2 | 13.4 | +1.27e-3 rad/s | 53.6 | +1.0e-4 rad/s |
| ref1 | 12.0 | +1.6e-4 rad/s | 53.4 | +1.9e-4 rad/s |

Standing, the offset is larger and changes eightfold between runs; walking, it is 1.0-2.4e-4 rad/s. A bias learned
standing and subtracted while walking corrects the wrong number: in base2 it would subtract 1.2e-3 rad/s too much, 3.6
degrees over the 54 s walk. The fourth pass below links the standing offset to the foot contacts.

### Measured: injected bias, 0.005 rad/s

Launch arguments: `base_tf:=champ` for both launch files, then `gyro_bias:=false gyro_bias_inject:=0.005` (Ioff) or
`gyro_bias:=true gyro_bias_inject:=0.005` (Ion).

| Run | Nav2 | path m | ATE cm | LO ATE cm | RPE % | LO yaw deg | EKF yaw deg | EKF yaw end deg | AMCL cm | to B m | bias rad/s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Ioff1 | succeeded | 16.27 | 41.1 | 40.9 | 17.74 | 20.18 | 9.67 | 16.35 | 13.9 | 0.33 | |
| Ioff2 | succeeded | 11.59 | 23.8 | 23.8 | 13.96 | 11.47 | 12.13 | 19.98 | 12.6 | 0.30 | |
| no estimation, mean | 2/2 | 13.93 | 32.45 | 32.35 | 15.85 | 15.82 | 10.90 | 18.16 | 13.25 | 0.32 | |
| Ion1 | succeeded | 11.52 | 3.0 | 3.2 | 2.54 | 1.27 | 2.34 | 4.6 | 8.9 | 0.25 | 0.006176 |
| Ion2 | succeeded | 12.32 | 2.2 | 2.0 | 2.59 | 0.62 | 4.85 | 8.82 | 9.8 | 0.24 | 0.005396 |
| estimation, mean | 2/2 | 11.92 | 2.60 | 2.60 | 2.56 | 0.95 | 3.59 | 6.71 | 9.35 | 0.24 | 5.8e-03 |

The estimates, 6.2e-3 and 5.4e-3 rad/s, are the injected 5e-3 plus 1.2e-3 and 0.4e-3, the order of the standing offset
above. Estimation removes
most of the drift: odometry ATE 32.45 to 2.60 cm, final EKF heading error 18.2 to 6.7 degrees. Ioff1 also walked a
16.3 m detour.

### Measured: no injected bias

Launch arguments: `base_tf:=champ`, then `gyro_bias:=false` (B) or `gyro_bias:=true` (G), interleaved G1, B3, G2, B4,
G3, B5 (with legs runs between them).

| Run | Nav2 | path m | ATE cm | RPE % | LO yaw deg | EKF yaw deg | AMCL cm | to B m | bias rad/s |
|---|---|---|---|---|---|---|---|---|---|
| B3 | succeeded | 11.90 | 1.6 | 2.14 | 0.30 | 8.13 | 18.2 | 0.22 | |
| B4 | succeeded | 11.50 | 1.3 | 1.46 | 0.24 | 5.96 | 16.0 | 0.30 | |
| B5 | succeeded | 13.85 | 1.9 | 1.93 | 0.42 | 3.87 | 11.0 | 0.25 | |
| without, mean | 3/3 | 12.42 | 1.60 | 1.84 | 0.32 | 5.99 | 15.07 | 0.26 | |
| G1 | succeeded | 12.38 | 2.6 | 2.41 | 1.00 | 5.14 | 12.6 | 0.24 | 0.000394 |
| G2 | succeeded | 13.05 | 1.7 | 2.28 | 0.36 | 4.80 | 9.9 | 0.26 | 0.000058 |
| G3 | succeeded | 11.62 | 1.3 | 1.45 | 0.55 | 3.00 | 9.4 | 0.22 | 0.000071 |
| with, mean | 3/3 | 12.35 | 1.87 | 2.05 | 0.64 | 4.31 | 10.63 | 0.24 | 1.7e-04 |

With the estimate the lidar odometry heading error was 0.64 against 0.32 degrees RMSE, and odometry ATE and RPE 1.87
against 1.60 cm and 2.05 against 1.84 %. At three runs per side none of this is shown: Welch's t-test gives p = 0.23 for
the heading and 0.58 for the ATE. What the runs do show is that the estimate brought no gain. The runs with the larger
estimates are the worse ones (G1 at 3.9e-4 rad/s and 1.00 degrees; with legs, L2 at 1.0e-3 rad/s and 1.39 degrees), which
fits the table above: a constant 3.9e-4 rad/s adds 1.3 degrees over 60 s, while the walking offset is 1.0-2.4e-4 rad/s. AMCL and EKF heading were better with the estimate (15.07 to 10.63 cm,
5.99 to 4.31 degrees); both vary more between runs of the same configuration than that (AMCL 7.8 to 18.2 cm over B3-B11).

### Kept or reverted

Reverted as the default, because no gain was shown, not because harm was: `GYRO_BIAS = 'false'` in `estimation.launch.py`, `gyro_bias_estimation` defaults to false in
`lidar_odom.py`, and with it off the node runs the same computations as before and the EKF reads `/imu/data`. The code
stays behind the argument because it removes a bias that does exist, as on a real IMU; on hardware the decision should be
made again with the same 3+3 test. Unit test: `test_gyro_bias_referenced_to_the_lidar_ignores_real_trunk_motion` in
`test/test_registration.py`.

## Change 2: base_footprint to base_link from the IMU and the legs

### What

`trunk_tf.py` publishes `base_footprint -> base_link` at 50 Hz. Rotation: roll and pitch of `/imu/data`, yaw zero.
Height: the four foot positions in `base_link` from TF (robot_state_publisher, that is `/joint_states` and the URDF legs),
rotated into the gravity-aligned frame; minus the mean z of the two lowest feet, plus the 0.02 m foot radius. Two lowest,
because in a trot two feet carry the robot; the mean of all four would put the trunk too low by half the swing height
(unit test `test_swing_feet_are_left_out`).

`sim.launch.py base_tf:=legs` (now the default) starts it and mutes CHAMP's `base_to_footprint_ekf` with a node-targeted
remap of its input (`base_to_footprint_ekf:base_to_footprint_pose`), so that filter never initialises and never publishes
the edge. Its `/diagnostics` status reports "No events recorded", 0 Hz. `base_tf:=champ` restores the old behaviour.
`estimation.launch.py` takes the same argument and sets the height bands: 0.09-0.69 m (scan) and 0.09-0.79 m (lidar
odometry) above the floor with `legs`, the old 0.30-0.90 and 0.30-1.0 m with `champ`. Both are the same heights above
the real floor at zero tilt, so the only difference between the modes is the transform. Both launch files must get the
same value.

### Why

The constant (0, 0, 0.426) put `base_footprint` 0.209 m under the floor and ignored roll and pitch, so the height band
of the scan and of the lidar odometry tilted with the trunk. How much a tilt costs is derived below.

### The transform, derived

`base_footprint` is the robot's shadow on the floor: directly under the trunk, facing the same way, but level. Two things
fix it: how the trunk is tilted against that level frame (from the IMU) and how high the trunk is above the floor (from
the legs).

#### Rotation: why roll and pitch come out of ZYX Euler angles with yaw dropped

Write the trunk's attitude in the world as $R_{WB} = R_z(\psi)\,R_y(\theta)\,R_x(\phi)$ (yaw, pitch, roll; REP-103's
fixed-axis roll, pitch, yaw about x, y, z is this product). `base_footprint` F has the trunk's heading and no tilt, $R_{WF} = R_z(\psi)$.
The rotation the transform must carry is

$$R_{FB} = R_{WF}^\top R_{WB} = R_z(\psi)^\top R_z(\psi)\,R_y(\theta)\,R_x(\phi) = R_y(\theta)\,R_x(\phi).$$

Yaw cancels exactly, at any heading, because it is the outermost factor of this order. In another order, say
$R_x R_y R_z$, yaw sits innermost and "roll and pitch" would be angles measured in a frame that already turned with the
heading; dropping yaw would then leave a wrong tilt. To read $\theta$ and $\phi$ from the IMU quaternion $(x, y, z, w)$,
compare the bottom row of $R_{WB}$, $(-\sin\theta,\ \cos\theta\sin\phi,\ \cos\theta\cos\phi)$, with the same row of the
quaternion's matrix, $(2(xz - wy),\ 2(yz + wx),\ 1 - 2(x^2 + y^2))$:

$$\theta = \arcsin\big(2(wy - xz)\big), \qquad \phi = \operatorname{atan2}\big(2(wx + yz),\ 1 - 2(x^2 + y^2)\big),$$

which is `roll_pitch()` in `trunk_tf.py`; `level()` is $R_y(\theta)R_x(\phi)$ and `quat_rp()` its quaternion. The bottom row
does not depend on $\psi$, which is the same statement as the cancellation above.

#### Height: the kinematic chain from trunk to floor

robot_state_publisher gives each foot centre in the trunk frame, $p_i^B = \mathrm{FK}(q_i)$, from the measured joint
angles $q_i$ (`/joint_states` of Gazebo's joint state controller) and the URDF links: hip, thigh and calf, then the fixed
0.213 m to the foot. In F the same point is $p_i^F = R_{FB}\,p_i^B + h\,e_z$, with $h$ the trunk's height. A foot on the
floor has its centre one foot radius $r$ above it, $p^F_{i,z} = r$, so each stance foot gives
$h = r - (R_{FB}\,p_i^B)_z$, and with the stance set $S$

$$h = r - \frac{1}{|S|}\sum_{i \in S} \big(R_{FB}\,p_i^B\big)_z .$$

`trunk_height()` takes $S$ as the two lowest feet of the four after the rotation (a trot has two feet down). Assumed: a
flat floor, stance feet in contact and not sinking, the lowest two are the stance pair, rigid links and a known $r$. The
units are metres throughout, the rotation is dimensionless.

#### Worked example from a recorded mission

Run V1 (default stack, recorded bag in `/tmp/open_97/verify/bags/V1`; scratch `worked_height.py`), 8 s in, standing:
roll +0.021 degrees, pitch -0.304 degrees, the four foot centres at z = -0.2079, -0.2079, -0.2060, -0.2060 m in
`base_link`, -0.2068 to -0.2070 m after the rotation. The two lowest average -0.2070 m, so $h$ = 0.2070 + 0.02 = 0.2270 m
with $r$ = 0.02 m, against 0.2151 m in `/odom_gt`. With $r$ = 0.008 m (the fourth pass shows why) $h$ = 0.2150 m. At 30 s,
walking, the trunk is at roll +0.547 and pitch -0.823 degrees, and the rotation moves the left front foot from z = -0.2096 to
-0.2051 m: 4.5 mm, which is $0.21\ \mathrm{m} \times \sin 0.82° = 3.0$ mm from pitch plus $0.15\ \mathrm{m} \times \sin 0.55°$
= 1.4 mm from roll. The lowest two (left front, right hind) then give 0.2249 m ($r$ = 0.02) or 0.2129 m ($r$ = 0.008)
against 0.2129 m true. What surprised me: without the rotation the same two feet give a height only 0.4 mm different
(-0.2054 against -0.2050 m mean z), because the right hind foot moved the other way (-0.2011 to -0.2048 m). The stance
pair of a trot is diagonal, so the tilt terms $x\sin\theta$ and $y\sin\phi$ of its two feet nearly cancel in the mean.
The rotation matters for the height mainly through which feet count as lowest; it matters for the scan through the tilt of
`base_footprint`, which is the whole point of the next paragraph.

#### What a tilt does to a height band

A lidar return lies at horizontal distance $d$ and height $z$ in F. If the trunk is pitched by $\theta$ and the transform
pretends it is level (CHAMP's constant), the point is read in the tilted frame and its apparent height is

$$z_\text{app} = h + d\sin\theta + (z - h)\cos\theta \quad\Rightarrow\quad z_\text{app} - z = d\sin\theta - (1 - \cos\theta)(z - h) \approx d\,\theta ,$$

from the third row of $R_y(\theta)^\top$ applied to $(d, 0, z - h)$; the small-angle form drops the second term, which is
below 0.2 mm here. A point ahead reads higher by $d\sin\theta$ and a point behind lower by the same. Numbers: at 3 m and
3.6 degrees, $3 \sin 3.6° = 0.19$ m (the figure chapter 5 quotes); at 10 m and 1 degree, 0.17 m; and the 0.09 m between the
band's lower edge and the floor is used up at 10 m by $\arctan(0.09/10) = 0.52$ degrees of uncompensated tilt.

#### Worked example: which rings the band keeps

The lidar sits 0.10 m above `base_link` (`go2_nav.xacro`), so 0.213 + 0.10 = 0.313 m above the floor, with 16 rings from
-15 to +15 degrees in 2 degree steps (`sensors.xacro`). A ring at $-\alpha$ reaches the floor at $0.313/\tan\alpha$ and
leaves the band below 0.09 m at $(0.313 - 0.09)/\tan\alpha$; a ring at $+\alpha$ leaves it above 0.69 m at
$(0.69 - 0.313)/\tan\alpha$:

| ring | floor hit | leaves the band at | ring | leaves the band at |
|---|---|---|---|---|
| -15° | 1.17 m | 0.83 m | +15° | 1.41 m |
| -11° | 1.61 m | 1.15 m | +11° | 1.94 m |
| -7° | 2.55 m | 1.82 m | +7° | 3.07 m |
| -3° | 5.97 m | 4.26 m | +3° | 7.19 m |
| -1° | 17.9 m | 12.8 m | +1° | 21.6 m |

So the band holds 14 rings at 1 m, 11 at 1.5 m, 6 at 3 m, 3 at 6 m and 2 at 10 m. Two things follow. The band is a filter
on rings by range: far walls are seen by the two flattest rings only, so a tilt error of 0.52 degrees is enough to move
the -1 degree ring's returns at 10 m below the band edge, or a floor hit into it. And close walls are seen by many rings at
once, which is why `pointcloud_to_laserscan`'s nearest-point rule biases close ranges most (third pass).

### Measured: transform and scan

From `trunk_eval.py`, six missions per mode:

| | champ (B6-B11) | legs (N1-N6) |
|---|---|---|
| trunk height in TF, mean | 0.426 m | 0.225 m |
| trunk height in `/odom_gt`, mean | 0.213 m | 0.212-0.213 m |
| height error, mean and RMSE | 21.3 cm | 1.2 cm, 1.2 cm |
| roll error RMSE | 0.78-0.93 deg | 0.06-0.11 deg |
| pitch error RMSE | 0.64-0.71 deg | 0.04-0.08 deg |
| true tilt RMS (roll, pitch) | 1.03-1.17 deg | 1.05-1.14 deg |
| `/scan` endpoints within 0.10 m of a mapped wall | 72.3-77.4 % | 78.4-78.9 % |

The height is 1.2 cm high in every run, a constant offset. The fourth pass traces it to the simulated foot contact (the
foot spheres sink 12 mm into the floor) and tests `foot_radius:=0.008`. The scan check places each `/scan` endpoint with the ground-truth pose and counts those within 0.10 m of
an occupied cell of `maps/arena.pgm`; returns from the floor or displaced by tilt land in free space. With `legs` the
share is higher and varies less between runs (spread 0.5 points against 5.0). `scan.yaml` now carries the `legs` band and
a comment for the new geometry.

### Measured: missions

Launch arguments: `base_tf:=champ gyro_bias:=false` (B) or `base_tf:=legs gyro_bias:=false` (N) for both launch files,
interleaved N1, B6, N2, B7, ... N6, B11.

| Run | Nav2 | path m | ATE cm | RPE % | LO yaw deg | EKF yaw deg | AMCL cm | to B m |
|---|---|---|---|---|---|---|---|---|
| B6 | succeeded | 11.63 | 1.7 | 1.88 | 0.63 | 4.14 | 11.0 | 0.24 |
| B7 | succeeded | 14.48 | 3.6 | 3.40 | 1.62 | 4.46 | 9.7 | 0.23 |
| B8 | succeeded | 11.78 | 2.5 | 2.48 | 0.75 | 3.28 | 7.8 | 0.24 |
| B9 | succeeded | 15.47 | 2.6 | 2.87 | 0.93 | 2.46 | 8.0 | 0.26 |
| B10 | succeeded | 12.80 | 2.6 | 2.39 | 1.18 | 3.92 | 11.0 | 0.22 |
| B11 | succeeded | 11.50 | 1.7 | 1.89 | 0.49 | 1.48 | 9.0 | 0.23 |
| champ, mean | 6/6 | 12.94 | 2.45 | 2.48 | 0.93 | 3.29 | 9.42 | 0.24 |
| N1 | succeeded | 12.02 | 1.8 | 1.74 | 0.63 | 4.37 | 10.6 | 0.25 |
| N2 | succeeded | 11.82 | 1.7 | 1.78 | 0.66 | 4.37 | 11.1 | 0.26 |
| N3 | succeeded | 11.76 | 1.6 | 2.17 | 0.67 | 7.94 | 17.1 | 0.23 |
| N4 | succeeded | 11.61 | 1.3 | 1.71 | 0.35 | 1.80 | 7.3 | 0.23 |
| N5 | succeeded | 11.97 | 1.6 | 1.54 | 0.49 | 3.84 | 10.0 | 0.26 |
| N6 | succeeded | 11.62 | 1.8 | 1.79 | 0.36 | 3.05 | 8.8 | 0.21 |
| legs, mean | 6/6 | 11.80 | 1.63 | 1.79 | 0.53 | 4.23 | 10.82 | 0.24 |

With `legs` the odometry is better (ATE 2.45 to 1.63 cm, RPE 2.48 to 1.79 %, lidar heading 0.93 to 0.53 degrees) and no
run detoured (paths 11.6-12.0 m against 11.5-15.5 m for B). AMCL RMSE and EKF heading are worse in the mean, 9.42 to
10.82 cm and 3.29 to 4.23 degrees, both from one run: without N3 they are 9.56 cm and 3.49 degrees. With three runs
per side (N1-N3 against B6-B8) the AMCL difference was 12.9 against 9.5 cm, which is why three more pairs were run.

### Kept or reverted

Kept, default `base_tf:=legs` in both launch files, on the strength of the transform itself: height error 21.3 to
1.2 cm, roll and pitch error from 0.64-0.93 to 0.04-0.11 degrees RMSE, and 78.4-78.9 % of the scan on the mapped walls
against 72.3-77.4 % (table above). Success and goal distance are equal over 6+6 runs; the AMCL mean is 1.4 cm worse
because of one run. Two more checks with the new defaults and no launch arguments, from the private build (D1) and from
the repository's own install (R1): both succeeded, ATE 2.3 and 1.7 cm, AMCL 8.0 and 9.2 cm, 0.29 and 0.23 m from B, height
error 1.2 cm in D1.

The odometry gain in the mission table (ATE 2.45 to 1.63 cm, Welch p = 0.036 over 6+6) did not replicate, so it is not a
reason. The 42 missions of the third pass, all with `legs`, have ATE 2.13 +- 0.54 cm (1.4 to 3.4 cm; p = 0.32 against
B6-B11), and a later check of the defaults (V1-V4) against the stack before these changes (OLD1-2: `base_tf:=champ`,
`ekf_yaw:=imu`, 5 cm map, stock alphas; result files in `/tmp/open_97/verify/res/`) gave 2.33 against 1.8 cm. The six
`legs` runs of the table were simply a good draw of a spread that is 1.4 to 3.4 cm wide. The transform's own scores did
replicate: V1-V4 gave height +1.2 cm, roll and pitch error 0.06-0.09 degrees RMSE and 78.4-78.6 % of the scan on the map,
OLD1-2 21.3 cm, 0.65-0.88 degrees and 75.4-75.8 %.

Three runs with both changes on (`base_tf:=legs gyro_bias:=true`, L1-L3) gave ATE 1.4, 2.9 and 3.5 cm, inside that spread;
they say nothing either way.

### Expert note: the tilt comes from a perfect IMU here

The roll and pitch accuracy above (0.04-0.11 degrees RMSE against a true tilt of about 1.1 degrees RMS) is a property of the
simulator. The upstream Gazebo IMU adds noise to the rates (2e-4 rad/s) and accelerations (1.7e-2 m/s^2) only, and
`/imu/data`'s orientation is the true attitude. On a real Go2 the attitude comes from the robot's own filter, which blends
the gyro with the accelerometer's gravity direction; during a trot the accelerometer also sees the trunk's accelerations,
and the attitude error can be of the same size as the 1 degree tilt the transform corrects. The sensitivity is the one
derived above: an attitude error of 1 degree moves a 10 m return by $10 \tan 1° = 0.17$ m in height. Before expecting the
3-point scan gain on hardware, measure the IMU's attitude error while trotting (against a motion-capture system, or
against the floor plane fitted in the lidar cloud), and compare it with the 0.52 degrees that use up the band's margin
at 10 m.

### Pitfall: give both launch files the same `base_tf`

The band heights are in `base_footprint`, so they mean "above the floor" only with the transform they were chosen for. A
mismatch moves the band by 0.21 m: `sim.launch.py base_tf:=champ` with `estimation.launch.py` on its default `legs` puts
the band from 0.12 m under the floor to 0.48 m above it, and the scan fills with floor hits; the other way round the band
starts 0.30 m up and the costmaps miss low obstacles. `lidar_odom.py` now checks this once at start-up
(`band_warning()`): it reads `base_footprint -> base_link`, and if the band's lower edge is not 2-20 cm above the floor
(trunk standing 0.22 m up, parameter `standing_height`) it logs a warning naming `base_tf`. In this pass's runs the log
line was `height band 0.09-0.79 m in base_footprint, base_link at z = 0.235 m`.

## An open issue found on the way: EKF heading

In every baseline run the EKF heading error is 2.6 to 27 times that of the lidar odometry, though both integrate the
same gyro: 1.48-8.13 degrees RMSE for `/odom` against 0.24-1.62 for `/lidar_odom` (B3-B11). The lidar odometry
integrates the tilt-compensated rate between scan stamps; the EKF fuses the 100 Hz `/imu/data` rate in a 50 Hz filter. Hypothesis,
not tested: fusing the `/lidar_odom` yaw (with a covariance) instead of the IMU yaw rate brings the EKF heading to the
lidar odometry level. It is refuted if a 3+3 comparison shows the EKF heading RMSE unchanged. Tested as change 3 below: the
EKF heading RMSE went from 4.41 to 0.82 degrees (9 missions each), so the hypothesis held.

## Files changed

All in `src/go2_nav_sim/`:

- `scripts/trunk_tf.py` (new): the transform publisher.
- `scripts/trunk_eval.py` (new): height, tilt, scan and bias scores from a bag.
- `scripts/registration.py`: `GyroBias`.
- `scripts/lidar_odom.py`: bias estimation, `/imu/corrected`, `/diagnostics`, `gyro_bias_inject`; height band defaults for
  `legs`. Subscriptions are now created after the node state: the TF listener's spin thread ran the IMU callback before
  `self.gyro` existed (an `AttributeError` in one test run).
- `scripts/bag_metrics.py`: heading error columns and `--odom`.
- `launch/sim.launch.py`, `launch/estimation.launch.py`: `base_tf`, `gyro_bias`, `gyro_bias_inject`.
- `config/scan.yaml`: `legs` band and comment. `config/ekf.yaml`: comment on `/imu/corrected`.
- `test/test_trunk_tf.py` (new) and one new test in `test/test_registration.py`; `CMakeLists.txt`, `package.xml`
  (`diagnostic_msgs`).

`python3 -m pytest -q src/go2_nav_sim/test`: 18 passed, 3 skipped (the live and bag tests of `test_rep103_signs.py`).

At the end of this pass, not changed and out of date: the constant 0.426 m was still described as current in chapters 5 and 8,
in the comment at the top of `urdf/sensors.xacro` and in the bands quoted in chapters 5 and 9 (all updated by the 2026-11-29 docs pass, "Out of date elsewhere when this pass ended" in the fourth pass). `scripts/up.sh` cannot pass launch
arguments, so `base_tf:=champ` needs the launch files started by hand.

## AMCL, open issue 3

AMCL was the weakest part of the stack: 8.3-18.7 cm RMSE against 1.1-1.7 cm for the odometry it starts from (README, runs
w1-w3). This batch tuned its parameters one group at a time and then followed the error to its two causes, the EKF heading
and the map's cell size. Kept: the EKF fuses the lidar odometry yaw (change 3), smaller AMCL odometry noise (alpha3 from the
measured RPE, the other alphas by hand), and a 2.5 cm map (change 4). Final check from the repository's own install: AMCL RMSE 5.90 cm against 10.13 cm
for the setup before this batch, 3/3 missions each.

### How the runs were made

As above (`run_mission.sh` through a private copy of `up.sh`), with the task A defaults (`base_tf:=legs gyro_bias:=false`)
throughout. The private `up.sh` also passes arguments to `nav.launch.py`: each AMCL variant is the repository's
`config/nav2_params.yaml` with only keys of the `amcl` block changed, passed as `params_file:=<variant>.yaml`; the
baseline goes through the same argument with an unchanged copy. Variants of a round were run round-robin (round k starts
one variant later than round k-1), so each saw the same load; the load average was 5 to 70 during this batch (other
simulators stopped part way). Scores are from `bag_metrics.py`: `amcl_rmse_cm` and `amcl_max_cm`, scored at AMCL's own
update stamps, `amcl_updates`, and the odometry columns of the tables above. All 63 missions of this batch reached B.

### Round 1 and 2: AMCL parameter groups

| Group | changed keys (stock value) |
|---|---|
| odo | alpha1 0.02, alpha2 0.02, alpha3 0.05, alpha4 0.02 (all 0.2) |
| laser | sigma_hit 0.1 (0.2), z_hit 0.8 (0.5), z_rand 0.2 (0.5) |
| upd | update_min_d 0.025 (0.05), update_min_a 0.05 (0.1): AMCL takes nearly every 10 Hz scan while walking |
| part | min_particles 1500 (500), max_particles 4000 (2000) |
| sig05 | sigma_hit 0.05 |
| trans | alpha3 0.05, alpha4 0.05 (translation noise only) |

alpha3 of the odo group is twice the measured translation error per metre. With a step of s = 0.05 m between updates,
AMCL's translation noise over 1 m is sqrt(alpha3 s), so the RPE of 2.4 % (largest of w1-w3) doubled gives alpha3 =
0.048^2 / 0.05 = 0.046, rounded to 0.05. alpha1, alpha2 and alpha4 were set by hand to a tenth of the stock 0.2; none of
them is derived. An earlier version of this paragraph derived alpha2 = 0.02 from run N1's heading error (9.8 degrees over
12 m, 0.014 rad/m). That was wrong twice: the error is that of the old IMU-only EKF heading (`ekf_yaw:=imu`; N1's lidar
odometry heading RMSE was 0.63 degrees), and the variance formula derived in the third pass, $\sigma_\theta^2 = 2\alpha_2 s L$,
turns twice 0.014 rad at 1 m into $0.028^2/(2 \times 0.05) = 0.0078$, not 0.02. sig05 is matched to
the scan: placed with the ground-truth pose, 86 % of the `/scan` endpoints of base1 and laser1 lie in the free cell next to an
occupied one (distance 0.05 m in AMCL's likelihood field, which measures between cell centres) and 14 % in an occupied cell.

Mean over 3 missions, minimum-maximum in brackets. Rounds 1 (base1-3) and 2 (base4-6) each had their own baseline.

| Runs | Nav2 | AMCL RMSE cm | AMCL max cm | updates | ATE cm | RPE % | EKF yaw deg | to B m |
|---|---|---|---|---|---|---|---|---|
| base1-3 | 3/3 | 10.17 (8.9-10.9) | 16.60 (15.1-18.2) | 169 | 1.60 | 1.79 | 3.76 | 0.23 |
| odo1-3 | 3/3 | 18.33 (14.2-24.5) | 45.83 (35.3-64.4) | 169 | 1.63 | 1.78 | 5.00 | 0.38 |
| laser1-3 | 3/3 | 10.10 (9.1-11.2) | 16.47 (15.6-17.9) | 169 | 1.87 | 1.72 | 3.41 | 0.27 |
| upd1-3 | 3/3 | 9.13 (7.7-10.0) | 23.20 (15.4-37.3) | 306 | 1.77 | 1.75 | 5.33 | 0.23 |
| part1-3 | 3/3 | 10.60 (8.1-15.1) | 18.60 (14.2-26.0) | 172 | 1.97 | 2.23 | 3.87 | 0.28 |
| base4-6 | 3/3 | 10.40 (9.2-11.7) | 18.97 (17.6-20.6) | 178 | 1.70 | 1.74 | 4.46 | 0.24 |
| sig05 4-6 | 3/3 | 14.83 (12.8-18.8) | 24.77 (20.8-32.1) | 169 | 1.57 | 1.73 | 5.21 | 0.23 |
| trans4-6 | 3/3 | 11.93 (8.6-14.6) | 18.87 (12.6-23.4) | 167 | 1.60 | 1.59 | 4.47 | 0.26 |
| upd4-6 | 3/3 | 11.10 (9.2-14.6) | 21.10 (17.8-27.5) | 305 | 2.07 | 1.94 | 6.01 | 0.23 |

No group beat its baseline on both scores. upd had the lower RMSE in round 1 (9.13 against 10.17 cm) and a higher maximum
(23.2 against 16.6 cm), and in round 2 both were higher. The smaller alphas made AMCL worse by a factor of 1.8 and
odo3 stopped 0.52 m from B, which Nav2 counted as a success because AMCL placed the robot within 0.25 m.

### Why: the heading of /odom does not match its track

`amcl_pose` error split along and across the true direction of travel, mean of the per-run values (scratch script, not in the
repository):

| Runs | along-track mean cm | along RMS cm | cross-track mean cm | cross RMS cm | AMCL yaw RMS deg |
|---|---|---|---|---|---|
| base1-9 | -5.6 | 7.4 | -3.2 | 7.9 | 1.17 |
| odo1-3 | -7.1 | 9.4 | -8.6 | 15.7 | 1.06 |

The odo runs fail across the track while AMCL's own heading stays within 1.1 degrees. In `/odom` the x, y come from the lidar
odometry, built with the lidar odometry's heading (0.24-1.62 degrees RMSE in B3-B11), and the yaw comes from the EKF's
integration of the raw IMU rate (4.41 degrees RMSE over base1-9). AMCL's motion model takes the direction of travel relative
to the odometry heading, so a 4 degree heading error reads as the robot walking 4 degrees sideways: 7 cm per metre. With the
stock noise the laser pulls the particles back; with the odo noise it cannot.

#### The cross-track error, derived

Think of AMCL's particles as copies of the robot that each repeat the odometry's steps in their own frame. The odometry
reports a step of length $\delta_t$ in direction $\beta$ (the angle of its x, y increment) while claiming the robot faces
$\theta_o$. The motion model keeps only the angle relative to the claimed heading, $\delta_{r1} = \beta - \theta_o$ (table
5.6, written out in the third pass), and applies it to each particle's heading $\theta_p$, which the laser holds near the
true heading $\theta$. If the track is right but the claimed heading is off by $e = \theta_o - \theta$, a particle steps in
direction $\theta_p + \beta - \theta_o \approx \beta - e$, so per metre walked it moves off the true track by

$$\frac{\delta y}{\delta_t} = \sin e \approx \tan e, \qquad \tan 4° = 0.070 = 7\ \text{cm per metre}.$$

The laser pulls the cloud back with a correction length of about 1.25 m (25 updates of 5 cm; "What sets the width of the
cloud" in the third pass). A sideways drift of $u$ per metre against a pull that removes a fraction $1/N$ of the error per
update of length $s$ settles where the two balance, at about $u\,N s$ = 7 cm/m x 1.25 m = 8.8 cm (my first-order
estimate). The measured cross-track RMS of base1-9 is 7.9 cm.

### Change 3: the EKF fuses the lidar odometry yaw

What: `estimation.launch.py ekf_yaw:=lidar` (now the default). `ekf.yaml` fuses x, y and yaw of `/lidar_odom` and the IMU
yaw rate; `lidar_odom.py` publishes its yaw with the new parameter `yaw_variance`, default 1e-4 rad^2 ((0.57 deg)^2, near
its heading RMSE of 0.35-0.67 degrees in N1-N6). `ekf_yaw:=imu` restores the old filter (x, y only from `/lidar_odom`,
`yaw_variance` 1e3). Both sources integrate the same gyro, so the gyro enters twice; the point is that `/odom` then carries
the heading its x, y track was built with. Unit tests: `test/test_estimation_launch.py`.

#### What fusing the gyro twice costs

The EKF treats the lidar odometry's yaw and the IMU's yaw rate as independent, although the first is the integral of the
second. Two independent measurements would shrink the yaw variance; one measurement counted twice should not. On top of
that, `yaw_variance` is a fixed 1e-4 rad^2 on an absolute yaw whose real error grows with time, the wrong model for an
integrator. I expected the published covariance to be too small. It is too large, for a third reason:

`ekf.yaml` sets no process noise, so robot_localization's default applies (0.06 rad^2 per second of prediction on yaw).
Between two 10 Hz lidar updates that adds $0.06 \times 0.1 = 6\times10^{-3}$ rad^2, and each update with variance 1e-4
pulls the yaw variance back to about $10^{-4}$. The published value saws between $\sqrt{10^{-4}}$ = 0.57 degrees and
$\sqrt{6.1\times10^{-3}}$ = 4.5 degrees, with a time average near the midpoint, $\sqrt{3.1\times10^{-3}}$ = 3.2 degrees.
Measured on `/odom` of base1, base2 and ref1 (third pass, scratch `imu_yaw.py`): median 3.48 degrees, maximum 5.7 to 6.5
degrees (late scans), against a real heading error of 0.93 to 1.13 degrees RMS. So the yaw covariance of `/odom` is three to
four times too large on average and swings eightfold within 0.1 s; it carries no information about the heading.

Nothing in this stack reads it: AMCL's motion noise is the alphas, and Nav2's controller ignores covariances. A later
consumer would. A global EKF that fuses `/odom` and the IMU again would count the gyro a third time, and a pose graph that
weights odometry edges by this covariance would weight them by the sawtooth's phase. The standard fixes are to fuse the
lidar yaw differentially (`odom0_differential: true`: robot_localization turns successive poses into a velocity, so the
integrator is not treated as an absolute sensor) and to set the yaw process noise to the gyro's real random walk; I tested
neither.

Interleaved ekf7, base7, ekfodo7, ... ekfodo9; then ekf10-15 interleaved with the variants below.

| Runs | Nav2 | AMCL RMSE cm | AMCL max cm | updates | ATE cm | RPE % | EKF yaw deg | to B m |
|---|---|---|---|---|---|---|---|---|
| base7-9 (ekf_yaw:=imu) | 3/3 | 12.43 (8.5-14.5) | 20.67 (15.4-26.4) | 168 | 1.93 | 1.90 | 5.02 | 0.25 |
| ekf7-9 (ekf_yaw:=lidar) | 3/3 | 6.97 (6.4-7.4) | 15.47 (14.2-16.8) | 166 | 1.90 | 1.49 | 0.85 | 0.25 |
| base1-9 | 9/9 | 11.00 (8.5-14.5) | 18.74 (15.1-26.4) | 172 | 1.74 | 1.81 | 4.41 | 0.24 |
| ekf7-15 | 9/9 | 6.92 (6.4-7.5) | 15.42 (13.6-17.9) | 166 | 1.78 | 1.73 | 0.82 | 0.26 |

The EKF heading error drops from 4.41 to 0.82 degrees RMSE and AMCL RMSE from 11.00 to 6.92 cm; the worst of the nine
`ekf_yaw:=lidar` runs (7.5 cm) is better than the best of the nine baseline runs (8.5 cm). The cross-track error goes from
7.9 to 3.7 cm RMS (mean of ekf7-15). ATE and RPE of `/odom` are unchanged within the spread (they score position, which
was the lidar odometry's in both modes). Kept, default `EKF_YAW = 'lidar'`.

### AMCL parameters on top of change 3

| Runs | Nav2 | AMCL RMSE cm | AMCL max cm | updates | ATE cm | RPE % | EKF yaw deg | to B m |
|---|---|---|---|---|---|---|---|---|
| ekf7-15 (stock AMCL) | 9/9 | 6.92 (6.4-7.5) | 15.42 (13.6-17.9) | 166 | 1.78 | 1.73 | 0.82 | 0.26 |
| ekfodo7-15 (odo) | 9/9 | 6.88 (5.9-7.6) | 14.04 (11.8-16.0) | 166 | 1.93 | 1.67 | 0.85 | 0.25 |
| ekf10-12 | 3/3 | 6.90 (6.8-7.0) | 15.97 (13.6-17.9) | 167 | 1.73 | 1.80 | 0.79 | 0.26 |
| ekfupd10-12 (upd) | 3/3 | 6.77 (6.2-7.3) | 14.47 (13.6-15.3) | 283 | 1.67 | 1.85 | 0.74 | 0.25 |
| ekfodo13-15 | 3/3 | 6.87 (6.7-7.1) | 14.23 (13.3-16.0) | 166 | 1.83 | 1.67 | 0.87 | 0.24 |
| ekfodoupd13-15 (odo + upd) | 3/3 | 6.53 (6.4-6.6) | 15.33 (14.5-15.9) | 285 | 1.73 | 1.57 | 0.81 | 0.26 |

With a consistent heading the odo noise no longer hurts: over 9+9 missions the RMSE is the same (6.88 against
6.92 cm, less than the run-to-run spread of 1.6 cm) and the maximum is 1.4 cm lower, with every odo run at 16.0 cm or
less. Kept: it is not worse on either score. alpha3 now describes the odometry's translation error instead of a 45 % noise
per step; the other three are a hand-set guess (see the corrected derivation above).
upd lowered the RMSE by 0.13 cm and, on top of odo, by 0.34 cm, but raised the maximum by 1.1 cm against its interleaved odo
runs and doubles AMCL's updates on a loaded machine. Not kept (`update_min_d` 0.05, `update_min_a` 0.1 as before).
The particle counts and the laser model were not repeated on top of change 3.

### Change 4: a 2.5 cm map for Nav2 and AMCL

What: `make_arena.py` writes `maps/arena_fine.{pgm,yaml}` (2.5 cm, 520 x 440 cells) next to the unchanged 5 cm
`maps/arena.{pgm,yaml}`, from the same obstacle list, and `nav.launch.py` loads `arena_fine.yaml` by default
(`map:=.../arena.yaml` restores the old map). Why: the likelihood field gives an endpoint on a wall a distance of one cell
(above, 86 % of the endpoints), so the field pulls the pose up to one cell toward the walls in view; halving the cell halves
that pull. The global costmap takes the map's resolution, so Nav2 also plans on 2.5 cm cells; the local costmap stays at
5 cm. Unit tests: `test_arena.py` checks both maps against the obstacle list and that the fine map agrees with the coarse
one (0.03 % of sub-cells differ; a one-cell shift gives 1.9 %).

Interleaved ekfmap13, ekf13, ... with `ekf_yaw:=lidar` and stock AMCL in both:

| Runs | Nav2 | path m | AMCL RMSE cm | AMCL max cm | updates | ATE cm | EKF yaw deg | to B m |
|---|---|---|---|---|---|---|---|---|
| ekf13-15 (5 cm) | 3/3 | 11.57 | 6.90 (6.5-7.5) | 14.83 (13.9-16.5) | 166 | 1.70 | 0.83 | 0.26 |
| ekfmap13-15 (2.5 cm) | 3/3 | 11.36 | 5.97 (5.9-6.1) | 12.00 (11.0-13.5) | 164 | 2.10 | 0.96 | 0.28 |

All three runs are below the best of the nine 5 cm runs (6.4 cm). The along-track mean error drops from -4.2 to -3.0 cm.
Kept. The odometry columns do not depend on the map; their difference is run-to-run spread.

### Final check from the repository's install

Three missions with the new defaults and no launch arguments (F, through the repository's `install/`, AMCL parameters from
its `config/nav2_params.yaml`), interleaved with three of the setup before this batch on the same install (O:
`ekf_yaw:=imu`, `map:=.../arena.yaml`, the previous AMCL parameters):

| Run | Nav2 | path m | AMCL RMSE cm | AMCL max cm | updates | ATE cm | RPE % | EKF yaw deg | to B m |
|---|---|---|---|---|---|---|---|---|---|
| F1 | succeeded | 11.49 | 7.1 | 15.6 | 165 | 1.6 | 1.93 | 0.83 | 0.27 |
| F2 | succeeded | 11.52 | 5.1 | 11.9 | 163 | 2.0 | 2.05 | 1.18 | 0.26 |
| F3 | succeeded | 12.55 | 5.5 | 11.9 | 177 | 2.1 | 1.57 | 0.76 | 0.27 |
| new defaults, mean | 3/3 | 11.85 | 5.90 | 13.13 | 168 | 1.90 | 1.85 | 0.92 | 0.27 |
| O1 | succeeded | 11.52 | 11.8 | 17.4 | 166 | 1.7 | 1.51 | 5.26 | 0.22 |
| O2 | succeeded | 11.96 | 10.2 | 16.5 | 168 | 2.5 | 1.70 | 3.90 | 0.25 |
| O3 | succeeded | 11.72 | 8.4 | 13.8 | 168 | 1.5 | 1.52 | 3.62 | 0.20 |
| before this batch, mean | 3/3 | 11.73 | 10.13 | 15.90 | 167 | 1.90 | 1.58 | 4.26 | 0.22 |

The robot now ends 0.27 m from B against 0.22 m. Nav2 stops when AMCL puts it within 0.25 m of B, so the true distance
is that tolerance plus AMCL's error at the end. Before, AMCL lagged the robot along the track (mean -5.6 cm), so the robot
walked further than it thought and ended closer to B by chance (my inference, not tested). Success did not change.

### Kept settings

| Setting | where | before | now |
|---|---|---|---|
| EKF yaw source | `estimation.launch.py` `ekf_yaw`, `config/ekf.yaml` `odom0_config` | IMU rate only | lidar odometry yaw + IMU rate |
| lidar yaw variance | `lidar_odom.py` `yaw_variance` | 1e3 (not fused) | 1e-4 rad^2 |
| AMCL alpha1, alpha2, alpha3, alpha4 | `scripts/make_nav2_params.py` -> `config/nav2_params.yaml` | 0.2, 0.2, 0.2, 0.2 | 0.02, 0.02, 0.05, 0.02 (alpha3 from the RPE, the others by hand) |
| Nav2 and AMCL map | `nav.launch.py` `map`, `make_arena.py` `FINE_RES` | `maps/arena.yaml`, 5 cm | `maps/arena_fine.yaml`, 2.5 cm |
| update_min_d, update_min_a, particles, laser model | `make_nav2_params.py` | 0.05, 0.1, 500-2000, sigma_hit 0.2 | unchanged |

The AMCL noise values assume `ekf_yaw:=lidar`. With `ekf_yaw:=imu` they gave 18.3 cm (odo1-3); whoever switches the
EKF back should run AMCL with the stock 0.2.

### Still open

- AMCL still lags along the track: mean along-track error -4.2 cm (ekf7-15) and -3.0 cm (2.5 cm map), and shifting
  ground truth by 0.15-0.19 s minimises the error of ekf7-9. `/odom` and `/lidar_odom` show no such lag against ground
  truth (best shift 0.00-0.07 s) and AMCL shows none against `/odom` (-0.06 to 0.04 s), so it is not a time stamp
  problem. Hypothesis: the remaining pull of the likelihood field toward the walls in view, which is ahead of the robot more
  often than behind it on the A-to-B path. Refuted if the along-track mean stays at -3 cm with a 1.25 cm map or when
  the mission is driven from B to A.
- At the start AMCL is initialised from the true pose with 0.22 m standard deviation (`go_to_goal.py`) and makes no laser
  update until the robot has moved 5 cm, so the first quarter of each run carries the largest error (-8 to -11 cm in x in
  base1-9). Calling AMCL's `request_nomotion_update` service a few times before the goal is sent would shrink the cloud
  while the robot stands; not tried.
- Particle count and laser model were tested only before change 3.

### Files changed in this batch

All in `src/go2_nav_sim/`:

- `config/ekf.yaml`: lidar yaw fused, comment. `launch/estimation.launch.py`: `ekf_yaw`, `overrides()`.
- `scripts/lidar_odom.py`: `yaw_variance`.
- `scripts/make_nav2_params.py`: AMCL alphas; `config/nav2_params.yaml` regenerated (only the four alphas changed).
- `scripts/make_arena.py`: `FINE_RES`, writes `maps/arena_fine.{pgm,yaml}` (new; `arena.world`, `arena.pgm`, `arena.yaml`
  are byte-identical to before). `launch/nav.launch.py`: default map.
- Tests: `test/test_estimation_launch.py` (new), `test/test_nav2_params.py` (new: the config files match the generator),
  `test/test_arena.py` (both maps, fine against coarse).

The repository's `install/` has symlinks per file, so the two new map files got the same symlinks by hand in
`install/go2_nav_sim/share/go2_nav_sim/maps/`; a `colcon build` makes the same ones.

`/usr/bin/python3 -m pytest -q src/go2_nav_sim/test`: 25 passed, 3 skipped.

At the end of this pass, out of date elsewhere: the README and chapter 10 gave 8.3-18.7 cm AMCL RMSE and named
`maps/arena.yaml` as the map the stack navigates on (chapter 10, lines 10, 277, 339, 342, 387 at the time); chapters described
`ekf.yaml` as "yaw from the IMU yaw rate" and AMCL's alphas as stock (all updated by the 2026-11-29 docs pass, "Out of date elsewhere when this pass ended" in the fourth pass).

## AMCL, third pass: what the filter computes, measured outside ROS

The second batch above tuned AMCL from the outside: change a parameter, run three missions, compare. That found the two
large causes (the EKF heading and the cell size) but left two questions: why does a 2.5 cm map help, and why does AMCL
still sit 3 cm behind the robot? This pass opens the filter up. I linked a small C++ program against the AMCL libraries
that Nav2 Humble ships (`/opt/ros/humble/lib/libmotions_lib.so`, `libsensors_lib.so`, `libpf_lib.so`, `libmap_lib.so`,
the same code the `amcl` node runs) and called the motion model and the laser model directly, on synthetic input and on
real scans from a recorded mission. Then I ran missions to check what the offline numbers predicted.

The picture to keep in mind: AMCL holds a cloud of a few hundred to a few thousand guesses of the pose. Each time the
robot has moved 5 cm (or turned 0.1 rad), it moves every guess by the odometry increment plus random noise, scores every
guess by how well the scan, drawn from that guess, lands on the map's walls, and redraws the cloud in proportion to the
scores. The noise spreads the cloud; the scores pull it together. Everything below is about how hard each side pushes.

### The probe

`probe.cpp` (scratch, `/tmp/open_97/probe/`, about 90 lines) has two modes:

- `probe motion a1 a2 a3 a4 step n`: 20000 particles at the origin, `n` straight odometry steps of `step` metres through
  `nav2_amcl::DifferentialMotionModel::odometryUpdate`, no laser; prints the spread after each step.
- `probe field map.pgm res x0 y0 sigma_hit z_hit z_rand max_beams half step`: reads scans with their ground-truth
  pose, places a grid of particles around the true pose (61 x 61, 5 mm apart, true heading), runs
  `nav2_amcl::LikelihoodFieldModel::sensorUpdate` once and prints where the weight peaks, in the robot frame.

Build line, for anyone repeating it:

```bash
g++ -O2 -std=c++17 probe.cpp -I/opt/ros/humble/include/nav2_amcl -I/opt/ros/humble/include -L/opt/ros/humble/lib \
    -lsensors_lib -lmotions_lib -lpf_lib -lmap_lib -Wl,-rpath,/opt/ros/humble/lib -o probe
source /opt/ros/humble/setup.bash      # the libraries need libclass_loader.so on the path
```

Two things cost me a build each: the laser models are in `libsensors_lib.so`, not `libamcl_core.so` (find them with
`nm -DC <lib> | grep LikelihoodFieldModel`), and the binary links but does not start without the ROS environment.

### Motion model: how much noise the alphas inject

AMCL's differential model (Thrun, Burgard and Fox, *Probabilistic Robotics*, table 5.6) splits an odometry
increment from pose $(x, y, \theta)$ to $(x', y', \theta')$ into a turn, a straight move and a second turn:

$$\delta_{r1} = \operatorname{atan2}(y'-y,\, x'-x) - \theta, \qquad \delta_t = \sqrt{(x'-x)^2 + (y'-y)^2}, \qquad \delta_{r2} = \theta' - \theta - \delta_{r1}.$$

Each particle gets its own noisy copy, with zero-mean Gaussian noise whose variance grows with the squared motion:

$$\hat\delta_{r1} = \delta_{r1} - \varepsilon\!\left(\alpha_1 \delta_{r1}^2 + \alpha_2 \delta_t^2\right), \quad
\hat\delta_t = \delta_t - \varepsilon\!\left(\alpha_3 \delta_t^2 + \alpha_4 (\delta_{r1}^2 + \delta_{r2}^2)\right), \quad
\hat\delta_{r2} = \delta_{r2} - \varepsilon\!\left(\alpha_1 \delta_{r2}^2 + \alpha_2 \delta_t^2\right),$$

where $\varepsilon(b^2)$ is a sample of $\mathcal N(0, b^2)$. alpha1 (rad^2 per rad^2) and alpha3 (m^2 per m^2) are
dimensionless; alpha2 (rad^2/m^2) turns translation into heading noise and alpha4 (m^2/rad^2) rotation into translation noise. I read only the header on
this machine, not the source, so I checked the variance form with the probe instead of trusting it.

For a straight step $s$ ($\delta_{r1} = \delta_{r2} = 0$, $\delta_t = s$):

$$\sigma_x = \sqrt{\alpha_3}\, s, \qquad \sigma_\theta = \sqrt{2\alpha_2}\, s \quad\text{(two turns, each with variance } \alpha_2 s^2\text{)}.$$

A walk of length $L$ takes $N = L/s$ steps whose translation errors are independent, so the variances add:

$$\sigma_x^2(L) = N \alpha_3 s^2 = \alpha_3\, s\, L \quad\Rightarrow\quad \sigma_x(L) = \sqrt{\alpha_3\, s\, L}.$$

The heading is a random walk, $\operatorname{Var}\theta_k = k q$ with $q = 2\alpha_2 s^2$, and each step moves the particle
sideways by $s\,\theta_k$. The lateral position is a sum of correlated terms,
$\operatorname{Var} y_N = s^2 \sum_{i,j} \operatorname{Cov}(\theta_i, \theta_j) = s^2 q \sum_{i,j} \min(i,j)$, and
$\sum_{i,j=1}^{N}\min(i,j) = N(N+1)(2N+1)/6 \approx N^3/3$:

$$\sigma_y^2(L) \approx \frac{s^2\, q\, N^3}{3} = \frac{s^2 \cdot 2\alpha_2 s^2 \cdot L^3}{3 s^3} = \tfrac{2}{3}\,\alpha_2\, s\, L^3
\quad\Rightarrow\quad \sigma_y(L) \approx \sqrt{\tfrac{2}{3}\,\alpha_2\, s\, L^3}.$$

Lateral spread grows as $L^{3/2}$: a heading error is a sideways error that keeps growing after it was made.

Measured with the probe, step 5 cm, after 20 steps (1 m):

| alphas (1, 2, 3, 4) | sigma_x 1 step: predicted, probe | sigma_theta 1 step | sigma_x after 1 m: predicted, probe | sigma_y after 1 m: predicted, probe |
|---|---|---|---|---|
| 0.2, 0.2, 0.2, 0.2 (stock) | 2.24, 2.24 cm | 0.0316, 0.0315 rad | 10.0, 9.9 cm | 8.2, 8.1 cm |
| 0.02, 0.02, 0.05, 0.02 (this repo) | 1.12, 1.12 cm | 0.0100, 0.0100 rad | 5.0, 5.0 cm | 2.6, 2.6 cm |

(The exact sideways sum, with the first turn of each step before its translation, is
$s^2 \tfrac{q}{2}\sum_{i,j}(2\min(i,j) - 1)$ = 2.58 cm for the second row; the probe gave 2.58 cm.) So the variance form is
right, and the noise AMCL adds is what the formula says.

#### Worked example: alpha3 from the Go2's odometry

The odometry's error per metre is the RPE, 2.4 % in the worst of
w1-w3 (README). AMCL's cloud should be somewhat wider than the true error, or the laser can never pull a particle onto the
truth; the second batch used a factor 2. Setting $\sqrt{\alpha_3 s \cdot 1\,\mathrm m} = 2 \times 0.024\,\mathrm m$ with
$s = 0.05$ m gives $\alpha_3 = 0.048^2 / 0.05 = 0.046$, rounded to 0.05.

For heading the same rule needs one more thought, because the heading error of `/odom` is mostly a slow drift, not a
random walk. Since change 3 its final yaw error divided by the path walked is 0.0001 to 0.0060 rad/m, median 0.0026 rad/m,
over 43 missions with `ekf_yaw:=lidar` (the 39 third-pass missions other than O1-O3, and four later default runs V1-V4;
`bag_metrics.py` keys `odom_yaw_final_deg` and `path_m`), and change 1 shows where it comes from: while walking, the gyro
over-counts the true turn by a steady 1.0e-4 to 2.4e-4 rad/s. AMCL's model is a random walk,
$\sigma_\theta^2(L) = 2\alpha_2 s L$, whose spread grows as $\sqrt L$, while a drift grows as $L$. The two agree at one
length only, and the length that matters is the one over which the laser corrects the heading, about 1.25 m (25 updates,
derived in "What sets the width of the cloud" below). Twice the median drift at that length:

$$\alpha_2 = \frac{(2 \times 0.0026 \times 1.25)^2}{2 \times 0.05 \times 1.25} = 3.4 \times 10^{-4}\ \mathrm{rad^2/m^2},$$

and $2.7 \times 10^{-4}$ if matched at 1 m. The repository's 0.02 is about 60 times that in variance and 8 times in
standard deviation: a hand-set, wide value, not a matched one. I did not run missions with $3.4\times10^{-4}$. The third pass
below shows that the noise parameters act on the scatter, the smaller part of AMCL's error, so I expect little from it;
that expectation is untested.

#### The trap in this formula

$s$ is the distance between filter updates, which is `update_min_d` (or more, if scans arrive
less often than the robot covers `update_min_d`). Every spread above grows as $\sqrt s$ at a fixed distance walked. Halving
`update_min_d` from 5 to 2.5 cm with the same alphas cuts the noise AMCL injects per metre by $\sqrt 2$ (probe, 40 steps of
2.5 cm: sigma_x 5.0 to 3.5 cm, sigma_y 2.6 to 1.8 cm, sigma_theta 0.045 to 0.031 rad after 1 m) and doubles the number of
laser updates. The "upd" groups of the second batch therefore changed two things at once; to change only the update rate,
scale the alphas by the same factor as `update_min_d` the other way (alpha / 0.5 for half the step).

### Laser model: how much one scan pulls

The likelihood field model (*Probabilistic Robotics*, table 6.3) projects each beam end point $k$ into the
map from the particle's pose, looks up the distance $d_k$ to the nearest occupied cell, and multiplies

$$p(z \mid x, m) = \prod_k \left[ z_\text{hit}\, \frac{1}{\sqrt{2\pi}\sigma} e^{-d_k^2 / 2\sigma^2} + \frac{z_\text{rand}}{z_\text{max}} \right].$$

#### What AMCL computes instead

With one beam left in a scan and a one-column wall, the probe's weights follow
$1 + p_k^3$ with $p_k = z_\text{hit} e^{-d_k^2/2\sigma^2} + z_\text{rand}/z_\text{max}$ to four digits (ratio of the
best to the worst particle 1.1659 measured, 1.1664 predicted; stock $z_\text{hit} = z_\text{rand} = 0.5$, $\sigma = 0.2$ m,
$z_\text{max}$ = 10 m). For a whole scan, the weight is

$$w(x) \propto 1 + \sum_{k=1}^{K} p_k(x)^3 ,$$

a sum of cubes, without the Gaussian's normalising factor. This is the same heuristic as in ROS 1 `amcl`; it keeps the
filter from collapsing on one particle when the model is wrong (unmapped objects, a person walking past), and it changes
what the laser parameters mean.

#### Worked example: one scan's weights

120 beams (`max_beams`), all ending exactly on a wall: $p = 0.5 + 0.05 = 0.55$, $p^3 = 0.166$,
$w = 1 + 120 \times 0.166 = 21$. All ending 15 cm off: $p = 0.5\, e^{-0.15^2/0.08} + 0.05 = 0.43$, $p^3 = 0.078$, $w = 10.4$.
The perfect pose beats one 15 cm off by a factor 2, at most. With a product of 120 Gaussians the factor would be
$e^{120 \times 0.28} \approx 10^{14}$. In a real scan most beams hardly change their distance when the pose shifts (beams
along a wall parallel to the shift), so the real factor is smaller: on 90 walking scans of mission t0 the best particle in a
+-15 cm window had 1.15 times the mean weight (2.5 cm map, stock laser parameters).

#### One scan as a measurement

Fitting a quadratic to $\ln w$ over that window gives the width of an equivalent Gaussian
measurement, $L$, with $\ln w \approx \text{const} - \delta^2/2L^2$:

| laser parameters (2.5 cm map) | L along, median of 90 scans | L across |
|---|---|---|
| stock: sigma_hit 0.2, z_hit 0.5, z_rand 0.5, 120 beams | 27.9 cm | 27.8 cm |
| sigma_hit 0.1 | 22.7 cm | 25.2 cm |
| sigma_hit 0.1, z_hit 0.8, z_rand 0.2 | 21.9 cm | 24.8 cm |
| sigma_hit 0.05 | 27.7 cm | 39.2 cm |
| 240 beams | 27.4 cm | 27.4 cm |

Each scan says as much as a position sensor with 28 cm noise. Doubling the beams changes nothing, because the cube sum
grows with the beam count in its numerator and in its spread alike; a narrower sigma_hit helps a little until, at 5 cm,
most beams fall in the flat z_rand floor and the across-track width gets worse.

#### What sets the width of the cloud

Treat the cloud as a Gaussian with variance $P$ per axis (a Kalman view of a
particle filter, my simplification). Per update the motion model adds $Q = \alpha_3 s^2$ and the scan acts as a
measurement with variance $R = L^2$. At steady state, prediction then update returns the same $P$:

$$P = \left( \frac{1}{P + Q} + \frac{1}{R} \right)^{-1} \;\Rightarrow\; P^2 + QP - QR = 0 \;\Rightarrow\; P = \frac{-Q + \sqrt{Q^2 + 4QR}}{2} \approx \sqrt{QR} \quad (Q \ll R).$$

Go2 numbers: $Q = 0.05 \times (0.05\ \text{m})^2 = 1.25 \times 10^{-4}$ m^2 and $R = (0.279\ \text{m})^2 = 0.078$ m^2 give
$P = 3.1 \times 10^{-3}$ m^2, so $\sqrt P$ = 5.6 cm. The recorded clouds (table in "What the live filter does" below) are
5.0-5.7 cm wide across the track and 8.4-8.9 cm along it, so the model has the scale right and underestimates the along-track
width by a factor 1.6. Two consequences hold either way. The width goes as $Q^{1/4} R^{1/4}$: halving the alphas narrows
the cloud by 16 %, halving L by 29 %. And the correction gain per update is about $P/R$ = 0.04, so the laser needs roughly
25 updates (1.25 m of walking) to pull out an error the odometry made: AMCL is a slow low-pass filter on top of the odometry.

### Why AMCL sits behind the robot: two biases of a few centimetres

#### A half-cell shift of the map

In the single-beam test the probe's weight peaked where the beam end met the wall
column at $x = x_0 + i \cdot \text{res}$, the corner of map cell $i$, while map_server defines the cell's centre at
$x_0 + (i + \tfrac12)\,\text{res}$. AMCL looks up a point with $i = \lfloor (x - x_0)/\text{res} + \tfrac12 \rfloor$
(`MAP_GXWX` in `nav2_amcl/map/map.hpp`), which rounds to the nearest corner, not the nearest centre. To AMCL the
whole map lies half a cell toward $-x$ and $-y$, so the pose that makes the scan fit is shifted by
$-\text{res}/2$ in both. The probe sets the map's origin the way I remember nav2's `convertMap()` doing it (I did not have the
source), so I tested the shift live: a copy of the 2.5 cm map whose yaml origin is moved by +res/2 = +1.25 cm in x and y
should move AMCL's mean error by +1.25 cm in x and y. Over two sets of three missions it moved it by (+0.7, +1.2) and
(+0.9, +2.1) cm (round 2 of "Missions of this pass" below), so the live node has the same convention.

#### Ranges about 1 cm short

Placing every `/scan` end point of mission t0 with the ground-truth pose and measuring its signed
distance to the true obstacle surfaces (the obstacle list of `make_arena.py`) gives a mean of +1.1 cm on the free-space side,
falling with range: +1.42 cm (0.4-1.5 m), +1.19 (1.5-3 m), +1.04 (3-5 m), +0.81 cm (5-10 m), 122881 end points. The lidar's
noise is zero-mean (`sensors.xacro`, sigma 1 cm), but `pointcloud_to_laserscan` keeps the nearest point of each
angular bin, and several of the 16 rings fall into the 0.09-0.69 m height band. The minimum of $k$ samples of
$\mathcal N(0, \sigma^2)$ has mean $-c_k \sigma$ with $c_k$ = 0.56, 1.27, 1.59, 1.70 for $k$ = 2, 6, 11, 14. With the
lidar 0.31 m above the floor the band holds 14 rings at 1 m, 11 at 1.5 m, 6 at 3 m and 3 at 6 m, which predicts 1.7, 1.6,
1.3 and 0.85 cm short: the same trend and size. Short ranges make near walls look nearer, and since near walls catch the
most beams, the best-fitting pose moves toward them: back and to the right at A (walls behind and right), forward at B.

#### Measured offline

Likelihood peak relative to the true pose over 140 scans of mission t0, map frame (x, y) and along
the robot's heading; "synthetic" are the same poses with ranges ray-cast from the obstacle list, so without the range bias:

| map | scans | at A (x, y) cm | walking (x, y) cm | at B (x, y) cm | walking, along cm |
|---|---|---|---|---|---|
| 5 cm | real | -6.3, -4.9 | -2.9, -1.1 | +0.1, 0.0 | -3.0 |
| 2.5 cm | real | -3.8, -1.7 | -1.5, -1.0 | +0.2, -0.5 | -1.6 |
| 1.25 cm | real | -2.9, -1.1 | -0.7, -0.3 | +0.2, +0.1 | -0.8 |
| 2.5 cm, origin + res/2 | real | -2.5, -0.3 | -0.3, +0.3 | +1.6, +1.0 | 0.0 |
| 5 cm | synthetic | -3.1, -3.3 | -3.1, -1.3 | -2.3, 0.0 | -3.2 |
| 2.5 cm | synthetic | -2.7, -1.5 | -1.6, -0.6 | -1.0, -0.8 | -1.6 |
| 2.5 cm, origin + res/2 | synthetic | -1.2, -0.5 | -0.4, +0.7 | +0.4, +0.7 | +0.1 |

The walking bias halves with every halving of the cell (-3.0, -1.6, -0.8 cm along) and is the same without the range bias
(synthetic rows), so it is the map, not the lidar. Shifting the map origin by half a cell removes it offline (-1.6 to 0.0 cm).
The range bias shows at the two standing points, where the nearest walls are all on one side.

### What the live filter does: bias, not spread

The probe says each update is weak and the map pulls the peak a few centimetres. The missions say which of the two
matters. `bag_metrics.py` now also reports AMCL's mean error along and across the true heading, its mean error in map x
and y, its heading RMSE and its RMSE over the first 2 m (new keys `amcl_along_mean_cm`, `amcl_across_mean_cm`,
`amcl_x_mean_cm`, `amcl_y_mean_cm`, `amcl_yaw_rmse_deg`, `amcl_rmse_first2m_cm`; unit test
`test/test_bag_metrics.py`). For three baseline missions of this pass (base1-3, current defaults), after the first 2 m,
from the recorded `/amcl_pose` and `/particle_cloud` (scratch script `cloud.py`):

| Run | error along: mean, sd | error across: mean, sd | cloud sd along | cloud sd across |
|---|---|---|---|---|
| base1 | -2.0, 1.6 cm | +2.8, 1.8 cm | 8.9 cm | 5.7 cm |
| base2 | -2.9, 1.6 cm | +3.3, 1.9 cm | 8.4 cm | 5.6 cm |
| base3 | -2.1, 3.0 cm | +2.1, 2.2 cm | 8.9 cm | 5.2 cm |

Since $\text{RMSE}^2 = \text{bias}^2 + \text{sd}^2$ per axis, base1 has $2.0^2 + 2.8^2 = 11.8$ cm^2 of bias against
$1.6^2 + 1.8^2 = 5.8$ cm^2 of scatter: two thirds of AMCL's squared error is a constant offset. The particle cloud is 3 to 5
times wider than the scatter of its own mean, so AMCL's covariance (what `/amcl_pose` reports) is conservative, not
overconfident, at this point. This explains the second batch's experience in one line: the noise parameters (alphas, laser
sigma, particle count) act on the scatter, which is the smaller part; the map changes act on the bias.

The across-track bias (+2 to +3 cm, AMCL left of the robot) has one measurable source in the odometry. Over 0.2 m chords of
straight walking, the angle between heading and direction of travel of `/odom` differs from that of the ground truth by
-0.28, -0.40 and -0.18 degrees (base1-3; scratch `slip.py`): the odometry's x, y track turns about 0.3 degrees left of its
own heading compared with the truth. AMCL moves each particle by the odometry increment expressed in the particle's frame,
so the particles drift left by $\tan(0.3°) \approx 0.5$ cm per metre and the laser pulls them back with a time constant of
roughly $R/P$ updates. With $P \approx (5.6\ \text{cm})^2$ that is 25 updates or 1.25 m, so the drift holds a bias of about
0.5 x 1.25 = 0.7 cm (my estimate). That is a third of the measured bias at most. The odometry's scale is not the cause of
the along-track lag: `/odom` walked 1.0016 to 1.0039 times the true distance (base1-3), which would put AMCL ahead.
The rest I could not attribute. The along-track bias is close to the probe's value for the start pose at A
(-3.8 cm in x, 2.5 cm map) and decays slowly from there, so the start may carry it forward (my inference, not tested).

### Missions of this pass

How the runs were made (2026-11-28 23:16 to 2026-11-29 00:43, same machine): as in the second batch, a private copy of `up.sh` and `run_mission.sh` (fresh stack per mission,
logs and bags outside the repository, a slim bag without cameras and 3D points but with `/particle_cloud`), the defaults of
the previous passes throughout (`base_tf:=legs`, `gyro_bias:=false`, `ekf_yaw:=lidar`, the odo alphas, 2.5 cm map), every
AMCL variant a copy of `config/nav2_params.yaml` with only `amcl` keys changed and passed as `params_file:=`, the
baseline through the same argument with an unchanged copy. Groups of a round ran round-robin, each round starting one group
later. Load average 17 to 76 on 32 cores (`/proc/loadavg` at the start of each mission). Every one of the 43 missions of
this pass reached B. Columns: AMCL RMSE and max as in `bag_metrics.py`, mean and range over three missions; "first 2 m" the
RMSE over the first 2 m of path; "along" and "across" the mean error along and across the true heading (negative along =
behind the robot, positive across = to its left); x and y the mean error in the map frame.

Round 1, one group at a time against the defaults:

| Runs | Nav2 | AMCL RMSE cm | AMCL max cm | first 2 m cm | along cm | across cm | x cm | y cm | updates | ATE cm | to B m |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base1-3 (defaults) | 3/3 | 5.63 (5.1-6.0) | 11.97 (10.3-14.0) | 8.9 | -3.3 | 2.6 | -4.1 | -0.4 | 166 | 2.07 | 0.25 |
| settle1-3 (10 standing updates) | 3/3 | 5.50 (5.2-5.8) | 11.73 (11.3-12.3) | 8.5 | -3.1 | 2.0 | -3.6 | -0.7 | 173 | 1.67 | 0.26 |
| map1251-3 (1.25 cm map) | 3/3 | 5.37 (5.1-5.6) | 10.73 (9.5-12.4) | 8.1 | -2.5 | 3.2 | -3.6 | 0.7 | 163 | 2.23 | 0.26 |
| laser1-3 (sigma_hit 0.1, z_hit 0.8, z_rand 0.2) | 3/3 | 6.13 (5.4-6.7) | 12.97 (12.8-13.1) | 10.5 | -3.2 | 3.0 | -3.9 | 0.0 | 162 | 2.73 | 0.27 |
| part1-3 (particles 1500-4000) | 3/3 | 5.00 (4.8-5.2) | 11.97 (10.0-15.9) | 7.9 | -3.0 | 2.5 | -3.7 | -0.2 | 163 | 2.23 | 0.26 |

settle is `go_to_goal.py --settle 10` (new option): ten `request_nomotion_update` calls before the goal, each answered by
a standing laser update. laser and part repeat the second batch's groups of the same name, now on top of change 3 and the
2.5 cm map.

What I read from it. The laser group is worse on both scores; the probe gave it little to win: its equivalent
width is 21.9 against 27.9 cm, an 11 % narrower cloud by the $R^{1/4}$ rule, and nothing for the bias. settle and
part are within the spread of the baseline; part ties it on the max (11.97 cm) and so does not pass. settle passes on both
means by 0.13 and 0.24 cm, but the start-error numbers in the tips below show why it cannot help when AMCL starts from the
true pose, so I did not take a 0.1 cm difference as evidence. The 1.25 cm map lowers both scores and shifts the mean error
by (+0.5, +1.1) cm in x and y, the sign and size of half a 2.5 cm cell minus half a 1.25 cm cell (+0.6 cm).

Round 2, half-cell shift (`arena_fine.pgm` with the yaml origin moved by +1.25 cm in x and y), twice, and a repeat of the
two closest groups of round 1:

| Runs | Nav2 | AMCL RMSE cm | AMCL max cm | first 2 m cm | along cm | across cm | x cm | y cm | updates | ATE cm | to B m |
|---|---|---|---|---|---|---|---|---|---|---|---|
| ref1-3 (defaults) | 3/3 | 5.30 (4.8-5.9) | 11.87 (11.0-12.3) | 8.5 | -3.0 | 2.2 | -3.4 | -0.6 | 164 | 2.03 | 0.26 |
| shift1-3 | 3/3 | 5.27 (4.7-6.0) | 10.97 (9.6-12.6) | 8.5 | -1.8 | 2.7 | -2.7 | 0.6 | 164 | 2.17 | 0.28 |
| ref_c1-3 (defaults) | 3/3 | 5.20 (4.7-5.5) | 11.00 (9.0-13.1) | 8.9 | -3.4 | 1.3 | -3.2 | -1.4 | 163 | 2.30 | 0.25 |
| shift_c1-3 | 3/3 | 4.57 (4.5-4.6) | 11.13 (11.0-11.3) | 7.1 | -1.6 | 2.5 | -2.3 | 0.7 | 163 | 1.63 | 0.27 |
| ref_b1-3 (defaults) | 3/3 | 5.63 (4.8-6.5) | 11.97 (11.9-12.1) | 9.1 | -3.7 | 2.0 | -3.9 | -1.1 | 164 | 1.90 | 0.24 |
| map125_b1-3 (1.25 cm map) | 3/3 | 4.23 (3.8-4.7) | 10.27 (9.4-11.5) | 6.8 | -2.0 | 2.0 | -2.5 | 0.0 | 164 | 2.50 | 0.26 |
| part_b1-3 (particles 1500-4000) | 3/3 | 5.43 (4.8-5.8) | 11.57 (11.0-12.6) | 9.6 | -3.5 | 2.0 | -3.7 | -0.9 | 162 | 2.27 | 0.27 |

(ref with shift, ref_c with shift_c, and ref_b with map125_b and part_b were interleaved.) The shift does what the
probe said: the along-track mean goes from -3.0 and -3.4 to -1.8 and -1.6 cm. Its RMSE gain is 0.03 cm in one set and
0.63 cm in the other, and the max is 0.11 cm worse in the second set, so it fails the rule there. It also moves map_server's
map, and with it the global costmap, by 1.25 cm against the world, which a planner does not notice but which is a hack.
The 1.25 cm map repeats its round-1 result more strongly: 4.23 against 5.63 cm RMSE, every run below the best
baseline run of its set. Over its six missions it is 4.80 cm RMSE and 10.50 cm max, against 5.44 cm and 11.70 cm over the
twelve baseline missions of this pass. part repeats as a tie.

Cost of the 1.25 cm map, sampled 15 s after the goal was sent: `planner_server` 23.4 % CPU and 95 MB resident against
13.8 % and 48 MB on the 2.5 cm map, `amcl` 56 against 36 MB (`ps`, map125_b1 and part_b1). AMCL's likelihood field takes
0.55 s to build at 1.25 cm against 0.12 s at 2.5 cm (probe, `/usr/bin/time`). The global costmap has 915 200 cells.

### Final check from the repository's install

With `nav.launch.py` defaulting to `maps/arena_xfine.yaml` (1.25 cm, written by `make_arena.py`), three missions with no
launch arguments at all (F) interleaved with three on the previous default (O: `map:=.../arena_fine.yaml`), both through
the repository's `install/` (AMCL parameters from its `config/nav2_params.yaml`, unchanged in this pass):

| Run | Nav2 | path m | AMCL RMSE cm | AMCL max cm | first 2 m cm | along cm | across cm | updates | ATE cm | RPE % | EKF yaw deg | to B m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| F1 | succeeded | 11.53 | 5.0 | 11.1 | 8.8 | -2.1 | 2.3 | 165 | 2.4 | 2.21 | 1.45 | 0.27 |
| F2 | succeeded | 11.44 | 5.1 | 11.4 | 9.2 | -3.2 | 1.1 | 161 | 2.4 | 1.74 | 1.20 | 0.26 |
| F3 | succeeded | 11.41 | 4.7 | 9.4 | 7.3 | -2.8 | 2.1 | 162 | 2.3 | 2.18 | 1.20 | 0.26 |
| 1.25 cm, mean | 3/3 | 11.46 | 4.93 | 10.63 | 8.4 | -2.7 | 1.8 | 163 | 2.37 | 2.04 | 1.28 | 0.26 |
| O1 | succeeded | 11.53 | 5.0 | 10.8 | 8.9 | -3.0 | 1.9 | 160 | 1.6 | 1.81 | 1.02 | 0.25 |
| O2 | succeeded | 11.57 | 4.6 | 10.4 | 7.4 | -2.8 | 1.9 | 163 | 1.4 | 1.85 | 1.01 | 0.27 |
| O3 | succeeded | 11.49 | 6.2 | 12.0 | 9.3 | -3.6 | 3.3 | 162 | 2.0 | 1.71 | 0.92 | 0.27 |
| 2.5 cm, mean | 3/3 | 11.53 | 5.27 | 11.07 | 8.5 | -3.1 | 2.4 | 162 | 1.67 | 1.79 | 0.98 | 0.26 |

Better on both means again, by 0.34 and 0.44 cm, but this set alone shows nothing: the 2.5 cm mean (5.27 cm) is carried
by O3 (6.2 cm), and without O3 the O runs average 4.80 cm, below F's 4.93. The difference is within the spread of three
missions. The decision rests on the aggregate: over all nine 1.25 cm missions (map1251-3, map125_b1-3, F1-3) AMCL is
4.84 cm RMSE and 10.54 cm max, against 5.41 and 11.58 cm over the fifteen 2.5 cm missions run beside them (base, ref,
ref_c, ref_b, O); Welch's t-test p = 0.033, bootstrap 95 % interval of the RMSE difference -1.03 to -0.13 cm (20000
resamples of the result files in `/tmp/open_97/res/`). Success 9/9 and 15/15. The odometry columns do not depend on
the map; F's higher ATE is run-to-run spread of the lidar odometry (1.4 to 3.4 cm over the 42 scored missions of this pass).

### Tips that would have saved me time

- Score bias and scatter separately. RMSE alone hides which one you moved. A parameter that acts on noise (alphas,
  `sigma_hit`, particles) cannot remove a constant offset; if `amcl_along_mean_cm` and `amcl_across_mean_cm` are most of
  the RMSE, look at the map, the sensor and the odometry's consistency, not at the filter's noise.
- The alphas are variances per squared motion, and they are per update. The noise per metre is
  $\sqrt{\alpha_3 s}$ with $s$ = `update_min_d`. Change `update_min_d` and you change the motion noise too. Check any
  alpha set with the probe's motion mode before a mission: it takes a second.
- The laser weight is a sum of cubes, not a product. One scan moves the weights by 15 % across +-15 cm; do not expect
  `sigma_hit` to behave as the noise of a Gaussian, and do not expect more beams to sharpen the filter (240 beams gave the
  same 27 cm equivalent width as 120). The repeated updates do the work, which is why AMCL needs the robot to move.
- `min_particles` is the particle count while tracking. Every `/particle_cloud` of base1 and part1 held exactly
  `min_particles` + 1 particles (501 and 1501): KLD sampling drops to the minimum as soon as the cloud is compact. Raising
  `max_particles` alone changes nothing after the start.
- The map is half a cell off inside AMCL. AMCL rounds a point to the nearest cell corner. At 5 cm that is a 2.5 cm
  shift in x and y, the size of the odometry's whole ATE. Either use fine cells or shift the origin given to AMCL by
  half a cell (the shift groups above).
- `pointcloud_to_laserscan` makes ranges short. It keeps the nearest point per angular bin, so with several rings
  in the height band the scan is biased short by about one noise sigma of the lidar. A narrower height band (fewer rings)
  or a range offset would reduce it; I did not test either.
- Initialising AMCL from ground truth flatters the start. With the cloud centred on the truth, standing laser updates
  (`request_nomotion_update`) can only move it toward the biased peak: settle1 went from (-2.7, -0.6) to (-1.3, -5.0) cm
  in the 12 updates before it had moved 3 cm, while its cloud shrank from 20.9 to 12.3 cm sd. On a real robot, where the initial pose is a
  click in RViz, the same updates are what pull a 20 cm guess in; there they are worth the second they take.
- A healthy run on this stack: `amcl_updates` 160-175 for the 11.7 m A-to-B walk (one per 5-7 cm), AMCL heading RMSE
  about 1 degree, cloud sd 5-9 cm, error largest in the first 2 m (7-10 cm RMSE). A run where the across-track
  mean grows along the path, or `amcl_updates` far below 160, points at the odometry heading (the second batch's
  odo1-3) or at a scan that does not reach AMCL.

### Why a few centimetres of bias matter further down

Nav2 stops when AMCL puts the robot within `xy_goal_tolerance` (0.25 m) of B, so the true stop is the tolerance plus
AMCL's error at the end, in whatever direction the bias points; the README's w3 stopped 0.34 m from B for that reason.
A random error averages out over a path; a bias does not. It moves every pose by the same vector, and anything built from
those poses inherits it. If a second session were mapped while localising this way and compared with the first, every wall
would show a 1-2 cm "change" that belongs to the localiser, not the world (my inference; not run). A footstep
planner placing feet near a step edge from this pose would be off by the same amount. The random part is what the
filter's covariance describes; the bias is invisible to it, which is why it has to be measured against ground truth, as
here, or against surveyed points on hardware.

### Kept settings of this pass

| Setting | where | before | now |
|---|---|---|---|
| Nav2 and AMCL map | `launch/nav.launch.py` `map`, `scripts/make_arena.py` `XFINE_RES` | `maps/arena_fine.yaml`, 2.5 cm | `maps/arena_xfine.yaml`, 1.25 cm (`map:=.../arena_fine.yaml` restores it) |
| standing AMCL updates | `scripts/go_to_goal.py --settle N`, `SETTLE` | none | option added, default 0 |
| AMCL laser model, particles, alphas, update thresholds | `scripts/make_nav2_params.py` | as in "Kept settings" above | unchanged |

The 5 cm `arena` and 2.5 cm `arena_fine` maps are byte-identical to before (md5 checked after regenerating) and stay in
the package; project 10 loads `arena_fine` by name.

### Still open

- The across-track bias, +1 to +3 cm in every run, does not depend on the map (it stayed at +2.0 cm in map125_b against
  +2.0 in ref_b). The odometry's heading-versus-track mismatch explains a third of it at most. A test: rotate `/lidar_odom`'s
  x, y increments by +0.3 degrees in `lidar_odom.py` (or fuse its yaw with a small offset) and see whether the across mean
  drops by about 0.7 cm. Refuted if it does not move.
- The along-track bias is about half what it was (-1.2 cm mean after the first 2 m in map125_b against -2.7 in ref_b, `cloud.py`) but
  not zero. Combining the 1.25 cm map with the half-cell origin shift would remove the remaining 0.6 cm of the index
  convention; I did not run it, because the shift moves the costmap as well. A cleaner fix is in AMCL's map conversion,
  which is upstream code.
- The ranges are 0.8 to 1.4 cm short because `pointcloud_to_laserscan` keeps the nearest of several noisy rings. A
  narrower height band in `config/scan.yaml`, or a mean instead of a minimum per bin, would remove it; not tested, and the
  band is shared with the costmaps, which need the low obstacles.
- The steady-state model predicts the cloud's width across the track (5.6 against 5.0-5.7 cm) but not along it (5.6 against
  8.4-8.9 cm). I do not know why the along-track cloud is wider.
- On hardware none of these numbers transfer as they are: a real map comes from SLAM with its own errors larger than half
  a 1.25 cm cell, the lidar's noise and the scan conversion differ, and the initial pose is not the truth, which is where
  `--settle` earns its place.

### Files changed in this pass

All in `src/go2_nav_sim/`:

- `scripts/make_arena.py`: `XFINE_RES`, writes `maps/arena_xfine.{pgm,yaml}` (new); docstring now gives the half-cell
  cause. `launch/nav.launch.py`: default map `arena_xfine.yaml`.
- `scripts/bag_metrics.py`: `track_split()` and six AMCL keys (along, across, x, y means, heading RMSE, first 2 m RMSE).
- `scripts/go_to_goal.py`: `--settle N` (`parse_args()`, `settle_updates()`), default 0; `package.xml`: `std_srvs`.
- Tests: `test/test_bag_metrics.py` (new), `test/test_go_to_goal_args.py` (new), `test/test_arena.py` (the 1.25 cm map
  against the obstacle list and against the 2.5 cm map: 0.019 % of sub-cells differ).

The repository's `install/` has symlinks per file, so `maps/arena_xfine.{pgm,yaml}` got the same symlinks by hand in
`install/go2_nav_sim/share/go2_nav_sim/maps/`, as `arena_fine` did in the second batch.

`/usr/bin/python3 -m pytest -q src/go2_nav_sim/test` (ROS sourced): 31 passed, 3 skipped.

Tools of this pass that are not in the repository, in `/tmp/open_97/` (gone after a reboot): `probe/probe.cpp` and
`probe/export_scans.py` (the AMCL probe and its input), `cloud.py` (cloud width against error), `slip.py` (heading against
track), `start_err.py` (error before the robot moves), `table.py` (the tables above).

At the end of this pass, out of date elsewhere: the README, chapter 10 and the "Kept settings" table of the second batch named
the 2.5 cm (or the 5 cm) map as the one the stack navigates on. The 2026-11-29 docs pass updated the README and chapter 10
("Out of date elsewhere when this pass ended" in the fourth pass); the "Kept settings" table records that batch's choice and
is left as it was. The current map is `maps/arena_xfine.yaml`, 1.25 cm (`nav.launch.py`).

## Fourth pass: the foot contact, AMCL's own map, and corrections

This pass follows up a review of the first three. It corrects four statements above (the bias estimate "made the lidar
odometry worse", the odometry gain of `legs`, the derivation of alpha2, and a 1.25 cm map figure quoted from its best set),
adds the derivations of changes 1 to 3 in their sections, finds where the trunk transform's last 1.2 cm comes from, and
tests two candidate defaults: `foot_radius:=0.008` and AMCL on its own half-cell-shifted map. Neither became a default.

### How the runs were made

2026-11-29, 01:17 to 02:01, same machine, load average 12 to 61 on 32 cores (`/proc/loadavg` at each start). The overlay
`/tmp/open_97/install` built from this pass's `src/go2_nav_sim`; per mission a fresh stack through a private copy of
`up.sh` that passes `SIM_ARGS` and `NAV_ARGS` to the launch files, a bag with `/joint_states` and `/diagnostics` added,
then `bag_metrics.py` (`/odom` and `--odom /lidar_odom`) and `trunk_eval.py`, as in the first batch. Groups ran
round-robin, each round starting one group later. 21 missions, all reached B; three (D1, R1, H1) are discarded (tips). The
contact experiments ran the simulator alone, standing, with `gz topic` and `gz physics` against the live world.
### Where the 1.2 cm comes from

The picture first. A foot in Gazebo is a sphere of radius 0.02 m whose contact with the floor is a stiff spring
(`kp` 1e4 N/m, `kd` 1 N s/m in the upstream `go2_description`). If the spring carried the robot, each foot centre would sit
2 cm minus the spring's compression above the floor. The recorded missions put the foot centres 0.8 cm up instead (scratch
`foot_z.py`: `/odom_gt` pose applied to the foot positions from TF; D1 of this pass: 0.76 and 0.78 cm for the two lowest
feet standing, 0.75 and 0.78 cm for the stance pair walking). Two explanations predict different things: a soft spring
sinks more under more load, a geometric stop does not.

The spring first. The robot's mass, read from the SDF that Gazebo loads (`gz sdf -p` of the processed xacro), is the
trunk's 6.922 kg plus four legs of 0.678 + 1.152 + 0.214 = 2.044 kg: 15.10 kg. (Reading masses from the xacro text gives
20.1 kg, because it counts a 5 kg `load_link` that the upstream file has commented out.) Standing on four feet, each foot
carries $F = 15.10 \times 9.81 / 4 = 37.0$ N, and a spring of $k_p = 10^4$ N/m compresses by

$$\delta = \frac{F}{k_p} = \frac{37.0\ \mathrm N}{10^4\ \mathrm{N/m}} = 3.7\ \mathrm{mm},$$

7.4 mm on two feet. Neither is the 12 mm measured.

Then I asked Gazebo directly. `gz topic -e /gazebo/arena/physics/contacts` prints every contact with its penetration depth.
On a standing robot (simulator alone, `sim.launch.py`, domain 97) over 2 s of messages:

| setting | foot sphere depth | calf box in contact | foot centre above the floor |
|---|---|---|---|
| as built | 12.17 mm | 23 % of foot contacts | 7.8 mm |
| ODE iterations 50 to 200 (`gz physics -i 200`) | 12.15 mm | 18 % | 7.9 mm |
| gravity halved (`gz physics -g 0,0,-4.905`) | 12.31 mm | 16 % | 7.7 mm |
| gravity times 1.5 | 12.13 mm | 27 % | 7.9 mm |
| foot `max_vel` 100 m/s (overlay build) | 3.66 mm | 0 | 16.3 mm |
| foot `kp` 1e5 N/m (overlay build) | 1.14 mm | 0 | 18.9 mm |

Two findings. The depth does not change with the load (12.31 mm at half gravity, 12.13 mm at 1.5 times), so the spring is
not what holds the robot. And a second collision touches the floor: the calf link's own collision box, 0.213 x 0.016 x
0.016 m along the calf, whose end face sits at the foot centre. With the calves 60 to 65 degrees from vertical in this
stance (scratch `calf_angle.py`, from TF and `/odom_gt`), the lowest corner of that end face is 7.0 to 7.3 mm below the foot
centre. The sphere sinks until that corner reaches the floor, and the box's contact, with the SDF default stiffness
(1e12, effectively rigid), carries the trunk. The depth is then set by geometry: 20 mm minus the corner's 7-8 mm.

Why the sphere's spring gives way is the `max_vel` row. SDF's per-surface `max_vel` (default 0.01 m/s) truncates the
velocity with which the solver pushes a penetrating contact back out. Raising it to 100 m/s for the feet made the sphere
carry the load: 3.66 mm, the 3.7 mm the spring predicts, and no calf contact. Raising `kp` tenfold at the default `max_vel`
also lifted the feet (1.14 mm, against 0.37 mm for the spring alone); I could not derive that number, because the ODE
source is not on this machine and I did not want to guess its truncation rule. The ODE solver itself is ruled out as far
as iterations go (12.15 against 12.17 mm). I did not vary the step size or `contact_surface_layer`.

Three ways to make the transform right, and the one I took:

- Change the contact (`max_vel` or `kp` on the feet in `go2_nav.xacro`). This changes the robot for every chapter: the trunk
  stands 1.5-1.6 cm higher (`/odom_gt` z 0.231 and 0.230 m against 0.215 m standing in V1), the gait meets the floor differently, and the
  numbers recorded across the tutorial would need re-running. Not done here.
- Leave the transform 1.2 cm high. The band then sits 1.2 cm lower than its comment says (below).
- Tell `trunk_tf.py` the radius the simulator really has: `sim.launch.py foot_radius:=0.008`. A launch argument rather than
  a new node default, because 0.02 m is the right geometric value for the node on other ground and on hardware, where the
  rubber foot compresses by its own amount; the simulator's number lives in the simulator's launch file.

#### Measured: `foot_radius` 0.008 against 0.02

Interleaved with the defaults (D: `foot_radius` 0.02) on the same overlay, no other argument changed:

| Runs | Nav2 | AMCL RMSE cm | AMCL max cm | height error cm | scan on map | ATE cm | to B m |
|---|---|---|---|---|---|---|---|
| D2-4 (0.02) | 3/3 | 4.97 (4.7-5.2) | 10.83 (10.1-11.5) | +1.2 | 78.58 % | 1.87 | 0.26 |
| R2-4 (0.008) | 3/3 | 5.13 (4.9-5.3) | 12.07 (11.7-12.6) | 0.0 (RMSE 0.1) | 78.43 % | 2.40 | 0.26 |

The transform is now right to the millimetre (height error 0.0 cm mean, 0.1 cm RMSE). The missions are not better: AMCL
RMSE and maximum are 0.16 and 1.24 cm higher (Welch p = 0.43 and 0.07) and ATE 0.5 cm higher (p = 0.42). I do not see a
mechanism by which 1.2 cm of band height would cost AMCL a centimetre, and with p = 0.07 on the maximum I would not claim
one. The rule of this report is still the rule: not better at 3+3, so the default stays 0.02 and `foot_radius:=0.008` is
there for anyone who needs the trunk height itself (a footstep planner, a terrain map built in `base_footprint`).

#### The standing gyro offset has the same cause

Change 1 found the gyro over-counting the turn while standing by 1.6e-4 to 1.3e-3 rad/s, more than while walking. The calf
box touches and leaves the floor many times a second (16 to 27 % of contact messages above), each time a small impact on
a rigid contact. Hypothesis: those impacts rattle the trunk about its vertical axis, and the 100 Hz gyro turns the rattle
into a mean offset. It is refuted if the offset stays when the box no longer touches. Simulator alone, robot standing, mean
z rate against the `/odom_gt` yaw rate over 40 s of sim time after 10 s of settling (scratch `gyro_still.py`, two starts
each, alternated):

| contact | calf box in contact | mean z rate | `/odom_gt` yaw rate | offset |
|---|---|---|---|---|
| as built | 24 % | +3.28e-4 rad/s | +3.99e-5 rad/s | +2.88e-4 rad/s |
| foot `max_vel` 100 | 0 | -1.31e-4 | -1.09e-4 | -2.16e-5 |
| as built | 24 % | -1.09e-4 | -1.95e-5 | -8.91e-5 |
| foot `max_vel` 100 | 0 | -1.17e-4 | -1.10e-4 | -6.67e-6 |

With the box off the floor the offset drops to 0.7e-5 to 2.2e-5 rad/s, 4 to 40 times smaller, and is near what 4000
samples of the URDF's noise leave in a mean ($2\times10^{-4}/\sqrt{4000} = 3.2\times10^{-6}$ rad/s). Two starts per setting
is a small sample, and the two as-built runs differ in sign, so I read this as support for the hypothesis, not proof. If it
holds, it explains change 1: the offset a bias estimator learns standing is a contact artefact that changes from start to
start, and it is not the 1.0-2.4e-4 rad/s seen while walking, whose source I did not trace. On a real robot the lesson
carries over in a different form: a bias learned while the robot stands on a vibrating or rocking base (motors holding a
stance) is the bias of that state, and it should be checked against a still period with the motors off.
### AMCL on its own half-cell map

The third pass rejected the half-cell origin shift because it moves map_server's map, and with it the global costmap,
against the world. There is a cleaner place for it. AMCL reads its map from the topic in its `map_topic` parameter
(`map_topic_` in `nav2_amcl/amcl_node.hpp`, default `map`), so it can get a copy of its own while the costmaps keep `/map`.
`half_cell_map.py` (new) subscribes to `/map` and republishes it, latched, on `/amcl_map` with the origin moved by
+res/2 in x and y; `nav.launch.py amcl_half_cell:=true` starts it and hands Nav2 a copy of the parameter file with only
`amcl.map_topic` changed (`amcl_on_own_map()`). It works on any map on `/map`, a SLAM map included, which a copied yaml
file would not. Why +res/2 removes the bias, in one line: AMCL's index of a point is
$\lfloor (x - x_0)/\text{res} + \tfrac12 \rfloor$, so the centre of map_server's cell $i$, $x_0 + (i + \tfrac12)\,\text{res}$,
lands on AMCL's border between cells $i$ and $i+1$; with $x_0$ moved by $+\text{res}/2$ it lands in the middle of cell $i$
(unit test `test_half_cell_shift_moves_only_the_origin`).

The point of doing this is cost. The 1.25 cm map doubles `planner_server`'s memory, and the cost grows with area. Sampled
25 s after the goal was sent (this pass, `ps`, lifetime-average CPU): `planner_server` 17.6-20.2 % CPU and 93-95 MB
resident on the 1.25 cm map (D2-7, X1-3), 9.6-10.7 % and 47-48 MB on the 2.5 cm map (H2-7); `amcl` 55-58 MB against
35-36 MB. The global costmap has 915 200 cells at 1.25 cm and 228 800 at 2.5 cm, so the planner's extra 46 MB is about
67 bytes per extra cell. A 100 m x 100 m site at 1.25 cm is $(100/0.0125)^2 = 6.4\times10^7$ cells; at the same 67 bytes
that is about 4.3 GB for the planner alone, against 1.1 GB at 2.5 cm and 0.27 GB at 5 cm (linear extrapolation, my
inference; not run). A fix inside AMCL that lets the costmap stay coarse is what scales.

#### Measured: three groups against the defaults

Interleaved, round-robin, same overlay: D the defaults (1.25 cm map for both), H Nav2 on the 2.5 cm map with
`amcl_half_cell:=true` (AMCL on the shifted 2.5 cm copy), X the 1.25 cm map with `amcl_half_cell:=true`. After the first
round of three looked like a clear win for H, I ran three more D/H pairs (D5-7, H5-7), because the same thing had happened
with change 2's odometry gain.

| Runs | Nav2 | AMCL RMSE cm | AMCL max cm | first 2 m cm | along cm | across cm | x cm | y cm | ATE cm | to B m |
|---|---|---|---|---|---|---|---|---|---|---|
| D2-4 | 3/3 | 4.97 (4.7-5.2) | 10.83 (10.1-11.5) | 7.8 | -2.4 | +2.8 | -3.3 | +0.3 | 1.87 | 0.26 |
| H2-4 | 3/3 | 4.67 (4.4-5.0) | 8.97 (8.3-10.1) | 6.7 | -1.6 | +2.4 | -2.4 | +0.6 | 2.53 | 0.26 |
| X1-3 | 3/3 | 4.57 (4.2-4.8) | 12.27 (10.3-13.9) | 7.4 | -1.8 | +2.3 | -2.6 | +0.3 | 2.23 | 0.26 |
| D5-7 | 3/3 | 4.30 (3.9-4.8) | 9.10 (7.6-10.7) | 7.0 | -1.8 | +1.2 | -1.9 | -0.7 | 2.33 | 0.27 |
| H5-7 | 3/3 | 5.80 (5.6-6.0) | 10.60 (10.0-11.2) | 7.9 | -1.8 | +3.8 | -3.5 | +1.4 | 2.27 | 0.27 |
| D2-7 | 6/6 | 4.63 (3.9-5.2) | 9.97 (7.6-11.5) | 7.4 | -2.1 | +2.0 | -2.6 | -0.2 | 2.10 | 0.27 |
| H2-7 | 6/6 | 5.23 (4.4-6.0) | 9.78 (8.3-11.2) | 7.3 | -1.7 | +3.1 | -2.9 | +1.0 | 2.40 | 0.26 |

(D1, R1 and H1 are left out: a stray TF publisher, see the tips below.) The second round reversed the first. Over 6+6,
H is 0.60 cm worse in RMSE (Welch p = 0.11) and 0.19 cm better in the maximum (p = 0.81). The shift did move the mean error
the predicted way in y: +1.2 cm (p = 0.028), where the half-cell model predicts +0.625 cm (H removes the 2.5 cm map's
half-cell bias, D still carries the 1.25 cm map's 0.625 cm). In x it moved by -0.3 cm, against the same +0.625 predicted,
and the across-track mean grew from +2.0 to +3.1 cm. So at 2.5 cm cells something other than the index convention
dominates what is left, and the coarser likelihood field costs more than the shift gains. X passed the RMSE and failed
the maximum in its only round, so it was not repeated.

Kept: the option, default `AMCL_HALF_CELL = 'false'`, with the 1.25 cm map for both as before. What I take from it: the
half-cell bias is real and the fix is correct (the y shift), but on this map it is not the largest remaining bias, and the
third pass's offline probe, which predicted a near-zero along-track bias at 2.5 cm with the shift, overstated what the live
filter gains. On a large site where 1.25 cm is not affordable, `amcl_half_cell:=true` on a 2.5 or 5 cm map is the
cheap correction to try first; measure it there.
### Tips from this pass

- Count your TF publishers before you trust a run. Three of my first four missions (D1, R1, H1) had a TF height error of
  1.4-1.8 cm with 0.3-0.5 cm of jitter while standing, where 1.2 cm and 0.03-0.06 cm were expected. The tell was the rate:
  `base_footprint -> base_link` arrived at 200 Hz in the bag instead of 50 Hz. Two `trunk_tf.py` processes from the overlay
  builds of the contact experiment were still running and publishing the same edge. `scripts/stop.sh` stops only processes
  whose command line matches `install/go2_nav_sim/lib/go2_nav_sim/`, and those overlays lived elsewhere. Check with
  `ros2 topic info /tf -v` (publisher count) or the per-edge rate in a bag, stop strays by their process id, and discard the
  runs they touched; I reran all three.
- Ask the physics engine before you model it. `gz topic -e /gazebo/<world>/physics/contacts -d 2` lists every contact with
  its depth and the two collisions involved; it took a minute to see that a calf box, not the foot, was carrying the robot.
  `gz physics -g 0,0,-4.905` halves gravity at run time: a quantity that does not move with the load is not a spring.
- Read masses from what Gazebo loads (`xacro ... > r.urdf; gz sdf -p r.urdf`), not from the xacro text, where commented-out
  links look like real ones.
- `ps -o %cpu` is the average since the process started, not the current load. The CPU figures here are sampled 25 s after
  the goal was sent, so they compare processes of the same age only.
- robot_localization fills in a default process noise when `process_noise_covariance` is absent. Read the covariance your
  filter publishes against the real error before anyone downstream uses it; here it was three to four times too large and
  sawtoothed with the lidar rate.
- A launch argument that only some nodes read is a trap. `base_tf` has to match in two launch files; `lidar_odom.py` now
  says so at start-up instead of letting the scan fill with floor hits.

### Files changed in this pass

All in `src/go2_nav_sim/`:

- `scripts/half_cell_map.py` (new): `/map` to `/amcl_map` with the origin moved by half a cell. `CMakeLists.txt` installs it.
- `launch/nav.launch.py`: `amcl_half_cell` (default `false`), `amcl_on_own_map()`, the Nav2 include moved into an
  `OpaqueFunction`.
- `launch/sim.launch.py`: `foot_radius` (default `0.02`), passed to `trunk_tf.py`.
- `scripts/lidar_odom.py`: `band_warning()` and a one-time start-up check (`check_band()`, parameter `standing_height`).
- Comments: `config/scan.yaml` (the band is 0.078-0.678 m above the floor with the default radius; IMU orientation is
  noise-free in Gazebo), `launch/estimation.launch.py` (`GYRO_BIAS`), `scripts/make_nav2_params.py` (alpha3 derived, the
  other alphas set by hand), `scripts/make_arena.py` (the aggregate 4.84 against 5.41 cm). `config/nav2_params.yaml` is
  unchanged.
- Tests: `test/test_frames_and_maps.py` (new): the band warning for the four `base_tf` combinations, the half-cell copy
  against AMCL's index rule, and the parameter rewrite changing nothing but `amcl.map_topic`.

The repository's `install/` lacked the `trunk_eval.py` link that `CMakeLists.txt` installs, so `ros2 run go2_nav_sim
trunk_eval.py` failed there; I added it and the `half_cell_map.py` link by hand in `install/go2_nav_sim/lib/go2_nav_sim/`.
A `colcon build` makes the same ones. One mission from the repository's own install with no launch arguments (REPO1,
02:02, load 56): succeeded, ATE 1.7 cm, AMCL 5.0 cm RMSE and 12.6 cm max, 0.27 m from B, height error 1.2 cm, TF edge at
50 Hz, and the start-up line `height band 0.09-0.79 m in base_footprint, base_link at z = 0.228 m`.

`/usr/bin/python3 -m pytest -q src/go2_nav_sim/test` (ROS sourced): 37 passed, 3 skipped.

Scratch tools of this pass, not in the repository, in `/tmp/open_97/c4/tools/` and `/tmp/open_97/phys/`: `imu_yaw.py`,
`imu_yaw2.py` (gyro integrals and the EKF yaw covariance from a bag), `worked_height.py`, `hz.py` (TF rate per edge),
`table.py`, `depth.py` (contact depths from `gz topic`), `calf_angle.py`, `gyro_still.py`, and the two overlay builds with
changed foot contacts (`src_maxvel`, `src_kp1e5`).

Out of date elsewhere when this pass ended: the README and chapters 5, 8, 9 and 10 quoted the constant 0.426 m, the old
bands, `maps/arena.yaml` as the navigation map, yaw from the IMU rate only, stock AMCL alphas and the w1-w3 numbers. A docs
pass on 2026-11-29 updated them from new runs on the current defaults (`docs/runs/run_n1.json` to `run_n3.json`).

### Still open after this pass

- Why a tenfold `kp` at the default `max_vel` lifts the foot to 1.14 mm rather than the spring's 0.37 mm, and whether the
  step size or `contact_surface_layer` matter: needs the ODE contact code, not on this machine.
- The standing gyro offset with and without the calf contact rests on two starts per setting; ten would settle it.
- The walking gyro offset of 1.0-2.4e-4 rad/s has no traced source; it sets `/odom`'s heading drift.
- AMCL keeps about -2 to -3 cm in x and +2 to +3 cm across the track after the half-cell fix; the range bias of the third
  pass and the odometry's heading-versus-track mismatch are the candidates, untested.
- The derived alpha2 (3.4e-4) has not been run.
