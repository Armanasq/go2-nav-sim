# 8. Robot and sensors

| | |
|---|---|
| Goal | Find every simulated sensor in TF, see each one in RViz, measure its rate, and know which of them the real Go2 provides and how. |
| Time | 2 h |
| Before you start | [Chapter 7](07-make-it-walk.md), and `go2.rviz` from [chapter 6](06-import-the-go2.md), Task 2.1. Start the stack with `bash scripts/up.sh` (sim, estimation and Nav2; about a minute). |
| You will learn | which frame each topic is stamped in; how to check a lidar, a scan, a camera, a depth image and an IMU by eye; how rates drop when the simulator runs slow; what changes on the real robot. |

`src/go2_nav_sim/urdf/go2_nav.xacro` includes the upstream Go2 and adds the sensors from `sensors.xacro`. The upstream
description files are not edited. All sensors hang off `base_link` through fixed joints.

| Sensor | Topic | Frame | Rate | Notes |
|---|---|---|---|---|
| 3D lidar | `/lidar/points` | `lidar_link` | 10 Hz | 16 beams, ±15°, 900 samples per revolution, 0.3 to 20 m, 1 cm range noise. Mounted 0.10 m above `base_link`. Fields `x y z intensity`. |
| RGB | `/camera/image_raw` | `camera_optical` | 10 Hz | 640×360, 1.2 rad horizontal field of view |
| Depth | `/camera/depth/image_raw` | `camera_optical` | 10 Hz | 32FC1, metres, 0.3 to 8 m, 7 mm noise, `NaN` beyond range |
| IMU | `/imu/data` | `base_link` | 100 Hz | from upstream, gyro noise σ = 2e-4 rad/s |
| Ground truth | `/odom_gt` | `world` | 50 Hz | noise-free; read once by `go_to_goal.py` to initialise AMCL, otherwise used only for evaluation |
| External cameras | `/spectator/cam/*`, `/chase/cam/*` | | 10 Hz | for video only, no algorithm reads them |

`/scan` is not a sensor: `estimation.launch.py` makes it from `/lidar/points` ([chapter 9](09-state-estimation.md)).

## Task 1: Find each sensor in TF

### 1.1 Read the frame each topic is stamped in

Objective: match every row of the table to a TF frame.

```bash
for t in /lidar/points /scan /camera/image_raw /camera/depth/image_raw /imu/data /odom_gt; do
  echo "$t $(ros2 topic echo --once $t --field header.frame_id | head -n 1)"; done
```

```
/lidar/points lidar_link
/scan base_footprint
/camera/image_raw camera_optical
/camera/depth/image_raw camera_optical
/imu/data base_link
/odom_gt world
```

![TF frames odom, base_footprint, base_link and the sensor frames, each sensor topic linked to the frame its messages are stamped in](img/c06-sensor-frames.png)

*Where each topic hangs in TF. Dashed edges are fixed joints with their offsets from `go2_nav.xacro`; to use a lidar point in `base_link`, TF applies the (0, 0, 0.10) edge. Only `odom_ekf` publishes `odom` to `base_footprint` ([chapter 9](09-state-estimation.md), Task 3).*

`world` is not in the TF tree. `/odom_gt` is a separate answer key from the simulator, so RViz cannot draw it; read it with
`ros2 topic echo`.

Check: the four frames `lidar_link`, `base_footprint`, `camera_optical` and `base_link`, which you can find in the figure, and
`world`, which you cannot.

### 1.2 Measure the base_footprint to base_link offset

Objective: see the transform that every sensor height inherits, and check it against ground truth.

```bash
ros2 run tf2_ros tf2_echo base_footprint base_link
ros2 topic echo --once /odom_gt --field pose.pose.position.z
```

```
At time 20.420000000
- Translation: [0.000, 0.000, 0.228]
- Rotation: in Quaternion (xyzw) [0.001, -0.002, 0.000, 1.000]
...
0.21562221685796693
```

`trunk_tf.py` publishes this edge from the IMU's roll and pitch and the height of the two lowest feet
([chapter 1](01-legged-robot-foundations.md#42-measure-base_footprint-to-base_link), task 4.2, derives it with these numbers).
The trunk stands 0.216 m above the floor by ground truth, so every sensor sits 0.228 − 0.216 = 0.012 m too high in TF: the
foot spheres sink 12 mm into Gazebo's floor and the transform assumes they do not. Over three recorded missions `trunk_eval.py`
gave the same 1.2 cm mean height error and 0.07 to 0.11° RMSE in roll and pitch (`docs/runs/run_n*.json`, key `trunk`).

What the 1.2 cm means for each sensor. A lidar return keeps its height error unchanged at any range, so the scan band sits
1.2 cm lower above the floor than its numbers say (task 2.3). A tilt error is different: it grows with range as
$d\tan\delta$, so the 0.1° of roll error here moves a wall return 10 m away by $10 \tan 0.1° = 1.7$ cm, the same as the
height error, and a 1° error by 17 cm. In simulation the IMU's attitude is the true one; on a real Go2 it comes from a filter,
and that error is the one to measure first.

With `sim.launch.py base_tf:=champ` the same echo printed `Translation: [0.000, 0.000, 0.426]` and the identity rotation at
every stamp: CHAMP's `base_to_footprint` estimator gets no foot contacts in this setup and assumes straight legs, so every
sensor sat 0.426 − 0.216 = 0.21 m too high and the trunk's tilt never reached TF. Earlier versions of this stack ran that way,
and chapter 9's step 1 of Task 2.2 explains what the estimator did about it.

![Side section of the Go2 standing on the floor with the 16 lidar beams fanning from lidar_link, the camera's vertical field of view from camera_link, the lowest beam meeting the floor 1.18 m ahead, base_footprint 0.228 m below base_link and 1.2 cm under the floor, and with base_tf:=champ 0.426 m below base_link](img/c06-sensor-mounts.png)

*Mount offsets from `go2_nav.xacro`, drawn on the MuJoCo Go2 posed by IK with `base_link` at the 0.216 m standing height of [chapter 7](07-make-it-walk.md#44-measure-how-the-trunk-moves-while-walking). Beams every 2° over ±15°. The 42.1° vertical field of view follows from 1.2 rad horizontal at 640 × 360.*

Check: translation (0, 0, 0.22 to 0.23) with roll and pitch of a fraction of a degree while standing, and `/odom_gt` z about
1.2 cm lower.

### 1.3 Read the camera's optical frame

Objective: know which way the image axes point before you use a depth pixel.

`camera_optical` follows the optical convention (z forward, x right, y down) through a fixed joint with
`rpy = (-π/2, 0, -π/2)` from `camera_link`. URDF applies roll, then pitch, then yaw about fixed axes, so the rotation from
`camera_optical` to `camera_link` is

$$
R = R_z(-\tfrac{\pi}{2})\,R_y(0)\,R_x(-\tfrac{\pi}{2})
  = \begin{bmatrix} 0 & 0 & 1 \\ -1 & 0 & 0 \\ 0 & -1 & 0 \end{bmatrix}.
$$

Its columns are the optical axes in `camera_link`: optical x is (0, -1, 0), to the right; optical y is (0, 0, -1), down;
optical z is (1, 0, 0), forward. `docs/img/c06-figures.py` asserts this product.

![Two 3-D axis triads, camera_link with x forward, y left, z up and camera_optical with z forward, x right, y down, next to a 640 by 360 image with u to the right, v down and the optical axes at the image centre](img/c06-camera-optical.png)

*Pixel column u grows along optical x, row v along optical y, and depth is measured along optical z.*

```bash
ros2 run tf2_ros tf2_echo camera_link camera_optical
```

```
- Translation: [0.000, 0.000, 0.000]
- Rotation: in Quaternion (xyzw) [-0.500, 0.500, -0.500, 0.500]
- Rotation: in RPY (radian) [-1.571, 0.000, -1.571]
```

Check: the RPY line matches the `rpy` of the joint.

## Task 2: Check each sensor in RViz

### 2.1 Open go2.rviz and add the two image displays

Objective: one RViz window with every sensor.

```bash
rviz2 -d src/go2_nav_sim/rviz/go2.rviz --ros-args -p use_sim_time:=true
```

`go2.rviz` already shows the model, TF, `/scan` (LaserScan) and `/lidar/points` (PointCloud2, Best Effort). Add the cameras:
Add, then By topic, then `/camera/image_raw` Image, and again for `/camera/depth/image_raw` Image. Save your copy with File,
Save Config As (for example `~/go2_sensors.rviz`) so you do not edit the shared file.

![RViz with the Go2 in the arena: the lidar cloud coloured by height with rings on the floor and columns on the boxes, the red scan outlining walls and boxes, and two image panels with the depth image (near is dark) and the RGB view of the floor grid and boxes](img/c08-rviz-sensors.png)

*`go2.rviz` with the two Image displays added, robot standing. Lidar rings on the floor, the red `/scan` on walls and
boxes only, depth dark near and white far, the RGB view with the 1 m floor grid.*

Check: the RobotModel is drawn, and both image panels update.

### 2.2 Lidar: rings on the floor, columns on obstacles

Objective: confirm `/lidar/points` is in the right place and the right way up.

Look at LidarPoints. The downward beams draw circles on the floor around the robot, and every box and cylinder shows as a
vertical column of short arcs.

![Left: side view of the 16 beams from 0.316 m, the eight downward beams meeting the floor at 1.18, 1.37, 1.63, 2.00, 2.57 and 3.61 m. Right: the same intersections as rings seen from above, with the 0.3 m minimum range](img/c06-lidar-rings.png)

*Where the downward beams meet a flat floor, from the beam angles in `sensors.xacro` and the lidar at 0.216 + 0.10 m. The -3°
and -1° beams would reach the floor at 6.0 and 18.1 m.*

Check: concentric rings, the innermost about 1.2 m from the robot.

Common mistakes: a PointCloud2 display added by hand starts with Reliability Policy Reliable. `go2.rviz` sets Best Effort for
LidarPoints and LaserScan; keep that when you build your own config.

### 2.3 Scan: walls only, no floor

Objective: confirm the floor rings never reach `/scan`.

Look at LaserScan (red). It outlines the walls and the sides of boxes and cylinders that face the robot. There must be no red
circle on open floor.

The lowest beams hit the floor 1.2 m ahead, at +0.012 m in `base_footprint` (Task 1.2). The band of `config/scan.yaml`,
0.09 to 0.69 m in that frame, starts 7.8 cm above the floor, so the floor rings stay out of `/scan`. A band whose frame is wrong
keeps them: with `sim.launch.py base_tf:=champ` and the default estimation, 866 of the 901 beams of `/scan` read under 1.5 m,
the floor ring as a circle of phantom walls ([chapter 1](01-legged-robot-foundations.md#42-measure-base_footprint-to-base_link),
Common mistakes). [Chapter 10](10-mapping-and-navigation.md#52-the-scan-plane) derives the band.

Check: red only on walls and obstacles.

### 2.4 Camera and depth: grid and distance

Objective: confirm both images come from the same, forward-looking camera.

The world has a 1 m floor grid made of visual-only lines. It gives the camera perspective and a scale reference. The arena, its
obstacles and the matching occupancy map are generated from one list in `src/go2_nav_sim/scripts/make_arena.py`, so the world
and the map cannot disagree.

For a closer look at depth values:

```bash
ros2 topic echo --once /camera/camera_info
ros2 run rqt_image_view rqt_image_view          # pick /camera/depth/image_raw, untick Dynamic depth range, set max range to 8
```

Then walk the robot towards the boxes for 8 s and stop it (CHAMP keeps walking on the last command, so always end with zero):

```bash
timeout 8 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
ros2 topic pub -t 5 -r 10 /cmd_vel geometry_msgs/msg/Twist "{}"
```

From A this walked the robot 1.38 m (`/odom_gt`), and the nearest depth on the horizon rows in the box just left of the image
centre fell from 6.1 m to 4.8 m.

![Sensor views](img/sensors.png)

<video controls muted playsinline src="../media/c06-sensors.mp4"></video>

*Twelve seconds of the recorded A-to-B run (`media/go2_a2b_dashboard.mp4` from 0:40): spectator camera, `/camera/image_raw`, `/camera/depth/image_raw` and `/lidar/points` while the robot passes the obstacles.*

Check: the same box appears in both images at the same pixel position, and it gets darker in the depth view while the robot walks
towards it.

### 2.5 IMU: gravity points up

Objective: check the IMU axes against REP-103 (x forward, y left, z up). RViz has no IMU display in this install, so read the
numbers.

One sample is not enough. Standing, z is noisy: over 8 s (694 samples) it ranged from 6.7 to 13.0 m/s², with a standard
deviation of 1.0, and only half of the samples fell between 9 and 10.5. Average five seconds instead:

```bash
PYTHONUNBUFFERED=1 timeout --foreground 5 ros2 topic echo /imu/data --field linear_acceleration 2>/dev/null | awk \
  '/^x:/ {x += $2; n++} /^z:/ {z += $2; zz += $2 * $2} END {printf "samples %d  mean x %.3f  mean z %.2f  sd z %.2f\n", n, x / n, z / n, sqrt(zz / n - (z / n) ^ 2)}'
```

```
samples 291  mean x 0.074  mean z 9.80  sd z 0.71
```

`PYTHONUNBUFFERED=1` makes `ros2 topic echo` write each sample at once, so none is lost when `timeout` stops it, and
`--foreground` stops only `ros2 topic echo`, not `awk`. `ros2 topic echo` drops samples it cannot print in time, so the count
is lower than 100 per second.

An accelerometer at rest measures the reaction to gravity, so a correct z axis averages about +9.8 m/s². The small positive x is
the trunk standing slightly nose-up: x = −g sin(pitch) gives a pitch of −asin(0.074 / 9.80) = −0.4°, and `/odom_gt` read a mean
pitch of −0.36° (−0.55 to −0.08°) over 8 s of standing in the same session. TF does not carry this tilt (Task 1.2).

Check: mean z between 9.6 and 10.0 while standing. A mean near -9.8 means the IMU frame is upside down.

## Task 3: Measure the rates

### 3.1 Rates in simulation time

Objective: compare each sensor's rate with the table.

```bash
timeout 5 gz stats -d 2 2>/dev/null | tail -n 1
for t in /lidar/points /scan /camera/image_raw /imu/data /odom_gt /joint_states; do
  echo "$t $(timeout 12 ros2 topic hz -s $t --window 20 2>/dev/null | grep -m1 average)"; done
```

```
Factor[0.96] SimTime[145.93] RealTime[162.40] Paused[F]
/lidar/points average rate: 10.042
/scan average rate: 9.959
/camera/image_raw average rate: 5.018
/imu/data average rate: 100.000
/odom_gt average rate: 50.000
/joint_states average rate: 250.000
```

`gz stats` can print `Exception sending a multicast message:Network is unreachable` on stderr before the `Factor` line; it is
harmless, and `2>/dev/null` hides it. `grep -m1` exits after the first match, and `ros2 topic hz` then prints a
`BrokenPipeError` traceback as it writes its next line; `2>/dev/null` hides that too. `-s` measures in simulation time. The
lidar, IMU and ground truth keep their nominal rates. The camera did not: the machine was busy
(load average 62 on 32 threads), and the camera, which is rendered, fell to 5.0 Hz against the 10 Hz that `sensors.xacro` asks
for.

Run the same loop without `-s` and compare the rates with the `Factor` from `gz stats`: wall-clock rates scale with it.

![Tick marks for each message over 0.3 s: 250 Hz joint states, 100 Hz IMU, 50 Hz ground truth and 10 Hz lidar, RGB and depth](img/c06-sensor-rates.png)

*Nominal rates from the table. Anything that fuses the lidar with the IMU has ten IMU samples per sweep.*

Check: lidar and scan near 10 Hz, IMU 100 Hz, `/odom_gt` 50 Hz in simulation time.

Common mistakes: running `ros2 topic hz` without `-s` and reading a slow simulator as a broken sensor. Check the `Factor` from
`gz stats` first.

## Task 4: Compare with the real Go2

### 4.1 Read the sim-vs-real table

Objective: know what to change before data from the real robot reaches this stack.

| | This simulation | Real Go2 (`unitree_ros2`) |
|---|---|---|
| Lidar topic and frame | `/lidar/points` in `lidar_link`, upright, 0.10 m above `base_link` | `utlidar/cloud` in `utlidar_lidar`, mounted inverted and tilted; CMU's `autonomy_stack_go2` rotates it into the body by a pitch of 2.878 rad |
| Lidar | 16 beams, ±15°, 10 Hz, 0.3 m minimum range | L1: 360° × 90°, 21,600 points/s, 11 Hz, 0.05 m blind zone. Newer units list the L2 (360° × 96°); check which one yours has |
| IMU | `/imu/data` in `base_link` | `utlidar/imu` inside the lidar (needs a one-time calibration), and the body IMU inside `sportmodestate` |
| Camera | `sensor_msgs/Image` on `/camera/image_raw`, plus depth | an H.264 video stream; republish it as `sensor_msgs/Image` first. The product page lists one HD wide-angle camera |
| TF and URDF | full tree from `robot_state_publisher` | none published; you publish `odom` to `base_link` and the lidar's static transform yourself |
| Robot's own odometry | none used (chapter 9) | `sportmodestate` `position` and `velocity`, with no TF |
| Foot contacts | not published | `foot_force` in `sportmodestate` and `lowstate`; force sensors on EDU only |
| Velocity command | `/cmd_vel` (Twist) | no `/cmd_vel`; `unitree_api/msg/Request` on `/api/sport/request` (Move) |
| Time | simulation time on `/clock` | robot stamps, not host time; CMU computes a one-off offset |

Sources: `research/go2-real-robot.md`, sections 1.2 (`unitree_ros2`), 1.8 (`autonomy_stack_go2`), 1.9 (product and L1 pages)
and 1.10 (`unilidar_sdk`).

Check: name the two transforms you would have to publish yourself before `go2.rviz` could show `utlidar/cloud` (answer in the
table: `odom` to `base_link` and `base_link` to `utlidar_lidar`).

## Derivations behind the checks

Each check above rests on a short piece of geometry or physics. This part derives each one with this robot's numbers, so you
can redo it for another mount, camera or IMU. The measured values marked "my run" come from two fresh starts of
`sim.launch.py` and `estimation.launch.py` in a separate ROS domain (`ROS_DOMAIN_ID=92`) on 2026-11-29, with real-time
factors of 0.99 to 1.01 by `gz stats`.

### Where the downward beams meet the floor

A beam leaving the lidar tilted down by $\theta$ drops $\tan\theta$ metres for every metre it travels, so it meets a flat floor
where the drop equals the lidar's height $h$:

$$
h = d\tan\theta \quad\Longrightarrow\quad d = \frac{h}{\tan\theta}.
$$

`sensors.xacro` spreads 16 beams evenly over ±15° (`min_angle` −0.261799, `max_angle` 0.261799 rad), so neighbours are
$30°/15 = 2°$ apart: −15°, −13°, …, −1°, +1°, …, +15°. The lidar sits 0.10 m above `base_link`, which stands 0.216 m above the
floor, so $h = 0.316$ m:

| Beam | −15° | −13° | −11° | −9° | −7° | −5° | −3° | −1° |
|---|---|---|---|---|---|---|---|---|
| $d$ (m) | 1.18 | 1.37 | 1.63 | 2.00 | 2.57 | 3.61 | 6.03 | 18.1 |

These are the rings of Task 2.2. The same formula says how errors move them. A height error $\delta h$ moves a ring by
$\delta h/\tan\theta$: the 1.2 cm of Task 1.2 moves the −15° ring by 4.5 cm and the −1° ring by 0.69 m. A pitch changes the
beam angle itself. In my run the trunk stood at a mean pitch of −0.30° (nose up), which lifts the forward-pointing −1° beam to
−0.7° and puts its floor hit at $0.316/\tan 0.7° = 25.9$ m, beyond the 20 m maximum range, while the rear-pointing −1° beam
drops to −1.3° and meets the floor at 13.9 m. The shallow rings are not round, and they move with every step; only the steep
ones are a usable check.

### The camera's focal length from its field of view

A pinhole camera maps a point $(X, Y, Z)$ in `camera_optical` to the pixel

$$
u = f_x\,\frac{X}{Z} + c_x, \qquad v = f_y\,\frac{Y}{Z} + c_y .
$$

The image edge, $W/2$ pixels right of the centre, sees the ray at half the horizontal field of view, where
$X/Z = \tan(\mathrm{hfov}/2)$. Solving for the focal length in pixels:

$$
f_x = \frac{W/2}{\tan(\mathrm{hfov}/2)} = \frac{320}{\tan 0.6} = 467.74\ \mathrm{px}.
$$

With square pixels $f_y = f_x$, and the vertical field of view follows from the half-height:

$$
\mathrm{vfov} = 2\arctan\frac{H/2}{f_y} = 2\arctan\frac{180}{467.74} = 42.10°.
$$

In my run `ros2 topic echo --once /camera/camera_info --field k` printed

```
[467.74270306   0.         320.5          0.         467.74270306
 180.5          0.           0.           1.        ]
```

so Gazebo uses this model. Its principal point is $(c_x, c_y) = (320.5, 180.5)$, which is $((W+1)/2, (H+1)/2)$, half a pixel
from the $(320, 180)$ you might assume.

Inverting the projection gives the 3-D point of a depth pixel, $X = (u - c_x)Z/f_x$ and $Y = (v - c_y)Z/f_y$. Worked example:
pixel $(400, 180.5)$ reads 3.00 m. Then $X = (400 - 320.5)\cdot 3.00/467.74 = 0.510$ m, $Y = 0$ and $Z = 3.00$ m in
`camera_optical`. With $R$ from Task 1.3 that is $(3.00, -0.510, 0)$ in `camera_link`, 0.51 m to the robot's right, and the
joint offset puts it at $(3.28, -0.510, 0.03)$ in `base_link`. One pixel at 3 m spans $3.00/467.74 = 6.4$ mm, about the 7 mm
depth noise of the table, so at that range the half-pixel of $c_x$ (3.2 mm) is below the noise.

### What the accelerometer reads at rest

An accelerometer measures specific force, its acceleration minus gravity, in its own frame:

$$
\mathbf f_b = R^\top\left(\mathbf a_w - \mathbf g_w\right), \qquad \mathbf g_w = (0,\ 0,\ -g)^\top .
$$

At rest $\mathbf a_w = \mathbf 0$, so $\mathbf f_b = R^\top(0, 0, g)^\top$, which is $g$ times the third row of $R$. For a
pitch $\theta$ alone, $R = R_y(\theta)$ and

$$
R_y(\theta)^\top \begin{bmatrix}0\\0\\g\end{bmatrix}
= \begin{bmatrix}\cos\theta & 0 & -\sin\theta\\ 0 & 1 & 0\\ \sin\theta & 0 & \cos\theta\end{bmatrix}
  \begin{bmatrix}0\\0\\g\end{bmatrix}
= \begin{bmatrix}-g\sin\theta\\ 0\\ g\cos\theta\end{bmatrix}
\quad\Longrightarrow\quad
\theta = -\arcsin\frac{f_x}{g}.
$$

A roll $\phi$ alone gives $(0,\ g\sin\phi,\ g\cos\phi)$ the same way. Under REP-103 a positive pitch is nose down, so a positive
mean $f_x$ means the nose is up. My two standing probes averaged `/imu/data` and the `/odom_gt` attitude over the same 10 s of
simulated time (1001 IMU samples each), before any command:

| Probe | Mean $f_x$ (m/s²) | Mean $f_z$ (m/s²) | $-\arcsin(f_x/g)$ | `/odom_gt` mean pitch |
|---|---|---|---|---|
| run 1 | +0.050 | 9.800 | −0.29° | −0.299° |
| run 2 | +0.060 | 9.800 | −0.35° | −0.361° |

The averaged accelerometer gives the pitch to about 0.01°. A single sample does not: the standard deviation of $f_z$ was 0.82
and 1.10 m/s², 48 and 65 times the 1.7e-2 m/s² that the upstream `gazebo.xacro` adds as noise. The rest is the trunk vibrating
under the standing controller, and averaging removes it because it has zero mean.

### Gyro noise against a gyro offset

Integrate a rate $\omega_k = b + n_k$ sampled every $\Delta t$, where $n_k$ is white noise of standard deviation $\sigma_g$ and
$b$ a constant offset. After $N = T/\Delta t$ samples

$$
\psi_N = \sum_{k=1}^{N}\omega_k\,\Delta t = bT + \sum_{k=1}^{N} n_k\,\Delta t,
\qquad
\operatorname{Var}\Big[\sum_{k=1}^{N} n_k\,\Delta t\Big] = N\sigma_g^2\,\Delta t^2 = T\,\sigma_g^2\,\Delta t ,
$$

so the noise part grows as $\sigma_g\sqrt{T\Delta t}$ and the offset part as $bT$. With the plugin's
$\sigma_g = 2\times10^{-4}$ rad/s at 100 Hz, 25 s give $2\times10^{-4}\sqrt{25\cdot 0.01} = 1.0\times10^{-4}$ rad, 0.006°.

In my second run I let the robot stand for 25 s after the moves of chapter 9's Task 4.1 (turn left, walk, turn back). The
gyro's per-sample standard deviation was 0.0144 rad/s, 72 times the plugin's, because the trunk shakes; even as white noise
that is only $0.0144\sqrt{0.25} = 0.0072$ rad, 0.41°. The integrated gyro moved −4.81° (mean −0.1925 °/s) while the
`/odom_gt` yaw moved −0.078°. The error grows as $bT$, so it is an offset, and that is why chapter 9 treats it as a bias, not
as noise. The offset depended on what the robot had just done: −0.0169 and −0.0072 °/s before any command in my two runs,
−0.0229 °/s after an 8 s straight walk at 0.25 m/s, and −0.1925 °/s after the sequence with two turns. That is one run per
case, a hint for the open question in chapter 9 rather than a result.

### Rates, samples per sweep and wall-clock time

The IMU gives $f_{\mathrm{imu}}/f_{\mathrm{lidar}} = 100/10 = 10$ samples per lidar sweep, the number a lidar-inertial method
has to bridge for each scan. In wall-clock time every rate is the simulated rate times the `gz stats` factor,
$f_{\mathrm{wall}} = f_{\mathrm{sim}}\cdot\mathrm{Factor}$, so 10 Hz at a factor of 0.96 is 9.6 Hz on your clock. My probes
counted 100.0 and 100.1 IMU samples per simulated second.

A real spinning lidar also takes its 0.1 s to sweep. In a 0.5 rad/s turn the trunk turns $0.5\cdot 0.1 = 0.05$ rad (2.9°)
during one sweep, which moves a point 5 m away by 0.25 m between the first and the last column. `lidar_odom.py` has no step
that corrects points for motion within a sweep, so on a real robot expect turns to smear the scan unless the points are first
corrected with the IMU.

## Pitfalls and checks

Sign and frame conventions:

- `camera_link` is x forward, y left, z up; `camera_optical` is z forward, x right, y down. A depth point used in the wrong
  one lands far away: the centre pixel at 3 m, read as (0, 0, 3.00) in `camera_link`, ends at (0.28, 0, 3.03) in `base_link`,
  3 m above the robot instead of 3 m ahead. A correct depth cloud in RViz puts the floor under the robot.
- Standing, the accelerometer's z averages +9.8 m/s². A mean near −9.8 means the IMU frame is upside down; ±9.8 on x or y
  means the axes are swapped or the sensor is on its side. In a left turn the gyro's z is positive (chapter 9, Task 3).
- `/odom_gt` is in `world`, which is not in TF, and its twist is in `world` too (chapter 9, Task 3.1).

Units:

- Depth here is `32FC1` in metres with `NaN` beyond range. Many real depth cameras publish `16UC1` in millimetres with 0 for no
  return. Read `encoding` before you use a pixel, or a factor of 1000 ends up in your map.
- Messages carry rad/s; this course often quotes °/s. 0.0036 rad/s is 0.21 °/s (one radian is 57.3°).
- Gazebo's noise `stddev` is per sample. A datasheet gives a density in (rad/s)/√Hz; module 06 converts one into the other.

What healthy and broken look like:

- Lidar cloud: rings on the floor, the first about 1.2 m out, and vertical columns on obstacles. Rings closer on one side than
  the other mean a tilt is missing or wrong in TF; rings at the wrong radius mean a wrong height; no rings near the robot mean
  a wrong frame or an inverted mount.
- The cloud is not organised and its size changes. In my run `/lidar/points` had `height` 1, `width` 12721 and `point_step`
  16 (x, y, z and intensity as float32), against the 16 × 900 = 14,400 rays cast: rays with no return within 20 m are
  dropped. Code that indexes the cloud as 16 rows of 900 breaks on this.
- IMU z while standing: centred on 9.8 with a spread of about ±1 m/s² (standard deviation 0.82 to 1.10 in my probes). A flat
  line means repeated stale messages; a mean near 1 means values in g, not m/s².

Quick sanity checks, each with the value from my runs:

- `tf2_echo base_footprint base_link` z against `/odom_gt` z: 0.228 against 0.2155 to 0.2159 m, the 1.2 cm of Task 1.2.
- `/scan` has 901 beams (`angle_increment` 0.00698 rad over ±π); at A all 901 were finite, the nearest 1.38 m.
- Rates with `-s`, read next to the `gz stats` factor.

How to debug a sensor that looks wrong: go down this list and stop at the first item that fails. The message's
`header.frame_id` (Task 1.1); a TF path from that frame to `base_link` (`tf2_echo`); the static offsets against
`go2_nav.xacro`; the signs (gravity up, left turn positive); the rate in simulated time; only then the noise.

## Exercise

The centre pixel of `/camera/depth/image_raw` reads 3.00 m. Where is that point in `base_link`?

Answer: the centre pixel lies on the optical axis, so the point is (0, 0, 3.00) in `camera_optical`. With R from Task 1.3 it is
(3.00, 0, 0) in `camera_link`, and the `camera_joint` offset (0.28, 0, 0.03) from `sensors.xacro` puts it at (3.28, 0, 0.03) in
`base_link`. `ros2 run tf2_ros tf2_echo base_link camera_optical` prints the offset you added, `[0.280, 0.000, 0.030]`, and the
same rotation as in Task 1.3.

## Go deeper

- [Module 06 · Sensors](../modules/m06_sensors/README.md) models the gyro, the accelerometer, the joint encoders and foot
  contact on the MuJoCo Go2. It derives [discrete noise from continuous densities](../modules/m06_sensors/README.md#discrete-noise-from-continuous-densities),
  reads white noise and random walk off an [Allan variance](../modules/m06_sensors/README.md#allan-variance) plot, works out
  how long to average a [static gyro bias](../modules/m06_sensors/README.md#static-gyro-bias), calibrates an accelerometer, and
  finds the [time offset between two IMUs by cross-correlation](../modules/m06_sensors/README.md#time-offset-by-cross-correlation),
  which chapter 13 needs for the lidar's own IMU.
- [Module 12 · Perception](../modules/m12_perception/README.md) derives the [pinhole depth camera](../modules/m12_perception/README.md#pinhole-depth-camera),
  its depth noise and a 16-beam lidar scan model, and checks its own ray caster against MuJoCo's.
- [Module 00](../modules/m00_math/README.md) covers the rotation conventions behind Task 1.3, and
  [module 02](../modules/m02_description/README.md) parses this stack's `go2_nav.xacro`, sensor links included, and checks it
  against Pinocchio.

## Further reading

- Nav2, "First-time robot setup guide", sensors page: https://docs.nav2.org/rolling/configuration_and_development/first_time_robot_setup_guide/
- `jizhang-cmu/autonomy_stack_go2`: the real L1 cloud and IMU, their transforms and calibration on a Go2.

Next: [9. State estimation](09-state-estimation.md)
