# 5. Frames and TF2

Every measurement on the robot is taken in some frame: the lidar measures from its own centre, the camera along its optical
axis, the IMU in its own axes. To combine them, and to say where the robot is in the room, ROS 2 keeps a tree of frames and the
transforms between them. The library is TF2.

| | |
|---|---|
| Goal | Read the TF tree of the running stack, look up a transform at the right time and explain an `ExtrapolationException`, and find a wrong and a missing transform in a broken tree. |
| Time | 2.5 h |
| Before you start | [Chapter 4](04-ros2-from-scratch.md): the stack starts with `scripts/up.sh`, and you can use `ros2 topic`, `ros2 param` and `use_sim_time`. Every terminal starts with `source env.sh` at the repository root. |
| You will learn | REP-103 axes and REP-105 frames; static and dynamic transforms; `view_frames`, `tf2_echo` and `tf2_monitor`; `lookup_transform` at the latest time and at a stamp; the three kinds of `ExtrapolationException`; the one transform in this stack that is wrong. |

A transform from frame A to frame B is a rotation $R$ and a translation $t$ that give the pose of B in A. It converts B
coordinates into A coordinates, $p_A = R\,p_B + t$. Chains of transforms multiply as 4×4 matrices
([module m00](../modules/m00_math/README.md#se2-and-se3) has the formula). The tasks below only read transforms that TF has
already composed; module m00 also [composes one chain by hand](../modules/m00_math/README.md#compose-a-chain-by-hand).

The outputs come from sessions with the stack up (`scripts/up.sh`), except task 3, which runs with the stack stopped.

## Task 1: Read the tree of the running stack

### 1.1 Check the axis conventions

Confirm that the sensor frames follow REP-103.

[REP-103](https://www.ros.org/reps/rep-0103.html) fixes units and axes for all of ROS: metres, radians, seconds, right-handed
frames, and for a body frame x forward, y left, z up. A positive yaw turns the robot left, so the `{angular: {z: 0.5}}`
command of chapter 4 turned it anticlockwise. Camera optical frames are the exception: z forward along the optical axis, x
right, y down.

`tf2_echo A B` prints the pose of B in A:

```bash
ros2 run tf2_ros tf2_echo base_link lidar_link
```

```
At time 0.0
- Translation: [0.000, 0.000, 0.100]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
- Rotation: in RPY (radian) [0.000, -0.000, 0.000]
- Rotation: in RPY (degree) [0.000, -0.000, 0.000]
- Matrix:
  1.000  0.000  0.000  0.000
  0.000  1.000  0.000  0.000
  0.000  0.000  1.000  0.100
  0.000  0.000  0.000  1.000
```

The lidar is 0.1 m above `base_link` and not rotated. `At time 0.0` marks a static transform. The other fixed sensors:

```bash
ros2 run tf2_ros tf2_echo base_link camera_link     # Translation: [0.280, 0.000, 0.030], no rotation
ros2 run tf2_ros tf2_echo base_link imu_link        # Translation: [0.000, 0.000, 0.000], no rotation
```

![The Go2 drawn see-through with coordinate axes at base_link, lidar_link, camera_link, the four hips and the left front leg chain](img/c04-go2-frames.png)

*The MuJoCo Menagerie Go2 posed with the trunk 0.217 m above the floor, with this stack's URDF frame names: `lidar_link` 0.1 m above `base_link`, `camera_link` 0.28 m ahead and 0.03 m up, the four hips and the `lf_` leg chain. Axes x red, y green, z blue: REP-103 body axes, x forward, y left, z up. The sensor frames are placed at their URDF offsets on the Menagerie base, which has no sensors of its own.*

Check: the camera is 0.28 m ahead of `base_link` (+x) and the lidar 0.1 m above it (+z).

### 1.2 Name the world frames

Find out who publishes each of the REP-105 frames.

[REP-105](https://www.ros.org/reps/rep-0105.html) names the frames of a mobile robot and the rules they follow.

| Frame | Fixed to | Rule | Published here by |
|---|---|---|---|
| `map` | the world | the robot's pose in it does not drift, but it may jump | AMCL (`map` to `odom`) |
| `odom` | the world | the robot's pose in it is continuous, but it drifts | `odom_ekf` (`odom` to `base_footprint`) |
| `base_footprint` | the robot, on the ground below the base, yaw only | | `trunk_tf` (`base_footprint` to `base_link`) |
| `base_link` | the robot's base | | root of the URDF |

`base_footprint` comes from [REP-120](https://www.ros.org/reps/rep-0120.html), written for humanoids and used by most legged
and wheeled robots since.

Odometry integrates motion: it never jumps, so a controller can follow a path in it, but its error grows. AMCL compares the
scan with a map: its error stays bounded, but each correction can move the estimate by centimetres or more in one step. So AMCL
does not publish the robot's pose; it publishes `map` to `odom`, the correction that makes `map` to `odom` to `base_footprint`
equal its estimate. The controller works in `odom`; the planner and the goal live in `map`.

```bash
ros2 topic info -v /tf | awk '/^Node name:/{n=$3} /Endpoint type: PUBLISHER/{print n}'
```

```
state_estimation_node
odom_ekf
robot_state_publisher
trunk_tf
amcl
base_to_footprint_ekf
slam_toolbox
slam_toolbox
```

The order changes from run to run. Three of these publishers send nothing. `slam_toolbox` is configured that way (task 1.4).
CHAMP's `state_estimation_node` and `base_to_footprint_ekf` are started by CHAMP's bringup, but `sim.launch.py` cuts the input
of `base_to_footprint_ekf` with a remap when `base_tf:=legs` (the default), so it never initialises and never sends its edge;
`trunk_tf` sends `base_footprint` to `base_link` instead (task 1.5). Every edge `view_frames` draws in task 1.4 belongs to one
of the other four: `amcl`, `odom_ekf`, `trunk_tf` and `robot_state_publisher`.

![Left: ground truth, odometry and AMCL paths of run w2 over the arena. Right: odometry and AMCL position error against time](img/c04-amcl-vs-odom.png)

*Run w2 from `site/data/runs/w2/run.json` (odometry aligned to ground truth on its first sample by `export_run.py`). The AMCL pose is held between its 170 updates, so its error saw-tooths while the robot walks; the odometry is continuous. Over the 97 s run the odometry error stays small here; chapter 4 shows how it grows when the robot is left standing.*

Check: `amcl`, `odom_ekf` and `trunk_tf` are in the list.

### 1.3 Watch map jump and odom not

See the REP-105 split happen. `docs/exercises/map_odom.py` reads `map` to `odom` and `odom` to `base_footprint` (x, y, yaw)
and composes them into the robot's pose in `map`. Run it, tell AMCL the robot is somewhere else, and run it again.
`/initialpose` is what RViz's "2D Pose Estimate" button publishes:

```bash
ros2 topic echo --once /odom_gt --field pose.pose.position          # x: 0.043, y: 0.008: the robot stands near marker A (-4.5, -3.5)
python3 docs/exercises/map_odom.py --ros-args -p use_sim_time:=true
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: -3.81, y: -3.49}, orientation: {w: 1.0}}}}"
python3 docs/exercises/map_odom.py --ros-args -p use_sim_time:=true
```

The robot stands at marker A plus the `/odom_gt` offset: x = −4.5 + 0.043 = −4.457 and y = −3.5 + 0.008 = −3.492 in `map`
in this session. Compute the two poses from your own `/odom_gt` x and y. The false one has x = −4.5 + x + 0.65, 0.65 m ahead
of the truth (−3.81 here). The true one has x = −4.5 + x (−4.45 here, from x = 0.054, the value by the third run).
Both have y = −3.5 + y (−3.49 here). The robot creeps while it stands (`/odom_gt` x went from 0.043 to 0.054 during these
three runs, and further in longer sessions), so compute the poses from your own values instead of copying these. Then publish
the true pose and run the script a third time:

```
map->odom (-4.517, -3.476, yaw -0.007 rad)  odom->base_footprint (0.048, -0.056, yaw 0.020 rad)  robot in map (-4.470, -3.533)
map->odom (-3.858, -3.434, yaw -0.020 rad)  odom->base_footprint (0.055, -0.054, yaw 0.020 rad)  robot in map (-3.804, -3.490)
map->odom (-4.514, -3.424, yaw -0.026 rad)  odom->base_footprint (0.071, -0.064, yaw 0.025 rad)  robot in map (-4.445, -3.490)
```

`map` to `odom` moved by 0.66 m and then by 0.66 m, each in one step. `odom` to `base_footprint` moved by 7 mm and 19 mm, its
slow drift while the robot stood, and did not react. The composed pose followed the pose you gave: the second line is 6 mm
from the false pose, the third 5 mm from the published true pose. The first line, before any `/initialpose`, was 0.04 m from
the truth; `/clock` read 25 s at that point.

If your first line is metres away from marker A plus the `/odom_gt` offset, AMCL lost track while the robot stood; the
`/initialpose` steps above reset it, and so does a restart with `scripts/up.sh`.

The `map` to `odom` stamps run about 1 s ahead of the odometry (0.88 to 0.96 s in this session): AMCL stamps its transform
`transform_tolerance` (1.0 s in `nav2_params.yaml`) into the future, so that lookups at the current time succeed between its
updates.

Check: after each `/initialpose`, `map` to `odom` moves by about the offset you gave, `odom` to `base_footprint` by 2 cm or
less, and "robot in map" lands within a few centimetres of the pose you published.

### 1.4 Draw the tree with view_frames

Get every edge of the tree with its rate.

```bash
ros2 run tf2_tools view_frames
# [view_frames]: Listening to tf data for 5.0 seconds...
# [view_frames]: Generating graph in frames.pdf file...
ls
# frames_2026-11-28_00.35.51.gv  frames_2026-11-28_00.35.51.pdf
```

The edges, from the `.gv` file:

| Parent to child | Average rate | Kind |
|---|---|---|
| `map` to `odom` | 10.3 Hz | dynamic (AMCL) |
| `odom` to `base_footprint` | 50.3 Hz | dynamic (EKF) |
| `base_footprint` to `base_link` | 50.3 Hz | dynamic (`trunk_tf`) |
| `base_link` to `trunk`, `lidar_link`, `camera_link`, `chase_cam` | "10000" | static |
| `trunk` to `imu_link` and the four `*_hip_link` | static and 250 Hz | `imu_link` static; hips follow `/joint_states` |
| `*_hip_link` to `*_upper_leg_link` to `*_lower_leg_link` | 250 Hz | dynamic (`robot_state_publisher`) |
| `*_lower_leg_link` to `*_foot_link`, `camera_link` to `camera_optical`, `lidar_link` to `lidar_visual` | "10000" | static |

A second session gave 10.29, 50.29 and 50.29 Hz for the first three rows, a third (2026-11-29) 10.28, 50.32 and 50.28 Hz. Static transforms show a rate of 10000 and a most
recent time of 0.0: they have no time. `robot_state_publisher` sends them once on `/tf_static` with `TRANSIENT_LOCAL`
durability, so a listener that starts later still receives them ([chapter 4](04-ros2-from-scratch.md#23-miss-a-message-that-was-published-before-you-subscribed));
every other transform is streamed on `/tf` with a stamp. Every edge says `Broadcaster: default_authority`, so `view_frames`
does not tell you who publishes what; `ros2 topic info -v /tf` (task 1.2) does.

![The TF tree drawn from map down to the four feet and the sensor frames, edges coloured by publisher, static edges dashed](img/c04-tf-tree.png)

*The table above as a tree. Edge colour is the publisher, from the "Kind" column and `ros2 topic info -v /tf`; dashed edges are static. Leg prefixes `lf`, `rf`, `lh`, `rh` are the URDF names.*

<video controls muted playsinline src="../media/c04-go2-frames.mp4"></video>

*Leg frames move with the joints, which in the ROS stack means `/tf` from `robot_state_publisher` and `/joint_states`; `lidar_link` and `camera_link` (orange spheres) stay fixed to `base_link`, which means `/tf_static`. MuJoCo Go2 with the legs moved kinematically in a trot pattern, not a recording of the Gazebo stack.*

Each frame has exactly one parent. If two nodes publish the same child frame, TF keeps whichever message arrived last, so the
tree changes from message to message. This stack has three places where that could happen, and each is configured away:

- `sim.launch.py` starts `gt_odom.py`, which also publishes `odom` to `base_footprint`, only with `odom:=gt`. Run it that way and
  do not start `estimation.launch.py`.
- `slam_toolbox` would publish its own `map` to `odom`. `config/slam.yaml` sets `map_frame: slam_map` and
  `transform_publish_period: 0.0`, so it publishes no transform and AMCL stays the only parent of `odom`.
- CHAMP's own `footprint_to_odom` EKF is not started, through the `gt_odom` argument that the patch adds
  ([chapter 3](03-install-and-first-run.md#12-read-what-the-patch-changes)).

![Left: map to odom to base_footprint, one publisher per edge. Right: amcl and slam_toolbox both publishing a parent of odom](img/c04-one-parent.png)

*The second case from the list above, had `slam_toolbox` been left to publish its transform.*

Check: the tree has `map` at the root, and `map` to `odom` runs near 10 Hz while `odom` to `base_footprint` runs near 50 Hz.

### 1.5 Read the transform that carries the tilt

`odom` to `base_footprint` should carry x, y and yaw; `base_footprint` to `base_link` should carry the rest: trunk height, roll
and pitch. Check that it does, and see what the stack looked like when it did not.

```bash
ros2 run tf2_ros tf2_echo base_footprint base_link
ros2 topic echo --once /odom_gt --field pose.pose.position.z
```

```
At time 20.420000000
- Translation: [0.000, 0.000, 0.228]
- Rotation: in Quaternion (xyzw) [0.001, -0.002, 0.000, 1.000]
- Rotation: in RPY (degree) [0.095, -0.206, 0.000]
...
0.21562221685796693
```

`trunk_tf` computes this edge from the IMU's roll and pitch and the height of the two lowest feet;
[chapter 1, task 4.2](01-legged-robot-foundations.md#42-measure-base_footprint-to-base_link) derives it and works through these
numbers. It reads 1.2 cm more than the true trunk height because Gazebo's foot spheres sink 12 mm into the floor, so
`base_footprint` lies 1.2 cm under the floor.

The floor confirms it. The lidar's lowest beam points 15 degrees down and hits the floor in a ring about 1.2 m around the
robot. `docs/exercises/floor_ring.py` takes one `/lidar/points` message, keeps the points of the lowest elevation angle, and
moves them into `base_footprint` with the full transform from TF (rotation and translation):

```bash
python3 docs/exercises/floor_ring.py --ros-args -p use_sim_time:=true
```

```
lowest ring (-15 deg): 900 pts  horizontal distance median 1.177 m  z in base_footprint median 0.012  mean 0.021  min 0.002  max 0.250  (lidar_link z in base_footprint 0.328)
gt z 0.2155
```

Two more scans gave medians of 0.013 and 0.013 m at 1.173 and 1.176 m. The median is the floor: +0.012 m in `base_footprint`,
which is exactly the 0.228 − 0.2156 = 0.012 m that TF and ground truth disagree by. The mean and the maximum are pulled up by a
few points that are not on the floor: a point of the −15° ring at z = 0.25 m is only $(0.328 - 0.25)/\tan 15° = 0.29$ m from
the lidar, where the robot's own legs are (my inference from the geometry; I did not plot those points). The geometry checks out the other way too: the
lidar is 0.328 − 0.012 = 0.316 m above the floor, and $0.316 / \tan 15° = 1.18$ m is where the beam should land; the slant
range along it is $0.316 / \sin 15° = 1.22$ m.

What it was before. Until this stack published the edge itself, CHAMP's `base_to_footprint_ekf` did, and it still can:
`sim.launch.py base_tf:=champ`. Its estimator needs foot contacts, and nothing publishes `/foot_contacts` here (`ros2 doctor`
in chapter 4 flagged it), so it assumes straight legs. On a stack started that way:

```
At time 15.385000000
- Translation: [0.000, 0.000, 0.426]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
```

```bash
ros2 topic echo --once /base_to_footprint_pose --field pose.pose     # position z: 0.4259999990463257 (published in both modes)
```

```
lowest ring (-15 deg): 900 pts  horizontal distance median 1.177 m  z in base_footprint median 0.211  mean 0.220  min 0.200  max 0.448  (lidar_link z in base_footprint 0.526)
gt z 0.2160
```

The same floor now reads +0.211 m: `base_footprint` lies 0.426 − 0.216 = 0.210 m under the floor, everything expressed in
`base_footprint` or `odom` is 0.21 m too high, and roll and pitch never reach TF.

![Side view of the Go2 to scale with base_tf:=champ: base_link 0.217 m above the floor, base_footprint 0.426 m below base_link and 0.209 m below the floor, and the lowest lidar beam reaching the floor](img/c04-footprint-error.png)

*The `base_tf:=champ` case to scale, MuJoCo Go2 posed at the ground-truth height of 0.217 m in an earlier session. The dashed line is where CHAMP's transform puts `base_footprint`; the lowest beam, drawn from the 0.1 m lidar offset, reaches the floor 1.18 m ahead, as the ring measured above. With the default `base_tf:=legs` the dashed line moves up to 1.2 cm under the floor.*

Why it matters. The roll and pitch are what make a height band work at range. Picture the trunk pitched nose-down by a small
angle $\delta$ that TF does not know about: every point the lidar sees is then reported as if the sensor were level, so a
point far ahead appears higher than it is, by an amount that grows with its distance.

The derivation, for pitch (roll is the same with $y$ in place of $x$ and $R_x$ in place of $R_y$). Take a point at horizontal
distance $d$ ahead and height $z$, both measured in the levelled frame centred on the lidar: $p = (d, 0, z)^\top$. The real
sensor frame is the levelled one turned by $R_y(\delta)$, so the sensor measures the same point as

$$
p_s = R_y(\delta)^\top p
    = \begin{bmatrix} \cos\delta & 0 & -\sin\delta \\ 0 & 1 & 0 \\ \sin\delta & 0 & \cos\delta \end{bmatrix}
      \begin{bmatrix} d \\ 0 \\ z \end{bmatrix}
    = \begin{bmatrix} d\cos\delta - z\sin\delta \\ 0 \\ d\sin\delta + z\cos\delta \end{bmatrix}.
$$

A pipeline that believes the sensor is level takes $p_s$ as the levelled coordinates, so it reports the height
$z' = d\sin\delta + z\cos\delta$ and the error is

$$
\Delta z = z' - z = d\sin\delta + z(\cos\delta - 1) \approx d\sin\delta \approx d\,\delta ,
$$

because $z(\cos\delta - 1) \approx -z\delta^2/2$ is second order (0.7 mm at 3.6° for a floor point, $z = -0.33$ m below the lidar). A positive $\delta$ (nose
down under REP-103) raises the reported point. The same error is often written $d\tan\delta$: that is the picture of a beam
that leaves the lidar horizontal in the sensor frame and hits a wall at horizontal distance $d$, where the hit is
$d\tan\delta$ off the height the level assumption gives it. In both forms $d$ is the horizontal distance to the point, not the
slant range along the beam, and for small $\delta$ the two agree to first order
($\sin\delta \approx \tan\delta \approx \delta$ in radians).

Worked example. At the 3.6° of roll measured while walking in chapter 7, a wall 3 m to the side moves by
$3 \sin 3.6° = 0.188$ m ($3 \tan 3.6° = 0.189$ m, $3 \times 0.0628 = 0.188$ m), which is a third of the 0.6 m scan band.
[Module m00](../modules/m00_math/README.md#height-error-from-an-uncorrected-tilt) works the same case for a general rotation. `lidar_odom.py` and `pointcloud_to_laserscan`
both transform through `base_footprint`, so with `trunk_tf` they get the tilt for free; with CHAMP's constant they could not,
and their bands sat 0.21 m higher in that frame (`estimation.launch.py base_tf:=champ` still uses 0.30 to 0.90 m and 0.30 to
1.0 m for that reason).

Check: `tf2_echo base_footprint base_link` prints z between 0.22 and 0.23 m with roll and pitch of a fraction of a degree,
`/odom_gt` puts the trunk near 0.216 m, and `floor_ring.py` puts the floor at about +0.012 m.

Common mistakes: reading a moved robot. `floor_ring.py` assumes the robot stands on open floor; within 1.2 m of a wall or a box
part of the ring lands on it and the mean goes up, so compare medians. And a robot that is still walking (CHAMP keeps the last
`/cmd_vel`) gives a median that changes from scan to scan; publish a zero command first.

### 1.6 Read the camera optical frame

Confirm that `camera_optical` follows the optical convention. `sensors.xacro` attaches it to `camera_link` with
`rpy="-1.5707963 0 -1.5707963"`:

```bash
ros2 run tf2_ros tf2_echo camera_link camera_optical
```

```
At time 0.0
- Translation: [0.000, 0.000, 0.000]
- Rotation: in Quaternion (xyzw) [-0.500, 0.500, -0.500, 0.500]
- Rotation: in RPY (radian) [-1.571, 0.000, -1.571]
- Rotation: in RPY (degree) [-90.000, 0.000, -90.000]
- Matrix:
  0.000  0.000  1.000  0.000
 -1.000  0.000  0.000  0.000
 -0.000 -1.000  0.000  0.000
  0.000  0.000  0.000  1.000
```

The columns of the rotation are the optical axes written in `camera_link`: optical x is (0, −1, 0), to the right; optical y
is (0, 0, −1), down; optical z is (1, 0, 0), forward. How the matrix follows from the URDF `rpy` is worked through in
[module m00](../modules/m00_math/README.md#camera-optical-frame). A depth pixel on the optical axis at depth $d$ is
$(0, 0, d)$ in `camera_optical` and $(d, 0, 0)$ in `camera_link`: straight ahead.

![Three 3-D axis triads: camera_link, camera_optical, and both at the same origin](img/c04-optical-frame.png)

*The columns of $R$ drawn: optical z lies on link x, optical x on link −y, optical y on link −z.*

Check: the third column of the matrix is (1, 0, 0), so the optical axis points along `camera_link` x.

## Task 2: Look up transforms in time

### 2.1 Ask for the latest transform and for one at a stamp

Run a node that asks TF for `odom` to `base_footprint` at four times. Code uses TF through a buffer and a listener;
`docs/exercises/tf_lookup.py` does this:

```python
buf = Buffer()                                         # keeps 10 s of history by default
listener = TransformListener(buf, node, spin_thread=True)
buf.lookup_transform('odom', 'base_footprint', Time())                              # the latest it has
buf.lookup_transform('odom', 'base_footprint', now - Duration(seconds=30.0))        # 30 s ago
buf.lookup_transform('odom', 'base_footprint', now + Duration(seconds=0.5))         # 0.5 s ahead
buf.lookup_transform('odom', 'base_footprint', now + Duration(seconds=0.5), Duration(seconds=3.0))   # same, wait up to 3 s
```

`lookup_transform(target, source, time)` returns the transform that maps source coordinates into target coordinates, like
`tf2_echo target source`. The script asks once at start-up, waits 3 s of wall time, then asks the four questions:

```bash
python3 docs/exercises/tf_lookup.py --ros-args -p use_sim_time:=true
```

```
at once, now           ExtrapolationException: Lookup would require extrapolation at time 56.980000, but only time 56.971000 is in the buffer, when looking up transform from frame [base_footprint] to frame [odom]
now = 58.775 s
latest, Time()         ok, stamp 58.751
now - 30 s             ExtrapolationException: Lookup would require extrapolation into the past.  Requested time 28.775000 but the earliest data is at time 58.039000, when looking up transform from frame [base_footprint] to frame [odom]
now + 0.5 s            ExtrapolationException: Lookup would require extrapolation into the future.  Requested time 59.275000 but the latest data is at time 58.751000, when looking up transform from frame [base_footprint] to frame [odom]
now + 0.5 s, wait 3 s  ok, stamp 59.275
```

- `Time()` (zero) means "the latest you have", whatever its stamp. It does not fail for lack of time coverage, and it may be
  stale.
- A stamp means "interpolated at this instant". For sensor data this is the right choice: the robot moved between the scan and
  now, and the latest transform would place the points where the robot is now, not where it measured.
- The listener holds only what it has heard since it started: here 0.7 s of simulated time, so 30 s ago is not there.
- A time that has not happened yet fails at once; with a timeout the lookup waits, and succeeds once the publisher reaches it.

Check: `Time()` and the lookup with a timeout succeed; the other two print `into the past` and `into the future`.

Common mistakes: the first line varies with how much the listener has heard. In two other runs it was
`LookupException: "odom" passed to lookupTransform argument target_frame does not exist`: no message had arrived yet.

### 2.2 Read an ExtrapolationException

Learn which side and by how much from the message alone. An earlier probe on the loaded machine (load average above 40)
produced the three kinds:

```
tf2.ExtrapolationException: Lookup would require extrapolation into the past.  Requested time 880.096000 but the earliest data is at time 880.100000, when looking up transform from frame [lidar_link] to frame [base_footprint]
ExtrapolationException : Lookup would require extrapolation into the future.  Requested time 935.490000 but the latest data is at time 934.979000, when looking up transform from frame [base_footprint] to frame [odom]
ExtrapolationException : Lookup would require extrapolation into the past.  Requested time 904.990000 but the earliest data is at time 934.400000, when looking up transform from frame [base_footprint] to frame [odom]
```

The first came from a node that had just started: its listener had 4 ms less history than the first scan it received needed.
The lidar lookup can fail at all because the chain from `lidar_link` to `base_footprint` includes the dynamic `base_footprint`
to `base_link`; a chain of static transforms has no time and never raises these errors. The second asked for `now + 0.5 s`, the
third for `now − 30 s`. A stamped lookup that fails into the future by a few tens of milliseconds means the publisher is late,
and a timeout fixes it.

![Three time axes, one per exception, each showing the span of the buffer and the requested time outside it](img/c04-lookup-time.png)

*The three messages above on their own time axes (note the different scales): 4 ms before the earliest data, 0.511 s after the latest, 29.4 s before the earliest.*

`lidar_odom.py` uses both forms: a stamped lookup with a 0.3 s timeout, and the latest transform as a fallback when the
stamped one fails on a loaded machine ([chapter 9](09-state-estimation.md#22-read-the-six-steps)).

Check: for each of the three messages you can say whether the request was before the buffer or after it, and by how much.

### 2.3 Diagnose a lookup on the wrong clock

Run the same script without `use_sim_time` and explain the result:

```bash
python3 docs/exercises/tf_lookup.py
```

```
at once, now           LookupException: "odom" passed to lookupTransform argument target_frame does not exist.
now = 1795846701.248 s
latest, Time()         ok, stamp 61.757
now - 30 s             ExtrapolationException: Lookup would require extrapolation into the future.  Requested time 1795846671.247732 but the latest data is at time 62.740000, when looking up transform from frame [base_footprint] to frame [odom]
now + 0.5 s            ExtrapolationException: Lookup would require extrapolation into the future.  Requested time 1795846701.747732 but the latest data is at time 62.740000, when looking up transform from frame [base_footprint] to frame [odom]
now + 0.5 s, wait 3 s  ExtrapolationException: Lookup would require extrapolation into the future.  Requested time 1795846701.747732 but the latest data is at time 64.839000, when looking up transform from frame [base_footprint] to frame [odom]
```

The node's clock is the system clock, so "now" is a Unix time near 1.8e9 s, while the transforms are stamped in simulated
seconds. Even `now − 30 s` is "in the future", and no timeout helps. Only `Time()` works, because it ignores the clock. This
is the TF form of the silent echo of [chapter 4](04-ros2-from-scratch.md#24-measure-on-the-right-clock).

![Troubleshooting ladder for an ExtrapolationException: a Unix requested time, into the future, into the past by a few ms at start-up, into the past beyond the buffer, each with its cause](img/c04-tf-lookup-tree.png)

*The three probe messages as a checklist. The first row is not one of them: it is the wall-clock mismatch of [chapter 4](04-ros2-from-scratch.md), task 2.4, as a TF lookup would meet it.*

Check: the requested times are about 1.8e9 s and the data at the simulated time that `/clock` shows; with
`-p use_sim_time:=true` both are at that simulated time.

### 2.4 Let TF compose a chain

Ask for a transform across several edges; TF multiplies them for you:

```bash
ros2 run tf2_ros tf2_echo odom lidar_link
```

```
At time 28.110000000
- Translation: [-0.009, 0.028, 0.328]
- Rotation: in Quaternion (xyzw) [0.001, -0.003, -0.005, 1.000]
```

The height is 0.1 m (`base_link` to `lidar_link`) plus about 0.228 m (`base_footprint` to `base_link`); x, y and yaw are the
drift of `odom` to `base_footprint` while the robot stood, and the small x and y parts of the rotation are the trunk's tilt,
which `trunk_tf` passes on. With `base_tf:=champ` the lidar sat at z = 0.526 m in `base_footprint` (0.1 + 0.426, the last field
of `floor_ring.py` in task 1.5) and carried no tilt.

Module m00 does the same multiplication [by hand](../modules/m00_math/README.md#compose-a-chain-by-hand) for one lidar point.

Check: the z of `odom` to `lidar_link` is 0.1 m more than the z that `tf2_echo base_footprint base_link` prints, about 0.33 m.

## Task 3: Find the faults in a broken tree

`docs/exercises/broken_tree.launch.py` publishes a small version of this robot's sensor tree with static transforms only. It
has two faults: one transform is wrong and one frame has no parent. Find both with the three tools before you read 3.5. Do
not read the launch file below its docstring, which lists the expected tree:

```
base_footprint -> base_link -> lidar_link, camera_link -> camera_optical, trunk -> imu_link
```

### 3.1 Start the broken tree

Start the five static publishers of the exercise on their own. The frame names are the robot's, so stop the stack first:

```bash
scripts/stop.sh
ros2 launch docs/exercises/broken_tree.launch.py
```

```
[INFO] [static_transform_publisher-1]: process started with pid [...]
...
[static_transform_publisher-1] [INFO] [...] [footprint_to_base]: Spinning until stopped - publishing transform
```

Check: `ros2 node list` in a second terminal shows five nodes: `/base_to_camera`, `/base_to_lidar`, `/camera_to_optical`,
`/footprint_to_base`, `/trunk_to_imu`.

### 3.2 Ask tf2_echo

Look up each sensor from `base_link` and compare with task 1:

```bash
ros2 run tf2_ros tf2_echo base_link lidar_link       # Translation: [0.000, 0.000, 0.100], as on the robot
ros2 run tf2_ros tf2_echo base_link imu_link
```

```
[INFO] [...] [tf2_echo]: Waiting for transform base_link ->  imu_link: Invalid frame ID "base_link" passed to canTransform argument target_frame - frame does not exist
[INFO] [...] [tf2_echo]: Waiting for transform base_link ->  imu_link: Could not find a connection between 'base_link' and 'imu_link' because they are not part of the same tree.Tf has two or more unconnected trees.
```

```bash
ros2 run tf2_ros tf2_echo camera_link camera_optical
```

```
At time 0.0
- Translation: [0.000, 0.000, 0.000]
- Rotation: in Quaternion (xyzw) [-0.500, -0.500, 0.500, 0.500]
- Rotation: in RPY (radian) [-1.571, 0.000, 1.571]
- Rotation: in RPY (degree) [-90.000, 0.000, 90.000]
- Matrix:
  0.000 -0.000 -1.000  0.000
  1.000  0.000  0.000  0.000
 -0.000 -1.000  0.000  0.000
  0.000  0.000  0.000  1.000
```

Check: `imu_link` cannot be reached from `base_link`, and the optical rotation differs from the one in task 1.6.

Common mistakes: the first line of `tf2_echo` says `frame does not exist` even for a frame that is there; the listener has not
heard anything yet. Read the second line.

### 3.3 Ask tf2_monitor

Find the frame that has no parent. `tf2_monitor` listens for 10 s and lists every frame that has a parent:

```bash
ros2 run tf2_ros tf2_monitor
```

```
Gathering data on all frames for 10 seconds...

RESULTS: for all Frames

Frames:
Frame: base_link, published by <no authority available>, Average Delay: 59.9426, Max Delay: 59.9426
Frame: camera_link, published by <no authority available>, Average Delay: 59.9373, Max Delay: 59.9373
Frame: camera_optical, published by <no authority available>, Average Delay: 59.9426, Max Delay: 59.9426
Frame: imu_link, published by <no authority available>, Average Delay: 59.9452, Max Delay: 59.9452
Frame: lidar_link, published by <no authority available>, Average Delay: 59.9455, Max Delay: 59.9455

All Broadcasters:
Node: <no authority available> 384.467 Hz, Average Delay: 59.9426 Max Delay: 59.9455
```

The expected tree has six child frames; `trunk` is missing from the list, so nothing gives it a parent. The delay (about
60 s in this run) is the time since the static publishers started: they stamp their transforms once, at start-up. With
two frames, `ros2 run tf2_ros tf2_monitor base_link imu_link` repeats the `not part of the same tree` message of 3.2.

Check: the list has five frames and no `trunk`.

### 3.4 Draw it with view_frames

See both faults' effect on the shape of the tree.

```bash
ros2 run tf2_tools view_frames
```

![view_frames output of the broken tree: base_footprint to base_link to camera_link, lidar_link and camera_optical in one tree, and trunk to imu_link as a second tree with no connection](img/c05-broken-tree-frames.png)

*`view_frames` on the broken tree. Two trees: `trunk` to `imu_link` stands on its own, because nothing publishes `base_link` to `trunk`.*

The edges in the `.gv` file:

```
"base_link" -> "lidar_link"
"base_footprint" -> "base_link"
"base_link" -> "camera_link"
"camera_link" -> "camera_optical"
"trunk" -> "imu_link"
```

Check: the drawing shows two separate trees.

### 3.5 Fix both and check

Correct the launch file and confirm the fix with `tf2_echo` and RViz. The two faults:

- Missing frame: nothing publishes `base_link` to `trunk`. In the robot's URDF that joint is fixed with zero offset.
- Wrong transform: `camera_link` to `camera_optical` has yaw +1.5708 instead of −1.5708. Its rotation's third column is
  (−1, 0, 0): the optical axis points backwards, and optical x points left.

Copy the launch file, flip the yaw sign and add the missing edge:

```bash
cp docs/exercises/broken_tree.launch.py $HOME/fixed_tree.launch.py
# edit: yaw=1.5707963 -> yaw=-1.5707963, and add  static('base_to_trunk', 'base_link', 'trunk'),
diff docs/exercises/broken_tree.launch.py $HOME/fixed_tree.launch.py
```

```
22c22,23
<         static('camera_to_optical', 'camera_link', 'camera_optical', roll=-1.5707963, yaw=1.5707963),   # fault 1: yaw sign
---
>         static('camera_to_optical', 'camera_link', 'camera_optical', roll=-1.5707963, yaw=-1.5707963),   # fault 1: yaw sign
>         static('base_to_trunk', 'base_link', 'trunk'),
```

Stop the broken tree (Ctrl-C) and start yours:

```bash
ros2 launch $HOME/fixed_tree.launch.py
ros2 run tf2_ros tf2_echo camera_link camera_optical    # Quaternion (xyzw) [-0.500, 0.500, -0.500, 0.500], RPY degree [-90.000, -0.000, -90.000]
ros2 run tf2_ros tf2_echo base_link imu_link            # Translation: [0.000, 0.000, 0.000]
```

`view_frames` now draws one tree, with `base_link` to `trunk` to `imu_link`.

![Two panels of 3-D axes. Left, as launched: optical z points backwards along minus camera_link x, optical x points left. Right, fixed: optical z forward, x right, y down](img/c05-broken-optical.png)

*The rotation of `camera_link` to `camera_optical` from the two `tf2_echo` matrices above; faded axes are `camera_link`. Optical y points down in both, which is why the fault is easy to miss in a camera image that is only mirrored and rotated.*

Look at the same two trees in RViz. Start it on the course config with `base_link` as the fixed frame, once with the broken
tree running and once with yours:

```bash
rviz2 -d src/go2_nav_sim/rviz/go2.rviz -f base_link
```

In the Displays panel, expand TF. With the broken tree its status is `Warn` (orange); with yours it is `Ok`. The figure
below has the RobotModel display unticked, to leave only the frames.

![RViz TF display of the broken and the fixed tree, seen from in front of the robot and to its left. Left: the camera_optical triad has its blue z axis pointing back towards base_link. Right: blue z points forward, away from the robot, red x to the robot's right, green y down](img/c05-broken-optical-rviz.png)

*RViz with `go2.rviz`, fixed frame `base_link`, TF names off and arrows on, seen from in front of the robot and to its left; the triad nearest the viewer is `camera_link` and `camera_optical` at the same origin, and behind it, from the top, `lidar_link`, `base_link` and `base_footprint`. Left, as launched: optical z (blue) points back along the body. Right, fixed: optical z points forward, towards the viewer, and optical x (red) to the robot's right.*

Check: `tf2_echo camera_link camera_optical` matches task 1.6, `tf2_echo base_link imu_link` prints a transform, and the TF
display in RViz reads `Status: Ok`.

Common mistakes: starting a second `static_transform_publisher` for `camera_link` to `camera_optical` next to the broken one
did not fix it. Both publish the same child; the listener in my run kept the wrong one. Fix the publisher that is wrong, do not
add a second. The same happens when the broken tree is still running while you start yours: in my run `tf2_echo` then printed
the broken rotation `[-0.500, -0.500, 0.500, 0.500]`.

Before you go on, stop the fixed tree with Ctrl-C in its terminal, then check with `ros2 node list` that none of the five
publishers is left. `scripts/stop.sh` does not stop it (its patterns do not match `static_transform_publisher` or
`ros2 launch` of a file outside the packages), and a tree left running keeps publishing a static `base_footprint` to
`base_link` at z = 0.217 and its own camera frames next to the robot's publishers. Then start the stack again with
`scripts/up.sh` for the exercise.

## Exercise

A depth pixel on the optical axis of the robot's camera reads 2.0 m. Where is that point in `base_link`? Work it out from
task 1.1 and 1.6, then check it with `lookup_transform('base_link', 'camera_optical', Time())` on the running stack.

Answer: in `camera_link` the point is $R\,(0,0,2)^\top = (2, 0, 0)$; adding the 0.28 m forward and 0.03 m up of `camera_link`
gives (2.28, 0, 0.03) m in `base_link`. TF printed `[2.28000000e+00 5.35897930e-08 3.00000536e-02]`.

## Pitfalls and checks

Direction. `tf2_echo A B` and `lookup_transform(A, B, t)` give the pose of B in A, the transform that maps B coordinates
into A. Swapping the arguments gives the inverse,

$$
T_{AB} = \begin{bmatrix} R & t \\ 0 & 1 \end{bmatrix}
\quad\Longrightarrow\quad
T_{BA} = T_{AB}^{-1} = \begin{bmatrix} R^\top & -R^\top t \\ 0 & 1 \end{bmatrix},
$$

which follows from solving $p_A = R\,p_B + t$ for $p_B$. Only when $R = I$ is the inverse translation just $-t$. On the
running stack, `tf2_echo base_link lidar_link` printed `[0.000, 0.000, 0.100]` and `tf2_echo lidar_link base_link`
`[0.000, 0.000, -0.100]`; `base_link camera_link` printed `[0.280, 0.000, 0.030]` and `camera_link base_link`
`[-0.280, 0.000, -0.030]`, all with the identity rotation. With a rotation, as for `lf_foot_link` (quaternion
`[0.009, -0.519, -0.006, 0.854]` in `base_link`, standing), negating the translation is wrong.

Conventions to keep straight.

- REP-103 body axes: x forward, y left, z up; optical frames z forward, x right, y down (1.6).
- ROS quaternions are (x, y, z, w); `tf2_echo` labels them `(xyzw)`. MuJoCo's are (w, x, y, z).
- URDF `rpy="r p y"` means $R = R_z(y)\,R_y(p)\,R_x(r)$: roll about the fixed x axis first, then pitch, then yaw.
- `At time 0.0` marks a static transform; a static chain never raises an `ExtrapolationException`.

Time. Looking up a scan's transform at `Time()` instead of at its stamp puts the points where the robot is now, not where it
was. For a robot turning at $\omega$ and a lookup $\Delta t$ late, a point at range $d$ moves sideways by about

$$
\Delta y \approx d\,\omega\,\Delta t ,
$$

the arc length of a rotation $\omega\,\Delta t$ at radius $d$. Worked example: at $\omega$ = 0.5 rad/s, the 0.071 s by which
`/lidar_odom` lags its scan ([chapter 4](04-ros2-from-scratch.md#24-measure-on-the-right-clock)) and a wall 5 m away,
$\Delta y = 5 \times 0.5 \times 0.071 = 0.18$ m, more than three 5 cm map cells. Use the stamp, with a timeout (2.1).

Healthy against broken:

| Check | Healthy | Broken |
|---|---|---|
| `view_frames` | one tree from `map` down to every sensor and foot (1.4) | two trees, or a frame missing: a publisher is absent (3.4) |
| `tf2_echo base_footprint base_link` | z 0.22 to 0.23 m, small roll and pitch (1.5) | z 0.426 m, zero tilt: `base_tf:=champ` |
| `floor_ring.py` median z | +0.012 m (1.5) | +0.211 m: `base_footprint` 0.21 m under the floor |
| `tf2_echo camera_link camera_optical` | third column (1, 0, 0) (1.6) | optical axis along another link axis: wrong `rpy` (3.5) |
| requested time in an `ExtrapolationException` | a few ms to s from the buffer: a late publisher or a young listener | near 1.8e9 s: a node on the wall clock (2.3) |

Quick checks: a rotation matrix from `tf2_echo` has orthonormal columns and determinant +1, and a printed quaternion has norm
1 to three decimals; the Exercise's point (2.28, 0, 0.03) m checks the whole camera chain at once. When a frame is wrong,
find it with `tf2_echo` and `tf2_monitor` (3.2, 3.3), then fix the launch file or URDF that publishes it; a second publisher
for the same child does not override the first (3.5).

## Go deeper

- [Module 00, maths](../modules/m00_math/README.md): [Rodrigues' formula](../modules/m00_math/README.md#rodrigues-formula),
  [quaternion to matrix and back](../modules/m00_math/README.md#quaternion-to-matrix-and-back),
  [SE(2) and SE(3)](../modules/m00_math/README.md#se2-and-se3), the [optical frame](../modules/m00_math/README.md#camera-optical-frame)
  from the URDF `rpy`, and the [height error from an uncorrected tilt](../modules/m00_math/README.md#height-error-from-an-uncorrected-tilt),
  each checked against scipy and Pinocchio.
- [Module 18, tf2 lookups and time](../modules/m18_ros2/README.md#9-tf2-lookups-and-time): how often a lookup at `now()`
  succeeds on simulated time (0.46 of the time, because `/tf` comes at half the `/clock` rate there), and what a timeout and
  a separate listener node change.
- [Module 06, sensors](../modules/m06_sensors/README.md#time-offset-by-cross-correlation): a 6 ms delay between two IMUs found
  from their data, the case where the stamps themselves are wrong.

## Further reading

- ROS 2 documentation, Humble: `Tf2/Debugging-Tf2-Problems.rst` in https://github.com/ros2/ros2_documentation (the tools of
  task 3 on a different broken tree).
- K. M. Lynch and F. C. Park, *Modern Robotics*, chapter 3 (rigid-body motions): https://hades.mech.northwestern.edu/index.php/Modern_Robotics

Next: [6. Import the Go2](06-import-the-go2.md)
