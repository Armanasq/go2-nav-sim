# 1. Legged robot foundations

Most ROS 2 tutorials assume a wheeled base. Its pose changes only when the wheels turn, wheel encoders give odometry, and a
diff-drive controller turns `/cmd_vel` into wheel speeds. A quadruped breaks each of these assumptions. This chapter finds the
differences in the Go2 files and maps them onto the layers of this stack.

| | |
|---|---|
| Goal | Read the Go2's joints, gait and frames from its files, and place its gait controller among the other ways to make a quadruped walk. |
| Time | 1.5 h |
| Before you start | Tasks 1 to 3 read files that `scripts/setup.sh` fetches ([chapter 3](03-install-and-first-run.md), task 1). Without them, read the outputs shown here and run the commands later. Task 4.2 needs the running stack. |
| You will learn | what a floating base and switching contacts mean for ROS; what CHAMP reads and what it ignores; how CHAMP compares with model-predictive control and a learned policy; how `base_footprint` → `base_link` is built from the IMU and the legs, and why CHAMP's own version reads a constant 0.426 m here. |

## Task 1: Read the robot description

### 1.1 Count the joints and the mass

Objective: see from the URDF that the trunk is not attached to anything and the legs have 12 motors.

```bash
source env.sh
xacro src/go2_nav_sim/urdf/go2_nav.xacro > /tmp/go2.urdf
python3 - <<'EOF'
import xml.etree.ElementTree as ET
r = ET.parse('/tmp/go2.urdf').getroot()
j = [x for x in r.findall('joint') if x.get('type') == 'revolute']
print(len(j), 'revolute,', sum(x.get('type') == 'fixed' for x in r.findall('joint')), 'fixed')
for x in j[:3]:
    l = x.find('limit'); print(x.get('name'), x.find('axis').get('xyz'), l.get('lower'), l.get('upper'), l.get('effort'))
print('mass %.2f kg' % sum(float(i.find('mass').get('value')) for i in r.iter('inertial')))
EOF
```

```
12 revolute, 11 fixed
rf_hip_joint 1 0 0 -1.0472 1.0472 23.7
rf_upper_leg_joint 0 1 0 -1.5708 3.4907 23.7
rf_lower_leg_joint 0 1 0 -2.7227 -0.83776 35.55
mass 15.10 kg
```

The root link, `base_link`, has no parent joint, so the simulator (or an estimator, on hardware) supplies all six degrees of
freedom of the trunk pose. The joint called `floating_base`, between `base_link` and `trunk`, is fixed despite its name; Gazebo
gives every root link six free degrees of freedom. Each leg has three revolute joints. The left front leg, from `const.xacro`
and `leg.xacro` (the right legs mirror the hip limits):

| Joint | Name here | Axis | Range (rad) | Effort limit (N·m) |
|---|---|---|---|---|
| hip abduction / adduction | `lf_hip_joint` | x | -1.047 to 1.047 | 23.7 |
| hip flexion (thigh) | `lf_upper_leg_joint` | y | -1.571 to 3.491 | 23.7 |
| knee (calf) | `lf_lower_leg_joint` | y | -2.723 to -0.838 | 35.55 |

The legs are `lf`, `rf`, `lh` and `rh` (left/right, front/hind). Unitree's own files call the same joints `FL_hip_joint`,
`FL_thigh_joint` and `FL_calf_joint`; a leftover `config/_robot_control.yaml` in `go2_description` still uses those names. The
foot is a fixed joint to a sphere of 2 cm radius.

![Go2 render with each leg coloured, the joint axes of the front left leg and the base frame](img/c00-01-go2-joints.png)

*The MuJoCo Menagerie Go2 with one colour per leg, the three joint axes of the front left leg and the base frame (x red, y green, z blue). Menagerie uses Unitree's leg names; the URDF in this stack uses `lf`, `rf`, `lh`, `rh`.*

![Side and front sketch of one leg with link lengths, joint ranges and effort limits](img/c00-01-leg-geometry.png)

*One leg of the URDF: link lengths and hip offset from `const.xacro`, the allowed range of each joint shaded, with its effort limit from the table. The pose drawn is only an example.*

Common mistakes: `xacro: command not found` means the shell has not sourced `env.sh`.

Forward and inverse kinematics of one leg, checked against MuJoCo and Pinocchio, are in
[module 04](../modules/m04_kinematics/README.md); why the floating base cannot be actuated directly is in
[module 01](../modules/m01_anatomy/README.md).

Check: 12 revolute joints, 15.10 kg.

## Task 2: See how a trot moves the feet and the trunk

### 2.1 Read the gait parameters

Objective: find the numbers that set the stride.

```bash
grep -E 'max_|swing_height|stance_depth|stance_duration|nominal_height' \
  src/third_party/unitree-go2-ros2/robots/configs/go2_config/config/gait/gait.yaml
```

```
      max_linear_velocity_x : 0.3
      max_linear_velocity_y : 0.25
      max_angular_velocity_z : 0.5
      swing_height : 0.04
      stance_depth : 0.01
      stance_duration : 0.25
      nominal_height : 0.225
```

A foot is either in stance (on the ground, carrying load) or in swing, and each switch changes which constraints act on the
body, several times per second. CHAMP walks with a trot: the diagonal pairs `lf`+`rh` and `rf`+`lh` swing together
(`phase_generator.h`). One stride is 0.25 s of stance plus 0.25 s of swing. The trunk height oscillates at 4.0 Hz while walking,
twice per stride (measured on `/odom_gt`).

![Trot timing diagram: lf and rh in stance together, then rf and lh](img/c00-01-trot-gait.png)

*Trot timing from `phase_generator.h` and `gait.yaml`: each diagonal pair is in stance for 0.25 s while the other pair swings. The trunk-height line is a sketch of the 4.0 Hz oscillation, not data.*

<video controls muted playsinline src="../media/c00-01-trot-kinematic.mp4"></video>

*The same trot played back on the MuJoCo Go2 at quarter speed, pairs coloured as above: CHAMP's foot path at 0.2 m/s turned into joint angles with the closed-form IK of `modules/m04_kinematics`. Kinematics only; no physics and no CHAMP code runs here.*

![Foot trajectory: a Bezier swing arc above the ground line and a shallow stance curve below it](img/c00-01-foot-trajectory.png)

*One foot's path at 0.2 m/s, computed from the control points in `trajectory_planner.h` and the Go2 `gait.yaml` (swing_height 0.04 m, stance_depth 0.01 m, stance_duration 0.25 s). The swing overshoots the 5 cm stroke at both ends.*

Check: `stance_duration` is 0.25 s. CHAMP clips `/cmd_vel` to the three `max_` values.

### 2.2 Note what the sensors on the trunk feel

Objective: know why sensor data from a legged robot shakes.

`site/data/runs/w2/imu.json` holds the IMU of recorded run w2, about 20 rows per wall-clock second, timed in wall-clock seconds
from the start of the recording. Unlike the rest of this course, these times are not simulated time: `export_run.py` takes the
time at which the bag received each message, and the bag was recorded without simulated time. The rows run from 0.14 to 97.35
s, while the same run lasted 63.5 s of simulated time (`results/run_w2.json`). The first non-zero `/cmd_vel` in
`site/data/runs/w2/run.json`, on the same clock, is at 10.5 s: the robot stood until then and walked from then on. This
compares 6 wall-clock seconds of standing with 20 wall-clock seconds of walking:

```bash
python3 - <<'EOF'
import json
d = json.load(open('site/data/runs/w2/imu.json')); f = d['fields']
for name, t0, t1 in (('standing', 2, 8), ('walking', 20, 40)):
    rows = [r for r in d['rows'] if t0 <= r[0] < t1]
    print(name, '  '.join('%s %.1f to %.1f' % (k, min(r[f.index(k)] for r in rows), max(r[f.index(k)] for r in rows))
                         for k in ('az', 'gy', 'pitch_deg')))
EOF
```

```
standing az 7.0 to 12.4  gy -0.1 to 0.2  pitch_deg -0.5 to 0.0
walking az 4.6 to 18.8  gy -0.8 to 0.6  pitch_deg -2.8 to 1.1
```

Walking at 0.2 m/s, the trunk height varied between 0.206 and 0.219 m, roll between -2.1 and 3.6 degrees and pitch between -2.0
and 1.9 degrees ([chapter 7](07-make-it-walk.md#44-measure-how-the-trunk-moves-while-walking) has the command). A sensor bolted to the trunk sees all
of that.

<video controls muted playsinline src="../media/c00-01-trunk-motion.mp4"></video>

*Ten seconds of the dashboard (`media/go2_a2b_dashboard.mp4` from 0:40) while walking: the bottom row is the IMU on the trunk, and every step shows up in acceleration, angular rate and attitude.*

There is no wheel odometry either. Joint encoders tell you where the feet are relative to the trunk; they tell you how the
trunk moved only if you know which feet are on the ground and that they did not slip. That needs contact sensing, which this
Gazebo setup does not have. [Chapter 9](09-state-estimation.md) measures how far off CHAMP's leg odometry is here and what
replaces it.

Check: walking, the vertical acceleration `az` (m/s²) spans 14.2 m/s² against 5.4 m/s² standing, and the pitch rate `gy`
(rad/s) and the pitch angle span several times their standing range.

## Task 3: Place CHAMP in the control stack

### 3.1 Find what CHAMP reads

Objective: see from the source that the gait controller gets no feedback about the trunk.

```bash
grep -n -A1 'create_subscription' src/third_party/unitree-go2-ros2/champ/champ_base/src/quadruped_controller.cpp
grep -n 'double loop_rate' src/third_party/unitree-go2-ros2/champ/champ_base/src/quadruped_controller.cpp
```

```
69:    cmd_vel_subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
70-        "cmd_vel/smooth", 10, std::bind(&QuadrupedController::cmdVelCallback_, this,  std::placeholders::_1));
71:    cmd_pose_subscription_ = this->create_subscription<geometry_msgs::msg::Pose>(
72-        "body_pose", 1,  std::bind(&QuadrupedController::cmdPoseCallback_, this,  std::placeholders::_1));
49:    double loop_rate = 200.0;
```

CHAMP reads no IMU, no contact forces and no joint feedback, and it does not plan the motion of the centre of mass. Each cycle it
advances a phase clock per leg, places the next footstep with the Raibert heuristic, draws a Bezier swing curve, presses the
stance foot down by `stance_depth`, and solves inverse kinematics for each leg. The 12 joint positions go to the
`joint_trajectory_controller`, which turns position error into effort with the PID gains in `ros_control.yaml`. On flat ground
in simulation that is enough; a push, a slope or a slippery floor is not corrected. [Chapter 7](07-make-it-walk.md) changes the
gait parameters and measures the result.

![The five layers as blocks with their rates and the direction of commands and measurements](img/c00-01-layers.png)

*The layers of this stack: commands go up from Nav2 to the joints, joint states and sensor data come back down. In ros2_control, `gazebo_ros2_control/GazeboSystem` offers `effort` commands and `position` and `velocity` states; on a physical robot a driver plugin takes its place and the layers above stay the same ([chapter 6](06-import-the-go2.md)).*

![Block diagram of CHAMP: phase clock, Raibert foot placement, swing and stance trajectories, leg IK, joint PID, Gazebo](img/c00-01-champ-loop.png)

*CHAMP's loop. The node also subscribes to `/body_pose` (not drawn). The inputs in red are never read, so the only feedback in the loop is joint position and velocity into the PID.*

Check: two subscriptions only. `cmd_vel/smooth` is remapped to `/cmd_vel` in `champ_bringup/launch/bringup.launch.py`
(line 179).

### 3.2 Compare CHAMP with other controllers

Objective: know what would replace CHAMP, and what would stay the same.

```bash
grep -n update_rate src/third_party/unitree-go2-ros2/robots/configs/go2_config/config/ros_control/ros_control.yaml
```

```
4:    update_rate: 250  # Hz
```

![Four columns behind one /cmd_vel: CHAMP, convex MPC, MPC with WBIC, and an RL policy, each with what it reads, computes and sends to the joints](img/c00-01-controllers.png)

*Four ways to turn `/cmd_vel` into joint commands. CHAMP from its source (task 3.1); convex MPC from Di Carlo et al., IROS 2018; MPC with whole-body impulse control from Kim et al., arXiv 1909.06586; the RL policy from Rudin et al., CoRL 2021. Generated by `docs/img/c00-01-controllers.py`.*

Convex MPC plans ground reaction forces for a single rigid body over a horizon of up to 0.5 s, solved as a convex QP in under
1 ms at 20 to 30 Hz. WBIC adds a faster whole-body QP on the full model that turns those forces into joint torques. An RL policy
is a neural network trained in simulation that maps the command and proprioception to joint targets. All three read the trunk
state, which CHAMP does not. All four take the same `/cmd_vel` and drive the same ros2_control joints, so Nav2 and everything
above it would not change. None of the other three is part of this repository.

Check: `update_rate` is 250 Hz. At that rate ros2_control runs the joint PID under every column of the figure; CHAMP sends new
joint targets at 200 Hz (`loop_rate` in 3.1) and, in the figure, is the only column that reads nothing about the trunk.

## Task 4: Find where the trunk frame sits

### 4.1 Read the frame table

Objective: know which node publishes each frame.

The fixed frames come from the URDF you made in 1.1. This prints each fixed joint as parent and child, without the four feet:

```bash
python3 - <<'EOF'
import xml.etree.ElementTree as ET
r = ET.parse('/tmp/go2.urdf').getroot()
for j in r.findall('joint'):
    if j.get('type') == 'fixed' and 'foot' not in j.get('name'):
        print(j.find('parent').get('link'), '->', j.find('child').get('link'))
EOF
```

```
base_link -> trunk
trunk -> imu_link
base_link -> lidar_link
lidar_link -> lidar_visual
base_link -> camera_link
camera_link -> camera_optical
base_link -> chase_cam
```

| Frame | Meaning | Published by |
|---|---|---|
| `map` | fixed, globally consistent | AMCL (`map` to `odom`) |
| `odom` | continuous, drifts slowly | `gt_odom.py` with `odom:=gt`, or the EKF in `estimation.launch.py` |
| `base_footprint` | the trunk projected onto the ground, yaw only | `trunk_tf.py` (`base_footprint` to `base_link`), or CHAMP's `base_to_footprint_ekf` with `base_tf:=champ` |
| `base_link` | trunk origin, root of the URDF | |
| `trunk`, `imu_link`, `lidar_link`, ... | fixed children of `base_link` | `robot_state_publisher` |
| leg links | follow the 12 joints | `robot_state_publisher` from `/joint_states` |

![TF tree from map through odom, base_footprint and base_link to the sensors and the legs](img/c00-01-tf-tree.png)

*The TF tree drawn from `go2_nav.xacro`, `sensors.xacro` and the upstream `robot.xacro`, with who publishes each moving edge in the default stack (`base_tf:=legs`). `imu_link` and the legs hang from `trunk`, the sensors from `base_link`.*

The usual split is that `odom` to `base_footprint` carries x, y and yaw, and `base_footprint` to `base_link` carries the trunk
height, roll and pitch, so that TF can level a lidar mounted on `base_link`.

Check: `imu_link` hangs from `trunk`, and the lidar and camera from `base_link`, as in the figure. No line contains `map`,
`odom` or `base_footprint`: those edges move, so a node publishes them (the table), not the URDF.

### 4.2 Measure base_footprint to base_link

Objective: see the second transform move with the trunk, and know how it is computed. Run it with the stack up
([chapter 3](03-install-and-first-run.md), task 2), with the robot standing at A.

The picture first. `base_footprint` is the point on the floor under the trunk, with the same heading as the trunk and its z
axis along gravity. A wheeled base can bolt it to the chassis at a fixed height. A walking trunk bobs and rocks, so the
transform has to be measured: the IMU knows which way gravity points, and the legs know how far the trunk is above the feet.

```bash
ros2 run tf2_ros tf2_echo base_footprint base_link
ros2 topic info /foot_contacts --no-daemon
```

```
[INFO] [...] [tf2_echo]: Waiting for transform base_footprint ->  base_link: Invalid frame ID "base_footprint" passed to canTransform argument target_frame - frame does not exist
At time 20.420000000
- Translation: [0.000, 0.000, 0.228]
- Rotation: in Quaternion (xyzw) [0.001, -0.002, 0.000, 1.000]
- Rotation: in RPY (radian) [0.002, -0.004, 0.000]
- Rotation: in RPY (degree) [0.095, -0.206, 0.000]
Type: champ_msgs/msg/ContactsStamped
Publisher count: 0
Subscription count: 1
```

`tf2_echo` repeats the transform once a second until you press Ctrl-C; the block above shows the first one and leaves out the
matrix lines. The `Waiting for transform ... Invalid frame ID` line comes first because `tf2_echo` starts with an empty
buffer and has not yet received the frames; it is normal for a second or two. If no transform follows, the stack is not up.
`--no-daemon` reads the graph directly. Without it, `ros2` asks the ROS 2 daemon, which in one test with the stack up printed
`Unknown topic '/foot_contacts'`.

While the robot walked at 0.3 m/s (`ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"`), seven
seconds of the same echo printed a height of 0.221 to 0.226 m, roll from −2.26° to +0.58° and pitch from −0.85° to +0.79°.
`/odom_gt` put the standing trunk at 0.2156 m. Stop the walk with
`ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"`: the first time I stopped only the publisher, and the robot kept
walking until it was pressed against the far wall, 10 m from A. CHAMP keeps the last command it received.

Who publishes it. `src/go2_nav_sim/scripts/trunk_tf.py`, started by `sim.launch.py` with its default `base_tf:=legs`, computes
the transform 50 times a second from two inputs: the orientation in `/imu/data`, and the four foot positions in `base_link`,
which `robot_state_publisher` derives from the measured joint angles in `/joint_states` and the leg lengths in the URDF.

The derivation. Write the transform as a rotation $R$ and a translation $(0, 0, h)$: a point $p_b$ in `base_link` is
$p_f = R\,p_b + (0, 0, h)^\top$ in `base_footprint`.

*Rotation.* The IMU reports the trunk's orientation in the world as a unit quaternion $(x, y, z, w)$. Split it into ZYX Euler
angles, $R_{wb} = R_z(\psi)\,R_y(\theta)\,R_x(\phi)$: yaw $\psi$, then pitch $\theta$, then roll $\phi$. The two tilt angles of
the standard conversion are

$$
\phi = \operatorname{atan2}\!\big(2(wx + yz),\; 1 - 2(x^2 + y^2)\big), \qquad
\theta = \arcsin\!\big(2(wy - zx)\big).
$$

`base_footprint` keeps the trunk's heading but not its tilt, so it is the world frame turned by $R_z(\psi)$ alone. The rotation
from `base_link` into it is therefore what is left of $R_{wb}$ after the yaw is taken off:

$$
R = R_z(\psi)^\top R_{wb} = R_y(\theta)\,R_x(\phi)
  = \begin{bmatrix} \cos\theta & \sin\theta\sin\phi & \sin\theta\cos\phi \\ 0 & \cos\phi & -\sin\phi \\
    -\sin\theta & \cos\theta\sin\phi & \cos\theta\cos\phi \end{bmatrix}.
$$

ZYX is the order that makes this work: yaw is the outermost rotation, so removing it leaves exactly the tilt. In another
order the heading would leak into the tilt as soon as both are non-zero.

*Height.* Rotate each foot centre $f_i$ (in `base_link`) into the levelled frame, $f_i' = R\,f_i$. On flat ground the feet that
carry weight are the lowest ones, and their centres sit one foot radius $r$ above the floor. In a trot two feet are on the
ground at a time, so the node takes the two lowest:

$$
h = -\tfrac{1}{2}\left(f'_{(1),z} + f'_{(2),z}\right) + r, \qquad r = 0.02\ \mathrm{m},
$$

where $f'_{(1)}$ and $f'_{(2)}$ are the feet with the smallest $z'$. Units: metres throughout, angles in radians.

Worked example, from the standing robot above. TF gave the foot centres in `base_link` (`tf2_echo base_link lf_foot_link` and the
other three) as lf (0.201, 0.148, −0.208), rf (0.202, −0.148, −0.208), lh (−0.185, 0.147, −0.206) and rh (−0.184, −0.147, −0.206)
m. An IMU sample from the same standing period, read at a different instant from the `tf2_echo` block above (not the one
it shows), was the quaternion (0.00018, −0.00149, −0.00314, 0.99999), which gives $\phi = 0.0004$ rad (0.02°) and
$\theta = -0.0030$ rad (−0.17°). The third row of $R$ gives each levelled height,
$z' = -x\sin\theta + y\cos\theta\sin\phi + z\cos\theta\cos\phi$. For lf:
$-0.201 \times (-0.0030) + 0.148 \times 0.0004 - 0.208 = -0.2073$ m. The four are −0.2073 (lf), −0.2075 (rf), −0.2065 (lh) and
−0.2066 (rh) m: the nose-up pitch ($\theta < 0$; under REP-103 a positive pitch turns $x$ toward $-z$, nose down) raises the
front feet by $0.20 \times 0.003 = 0.6$ mm and lowers the hind ones by about as much. The two lowest are the front feet, so
$h = 0.2074 + 0.020 = 0.2274$ m, the 0.228 m that TF printed. With the tilt of the `tf2_echo` sample instead (0.095°, −0.206°)
the same steps give $h = 0.2273$ m: the tilt of a standing robot moves $h$ by a tenth of a millimetre. Without the rotation the
hind feet, 2 mm higher in `base_link`, would make no difference here; at the 2.3° of roll seen while walking, a foot 0.15 m to
the side moves by $0.15 \sin 2.3° = 6$ mm, which is why the feet are levelled first.

Why 0.228 m and not the 0.2156 m of `/odom_gt`. The 1.2 cm is the simulator, not the formula: in Gazebo the 0.02 m foot sphere
sinks about 12 mm into the floor until the calf's collision box takes the load, so the foot centres sit 0.8 cm above the floor,
not 2.0 cm (`research/stack-improvements.md`, "Where the 1.2 cm comes from"). `sim.launch.py foot_radius:=0.008` makes the
transform exact; it is not the default, because 0.02 m is the right value on other ground and on hardware, and three missions
with it were not better. The consequence: with the default, `base_footprint` lies 1.2 cm under the real floor.

What CHAMP would publish. CHAMP has its own estimator for this edge, `state_estimation_node` with `base_to_footprint_ekf`, and
`sim.launch.py base_tf:=champ` uses it. It needs foot contacts, and `/foot_contacts` has no publisher here: the patch removed
the Gazebo contact node, and the controller publishes contacts only when `publish_foot_contacts` is true and `gazebo` is false.
Without contacts it falls back to the pose with all joint angles at zero, legs straight down. Started with `base_tf:=champ`,
the same `tf2_echo` printed

```
At time 15.385000000
- Translation: [0.000, 0.000, 0.426]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
```

at every stamp, standing or walking: 0.213 + 0.213 m, the thigh and calf lengths in `const.xacro`, with no tilt. `/odom_gt`
read 0.2157 m at the same time, so in that mode `base_footprint` lies 0.426 − 0.216 = 0.210 m under the floor and the trunk's
roll and pitch never reach TF. Earlier versions of this stack ran that way, and several figures and recorded runs in later
chapters say so where they still show it.

![Side sketch: base_link 0.216 m above the floor; base_footprint 0.228 m below it with base_tf:=legs, 1.2 cm under the floor; and 0.426 m below it with base_tf:=champ, 0.210 m under the floor](img/c00-01-footprint-offset.png)

*Where `base_footprint` ends up in this simulation with each publisher; vertical distances to scale.*

Expert notes.

- The rotation is as good as the IMU's attitude. Gazebo's IMU reports the true orientation (the URDF adds noise only to the
  rates and accelerations), so here roll and pitch come out 0.07 to 0.11° RMSE from the truth (`trunk_eval.py` on three
  missions, `docs/runs/`). A real Go2's attitude comes from an onboard filter, and under trot accelerations its error can reach
  the degree this transform corrects. A tilt error $\delta$ moves a lidar return at range $d$ by $d\tan\delta$ in height:
  $10 \tan 1° = 0.17$ m at 10 m. Measure the attitude error on the robot before trusting a height band at long range.
- "The two lowest feet are on the ground" holds on flat ground in a trot. Standing on a step, in a crawl or with a foot in the
  air at the moment of a stumble it is wrong; a real estimator uses contact detection (foot force or the joint torques) and
  the ground height under each foot.
- The leg kinematics use the measured joint angles. Joint offsets or a calibration error of a few milliradians in the knee
  change the height by millimetres per leg; on hardware, check the standing height against a tape measure once.

Check: standing, the translation is 0.22 to 0.23 m and roll and pitch are a fraction of a degree; walking, the height moves by a
few millimetres and roll and pitch by a degree or two; `/foot_contacts` has no publisher.

Common mistakes: giving `sim.launch.py` and `estimation.launch.py` different `base_tf` values. The height bands of the
estimation layer assume the frame the simulation layer publishes. With `sim.launch.py base_tf:=champ` and the default
estimation, `lidar_odom.py` logs

```
[lidar_odom]: height band starts -0.12 m above the floor (base_footprint -> base_link z = 0.426 m, band from 0.09 m): give sim.launch.py and estimation.launch.py the same base_tf
```

and `/scan` fills with the floor: in that run 866 of its 901 beams read under 1.5 m, median 1.18 m (the lowest lidar ring
on the floor), against 216 beams, the two walls behind A, with matching arguments. `scripts/up.sh` passes no arguments, so it is
consistent.

## Exercise

`src/go2_nav_sim/config/scan.yaml` turns the 3D lidar into the 2D `/scan` and keeps only points between `min_height: 0.09` and
`max_height: 0.69`, measured in `target_frame: base_footprint` (`estimation.launch.py` sets the same band for `base_tf:=legs`).
Using 4.2, which band above the real floor is that? What would `min_height: 0.05`, common on wheeled robots, do here, and what
would the 0.09 m do if the simulation ran with `base_tf:=champ`?

Answer: with the default transform `base_footprint` lies 0.228 − 0.216 = 0.012 m under the floor, so the band is 0.078 to
0.678 m above the floor. The floor itself reads +0.012 m in `base_footprint`: `docs/exercises/floor_ring.py`
([chapter 5](05-frames-and-tf2.md), task 1.5) put the lowest lidar ring at a median of 0.012 to 0.013 m and a minimum of 0.002 m
in three scans of the standing robot. `min_height: 0.05` would therefore keep the floor out with 3.8 cm to spare at the mean;
with a band edge that close, a tilt error of $\arctan(0.038 / 1.18) = 1.8°$ would bring the 1.18 m floor ring into the scan,
and a farther ring needs even less. With `base_tf:=champ` the 0.09 m edge is 0.426 − 0.216 − 0.09 = 0.12 m below the real
floor, every floor return becomes an obstacle, and `/scan` fills with the floor ring (the common mistake in 4.2).
`estimation.launch.py base_tf:=champ` switches to a 0.30 to 0.90 m band for that reason. The comment at the top of `scan.yaml`
gives the same numbers.

![Three bands drawn against the real floor: the default 0.09 to 0.69 m band at 0.078 to 0.678 m, a 0.05 m lower edge at 0.038 m, and the 0.09 to 0.69 m band with base_tf:=champ reaching 0.121 m into the floor](img/c00-01-scan-band.png)

*The bands of the exercise drawn against the floor; the dashed line under each is where `base_footprint` lies.*

## Pitfalls and checks

Names and order. The same robot has two naming schemes and two joint orders in this repository. The expanded URDF lists its
revolute joints as rf, lf, rh, lh (`xacro ... | grep 'type="revolute"'`); the MuJoCo Menagerie model used by the modules
lists FL, FR, RL, RR (`grep '<joint name=' modules/assets/unitree_go2/go2.xml`). `hind` (h) is Unitree's rear (R), and
`upper_leg` / `lower_leg` are `thigh` / `calf`. Index joints by name, never by position in an array.

Limits differ between files. The knee effort limit is 35.55 N·m in the URDF and 45.43 N·m (`ctrlrange`) in the Menagerie
MJCF, and the URDF gives the hind thighs the front range, −1.5708 to 3.4907 rad, where the MJCF gives them −0.5236 to
4.5379 rad. Say which model a limit comes from.

Signs. The knee range, −2.7227 to −0.83776 rad, is entirely negative: a bent knee has a negative angle in both files. Under
REP-103 a positive pitch turns x towards −z, nose down, so the standing robot in Task 4.2 with $\theta = -0.0030$ rad is
pitched nose up. Quaternions in ROS messages are (x, y, z, w). MuJoCo's `qpos` stores (w, x, y, z); Pinocchio's free-flyer
configuration stores (x, y, z, w), but its `pin.Quaternion(w, x, y, z)` constructor takes w first.

Units. Effort limits in N·m, velocity limits in rad/s (30.1 for hip and thigh, 20.06 for the knee), lengths in metres, IMU
acceleration in m/s². A standing IMU reads `az` near +9.8 m/s², not 0 and not −9.8: an accelerometer measures the support force
per unit mass, which points up.

What healthy looks like against broken, for `base_footprint` to `base_link`:

| Reading | Healthy (`base_tf:=legs`) | Broken |
|---|---|---|
| height standing | 0.22 to 0.23 m, 1.2 cm above `/odom_gt` (Task 4.2) | 0.426 m at every stamp: `base_tf:=champ`, no contacts |
| roll and pitch | a fraction of a degree standing, a few degrees walking (roll −2.1 to 3.6°, pitch −2.0 to 1.9° in chapter 7, Task 4.4) | exactly zero while walking: the tilt is not reaching TF |
| `/scan` with the default band | 216 beams under 1.5 m at A, the walls | 866 of 901 under 1.5 m: the floor ring, mismatched `base_tf` |

Quick checks: 12 revolute joints and 15.10 kg (Task 1.1); `stance_duration` 0.25 s and a 4.0 Hz trunk ripple (Task 2.1);
`lidar_odom.py` prints no `height band starts ... below the floor` warning at start-up (Task 4.2).

## Go deeper

- [Module 01, anatomy](../modules/m01_anatomy/README.md): the 18 degrees of freedom and why six of them, the base, have no
  motor ([degrees of freedom](../modules/m01_anatomy/README.md#degrees-of-freedom),
  [what the base rows say](../modules/m01_anatomy/README.md#what-the-base-rows-say)), and a trunk that turns 12.4° in 5 joint
  cycles with zero angular momentum.
- [Module 04, kinematics](../modules/m04_kinematics/README.md): forward and closed-form inverse kinematics of one leg, the
  [worked standing pose](../modules/m04_kinematics/README.md#worked-example-the-standing-pose) that gives the foot positions
  of Task 4.2, and the statics $\tau = J^\top f$.
- [Module 00, maths](../modules/m00_math/README.md#roll-pitch-yaw-from-the-matrix): the roll, pitch and yaw extraction used in
  Task 4.2, and what is lost at ±90° pitch (gimbal lock).
- [Module 09, locomotion](../modules/m09_locomotion/README.md#the-gait-scheduler) for the trot timing, and
  [chapter 7](07-make-it-walk.md#trot-timing) for the same derivation with CHAMP's numbers.
- [Module 11, estimation](../modules/m11_estimation/README.md): leg odometry from stance feet, the measurement Task 2.2 says is
  missing here, and where its height drifts.

## Further reading

- R. Tedrake, *Underactuated Robotics*: https://underactuated.csail.mit.edu/
- M. Raibert, *Legged Robots That Balance*, MIT Press, 1986: https://books.google.com/books?id=EXRiBnQ37RwC
- P. Wensing et al., "Optimization-based control for dynamic legged robots", T-RO 2024: https://arxiv.org/abs/2211.11644

Next: [2. Prerequisites](02-prerequisites.md)
