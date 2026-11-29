# 7. Make it walk

| | |
|---|---|
| Goal | Start the simulator and the gait controller, drive the robot by hand, tilt and lower its trunk, and change one gait parameter and measure the result. |
| Time | 2 h |
| Before you start | [Chapter 6](06-import-the-go2.md), including the RViz config in its Task 2.1. |
| You will learn | how to check `ros2_control` controllers without `ros2controlcli`; the speeds CHAMP really reaches; how to command CHAMP's body pose and its limits; why gait parameters need a restart. |

This chapter starts only the simulator and the gait controller: no estimation and no Nav2. Outputs were recorded at
real-time factors from 0.48 to 1.00; times and rates are in simulated time unless stated. Every command runs from the
repository root after `source env.sh`, one terminal per long-running command.

## Task 1: Start the simulator and check the controllers

### 1.1 Launch the simulator with ground-truth odometry

Objective: a standing robot and a clock.

```bash
ros2 launch go2_nav_sim sim.launch.py odom:=gt
```

`odom:=gt` starts `gt_odom.py`, which publishes `odom` to `base_footprint` from simulator ground truth. Without it nothing
publishes that transform until `estimation.launch.py` runs. The robot is spawned at marker A, (-4.5, -3.5) in the world, facing
+x. On the test machine `/imu/data` was publishing within 10 s of the launch.

Check: the launch output contains `Configured and activated joint_group_effort_controller` and
`Configured and activated joint_states_controller` ([chapter 6](06-import-the-go2.md), Task 6.2).

### 1.2 Check the controllers and the rates

Objective: confirm that commands reach the joints and state comes back.

```bash
timeout 5 gz stats -d 1 | head -n 1
# Factor[1.01] SimTime[6.40] RealTime[6.73] Paused[F]
ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers
# ... name='joint_group_effort_controller', state='active', type='joint_trajectory_controller/JointTrajectoryController' ...
# ... name='joint_states_controller', state='active', type='joint_state_broadcaster/JointStateBroadcaster' ...
ros2 topic hz /joint_states                                       # average rate: 249.642
ros2 topic hz /joint_group_effort_controller/joint_trajectory     # average rate: 200.001
ros2 topic info /cmd_vel -v | grep "Node name"                    # Node name: quadruped_controller_node
```

`ros2 control list_controllers` would be shorter, but it needs `ros2controlcli`, which is not installed here. The controller
manager services work without it. `/joint_states` comes from the joint state broadcaster at the controller manager's 250 Hz. The
trajectory topic is CHAMP's output at its 200 Hz loop rate. The `/cmd_vel` subscriber is CHAMP's `cmd_vel/smooth`, remapped by
`bringup.launch.py`.

`ros2 topic hz` measures wall-clock time. The controller manager runs on simulated time, so `/joint_states` should be about
250 × the `gz stats` factor. CHAMP's loop is a wall timer (`create_wall_timer` in `quadruped_controller.cpp`), so the
trajectory stays near 200 Hz at any factor. The rates above are at a factor of 1.01. At a factor of 0.74 (`gz stats` SimTime
advanced 10.14 s in 13.74 s of RealTime during the measurement) the same two commands printed 185.459 and 199.580 Hz.

![Node graph: teleop publishes /cmd_vel to quadruped_controller_node, which publishes the joint trajectory to the controller manager inside gzserver; /joint_states, /imu/data and /odom_gt come back out to robot_state_publisher, the state estimator and gt_odom.py](img/c06-ros-graph-walk.png)

*What runs after `sim.launch.py odom:=gt`, with the rates measured above. Orange is the command path, blue the joint and IMU data, grey the ground truth and the transforms built from it.*

Check: both controllers `active`, `/joint_states` about 250 × the `gz stats` factor, and the trajectory near 200 Hz at any
factor.

## Task 2: Watch the robot in RViz

### 2.1 Open go2.rviz in the odom frame

Objective: see the simulated robot and its lidar with the shared config.

```bash
rviz2 -d src/go2_nav_sim/rviz/go2.rviz -f odom --ros-args -p use_sim_time:=true
ros2 run tf2_ros tf2_echo odom base_link
```

```
At time 3.820000000
- Translation: [0.025, -0.004, 0.229]
- Rotation: in Quaternion (xyzw) [0.000, -0.002, 0.019, 1.000]
- Rotation: in RPY (radian) [0.001, -0.003, 0.038]
```

That is a robot standing where it landed after the spawn: x and y are the few centimetres it slid, z is the trunk height
from `trunk_tf` (explained below), and the rotation is its heading plus a small tilt. There is no map yet, so the Map, costmap, Plan and Footprint displays
warn and stay empty. LaserScan stays empty too: `/scan` comes from `estimation.launch.py`.

![RViz in the odom frame: the Go2 model with axis triads at its joints, standing above the grid, with lidar rings on the arena walls behind it](img/c07-rviz-sim.png)

*`go2.rviz` with `-f odom` while a 0.35 rad body roll was commanded (Task 4), recorded with `base_tf:=champ` before `trunk_tf.py` existed. The model stands 0.21 m above the grid, which is the `odom` plane at `base_footprint` height, and the trunk is drawn level although it rolled. With the default `base_tf:=legs` TF carries the roll and a height 1.2 cm above the true one, so RViz draws the trunk rolled and just above the grid; I did not retake the screenshot.*

`base_footprint` to `base_link` comes from `trunk_tf.py`: roll and pitch from the IMU, height from the two lowest feet
([chapter 1](01-legged-robot-foundations.md#42-measure-base_footprint-to-base_link)). It read 0.229 m here against 0.2167 m in
`/odom_gt` at the same moment, 1.2 cm high because Gazebo's feet sink into the floor, so RViz draws the robot 1.2 cm above the
grid. `gt_odom.py` publishes `odom` to `base_footprint` with x, y and yaw only; the trunk's roll, pitch and height reach TF
through `trunk_tf.py`. With `sim.launch.py base_tf:=champ` that edge is CHAMP's constant 0.426 m with no rotation (CHAMP gets no
foot contacts and assumes straight legs), and RViz drew the robot 0.21 m above the grid.

Check: the RobotModel is drawn and LidarPoints shows the walls.

## Task 3: Drive it and measure the velocity limits

### 3.1 Drive forward from the command line

Objective: walk a known command and measure the result on `/odom_gt`.

```bash
ros2 topic echo --once /odom_gt --field pose.pose.position
# x: 0.05008175569465223
# y: -0.004876937436957718
# z: 0.21572455418117945
timeout 10 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" > /dev/null
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
ros2 topic echo --once /odom_gt --field pose.pose.position
# x: 1.8891303920561189
# y: 0.022557138095836482
# z: 0.21584610900440745
```

`/odom_gt` is relative to the spawn point, so the robot walked 1.84 m forward and drifted 2.7 cm sideways. The x of 0.05 before
the command is the slide on landing after the spawn. The zero twist goes out only once the second `ros2` process has started, so
the robot walked slightly longer than 10 s.

<video controls muted playsinline src="../media/c06-walk-start.mp4"></video>

*Twelve seconds of the recorded A-to-B run (`media/go2_a2b_dashboard.mp4` from 0:11; Nav2 drives it, not teleop). The robot stands while the plan appears, then starts stepping: the IMU traces in the bottom row go from flat to a periodic pattern, and the speed tile climbs to about 0.25 m/s.*

Check: `timeout 10` counts wall-clock seconds, so the distance depends on the real-time factor. Read it first with
`timeout 5 gz stats -d 1 | head -n 1`; x should grow by about 0.18 m/s × 10 s × factor, and z stays near 0.216 m. At a factor
of 1.00 x grew by 1.84 m (above); at 0.67 to 0.89 the same commands moved it from 0.062 to 1.525 m, 1.46 m.

Common mistakes:

- CHAMP keeps the last `/cmd_vel` forever; there is no timeout. After a single 0.2 m/s message and then silence, the robot was
  still walking at 0.183 m/s 3 to 8 s later. Always end with a zero twist.
- A zero command freezes the gait clock and the robot stands. Any non-zero command, however small, makes it step.

### 3.2 Drive with the keyboard

Objective: drive interactively within CHAMP's limits.

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

`i` walks forward, `k` publishes a zero twist, and the start-up text lists the other keys. It starts at `speed 0.50 turn 1.00`,
above CHAMP's limits, so the commands are clipped to 0.3 m/s and 0.5 rad/s. Each `z` lowers both by 10 %, and five presses bring
the speed to 0.295 m/s.

Check: the robot in RViz walks on `i` and stops on `k`.

### 3.3 Compare commanded and actual speed

Objective: know how far the body speed is from the command.

Save this as `cmd_speed.py`. It publishes one command at 20 Hz for 10 s of `/odom_gt` time, sends a zero twist, and prints
the `/odom_gt` displacement over the last 7 s divided by the time, expressed in the robot's heading at the start of that
window, so the 3 s start-up transient is excluded:

```python
"""Publish one Twist at 20 Hz for 10 s of /odom_gt time, then stop, and print the body velocity over the last 7 s,
in the robot's heading at the start of that window.
usage: python3 cmd_speed.py vx vy wz    (m/s, m/s, rad/s)"""
import math, sys, rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

rclpy.init()
node = rclpy.create_node('cmd_speed')
pub = node.create_publisher(Twist, 'cmd_vel', 1)
odom = []                                 # (t, x, y, yaw) from /odom_gt, t in simulated seconds

def on_odom(m):
    p, o = m.pose.pose.position, m.pose.pose.orientation
    odom.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, p.x, p.y,
                 math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))))
node.create_subscription(Odometry, 'odom_gt', on_odom, 10)

cmd = Twist()
cmd.linear.x, cmd.linear.y, cmd.angular.z = map(float, sys.argv[1:4])
while not odom:
    rclpy.spin_once(node)
t0 = last = odom[-1][0]
pub.publish(cmd)
while odom[-1][0] - t0 < 10.0:
    rclpy.spin_once(node)
    if odom[-1][0] - last >= 0.05:        # 20 Hz in simulated time
        pub.publish(cmd); last = odom[-1][0]
pub.publish(Twist())                      # always stop

w = [s for s in odom if s[0] >= t0 + 3.0] # skip the 3 s start-up
(ta, xa, ya, ha), (tb, xb, yb, _) = w[0], w[-1]
dt, dx, dy = tb - ta, xb - xa, yb - ya
turn = sum(math.remainder(b[3] - a[3], math.tau) for a, b in zip(w, w[1:]))
print('command vx %+.2f vy %+.2f wz %+.2f -> forward %+.3f m/s  lateral %+.3f m/s  yaw rate %+.3f rad/s  (over %.1f s)'
      % (cmd.linear.x, cmd.linear.y, cmd.angular.z, (math.cos(ha) * dx + math.sin(ha) * dy) / dt,
         (-math.sin(ha) * dx + math.cos(ha) * dy) / dt, turn / dt, dt))
```

```bash
for c in "0.1 0 0" "0.3 0 0" "-0.2 0 0" "0.5 0 0" "0 0 0.5" "0 0 -0.5"; do python3 cmd_speed.py $c; done
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

```
command vx +0.10 vy +0.00 wz +0.00 -> forward +0.063 m/s  lateral -0.003 m/s  yaw rate -0.003 rad/s  (over 7.0 s)
command vx +0.30 vy +0.00 wz +0.00 -> forward +0.305 m/s  lateral -0.006 m/s  yaw rate +0.001 rad/s  (over 7.0 s)
command vx -0.20 vy +0.00 wz +0.00 -> forward -0.256 m/s  lateral +0.003 m/s  yaw rate -0.002 rad/s  (over 7.0 s)
command vx +0.50 vy +0.00 wz +0.00 -> forward +0.302 m/s  lateral -0.005 m/s  yaw rate +0.005 rad/s  (over 7.0 s)
command vx +0.00 vy +0.00 wz +0.50 -> forward +0.004 m/s  lateral -0.025 m/s  yaw rate +0.484 rad/s  (over 7.0 s)
command vx +0.00 vy +0.00 wz -0.50 -> forward +0.008 m/s  lateral +0.021 m/s  yaw rate -0.500 rad/s  (over 7.0 s)
```

The order keeps the robot inside the arena: it ends about 4.5 m ahead of where it started. These six runs were at a
real-time factor of 0.61 to 0.88. The table has all nine commands from an earlier session at a factor of 1.00; the five
linear rows above agree with it within 0.005 m/s, and wz -0.5 gave -0.500 rad/s here against -0.477 there.

| Command | Actual | Side effect |
|---|---|---|
| vx 0.1 m/s | 0.063 m/s | yaw drift -2.3° in 7 s |
| vx 0.2 m/s | 0.181 m/s | lateral 0.005 m/s |
| vx 0.3 m/s | 0.300 m/s | lateral -0.014 m/s |
| vx 0.5 m/s | 0.302 m/s | clipped by `max_linear_velocity_x` |
| vx -0.2 m/s | -0.260 m/s | |
| vy 0.2 m/s | 0.214 m/s | forward creep -0.043 m/s |
| wz 0.5 rad/s | 0.484 rad/s | lateral -0.024 m/s |
| wz -0.5 rad/s | -0.477 rad/s | lateral 0.022 m/s |
| wz 0.25 rad/s | 0.234 rad/s | |

![Dot plot of the nine rows of the table: commanded value as an open circle, actual value as a filled dot, and the ratio actual over command on the right](img/c06-cmd-vs-actual.png)

*The table above as a plot. Ratios more than 10 % from 1 are red: vx 0.1 (63 %), vx 0.5 (60 %, clipped) and vx -0.2 (130 %).*

The gait is kinematic and nothing measures the body speed, so foot slip and joint tracking error go uncorrected. Small commands
lose the most (0.1 m/s reaches 63 % of the command, a 37 % loss), walking backwards overshoots by 30 %, and sideways walking
creeps backwards. Anything that integrates `/cmd_vel` as if it were odometry inherits these errors. CHAMP's own leg odometry is
no better here: on a 3.2 m walk it reported 0.55 m ([chapter 9](09-state-estimation.md)).

![Block diagram of one CHAMP control tick: /cmd_vel is clipped, the phase generator and Raibert step length feed the foot trajectory, inverse kinematics turns it into 12 joint targets for the PID in Gazebo, and nothing returns to the start](img/c06-champ-loop.png)

*One 5 ms tick of `controlLoop_()` in `quadruped_controller.cpp`. Limits and durations are the `gait.yaml` values in Task 5. The only feedback is the joint PID; no block reads the body velocity.*

Check: vx 0.5 gives the same speed as vx 0.3 (the clip).

## Task 4: Command the body posture

### 4.1 Find the posture topic and its type

Objective: find where CHAMP takes a body pose, from the running graph.

```bash
ros2 topic info /body_pose -v | grep -E "Type|Node name|count"
ros2 interface show geometry_msgs/msg/Pose | grep -v "^\s*#"
```

```
Type: geometry_msgs/msg/Pose
Publisher count: 0
Subscription count: 1
Node name: quadruped_controller_node
Point position
	float64 x
	float64 y
	float64 z
Quaternion orientation
	float64 x 0
	float64 y 0
	float64 z 0
	float64 w 1
```

`cmdPoseCallback_` in `champ/champ_base/src/quadruped_controller.cpp` converts the quaternion to roll, pitch and yaw and adds
`position.z` to `nominal_height` (0.225 m). `BodyController::poseCommand` in `body_controller.h` then moves every foot target
the opposite way. The pose stays until the next message. Upstream's `champ_teleop.py` maps a gamepad to roll ±0.35, pitch
±0.17 and yaw ±0.44 rad, and only lowers the body (z from 0 down to -0.5 m), never raises it. This stack does not run
`champ_teleop`; you publish the message yourself.

Check: one subscriber, `quadruped_controller_node`.

### 4.2 Publish a pose and measure the trunk

Objective: command a height or attitude and read what the trunk did on `/odom_gt`.

Save this as `posture.py`. It holds the neutral pose for 2 s, the commanded pose for 3 s, prints the mean of the last second of
each, and returns to neutral.

```python
"""Command a CHAMP body pose and measure how the trunk moves on /odom_gt.
usage: python3 posture.py z roll pitch yaw    (z in m added to nominal_height; angles in rad)"""
import math, sys, rclpy
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry

def pose_msg(z, roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    m = Pose()
    m.position.z = float(z)
    m.orientation.x = sr * cp * cy - cr * sp * sy
    m.orientation.y = cr * sp * cy + sr * cp * sy
    m.orientation.z = cr * cp * sy - sr * sp * cy
    m.orientation.w = cr * cp * cy + sr * sp * sy
    return m

def height_rpy(p):
    o = p.orientation
    return (p.position.z,
            math.atan2(2 * (o.w * o.x + o.y * o.z), 1 - 2 * (o.x * o.x + o.y * o.y)),
            math.asin(2 * (o.w * o.y - o.z * o.x)),
            math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z)))

rclpy.init()
node = rclpy.create_node('posture')
pub = node.create_publisher(Pose, 'body_pose', 1)
samples = []
node.create_subscription(Odometry, 'odom_gt', lambda m: samples.append(m.pose.pose), 10)

def hold(msg, seconds):                  # publish at the /odom_gt rate (50 Hz); return the mean of the last second
    samples.clear()
    while len(samples) < 50 * seconds:
        pub.publish(msg)
        rclpy.spin_once(node)
    return [sum(v) / 50 for v in zip(*(height_rpy(p) for p in samples[-50:]))]

before = hold(pose_msg(0, 0, 0, 0), 2)
after = hold(pose_msg(*map(float, sys.argv[1:5])), 3)
hold(pose_msg(0, 0, 0, 0), 2)            # back to the neutral pose
print('command   z %+.3f m  roll %+.2f  pitch %+.2f  yaw %+.2f rad' % tuple(map(float, sys.argv[1:5])))
print('trunk     height %.3f -> %.3f m   change: roll %+.3f  pitch %+.3f  yaw %+.3f rad'
      % (before[0], after[0], after[1] - before[1], after[2] - before[2], after[3] - before[3]))
```

```bash
python3 posture.py 0 0.35 0 0
```

```
command   z +0.000 m  roll +0.35  pitch +0.00  yaw +0.00 rad
trunk     height 0.216 -> 0.216 m   change: roll +0.351  pitch +0.002  yaw +0.006 rad
```

Check: the roll change is within 0.01 rad of the command.

### 4.3 Sweep the champ_teleop ranges and the height

Objective: find which commands the trunk follows and which it does not.

One `posture.py` run per row, in this order, robot standing:

| Command | Trunk height | Roll change | Pitch change | Yaw change |
|---|---|---|---|---|
| roll +0.35 rad | 0.216 → 0.216 m | +0.351 | +0.002 | +0.006 |
| roll -0.35 rad | 0.216 → 0.216 m | -0.356 | +0.001 | -0.012 |
| pitch +0.17 rad | 0.216 → 0.216 m | +0.000 | +0.177 | -0.006 |
| pitch -0.17 rad | 0.216 → 0.216 m | +0.000 | -0.175 | -0.017 |
| yaw +0.44 rad | 0.216 → 0.220 m | -0.013 | +0.011 | +0.124 |
| yaw -0.44 rad | 0.216 → 0.220 m | +0.013 | +0.014 | -0.122 |
| z -0.05 m | 0.215 → 0.165 m | +0.001 | -0.003 | -0.012 |
| z +0.05 m | 0.216 → 0.267 m | -0.001 | +0.003 | -0.067 |
| z -0.10 m | 0.216 → 0.138 m | +0.004 | -0.001 | -0.019 |
| z -0.20 m | 0.216 → 0.138 m | +0.001 | -0.001 | +0.000 |
| z +0.075 m | 0.216 → 0.293 m | -0.001 | +0.004 | -0.126 |

Roll and pitch follow the command within 0.012 rad, and height within 2 mm for ±0.05 m. Yaw does not: the trunk turned 0.12 of
the 0.44 rad, and the robot's heading did not come back afterwards, so the feet slid. In an earlier sweep the same two yaw
commands gave +0.061 and -0.435 rad. Treat yaw as unreliable here.

Below about -0.08 m the height stops changing. `body_controller.h` lets the feet move up from the straight-leg stance by at
most 0.65 × 0.426 = 0.277 m, so the foot points come no closer than 0.426 - 0.277 = 0.149 m below `base_link`. That limit is
measured from the foot points, while `/odom_gt` height is measured from the floor, and the foot points sit about 0.8 cm above
the floor. To compare like with like, the foot points were read from TF (mean of the four feet over 1 s) while z -0.10 and
-0.20 m were held: both gave -0.130 m in `base_link`, 1.9 cm short of the 0.149 m limit, against 1.6 to 1.8 cm short of
`nominal_height` when standing (Task 4.4). `/odom_gt` read 0.138 m at the same time, 0.130 + 0.008 m.

![Left: commanded roll, pitch and yaw against the measured trunk change, roll and pitch on the diagonal, yaw at about 0.28 of the command. Right: commanded z against trunk height, following the standing line from +0.075 down to -0.05 m and stopping at 0.138 m above the floor; a dashed line marks the 0.149 m clamp, which is measured from the foot points](img/c06-posture-sweep.png)

*The Task 4.3 table as two plots. The shaded band above z +0.075 m is where the trunk pitched or flipped (the common mistakes below).*

Check: your roll and pitch rows match the command to about 0.01 rad, and z -0.10 and -0.20 give the same height.

Common mistakes:

- Raising the body too far. z +0.10 m from neutral reached 0.336 m but pitched the trunk by -0.655 rad. Going straight from
  z -0.10 to +0.10 m flipped the robot onto its back (roll -3.141 rad, height 0.045 m on `/odom_gt`); only a restart of the
  launch recovers it. Stay at or below +0.075 m.
- Forgetting the pose is held. CHAMP keeps the last `/body_pose` (Task 4.1); publish `"{}"` (all zeros, w = 1) to return to
  neutral.
- Looking for the tilt in TF or RViz. TF shows a level trunk (Task 2.1). The Gazebo IMU orientation on `/imu/data` equals
  ground truth, so its roll and pitch would show it, perfectly in simulation and not on hardware.

<a id="how-the-trunk-moves"></a>

### 4.4 Measure how the trunk moves while walking

Objective: see the trunk motion that no body pose command removes.

With the robot walking at 0.2 m/s, this samples `/odom_gt` for 6 s:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" > /dev/null &
sleep 3
python3 - <<'PY'
import math, rclpy
from nav_msgs.msg import Odometry
rclpy.init(); n = rclpy.create_node('trunk_probe'); s = []
n.create_subscription(Odometry, 'odom_gt', lambda m: s.append(m.pose.pose), 100)
while len(s) < 300:                                   # 6 s at 50 Hz
    rclpy.spin_once(n)
q = [p.orientation for p in s]
z = [p.position.z for p in s]
roll = [math.degrees(math.atan2(2*(o.w*o.x + o.y*o.z), 1 - 2*(o.x*o.x + o.y*o.y))) for o in q]
pitch = [math.degrees(math.asin(2*(o.w*o.y - o.z*o.x))) for o in q]
print(f"height {min(z):.3f} to {max(z):.3f} m   roll {min(roll):.1f} to {max(roll):.1f} deg   pitch {min(pitch):.1f} to {max(pitch):.1f} deg")
PY
kill %1; ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

```
height 0.206 to 0.219 m   roll -2.1 to 3.6 deg   pitch -2.0 to 1.9 deg
```

Standing, the trunk is at 0.216 m with roll and pitch within about 0.5 degrees of level. Walking, the height oscillates at
4.0 Hz at every speed tested, twice per 0.5 s stride ([background](#background-trot)). Standing, the four foot points sat at a
mean of -0.207 and -0.209 m in `base_link` (TF, two measurements) against the 0.225 m `nominal_height`, so the trunk sits 1.6 to
1.8 cm lower over its feet than commanded; the likely cause is the PID tracking error under the robot's weight. On the MuJoCo
Go2, joint PD 60 / 2 with no model term sinks the base 19.6 mm, and the static torques of
[module 07](../modules/m07_control/README.md#the-standing-robot-contact-consistent-inverse-dynamics) remove that sag; the gains
of the two simulators differ, so the similar size is a pointer, not a proof. `/odom_gt`
read 0.215 and 0.216 m at the same times: it measures `base_link` above the floor, and the foot points sit about 0.8 cm above
the floor.

Check: the walking roll and pitch ranges are a few degrees, larger than the 0.5 degrees standing.

## Task 5: Edit the gait YAML, restart and measure

### 5.1 Read the gait parameters

Objective: know what each key in `gait.yaml` does before changing one.

`robots/configs/go2_config/config/gait/gait.yaml`, with what each key does in the CHAMP source:

| Key | Value | Effect |
|---|---|---|
| `max_linear_velocity_x` | 0.3 | forward/backward command clipped to ±0.3 m/s (`leg_controller.h`) |
| `max_linear_velocity_y` | 0.25 | sideways clip, m/s |
| `max_angular_velocity_z` | 0.5 | yaw clip, rad/s |
| `stance_duration` | 0.25 | stance time per step, s; also sets the stroke, 0.25 × velocity ([background](#background-trot)) |
| `swing_height` | 0.04 | foot lift in swing, m |
| `stance_depth` | 0.01 | how far the stance foot is pressed below nominal, m |
| `nominal_height` | 0.225 | target height of `base_link` above the feet, m |
| `com_x_translation` | 0.0 | shifts all feet along x relative to the trunk, m |
| `knee_orientation` | `">>"` | knee direction, front then hind; selects the IK solution |
| `pantograph_leg` | false | for pantograph leg mechanisms |
| `odom_scaler` | 0.9 | scale on CHAMP's leg odometry; the controller does not read it |

The keys are read once, when the node starts. `ros2 param set /quadruped_controller_node gait.swing_height 0.10` reports
`Set parameter successful`, and `ros2 param get` then prints `Double value is: 0.1`, but the gait did not change:
`foot_lift.py` (Task 5.2) measured 2.8 cm of travel just before the `param set` and 3.0 cm after it, close to the 2.9 to
3.4 cm of the 0.04 m runs in Task 5.4 and far from the 7.2 cm that 0.08 gave from the YAML.

Check: `grep swing_height src/third_party/unitree-go2-ros2/robots/configs/go2_config/config/gait/gait.yaml` shows `0.04`.

### 5.2 Measure the foot lift before the change

Objective: a baseline from the same script you will use after the change.

Save this as `foot_lift.py`. It walks at 0.2 m/s for 8 s, then stops, and reports the left front foot's vertical travel in
`base_link` (from TF, so from the measured joint angles) and the body speed over the last 5 s:

```python
"""Walk forward at 0.2 m/s and measure the left front foot's vertical travel in base_link and the body speed."""
import math, rclpy
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('foot_lift', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
tf = Buffer(); TransformListener(tf, node)
cmd = node.create_publisher(Twist, 'cmd_vel', 1)
odom = []
node.create_subscription(Odometry, 'odom_gt', lambda m: odom.append(m.pose.pose.position), 10)
walk = Twist(); walk.linear.x = 0.2
foot = []
while len(odom) < 400:                    # 8 s at 50 Hz; measure over the last 5 s
    cmd.publish(walk)
    rclpy.spin_once(node)
    if len(odom) > 150:
        try:
            foot.append(tf.lookup_transform('base_link', 'lf_foot_link', Time()).transform.translation.z)
        except Exception:
            pass
cmd.publish(Twist())                      # always stop
a, b = odom[150], odom[-1]
print(f"foot z in base_link {min(foot):.3f} to {max(foot):.3f} m (travel {100 * (max(foot) - min(foot)):.1f} cm), "
      f"speed {math.hypot(b.x - a.x, b.y - a.y) / 5:.3f} m/s")
```

```bash
python3 foot_lift.py; ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

```
foot z in base_link -0.214 to -0.185 m (travel 2.9 cm), speed 0.168 m/s
```

A second run gave 2.9 cm and 0.162 m/s, and a third, at a real-time factor of 0.48, 3.4 cm and 0.183 m/s. Expect a few
millimetres and a few cm/s of spread between runs on a busy machine.

Check: a travel near 3 cm, well under the 5 cm that `swing_height` plus `stance_depth` ask for.

### 5.3 Copy the YAML, edit it and restart

Objective: change `swing_height` without editing upstream files.

Stop the simulator (Ctrl-C in its terminal, or `scripts/stop.sh`). Then copy the gait file and the launch file, and point the
copy of the launch file at the copy of the YAML:

```bash
mkdir -p docs/exercises
cp src/third_party/unitree-go2-ros2/robots/configs/go2_config/config/gait/gait.yaml docs/exercises/gait.yaml
sed -i 's/swing_height : 0.04/swing_height : 0.08/' docs/exercises/gait.yaml
cp src/go2_nav_sim/launch/sim.launch.py docs/exercises/sim_gait.launch.py
sed -i "s|os.path.join(cfg, 'config/gait/gait.yaml')|os.path.abspath('docs/exercises/gait.yaml')|" docs/exercises/sim_gait.launch.py
grep -n "swing_height" docs/exercises/gait.yaml
grep -n "gait_config_path" docs/exercises/sim_gait.launch.py
ros2 launch docs/exercises/sim_gait.launch.py odom:=gt
```

```
11:      swing_height : 0.08
25:            'gait_config_path': os.path.abspath('docs/exercises/gait.yaml'),
```

`ros2 launch` accepts a file path, so the copy needs no build. `os.path.abspath` resolves against the folder you launch from;
run it from the repository root.

Check: `ros2 param get /quadruped_controller_node gait.swing_height` prints `Double value is: 0.08`.

### 5.4 Measure again

Objective: see whether the foot follows the new value.

```bash
python3 foot_lift.py; ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

```
foot z in base_link -0.216 to -0.143 m (travel 7.3 cm), speed 0.186 m/s
```

| `swing_height` | Foot travel (three runs) | Asked for (`swing_height` + `stance_depth`) | Speed at 0.2 m/s command |
|---|---|---|---|
| 0.04 m | 2.9, 2.9, 3.4 cm | 5 cm | 0.168, 0.162, 0.183 m/s |
| 0.08 m | 7.3, 7.2, 7.2 cm | 9 cm | 0.186, 0.190, 0.188 m/s |

Doubling `swing_height` raised the mean measured travel from 3.07 to 7.23 cm, by 4.2 cm for the 4 cm added. The robot also came closer to
the commanded 0.2 m/s, but the third 0.04 m run (0.183 m/s) is within 3 mm/s of the slowest 0.08 m run, so three runs per
setting on a loaded machine do not show that the speed changed.

![Bars of measured foot travel inside dashed outlines of the travel asked for: a mean of 3.1 of 5 cm at swing_height 0.04 and 7.2 of 9 cm at 0.08; beside them the body speed, three runs per setting, below the 0.2 m/s command](img/c06-swing-height.png)

*All three runs per setting of the Task 5.4 table. The gap between asked and measured stays near 2 cm at both settings.*

Check: the travel grows by about 4 cm. Keep `docs/exercises/sim_gait.launch.py` for the Exercise, then stop the launch and
use `sim.launch.py` again for the next chapters.

## Exercise

Predict the foot travel that `foot_lift.py` measures with `swing_height : 0.06`, using only the Task 5.4 table. Then set 0.06
in `docs/exercises/gait.yaml`, start `docs/exercises/sim_gait.launch.py odom:=gt` as in Task 5.3, check the value with
`ros2 param get`, and measure it three times.

Answer: at both settings in the table the foot travelled about 2 cm less than `swing_height` + `stance_depth` (1.9 cm at 0.04,
1.8 cm at 0.08), so 0.06 + 0.01 m asks for 7 cm and the prediction is about 5.1 cm. Three runs at a real-time factor of 0.76 to
0.88 gave:

```
foot z in base_link -0.217 to -0.164 m (travel 5.3 cm), speed 0.187 m/s
foot z in base_link -0.215 to -0.164 m (travel 5.1 cm), speed 0.188 m/s
foot z in base_link -0.215 to -0.164 m (travel 5.1 cm), speed 0.189 m/s
```

The top of the swing moved up by 2.1 cm from the 0.04 m runs (-0.185 m) for the 2 cm added, and the bottom stayed near
-0.215 m, so the gap of about 2 cm sits in the stance part of the path and does not depend on `swing_height`.

<a id="background-trot"></a>

## Background: how CHAMP's trot moves the feet and the trunk

This section derives, from the CHAMP source and `gait.yaml`, the gait timing, where each foot lands, the stroke, the swing
height and the trunk bounce that Tasks 3, 4.4 and 5 measure. The derivations need no simulator; the
[check at the end](#check-the-derivation-on-the-simulator) runs one.

The picture. A foot on the ground does not move, so for the trunk to go forward at $v$ the stance foot has to move backwards
relative to the hip at $v$, like a point on a treadmill. CHAMP puts the foot down ahead of the hip by half the distance it
will travel, so the hip passes over the foot at mid-stance and the leg leaves as far behind as it arrived in front. While one
diagonal pair does that, the other pair swings forward to its next landing point, and the pairs swap every quarter second.

### Trot timing

`phase_generator.h` hard-codes the swing at $T_{sw}$ = 0.25 s and takes the stance from `stance_duration`, $T_{st}$ = 0.25 s.
One stride is a stance plus a swing:

$$
T = T_{st} + T_{sw} = 0.25\ \mathrm{s} + 0.25\ \mathrm{s} = 0.5\ \mathrm{s}, \qquad f_{\mathrm{stride}} = \frac{1}{T} = 2\ \mathrm{Hz}.
$$

Each leg $i$ has its own clock, the time since the last stride started minus an offset, $c_i = t - o_i T$, with
$o = (0, 0.5, 0.5, 0)$ for (lf, rf, lh, rh) (`leg_clocks` in `run`). Leg $i$ is in stance while $0 < c_i < T_{st}$ and in swing
otherwise. The fraction of the stride a foot is down, the duty factor, is

$$
\beta = \frac{T_{st}}{T} = \frac{0.25}{0.5} = 0.5 .
$$

lf and rh share offset 0, rf and lh offset 0.5: the diagonal pairs. Pair lf + rh stands during $[0, T_{st})$ of each stride and
pair rf + lh during $[T/2, T/2 + T_{st})$. With $\beta = 0.5$ the second window starts exactly where the first ends, so two
feet are down at every instant, never four and never none. The time the pairs overlap per half stride is

$$
\Delta t_{\mathrm{overlap}} = T_{st} - \frac{T}{2} = \frac{T_{st} - T_{sw}}{2} = 0 ,
$$

positive (four feet down) for `stance_duration` above 0.25 s and negative (no foot down) below it. A pair touches down every
half stride, so the trunk takes a new load at $f_{\mathrm{touchdown}}$, while each foot's own height repeats once per stride:

$$
f_{\mathrm{touchdown}} = \frac{2}{T} = 4\ \mathrm{Hz}, \qquad f_{\mathrm{foot}} = \frac{1}{T} = 2\ \mathrm{Hz}.
$$

For the first 0.125 s after a command the `has_swung_` rule holds every foot; the trot then starts half-way through a stance.

### Where the foot lands: Raibert's rule without its feedback term

Take the hip as the origin, $x$ forward, and assume the trunk moves at a constant $v$ and the stance foot does not slip. The
foot, fixed on the ground, then moves backwards relative to the hip:

$$
x_f(t) = x_{td} - v\,t, \qquad 0 \le t \le T_{st},
$$

where $x_{td}$ is where it touched down. At lift-off $x_{lo} = x_{td} - v\,T_{st}$, so the stroke, the length of ground the
foot covers relative to the hip, is

$$
L = x_{td} - x_{lo} = v\,T_{st}.
$$

Raibert's condition is that the stance be symmetric: the hip passes over the foot at mid-stance, $x_f(T_{st}/2) = 0$. A leg
that pushes from the foot towards the hip slows the trunk while the foot is ahead and speeds it up while the foot is behind;
equal times on both sides leave the speed unchanged (Raibert, 1986). Substituting,

$$
x_{td} - v\,\frac{T_{st}}{2} = 0 \quad\Longrightarrow\quad x_{td} = +\frac{v\,T_{st}}{2}, \qquad x_{lo} = -\frac{v\,T_{st}}{2}.
$$

That is `raibertHeuristic` in `leg_controller.h`, which returns (`stance_duration` / 2) × v, and `transformLeg` doubles it
into the stroke $L$ because it is only half of the foot's path. Raibert's full rule adds a correction from the measured
speed, $x_{td} = v\,T_{st}/2 + k\,(v - v_{\mathrm{cmd}})$. CHAMP passes the commanded velocity as $v$ and measures nothing, so
in effect $k = 0$, and a speed error, once there, is never corrected.

In stance, `trajectory_planner.h` moves the foot back over the stroke along $x = \tfrac{L}{2}(1 - 2s)$,
$z = -d_{st}\cos(\pi x / L)$, for the stance progress $s$ from 0 to 1 and `stance_depth` $d_{st}$ = 0.01 m.

The swing has to bring the foot from $x_{lo}$ to the next $x_{td}$, a distance $L$ relative to the hip, in $T_{sw}$. Its mean
speed relative to the hip and over the ground is

$$
\bar v_{sw,\mathrm{hip}} = \frac{L}{T_{sw}} = v\,\frac{T_{st}}{T_{sw}}, \qquad
\bar v_{sw,\mathrm{ground}} = v + \bar v_{sw,\mathrm{hip}} = v\,\frac{T}{T_{sw}} = \frac{v}{1 - \beta},
$$

and the foot moves forward over the ground by one step, $vT$, per stride.

The trunk speed follows from the same assumption. With exactly one pair down at all times and no slip, the trunk moves the
stroke in each stance, $L / T_{st} = v$. A measured speed $v_{\mathrm{body}}$ that differs from the command therefore means
the feet slipped, by

$$
s = (v_{\mathrm{cmd}} - v_{\mathrm{body}})\,T_{st}
$$

per stance, if the joints follow their targets. Units: m/s × s = m throughout.

### Worked example with this robot

At the command $v$ = 0.2 m/s: $L = 0.2 \times 0.25 = 0.050$ m, so the foot lands $x_{td}$ = +2.5 cm ahead of its nominal
point and lifts off 2.5 cm behind it. Each foot moves $vT = 0.2 \times 0.5 = 0.10$ m over the ground per stride. In swing it
travels at a mean $0.05 / 0.25 = 0.2$ m/s relative to the hip and $0.2 / (1 - 0.5) = 0.4$ m/s over the ground. At the
0.3 m/s clip: $L$ = 7.5 cm, $x_{td}$ = 3.75 cm, a step of 15 cm per stride. At 0.1 m/s: $L$ = 2.5 cm.

Slip at 0.1 m/s. The trunk reached 0.062 m/s in my runs below (0.063 in Task 3.3), so
$s = (0.100 - 0.062) \times 0.25 = 0.0095$ m: about 9.5 mm of the 25 mm stroke is lost to the feet slipping or to the joints
not following, every stance. At 0.3 m/s, $s = (0.300 - 0.303) \times 0.25 = -0.75$ mm, zero within the spread of the runs.
These runs do not separate the two causes. A foot can slide only where its tangential force exceeds $\mu$ times its normal
force, and in a simulator it can creep below that limit too: [module 03](../modules/m03_simulation/README.md#block-on-an-incline)
measures the sliding onset and the creep on MuJoCo's contact, which is softer than Gazebo's ODE here, so treat its numbers as
the mechanism, not as this stack's values.

The swing. `trajectory_planner.h` holds 12 reference control points for a Bézier curve drawn for a 0.4 m step 0.15 m high.
`updateControlPointsLength` scales their x values by L / 0.4 and pins the first and last at -L/2 and +L/2;
`updateControlPointsHeight` scales their heights by `swing_height` / 0.15. This evaluates the curve with the `gait.yaml` values:

```bash
python3 - <<'EOF'
from math import comb
RX = [-0.15, -0.2805, -0.3, -0.3, -0.3, 0.0, 0.0, 0.0, 0.3032, 0.3032, 0.2826, 0.15]                  # trajectory_planner.h
RY = [-0.5, -0.5, -0.3611, -0.3611, -0.3611, -0.3611, -0.3611, -0.3214, -0.3214, -0.3214, -0.5, -0.5]
h = 0.04                                                        # gait.yaml swing_height
for v in (0.1, 0.2, 0.3):
    L = 0.25 * v                                                # stroke
    cx = [-L / 2] + [r * L / 0.4 for r in RX[1:-1]] + [L / 2]
    cz = [(r + 0.5) * h / 0.15 for r in RY]                     # height above the nominal foot point
    B = [[comb(11, i) * (k / 1000) ** i * (1 - k / 1000) ** (11 - i) for i in range(12)] for k in range(1001)]
    xs = [sum(b * c for b, c in zip(row, cx)) for row in B]
    zs = [sum(b * c for b, c in zip(row, cz)) for row in B]
    print(f"{v} m/s: stroke {100 * L:.2f} cm, swing x {100 * min(xs):.2f} to {100 * max(xs):.2f} cm, peak {100 * max(zs):.2f} cm")
EOF
```

```
0.1 m/s: stroke 2.50 cm, swing x -1.71 to 1.63 cm, peak 4.13 cm
0.2 m/s: stroke 5.00 cm, swing x -3.42 to 3.25 cm, peak 4.13 cm
0.3 m/s: stroke 7.50 cm, swing x -5.13 to 4.88 cm, peak 4.13 cm
```

The peak, 4.13 cm, is the same at every speed, because only the x values depend on the stroke. The swing overshoots the
stroke at both ends: at 0.2 m/s it reaches 0.92 cm behind and 0.75 cm in front of the ±2.5 cm stroke ends, because the inner
control points sit at up to 0.3 / 0.4 = 0.75 of the stroke from the middle. With the 1 cm `stance_depth` dip, the commanded
foot moves 5.13 cm up and down; Task 5.4 measured 2.9 to 3.4 cm.

The trunk. A pair touches down and takes the weight every $T/2$ = 0.25 s, and the trunk height follows those touchdowns at
$f_{\mathrm{touchdown}}$ = 4.0 Hz ([trot timing](#trot-timing)), the frequency Task 4.4 measured.

![Timing diagram of the four legs over 1.5 s: lf and rh in stance together, rf and lh in stance together, alternating every 0.25 s, with a hatched first 0.125 s in which no leg moves](img/c06-gait-timing.png)

*Stance and swing per leg, computed by re-running the logic of `phase_generator.h` with `stance_duration` 0.25 s and its fixed 0.25 s swing. For the first 0.125 s after a command the `has_swung_` rule holds every foot; the trot then starts half-way through a stance.*

![Foot paths for 0.1, 0.2 and 0.3 m/s: solid cosine dips 1 cm deep for stance, dashed Bézier loops up to 4.1 cm for swing, with a red line at the 3.1 cm mean foot travel measured in Task 5.4](img/c06-foot-trajectory.png)

*The commanded foot path relative to its nominal point, from the control points in `trajectory_planner.h` scaled by `swing_height` and the stroke of 0.25 × velocity. The swing loop reaches past the stroke at both ends. The mean measured foot travel at `swing_height` 0.04 (3.1 cm, Task 5.4) is less than the commanded 4.1 + 1 cm.*

<video controls muted playsinline src="../media/c06-trot-kinematic.mp4"></video>

*The same gait on the MuJoCo Go2 at half speed, 0.2 m/s, with the timing strip above and a cursor. Foot paths from the two headers, joint angles from the closed-form IK in `modules/m04_kinematics`, trunk moved at the commanded speed at a fixed height. Kinematics only: no physics and no CHAMP code runs, so there is no slip and no trunk bounce. Made by `docs/img/c06-videos.py`.*

### Check the derivation on the simulator

The derivation predicts four things that can be measured: a foot height that repeats at 2 Hz, a trunk height at 4 Hz at every
speed, a foot that sweeps further in `base_link` in proportion to the command, and a body speed equal to the command where
the feet do not slip. Save this as `stride_check.py`. It walks for 13 s of `/odom_gt` time, then stops, and over the last
10 s prints the body speed along the starting heading, the range of the left front foot's x in `base_link` (one TF lookup per
`/joint_states` message) and the strongest frequency in the foot's and the trunk's height:

```python
"""Walk at vx for 13 s of /odom_gt time, then stop. Over the last 10 s print the body speed, the left front foot's x range in
base_link, and the strongest frequency in the foot height and in the trunk height.
usage: python3 stride_check.py vx    (m/s)"""
import math, sys, numpy as np, rclpy
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('stride_check', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
tf = Buffer(); TransformListener(tf, node)
pub = node.create_publisher(Twist, 'cmd_vel', 1)
odom, foot = [], []                                  # (t, x, y, z, yaw) of the trunk; (t, x, z) of lf_foot_link in base_link
stamp = lambda h: h.stamp.sec + 1e-9 * h.stamp.nanosec
node.create_subscription(Odometry, 'odom_gt', lambda m: odom.append(
    (stamp(m.header), m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z,
     2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w))), 10)      # yaw of a nearly level trunk

def on_joints(m):                                    # one foot sample per /joint_states message (250 Hz)
    try:
        p = tf.lookup_transform('base_link', 'lf_foot_link', Time()).transform.translation
        foot.append((stamp(m.header), p.x, p.z))
    except Exception:
        pass
node.create_subscription(JointState, 'joint_states', on_joints, 50)

cmd = Twist(); cmd.linear.x = float(sys.argv[1])
while not odom:
    rclpy.spin_once(node)
t0 = last = odom[-1][0]
pub.publish(cmd)
while odom[-1][0] - t0 < 13.0:
    rclpy.spin_once(node, timeout_sec=0.01)
    if odom[-1][0] - last >= 0.05:                   # 20 Hz in simulated time
        pub.publish(cmd); last = odom[-1][0]
pub.publish(Twist())                                 # always stop

def peak_hz(t, z, dt=0.004):                         # strongest frequency of z(t), resampled on a uniform grid
    tu = np.arange(t[0], t[-1], dt); zu = np.interp(tu, t, z); zu -= zu.mean()
    spec = abs(np.fft.rfft(zu * np.hanning(len(zu))))
    return np.fft.rfftfreq(len(zu), dt)[1:][spec[1:].argmax()]

o = np.array([s for s in odom if s[0] >= t0 + 3]); f = np.array([s for s in foot if s[0] >= t0 + 3])
d = o[-1, 1:3] - o[0, 1:3]                           # displacement, expressed along the heading at the window start
v = (math.cos(o[0, 4]) * d[0] + math.sin(o[0, 4]) * d[1]) / (o[-1, 0] - o[0, 0])
print(f"command {cmd.linear.x:+.2f} m/s: body {v:+.3f} m/s, foot x {100 * f[:, 1].min():.1f} to {100 * f[:, 1].max():.1f} cm "
      f"(span {100 * np.ptp(f[:, 1]):.1f} cm), foot z peak {peak_hz(f[:, 0], f[:, 2]):.2f} Hz, "
      f"trunk z peak {peak_hz(o[:, 0], o[:, 3], 0.02):.2f} Hz")
```

With `sim.launch.py odom:=gt` up, in this order, which keeps the robot on the free line y = −3.5 m of the arena:

```bash
for v in 0.3 0.2 0.1 -0.3 0.3 -0.2; do python3 stride_check.py $v; done
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

```
command +0.30 m/s: body +0.303 m/s, foot x 14.0 to 24.8 cm (span 10.8 cm), foot z peak 2.00 Hz, trunk z peak 4.00 Hz
command +0.20 m/s: body +0.185 m/s, foot x 15.7 to 23.3 cm (span 7.5 cm), foot z peak 2.00 Hz, trunk z peak 4.00 Hz
command +0.10 m/s: body +0.062 m/s, foot x 17.5 to 21.4 cm (span 3.9 cm), foot z peak 2.00 Hz, trunk z peak 4.00 Hz
command -0.30 m/s: body -0.376 m/s, foot x 15.0 to 25.2 cm (span 10.2 cm), foot z peak 2.00 Hz, trunk z peak 4.00 Hz
command +0.30 m/s: body +0.301 m/s, foot x 14.0 to 24.7 cm (span 10.7 cm), foot z peak 2.00 Hz, trunk z peak 4.00 Hz
command -0.20 m/s: body -0.260 m/s, foot x 16.4 to 23.7 cm (span 7.3 cm), foot z peak 2.00 Hz, trunk z peak 4.00 Hz
```

These ran at a real-time factor of 1.00 (`gz stats`). Over a 10 s window the frequency resolution is 0.1 Hz.

| Command | Predicted foot x span (swing loop) | Measured span | Body speed | Slip per stance $s$ |
|---|---|---|---|---|
| 0.1 m/s | 3.34 cm | 3.9 cm | 0.062 m/s | 9.5 mm |
| 0.2 m/s | 6.67 cm | 7.5 cm | 0.185 m/s | 3.8 mm |
| 0.3 m/s | 10.01 cm | 10.8, 10.7 cm | 0.303, 0.301 m/s | −0.8, −0.3 mm |
| −0.2 m/s | 6.67 cm | 7.3 cm | −0.260 m/s | 15 mm, the trunk ahead of the feet |
| −0.3 m/s | 10.01 cm | 10.2 cm | −0.376 m/s | 19 mm, the trunk ahead of the feet |

The predicted span is the x range of the swing loop from the Bézier evaluation above (−1.71 to 1.63 cm at 0.1 m/s, and so
on), which is wider than the stroke because the loop overshoots it at both ends. Both frequencies came out exactly as derived
in all six of these runs. The script picks the largest bin of the spectrum, so on a single run the trunk peak can land on a
neighbouring bin; repeat the run before reading a shifted peak as a fault. The span grew in proportion to the command, and was 0.6 to 0.8 cm wider than predicted going forwards. My
guess is that the PID lags its target at the two ends of the loop, where the foot reverses; I did not test it. Backwards, the
trunk moved 25 to 30 % faster than the stroke allows, so here the feet slip in the other direction.

Which clock the gait runs on. `quadruped_controller.cpp` calls the gait with the node's clock, which follows `/clock`, but
runs its 200 Hz loop on a wall timer (`create_wall_timer`). To see which one sets the stride, I halved the simulator's speed
with `gz physics -u 500` (`gz stats` factor 0.50) and walked at −0.2 m/s: the foot
height still peaked at 2.00 Hz in simulated time and the body moved at 0.258 m/s, against 0.259 to 0.263 m/s in four runs at factor 1. The
phase is on simulated time, so the gait looks the same on a slow machine; only the number of loop ticks per simulated second
doubles. `gz physics -u 1000` restores the factor.

### Expert notes

- The inverted pendulum would disagree. [Module 09](../modules/m09_locomotion/README.md#where-to-put-the-foot-the-inverted-pendulum-and-raiberts-rule)
  derives the exact neutral point of a point mass on a massless leg, $n = \tanh(\omega T_{st}/2)/\omega$ with
  $\omega = \sqrt{g/h}$. For this trunk height, $h$ = 0.216 m, $\omega = \sqrt{9.81/0.216} = 6.739$ rad/s,
  $\omega T_{st} = 1.685$ and $n = \tanh(0.842)/6.739 = 0.1020$ s, so CHAMP's $T_{st}/2$ = 0.125 s puts the foot 22.6 %
  further ahead. On such a pendulum the speed after one stance would be
  $v_0\,[\cosh\omega T_{st} - \tfrac{\omega T_{st}}{2}\sinh\omega T_{st}] = v_0\,(2.788 - 0.842 \times 2.603) = 0.596\,v_0$.
  The Go2 here does not lose 40 % per step (0.301 to 0.303 m/s at 0.3 m/s): its legs are stiff position servos
  (`p: 100.0` per joint, [chapter 6](06-import-the-go2.md), Task 5.1) that carry the trunk along with the feet. A speed error
  shows up as slip instead. A torque-controlled robot has no such servo to hide behind, and module 09 needs both the
  neutral point and the feedback gain $k$.
- `stance_duration` changes the gait type, not only the stroke. By the overlap formula, 0.35 s gives
  $(0.35 - 0.25)/2$ = 0.05 s with four feet down twice per 0.6 s stride, and 0.15 s gives 0.05 s with no foot down twice per
  stride, a flight phase that the kinematic trot cannot carry. These are predictions from `phase_generator.h`; I did not run
  them.
- On a real Go2 the same open loop would drift with the ground: the slip $s$ depends on friction and load, and nothing in
  CHAMP measures it. That is why [chapter 9](09-state-estimation.md) estimates the body velocity from the IMU and the lidar
  instead of integrating `/cmd_vel`.

## Pitfalls and checks

Sign and frame conventions.

- `/cmd_vel` is in the body frame, REP-103: `linear.x` forward, `linear.y` left, `angular.z` positive turns left
  (anticlockwise seen from above).
- In `base_link` the front feet sit at x ≈ +0.14 to +0.25 m and every foot at z ≈ −0.21 m standing; a foot above the trunk
  origin (z > 0) means a wrong frame or a flipped robot. Walking forwards, the stance foot's x decreases.
- `body_pose` angles are radians and `position.z` is an offset added to `nominal_height`, not a height above the floor
  (Task 4.1).

Units. `stance_duration` is in seconds, `swing_height`, `stance_depth` and `nominal_height` in metres. A `swing_height` of 4,
typed as centimetres, asks for a 4 m swing. Gait keys are read once at start-up, so a `ros2 param set` that reports success
changes nothing (Task 5.1).

What a healthy run looks like against a broken one.

| Signal | Healthy | Broken |
|---|---|---|
| foot z in `base_link`, walking | humps of about 3 cm at 2 Hz (Task 5.2, check above) | no humps: no command is reaching CHAMP, or the command is zero and the phase has reset |
| trunk z on `/odom_gt`, walking | 0.206 to 0.219 m, rippling at 4 Hz (Task 4.4) | below 0.14 m: a held `body_pose` z; near 0.05 m with roll ±3.14 rad: the robot has flipped (Task 4.3) |
| body speed against command | 0.301 to 0.303 m/s at 0.3, 0.185 at 0.2, 0.062 at 0.1 (the open-loop slip derived above) | the same speed for 0.3 and 0.5 m/s is expected (the clip), not a fault |
| `/joint_states` rate | 249.6 Hz ([chapter 6](06-import-the-go2.md)) | missing: `joint_states_controller` not active (Task 1.2) |

Quick sanity checks:

- The foot height peaks at $1/(T_{st} + 0.25\ \mathrm{s})$, 2.00 Hz with the default YAML. Any other value means another
  `gait.yaml` was loaded; `ros2 param get /quadruped_controller_node gait.stance_duration` tells which.
- The foot's x span in `base_link` grows by about 3.4 cm per 0.1 m/s of command, about $\tfrac{4}{3} \times 0.25$ s per
  m/s: the stroke $T_{st} v$ plus the swing loop's overshoot.
- After every experiment, publish `"{}"` on `/cmd_vel` and `/body_pose`. CHAMP keeps the last message of both.

How to debug a robot that does not walk, in this order: the controllers are active (Task 1.2); `/cmd_vel` has a subscriber,
`quadruped_controller_node` (`ros2 topic info /cmd_vel -v`); `/joint_states` publishes at 250 Hz; the foot moves in TF
(`stride_check.py` or `foot_lift.py`); only then the trunk on `/odom_gt`. Each step separates one layer of the CHAMP loop
figure in Task 3.3.

## Go deeper

The modules rebuild, on the MuJoCo Go2, each layer that CHAMP hides, and measure what it changes:

- [Module 09, locomotion](../modules/m09_locomotion/README.md): the [gait scheduler](../modules/m09_locomotion/README.md#the-gait-scheduler)
  in the phase notation used here, the Bézier swing, the inverted pendulum and Raibert's rule with the velocity feedback that
  CHAMP leaves out, and a trot that tracks 0.5 m/s within 0.38 mm/s because it measures the body.
- [Module 07, low-level control](../modules/m07_control/README.md): the joint PD that turns CHAMP's targets into torque, as a
  [second-order system](../modules/m07_control/README.md#joint-pd-as-a-second-order-system), and why it lags a moving target.
- [Module 08, balance](../modules/m08_balance/README.md): the [support polygon and static margin](../modules/m08_balance/README.md#support-polygon-and-static-margin)
  (in a trot it is a line between two feet), the ground-force QP and the capture point.
- [Module 10, MPC](../modules/m10_mpc/README.md): what replaces a kinematic trot with planned ground forces on a
  [single rigid body](../modules/m10_mpc/README.md#the-single-rigid-body), and how much less the trunk rolls.
- [Module 04, kinematics](../modules/m04_kinematics/README.md): the closed-form leg IK that turns the foot paths of this
  section into joint angles in the videos.
- [Module 02, robot description](../modules/m02_description/README.md): the link lengths, masses and joint limits of the URDF
  that CHAMP's leg model and the joint PID work with, compared between the Gazebo URDF, the Unitree URDF and the MJCF, and the
  gravity torques each file predicts at a standing pose.
- [Module 03, simulation](../modules/m03_simulation/README.md): Coulomb friction, creep and the soft contact behind the slip
  estimate above, and the derivative-gain limit $2I/h + b$ (its Failure analysis, "Break it on purpose") past which a joint
  PD of the kind CHAMP's `ros_control.yaml` sets goes unstable at a given time step $h$.

## Further reading

- `chvmp/champ`: the controller source used in this chapter (`quadruped_controller.cpp`, `body_controller.h`, `phase_generator.h`).
- CS 123 (Stanford) labs 1 and 3: https://cs123-stanford.readthedocs.io/en/latest/
- `legubiao/quadruped_ros2_control`: controllers beyond CHAMP's kinematic gait.

Next: [8. Robot and sensors](08-robot-and-sensors.md)
