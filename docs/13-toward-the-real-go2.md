# 13. Toward the real Go2

| | |
|---|---|
| Goal | Know what changes between this simulation and a real Go2 before you touch one: which robot you have, how to reach it on the network, which control level to use, the safety rules, the topic names, a tested `/cmd_vel` bridge, and how to run the chapter 9 estimator on recorded robot data. |
| Time | 2.5 h, no hardware needed. |
| Before you start | [Chapter 10](10-mapping-and-navigation.md) done; [chapter 12](12-troubleshooting.md) read, in particular the QoS rows. |
| You will learn | EDU vs AIR/PRO; the 192.168.123.x network and `CYCLONEDDS_URI`; sport mode vs `/lowcmd` and why you never mix them; Damp as the emergency stop; how this stack's topics map to the robot's; a bridge whose clamp and timeout logic is tested without ROS; the frame of the L1 lidar. |

No real Go2 was used for this chapter. Every hardware statement cites its section in
[`research/go2-real-robot.md`](../research/go2-real-robot.md), with the tag used there: **V** the source was opened and read,
**S** search snippet only, **U** not verified. Unitree's own developer pages (support.unitree.com) block automated clients and
were not read (**U**, §1.1). Check every **S** and **U** item in a browser before you rely on it. The commands below that run
without a robot were run here; the ones that need a robot are marked "not run".

## Task 1: Find out which Go2 you have

### 1.1 Read the model, firmware and lidar

Objective: write down the three facts that decide every later step.

| | EDU | AIR, PRO |
|---|---|---|
| Developer access | DDS over Ethernet, through `unitree_ros2` and `unitree_sdk2` (V §1.2, §1.3) | WebRTC over Wi-Fi, the phone app's protocol, through `go2_ros2_sdk` or `unitree_webrtc_connect` (V §1.6, §1.7) |
| Foot force sensors | yes (V §1.9) | no (V §1.9) |
| Rates over WebRTC | | lidar about 7 Hz, joint states 1 Hz on firmware 1.1.7 (V §1.6) |
| Firmware matters because | the sport interface needs EDU software 1.1.6 or later (S §1.1) | 1.1.15 and later need a per-device AES-128 key for the WebRTC handshake (V §1.6, §1.7) |

Record the lidar too. The product page now lists the L2 (360° × 96°), while most guides describe the L1 (360° × 90°, 11 Hz,
21,600 points/s) (V §1.9). Units in the field may carry either (my inference, §1.9).

This chapter follows the EDU path: it is the one where this course's ROS 2 nodes talk to the robot directly.

Check: you have the model, the firmware version and the lidar model written down. Not run: no robot.

## Task 2: Reach the robot on the network

### 2.1 Give the PC a static address

Objective: a wired link to the robot's 192.168.123.0/24 network.

The Go2 has no DHCP server, so the PC needs a static address (V §1.11). Unitree uses 192.168.123.99/24 (V §1.2); labs also use
.100 (V §1.8) and .222 (V §1.11). Never take 192.168.123.161 or 192.168.123.18. The ACRE Lab wiki gives .161 as the onboard computer
and .18 as the Jetson (V §1.12, §1.11); that .161 is the motion-control board comes from search snippets only (S §1.12). Not run: no robot.

```bash
sudo nmcli con add type ethernet ifname enp3s0 con-name go2 ipv4.method manual ipv4.addresses 192.168.123.99/24
sudo nmcli con up go2
ping -c 3 192.168.123.161
```

Replace `enp3s0` with your wired interface (`ip -br link`).

Check: the ping answers. Over Wi-Fi, `ros2 topic echo` can hang because point clouds saturate the link (V §1.11); map on Ethernet.

### 2.2 Point Cyclone DDS at that interface

Objective: ROS 2 traffic on the robot's network, in the robot's DDS domain.

The robot runs Cyclone DDS 0.10.2; Humble's `rmw_cyclonedds_cpp` works with it without a source build, which is why Unitree
recommends Humble (V §1.2). This is `unitree_ros2`'s `setup.sh` without its hard-coded Foxy path (V §1.2):

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
  <NetworkInterface name="enp3s0" priority="default" multicast="default" />
</Interfaces></General></Domain></CycloneDDS>'
ros2 daemon stop; ros2 daemon start
```

The robot stays on domain 0 (V §1.11). Keep the simulator on another domain so a forgotten simulator cannot command the robot.
`unitree_ros2`'s `setup_local.sh` does the same with `lo` for simulation (V §1.2).

What the two outcomes look like, run on this PC. With `lo`, which exists and has an address:

```
ros2: selected interface "lo" is not multicast-capable: disabling multicast
/parameter_events
/rosout
```

With `enp3s0` while its cable is unplugged (`ip -br link` shows `NO-CARRIER`):

```
ros2: enp3s0: does not match an available interface.
[ERROR] [...] [rmw_cyclonedds_cpp]: rmw_create_node: failed to create domain, error Error
```

Check: `ros2 topic list` runs without the `failed to create domain` error. If you see it, the interface in `CYCLONEDDS_URI` is
wrong, down or has no address.

### 2.3 See the robot's state

Objective: one message from the robot before anything moves.

```bash
ros2 topic echo --once /sportmodestate --field position
```

Not run: no robot. `sportmodestate` carries mode, gait type, position, velocity, yaw speed, body height, foot forces and an IMU
state (V §1.2); the frame of `position` is not documented in what I could read (U, §1.1). If nothing arrives, check QoS first
([chapter 12](12-troubleshooting.md) Task 1). The sources disagree: `unitree_ros2`'s open PR #29 gives telemetry subscribers
best-effort (sensor-data) QoS (V §1.2), while Southampton's guide says to use Reliable on its driver's `/scan` if nothing arrives
(V §1.11). Subscribe Best Effort: a Best Effort subscriber matches a publisher of either kind, a Reliable one only a Reliable
publisher.

Check: one message prints. Do not continue to Task 3 until it does.

## Task 3: Use one control level at a time

### 3.1 Choose high level for everything in this course

Objective: know the two ways to command the robot and the rule between them.

| | High level (sport mode) | Low level |
|---|---|---|
| Topic and type | `/api/sport/request`, `unitree_api/msg/Request`; replies on `/api/sport/response` (V §1.2) | `/lowcmd`, `unitree_go/msg/LowCmd` (V §1.2) |
| What you send | an API ID and JSON parameters: Damp 1001, BalanceStand 1002, StopMove 1003, StandUp 1004, StandDown 1005, RecoveryStand 1006, Move 1008, SwitchAvoidMode 2058 (V §1.2) | per motor q, dq, tau, kp and kd, plus a CRC (V §1.2) |
| Who balances | Unitree's controller | you |
| Use it for | walking, Nav2, this course | joint-level research only |

Never send low-level commands while the built-in motion service runs: both would command the same motors. Unitree's low-level
example switches the motion service off first (`MotionSwitcherClient::ReleaseMode()`, or in the app) (V §1.3, §1.4). Then, and only
then:

- the robot is hung up or lying on the ground; the SDK example prints exactly this warning and waits for Enter (V §1.3);
- every motor starts passive (`q = PosStopF`, `kp = 0`) and ramps to a low gain; Unitree's examples use kp 5 to 10 and kd 1 (V §1.3, §1.4);
- `sportmodestate` stops publishing on the real robot once sport mode is off, although `unitree_mujoco` keeps publishing it (V §1.5).

Check: you can name the topic each level uses. Everything later in this chapter uses `/api/sport/request` only.

## Task 4: Read the safety page before any motion

### 4.1 Go through the checklist

Objective: a checklist you read aloud before the robot moves.

- The area is clear and no one is within reach. `/cmd_vel` on the robot has no collision avoidance (V §1.11).
- One person holds the Unitree remote the whole time.
- Damp (1001) is the emergency stop (V §1.11). Map your own stop key to it.
- StandDown (1005) before power-off (V §1.11).
- No flips and no "wallow" (V §1.11).
- Built-in obstacle avoidance is a separate switch (SwitchAvoidMode 2058, `ObstaclesAvoidClient`). Do not assume it is on (V §1.2).
- Follow the robot on the first autonomous runs; pick it up when it is about to do something silly (V §1.6).
- Bluetooth off and the robot on an isolated network: the UniPwn exploit gains root through the BLE Wi-Fi setup and affects the
  Go2 (V §1.15). DDS has no authentication, so any host on the robot's network can publish `/lowcmd`, and the SDK does not clamp
  torque (V §1.15).

Check: before each session, the remote is in a hand and the Damp key is tested with the robot lying down. Not run: no robot.

## Task 5: Map the simulator's topics to the robot's

### 5.1 Read the topic map

Objective: know what replaces each topic this stack uses.

| This stack (sim) | Real Go2 EDU | Note |
|---|---|---|
| `/cmd_vel` (`Twist`) → CHAMP | `/api/sport/request`, Move 1008 | no merged `Twist` bridge in `unitree_ros2`; PRs #17 and #21 were still open on 2026-11-28 (V §1.2, rechecked); 5.2 is one |
| `/lidar/points`, frame `lidar_link` | `utlidar/cloud`, frame `utlidar_lidar` | mounted inverted and tilted; CMU rotates it by pitch 2.8782 rad (V §1.8) |
| `/imu/data` | `utlidar/imu` (in the lidar frame), or the IMU in `sportmodestate` and `lowstate` | the L1's IMU needs a one-time calibration (V §1.8) |
| `/joint_states` | `lowstate`, `motor_state` (q, dq, tau_est) | (V §1.2) |
| `/camera/image_raw` | an H.264 stream | needs a republisher to `sensor_msgs/Image` (V §1.8) |
| `/odom` from the EKF; `/odom_gt` | `sportmodestate` position and velocity; no ground truth | the robot publishes no tf (V §1.2) |
| TF from `robot_state_publisher` and the EKF | none | you publish `odom` → `base_link` and the lidar mount yourself (V §1.2) |

Check: for each row you know which node of this stack would have to change. `scan.yaml`'s height band (chapter 10, 5.2) also
assumes the simulated lidar's mount; it has to be redone for `utlidar_lidar`.

### 5.2 Write the cmd_vel bridge

Objective: Nav2's `/cmd_vel` turned into sport-mode Move requests, clamped, and stopped when commands stop.

`src/go2_tutorials/go2_tutorials/sport_bridge.py`. The decision is a pure function, `decide()`, so it can be tested without ROS
or the robot. `main()` is the ROS side.

```python
API_MOVE, API_STOPMOVE = 1008, 1003
LIMITS = (0.3, 0.25, 0.5)  # vx, vy (m/s), vyaw (rad/s): this course's CHAMP limits; far inside the Move range (that range is S)
TIMEOUT = 0.5              # s without /cmd_vel before StopMove; the robot itself holds a Move for about 1 s (S)


def decide(cmd, age, stopped, limits=LIMITS, timeout=TIMEOUT):
    """cmd = last (vx, vy, vyaw) or None; age = s since it arrived; stopped = StopMove already sent.
    Returns ('move', clamped cmd), ('stop', None), or (None, None) when there is nothing to send."""
    if cmd is None or age > timeout or not all(math.isfinite(v) for v in cmd):
        return (None, None) if stopped else ('stop', None)
    return 'move', tuple(max(-lim, min(lim, v)) for v, lim in zip(cmd, limits))


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from unitree_api.msg import Request   # from unitree_ros2 (cyclonedds_ws); not part of this course's install

    rclpy.init()
    node = rclpy.create_node('sport_bridge')
    pub = node.create_publisher(Request, '/api/sport/request', 10)
    st = {'cmd': None, 't': 0.0, 'stopped': True}
    now = lambda: node.get_clock().now().nanoseconds * 1e-9

    def on_twist(m):
        st['cmd'], st['t'] = (m.linear.x, m.linear.y, m.angular.z), now()

    def tick():
        kind, v = decide(st['cmd'], now() - st['t'], st['stopped'])
        if kind is None:
            return
        req = Request()
        req.header.identity.api_id = API_MOVE if kind == 'move' else API_STOPMOVE
        if v:
            req.parameter = json.dumps({'x': v[0], 'y': v[1], 'z': v[2]})
        pub.publish(req)
        st['stopped'] = kind == 'stop'

    node.create_subscription(Twist, '/cmd_vel', on_twist, 10)
    node.create_timer(0.05, tick)   # 20 Hz
    rclpy.spin(node)
```

What it targets, and how sure that is:

- The message, topic and API IDs are from `unitree_ros2`: `example/src/include/common/ros2_sport_client.h` (Move 1008, StopMove
  1003, publisher on `/api/sport/request`) and `ros2_sport_client.cpp`, whose `Move()` writes `{"x": vx, "y": vy, "z": vyaw}` into
  `parameter` and sets `header.identity.api_id` (V §1.2; both files read at commit 668d1ec for this chapter).
- The Move ranges (vx about −2.5 to 3.8 m/s, vy −1 to 1, vyaw −4 to 4) and the roughly 1 s that a Move stays in effect are **S**
  (§1.1). `LIMITS` are this course's CHAMP limits (0.3 m/s forward, 0.25 m/s sideways, 0.5 rad/s), far inside them, and the 0.5 s
timeout stops the robot before its own hold would run out.
- The ROS side was never run against a robot. It cannot run here: `unitree_api` is not installed.

```bash
source env.sh
(cd src/go2_tutorials && python3 -m go2_tutorials.sport_bridge)
```

```
ModuleNotFoundError: No module named 'unitree_api'
```

Without `source env.sh` in that shell the same command stops one step earlier, at `No module named 'rclpy'`.

The logic is tested without ROS (`test/test_sport_bridge.py`: clamping on each axis, one StopMove on timeout and none after it,
nothing before the first command, and a stop on NaN or infinity):

```bash
(cd src/go2_tutorials && python3 -m pytest -q test/test_sport_bridge.py)
```

```
....                                                                     [100%]
4 passed in 0.49s
```

Check: the 4 tests pass. With `TIMEOUT` changed to 2.0, `test_timeout_sends_one_stop` fails (run here: `1 failed, 3 passed`), so the test does watch the timeout.

Common mistakes: `unitree_mujoco` cannot test this bridge. It simulates only the low-level interface (`LowCmd`, `LowState`,
`SportModeState`) and has no sport-mode service (V §1.5). The course plan (`research/gap-plan.md`) asked for a `unitree_mujoco` test of the
bridge; this chapter drops it on purpose for that reason and tests the logic with the unit tests above instead. The first test of the ROS side is on the real robot, lying down or hung
up, with the remote in hand and a single 0.1 m/s command.

## Task 6: Replay the chapter 9 estimator on robot data

### 6.1 Record on the robot

Objective: a bag of the robot's own lidar and IMU, to test the estimator before the robot walks under autonomy.

```bash
ros2 bag record /utlidar/cloud /utlidar/imu /sportmodestate
```

Not run: no robot. This is CMU's recording command plus the robot's state (V §1.8). Drive with the remote while recording. I found
no public Go2 bag of these topics, so there is nothing to download in place of this step (U).

Check: `ros2 bag info` on the new bag lists `/utlidar/cloud` and `/utlidar/imu`, each with a nonzero message count. Divide the
cloud's count by the duration: the L1 page gives an 11 Hz scan (V §1.9), but I have not seen the rate the robot publishes (U).
Not run: no robot.

### 6.2 Publish the L1's mount

Objective: a transform from `base_link` to `utlidar_lidar`, which the robot does not publish.

```bash
ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id utlidar_lidar --pitch 2.8782 &
ros2 run tf2_ros tf2_echo base_link utlidar_lidar
```

```
At time 0.0
- Translation: [0.000, 0.000, 0.000]
- Rotation: in Quaternion (xyzw) [0.000, 0.991, 0.000, 0.131]
- Rotation: in RPY (radian) [3.142, 0.263, 3.142]
- Rotation: in RPY (degree) [180.000, 15.091, 180.000]
- Matrix:
 -0.966  0.000  0.260  0.000
  0.000  1.000  0.000  0.000
 -0.260  0.000 -0.966  0.000
  0.000  0.000  0.000  1.000
```

`tf2_echo` repeats this block once per second; stop it with Ctrl+C.

The pitch is CMU's (V §1.8); the translation is left at zero because neither source in my notes gives it. tf2 prints the same
rotation as roll 180°, pitch 15.1°, yaw 180°: the lidar is upside down and tilted by 15°.

Check: the lidar's z axis points down in `base_link`. The columns of the 3 × 3 rotation block are the lidar's axes in `base_link`,
so its z axis is the third column, (0.260, 0, −0.966): mostly −z, tilted forward by 15°. Then check it in RViz: with Fixed Frame `base_link`, the floor in `utlidar/cloud` must lie flat under the robot.

### 6.3 Replay with the robot's topic names

Objective: the chapter 9 lidar odometry reading a bag whose topics have the robot's names.

`lidar_odom.py` subscribes to `lidar/points` and `imu/data`, so remap them. Here the same command runs on the simulator bag `bags/w2`,
renamed on playback to the robot's names, to check the remapping:

`bags/w2` was recorded with CHAMP's constant trunk transform (`base_tf:=champ`), so its `/tf` puts `base_footprint` 0.21 m
under the floor; give the node the band that `estimation.launch.py base_tf:=champ` uses:

```bash
ros2 run go2_nav_sim lidar_odom.py --ros-args -r lidar/points:=/utlidar/cloud -r imu/data:=/utlidar/imu -p use_sim_time:=true \
  -p min_height:=0.30 -p max_height:=1.0 &
ros2 bag play bags/w2 --clock --topics /lidar/points /imu/data /tf /tf_static \
  --remap /lidar/points:=/utlidar/cloud /imu/data:=/utlidar/imu
```

```
[lidar_odom]: height band 0.30-1.00 m in base_footprint, base_link at z = 0.426 m
[lidar_odom]: #50 pose=(0.02,-0.03,0deg) matches=283 rms=0.028 map=273 fails=0 gyro_bias=+0.00000
[lidar_odom]: #100 pose=(-0.12,-0.04,20deg) matches=315 rms=0.021 map=380 fails=0 gyro_bias=+0.00000
...
[lidar_odom]: #250 pose=(1.53,2.54,47deg) matches=246 rms=0.021 map=627 fails=0 gyro_bias=+0.00000
```

Without the two `-p` the node keeps its default band, 0.09 to 0.79 m, which assumes `base_footprint` on the floor. On this bag
it warned `height band starts -0.12 m above the floor (base_footprint -> base_link z = 0.426 m, band from 0.09 m)` and took the
floor in: 644 matched points and a local map of 2620 at scan 250 instead of 246 and 627, and a registration residual of 0.047
against 0.021 m. In this small room the pose still came out within 5 cm of the run above, (1.55, 2.58, 48°); in a larger room
the floor ring, which moves with the robot, pulls the match toward standing still. The start-up line is the check: it prints
the band and the trunk height it found in TF.

On a robot bag, play only `/utlidar/cloud` and `/utlidar/imu`, keep 6.2's transform running, and add
`-p lidar_frame:=utlidar_lidar -p base_frame:=base_link`. The estimator keeps points between `min_height` and `max_height` of its
`base_frame` (defaults 0.09 and 0.79 m, for a `base_footprint` on the floor; [chapter 9](09-state-estimation.md#22-read-the-six-steps),
step 2). With `base_frame:=base_link` the floor lies at minus the trunk height in that frame (−0.216 m on the simulated Go2 standing), and the band must move with it:
set both with `-p min_height:=... -p max_height:=...` from the height of `base_link` you measure on your robot, and check the
start-up line. `base_link` also tilts with the trunk, so without a levelled frame the margin above the floor shrinks with range
as $d\tan\delta$ ([chapter 10](10-mapping-and-navigation.md#52-the-scan-plane)). Disconnect from the robot first, or its live topics mix with the bag
(V §1.8). Robot stamps are not host time; CMU shifts them by a one-off offset (V §1.8).

`lidar_odom.py` reads the gyro's z axis and the IMU's roll and pitch straight from the message, without TF. In simulation the IMU
is level in the trunk. The L1's IMU is in the inverted lidar frame, so its z rate has the opposite sign and its roll and pitch
are wrong (my inference from the code and 6.2). Rotate `utlidar/imu` into `base_link` before the estimator, as CMU's
`transform_everything.py` does: the same 2.8782 rad pitch as the cloud plus an extra yaw of π for the IMU (V §1.8). 6.2's
transform alone would leave the IMU's x and y axes reversed (my inference from that yaw).

Check: `pose=` lines appear and `fails=0`. On robot data, turn the robot left by hand during recording: the replayed yaw must increase.

## Derivations behind the hardware steps

No robot was used for these either. The rotation and the bridge arithmetic follow from numbers cited above; the simulator
values are from my runs of chapter 8's sensors in a separate ROS domain (`ROS_DOMAIN_ID=92`) on 2026-11-29.

### The L1 mount: one pitch, two ways to print it

CMU's transform is a pitch of $\beta = 2.8782$ rad (V §1.8) about `base_link`'s y axis:

$$
R_y(\beta) = \begin{bmatrix}\cos\beta & 0 & \sin\beta\\ 0 & 1 & 0\\ -\sin\beta & 0 & \cos\beta\end{bmatrix}
= \begin{bmatrix}-0.966 & 0 & 0.260\\ 0 & 1 & 0\\ -0.260 & 0 & -0.966\end{bmatrix},
$$

the block `tf2_echo` printed in 6.2. Write $\beta = \pi - \beta'$ with $\beta' = 0.2634$ rad $= 15.09°$. Since
$R_z(\pi) = \mathrm{diag}(-1, -1, 1)$ and $R_x(\pi) = \mathrm{diag}(1, -1, -1)$,

$$
R_z(\pi)\,R_y(\beta')\,R_x(\pi)
= \begin{bmatrix}-\cos\beta' & 0 & \sin\beta'\\ 0 & 1 & 0\\ -\sin\beta' & 0 & -\cos\beta'\end{bmatrix}
= R_y(\pi - \beta'),
$$

which is roll π, pitch 0.263 rad, yaw π, the RPY line tf2 printed. The same rotation has two sets of angles; compare
matrices, or the third column, not RPY numbers.

### What the L1's IMU reads

A body rate $\boldsymbol\omega_b$ reads $\boldsymbol\omega_l = R^\top\boldsymbol\omega_b$ in the lidar frame, and at rest the
accelerometer reads $\mathbf f_l = R^\top(0, 0, g)^\top$ (chapter 8 derives it). Both are $R^\top$ applied to a vertical vector,
so both are the third row of $R$ scaled:

$$
\boldsymbol\omega_l = 0.5\begin{bmatrix}-0.260\\ 0\\ -0.966\end{bmatrix} = \begin{bmatrix}-0.130\\ 0\\ -0.483\end{bmatrix}\ \mathrm{rad/s},
\qquad
\mathbf f_l = 9.81\begin{bmatrix}-0.260\\ 0\\ -0.966\end{bmatrix} = \begin{bmatrix}-2.55\\ 0\\ -9.47\end{bmatrix}\ \mathrm{m/s^2},
$$

for a left turn at 0.5 rad/s and for a robot standing level. A node that reads the IMU's z directly, as `lidar_odom.py` does,
sees −0.483 rad/s: a right turn, 3.4 % slow ($\cos 15.09° = 0.966$), and a roll rate of −0.130 rad/s that the body does not
have. An extra yaw about the lidar's or the body's z axis changes only the x and y components here, so the sign of z stays
wrong whatever yaw is added; the whole rotation has to be applied before the estimator. Two quick checks follow (my inference
from the 2.8782 rad, not seen on a robot): standing level, `utlidar/imu` should read about (−2.55, 0, −9.47) m/s², and in chapter
9's sign test on such a bag, with `utlidar/imu` played as `/imu/data`, the gyro assertion of `test_ccw_turn_raises_yaw` (mean gyro z > 0.2 rad/s) fails until the IMU
is rotated.

### How far the robot walks when commands stop

The bridge sends Move while the last `/cmd_vel` is at most $T_o = 0.5$ s old and checks every $T_k = 0.05$ s, so StopMove leaves
at most $T_o + T_k$ after the last command. At the clamp $v_{\max} = 0.3$ m/s the robot covers

$$
d = v_{\max}\,(T_o + T_k + T_{\mathrm{net}}) + d_{\mathrm{stop}} = 0.3 \cdot 0.55 = 0.165\ \mathrm{m}
$$

plus the network delay $T_{\mathrm{net}}$ and the robot's own stopping distance $d_{\mathrm{stop}}$, neither of which I could
measure (U). If the bridge itself dies, the robot's hold of about 1 s (S §1.1) takes over: 0.3 m. Without the age check there is
no bound (the Exercise). Size the clear area of the safety checklist from these numbers, not from the commanded path.

### Points per scan, simulation against the L1

The L1 gives $21{,}600/11 = 1964$ points per scan (V §1.9). The simulated `/lidar/points` held 12,721 points in my run (16 × 900 =
14,400 rays, minus the ones with no return), 6.5 times as many. `lidar_odom.py` downsamples to 15 cm voxels and matched 247 to
322 points per scan in my runs, and `register()` gives up below 25 matches (`min_matches`). How many of the L1's points survive
the height band of the inverted, tilted mount I do not know (U); count the `matches=` of the replay in 6.3 before trusting it.

## Pitfalls and checks

Sign and frame conventions:

- The L1 is inverted and tilted (above): rotate both the cloud and its IMU into `base_link`, and check gravity and a left turn
  before anything else.
- In the Move request's JSON, `z` is the yaw rate (`ros2_sport_client.cpp` writes `{"x": vx, "y": vy, "z": vyaw}`, V §1.2),
  not a vertical velocity.
- The frame of `sportmodestate` `position` is not documented in what I read (U). Walk the robot 1 m forward with the remote and
  see which component grows, and by how much, before you use it.
- Robot stamps are not host time; CMU measures a one-off offset per session (V §1.8). Do the same before you fuse robot and
  host messages.

Units: Move takes m/s and rad/s; this course's `LIMITS` are 0.3 m/s, 0.25 m/s and 0.5 rad/s. Unitree's low-level `kp` is in
N·m/rad and `kd` in N·m·s/rad; the examples ramp `kp` from 0 to a low 5 to 10 (V §1.3) with the robot hung, so a wrong target cannot throw a leg.

What healthy and broken look like:

- `utlidar/cloud` in RViz with Fixed Frame `base_link`: the floor a flat plane under the robot. A floor above the robot means the
  rotation is missing; a floor tilted by about 15° means only the flip was applied.
- `ros2 topic list`: robot topics such as `/sportmodestate` and no `failed to create domain` error. An empty list with no error means the
  robot's graph is not reachable: check `ROS_DOMAIN_ID` and the interface in `CYCLONEDDS_URI` (2.2).

Quick checks before the robot moves: `ping 192.168.123.161`; one `sportmodestate` message (2.3); the lidar IMU's gravity
(above); Damp tested with the robot lying down (4.1); the bridge's 4 unit tests pass (5.2).

## Exercise

The bridge has been forwarding `/cmd_vel` at 0.8 m/s forward. Nav2 crashes and the topic goes silent. What does the bridge send in
the next second, and what would happen if `decide()` had no `age > timeout` check?

Answer: `decide()` clamps 0.8 to 0.3 m/s, so the bridge keeps sending Move(0.3, 0, 0) at 20 Hz while the last command is at most
0.5 s old, then one StopMove (1003), then nothing (`test_timeout_sends_one_stop`). Without the age check, the 20 Hz timer would
resend the last command, Move(0.3, 0, 0), forever. The robot's own hold of about 1 s (S §1.1) never runs out, because a new Move
arrives every 0.05 s, so the robot walks on at 0.3 m/s until someone uses the remote or Damp.

## Go deeper

- [Module 17 · System validation](../modules/m17_validation/README.md) runs module 15's MuJoCo stack under perturbations it
  is never told about (trunk mass, foot friction, sensor noise, torque delay), traces each failure to a cause, and ends with a
  [sim-to-real assessment](../modules/m17_validation/README.md#sim-to-real-assessment): which of the simulation's assumptions
  break on a real Go2 and what to measure first, with one row
  [tested sim-to-sim: the delay on the sensor path](../modules/m17_validation/README.md#one-row-tested-sim-to-sim-the-delay-on-the-sensor-path).
- [Module 18 · ROS 2 system integration](../modules/m18_ros2/README.md): [6. The latency budget](../modules/m18_ros2/README.md#6-the-latency-budget),
  [11. Real-time scheduling](../modules/m18_ros2/README.md#11-real-time-scheduling) and
  [limits of this model, and what the real Go2 changes](../modules/m18_ros2/README.md#limits-of-this-model-and-what-the-real-go2-changes).
- [Module 15](../modules/m15_navigation/README.md#what-changes-on-a-real-go2) and
  [module 11](../modules/m11_estimation/README.md#limits-and-what-hardware-changes) on what hardware changes for navigation and
  for estimation.
- [Module 07 · Low-level control](../modules/m07_control/README.md) for the low level of Task 3: PD gains from the joint
  inertia and what each gain does to a step, before you send `/lowcmd`.
- [Module 06](../modules/m06_sensors/README.md#time-offset-by-cross-correlation) finds the time offset between two IMUs by
  cross-correlation, the method for the lidar IMU against the body IMU and for robot stamps against host time.

## Further reading

- `unitreerobotics/unitree_ros2`: https://github.com/unitreerobotics/unitree_ros2
- `abizovnuralem/go2_ros2_sdk`, slam_toolbox and Nav2 on the real robot: https://github.com/abizovnuralem/go2_ros2_sdk
- Southampton robot guides, Go2 ROS control: https://robots.ecs.soton.ac.uk/go2/ros_control
- Context for UniPwn: https://arxiv.org/abs/2509.14139 (the paper studies Unitree's humanoid; the Go2 claim is from §1.15)
