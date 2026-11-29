# 12. Troubleshooting

| | |
|---|---|
| Goal | Find the row for a failure you see, and reproduce two failures where data never arrives although nothing crashes, so you recognise them. |
| Time | 0.5 h for the two tasks; after that, a reference to come back to. |
| Before you start | The stack from [chapter 3](03-install-and-first-run.md) runs; RViz opens `go2.rviz`. |
| You will learn | how to read a symptom down to its cause; a QoS mismatch, which prints only a warning, and a message-type mismatch, which prints nothing. |

Each entry is a failure that happened while building this.

![Decision tree from the symptom you see to the fix, grouped by kind of failure](img/c09-ch12-decision-tree.png)
*The build, runtime and planner rows of the table as a decision tree: start from what you see, follow the group, read the fix. The last five rows (RViz on wall-clock time, Best Effort displays, Fixed Frame `map`, `TwistStamped`, Save vs Serialize) are only in the table.*

| Symptom | Cause | Fix |
|---|---|---|
| Gazebo shows sensors, but no `/scan`, `/imu/data` or camera topics, and there is no error | `libgazebo_ros_*` plugins not installed | install `ros-humble-gazebo-plugins`, or let `setup.sh` unpack it into `overlay/` |
| Robot stands limp, nothing moves on `/cmd_vel` | upstream launch calls `ros2 control`, which needs `ros2controlcli` | the patch switches to the `controller_manager` spawner |
| `colcon build` fails with `No module named 'em'` | a virtualenv is first on `PATH` | `source env.sh`, which strips it; rebuild with `--cmake-clean-cache` |
| `lifecycle_manager ... Failed to bring up all requested nodes`, `change_state ... client will not receive response` | Fast DDS lost a service reply on a busy machine | use Cyclone DDS (`env.sh` does); `scripts/up.sh` also retries the Nav2 step |
| `gzserver` exits with code 255 right after a restart | the previous `gzserver` still holds port 11345 | `scripts/stop.sh`, wait until `ss -ltn \| grep 11345` is empty |
| Camera topics at 5 to 6 Hz in a Python script | the script, not the sim: Python deserialises a 0.9 MB message slowly | measure with `ros2 bag record` and `ros2 bag info`, which counts messages in C++ |
| Planner: "goal is off the global costmap" | the map covers only what has been seen | navigate on a complete map, or add exploration |
| Planner fails at once; costmap shows a blob or a ring around the robot; `lidar_odom` logs `height band starts -0.12 m above the floor` | the height band is set in a `base_footprint` that is not where it assumes: `sim.launch.py` and `estimation.launch.py` got different `base_tf` values (or, in the first version, a 0.12 m threshold in CHAMP's frame 0.21 m under the floor), so floor returns become obstacles | give both launch files the same `base_tf` (`scripts/up.sh` passes none); the default band is 0.09 m in `base_footprint`, 0.078 m above the floor ([chapter 10](10-mapping-and-navigation.md#52-the-scan-plane)) |
| `tf2_echo base_footprint base_link` shows a constant (0, 0, 0.426) while the robot walks | the stack was started with `sim.launch.py base_tf:=champ`: CHAMP's `base_to_footprint` estimator gets no foot contacts (nothing publishes `/foot_contacts` in Gazebo) and assumes straight legs | use the default `base_tf:=legs` (`trunk_tf.py`: IMU roll and pitch, height from the feet, about 0.228 m standing; [chapter 1](01-legged-robot-foundations.md#42-measure-base_footprint-to-base_link)) |
| `base_footprint` → `base_link` reads 1.2 cm more than `/odom_gt` z | Gazebo's 0.02 m foot spheres sink 12 mm into the floor, and `trunk_tf.py` assumes they do not | expected; `sim.launch.py foot_radius:=0.008` makes it exact (not the default: no mission gain) |
| The robot's heading in `/odom` turns while it stands still, by about 0.05 to 0.5 °/s, either sign | the simulated trunk rate has an offset while standing, and the gyro bias is not estimated by default | restart with `scripts/up.sh` before a scored run; `estimation.launch.py gyro_bias:=true` estimates it ([chapter 9](09-state-estimation.md#failures-worth-knowing-about)) |
| Planner fails; robot sits inside the inflated zone | the plan went through a gap that the footprint fits but that is high inflation cost all the way across | widen the gap, or tune inflation and use a polygon footprint |
| Planner fails; costmap has long diagonal streaks; AMCL log says `Failed to transform initial pose in time` | the initial pose was dropped in a TF timing race, so `map` to `odom` is wrong | publish `/initialpose` with a zero stamp and repeat until `/amcl_pose` converges, as `go_to_goal.py` does |
| `waitUntilNav2Active` never returns | AMCL never publishes `/amcl_pose` (it is not active, or it rejects the pose). With the default `localizer='amcl'`, Humble's commander publishes its own (0, 0, 0) initial pose and waits until `/amcl_pose` arrives (`robot_navigator.py`, `waitUntilNav2Active` and `_waitForInitialPose`) | check that AMCL is active and publishes `/amcl_pose`; or pass `localizer=` another lifecycle node, as in [chapter 10](10-mapping-and-navigation.md#42-send-goals-from-a-simple-commander-script), 4.2 |
| `rclpy.spin_once` loop never sees TF or odometry | it runs one callback per call, and TF arrives hundreds of times per second | drain with a loop, or give the TF listener its own thread |
| `launch`: `name 'true' is not defined` | a launch argument named `slam` leaks into Nav2's own `slam` argument | name your argument differently |
| Robot keeps walking after you stop publishing | CHAMP holds the last `cmd_vel` | publish a zero Twist |
| `pkill -f` kills your own terminal (exit code 144) | the pattern appears in your shell's command line, and `pkill -f` matches it too | `scripts/stop.sh` now skips its own ancestors; with plain `pkill -f`, never type the pattern in the same command |
| Stopping one stack kills another one on the same machine | `pkill` by name ignores ROS domains | `scripts/stop.sh` only stops processes whose environment has the caller's `ROS_DOMAIN_ID`; give each stack its own domain and `GAZEBO_MASTER_URI` port |
| Gazebo cameras about 5 fps | rendering on an integrated GPU | `env.sh` enables NVIDIA PRIME offload when `nvidia-smi` exists |
| RViz draws the scan and the map, but the robot model and TF frames are missing or sit at the fixed-frame origin | RViz runs on wall-clock time (about 1.8·10⁹ s) and asks TF for transforms at that time; the sim stamps them with `/clock` (a few hundred seconds) | `rviz2 -d src/go2_nav_sim/rviz/go2.rviz --ros-args -p use_sim_time:=true`; same for any node that reads sensor data or TF |
| A LaserScan or PointCloud2 display stays empty; `ros2 topic echo --qos-reliability reliable /scan` prints one `incompatible QoS` warning and no messages | `pointcloud_to_laserscan` publishes `/scan` Best Effort; a Reliable subscriber does not match it and receives no data; the subscriber logs one warning and nothing fails | set the display's **Topic → Reliability Policy** to Best Effort (`go2.rviz` does); compare both ends with `ros2 topic info -v /scan` (Task 1) |
| Global Status red, robot not drawn, Fixed Frame `map` | nothing publishes `map` yet: no AMCL initial pose, slam_toolbox not started, or only map_server running | use `odom` as the fixed frame (`rviz2 ... -f odom`) until a localiser runs, then switch to `map` |
| Robot stands still although something publishes on `/cmd_vel`; no error anywhere | the publisher sends `geometry_msgs/msg/TwistStamped`; CHAMP and Humble's Nav2 use `Twist`, and publishers and subscribers of different types never connect | `ros2 topic list -t` shows two types on one topic (Task 2); publish `Twist`, or set the publisher's option (for `teleop_twist_keyboard`, `stamped` is false by default) |
| slam_toolbox cannot continue yesterday's map; or map_server cannot load the map file you have | **Save Map** / `map_saver_cli` writes `.pgm` + `.yaml` (for map_server and AMCL); **Serialize Map** writes `.posegraph` + `.data` (for slam_toolbox only); neither converts to the other | do both before you stop mapping ([chapter 10](10-mapping-and-navigation.md), 1.5) |

What "stands limp" looks like, reproduced in MuJoCo by setting every joint torque to zero. In Gazebo the cause was different (no
controller was spawned), but the robot ends up the same way.

![Two side views of the MuJoCo Go2: standing under a PD controller, and collapsed with zero joint torques](img/c09-ch12-limp.png)
*MuJoCo Go2 after 1.5 s: with a PD controller holding the home pose the trunk is at 0.256 m; with zero torques it settles at 0.094 m.*

<video controls muted playsinline src="../media/c09-ch12-limp.mp4"></video>

*MuJoCo, 5 s: the PD controller holds the Go2 up for 2 s, then all twelve torques drop to zero.*

## Task 1: Find a QoS mismatch

### 1.1 Subscribe to /scan with the wrong reliability

Objective: see a subscription that matches nothing, receives no data, and reports it with one warning.

```bash
ros2 topic info -v /scan | grep -E "Endpoint type|Reliability"
timeout 8 ros2 topic echo --qos-reliability reliable /scan --field header.stamp
timeout 8 ros2 topic echo --qos-reliability best_effort /scan --field header.stamp
```

The first command shows the publisher (`pointcloud_to_laserscan`) offering `BEST_EFFORT`. The Reliable echo receives no message.
It prints one warning and nothing else until `timeout` ends it after 8 s (exit code 124):

```
[WARN] [1795851052.736919779] [_ros2cli_882839]: New publisher discovered on topic '/scan', offering incompatible QoS. No messages will be received from it. Last incompatible policy: RELIABILITY
```

The Best Effort one prints at once:

```
sec: 25
nanosec: 344000000
---
```

Check: the Reliable echo printed the `incompatible QoS` warning and no stamp. You can say which end decides. A Reliable subscriber needs a Reliable publisher; a Best Effort subscriber takes both. RViz
displays are subscribers with a Reliability Policy setting, so the same rule applies to them.

## Task 2: Find a message-type mismatch

### 2.1 Publish TwistStamped on /cmd_vel

Objective: see a robot ignore a command with no error and no warning.

The publisher runs in the background, so `ros2 topic list` sees it while it is still publishing:

```bash
ros2 topic echo --once /odom_gt --field pose.pose.position
timeout 8 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.2}}}" > /dev/null &
sleep 3; ros2 topic list -t | grep cmd_vel; wait
ros2 topic echo --once /odom_gt --field pose.pose.position
```

```
/cmd_vel [geometry_msgs/msg/Twist, geometry_msgs/msg/TwistStamped]
/cmd_vel_nav [geometry_msgs/msg/Twist]
/cmd_vel_teleop [geometry_msgs/msg/Twist]
```

The robot moved 0.005 m in the 8 s: x went from 0.045 to 0.050 m, which is the stepping in place, not 1.6 m of walking. Neither
end prints a warning: unlike the QoS case, a type mismatch is silent.

Check: `ros2 topic list -t` shows two types for `/cmd_vel`, and x changed by millimetres. Publish a zero `Twist` afterwards; CHAMP holds the last command it
received.

## Derivations behind the rows

Several rows of the table are arithmetic in disguise. Values marked "my run" come from starts of `sim.launch.py` (and, where
named, `estimation.launch.py`) in a separate ROS domain, `ROS_DOMAIN_ID=92` with `GAZEBO_MASTER_URI=http://localhost:11392`,
on 2026-11-29.

### Which QoS pairs match

Order each policy from weaker to stronger: BEST_EFFORT < RELIABLE, VOLATILE < TRANSIENT_LOCAL. A subscription matches a
publisher when, for each policy, what the publisher offers is at least what the subscription requests:

$$
\text{match} \iff \mathrm{rel}_{\mathrm{offered}} \ge \mathrm{rel}_{\mathrm{requested}}
\ \wedge\ \mathrm{dur}_{\mathrm{offered}} \ge \mathrm{dur}_{\mathrm{requested}} .
$$

| Publisher offers | Subscription requests | Match | Example here |
|---|---|---|---|
| BEST_EFFORT | RELIABLE | no, one warning | `/scan` and a Reliable echo (Task 1) |
| BEST_EFFORT | BEST_EFFORT | yes | `/scan` and `go2.rviz` |
| TRANSIENT_LOCAL | VOLATILE | yes, but no stored message | `/map` and a Volatile display ([chapter 10](10-mapping-and-navigation.md#22-see-why-the-map-display-needs-transient-local), 2.2) |
| TRANSIENT_LOCAL | TRANSIENT_LOCAL | yes, with the stored map | `/map` and `go2.rviz` |

The third row is the trap: the pair matches, so nothing warns, but only a Transient Local subscription is handed the message
that was published before it joined.

### Ports per ROS domain

DDS turns a domain $d$ and a participant index $i$ into UDP ports by the RTPS rule (port base 7400, domain gain 250):

$$
\begin{aligned}
\text{discovery multicast} &= 7400 + 250\,d,\\
\text{discovery unicast} &= 7400 + 250\,d + 10 + 2i,\\
\text{user unicast} &= 7400 + 250\,d + 11 + 2i.
\end{aligned}
$$

For $d = 92$ that is 30400, $30410 + 2i$ and $30411 + 2i$. With the simulator and estimator running in domain 92,
`ss -ulnp` in my run listed ports 30410 to 30431, participant indices up to 10, and no 30400, because `config/cyclonedds.xml`
turns multicast off and keeps traffic on `lo`. The default domain 42 would start at 17900. In my second run
`ROS_DOMAIN_ID=93 ros2 topic list --no-daemon` printed only `/parameter_events` and `/rosout`: a graph in another domain is
invisible, which is the point of giving every stack its own. All ports must stay below Linux's ephemeral range, which starts at
32768 here (`/proc/sys/net/ipv4/ip_local_port_range`), so $7400 + 250\,d + 11 + 2i < 32768$. With 120 participants that allows
$d \le 100$.

### A lookup at the wrong clock

A TF lookup at time $t$ succeeds only when $t$ lies inside what the buffer holds, about
$[\,t_{\mathrm{newest}} - 10\ \mathrm{s},\ t_{\mathrm{newest}}\,]$ with tf2's default 10 s cache. A node on wall-clock time asks for
$t \approx 1.8\times10^{9}$ s while the newest simulated stamp is a few hundred seconds, so every lookup lies about
$1.8\times10^{9}$ s in the future and fails. My estimator log shows the two clocks side by side: its lines are stamped
`[1795942086.975583470]` (wall clock, the logger's own time) while the simulator's clock stood near 100 s.

### Image size and the Python subscriber row

A depth image is $640\cdot 360\cdot 4 = 921{,}600$ B, the 0.9 MB of the camera row; at 10 Hz that is 9.2 MB/s through one
subscription. I measured both ends on an idle simulator (factor 1.00, load average between 2 and 9 on 32 threads during my
runs): a Python subscriber with sensor-data QoS received 191 depth and 191 RGB images over 19.8 s of simulated time,
9.60 Hz each (190 intervals over 19.8 s), while `ros2 bag record` of the same window counted 10.00 Hz of depth and 9.92 Hz of RGB. Offline,
`rclpy.serialization.deserialize_message` took 1.03 ms per depth image (60 images from `bags/w2`), a hundredth of the 100 ms
between frames. So on this machine the Python subscriber lost 4 %, not half. I did not reproduce the 5 to 6 Hz of the row and do not know the
load it was seen at. The row's fix still holds: count with `ros2 bag record` when the rate matters.

### A command that never arrived

A walk commanded at $v$ for $T$ seconds should move the robot about $vT$; Task 2's 0.2 m/s for 8 s is 1.6 m. The measured
0.005 m is 0.3 % of that. A displacement below about a tenth of $vT$ means the command never reached CHAMP (type, QoS, topic
name or domain), not that it walked slowly.

## Pitfalls and checks

A general order for "data never arrives although nothing crashes", from cheapest to dearest:

1. Domain and middleware: `printenv ROS_DOMAIN_ID RMW_IMPLEMENTATION` in both terminals. After changing either, or
   `CYCLONEDDS_URI`, run `ros2 daemon stop`: the daemon keeps the settings it started with and lists a stale graph.
2. Both ends exist: `ros2 node list`, and `ros2 topic info -v <topic>` with publisher and subscription counts of at least 1.
3. Same type: `ros2 topic list -t` shows one type per topic (Task 2).
4. Compatible QoS: compare the Reliability and Durability lines of both ends in `ros2 topic info -v` against the table above.
5. Data flows in simulated time: `ros2 topic hz -s <topic>`.
6. Same clock: every node that reads sensors or TF runs with `use_sim_time:=true`.
7. TF complete: `ros2 run tf2_ros tf2_echo <fixed frame> <frame of the data>`.

What healthy and broken look like:

- `ros2 topic info -v /scan` healthy: one publisher `BEST_EFFORT`, each subscription `BEST_EFFORT`. Broken: a `RELIABLE`
  subscription (no data, one warning) or `Publisher count: 0`.
- `ros2 topic list -t | grep cmd_vel` healthy: `/cmd_vel [geometry_msgs/msg/Twist]`. Broken: two types on one line (Task 2).
- `/odom_gt` x after a commanded walk: about $vT$ (healthy) or millimetres (the command never arrived).

Units and conventions that cause silent failures: `/cmd_vel` is m/s and rad/s, and CHAMP clips at 0.3 m/s and 0.5 rad/s, so a
command of 1.0 rad/s turns at 0.5 rad/s; stamps are seconds plus nanoseconds, and a stamp of zero means "use
the latest" for TF, which is why `go_to_goal.py` publishes its initial pose with stamp zero.

## Exercise

A learner reports: "RViz shows the map and the costmap, the planner draws a path, but the LaserScan display is empty and the robot
walks fine." Which row applies, and which two commands confirm it?

Answer: the Best Effort row. The scan reaches Nav2 (the costmap updates, the robot avoids obstacles), so the publisher works and
only RViz's subscription fails to match. `ros2 topic info -v /scan` shows the publisher's Reliability (`BEST_EFFORT`) and RViz's
subscription (`RELIABLE`) side by side; `ros2 topic echo --qos-reliability best_effort /scan` prints messages, which proves the
data is there.

## Go deeper

- [Module 18 · ROS 2 system integration](../modules/m18_ros2/README.md) measures most rows of this table on a MuJoCo bridge:
  [4. QoS: who matches whom](../modules/m18_ros2/README.md#4-qos-who-matches-whom), [9. tf2 lookups and time](../modules/m18_ros2/README.md#9-tf2-lookups-and-time),
  [8. Executors, callback groups and the GIL](../modules/m18_ros2/README.md#8-executors-callback-groups-and-the-gil) (the
  `spin_once` row), and a list of [checks that tell a healthy bridge from a broken one](../modules/m18_ros2/README.md#checks-that-tell-a-healthy-bridge-from-a-broken-one).
- [Module 07 · Low-level control](../modules/m07_control/README.md) for what holds the robot up in the first place: joint PD
  gains chosen from the joint inertia and gravity compensation, the controller that is missing in the "stands limp" row.

## Further reading

- Southampton robot guides, Go2 troubleshooting (QoS, `CYCLONEDDS_URI`, daemon restarts on the real robot): https://robots.ecs.soton.ac.uk/go2/troubleshooting
- Articulated Robotics tutorials, including the common gotchas: https://articulatedrobotics.xyz/tutorials/

Next: [13. Toward the real Go2](13-toward-the-real-go2.md)
