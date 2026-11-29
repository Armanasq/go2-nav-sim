# 10. Mapping and navigation

| | |
|---|---|
| Goal | A map of the arena that you made, saved and reloaded; Nav2 and AMCL running on it with no ground truth in the loop; a list of what Nav2 assumes that a walking robot breaks. |
| Time | 4.5 h: A mapping 2 h, B localise and navigate 2 h, C assumptions 0.5 h. |
| Before you start | [Chapter 9](09-state-estimation.md) done: `estimation.launch.py` publishes `odom` → `base_footprint`. RViz opens `src/go2_nav_sim/rviz/go2.rviz` ([chapter 6](06-import-the-go2.md)). |
| You will learn | how slam_toolbox owns the `map` frame while mapping; Save vs Serialise; why a map display needs Transient Local QoS; how AMCL gets its initial pose; goals from RViz and from a Simple Commander script; how to score a run you did not localise with ground truth; where 2D Nav2 is wrong for a quadruped. |

The stack you started in [chapter 3](03-install-and-first-run.md) navigates on `maps/arena_xfine.yaml`, a 1.25 cm map drawn by a
generator from the world file (`scripts/make_arena.py`). This chapter replaces it with one you build. Part A makes the map, part B navigates on it, part C lists the assumptions under both.

![ROS 2 graph of the navigation stack: nodes, topics and actions from Gazebo through Nav2 to CHAMP](img/c09-ch10-nav-graph.png)
*Nodes and the topics, transforms and actions between them, from `launch/nav.launch.py`, `launch/estimation.launch.py` and Humble's Nav2 bringup.*

![TF tree: map, odom, base_footprint, base_link and the sensor frames, with slam_map unconnected](img/c09-ch10-tf-tree.png)
*The TF tree of the full stack and who publishes each edge. In that stack slam_toolbox runs as a passive observer: `config/slam.yaml` puts it in its own `slam_map` frame with `transform_publish_period: 0.0`, so it cannot fight AMCL over `map`. In part A you run it alone and let it own `map`.*

## Part A: Make a map

## Task 1: Map the arena with slam_toolbox

### 1.1 Start the simulator and the estimator, without Nav2

Objective: a walking robot with `odom` → `base_footprint` and `/scan`, and nothing that publishes `map`.

```bash
source env.sh
ros2 launch go2_nav_sim sim.launch.py > logs/sim.log 2>&1 &
ros2 launch go2_nav_sim estimation.launch.py > logs/est.log 2>&1 &
sleep 20; grep -m1 " pose=" logs/est.log
```

```
[lidar_odom.py-2] [INFO] [...] [lidar_odom]: #50 pose=(0.01,-0.00,0deg) matches=280 rms=0.013 map=280 fails=0 gyro_bias=+0.00000
```

Check: `ros2 run tf2_ros tf2_echo odom base_footprint` prints a transform, and `ros2 run tf2_ros tf2_echo map odom` waits with
`frame does not exist`. Do not use `scripts/up.sh` here: it also starts AMCL, which would publish `map`.

### 1.2 Start slam_toolbox so it owns the map frame

Objective: slam_toolbox in mapping mode, publishing `/map` and `map` → `odom`.

The repository's `config/slam.yaml` is written for the passive mapper. Two overrides on the command line turn it into the mapper
that owns `map`:

```bash
ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
  --params-file $(ros2 pkg prefix go2_nav_sim)/share/go2_nav_sim/config/slam.yaml \
  -p map_frame:=map -p transform_publish_period:=0.05 -p use_sim_time:=true
```

```
[INFO] [...] [slam_toolbox]: Node using stack size 40000000
[INFO] [...] [slam_toolbox]: Using solver plugin solver_plugins::CeresSolver
[INFO] [...] [slam_toolbox]: CeresSolver: Using SCHUR_JACOBI preconditioner.
[WARN] [...] [slam_toolbox]: minimum laser range setting (0.0 m) exceeds the capabilities of the used Lidar (0.4 m)
Registering sensor: [Custom Described Lidar]
```

The warning is harmless: slam_toolbox clamps the range to the scan's own minimum.

Check, in a second terminal:

```bash
ros2 run tf2_ros tf2_echo map base_footprint
```

```
At time 76.459000000
- Translation: [0.151, -0.124, 0.000]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.043, 0.999]
```

The `map` frame starts where `odom` started, which is where the robot stood when the estimator came up. Remember this for part B.

### 1.3 Drive the robot through the arena

Objective: cover every wall and obstacle once, and return to the start so slam_toolbox can close the loop.

```bash
rviz2 -d src/go2_nav_sim/rviz/go2.rviz --ros-args -p use_sim_time:=true &
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.25 -p turn:=0.5
```

```
Moving around:
   u    i    o
   j    k    l
   m    ,    .
...
currently:	speed 0.25	turn 0.50 
```

The default speeds (0.5 m/s, 1.0 rad/s) are above CHAMP's limits (0.3 m/s, 0.5 rad/s), so CHAMP would clip them;
[chapter 7](07-make-it-walk.md) measures this. The two parameters start teleop at 0.25 m/s and 0.5 rad/s, which keeps the scans
sharp; set them on the command line, because the `x` key lowers the speed only by 10 % per press. A route that covers this arena: east
along the south wall, north along the east wall, west between the tall box and the blue pillar, west past the orange pillar, a loop
through the north-west corner, then south along the west wall back to the start.

For this page I drove that route with a short waypoint script on `/odom_gt` instead of the keyboard, so the run can be repeated:
11 waypoints, 43.6 m of path, about 6 min of wall-clock time at a real-time factor of 0.65 to 0.71 (`gz stats`). In RViz, set
**Views → Type** to TopDownOrtho to see the whole map.

![RViz top-down view during mapping: walls, boxes and pillars appear in the map as the robot passes them](img/c10-mapping-rviz.png)
*After about a third of the route (RViz, `go2.rviz` switched to a top-down view, cropped to the central part of the arena, east and west walls out of frame): walls and obstacles seen so far, with the scan in red on their edges. Obstacle interiors stay unknown (dark grey).*

Check: the walls in RViz are single thin lines. A wall drawn twice, a few degrees apart, means the scan matching failed somewhere;
drive back over that area or restart.

Common mistakes: stopping the teleop terminal does not stop the robot. CHAMP keeps walking on the last `/cmd_vel`, so press `k`
(stop) before you close it.

### 1.4 Save the map with map_saver_cli

Objective: a `.pgm` image and a `.yaml` file that map_server and AMCL can load.

```bash
mkdir -p ~/go2_maps
ros2 run nav2_map_server map_saver_cli -f ~/go2_maps/my_arena --ros-args -p use_sim_time:=true
cat ~/go2_maps/my_arena.yaml
```

```
[INFO] [...] [map_saver]: Saving map from 'map' topic to '/home/you/go2_maps/my_arena' file
[WARN] [...] [map_saver]: Free threshold unspecified. Setting it to default value: 0.250000
[WARN] [...] [map_saver]: Occupied threshold unspecified. Setting it to default value: 0.650000
[WARN] [...] [map_io]: Image format unspecified. Setting it to: pgm
[INFO] [...] [map_io]: Received a 246 X 208 map @ 0.05 m/pix
[INFO] [...] [map_io]: Map saved
[INFO] [...] [map_saver]: Map saved successfully
image: my_arena.pgm
mode: trinary
resolution: 0.05
origin: [-1.52, -1.93, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

Check: `origin` x is about −1.5 to −1.6 and y about −1.5 to −2.0. The robot started 1.5 m from the west wall and 1.5 m from the
south wall, and the image starts a little outside the walls. y varies with the robot's heading when the estimator came up: the map
is turned by that angle, and a turned rectangle has a larger bounding box. A second run, turned by almost nothing, gave origin
(−1.58, −1.53) and a 240 × 202 map; the 2.54° turn of the run above gave (−1.52, −1.93) and 246 × 208.

### 1.5 Serialise the pose graph and compare it with Save

Objective: keep what slam_toolbox needs to continue this map later, and know which file is for what.

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$HOME/go2_maps/my_arena'}"
ls -la ~/go2_maps
```

```
response:
slam_toolbox.srv.SerializePoseGraph_Response(result=0)

-rw-rw-r-- 1 you you  6426714 Nov 28 09:53 my_arena.data
-rw-rw-r-- 1 you you    51183 Nov 28 09:53 my_arena.pgm
-rw-rw-r-- 1 you you 17938888 Nov 28 09:53 my_arena.posegraph
-rw-rw-r-- 1 you you      126 Nov 28 09:53 my_arena.yaml
```

| | Save (`map_saver_cli`, or **Save Map** in the slam_toolbox RViz panel) | Serialise (`serialize_map`, or **Serialize Map**) |
|---|---|---|
| Files | `.pgm` + `.yaml`, 51 KB here | `.posegraph` + `.data`, 24 MB here |
| Contains | the occupancy grid only | every scan and the pose graph |
| Read by | map_server, AMCL, Nav2 | slam_toolbox (`deserialize_map`, or `map_file_name` at start-up) |
| Use it to | navigate on the map (part B) | continue mapping, or localise with slam_toolbox instead of AMCL |

Check: `result=0` and both pairs of files exist. A grid cannot be turned back into a pose graph, so serialise before you stop
slam_toolbox if you might extend the map.

To score the map, I compared its occupied cells with the generator's `maps/arena.pgm` using the rigid point-to-line fit from
`registration.py`. The fit moves the map by 0.246 m and 2.54°; after the fit the median distance from an occupied cell to the true
outline is 2.9 cm and the 95th percentile 7.6 cm. The 0.246 m and 2.54° are where the robot stood when mapping began, not mapping
error. The passive mapper of the full stack gives a similar result:

![The passive /slam/map of run w2 drawn under the true obstacle outlines](img/c09-ch10-slam-map.png)
*The final `/slam/map` of run w2 against the true outlines: a rigid point-to-line fit of its occupied cells (`registration.py`, full SE(2)) moves it by 0.135 m and 1.5°.*

## Task 2: Reload the map in RViz

### 2.1 Serve the map with map_server

Objective: the saved map back on `/map`, with slam_toolbox stopped.

Stop slam_toolbox with Ctrl+C in its terminal, then:

```bash
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=$HOME/go2_maps/my_arena.yaml -p use_sim_time:=true &
ros2 run nav2_util lifecycle_bringup map_server
ros2 topic info -v /map | grep -E "Reliability|Durability"
```

```
  Reliability: RELIABLE
  Durability: TRANSIENT_LOCAL
```

map_server is a lifecycle node: until `lifecycle_bringup` configures and activates it, it publishes nothing.

Check: `ros2 topic info -v /map` shows `RELIABLE` and `TRANSIENT_LOCAL`, as above.

### 2.2 See why the Map display needs Transient Local

Objective: understand why a map that is published once can be invisible.

map_server publishes the map once, when it activates. A Transient Local publisher keeps that message and hands it to subscribers
that join later, but only if they also ask for Transient Local. A Volatile subscriber gets only messages published after it joined,
so it gets nothing.

```bash
timeout 8 ros2 topic echo --once --qos-durability volatile /map --field info
timeout 8 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /map --field info
```

The first command prints nothing for 8 s. The second prints at once:

```
map_load_time:
  sec: 273
  nanosec: 900000000
resolution: 0.05000000074505806
width: 246
height: 208
origin:
  position:
    x: -1.52
    y: -1.93
```

![RViz with two Map displays on /map: the Transient Local one shows the saved map and reports Status Ok, the Volatile one shows a warning and nothing](img/c10-reloaded-map.png)
*The reloaded map in RViz. Same topic, two displays: Transient Local draws it, Volatile warns and draws nothing. Global Status is red because nothing publishes `map` → `odom` in this step (the simulator and estimator from 1.1 still publish `odom` → `base_footprint`), so the fixed frame `map` has no transform to the robot. The map is turned by about 2.5°: its frame is the robot's heading when mapping began.*

Check: in RViz, the Map display's **Topic → Durability Policy** is Transient Local and the map appears. Every Map display in
`go2.rviz` is already set this way.

## Part B: Localise and navigate without ground truth

Part B navigates on the finished map from part A, not on a map still being built. The runs of parts A and B shown here were
made before the stack's last changes, with CHAMP's constant trunk transform (`base_tf:=champ`), the EKF heading from the gyro
alone (`ekf_yaw:=imu`) and Humble's stock AMCL motion noise; the commands are the same on the current stack, and the full stack
on its own map now localises to 4.2 to 5.3 cm AMCL RMSE (README). I did not rerun parts A and B on the current defaults. I tried planning while mapping: Nav2 rejects a
goal outside the current global costmap ("goal is off the global costmap"), and from the start corner the obstacles hide most of
the arena, so B is not in the map yet. A rolling-window global costmap accepted the goal but did not give a usable plan. Mapping
while navigating needs either goals inside the known area or an exploration strategy that picks frontier goals, which this
repository does not include.

## Task 3: Localise on your own map

### 3.1 Start Nav2 and AMCL on your map

Objective: AMCL, the costmaps and the planners running on `my_arena.yaml`.

Stop everything from part A, including map_server and the simulator and estimator still running from 1.1:

```bash
bash scripts/stop.sh
```

`stop.sh` also closes RViz; start it again as in 1.3 when you reach 3.2. Then start the simulator and estimator as in 1.1, so the
robot stands at the start again. Starting a second `sim.launch.py` while
the first still holds the Gazebo port fails with `gzserver` exit code 255 ([chapter 12](12-troubleshooting.md)). Then:

```bash
ros2 launch go2_nav_sim nav.launch.py map:=$HOME/go2_maps/my_arena.yaml mapper:=false > logs/nav.log 2>&1 &
sleep 15; grep -c "Managed nodes are active" logs/nav.log
```

```
2
```

`mapper:=false` leaves out the passive slam_toolbox; it has nothing to add on a map you already have.

Check: 2 means both lifecycle managers (localisation and navigation) are active. It took 7 s here; a later rerun of this
stop, restart and launch sequence (on `maps/arena.yaml`, the default then) gave 2 within 5 s.

### 3.2 Give AMCL its initial pose with 2D Pose Estimate

Objective: AMCL's `map` → `odom` agrees with where the robot really is.

AMCL starts from the pose in `config/nav2_params.yaml`, (−4.5, −3.5). That is marker A in the arena's frame, but your map's origin is
where mapping began, so AMCL puts the robot 5.7 m from the start and outside your map. The planner log says so:

```
[planner_server-6] [WARN] [...] [nav2_costmap_2d]: Robot is out of bounds of the costmap!
[planner_server-6] [WARN] [...] [global_costmap.global_costmap]: Sensor origin at (-4.41, -3.58) is out of map bounds (-1.52, -1.93) to (10.76, 8.45). The costmap cannot raytrace for it.
```

In RViz (`go2.rviz`, Fixed Frame `map`), pick **2D Pose Estimate**, click where the robot is and drag in the direction it faces.
Match the red scan to the walls by eye. The tool publishes a `geometry_msgs/PoseWithCovarianceStamped` on `/initialpose`. The same
message from the command line, for a robot at the map origin facing +x:

```bash
ros2 topic pub -t 3 -w 0 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.0685]}}"
grep "Setting pose" logs/nav.log | tail -1
```

```
[amcl-2] [INFO] [...] [amcl]: Setting pose (16.795000): 0.000 0.000 0.000
```

AMCL also logs `Failed to transform initial pose in time (Lookup would require extrapolation into the future...)`. It does so even
for a zero stamp, and it still applies the pose: `/amcl_pose` came back at (0.02, 0.05). The warning means AMCL could not move the
pose forward by the odometry between the stamp and now, which does not matter while the robot stands.

Then clear both costmaps. Before the initial pose, every scan was marked at the wrong pose, and those marks stay until a later scan
clears them:

```bash
ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap "{}"
ros2 service call /local_costmap/clear_entirely_local_costmap nav2_msgs/srv/ClearEntireCostmap "{}"
```

In runs 1 and 2 below, which skipped this step, the global costmap ended with lethal cells near the start where your map is free.
Their shape matches the tall box shifted by (−4.5, −3.5), which is what the scan shows from the wrong pose (my reading; I did not
watch them appear).

![Two RViz top-down views of the learner map: left, AMCL at the default pose outside the map with the scan scattered; right, after 2D Pose Estimate, the scan on the walls and a plan to the goal](img/c10-initial-pose.png)
*Left: AMCL at the pose from `nav2_params.yaml`, outside the map; the scan (red) lands outside the walls and the costmaps mark it. Right: after the initial pose, on the way to the goal, in a run without clearing; the magenta band at the left wall is still there from before.*

Check: the red scan lies on the map's walls, and `ros2 topic echo --once /amcl_pose --field pose.pose.position` prints x and y
within about 0.1 m of where you clicked.

### 3.3 The ground-truth shortcut (optional)

Objective: know what `go_to_goal.py` does in the full stack, and why you did not use it here.

`go_to_goal.py` reads the simulator pose and publishes it to `/initialpose`. The robot settles up to 0.6 m from the marker after
spawning, and an AMCL started at the nominal position produces a scan that does not match the map. The costmap then fills with long
streaks, because every scan is projected with a wrong `map` to `odom` transform, and the planner finds no path. The script repeats
the message until `/amcl_pose` agrees with the true pose. The params still set a nominal initial pose, because without one AMCL
publishes no `map` frame and Nav2's costmaps never finish starting.

![Sequence diagram: an initial pose stamped now is dropped by AMCL; one stamped zero is accepted and repeated until /amcl_pose agrees](img/c09-ch10-initialpose.png)
*The TF timing race behind "Failed to transform initial pose in time", and the zero-stamp repeat in `go_to_goal.py`.*

The shortcut only works on the generated arena maps (`maps/arena_xfine.yaml`, the default, and the coarser `arena_fine.yaml` and
`arena.yaml`), whose frame is the simulator's world frame. On your map the true pose would first have to be moved into the map
frame, and on a real robot there is no true pose at all.

Check: you can say why `go_to_goal.py` works only on the generated arena maps.

## Task 4: Navigate to goals

### 4.1 Send a goal from RViz

Objective: one goal across the arena, planned and walked on your map.

Marker B is a patch on the floor (`src/go2_nav_sim/worlds/arena.world`), so neither the scan nor your map shows it; compute where it is on your
map. In the arena's frame B − A = (8.5, 6.5) m (A at (−4.5, −3.5), B at (4.0, 3.0)), and your map is turned by the angle α at which
the arena's walls appear in it. To measure α, add **Publish Point** to the RViz toolbar (the + button; `go2.rviz` does not include
it) and click twice on the south wall, west point first, with `ros2 topic echo /clicked_point` running; α = atan2(y2 − y1, x2 − x1).
I did not measure α this way; mine comes from the fit in 1.5. B on your map is then about

(8.5 cos α − 6.5 sin α, 8.5 sin α + 6.5 cos α)

On my map α was −2.54°, which gives (8.78, 6.12), used below as (8.8, 6.1). On a map turned by almost nothing B is
about (8.5, 6.5); a goal of (8.8, 6.1) sent there succeeded but ended 0.50 m from B by ground truth. The formula leaves out where
the robot settled after spawning (0.246 m from A in my run), so expect up to that much more.

In RViz pick **2D Goal Pose**, click your B and drag north-east. The tool publishes a `geometry_msgs/PoseStamped` on `/goal_pose`,
which `bt_navigator` turns into a NavigateToPose action. The same from the command line, with my map's B (put yours in its place):

```bash
ros2 topic pub -t 1 -w 1 /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 8.8, y: 6.1}, orientation: {z: 0.383, w: 0.924}}}"
grep -E "Begin navigating|Goal succeeded|Goal failed" logs/nav.log
```

```
[bt_navigator-8] [INFO] [...] [bt_navigator]: Begin navigating from current location (0.02, 0.05) to (8.80, 6.10)
[bt_navigator-8] [INFO] [...] [bt_navigator]: Goal succeeded
```

Check: `Goal succeeded`, and in RViz the robot stands at the goal with the scan on the walls.

I ran 3.1 to 4.2 three times from a fresh start. AMCL error is AMCL's pose against ground truth, both in the learner map's frame; I
moved ground truth into that frame with the 0.246 m / 2.54° fit from 1.5, which is good to about 3 cm. Ground truth was read only to
score the run.

| Run | Goal B result | Wall time | AMCL error RMSE / max | True distance to B at the end |
|---|---|---|---|---|
| 1 | succeeded | 93 s | 0.282 / 0.616 m | 0.25 m |
| 2 | succeeded | 95 s | 0.081 / 0.156 m | 0.22 m |
| 3 | succeeded | 57 s | 0.154 / 0.270 m | 0.17 m |

Runs 1 and 2 did not clear the costmaps; run 3 did. On `maps/arena.yaml` the stack of that time gave 8.3 to 18.7 cm AMCL RMSE
(runs w1 to w3, `results/run_w*.json`), so runs 2 and 3 on the learner map were in the same range. The current defaults give 4.2
to 5.3 cm on `maps/arena_xfine.yaml` (`docs/runs/`); I did not measure them on a learner map.

### 4.2 Send goals from a Simple Commander script

Objective: a script that sends goals one after another and reports each result.

Save as `~/go2_goals.py`:

```python
"""Send goals one after another with Nav2's Simple Commander and print each result."""
import math, time
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator


def pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id, p.header.stamp = 'map', nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


rclpy.init()
nav = BasicNavigator()
nav.waitUntilNav2Active(localizer='map_server')   # not 'amcl': that would publish its own (0, 0, 0) initial pose
for x, y, yaw in [(3.7, 4.4, math.pi), (0.0, 0.0, 0.0)]:
    t0 = time.time()
    nav.goToPose(pose(nav, x, y, yaw))
    while not nav.isTaskComplete():
        rclpy.spin_once(nav, timeout_sec=0.5)
    print(f'goal ({x}, {y}): {nav.getResult().name} in {time.time() - t0:.0f} s', flush=True)
nav.destroy_node()
rclpy.shutdown()
```

`waitUntilNav2Active()` with its default `localizer='amcl'` publishes the navigator's own initial pose, (0, 0, 0) unless you
called `setInitialPose()`, until AMCL answers. After 3.2 that would throw away the pose you set; with the robot at B it would
teleport AMCL about 11 m. Naming another lifecycle node skips that step.

```bash
python3 ~/go2_goals.py
```

Output of run 2, with the robot at B:

```
[INFO] [...] [basic_navigator]: Nav2 is ready for use!
[INFO] [...] [basic_navigator]: Navigating to goal: 3.7 4.4...
goal (3.7, 4.4): SUCCEEDED in 74 s
[INFO] [...] [basic_navigator]: Navigating to goal: 0.0 0.0...
goal (0.0, 0.0): FAILED in 178 s
```

Check: one line per goal. The first goal succeeded in all three runs (52, 74 and 72 s).

The second goal, back to the start, failed in all three runs (232, 178 and 124 s). The pattern was the same each time: the robot
came within 0.11 to 0.22 m of the start (true distance) with AMCL error under 0.45 m, then failed to make progress (`controller_server: Failed to make
progress`), and during the spin and back-up recoveries AMCL jumped 5 m to about (2.3, 4.5) on the map. From there the costmap marks
the corner the robot is really looking at in the middle of the map, and no plan exists.

![RViz top-down view after the failure: the scan of the start corner drawn in the middle of the map, and the costmap marking it](img/c10-amcl-lost.png)
*After the second goal failed (run 3): AMCL places the robot at (2.3, 4.5); the two red walls are the start corner seen from the wrong pose, and the costmap has inflated them into the open space.*

I did not find the cause. Things I checked: the map at the start is free (cost 0 at (0, 0)), and clearing the costmaps after the
initial pose (run 3) did not change the result. In run 1 the robot also stood at B for 2.5 min before the script started;
AMCL error grew to 1.9 m while it stood and recovered once it walked. The gyro is the likely contributor there (my inference): the
lidar odometry's heading rose from 43° to 49° in 29 s (0.0036 rad/s) while the true heading did not change, and AMCL has to remove
that drift. The standing gyro bias changes between runs: 10 s measurements of the mean yaw rate on `/imu/data` gave 0.0047, 0.0036
and −0.0008 rad/s (5.1). A real robot can lose localisation the same way, so keep the
check from 3.2 running: watch the scan against the map, and when it no longer lies on the walls, stop the robot. I did not test
whether a new 2D Pose Estimate recovers this case.

The full stack of run w2 (earlier defaults, `maps/arena.yaml`) ended its mission like this:

<video controls muted playsinline src="../media/c09-ch10-arrival.mp4"></video>

*The last 14 s of run w2 (map and metrics panels): the plan shortens to B and the robot stops 0.21 m from it, inside the 0.25 m goal tolerance.*

Common mistakes: CHAMP keeps walking on the last `cmd_vel` it received. Nav2 publishes a zero command at the goal; if you test with
`ros2 topic pub`, finish with a zero message.

## Part C: What Nav2 assumes on legs

## Task 5: Check each assumption against this robot

### 5.1 Read the table

Objective: know which of Nav2's 2D assumptions this stack breaks, by how much, and where that shows.

| Nav2 assumes | On this Go2 | Consequence | Source |
|---|---|---|---|
| The base moves in a plane and `base_footprint` is on the floor | the trunk rolls by −2° to +3.6° and bobs with the gait; `trunk_tf.py` publishes `base_footprint` → `base_link` from the IMU tilt and the feet, which puts `base_footprint` 1.2 cm under the floor (Gazebo's feet sink 12 mm); CHAMP's own version (`base_tf:=champ`) is a constant 0.426 m, 0.21 m under the floor | heights in `base_footprint` read 1.2 cm high and are levelled; with `base_tf:=champ` they read 0.21 m high and tilt with the trunk (5.2) | chapter 8, Task 1.2; `research/stack-improvements.md` |
| Obstacles cross the scan plane | `/scan` keeps points 0.09 to 0.69 m above `base_footprint`, 0.078 to 0.678 m above the real floor | anything lower or only higher, such as a kerb or a table top, is invisible | `config/scan.yaml` |
| No steps, the floor is flat | a 2D grid has no height; a step is either a wall or nothing | the robot cannot plan over or onto a step it could climb, and does not see a drop | go2-tutorial table (`research/repos.md`) |
| The footprint is a circle | the body is 0.65 × 0.30 m; `robot_radius` 0.33 m is smaller than its 0.358 m circumscribed radius | corners can touch obstacles in a turn (5.3); the Nav2 guide allows `robot_radius` only with holonomic planners such as NavFn | Nav2 footprint and tuning pages (`research/ros2-teaching.md`) |
| Odometry and IMU are smooth | walking, the IMU's vertical acceleration has a standard deviation of 2.905 m/s² against 0.61 to 0.96 standing in place; roll and pitch rates 0.717 and 0.557 rad/s against 0.077 to 0.090 and 0.037 to 0.060 | gait noise enters every filter that uses the IMU; standing, the mean yaw rate ranged from −0.0008 to 0.0047 rad/s between runs, and a bias of that size becomes heading drift (4.2) | `/imu/data`, 10 s each, this chapter |
| The lidar sees what is near the ground | the real Go2's L1 does not resolve obstacles under about 0.3 m (CMU field notes); the simulated lidar has no such limit | a course that passes here can hit low obstacles on the real robot | `autonomy_stack_go2` notes (`research/repos.md`) |

Check: for each row, open the file or rerun the measurement named in the Source column. The IMU row was measured for this
chapter: standard deviations of `linear_acceleration.z` and `angular_velocity` over 10 s of sim time. The standing ranges come
from four measurements in three separate simulator runs (987 to 994 samples each) and vary between runs; the walking values are
from one measurement at 0.25 m/s (980 samples).

### 5.2 The scan plane

Objective: see where the 0.09 m in the table comes from, and what a wrong frame does to it.

```bash
grep -nE "min_height|max_height" src/go2_nav_sim/config/scan.yaml
```

```
17:    min_height: 0.09
18:    max_height: 0.69
```

Points between 0.09 and 0.69 m in `base_footprint` become scan hits; `estimation.launch.py` passes the same pair for the default
`base_tf:=legs` (and 0.30 to 0.90 m for `base_tf:=champ`). With `trunk_tf.py` that frame is gravity-aligned and lies 1.2 cm
under the floor ([chapter 8](08-robot-and-sensors.md), Task 1.2), so the band is 0.078 to 0.678 m above the floor at every
range, and the floor is kept out with 7.8 cm to spare.

Where the margin goes. A point at horizontal distance $d$ that TF places with a tilt error $\delta$ lands $d\tan\delta$ off in
height (chapter 5, task 1.5). The band keeps the floor out as long as

$$
d \tan\delta < 0.078\ \mathrm{m} \quad\Longleftrightarrow\quad d < \frac{0.078}{\tan\delta}.
$$

With Gazebo's noise-free IMU attitude the tilt error is about 0.1° (`trunk_eval.py`, roll and pitch RMSE 0.07 to 0.11° over
three missions, `docs/runs/`), so the floor stays out to $0.078/\tan 0.1° = 45$ m, beyond the 15 m `range_max`. In the three
missions 78.6 to 78.8 % of the scan points landed on the mapped walls (`scan_on_map_pct`). Without the tilt, as with
`base_tf:=champ`, the error is the trunk's whole roll or pitch: 3.6° uses the margin up by $0.078/\tan 3.6° = 1.2$ m, so floor
returns appear wherever the trunk rocks, and ray tracing has to clear them again. On a real Go2 the attitude comes from a
filter; at 1° of error the margin is gone at $0.078/\tan 1° = 4.5$ m.

The frame matters more than the numbers. The first version of this stack used `min_height: 0.12` in CHAMP's `base_footprint`,
which was 0.21 m under the floor: −0.09 m in real height. Every floor return became an obstacle and the global costmap filled
with a smeared wall before the robot had moved. The same thing happens today if `sim.launch.py` and `estimation.launch.py` get
different `base_tf` values: with `sim.launch.py base_tf:=champ` and the default band, 866 of the 901 beams of `/scan` read
under 1.5 m, the floor ring at 1.18 m, and `lidar_odom.py` warns at start-up
([chapter 1](01-legged-robot-foundations.md#42-measure-base_footprint-to-base_link), Common mistakes). Every obstacle in this
arena is at least 0.45 m tall, so the 0.678 m top of the band sees all of them.

![Side view of the 16 lidar beams, floor returns, the scan band and the first threshold below the floor](img/c09-ch10-height-band.png)
*The 16 beams (±15°, `urdf/sensors.xacro`) from 0.316 m above the floor: the lowest reaches the floor 1.18 m out. The default band sits 0.078 m above the floor; the first version's 0.12 m threshold in CHAMP's frame sat below the floor, and every red floor return counted as an obstacle.*

Check: in RViz, with LidarPoints and LaserScan both on, the floor rings of the cloud have no red scan points on them near the
robot.

### 5.3 The footprint and tight gaps

Objective: see what the circular footprint and the inflation do to a narrow gap.

```bash
grep -nE "robot_radius|inflation_radius|cost_scaling_factor" src/go2_nav_sim/config/nav2_params.yaml
```

```
165:      robot_radius: 0.33
171:        cost_scaling_factor: 4.0
172:        inflation_radius: 0.75
199:      robot_radius: 0.33
225:        cost_scaling_factor: 4.0
226:        inflation_radius: 0.75
```

`config/nav2_params.yaml` is generated by `src/go2_nav_sim/scripts/make_nav2_params.py` from Humble's stock `nav2_params.yaml`
plus the changes listed in that script. The main ones:

| Parameter | Value | Reason |
|---|---|---|
| Controller | Regulated Pure Pursuit, 0.25 m/s, rotate to heading | smooth, forward-only, and it rotates in place at the start and at the goal |
| Footprint | circle, radius 0.33 m | a compromise: slightly smaller than the 0.358 m circumscribed radius of a 0.65 × 0.30 m body |
| Inflation | radius 0.75 m, cost scaling 4.0 | pushes plans away from tight gaps |
| Planner | NavFn with A* | |
| Velocity smoother | 0.3 m/s, 0.5 rad/s, acceleration 0.5 m/s², deceleration 0.8 m/s² | CHAMP's gait limits are 0.3 and 0.5 |

![Top view of the Go2 with the 0.65 by 0.30 m body, the 0.358 m circumscribed circle and the 0.33 m footprint circle](img/c09-ch10-footprint.png)
*The footprint compromise drawn over a top view of the MuJoCo Go2: the 0.33 m circle cuts the body's corners, which lie on the 0.358 m circle.*

The first world had a 0.85 m gap between two obstacles, wider than the robot (0.3 m) and than the footprint circle (0.66 m). The
planner routed through it, the robot ended inside the inflated zone, and the planner then reported no path. Every cell of the gap
carries inflation cost: Nav2's formula 252 · exp(−4.0 · (0.425 − 0.33)) gives about 172 at its centre, high but not lethal.
`test_arena.py` now requires every gap between two obstacles to be wider than 0.66 m; the narrowest in the current arena is 0.86 m,
between the corners of the two boxes at (1.0, 0.0) and (2.5, −2.5). For a real environment, use a polygon footprint and tune
inflation instead. Project P12 ([`projects/p12_tune-nav2`](../projects/p12_tune-nav2/README.md)) measures those settings
(inflation radius, cost scaling and a rectangular footprint), three runs per setting.

![Inflation cost against distance with the stack's parameters, and the cost profile across a 0.85 m and a 2 m gap](img/c09-ch10-inflation.png)
*Nav2's inflation cost with `robot_radius` 0.33 m, `inflation_radius` 0.75 m and `cost_scaling_factor` 4.0: across a 0.85 m gap nothing drops below 172, while a 2 m gap has a zero-cost lane.*

![Global costmap computed from arena.pgm with the run w2 plan, the walked path and the 0.86 m gap](img/c09-ch10-costmap.png)
*The global costmap recomputed from `maps/arena.pgm` with the same formula; red is the 253 contour the robot centre may not cross. The first plan of run w2 stays clear of the 0.86 m gap.*

Check: the two `robot_radius` lines (global and local costmap) agree. If they differ, the planner and the controller disagree
about where the robot fits.

## Derivations behind the map and the plan

Four pieces of arithmetic sit under parts A to C: how a saved pixel becomes free, occupied or unknown; where a goal lands on a
turned map; what the footprint and the inflation cost; and how densely one scan covers the grid. The scan band is derived in
5.2.

### From a pgm pixel to free, occupied and unknown

map_server with `negate: 0` reads a pixel value $x$ as an occupancy probability and thresholds it:

$$
p = \frac{255 - x}{255},
\qquad
\text{cell} =
\begin{cases}
100 \ (\text{occupied}) & p > p_{\mathrm{occ}},\\
0 \ (\text{free}) & p < p_{\mathrm{free}},\\
-1 \ (\text{unknown}) & \text{otherwise.}
\end{cases}
$$

`map_saver_cli` in trinary mode writes 0 for occupied, 254 for free and 205 for unknown. 0 gives $p = 1$ and 254 gives
$p = 0.004$, both clear. 205 gives $p = 50/255 = 0.196$, and the saver's default $p_{\mathrm{free}} = 0.25$ (the warning in
Task 1.4) is above it, so unknown pixels come back as free. I loaded `projects/p07_build-a-map/maps/arena_slam.pgm`, a
slam_toolbox map saved this way (42,248 pixels at 254, 3,236 at 205, 2,516 at 0), with map_server in its own ROS domain, and
counted the cells of `/map`:

| `free_thresh` in the yaml | unknown (−1) | free (0) | occupied (100) |
|---|---|---|---|
| 0.25, as saved | 0 | 45,484 | 2,516 |
| 0.196 | 3,236 | 42,248 | 2,516 |

With the yaml as saved, every cell the lidar never saw, such as obstacle interiors and the ground outside the walls, loads as
known free. Nothing in parts A and B depends on this, because the walls close the arena and the planner never needs to tell
unseen from free. A frontier explorer or anything that treats unknown space differently does: save with
`map_saver_cli -f ~/go2_maps/my_arena --free 0.196` (or edit `free_thresh` in the yaml). 205 is $p = 0.19608$, just above
0.196, so it stays unknown.

### A goal on a turned map

Your map's frame is the arena's frame turned by $\alpha$ and moved by the start offset. A displacement measured in the arena,
$\Delta\mathbf x_a$, appears on your map turned by the same angle:

$$
\Delta\mathbf x_m = R(\alpha)\,\Delta\mathbf x_a
= \begin{bmatrix}\cos\alpha & -\sin\alpha\\ \sin\alpha & \cos\alpha\end{bmatrix}
  \begin{bmatrix}8.5\\ 6.5\end{bmatrix},
$$

which is the formula of Task 4.1, (8.78, 6.12) for $\alpha = -2.54°$. Differentiating in $\alpha$ gives the sensitivity: an error
$\delta\alpha$ moves B by $\lVert\Delta\mathbf x_a\rVert\,\delta\alpha = 10.7\ \mathrm{m}\cdot\delta\alpha$, so 1° of error in
$\alpha$ is 0.19 m at B, most of the 0.25 m goal tolerance. Measure $\alpha$ on a long wall, not a short one.

### The footprint and the inflation cost

The 0.65 × 0.30 m body has its corners at the circumscribed radius and its sides at the inscribed one:

$$
r_c = \sqrt{0.325^2 + 0.15^2} = 0.358\ \mathrm{m}, \qquad r_i = 0.15\ \mathrm{m}.
$$

With a circular `robot_radius` Nav2 uses one radius $r = 0.33$ m for both. The inflation layer then gives a cell at distance
$d$ from the nearest obstacle cell the cost

$$
c(d) =
\begin{cases}
254 & d = 0,\\
253 & 0 < d \le r,\\
252\,e^{-k(d - r)} & r < d \le R,\\
0 & d > R,
\end{cases}
\qquad k = 4.0\ \mathrm{m^{-1}},\quad R = 0.75\ \mathrm{m}.
$$

The cost falls by a factor $e$ every $1/k = 0.25$ m. At the centre of a 0.85 m gap, $d = 0.425$ m and
$c = 252\,e^{-4.0\cdot 0.095} = 172$; the cost halves at $d = r + \ln 2/k = 0.50$ m; just inside $R$ it is still 47 and then
drops to 0. A lane of zero cost therefore needs a gap wider than $2R = 1.5$ m, which is why the 2 m gap of the inflation figure
has one and the 0.86 m gap of the arena does not. The circle cuts the body's corners by $0.358 - 0.33 = 0.028$ m: a robot whose
centre is 0.34 m from a wall is legal for the costmap, and a turn in place there sweeps a corner 1.8 cm into the wall.

### How densely one scan covers the grid

`/scan` has 901 beams $\Delta\varphi = 0.00698$ rad apart. Neighbouring beams at range $r$ land $r\,\Delta\varphi$ apart,
which equals one 5 cm cell at

$$
r^\star = \frac{0.05}{0.00698} = 7.16\ \mathrm{m}.
$$

Closer than that, one scan draws a wall as a continuous line of cells. Farther away, neighbouring beams skip cells (7.9 cm apart
at 11.32 m, the farthest return at A in my run of chapter 8), and a far wall fills in only from several scans at different
poses. That is one reason to drive the route of Task 1.3 along every wall instead of mapping the room from its centre.

## Pitfalls and checks

Sign and frame conventions:

- `origin` in the map yaml is the position of the lower-left pixel's corner, and map y grows upwards while image rows grow
  downwards. Code that reads the `.pgm` as an array must flip the rows: array row $i$ of an image $H$ rows high is at
  $y = y_0 + (H - 1 - i + 0.5)\cdot\mathrm{res}$. Module 14 checks its own reader cell by cell against the generator.
- slam_toolbox's `map` is turned by the robot's heading when mapping began (the Exercise), and `/initialpose` is in the frame
  of the map you loaded, not the arena's.
- A planar yaw $\psi$ is the quaternion $(0, 0, \sin\frac{\psi}{2}, \cos\frac{\psi}{2})$: the goal of Task 4.1 faces 45° with
  $z = 0.383$, $w = 0.924$.

Units:

- The covariance of `/initialpose` holds variances: 0.25 m² is a standard deviation of 0.5 m, 0.0685 rad² one of 0.26 rad (15°).
- `resolution` is metres per cell; `inflation_radius` and `robot_radius` are metres; `cost_scaling_factor` is per metre.

What healthy and broken look like:

- Map: thin single walls and a closed outline. Two copies of a wall a few degrees apart mean scan matching failed; a ring or a
  smear around the start means floor returns reached `/scan` (5.2).
- Costmap: an inflation band along the walls and free lanes between obstacles. Long straight streaks mean a wrong `map` to
  `odom`; lethal cells in open space near the start mean scans marked before the initial pose (3.2).
- Localisation: the red scan lies on the map's walls. A scan turned or shifted against them means AMCL is off; stop and
  re-localise before the costmap fills with ghosts (4.2).

Quick sanity checks:

- `ros2 topic info -v /map` shows `RELIABLE` and `TRANSIENT_LOCAL`.
- `grep -c "Managed nodes are active" logs/nav.log` prints 2.
- `tf2_echo map odom` answers only while a localiser runs; with slam_toolbox in part A it must be slam_toolbox's.
- The two `robot_radius` lines agree (5.3), and the saved yaml has the `free_thresh` you meant.

How to debug a goal that fails, in this order: the TF chain `map` → `odom` → `base_footprint` (`ros2 run tf2_ros tf2_echo map
base_footprint`); the scan against the map in RViz; the costmap after clearing it, looking for marks that come back; the planner
log ("off the global costmap", "out of bounds"); the controller log ("Failed to make progress").

## Exercise

Your reloaded map in RViz (2.2) is turned by a few degrees against the grid, although the arena's walls are aligned with x and y.
Explain why, and say what this means for the initial pose in 3.2.

Answer: slam_toolbox's `map` frame is the `odom` frame at the moment mapping began, and `odom` starts at the pose where the estimator
came up: wherever the robot had settled after spawning, facing wherever it faced. Here that was 2.54° and 0.246 m away from the
arena's own frame at A (the rigid fit in 1.5). Nothing is wrong with the map. It means the map's (0, 0, 0) is that start pose, so
when the robot is restarted at A, the right initial pose is close to (0, 0, 0) on your map, not the (−4.5, −3.5) in
`nav2_params.yaml`.

## Go deeper

- [Module 13 · Localization and mapping](../modules/m13_slam/README.md) builds 2-D lidar SLAM from first principles on bags w1
  to w3: point-to-line scan matching, keyframes, the pose graph and its Jacobians, loop closure, robust kernels, and the
  [log-odds occupancy grid](../modules/m13_slam/README.md#occupancy-grid-a-log-odds-counter-per-cell) that slam_toolbox's map is
  a version of. It also merges w1 to w3 into one multi-session map and compares it with slam_toolbox's.
- [Module 14 · Motion planning](../modules/m14_planning/README.md) derives the costmap of part C:
  [inscribed and circumscribed radius](../modules/m14_planning/README.md#from-robot-to-point-inscribed-and-circumscribed-radius),
  an exact distance transform, inflation, Dijkstra and A* checked against SciPy, and a DWA local planner with a rectangular
  footprint.
- [Module 12 · Perception](../modules/m12_perception/README.md) builds the map that part C says Nav2 does not have: a 2.5-D
  elevation map with a variance per cell, traversability and terrain labels, from a depth camera.
- [Module 15 · Autonomous navigation](../modules/m15_navigation/README.md) closes the loop in MuJoCo with no ground truth,
  measures [the contract between planner and controller](../modules/m15_navigation/README.md#the-contract-a-unicycle-behind-a-lag)
  that Nav2 takes for granted (a unicycle behind a lag), and turns terrain height into cost for steps.

## Further reading

- Nav2 tuning guide: https://docs.nav2.org/rolling/configuration_and_development/tuning_guide/
- Nav2, navigating while mapping: https://docs.nav2.org/rolling/tutorials/general_tutorials/navigation2_with_slam/navigation2_with_slam/
- Macenski et al., "The Marathon 2: A Navigation System", IROS 2020: https://arxiv.org/abs/2003.00368

Next: [11. Record and visualise](11-record-and-visualise.md)
