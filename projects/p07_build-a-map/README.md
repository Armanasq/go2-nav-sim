# Project 7. Build a map with SLAM

## Goal

Build a map of the arena with slam_toolbox while the Go2 walks through it on its own. You write a launch file that starts the
simulator, the estimation stack and slam_toolbox in mapping mode (slam_toolbox owns the `map` frame; there is no map server and
no AMCL), and a waypoint script that walks the robot along a fixed 45 m route with your project 4 controller. You save the map
with `map_saver_cli`, then score it against the true arena map: align the two, and count how many of the map's occupied cells
lie on a true obstacle outline. On the way you compare steering on slam_toolbox's pose with steering on `/odom`, whose heading
drifts by a different amount in every run: in two of my three `/odom`-steered runs the robot walked into a box, in the third it
reached every waypoint. The saved map, `maps/arena_slam.yaml`, is the map project 8 navigates on.

## What you will learn

- Starting slam_toolbox so that it owns `map` and publishes `map` → `odom`, and starting it only after the robot is up.
- Steering on a pose read from TF (`map` → `base_footprint`) instead of from an `Odometry` topic.
- Why `/odom` is good enough for project 4's few metres and not to be trusted on a 4-minute walk: its heading drifted by 20 to
  43 degrees in my eight runs, a different amount each time, and whether the robot hits a box depends partly on that amount.
- Saving an occupancy grid with `map_saver_cli`, and what is in the `.pgm` and `.yaml` files.
- Aligning a map whose frame starts wherever the robot stood with the world frame, using a rigid point-to-line fit.
- Scoring a map against ground truth: which cell metrics mean something for a 5 cm grid, and what a perfect map would score.

## Before you start

You need [project 1](../p01_first-steps/README.md) (starting the stack, why only a zero twist stops CHAMP),
[project 4](../p04_go-to-pose/README.md) (the polar controller in `polar.py`, which this project imports) and
[project 6](../p06_avoid-obstacles/README.md) (placing a world-frame goal in the estimate's frame with one read of `/odom_gt`;
this project imports `reactive.py` and `arena2d.py` from it). [Chapter 10](../../docs/10-mapping-and-navigation.md) does the
same mapping by hand with the keyboard and RViz; read its part A if you want to watch the map grow in RViz.

Every terminal starts with:

```bash
cd go2-nav-sim
source env.sh
```

Nothing may be running. This project's launch file starts the simulator itself, and the full stack of `scripts/up.sh` would
conflict with it: AMCL also publishes `map` → `odom`, and map_server also publishes `/map`. If `scripts/up.sh` is running, stop
it with `scripts/stop.sh` first.

The arena is defined in `src/go2_nav_sim/scripts/make_arena.py`: walls at x = ±6 and y = ±5, four boxes, two cylinders, marker
A = (-4.5, -3.5), where the robot starts. `/odom_gt` is relative to A, so world = `/odom_gt` + A.

| File | What it is |
|---|---|
| `map.launch.py` | simulator + estimation (scan, lidar odometry, EKF) + slam_toolbox in mapping mode |
| `route.py` | the 11 waypoints and `legs()`, which turns them into turn-then-walk goals. No ROS |
| `explore.py` | the node: walks the route with project 4's `GoToPose`, steering on slam_toolbox's pose, logs every tick to `results/NAME.csv` |
| `mapcmp.py` | loads `.pgm`/`.yaml` maps, finds the visible outline of the true map, aligns, scores. No ROS |
| `analyze.py` | scores a run (map and trajectories) and draws `figures/NAME.png` |
| `test_mapping.py` | 5 unit tests: route clearance, the legs, loading the true map, alignment of a known offset, the trajectory fit |
| `maps/` | my maps: `arena_slam` (run 1, the one for project 8), `run2` to `run5` |
| `results/` | my logs: `arena_slam.csv`, `run2.csv` to `run5.csv`, the three `/odom`-steered runs `fail_odom_steer.csv`, `odom_steer2.csv` and `odom_steer3.csv` (Try this 1), and `analyze_output.txt` |

Name your own runs `my_...` so they do not overwrite mine.

## Steps

### 1. Run the unit tests

```bash
python3 -m pytest -q projects/p07_build-a-map
```

```
.....                                                                    [100%]
5 passed in 0.52s
```

Check: 5 passed. The tests need no simulator.

### 2. Start the mapping stack

```bash
ros2 launch projects/p07_build-a-map/map.launch.py
```

Gazebo prints a few hundred lines. Wait for these (1 to 2 minutes on a busy machine):

```
[bash-9] robot is up
[async_slam_toolbox_node-13] [INFO] [...] [slam_toolbox]: Node using stack size 40000000
[async_slam_toolbox_node-13] [INFO] [...] [slam_toolbox]: Using solver plugin solver_plugins::CeresSolver
[async_slam_toolbox_node-13] [INFO] [...] [slam_toolbox]: CeresSolver: Using SCHUR_JACOBI preconditioner.
[async_slam_toolbox_node-13] [WARN] [...] [slam_toolbox]: minimum laser range setting (0.0 m) exceeds the capabilities of the used Lidar (0.4 m)
[async_slam_toolbox_node-13] Registering sensor: [Custom Described Lidar]
[lidar_odom.py-11] [INFO] [...] [lidar_odom]: #50 pose=(0.01,-0.01,0deg) matches=286 rms=0.016 map=287 fails=0
```

The range warning is harmless: slam_toolbox clamps the range to the scan's own minimum. A few `hold_joints` errors from
`gazebo_ros2_control` earlier in the output are also harmless; they appeared in each of my starts.

Check, in a second terminal:

```bash
ros2 run tf2_ros tf2_echo map base_footprint
```

```
At time 11.838000000
- Translation: [0.013, -0.014, 0.000]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.004, 1.000]
```

The `map` frame exists and the robot is within a few centimetres of its origin: `map` starts where the robot stood when the
estimator came up, which is marker A. Stop `tf2_echo` with Ctrl-C.

### 3. Walk the route

If you want a video of the walk (step 6), start the recorder now, in a third terminal, before the node below. A recorder
started after the walk has nothing to record.

```bash
python3 projects/common/record_cam.py ~/my_map_chase.mp4 --topic /chase/cam/image_raw
```

Use the chase camera, not the spectator camera: in my runs the spectator camera stopped delivering frames part-way through
(If it goes wrong). Leave the recorder running; step 6 stops it.

Then walk the route:

```bash
python3 projects/p07_build-a-map/explore.py --name my_map
```

```
[INFO] [...] [explore]: start at world (-4.47, -3.50); 11 waypoints, 45.2 m
[INFO] [...] [explore]: waypoint 1/11 done at 32 s, true pose (4.47, -3.70)
[INFO] [...] [explore]: waypoint 2/11 done at 64 s, true pose (4.52, 3.80)
[INFO] [...] [explore]: waypoint 3/11 done at 82 s, true pose (2.18, 2.24)
...
[INFO] [...] [explore]: waypoint 10/11 done at 214 s, true pose (-4.45, -2.53)
[INFO] [...] [explore]: waypoint 11/11 done at 226 s, true pose (-4.53, -3.38)
log: .../projects/p07_build-a-map/results/my_map.csv
```

The times are simulated seconds. My five runs took 222 to 246 s. Runs 1 to 3 took 232 to 261 s of wall-clock time at a
real-time factor of 0.88 to 0.98; run 5, on a machine running several other simulators, took 353 s (factor 0.63). The route goes east along the south wall, north along the east wall, west through the gap between the
tall brick box and the blue pillar, round the north-west corner, east between the north brick box and the orange pillar, south
past the tall box, west under the west pallet and back to A, so slam_toolbox sees the start area again at the end.

Check: all 11 waypoints print `done`, none `timeout`, and each true pose is within about 0.3 m of its waypoint in `route.py`
(the largest in my five runs: 0.29 m, waypoint 6 of run 3, (-5.19, 3.78) for (-5.0, 4.0)).

The node exits on its own after waypoint 11 and sends a zero twist. If you stop it early with Ctrl-C, it also sends a zero twist
before it exits.

### 4. Save the map

With the launch file still running:

```bash
ros2 run nav2_map_server map_saver_cli -f projects/p07_build-a-map/maps/my_map --ros-args -p use_sim_time:=true
cat projects/p07_build-a-map/maps/my_map.yaml
```

```
[INFO] [...] [map_saver]: Saving map from 'map' topic to 'projects/p07_build-a-map/maps/my_map' file
[WARN] [...] [map_saver]: Free threshold unspecified. Setting it to default value: 0.250000
[WARN] [...] [map_saver]: Occupied threshold unspecified. Setting it to default value: 0.650000
[WARN] [...] [map_io]: Image format unspecified. Setting it to: pgm
[INFO] [...] [map_io]: Received a 240 X 200 map @ 0.05 m/pix
[INFO] [...] [map_io]: Map saved
[INFO] [...] [map_saver]: Map saved successfully
image: my_map.pgm
mode: trinary
resolution: 0.05
origin: [-1.48, -1.57, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

The three warnings only say that defaults were used. `origin` is the world position of the lower-left pixel in the `map` frame,
and since `map` starts at A, the origin is about 1.5 m west and 1.5 to 2 m south of the robot's start: the west and south walls,
plus the cells slam_toolbox drew just outside them. My five maps: (-1.48, -1.57), (-1.62, -2.02), (-1.58, -2.02),
(-1.53, -1.56), (-1.52, -1.75).

Check: `Map saved successfully`, and `origin` is within about 0.5 m of (-1.5, -1.8).

### 5. Score the map and draw the run

The scoring needs no simulator; you can stop the launch file first (step 7).

```bash
python3 projects/p07_build-a-map/analyze.py --name my_map
```

```
run arena_slam: 226 s simulated, 49.3 m walked (true path), legs ended in timeout: 0
  odom error vs ground truth: position rms 0.048 m, max 0.122 m, end 0.097 m; heading max 37.1 deg, end 18.2 deg; ATE (rigidly aligned) rms 0.043 m
  slam error vs ground truth: position rms 0.142 m, max 0.423 m, end 0.017 m; heading max 8.4 deg, end 2.3 deg; ATE (rigidly aligned) rms 0.099 m
  fit moves the placed map by 0.027 m and +0.09 deg (2516 cells matched, rms 3.8 cm)
             iou_occupied precision_1cell    recall_1cell   cell_accuracy   free_coverage   dist_median_m      dist_p95_m
  placed            0.347           0.911           1.000           0.971           0.971           0.030           0.072
  fitted            0.439           0.982           1.000           0.971           0.971           0.027           0.051
figure: .../projects/p07_build-a-map/figures/arena_slam.png
```

That is my run 1 (`--name arena_slam`). `placed` puts the map where the first logged pose says it is; `fitted` after the rigid
fit. How the code works explains each column.

Check: on the `fitted` row, `precision_1cell` above 0.93 and `recall_1cell` above 0.95, and the fit moves the map by less than
0.15 m and 2 degrees. My five runs gave a fitted precision of 0.954 to 0.982, recall 0.999 to 1.000, a 95th-percentile wall
distance of 0.051 to 0.066 m, and fit moves of 0.027 to 0.104 m and 0.09 to 1.50 degrees (Results). A failed fit scores near 0.1
(Try this 2).

![Left: true path, /odom and slam_toolbox's pose over the arena obstacles. Right: the saved map after the fit, occupied cells black where they lie on a true outline and red where they do not](figures/arena_slam.png)
*Run 1. Left: the three tracks (ground truth grey, `/odom` blue, slam_toolbox's pose violet, dashed), each placed in the world from
its first logged pose. Right: `maps/arena_slam.pgm` after the fit; 98.2 % of its occupied cells are within one cell of a true outline.*

### 6. Stop the recorder and speed up the video

Skip this step if you did not start the recorder in step 3. Press Ctrl-C in the recorder's terminal. It prints the frame count:

```
/home/you/my_map_chase.mp4: 2508 frames
```

The recorder writes 10 frames per simulated second, so 2508 frames is 250.8 s of a 246 s run (run 3; the recorder ran from
before the walk to after it). Check that the frame count, divided by 10, is at least the run's length from step 3. In run 5
it was not: the recording ended after 552 frames, 55 s of a 222 s run, while the camera was still publishing (If it goes
wrong). Sometimes the recorder prints an `RCLError` traceback instead of the frame count; the file is still written (If it
goes wrong). Speed the video up 11 times to about 23 s:

```bash
ffmpeg -y -i ~/my_map_chase.mp4 -vf "setpts=PTS/11,fps=15,scale=640:-2" -an -c:v libx264 -preset slow -crf 27 \
  -pix_fmt yuv420p -movflags +faststart projects/p07_build-a-map/media/my_map_x11.mp4
```

<video controls muted playsinline src="media/mapping_run_chase_x11.mp4"></video>

*Run 3 from the chase camera, 11 times real time (22.8 s, 1.1 MB). The robot turns on the spot at each waypoint and walks
straight between them.*

### 7. Stop

Press Ctrl-C in the launch terminal, then:

```bash
scripts/stop.sh
```

Check: `ros2 topic list` in a new terminal shows only `/parameter_events` and `/rosout`.

## How the code works

### Starting slam_toolbox as the owner of `map`

`config/slam.yaml` is written for the passive mapper that `nav.launch.py` runs next to AMCL: it builds its map in a frame called
`slam_map` and publishes no TF. Two overrides in `map.launch.py` make it the mapper that owns `map`:

```python
slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
            parameters=[os.path.join(me, 'config', 'slam.yaml'),
                        {'map_frame': 'map', 'transform_publish_period': 0.05, 'use_sim_time': True}])
```

A dictionary listed after a YAML file overrides the file's values. `transform_publish_period: 0.05` makes slam_toolbox publish
`map` → `odom` at 20 Hz; with 0.0 it publishes none.

The estimation stack needs the robot's sensors: the lidar odometry builds its first local map from the first scans, and the
odom frame starts where the robot stands then. The launch file waits for the first IMU message, the same readiness check
`scripts/up.sh` uses, and starts the estimation stack and slam_toolbox when that wait exits:

```python
wait_imu = ExecuteProcess(cmd=['bash', '-c', 'until timeout 10 ros2 topic echo --once /imu/data --no-daemon '
                               '> /dev/null 2>&1; do sleep 2; done; echo robot is up'], output='screen')
return LaunchDescription([
    sim, wait_imu,
    RegisterEventHandler(OnProcessExit(target_action=wait_imu, on_exit=[est, slam])),
])
```

### The route: turn, then walk straight

Project 4's polar law curves the path when the goal heading differs from the bearing to the goal. Near obstacles a curve is hard
to check, so `route.legs()` turns each waypoint into two goals: turn on the spot to face the waypoint, then walk to it with that
heading.

```python
def legs(start, waypoints=WAYPOINTS):
    out, (x, y) = [], start
    for gx, gy in waypoints:
        h = math.atan2(gy - y, gx - x)
        out += [((x, y, h), TURN_TOL), ((gx, gy, h), DRIVE_TOL)]
        x, y = gx, gy
    return out
```

On the walk the robot faces the goal (α = 0) and the goal heading equals the bearing (β = 0), so ω = k_α α + k_β β = 0 and the
robot walks a straight line. The turn goal sits where the robot already is, with a tolerance of 0.3 m, so `GoToPose` goes
straight to its `align` phase and turns on the spot. Because every leg is a segment, its clearance can be checked without the
robot; the test samples each segment and uses project 6's `arena2d.clearance()`:

```python
assert arena2d.clearance(seg[:, 0], seg[:, 1]).min() > 0.45, (p, q)
```

0.45 m is the Go2's half width (0.16 m) plus 0.3 m for the sideways sway of the gait and for steering error. The tightest leg,
north from (-0.8, 2.1) to (-1.0, 4.0), passes 0.48 m from the blue pillar.

### Steering on slam_toolbox's pose

`explore.py` reads the robot's pose in `map` from TF on every 20 Hz tick:

```python
t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
```

`Time()` (zero) asks for the latest transform available. TF chains it from slam_toolbox's `map` → `odom` and the EKF's
`odom` → `base_footprint`, so between slam_toolbox's scan matches the pose moves with odometry, and each match corrects it.

The waypoints are in the world frame. On the first tick the node reads the true pose once and works out where `map` sits in the
world, as project 6 does for `odom`:

```python
self.anchor, self.t0 = reactive.compose(self.gt, reactive.inverse(pose)), t
...
self.ctl = polar.GoToPose(reactive.compose(reactive.inverse(self.anchor), world), pos_tol=tol)
```

In SE(2) notation, with T_wr the true pose and T_mr the pose in `map` at the same instant:

T_wm = T_wr ⊕ T_mr⁻¹, and a world goal g_w becomes g_m = T_wm⁻¹ ⊕ g_w.

After that tick the node never reads `/odom_gt` to steer; it only logs it.

Why not `/odom`, as in project 4: I tried that first (If it goes wrong, and Try this 1). `lidar_odom.py` takes its yaw from the
integrated gyro and lets ICP solve only the translation (`fix_yaw`, with the comment "gyro error ~1 deg per 6 s here"). The
amount is not fixed. Over the five slam-steered runs in Results, the `/odom` heading was at most 19.7 to 43.4 degrees off; in the
three `/odom`-steered runs of Try this 1 it reached 22.4 to 40.5 degrees before the run ended or the robot hit a box. Its position
stayed within 0.12 to 0.30 m in the slam-steered runs. I did not find out why the drift differs between runs started the same
way. slam_toolbox matches every scan against the map, rotation included, and its heading stayed within 8.4 to 13.4 degrees.

### Loading a map

`mapcmp.load()` reads the `.yaml` and the binary PGM (`P5`) that `map_saver_cli` writes in `trinary` mode: 0 for occupied, 254 for
free and 205 for unknown. Image row 0 is the top of the map, so the rows are flipped to put row 0 at the minimum y. A cell's
centre in the map frame is then origin + (column + 0.5, row + 0.5) × resolution.

### What the map can see: the visible outline

slam_toolbox draws only surfaces the lidar hits. The inside of a box and the outer faces of the walls stay unknown, but the true
map `arena.pgm` fills them. Comparing all occupied cells would punish the SLAM map for what no lidar can see, so the comparison
uses the visible outline: true occupied cells that touch the free region connected to marker A.

```python
lab, _ = ndimage.label(cells == FREE)
c, r = ((np.asarray(seed) - origin) / res).astype(int)
reach = lab == lab[r, c]
return (cells == OCC) & ndimage.binary_dilation(reach, np.ones((3, 3), bool)), reach
```

### Aligning the two maps

The SLAM map frame is where the robot started, about A, and its x axis is the robot's heading at that moment, so the two maps
differ by a rigid motion (x, y, yaw). `align()` reuses the point-to-line Gauss-Newton fit from `lidar_odom.py`
(`src/go2_nav_sim/scripts/registration.py`), with yaw free and no prior:

```python
lmap = registration.LineMap(truth_outline_pts)
pose, matches, rms, ok, _ = registration.register(centres(slam, slam[0] == OCC), lmap, guess, sigma=0.05,
                                                  trans_prior=0.0, fix_yaw=False, iters=40)
```

The source points are the SLAM map's occupied cell centres, the target is the true outline with a line direction per point, and
the fit minimises Σ wᵢ (nⱼ · (R(θ) pᵢ + t − qⱼ))², the distance of each point from the nearest true line, with Geman-McClure
weights wᵢ that shrink for points far from every line. The starting guess is the anchor from the first logged pose; the fit converges from up to 5 degrees off
and not from 10 (Try this 2).

### The metrics

After the fit, `resample()` looks up the SLAM cell under each cell of the true grid. With S the SLAM occupied cells, O the visible
outline, F the reachable free cells and dil() a one-cell (3 × 3) dilation:

| Column | Formula | What it tells you |
|---|---|---|
| `iou_occupied` | \|S ∩ O\| / \|S ∪ O\| | exact cell overlap |
| `precision_1cell` | \|S ∩ dil(O)\| / \|S\| | share of SLAM walls that are on a true wall, to within 5 cm |
| `recall_1cell` | \|O ∩ dil(S)\| / \|O\| | share of the true outline that the SLAM map has |
| `cell_accuracy` | cells where SLAM and truth agree (occupied, or free and not occupied) / cells SLAM knows | |
| `free_coverage` | \|SLAM free ∩ F\| / \|F\| | how much of the floor was mapped |
| `dist_median_m`, `dist_p95_m` | distance from each SLAM occupied cell centre to the nearest point of a true surface | metric accuracy |

The surface points are the midpoints of the cell edges between an outline cell and a free cell, so they lie exactly on the
obstacle faces.

The exact IoU is low (0.44) for a good map. slam_toolbox draws a wall about two cells thick: run 1 has 2515 occupied cells for an
outline of 1400, and 1277 of them fall in cells that the true map calls free, on the robot's side of the surface. Those cells are
within one cell of the outline, so precision and recall count them, and IoU does not. Read precision, recall and the distances.

A perfect map cannot score a distance of zero either: a cell centre next to a surface is half a cell, 2.5 cm, from it. Try this 3
measures the floor: 0.025 m median for a perfect map in the true frame, and 0.029 m median, 0.051 m 95th percentile for a perfect
map drawn in a frame turned 2.5 degrees.

### Trajectory errors

`analyze.py` places each track in the world from its first logged pose, as `explore.py` does, and prints the position error
against ground truth. It also prints the ATE: the RMS position error after the best rigid fit of the whole track to the true
track (`mapcmp.fit_se2`, the 2D Kabsch solution: θ = atan2(Σ aᵢ × bᵢ, Σ aᵢ · bᵢ) for the centred points), which removes any error
in the starting anchor.

## Results

Five runs from a fresh start of `map.launch.py`, same route, same machine. Run 4 is a tester's run made while following this
README (`my_map`, renamed); run 5 is my rerun of steps 2 to 5.

```bash
python3 projects/p07_build-a-map/analyze.py --name arena_slam     # and run2 to run5; all output in results/analyze_output.txt
```

| | Run 1 (`arena_slam`) | Run 2 | Run 3 | Run 4 | Run 5 |
|---|---|---|---|---|---|
| Waypoints reached / timeouts | 11 / 0 | 11 / 0 | 11 / 0 | 11 / 0 | 11 / 0 |
| Simulated time, true path length | 226 s, 49.3 m | 228 s, 49.4 m | 246 s, 50.6 m | 227 s, 49.2 m | 222 s, 48.7 m |
| `/odom` heading error, max | 37.1° | 33.8° | 43.4° | 31.4° | 19.7° |
| `/odom` position error, RMS / max | 0.048 / 0.122 m | 0.067 / 0.143 m | 0.101 / 0.304 m | 0.083 / 0.176 m | 0.067 / 0.207 m |
| slam_toolbox heading error, max | 8.4° | 9.8° | 13.4° | 13.3° | 9.7° |
| slam_toolbox position error, RMS / max / at the end | 0.142 / 0.423 / 0.017 m | 0.218 / 0.568 / 0.061 m | 0.215 / 0.574 / 0.059 m | 0.162 / 0.417 / 0.033 m | 0.141 / 0.351 / 0.015 m |
| Map size | 240 × 200 cells | 249 × 212 | 249 × 211 | 242 × 202 | 243 × 206 |
| Fit moves the placed map by | 0.027 m, +0.09° | 0.104 m, +1.50° | 0.060 m, +1.06° | 0.064 m, +0.65° | 0.049 m, +0.40° |
| Occupied precision within 1 cell, fitted (placed) | 0.982 (0.911) | 0.966 (0.588) | 0.973 (0.660) | 0.954 (0.697) | 0.970 (0.761) |
| Outline recall within 1 cell, fitted | 1.000 | 1.000 | 1.000 | 0.999 | 0.999 |
| Occupied IoU, exact, fitted | 0.439 | 0.425 | 0.443 | 0.409 | 0.424 |
| Cell accuracy, fitted | 0.971 | 0.969 | 0.970 | 0.970 | 0.970 |
| Free space mapped | 0.971 | 0.970 | 0.969 | 0.969 | 0.970 |
| Wall distance to true surface, median / 95th percentile | 0.027 / 0.051 m | 0.028 / 0.059 m | 0.030 / 0.055 m | 0.030 / 0.066 m | 0.028 / 0.056 m |

What the numbers say:

- The maps are close to what a 5 cm grid allows. After the fit, 95.4 to 98.2 % of the occupied cells lie within one cell of a
  true outline, 99.9 to 100 % of the outline cells have a SLAM wall within one cell, and the median wall distance (2.7 to 3.0 cm)
  is within 0.5 cm of what a perfect map scores (2.5 cm in the true frame, 2.9 cm in a turned frame; Try this 3). The 95th
  percentile varies more, 5.1 to 6.6 cm, against 5.1 cm for a perfect map in a turned frame.
- The fit matters. Placed from one instant of slam_toolbox's pose, run 2's map is 1.5 degrees and 0.10 m off, and its precision
  drops to 0.588. That is the error of the anchor, not of the map: the fit removes it and the map is as good as run 1's.
- slam_toolbox's live pose is worse than its map. During the walk it was 0.14 to 0.22 m RMS off, up to 0.57 m, and 0.015 to 0.061 m
  off at the end, back at A. The map, drawn from the pose graph as slam_toolbox holds it when you save, fits within 3 cm. I did
  not check whether slam_toolbox closed a loop at the end: its log has no line about loop closures (`debug_logging` is false
  in `slam.yaml`).
- `/odom` has the better position (0.05 to 0.10 m RMS) and the worse heading, and its heading error differs from run to run:
  at most 19.7 to 43.4 degrees in these five runs. Steering needs the heading: with `/odom` the robot walked into a box in two of
  three runs (Try this 1). On slam_toolbox's pose the robot reached every waypoint within 0.3 m in all five.
- No reachable floor cell is left unknown. The 2.9 to 3.1 % that `free_coverage` misses are the thick walls: cells on the
  robot's side of a surface that slam_toolbox marks occupied (1277 of 43488 in run 1).
- The pallets are mapped partly free inside, with a few red cells. The scan takes points 0.09 to 0.69 m above the ground
  (`config/scan.yaml`), which includes the pallets' tops at 0.45 and 0.5 m, so the lidar hits the top surfaces; slam_toolbox
  marks those hits occupied and the cells its 2D rays cross on the way free (my inference, not checked).

### Using the map in project 8

`maps/arena_slam.yaml` is in the `map` frame of run 1, not in the world frame of `make_arena.py`. The fit puts that frame at
(-4.498, -3.513) in the world, turned by +0.59 degrees, so marker A is at (-0.002, 0.013) in the map, and a world point p is at
R(-0.59°)(p − (-4.498, -3.513)) in the map. [Project 8](../p08_navigate-with-nav2/README.md) loads it with
`nav.launch.py map:=...`; AMCL's initial pose at A is then (0, 0, 0), not A's world coordinates.

## Try this

1. Steer on `/odom` as project 4 does. With the stack of step 2 freshly started:

   ```bash
   python3 projects/p07_build-a-map/explore.py --name my_odom --steer odom
   python3 projects/p07_build-a-map/analyze.py --name my_odom --until 185
   ```

   Watch the chase camera or the true poses in the node's output, and stop the node with Ctrl-C if the robot pushes against a
   box. What happens depends on how far the gyro has drifted by waypoint 7, and that differs from run to run. Waypoints 1 to 7
   are reached in every run. Then the robot turns east at (-5, 1) towards (-0.1, 1). It believes it faces east, but its true
   heading is off by the `/odom` heading error, to the north, towards the north brick box (x from -3.5 to -1.5, y from 1.7 to
   2.3). The position in `/odom` is still right, so the controller sees the robot leave the line and turns it back, but slowly.
   My three runs, all from a fresh start of `map.launch.py`:

   | Run (`results/`) | `/odom` heading error at waypoint 7 | Waypoint 7 reached at | Outcome |
   |---|---|---|---|
   | `odom_steer2` | 17.4° | (-4.92, 1.16) | its centre passed 0.20 m from the box's south face (the body is 0.32 m wide); all 11 waypoints `done`, none further than 0.21 m from its waypoint; 244 s |
   | `odom_steer3` | 19.7° | (-4.95, 1.25) | hit the west end of the box at 176 s; waypoints 8 and 9 ended in `timeout` |
   | `fail_odom_steer` | 39.6° | (-4.91, 1.34) | walked off at 37° from the line and hit the west end of the box at about 185 s; waypoint 8 ended in `timeout` |

   Over each whole run (up to the contact for the two that hit the box) the `/odom` heading error reached 22.4, 24.1 and 40.5
   degrees. So a crash is likely, not certain: `odom_steer2` and `odom_steer3` differed at the turn by only 2.3 degrees and 9 cm,
   and one passed while the other hit the box.

   `analyze.py --until 185` prints the `/odom` error up to 185 s. My three runs (run name added in front of each line):

   ```
   odom_steer2      odom error vs ground truth: position rms 0.033 m, max 0.082 m, end 0.028 m; heading max 21.7 deg, end 18.4 deg; ATE (rigidly aligned) rms 0.024 m
   odom_steer3      odom error vs ground truth: position rms 0.121 m, max 0.900 m, end 0.832 m; heading max 37.9 deg, end 37.9 deg; ATE (rigidly aligned) rms 0.114 m
   fail_odom_steer  odom error vs ground truth: position rms 0.104 m, max 0.254 m, end 0.158 m; heading max 40.5 deg, end 35.4 deg; ATE (rigidly aligned) rms 0.052 m
   ```

   In `odom_steer3` most of that error comes after the contact at 176 s: `/odom` kept moving while the robot stood against the
   box. Up to 175 s its heading error was at most 24.1 degrees and its position error at most 0.143 m.

   Compare with your slam-steered run of step 5: steering on slam_toolbox's pose finished in all five of my runs, whatever
   `/odom`'s heading did. The figure of `fail_odom_steer` is under If it goes wrong; `figures/odom_steer2.png` and
   `figures/odom_steer3.png` show the other two. Restart the stack afterwards: after a contact the map is spoiled, and a fresh
   start begins `/odom` from zero again.

2. How far off may the starting guess of the fit be? Start the fit from A with a wrong heading:

   ```bash
   python3 - <<'EOF'
   import sys, math
   sys.path.insert(0, 'projects/p07_build-a-map'); import mapcmp, route
   truth, slam = mapcmp.load('src/go2_nav_sim/maps/arena.yaml'), mapcmp.load('projects/p07_build-a-map/maps/arena_slam.yaml')
   outline, _ = mapcmp.visible_outline(truth, route.A)
   for deg in (0, 2, 5, 10, 20):
       fit, n, rms = mapcmp.align(slam, mapcmp.centres(truth, outline), [route.A[0], route.A[1], math.radians(deg)])
       s = mapcmp.scores(slam, fit, truth, route.A)
       print(f'start {deg:2d} deg: fit ({fit[0]:+.3f}, {fit[1]:+.3f}, {math.degrees(fit[2]):+.2f} deg)  precision {s["precision_1cell"]:.3f}')
   EOF
   ```

   Predict the answer first. Answer:

   ```
   start  0 deg: fit (-4.498, -3.513, +0.59 deg)  precision 0.983
   start  2 deg: fit (-4.498, -3.513, +0.60 deg)  precision 0.982
   start  5 deg: fit (-4.498, -3.513, +0.60 deg)  precision 0.982
   start 10 deg: fit (-4.444, -3.507, +9.93 deg)  precision 0.121
   start 20 deg: fit (-4.375, -3.557, +19.30 deg)  precision 0.080
   ```

   From 10 degrees the fit stays where it started. Each point is matched to the nearest true point within a gate of 0.8 m that
   shrinks to 0.25 m (`registration.register`); 10 degrees turns points 5 m from the centre by 0.87 m, so most of them start
   with no match or the wrong one. The precision column tells a good fit from a bad one, so check it before you trust a fit.

3. What does a perfect map score? `test_mapping.fake_slam` builds the map a perfect mapper would save: the visible outline
   occupied, the reachable floor free, drawn in a frame at any pose you choose.

   ```bash
   python3 - <<'EOF'
   import sys, math, numpy as np
   sys.path[:0] = ['projects/p07_build-a-map', 'projects/p06_avoid-obstacles']
   import mapcmp, route, test_mapping
   truth = mapcmp.load('src/go2_nav_sim/maps/arena.yaml')
   for pose in (np.zeros(3), np.array([0.25, -0.15, math.radians(2.5)])):
       s = mapcmp.scores(test_mapping.fake_slam(truth, pose), pose, truth, route.A)
       print({k: round(float(v), 3) for k, v in s.items()})
   EOF
   ```

   Answer:

   ```
   {'iou_occupied': 1.0, 'precision_1cell': 1.0, 'recall_1cell': 1.0, 'cell_accuracy': 1.0, 'free_coverage': 1.0, 'dist_median_m': 0.025, 'dist_p95_m': 0.025}
   {'iou_occupied': 1.0, 'precision_1cell': 1.0, 'recall_1cell': 1.0, 'cell_accuracy': 1.0, 'free_coverage': 1.0, 'dist_median_m': 0.029, 'dist_p95_m': 0.051}
   ```

   The distances do not reach zero: they are half a cell (2.5 cm) in the true frame, and in a turned frame the cell centres no
   longer line up with the surfaces. My maps' 2.7 to 3.0 cm median sits on this floor; to measure below it you need a finer
   `resolution` in `slam.yaml`.

## If it goes wrong

| Symptom | Cause | Fix |
|---|---|---|
| The robot drifts off the line between waypoints, more with every waypoint, then walks into a box (two of my three `/odom`-steered runs: the west end of the north brick box at 176 s and at about 185 s) | The node steered on `/odom`. Its heading had drifted about 21 and 36 degrees from the true heading just before the contact (Try this 1; the drift differs from run to run, and in the third run the robot passed); its position was still within 0.25 m, so the waypoint log looked plausible until the contact | Steer on slam_toolbox's pose, the default (`--steer slam`). Stop the node with Ctrl-C (it sends a zero twist), then restart the launch file: after the contact in `fail_odom_steer`, `/odom` jumped by 2.6 m and slam_toolbox's pose by more than 4 m, and the map is spoiled |
| `explore.py` prints nothing after starting, or prints `waiting for TF map -> base_footprint (is slam_toolbox running?)` every 5 s | No `/odom`, `/odom_gt` or `map` frame yet: the launch file is still starting, or slam_toolbox is not running | Wait for `Registering sensor` in the launch output (step 2). Check with `ros2 run tf2_ros tf2_echo map base_footprint` |
| The spectator video is a few seconds long although the run took 4 minutes (run 2: 66 frames, 6.6 s; run 3: 480 frames, 48 s of 246 s) | `/spectator/cam/image_raw` (960 × 540) stopped arriving during the walk; with the robot standing it delivered about 5 frames per second. I did not find out why; the chase camera (640 × 360), recorded at the same time, delivered the full 250.8 s | Record `/chase/cam/image_raw` (step 3) |
| The chase video is shorter than the run (run 5: 552 frames, 55 s of a 222 s run) | The recorder stopped receiving frames although `/chase/cam/image_raw` was still publishing (`ros2 topic echo --once` got a new image after the run). The machine was running several other simulators (load average about 100 on 32 cores). Later on the same machine, with the robot standing, it recorded 53.5 s of 59 s, and in a second test it stopped after 3.3 s; I did not find the cause | Check the frame count at the end of step 6. If it is short, run steps 2 and 3 again with the recorder started first, on a machine with less load; the map from the first run is still good |
| `analyze.py` shows a poor `placed` row (run 2: precision 0.588) | The placement uses one instant of slam_toolbox's pose, 0.10 m and 1.5 degrees off in run 2 | Read the `fitted` row. If the fitted precision is also low, the fit started too far off (Try this 2) |
| Stopping `record_cam.py` with Ctrl-C prints a traceback ending in `RCLError: failed to initialize wait set: the given context is not valid` instead of `...: N frames` | rclpy shut its context down on Ctrl-C while `spin()` was building its next wait set, so `spin()` raised this error instead of `KeyboardInterrupt` (my reading of the message, not traced). It happens now and then, not every time | Nothing to fix if the MP4 plays: check with `ffprobe ~/my_map_chase.mp4`. In the run where a tester saw it, the file was complete (960 × 540, 10 fps, 2442 frames, 244.2 s) |
| `map_saver_cli` prints `Free threshold unspecified` and `Occupied threshold unspecified` | It only reports that the defaults 0.25 and 0.65 were used | Nothing to fix |
| The launch output shows `lidar_odom ... registration rejected (300 matches), using prediction` | One scan did not register; the node used its prediction for that scan. It happened once in run 3 | Nothing to fix if it happens once; many in a row mean the odometry is lost, so restart |
| The map has two copies of a wall a few degrees apart | Not seen in my runs; [chapter 10](../../docs/10-mapping-and-navigation.md) describes it: scan matching failed somewhere | Start again from step 2 |

![The first run that steered on /odom: the true path drifts north of the line from (-5, 1) towards (-0.1, 1) and ends against the north brick box](figures/fail_odom_steer.png)
*The first 185 s of my first run that steered on `/odom` (`analyze.py --name fail_odom_steer --until 185`). Every turn ends a little
further from its waypoint, and on the leg east from (-5, 1) the robot walks up into the west end of the north brick box.*
