# Project 8. Navigate with Nav2

## Goal

Drive the Go2 with Nav2 from Python. You send one goal with `nav2_simple_commander`, then a patrol of four waypoints with
`followWaypoints`, and in a second patrol you drop a box on the robot's path in Gazebo, a box that is not on the map. Nav2
sees it in the scan, plans round it within a second, and finishes the patrol. You report the time of every leg, which
waypoints were reached, and the plan before and after the box appeared. Nav2 and AMCL run on the arena map
(`src/go2_nav_sim/maps/arena.yaml`) in every step, and every number below is on that map. The maps that project 7 saves in
`projects/p07_build-a-map/maps/` are not used here: their origin is marker A, while the waypoints of this project are in the
arena's frame (project 7, "Using the map in project 8").

<video controls muted playsinline src="media/box_detour_chase.mp4"></video>

*Run `box_2`, chase camera: the orange box appears 2 m ahead, the robot goes round its east side and walks on to waypoint 1
next to marker B (red). 38 s of simulated time shown at 2 times speed.*

Time: about 1 h of your own work and about 15 min of simulation for the three runs.

## What you will learn

- Sending goals from Python with `BasicNavigator`: `goToPose` for one goal and `followWaypoints` for a list, and reading
  the feedback (`current_waypoint`) and the result (`missed_waypoints`).
- Why `FollowWaypoints` can report `SUCCEEDED` when it missed every waypoint, and how to check for it.
- Adding an obstacle to a running simulation with the `gazebo_ros` `/spawn_entity` service.
- How Nav2's default behaviour tree replans once per second, and how long it took to plan round an obstacle that was not on the map.
- Changing a Nav2 parameter on a running node from Python (`/controller_server/set_parameters`), and why a patrol should
  not demand a heading at each waypoint on this robot.

## Before you start

You need [project 1](../p01_first-steps/README.md) (start the stack, read RViz), chapter 10
([mapping and navigation](../../docs/10-mapping-and-navigation.md): Nav2, AMCL, the 0.33 m footprint) and
[project 4](../p04_go-to-pose/README.md), whose go-to-pose controller is the hand-written version of what Nav2 does here.
[Project 6](../p06_avoid-obstacles/README.md) avoided obstacles without a map; this project avoids one with a map that is
out of date.

Every terminal starts with:

```bash
cd go2-nav-sim
source env.sh
```

Nothing is built and nothing under `src/` is changed. The project's files:

| File | What it does |
|---|---|
| `patrol.py` | localises AMCL, sets the goal yaw tolerance, runs `followWaypoints`, optionally spawns the box, writes `results/NAME.json` and `.npz`; it stops at once if `results/NAME.json` already exists |
| `patrol_logic.py` | the parts without ROS: waypoints, where to put the box, plan clearance, leg times, route classification |
| `test_patrol_logic.py` | unit tests for `patrol_logic.py` |
| `plot.py` | the figures and the results table from `results/` |
| `results/` | my runs: `patrol_1`, `patrol_2`, `box_1` to `box_7`, and the failed runs `fail_*` from "If it goes wrong". Your runs go here too, under the names `my_patrol` and `my_box` used in steps 4 and 5, so the reference files stay as they are |
| `logs/` | the console output of my runs |

## Steps

### 1. Run the unit tests

```bash
/usr/bin/python3 -m pytest -q projects/p08_navigate-with-nav2
```

```
.........                                                                [100%]
9 passed in 0.08s
```

The tests cover the plan clearance to the box (including a plan segment that crosses the box with both ends outside it),
the point 2 m ahead on a plan, the SDF of the box, the leg times, the waypoint headings, that every waypoint is more than
0.83 m from the arena's walls and obstacles, and the route classification used in Results.

Check: `9 passed`.

### 2. Start the stack and check the map

```bash
scripts/up.sh
ros2 param get /map_server yaml_filename
```

```
stack: ROS_DOMAIN_ID=42 GAZEBO_MASTER_URI=http://localhost:11345
stack up
String value is: /home/.../go2-nav-sim/install/go2_nav_sim/share/go2_nav_sim/maps/arena.yaml
```

The first line names the ROS domain and Gazebo port of the stack (the defaults from `env.sh`). Stay on `arena.yaml` for the
whole project, even if project 7 left maps in `projects/p07_build-a-map/maps/`: the waypoints are in the arena's frame,
`scripts/up.sh` in steps 4 and 5 starts Nav2 on `arena.yaml` again, and Results were measured on it.

Check: `stack up`, and the map path ends in `maps/arena.yaml`. If it ends in another map, a Nav2 that you started by hand
is still running. `ros2 launch go2_nav_sim nav.launch.py map:=...` runs in the foreground and holds its terminal until you
stop it, so press Ctrl-C in that terminal, then run `scripts/up.sh` again.

### 3. Send one goal with goToPose

`src/go2_nav_sim/scripts/go_to_goal.py` from chapter 3 is the smallest commander program in this repository: it sets AMCL
to the true pose, calls `goToPose` once and waits for the result. Send it to waypoint 0, the south-east corner:

```bash
python3 src/go2_nav_sim/scripts/go_to_goal.py 4.0 -3.8 0.0
```

```
[INFO] [...] [basic_navigator]: goal -> (4.00, -3.80, yaw 0.00)
[INFO] [...] [basic_navigator]: Navigating to goal: 4.0 -3.8...
[INFO] [...] [basic_navigator]: distance remaining 8.55 m, recoveries 0
[INFO] [...] [basic_navigator]: distance remaining 7.45 m, recoveries 0
...
RESULT SUCCEEDED  sim_time 38.2 s  ground-truth final error 0.18 m  final pos (3.83, -3.88)
```

Check: `RESULT SUCCEEDED` and a ground-truth error under 0.35 m (the 0.25 m goal tolerance on AMCL's estimate plus
AMCL's own error of about 0.1 m).

### 4. Patrol four waypoints

The robot has to start on A, so restart the stack (`scripts/up.sh` stops the old one first), then run the patrol under the
name `my_patrol`. `patrol.py` refuses a name that is already in `results/`, so it cannot overwrite my runs:

```bash
scripts/up.sh
python3 projects/p08_navigate-with-nav2/patrol.py my_patrol
```

```
[INFO] [...] [basic_navigator]: goal yaw tolerance 0.30 -> 3.14 rad
[INFO] [...] [basic_navigator]: Following 4 goals....
[INFO] [...] [basic_navigator]: patrol started, 4 waypoints, box=False
[INFO] [...] [basic_navigator]: waypoint 0 done at 36.8 s
[INFO] [...] [basic_navigator]: waypoint 1 done at 66.6 s
[INFO] [...] [basic_navigator]: waypoint 2 done at 160.0 s
{"name": "my_patrol", "box": false, ..., "result": "SUCCEEDED", "missed_waypoints": [], "time_s": 184.8,
 "leg_times_s": [36.8, 29.9, 93.4, 24.8], "path_m": 31.56, "final_error_m": 0.4, "amcl_rmse_m": 0.285, "amcl_max_m": 0.925, ...}
```

This output is my second plain patrol, `patrol_2` in Results. To run a name again, delete its `results/NAME.json` first.

The waypoints are (4.0, -3.8), (4.0, 1.5), (0.0, -3.5) and A (-4.5, -3.5): east along the south wall, north up the east
side, back between the brick box and the pallet, and home. "Done" means the follower moved on; it moves on after a
failed waypoint as well, because `stop_on_failure` is `false` in `nav2_params.yaml`.

Check: `"missed_waypoints": []`. `"result": "SUCCEEDED"` alone does not mean the waypoints were reached
("If it goes wrong", first row).

### 5. Patrol again with a box that is not on the map

Restart the stack. In a second terminal, record the chase camera; in the first, run the patrol with `--box`:

```bash
scripts/up.sh
python3 projects/common/record_cam.py /tmp/box_chase.mp4 --topic /chase/cam/image_raw --width 640     # terminal 2
python3 projects/p08_navigate-with-nav2/patrol.py my_box --box                                           # terminal 1
```

```
[INFO] [...] [basic_navigator]: waypoint 0 done at 36.7 s
[INFO] [...] [basic_navigator]: box spawned at (3.85, -0.37): SpawnEntity: Successfully spawned entity [surprise_box]
[INFO] [...] [basic_navigator]: waypoint 1 done at 71.4 s
[INFO] [...] [basic_navigator]: waypoint 2 done at 118.0 s
{"name": "my_box", "box": true, ..., "result": "SUCCEEDED", "missed_waypoints": [], "time_s": 146.3, ...
 "box_run": {"x": 3.85, "y": -0.37, "t": 63.405, "ok": true, "robot": [3.99, -2.4], "plan_before_clear_m": 0.0,
 "plan_before_len_m": 4.03, "replan_after_s": 0.4, "plan_after_clear_m": 0.4, "plan_after_len_m": 4.43, "t_replan": 63.795, "robot_clear_m": 0.76}}
```

Stop the recorder with Ctrl-C once the patrol has printed its result. This output is `box_4` in Results. The box is a 0.8 m
orange cube, dropped on the current plan 2 m ahead of the robot once it has walked 1.5 m from waypoint 0. The last plan
before it went through the box (`plan_before_clear_m` 0.0); 0.4 s later a plan kept its line 0.40 m from the box faces, and
the robot's true centre stayed 0.76 m from them, so the body (radius 0.33 m) cleared the box by about 0.4 m. Over the seven
box runs in Results the replan came 0.4 to 1.0 s after the spawn.

Check: `"ok": true`, a `replan_after_s` value (it is missing if no plan ever avoided the box), and `"missed_waypoints": []`.

### 6. Draw the runs and print the table

```bash
python3 projects/p08_navigate-with-nav2/plot.py my_patrol.png my_patrol my_box
```

The command writes `figures/my_patrol.png` with one panel per run, then prints a table row for each of your two runs and
the route of every plan on leg 2 (G or S, explained in Results). Compare the rows with `patrol_2` and `box_4` in Results.
The figure below is `figures/patrol.png`, made the same way from my runs `patrol_1` and `box_2`.

![Two top-down views of the arena with the four numbered waypoints. Left: the patrol without a box, ground truth in grey, odometry in blue, AMCL in violet. Right: the patrol with the box, the hatched square on the east side, the dashed plan through it and the solid plan round its east side](figures/patrol.png)

*`patrol_1` (left) and `box_2` (right). Ground truth grey, lidar-inertial odometry blue (its `odom` frame starts on A and
drifts up to about 0.35 m from the truth), AMCL violet, plans amber. The cross marks the robot when the box appeared.*

Check: in the right panel of `figures/my_patrol.png` the solid plan goes round the hatched box and the grey track follows it.

### 7. Cut the video

The recorder paces frames by simulated time, so the recording is as long as the run, about 140 to 185 s. Make a contact
sheet of it, one picture every 5 s in a 6 × 6 grid, which covers the first 180 s:

```bash
ffmpeg -y -v error -i /tmp/box_chase.mp4 -vf "fps=1/5,scale=256:-1,tile=6x6" -frames:v 1 /tmp/sheet.png
```

Open `/tmp/sheet.png` and find the first picture with the orange box in it. Counting the pictures from 0, left to right and
top to bottom, picture n is at 5n s. Put that time in `T` and cut from 9 s before it, so the clip shows the robot walking
up to the box, then play it at 2 times speed:

```bash
T=55       # replace 55 with the time of the first picture with the box on your sheet
ffmpeg -y -v error -ss $((T - 9)) -t 38 -i /tmp/box_chase.mp4 -vf "setpts=0.5*PTS" -r 20 -c:v libx264 -preset slow -crf 26 \
       -pix_fmt yuv420p -movflags +faststart -an /tmp/box_detour_chase.mp4
```

In my recording of `box_7` (made with the reliable recorder from "If it goes wrong") the box first shows in picture 11,
so `T=55` and the cut starts at 46 s. The clip is 19.0 s long; in it the box appears ahead and the robot passes it on the
east side. The clip in `media/` is the same cut of the `box_2` recording.

Check: `ffprobe -v error -show_entries format=duration -of csv=p=0 /tmp/box_detour_chase.mp4` prints a value under 25,
and the box is in the clip.

Stop the stack when you are done: `bash scripts/stop.sh`.

## How the code works

**Two nodes, two threads.** `BasicNavigator` is a node that spins itself: `isTaskComplete()` calls
`spin_until_future_complete` on its own node for 0.1 s. The recorder node `Log` (ground truth, AMCL, `/odom`, every `/plan`)
must keep receiving while the main thread is inside that call, so it gets its own executor on a background thread:

```python
log = Log(); ex = SingleThreadedExecutor(); ex.add_node(log)
threading.Thread(target=ex.spin, daemon=True).start()
nav = BasicNavigator()                             # spins itself inside isTaskComplete(); keep it off the executor
```

Service calls (`/spawn_entity`, the parameter services) are made through `log`, and the background executor completes
their futures. Calling `spin_until_future_complete` on `log` from the main thread instead would spin one node in two
executors.

**The patrol loop.** `followWaypoints` sends one `FollowWaypoints` action goal with all four poses. The waypoint follower
turns each into a `NavigateToPose` goal for `bt_navigator`. The only feedback is the index of the waypoint being worked on,
so a waypoint is "done" when that index goes up:

```python
nav.followWaypoints([pose(nav, *w) for w in pl.WAYPOINTS])
while not nav.isTaskComplete():
    fb, (t, x, y, _) = nav.getFeedback(), log.gt[-1]
    if fb is not None and fb.current_waypoint > len(arrivals):          # the follower moved on: previous one reached or missed
        arrivals.append(t); nav.info(f'waypoint {len(arrivals) - 1} done at {t - t0:.1f} s')
```

Whether each waypoint was reached is only in the action result, which `BasicNavigator.getResult()` does not return (it
returns the status). `patrol.py` reads it from the result future: `nav.result_future.result().result.missed_waypoints`.

**Spawning the box.** Once the robot has walked `SPAWN_AFTER` = 1.5 m on leg 1, `point_ahead` finds the point
`SPAWN_AHEAD` = 2.0 m further along the latest plan, and `/spawn_entity` puts a static cube there:

```python
bx, by = pl.point_ahead(log.plans[-1][1], (x, y), pl.SPAWN_AHEAD)
req = SpawnEntity.Request(name='surprise_box', xml=pl.box_sdf('surprise_box'))
req.initial_pose.position.x, req.initial_pose.position.y, req.initial_pose.position.z = bx, by, pl.BOX / 2
r = call(log, SpawnEntity, '/spawn_entity', req)
```

The pose is the cube's centre, so z is half its height. The height matters: `/scan` keeps lidar points between 0.30 and
0.90 m above `base_footprint` (`config/scan.yaml`), which is about 0.09 to 0.69 m above the floor. A 0.8 m cube crosses that
band; a cube lower than about 0.09 m would not reach `/scan`, so neither costmap would mark it.

**Why the replan takes under a second or so.** Three things run in series, each at its own rate: the scan (10 Hz), the global
costmap update (`update_frequency` 5 Hz in `nav2_params.yaml`), and the planner, which the default tree
`navigate_to_pose_w_replanning_and_recovery.xml` calls inside `<RateController hz="1.0">`. The worst case is about

    0.1 s + 1/5 s + 1/1 s = 1.3 s

and a plan computed just after the box was marked comes sooner. I measured 0.4 s (`box_4`), 0.5 s (`box_7`), 0.7 s (`box_2`,
`box_5` and `box_6`), 1.0 s (`box_1` and `box_3`) and 0.6 s (`fail_box_yaw`).

**Scoring a plan against the box.** A plan avoids the box if every point of it is further from the box than the robot
radius. For an axis-aligned square of side `s` centred on `c`, the distance of a point `p` is the length of
`max(|p - c| - s/2, 0)`, taken per axis; it is 0 inside the box. Plans are resampled to 2 cm first so that a long segment
cannot jump across the box:

```python
def box_clearance(xy, centre, side=BOX):
    d = np.abs(resample(xy) - centre) - side / 2                    # ponytail: axis-aligned only, the box is spawned with yaw 0
    return float(np.hypot(*np.maximum(d, 0).T).min())
```

`first_clear_plan` returns the first plan stamped after the spawn whose clearance is above 0.33 m, the `robot_radius` of
both costmaps; `replan_after_s` is its stamp minus the spawn time.

**Not asking for a heading.** Each waypoint carries a yaw. Nav2's goal checker (`general_goal_checker` in
`nav2_params.yaml`) only declares a goal reached when the heading is within `yaw_goal_tolerance` = 0.3 rad. On this robot
that final turn on the spot stalled the patrol twice ("If it goes wrong"). A patrol does not care which way the robot faces
at a waypoint, so `patrol.py` sets the tolerance to π for the duration of the run, through the same service that
`ros2 param set /controller_server general_goal_checker.yaw_goal_tolerance 3.14` uses, and puts the old value back at the end:

```python
p = ParamMsg(name=YAW_TOL, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value))
return call(log, SetParameters, '/controller_server/set_parameters', SetParameters.Request(parameters=[p])).results[0].successful
```

This works without restarting Nav2 because `SimpleGoalChecker` registers a parameter callback. The waypoints still
carry a yaw, the heading of the straight line from the previous waypoint (`arrival_yaws`), so a run with
`--yaw-tol 0.3` asks for a heading the robot can usually arrive with.

## Results

All runs on the arena map, fresh stack (`scripts/up.sh`) per run, robot starting on A. `patrol_1` and `box_1` to `box_3`
ran at a real-time factor of 0.88 to 1.0; `patrol_2` and `box_4` to `box_7` ran later, on the current `patrol.py`, while
other simulations loaded the machine, at a real-time factor of 0.49 to 0.58 (`gz stats` between runs). Times are simulated
seconds. The table is printed by:

```bash
python3 projects/p08_navigate-with-nav2/plot.py - patrol_1 patrol_2 box_1 box_2 box_3 box_4 box_5 box_6 box_7
```

| Run | Yaw tol (rad) | Box | Result | Missed | Time (s) | Legs 0-3 (s) | Walked (m) | End error (m) | AMCL RMSE / max (m) | Replan after (s) | Plan before / after (m) | Plan / robot clearance to box (m) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| patrol_1 | 3.14 | no | SUCCEEDED | [] | 175.7 | 37.2, 30.1, 87.1, 21.2 | 30.68 | 0.09 | 0.184 / 0.422 | - | - | - |
| patrol_2 | 3.14 | no | SUCCEEDED | [] | 184.8 | 36.8, 29.9, 93.4, 24.8 | 31.56 | 0.4 | 0.285 / 0.925 | - | - | - |
| box_1 | 0.30 | yes | SUCCEEDED | [] | 158.2 | 37.1, 44.9, 43.7, 32.5 | 28.66 | 0.39 | 0.134 / 0.358 | 1.0 | 4.08 / 4.42 | 0.46 / 0.74 |
| box_2 | 3.14 | yes | SUCCEEDED | [] | 149.8 | 37.1, 37.2, 49.6, 25.9 | 28.14 | 0.24 | 0.165 / 0.37 | 0.7 | 3.98 / 4.47 | 0.51 / 0.75 |
| box_3 | 3.14 | yes | SUCCEEDED | [] | 145.7 | 36.9, 37.1, 45.2, 26.5 | 27.52 | 0.49 | 0.153 / 0.287 | 1.0 | 3.98 / 4.34 | 0.41 / 0.74 |
| box_4 | 3.14 | yes | SUCCEEDED | [] | 146.3 | 36.7, 34.7, 46.6, 28.3 | 27.73 | 0.3 | 0.162 / 0.363 | 0.4 | 4.03 / 4.43 | 0.4 / 0.76 |
| box_5 | 3.14 | yes | SUCCEEDED | [] | 155.7 | 37.0, 37.6, 58.1, 23.0 | 28.8 | 0.42 | 0.16 / 0.358 | 0.7 | 4.12 / 4.58 | 0.53 / 0.75 |
| box_6 | 3.14 | yes | SUCCEEDED | [] | 148.3 | 36.8, 33.0, 56.5, 22.0 | 27.91 | 0.38 | 0.137 / 0.264 | 0.7 | 4.03 / 4.35 | 0.39 / 0.76 |
| box_7 | 3.14 | yes | SUCCEEDED | [] | 138.4 | 36.9, 35.1, 43.7, 22.7 | 27.35 | 0.41 | 0.128 / 0.318 | 0.5 | 4.03 / 4.44 | 0.38 / 0.76 |

`box_1` ran before the yaw tolerance was added to `patrol.py` (0.3 rad, the stack's default) and reached every waypoint;
the next run with the same code, `fail_box_yaw`, stalled at waypoint 1 ("If it goes wrong"). "End error" is the true distance from A at the end.
"AMCL RMSE / max" compares every `/amcl_pose` with the ground truth at its scan stamp, over the whole patrol. In
`patrol_2` the AMCL error reached 0.925 m at the true position (4.1, -1.82), on leg 2 down the east side, and was
under 0.46 m again from 140 s on; 6.7 % of its AMCL poses were more than 0.45 m off. The other eight runs stayed under 0.43 m.

Leg 2, from waypoint 1 to waypoint 2, has two routes of similar cost: through the 0.86 m diagonal gap between the brick
box and the pallet (corners (1.4, -1.2) and (1.9, -1.9); the footprint circle is 0.66 m across, so the robot's
centre passes through inflated cells), and round the east side of the pallet along the south wall. The command above marks every plan of that
leg G (through the gap) or S (any other way), in order:

```
patrol_1 leg 2: 87 plans, 12 switches, SSSSSSSSSSSSSSSSSSGSSSSSGGSGSSSSGSGSSSSSSSSGGGGSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSS
patrol_2 leg 2: 118 plans, 8 switches, SSSSSSSSSSSSSSSSSSSSGSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSGSGSGSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSS
box_1 leg 2: 44 plans, 8 switches, SSSSGGGGGGGGGGGGGGGSGGSSGSGGGGGGGGSSSSSSSSSS
box_2 leg 2: 61 plans, 8 switches, SGSSGGSSGGGGGGGGGGGGGGGGGGGGGSSSSSSSGGGGGGGGGGGGGSSSSSSSSSSSS
box_3 leg 2: 44 plans, 5 switches, GGGGGSGGGGGGGGGGGGGGGSSSSGGGGGGGGGSSSSSSSSSS
box_4 leg 2: 76 plans, 7 switches, GGGGGGSSGGGGGGGGGGGGGGGGGGGGGGGGGSSGSSSSSGGGGGGGGGGGGGGGGGGSSSSSSSSSSSSSSSSS
box_5 leg 2: 105 plans, 15 switches, GGGGGGSGSSSGGSSSSSSSSGGGGGGGGSGSSSGSGGGGGGGGGGGGGGGGGGGGSSSSSSSSSGGGGGGGGGGGGGGGGGGGGGGSSSSSSSSSSSSSSSSSS
box_6 leg 2: 106 plans, 13 switches, GGGSGGGGGGGSSSGGGGGGSSSGSSSSSSSSSGGSGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGSSSSSGGGGGGGGGGGGGGGGGGGSSSSSSSSSSSSSSS
box_7 leg 2: 73 plans, 10 switches, SSSGSSGGGGGSGSSSGGGGGGGGGGGGGGGGGGGGGGGGGSSSSSGGGGGGGGGGGGGSSSSSSSSSSSSSS
```

The planner switched between the two routes several times on every run. A plan made after the robot is through the gap
no longer crosses it, so the S at the end of the box runs are that, not a switch of route. The later runs have more plans
per leg because the planner runs at 1 Hz of wall time and the simulation ran at about half speed. In `patrol_1` the robot
started towards the gap, turned at about (3.1, -1.5) when the plan switched to the south route, and leg 2 took 87.1 s;
`patrol_2` planned the south route almost throughout and took 93.4 s. The seven box runs went through the gap in 43.7 to
58.1 s; the slowest two, `box_5` and `box_6`, switched route 15 and 13 times. The box may be part of the reason for the
difference: it stays in the global costmap after leg 1 and stands on the south route's way down the east side, which makes
that route dearer. I did not test this; a box run that removes the box (`/delete_entity`) at waypoint 1 would. A box run
can still take the south route, since the gap and the south route cost about the same, and two runs without the box are not
enough to say how often the patrol takes the long way.

Seven box runs and two plain patrols are a small sample. The failed runs are not in this table; they are under "If it goes
wrong", with their numbers.

## Try this

1. Predict the worst replanning delay if the global costmap updated at 1 Hz instead of 5 Hz.
   Answer: 0.1 + 1/1 + 1/1 = 2.1 s, using the formula in "How the code works". To check it, copy `nav2_params.yaml`,
   change `global_costmap.update_frequency`, start Nav2 with `nav.launch.py params_file:=` your copy (as project 12 does),
   and compare `replan_after_s` from a `--box` run; it must not exceed 2.1 s.
2. Make the box 0.05 m tall: in `box_sdf` give the size as `{side} {side} 0.05` and spawn it at z = 0.025. Predict what Nav2
   does before you run it.
   Answer: the box is below the `/scan` band (about 0.09 to 0.69 m above the floor), so no costmap marks it and the plan
   keeps going through it. Verify in `results/NAME.json`: `box_run` has no `replan_after_s`, and `plan_before_clear_m`
   is 0.0.
3. Run the box patrol with the stack's own heading requirement: `patrol.py box_yaw --box --yaw-tol 0.3`.
   What to look for: the robot's heading when it reaches waypoint 1 after the detour. In my run of this (`fail_box_yaw`)
   it arrived heading about 120° against a goal of 90°, turned on the spot for about 48 s, and leg 1 took 92.8 s instead of
   37.2 s. `controller_server` logs `Failed to make progress` when this happens.

## If it goes wrong

| Symptom | Cause | Fix |
|---|---|---|
| `"result": "SUCCEEDED"` but `"missed_waypoints": [0, 1, 2, 3]` (`fail_goal_yaw`) | `FollowWaypoints` succeeds when it has processed every waypoint, reached or not; each `NavigateToPose` had failed | always read `missed_waypoints` from the result, as `patrol.py` does |
| the robot reaches a waypoint, then turns back and forth on the spot for about a minute; `controller_server: Failed to make progress`; then spin and back-up recoveries (`fail_goal_yaw`, waypoint 0) | the goal asked for a 90° turn at the waypoint. AMCL put the robot 0.21 to 0.32 m from the waypoint the whole time, around the 0.25 m tolerance; my reading of the log is that Regulated Pure Pursuit turned towards the goal heading inside 0.25 m and back towards the path outside it, while the true heading swung between -4° and 69°. Turning on the spot does not count as progress (0.2 m in 20 s) | do not ask for a heading the robot cannot reach easily: yaw tolerance π for a patrol (`patrol.py` default), or a waypoint yaw equal to the arrival heading (`arrival_yaws`) |
| same stall after the box detour although the waypoint yaws match the straight-line heading (`fail_box_yaw`) | the detour changed the arrival heading: about 120° at waypoint 1 against a goal of 90°. During the recoveries AMCL lost the robot (5.5 m off) and the run hit the 400 s limit | the yaw tolerance; arrival yaws alone are not enough once a plan can change |
| AMCL drifts away from the truth on a leg in the north half of the arena and then jumps several metres (`fail_nw_amcl`, `fail_n_amcl`); the follower skips the rest | not found. In `fail_nw_amcl` the AMCL error grew from 0.35 m to 1.6 m while the robot walked west along y = 3.5, then the estimate jumped to (-0.20, -0.11); the lidar odometry had the robot about 0.05 m from the truth at that point (`logs/fail_nw_amcl.lidar_odom.log`). In `fail_n_amcl` the odometry stayed within 0.35 m of the truth while AMCL reached 3.4 m. Chapter 10 and project 13 record the same kind of jump | the route was moved to the south and east of the arena. There AMCL stayed under 0.43 m in eight of the nine runs in Results; in `patrol_2` it reached 0.93 m on the east side and recovered. Watch the scan against the map in RViz and stop the robot when they part |
| the spectator camera recording is 0.1 s or 8 s long after a 3 min run | `/spectator/cam/image_raw` (960 × 540) delivered 5 images in 30 s of wall time here; `/chase/cam/image_raw` (640 × 360) delivered 82 in the same 30 s | record the chase camera, as in step 5 |
| the chase recording is much shorter than the run (4 to 40 s after a 150 s patrol) and the contact sheet ends before the box | `record_cam.py` subscribes best effort (`qos_profile_sensor_data`); each 640 × 360 image is about 0.7 MB, and on a loaded machine most of them are lost. With other simulations running here, a best-effort reader got 44 of 183 chase images in 18 s of simulated time and a reliable reader got all 183 | close other programs that load the machine. If it still happens, use a copy of `record_cam.py` with `qos_profile_sensor_data` replaced by `10` (reliable); my `box_7` recording was made that way |
| a run stops at `time limit, patrol cancelled` | `--limit` (400 s of simulated time by default) ran out, usually after a localisation failure | look at `amcl_max_m` in the JSON; start a fresh stack |

![Two top-down views of failed patrols. Left: the first route through the north-west, with AMCL estimates scattered around the middle of the arena while the robot walked down the west side. Right: the second route, with AMCL estimates below the true track near the cylinder and scattered south of it](figures/amcl_lost.png)

*The two runs in which AMCL lost the robot, drawn with `plot.py amcl_lost.png fail_nw_amcl fail_n_amcl`. Ground truth grey, AMCL
violet; the first run did not yet record `/odom`.*
