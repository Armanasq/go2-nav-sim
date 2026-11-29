# Project 6. Reactive obstacle avoidance without a map

## Goal

Walk the Go2 from marker A to marker B around the arena obstacles with no map and no Nav2. The node reads only the 2D scan
(`/scan`) and its own pose estimate (`/odom`), and on every scan picks a direction to walk in. You write two ways of picking it:
a potential field, which adds a pull towards the goal to a push away from every nearby return, and a simplified vector field
histogram, which takes the free corridor nearest to the goal. You tune both in a 2D model of the arena first, then run at least
five trials each way in Gazebo, score them on ground truth (success, time, path length, minimum clearance), compare them with
the Nav2 runs of [chapter 11](../../docs/11-record-and-visualise.md), and make each method fail in a way you can explain.

## What you will learn

- Turning a `LaserScan` into points the controller can reason about, and dropping the returns that mean "nothing seen".
- A potential field: the pull, Khatib's push, and why their sum can be zero in front of an obstacle (a local minimum).
- A free-corridor test: which directions are clear for a robot of a given width, and how to pick one of them.
- Why a reactive choice needs memory (hysteresis), and the traps that it still walks into.
- Placing a goal given in the world frame into the odometry frame once, at the start, and living with odometry drift after that.
- Tuning against a cheap 2D model before spending simulator time, and checking where the model and Gazebo disagree.

## Before you start

You need [project 1](../p01_first-steps/README.md) (starting the stack, `/odom_gt`, why only a zero twist stops CHAMP),
[project 3](../p03_move-in-shapes/README.md) (`/odom` drifts while the robot stands), [project 4](../p04_go-to-pose/README.md)
(steering on `/odom`, `wrap`, reading a pose from `nav_msgs/Odometry`) and [project 5](../p05_sense-and-stop/README.md)
(bearings of a `LaserScan`, `inf` returns, `range_min` = 0.4 m).

Every terminal starts with:

```bash
cd go2-nav-sim
source env.sh
```

This project needs the simulator only. Nav2 must not run (it would also publish on `/cmd_vel`), and the estimation stack must
not run either, because the project's launch file starts its own copy for every trial (step 4 says why). If `scripts/up.sh` is
running, stop it with `scripts/stop.sh` first.

The arena is defined in `src/go2_nav_sim/scripts/make_arena.py`: walls at x = ±6 and y = ±5 (inner faces at ±5.9 and ±4.9),
four boxes, two cylinders, A = (-4.5, -3.5) and B = (4.0, 3.0). Three boxes matter here, and this page names them so:

| Name | Centre (m) | Size (m) |
|---|---|---|
| the brick box | (1.0, 0.0) | 0.8 × 2.4, 1.0 high |
| the west pallet | (-1.5, -1.5) | 1.5 × 0.8, 0.5 high |
| the east pallet | (2.5, -2.5) | 1.2 × 1.2, 0.45 high |

The gap between the nearest corners of the brick box and the east pallet is 0.86 m. `/odom_gt` is relative to A, so world = `/odom_gt` + A.

| File | What it is |
|---|---|
| `reactive.py` | the pure logic, no ROS: scan to points, potential field, free corridors, the command, the stuck detector |
| `arena2d.py` | the arena in 2D: a ray-cast `/scan`, distance to the nearest obstacle, a kinematic robot that runs `reactive.py` |
| `test_reactive.py` | 11 unit tests, including two whole runs in the 2D model |
| `avoid.py` | the node: steers on `/scan` and `/odom`, logs every scan to `results/NAME.csv`, prints a `RESULT` line |
| `avoid.launch.py` | one trial: a fresh estimation stack plus `avoid.py`; ends when `avoid.py` exits |
| `trials.sh` | round trips A to B to A, unattended; after a leg that does not reach its goal it walks the robot back with retry legs |
| `analyze.py` | scores runs on ground truth, adds the Nav2 runs, draws `figures/trials.png` |
| `results/` | my logs from four sessions and three single fresh-spawn legs: `ab*` (A to B), `ba*` (B to A), `apf_*`, `vfh_wall*`, `to_wall_2`, `stood_*`, the Nav2 tracks `nav2_w*.csv`, the RESULT lines in `trials.txt`, `extra.txt` (first session), `session2.txt`, `session3.txt` and `session4.txt`, and `analyze_output.txt` |

Name your own runs `my_...` so they do not overwrite mine.

## Steps

### 1. Run the unit tests

```bash
python3 -m pytest -q projects/p06_avoid-obstacles
```

Expected:

```
11 passed in 6.22s
```

The time depends on how busy the machine is. Check: `11 passed`; they need no ROS graph, so they pass with the simulator down. The two slowest are whole runs of the 2D model.

### 2. Try both methods in the 2D model

`arena2d.py` drives a kinematic robot (it walks exactly as commanded, no gait, no sensor noise, no delay) with the same
`reactive.step` the node uses, on a scan ray-cast from the arena geometry with the beam layout of `src/go2_nav_sim/config/scan.yaml`.

```bash
python3 projects/p06_avoid-obstacles/arena2d.py                                   # vfh, A to B, facing +x
python3 projects/p06_avoid-obstacles/arena2d.py --method apf                      # potential field, same start
python3 projects/p06_avoid-obstacles/arena2d.py --method apf --start -1 0 0 --goal 3 0
```

Expected:

```
reached after 46.7 s, path 12.62 m, min clearance 0.55 m, end (3.72, 2.93)
stuck after 61.3 s, path 6.71 m, min clearance 0.56 m, end (1.14, -1.92)
stuck after 33.2 s, path 0.93 m, min clearance 0.78 m, end (-0.19, 0.04)
```

The output is deterministic, so yours should match to the last digit. The second run ends between the brick box and the east pallet,
the third in front of the brick box with the goal straight behind it. Both are local minima of the potential field, explained
in [How the code works](#the-potential-field-and-its-local-minimum). Check: `stuck` in lines 2 and 3, `reached` in line 1.

Every value of `reactive.P` can be overridden with `--set KEY=VALUE`, which is how I tuned it: a run of the model takes a few
seconds, a Gazebo trial one to two minutes.

### 3. Start the simulator

Terminal 1:

```bash
ros2 launch go2_nav_sim sim.launch.py
```

Gazebo took one to two minutes to come up on my machine. Check, in terminal 2:

```bash
ros2 topic echo --once /odom_gt --field pose.pose.position
```

prints a position near x = 0, y = 0 (the robot on A). Mine printed x = 0.225, y = 0.022 after the robot had stood for about
six minutes: it creeps forward by about half a millimetre per second while standing.

### 4. Run one trial from A to B

```bash
ros2 launch projects/p06_avoid-obstacles/avoid.launch.py name:=my_ab1
```

The launch file starts `estimation.launch.py` (scan, lidar odometry, EKF), waits 10 s, then starts `avoid.py` with the goal B.
Expected, in between the estimation logs, for a robot that has just been spawned on A (my run `ab11`, the first trial after
starting the simulator):

```
[python3-4] [INFO] [...] [avoid]: vfh: goal (4.00, 3.00) in the world frame
[python3-4] [INFO] [...] [avoid]: start at (-4.44, -3.49, -1 deg)
[python3-4] RESULT REACHED method=vfh time=48.1s path=12.79m min_clearance=0.56m true_dist_to_goal=0.21m odom_err_end=0.10m
[INFO] [python3-4]: process has finished cleanly [pid ...]
```

then a `KeyboardInterrupt` traceback from `lidar_odom.py` as the launch shuts the estimator down, which is harmless. `time`
here runs from the first scan to the end; [Results](#results) uses a stricter definition. Everything after `time` is measured
on `/odom_gt`: the path walked, the smallest distance from the robot centre to an obstacle surface, how far from the goal it
really stopped, and how far `/odom` was from the truth at the end.

Expect one of two routes, and do not expect to predict which. A freshly spawned robot faces +x (0 degrees). Most of my
fresh-spawn legs walked east along the south side of the west pallet and then north between the west pallet and the brick
box, about 12.7 m: step 2's model predicts 12.62 m, and `ab11`, `ab17`, `ab21`, `ab31`, `ab41` and `ab42` took 12.71 to
12.80 m in the RESULT line. My seventh, `ab43`, started at (-4.46, -3.49, 2 degrees), the same pose as `ab41`, and went north
of the west pallet instead, 11.08 m in 39.2 s; a reader's fresh spawn at 2 degrees did the same (11.09 m). A later leg starts
wherever the previous one stopped, usually facing roughly west (-119 to -180 or +159 to +180 degrees; `ab1` faced 95), and
goes either way too: north on 14 of my 21 such legs.

The side is chosen about 3 s into a fresh-spawn leg (6 s after a turn from 180 degrees), when every one of my legs stood at
about (-3.8, -3.14) with a heading of 37 to 41 degrees. B then lies within 2.5 degrees of straight ahead, and the straight line
to it runs into the west end of the west pallet, so the bearing straight ahead is blocked. The nearest free bearings are about
0.3 rad to either side, and their costs (How the code works) are nearly equal. With the goal bearing g ≈ 0, the last
choice straight ahead (prev = 0), k_turn = 0.3 and k_prev = 0.5, a candidate t on either side costs

$$c(t) = |t - g| + k_\text{turn}|t| + k_\text{prev}|t - 0|, \qquad
c(\pm 0.3) = 0.3 + 0.3 \times 0.3 + 0.5 \times 0.3 = 0.54\ \text{rad} \quad (g = 0).$$

Two things move the costs apart. The goal bearing: for |t| > |g| a change Δg lowers the cost of the candidate on its side
and raises the other by the same amount, so the gap between the two changes twice as fast,

$$\frac{\partial\,[c(-t) - c(+t)]}{\partial g} = 2 \quad\Rightarrow\quad
2 \times 1^\circ \times \frac{\pi}{180^\circ} = 0.035\ \text{per degree of}\ g.$$

And which candidate is free: where t is beyond both g and prev every term grows with |t|, so

$$\frac{\partial c}{\partial |t|} = 1 + k_\text{turn} + k_\text{prev} = 1.8, \qquad
c(0.35) - c(0.28) = 0.07\ \text{rad} \times 1.8 = 0.13.$$

If the first free bearing is 0.28 rad on one side and 0.35 rad on the other, g has to be 0.13 / 0.035 = 3.6 degrees off
straight ahead before the farther side wins. At the scan that picks the side, B lay within 2.5 degrees of straight
ahead, worth at most 2.5 × 0.035 = 0.09, so the free candidates decided and the sign of g did not: in my 12 legs it did
not predict the side. The logged choice (column `th` of the CSV) jumps from 0 to +0.28 to +0.35 rad (north) or -0.28 to
-0.35 rad (south) on one scan. Which of those bearings is free depends on the 2-degree candidate grid, which turns with
the robot, and the gait swings the heading by 7 to 9 degrees peak to peak while walking straight ([project
4](../p04_go-to-pose/README.md) measured it), so the side depends on which step the robot is in when it gets there. A
third route exists: in three legs recorded in separate sessions (one first leg after a fresh spawn, and two legs that started at -171
and -174 degrees), the robot went east along the south side of the west pallet into the corner between the brick box and the east
pallet at about (1.1, -3.1), turned back to x = 0 and went north, 15.6 to 15.9 m in 61 to 65 s (one printed `time=60.9s
path=15.73m`). None of my 28 legs took it. All three are correct runs.

Check: `REACHED`, `true_dist_to_goal` below 0.4 m (the node stops when its own estimate is within 0.3 m, plus the odometry
error) and `min_clearance` above 0.5 m. Compare `time` and `path` with the route your robot took, not with my single run: about
12.7 m and 48 s south of the west pallet, 11 m and 40 s north of it.

The estimator is restarted on every trial on purpose: with an estimator that had run for 7 and 11 minutes, mostly with the robot
standing, my runs ended 0.25 m and 1.87 m away from where `/odom` placed them ([If it goes wrong](#if-it-goes-wrong)).

### 5. Walk back to A

```bash
ros2 launch projects/p06_avoid-obstacles/avoid.launch.py gx:=-4.5 gy:=-3.5 name:=my_ba1
```

My `ba12`, which started on B facing 25 degrees:

```
[python3-4] RESULT REACHED method=vfh time=60.4s path=15.94m min_clearance=0.56m true_dist_to_goal=0.28m odom_err_end=0.16m
```

Check: `REACHED`, usually with a path of about 14 to 16.5 m, longer than the path out (one of my legs found an 11.1 m route
north of the brick box). This leg often ends `STUCK` instead, east of the brick box and north of the east pallet (true
position x = 2.5 to 3.1, y = -1.1 to 0.1 in the nine stuck legs I know of, `true_dist_to_goal` about 7.8 m). That is a trap of the method, not a fault in your setup:
[Where the histogram gets trapped](#where-the-histogram-gets-trapped) explains it. How often it happens varies a lot: 4 of my
24 legs from B to A (`ba4`, `ba11`, `ba15`, `ba26`; none of the 6 in my fourth session), 1 of 6 and 5 of 6 for two readers. If yours ends `STUCK`,
walk on to A under a new name, so the stuck log is kept:

```bash
ros2 launch projects/p06_avoid-obstacles/avoid.launch.py gx:=-4.5 gy:=-3.5 name:=my_ba1_retry1
```

From the trap the second attempt starts facing north (about 110 degrees), and it reached A every time I or a reader tried
it; the two logged attempts walked 10.55 m and 10.93 m. Do not score the retry; step 7 scores `my_ba1`, the stuck leg, as a failure.

### 6. Run five round trips

```bash
bash projects/p06_avoid-obstacles/trials.sh 2 6
```

`trials.sh` runs legs `my_ab2`, `my_ba2`, ..., `my_ab6`, `my_ba6` with the launch commands of steps 4 and 5. Each trial starts
where the last one ended, so a leg that ends `STUCK` would leave the next one starting in the trap. The script therefore
repeats a leg that did not end `REACHED` under the name `..._retry1` (up to three times) until the robot is back on A or B,
which is what step 5 did by hand. My third session (`ab21` to `ba26`, run as `trials.sh 1 6`, then renamed) printed, in part:

```
== my_ba6
[python3-4] [INFO] [...] [avoid]: start at (3.77, 2.88, 26 deg)
[python3-4] RESULT STUCK method=vfh time=45.4s path=10.85m min_clearance=0.56m true_dist_to_goal=7.78m odom_err_end=0.04m
== my_ba6_retry1 (back to the start, do not score)
[python3-4] [INFO] [...] [avoid]: start at (2.68, -0.50, 114 deg)
[python3-4] RESULT REACHED method=vfh time=38.3s path=10.93m min_clearance=0.57m true_dist_to_goal=0.27m odom_err_end=0.04m
```

The 12 legs and one retry took 21 minutes of wall time. If three retries in a row fail, the script stops with
`no retry reached the goal`; walk the robot back with step 4 or 5 before running it again. That did not happen to me.

Check: one `start at` and one `RESULT` line per leg, each `RESULT` starting with `REACHED`, `STUCK` or `TIMEOUT`, and every
`STUCK` followed by a `_retry` leg that ends `REACHED`.

### 7. Score the trials and draw them

```bash
python3 projects/p06_avoid-obstacles/analyze.py --runs my_ab1 my_ab2 my_ab3 my_ab4 my_ab5 my_ab6 \
    my_ba1 my_ba2 my_ba3 my_ba4 my_ba5 my_ba6 --out figures/my_trials.png
```

prints one line per run plus the three Nav2 runs, and writes `figures/my_trials.png`. Mine are in [Results](#results). Leave
the `_retry` legs out. Every leg that ended more than 0.5 m from its goal (a `STUCK` leg) is scored in the table and drawn in
the right panel, with a `failure ...: gave up at` line; `--fail NAME ...` adds more runs to that panel, as in Results. A leg
that started more than 0.6 m from A (for a run to B) or B (for a run to A) is not an A-to-B or B-to-A run at all: it began
where an earlier leg gave up. `analyze.py` leaves it out of the table and prints, for example,
`skipped my_ab3: started at (2.53, -0.09), 7.81 m from A`. With `trials.sh` this should not happen; with a loop of your own
that does not retry, it does.
`analyze.py` uses only `/odom_gt`: a run starts when the robot has moved 5 cm from where it stood and ends when it last moved
5 cm from where it finished, so standing time at either end is not counted, for our runs and for Nav2 alike. The column
`start deg` is the true heading at the start, which explains most of the spread in time and path.

The Nav2 tracks are already in `results/nav2_w1.csv` to `nav2_w3.csv`. I extracted them from the mission bags of
[chapter 9](../../docs/09-state-estimation.md) with `--nav2-bags bags/w1 bags/w2 bags/w3` (which needs the 0.7 GB bags);
you do not need to repeat that.

Check: in each line `min clear m` is above 0.5 and `true miss m` below 0.4 for every run that reached its goal, about 7.8 m for
a `STUCK` leg, and no `skipped` line. Your mean time and path depend on how many of your legs took each route, so compare them
route by route with the table in Results. A leg from A of about 15.7 m and 61 to 65 s went into the corner between the brick
box and the east pallet and back north at x = 0 (step 4); the summary has only readers' numbers for that route, because none
of my 28 legs took it.

### 8. Make the potential field fail in Gazebo

Walk to a point 1.6 m in front of the brick box, then ask the potential field to reach the point straight behind it:

```bash
ros2 launch projects/p06_avoid-obstacles/avoid.launch.py gx:=-1.0 gy:=0.0 name:=my_to_wall
ros2 launch projects/p06_avoid-obstacles/avoid.launch.py gx:=3.0 gy:=0.0 method:=apf name:=my_apf_wall
```

Mine, from my two sessions (`results/extra.txt` and `results/session2.txt`, where each line starts with the run name):

```
to_wall [python3-4] RESULT REACHED method=vfh time=24.1s path=6.01m min_clearance=0.60m true_dist_to_goal=0.22m odom_err_end=0.07m
apf_wall [python3-4] RESULT STUCK method=apf time=35.0s path=2.97m min_clearance=0.76m true_dist_to_goal=3.21m odom_err_end=0.00m
to_wall_2 [python3-4] RESULT REACHED method=vfh time=20.6s path=4.99m min_clearance=0.57m true_dist_to_goal=0.27m odom_err_end=0.01m
apf_wall_2 [python3-4] RESULT STUCK method=apf time=34.7s path=3.28m min_clearance=0.76m true_dist_to_goal=3.21m odom_err_end=0.02m
```

The robot walked up to the box, stopped 0.76 to 0.80 m from its face and turned back and forth on the spot until the stuck rule
ended the run, 30 s after it last got 0.25 m closer. Check: `STUCK`, and the robot stands near x = -0.2, y = 0 (mine stopped
at (-0.20, -0.12) and (-0.20, -0.17); the 2D model of step 2 stopped at (-0.19, 0.04)). Then try the histogram from the same
spot:

```bash
ros2 launch projects/p06_avoid-obstacles/avoid.launch.py gx:=3.0 gy:=0.0 name:=my_vfh_wall
```

The result depends on the heading the potential field left the robot in, which is noise (its last turn flips from side to side).
Read the `start at` line:

| Start heading | What happens | My runs |
|---|---|---|
| south or straight at the box (-139, -76 and, for one reader, +6 degrees) | walks south past the end of the brick box into the corner between it and the east pallet, turns there, and ends `STUCK` (one run walked back north first) | `vfh_wall` (-76 degrees), `vfh_wall_2` (-139 degrees); a reader's run from +6 degrees chose -1.57 rad on its first scan, passed 0.06 m from the corner at (1.1, -2.9) and printed `RESULT STUCK method=vfh time=30.0s path=6.29m` |
| clearly north (about 90 degrees or more, for example 108 degrees) | walks north round the box and arrives, about 5.3 m in 19 s | none; one reader's run from 108 degrees printed `RESULT REACHED method=vfh time=18.9s path=5.27m` |

The sign of the heading is not the split: facing the box (near 0 degrees) the goal is dead ahead behind it, the two ends of
the box are about equally far off the goal bearing, and the south end won for the reader's +6 degrees. I have no runs
between +6 and +108 degrees. Both outcomes are correct behaviour of the code. Check: if it ends `STUCK`, the robot stands in or has passed through the corner
near (1.1, -2.9); if it ends `REACHED`, it went round the north end of the box. Section
[Where the histogram gets trapped](#where-the-histogram-gets-trapped) explains the trap.

### 9. Record a video

In another terminal, before a trial:

```bash
python3 projects/p05_sense-and-stop/record.py ~/p06_ab.mp4 --topic /spectator/cam/image_raw
```

and Ctrl-C it after the trial. It prints the frame count, at 10 frames per second of simulated time. It records everything
between the two key presses, including the 10 s the launch file waits for the estimator, so your count depends on when you
pressed them: mine was `599 frames` (59.9 s) for run `ab11`, started just before the launch and stopped as soon as the RESULT
line appeared. Use project 5's recorder, not `projects/common/record_cam.py`: on my loaded machine the common recorder kept 5
frames of the whole run. Speed it up 2.6 times:

```bash
ffmpeg -i ~/p06_ab.mp4 -vf "setpts=PTS/2.6,scale=960:-2" -r 15 -c:v libx264 -crf 28 -pix_fmt yuv420p -an ~/p06_ab_fast.mp4
```

Check: `ffprobe ~/p06_ab_fast.mp4` gives a duration of your frame count / 10 / 2.6 seconds (599 frames gave 23.2 s and 101 kB;
the committed `media/a_to_b_vfh.mp4`, 627 frames, gives 24.3 s). A recording with long waits before and after the trial comes
out longer; to fit it in 25 s, replace 2.6 with your recorded seconds / 25.

### 10. Stop

Every trial ends with zeros on `/cmd_vel`, so the robot is standing. Ctrl-C the simulator in terminal 1, then
`scripts/stop.sh`.

## How the code works

### From a scan to points

```python
def valid_returns(ranges, angle_min, angle_inc, range_min, range_max):
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    return r[ok], a[ok]
```

As in project 5: beam i points at `angle_min + i * angle_increment` in `base_footprint` (x forward, y left), `inf` means no
return, and values outside `[range_min, range_max]` are unusable. Here the whole 360 degrees is used: 901 beams, 0.4 degrees
apart. `range_min` is 0.4 m, so anything closer than 0.4 m to the scan origin is invisible. Both methods below keep the robot
centre at least 0.5 m from everything for that reason.

### The potential field and its local minimum

```python
def apf_direction(r, a, g, angle_inc, p=P):
    att = p['k_att'] * np.asarray(g) / max(math.hypot(*g), 1e-9)
    near = r < p['d0']
    d, b = r[near], a[near]
    mag = p['k_rep'] * (1 / d - 1 / p['d0']) / d ** 2 * angle_inc
    f = att - np.array([np.sum(mag * np.cos(b)), np.sum(mag * np.sin(b))])
    return math.atan2(f[1], f[0])
```

The pull has constant size `k_att` and points at the goal `g` (in the robot frame). Each return at distance d < d0 pushes
straight away from itself with

    |push| = k_rep (1/d - 1/d0) / d²

which is minus the gradient of Khatib's potential ½ k_rep (1/d - 1/d0)². Each beam's push is multiplied by its angular
width, so a wall pushes as hard at 0.4 degree spacing as at 1 degree. With d0 = 1.5 m and k_rep = 1.0 a
wall starts to matter 1.5 m away and the push grows like 1/d³ close to it.

The robot walks along the sum. A local minimum is a place where the sum is zero. With the goal straight behind the brick box,
the pull is +x and, by symmetry, so is the whole push, reversed: the y parts of the push from the upper and lower halves of the
face cancel. At some distance the two are equal. In my Gazebo run `apf_wall` the robot reached that point 0.76 m from the face
and stopped making progress. The direction of a near-zero sum is set by noise, so the log shows it flipping from side to side:

```
t       x      y      v     w      th
20.06  -0.18   0.07   0.00  -0.50  -2.65
27.64  -0.21  -0.10   0.00   0.50   2.60
```

(columns `t, gt_x, gt_y, v, w, th` of `results/apf_wall.csv`). The second failure in step 2, between the brick box and the
east pallet, is the same balance with two obstacles: their pushes cancel the pull in a gap of 0.86 m between corners. Nothing in the
field says which way round is shorter, so the method has no way out by itself. The unit test
`test_apf_symmetric_wall_points_straight_at_it` checks the symmetric case: the direction comes out as exactly 0.

### Free corridors (the histogram)

```python
def free_directions(r, a, look, r_safe, n_dir):
    t = np.linspace(-math.pi, math.pi, n_dir, endpoint=False)
    rel = a[None, :] - t[:, None]
    along, side = r * np.cos(rel), np.abs(r * np.sin(rel))
    blocked = ((along > 0) & (along < look) & (side < r_safe)).any(axis=1)
    return t, ~blocked
```

For each of 180 candidate bearings t (2 degrees apart), each return is split into a distance along t and a distance across it.
The bearing is blocked if any return lies ahead within `look` = 2.0 m and closer than `r_safe` = 0.55 m to the centre line:
the robot, walking that way, would pass within 0.55 m of it. That is the polar histogram of VFH reduced to a yes or no per
bearing, with the robot's width built in (Nav2's footprint radius for this robot is 0.33 m, `src/go2_nav_sim/config/nav2_params.yaml`, which
leaves 0.22 m of margin). It is a matrix of 180 × up to 901 numbers per scan: 7.2 to 7.6 ms per call in two measurements on my loaded machine (it depends on the machine), with a scan every 100 ms.

```python
def vfh_direction(r, a, g, prev=None, p=P):
    dist = math.hypot(*g)
    t, free = free_directions(r, a, min(p['look'], dist), p['r_safe'], int(p['n_dir']))
    if not free.any():
        return None
    ang = lambda x: np.abs(np.arctan2(np.sin(t - x), np.cos(t - x)))
    cost = ang(math.atan2(g[1], g[0])) + p['k_turn'] * np.abs(t) + (0 if prev is None else p['k_prev'] * ang(prev))
    cost[~free] = np.inf
    return float(t[np.argmin(cost)])
```

Of the free bearings it takes the cheapest:

$$c(t) = |t - g| + k_\text{turn}\,|t| + k_\text{prev}\,|t - t_\text{prev}|,$$

with g the goal bearing and t_prev the last choice, all angles in rad and wrapped to (-π, π].

The second term prefers what is already ahead (k_turn = 0.3), the third keeps the last choice (k_prev = 0.5). The look-ahead
is cut to the distance to the goal, so a wall behind the goal does not block it. Without the third term my first Gazebo version
flipped between two gaps of nearly the same cost (chosen bearing +1.75 rad, then -2.83 rad, then back) and turned on the spot
until it was declared stuck after 25 s. `step()` takes the last choice in world coordinates and turns it into the robot frame,
so the choice survives the robot turning. Choosing a corridor 0.55 m wide also closes the 0.86 m gap between the brick box and
the east pallet, which is where the potential field got caught.

The look-ahead mattered most in tuning. On six starts around A (±0.3 m, ±20 degrees) the 2D model reached B six times with
`look` 1.5, 2.0 and 2.5 m, but with 1.5 m it went south round the west pallet on three of them (15.5 to 15.8 m), and with 2.0 m it
took the 11 m route on five.

### From a direction to a command

```python
def command(th, front, p=P):
    if th is None:
        return 0.0, p['w_max']
    w = max(-p['w_max'], min(p['w_max'], p['k_w'] * th))
    brake = min(1.0, max(0.0, (front - p['stop']) / (p['slow'] - p['stop'])))
    return p['v_max'] * max(0.0, math.cos(th)) * brake, w
```

Both methods give a bearing th in the robot frame. The robot turns towards it at w = 1.2 th, limited to CHAMP's 0.5 rad/s, and
walks at 0.3 m/s × cos th: full speed when th = 0, nothing when the direction is 90 degrees or more to the side. `front` is the
nearest return within ±35 degrees of straight ahead; the speed falls linearly from full at 1.2 m to zero at 0.5 m. CHAMP keeps
walking on the last command, so the node sends a command on every scan and five zeros at the end.

### Placing the goal, and the stuck rule

```python
if self.anchor is None:                                  # once: where the odom frame sits in the world
    self.anchor, self.t0 = reactive.compose(self.gt, reactive.inverse(self.odom)), t
pose = reactive.compose(self.anchor, self.odom)
```

The goal is given in the world frame, `/odom` starts wherever the estimator was started. On the first scan, the node takes the
true pose from `/odom_gt` once and computes the transform T = T_world_base · T_odom_base⁻¹ that places the odom frame in the
world. From then on the pose is T · `/odom`. This is the same shortcut `go_to_goal.py` takes to start AMCL (top-level README). After that `/odom_gt` is
only logged. Without a map nothing corrects the odometry, so its error goes straight into where the robot stops
(`odom_err_end` in the RESULT line).

```python
def stuck(self, t, dist):
    if self.t_best is None or dist < self.best - self.eps:
        self.best, self.t_best = dist, t
    return t - self.t_best > self.window
```

The run is declared stuck when the distance to the goal has not dropped 0.25 m below its best value for 30 s. This cannot
tell a local minimum from a long detour that first leads away from the goal. With a 20 s window the 2D model declared a run
stuck that would have arrived (from (-1, 0) to (3, 0) with `look` = 1.5 m it gave up after 26.6 s; with 30 s it arrives after
35.7 s, `--start -1 0 0 --goal 3 0 --set look=1.5`); 30 s was enough for the detours in this arena.

## Results

Three sessions on a shared machine running other simulators. First session (`ab1` to `ba7`, `apf_*`, `vfh_wall`): load average
44 to 75 on 32 cores from `uptime` at the start and the end, Gazebo real-time factor 0.98 from `gz stats`. Second session
(`ab11` to `ba16`, `ab17`, `*_2`): load average 30 to 61; I did not measure the real-time factor. Third session (`ab21` to
`ba26`, one `trials.sh 1 6` right after starting the simulator, then renamed from `my_*`): load average 87 to 119. Fourth
session (`ab31` to `ba36`, the same way, 12 legs in 15.5 minutes of wall time) and three single legs `ab41` to `ab43`, each
right after a fresh start of the simulator: load average 4.1 at 04:24, before the first of them, and 10 to 32 (1, 5 and
15 minute averages) right after the last, so other simulations started during them. All times are simulated seconds. Simulator only, a fresh
estimator for every leg, method `vfh` unless the run name starts with `apf`. `ab11`, `ab17`, `ab21`, `ab31` and `ab41` to
`ab43` were the first legs after starting the simulator. Table from

```bash
python3 projects/p06_avoid-obstacles/analyze.py --runs ab1 ab2 ab3 ab4 ab6 ab7 ab11 ab12 ab13 ab14 ab15 ab16 ab17 \
    ab21 ab22 ab23 ab24 ab25 ab26 ab31 ab32 ab33 ab34 ab35 ab36 ab41 ab42 ab43 apf_ab1 \
    ba1 ba2 ba3 ba4 ba5 ba7 ba11 ba12 ba13 ba14 ba15 ba16 ba21 ba22 ba23 ba24 ba25 ba26 \
    ba31 ba32 ba33 ba34 ba35 ba36 --fail ba4 ba15 apf_wall_2 vfh_wall_2
```

(full output in `results/analyze_output.txt`; the RESULT lines in `results/trials.txt`, `results/extra.txt`,
`results/session2.txt`, `results/session3.txt` and `results/session4.txt`; `ba11` and `ba26` reach the failure panel without `--fail` because they
missed). Start is the true heading on the first scan; route says which way the robot went:

| Run | Goal | Start (deg) | Route | Result | Time (s) | Path (m) | Min clearance (m) | True miss (m) | /odom error at end (m) |
|---|---|---|---|---|---|---|---|---|---|
| ab1 | B | 95 | north of west pallet | reached | 38.6 | 10.97 | 0.57 | 0.27 | 0.06 |
| ab2 | B | -180 | north of west pallet | reached | 40.0 | 10.94 | 0.57 | 0.27 | 0.11 |
| ab3 | B | -161 | north of west pallet | reached | 39.8 | 10.85 | 0.57 | 0.31 | 0.06 |
| ab4 | B | -150 | north of west pallet | reached | 40.2 | 10.87 | 0.57 | 0.32 | 0.05 |
| ab6 (video) | B | -122 | south of west pallet | reached | 49.2 | 12.57 | 0.57 | 0.29 | 0.13 |
| ab7 | B | -169 | north of west pallet | reached | 39.5 | 10.83 | 0.57 | 0.31 | 0.03 |
| ab11 (fresh spawn) | B | -1 | south of west pallet | reached | 47.4 | 12.67 | 0.56 | 0.21 | 0.10 |
| ab12 | B | -126 | north of west pallet | reached | 40.9 | 10.91 | 0.57 | 0.27 | 0.02 |
| ab13 | B | -162 | north of west pallet | reached | 41.1 | 10.98 | 0.57 | 0.26 | 0.12 |
| ab14 | B | -153 | north of west pallet | reached | 40.7 | 10.84 | 0.57 | 0.30 | 0.11 |
| ab15 | B | 159 | north of west pallet | reached | 39.7 | 11.08 | 0.57 | 0.29 | 0.07 |
| ab16 | B | -128 | north of west pallet | reached | 40.7 | 10.97 | 0.57 | 0.25 | 0.09 |
| ab17 (fresh spawn) | B | 3 | south of west pallet | reached | 46.8 | 12.63 | 0.56 | 0.25 | 0.08 |
| ab21 (fresh spawn) | B | 2 | south of west pallet | reached | 47.8 | 12.61 | 0.57 | 0.26 | 0.04 |
| ab22 | B | -119 | south of west pallet | reached | 51.5 | 12.91 | 0.56 | 0.13 | 0.23 |
| ab23 | B | -168 | south of west pallet | reached | 50.8 | 12.78 | 0.56 | 0.26 | 0.09 |
| ab24 | B | -120 | south of west pallet | reached | 49.7 | 12.64 | 0.57 | 0.23 | 0.21 |
| ab25 | B | -171 | north of west pallet | reached | 40.5 | 10.95 | 0.57 | 0.26 | 0.03 |
| ab26 | B | -165 | north of west pallet | reached | 40.9 | 10.96 | 0.57 | 0.29 | 0.06 |
| ab31 (fresh spawn) | B | 1 | south of west pallet | reached | 47.7 | 12.70 | 0.57 | 0.24 | 0.13 |
| ab32 | B | -179 | north of west pallet | reached | 40.7 | 11.01 | 0.57 | 0.28 | 0.03 |
| ab33 | B | -177 | south of west pallet | reached | 48.5 | 12.60 | 0.56 | 0.26 | 0.04 |
| ab34 | B | 179 | south of west pallet | reached | 48.4 | 12.65 | 0.57 | 0.25 | 0.10 |
| ab35 | B | 180 | south of west pallet | reached | 48.9 | 12.74 | 0.56 | 0.24 | 0.07 |
| ab36 | B | -177 | north of west pallet | reached | 40.5 | 10.97 | 0.57 | 0.25 | 0.03 |
| ab41 (fresh spawn) | B | 2 | south of west pallet | reached | 47.5 | 12.69 | 0.56 | 0.25 | 0.12 |
| ab42 (fresh spawn) | B | -0 | south of west pallet | reached | 46.9 | 12.61 | 0.56 | 0.21 | 0.10 |
| ab43 (fresh spawn) | B | 2 | north of west pallet | reached | 38.5 | 10.98 | 0.57 | 0.24 | 0.07 |
| ba1 | A | 25 | east side, south wall | reached | 58.6 | 15.73 | 0.56 | 0.36 | 0.14 |
| ba2 | A | 31 | east side, south wall | reached | 59.8 | 15.94 | 0.57 | 0.33 | 0.18 |
| ba3 | A | 22 | east side, south wall | reached | 58.9 | 15.94 | 0.57 | 0.23 | 0.18 |
| ba4 | A | 26 | turned back north | stuck | 43.6 | 10.94 | 0.56 | 7.79 | 0.03 |
| ba5 | A | 63 | east side, south wall | reached | 59.2 | 15.94 | 0.57 | 0.32 | 0.12 |
| ba7 | A | 24 | east side, south wall | reached | 64.2 | 16.57 | 0.57 | 0.31 | 0.02 |
| ba11 | A | 9 | turned back north | stuck | 44.2 | 11.27 | 0.56 | 7.84 | 0.02 |
| ba12 | A | 25 | east side, south wall | reached | 59.0 | 15.84 | 0.56 | 0.28 | 0.16 |
| ba13 | A | 33 | east side, south wall | reached | 60.1 | 16.01 | 0.56 | 0.27 | 0.08 |
| ba14 | A | 27 | east side, south wall | reached | 61.3 | 16.14 | 0.57 | 0.36 | 0.07 |
| ba15 | A | 27 | turned back north | stuck | 44.2 | 10.82 | 0.58 | 7.78 | 0.02 |
| ba16 | A | 19 | east side, south wall | reached | 58.9 | 15.79 | 0.57 | 0.36 | 0.19 |
| ba21 | A | 24 | into the trap, back north, north of brick box | reached | 57.5 | 14.24 | 0.57 | 0.28 | 0.17 |
| ba22 | A | 0 | east side, south wall | reached | 59.5 | 15.97 | 0.56 | 0.31 | 0.16 |
| ba23 | A | 22 | north of brick box | reached | 41.9 | 11.13 | 0.58 | 0.30 | 0.18 |
| ba24 | A | 10 | east side, south wall | reached | 58.4 | 15.76 | 0.56 | 0.29 | 0.13 |
| ba25 | A | 27 | east side, south wall | reached | 59.5 | 15.82 | 0.56 | 0.34 | 0.21 |
| ba26 | A | 26 | turned back north | stuck | 43.8 | 10.73 | 0.56 | 7.78 | 0.04 |
| ba31 | A | 20 | east side, south wall | reached | 59.1 | 15.85 | 0.57 | 0.36 | 0.12 |
| ba32 | A | 20 | east side, south wall | reached | 58.7 | 15.83 | 0.58 | 0.39 | 0.15 |
| ba33 | A | 22 | east side, south wall | reached | 58.6 | 15.84 | 0.56 | 0.35 | 0.11 |
| ba34 | A | 22 | east side, south wall | reached | 58.2 | 15.75 | 0.56 | 0.36 | 0.11 |
| ba35 | A | 22 | east side, south wall | reached | 58.7 | 15.73 | 0.56 | 0.38 | 0.14 |
| ba36 | A | 17 | east side, south wall | reached | 58.7 | 15.82 | 0.57 | 0.38 | 0.12 |
| apf_ab1 (potential field) | B | 180 | north of west pallet | reached | 57.7 | 12.29 | 0.58 | 0.26 | 0.13 |
| Nav2 w1 (map, AMCL) | B | | north of west pallet | succeeded | 50.9 | 11.31 | 0.62 | 0.25 | |
| Nav2 w2 | B | | north of west pallet | succeeded | 51.5 | 11.37 | 0.62 | 0.21 | |
| Nav2 w3 | B | | | succeeded | 79.4 | 13.54 | 0.51 | 0.34 | |

Summary, split by route because the mean of a mix of routes says only how often each route came up:

| | Success | Time (s) | Path (m) | Min clearance (m) | True miss (m) |
|---|---|---|---|---|---|
| Reactive (vfh), A to B, all | 28 of 28 | 38.5 to 51.5, mean 44.1 | 10.83 to 12.91, mean 11.75 | 0.56 to 0.57 | 0.13 to 0.32 |
| of which north of the west pallet | 15 | 38.5 to 41.1, mean 40.2 | 10.83 to 11.08, mean 10.94 | 0.57 | 0.24 to 0.32 |
| of which south of the west pallet | 13 | 46.8 to 51.5, mean 48.5 | 12.57 to 12.91, mean 12.68 | 0.56 to 0.57 | 0.13 to 0.29 |
| of which into the corner by the east pallet, back north at x = 0 | 0 (readers: 3) | readers: 61 to 65 (RESULT line) | readers: 15.70 to 15.85 (RESULT line) | readers: 0.53 in one leg | |
| Reactive (vfh), B to A, all | 20 of 24 | 41.9 to 64.2, mean 58.4 | 11.13 to 16.57, mean 15.58 | 0.56 to 0.58 | 0.23 to 0.39 |
| of which along the south wall | 18 | 58.2 to 64.2, mean 59.4 | 15.73 to 16.57, mean 15.90 | 0.56 to 0.58 | 0.23 to 0.39 |
| of which north of the brick box | 2 | 41.9 and 57.5 | 11.13 and 14.24 | 0.57 to 0.58 | 0.28 to 0.30 |
| Nav2 with the map, A to B | 3 of 3 | 50.9 to 79.4 | 11.31 to 13.54 | 0.51 to 0.62 | 0.21 to 0.34 |

![Three arena plots. Left: twenty-eight reactive runs from A to B, true paths in black with the odometry estimate dashed in blue, and three Nav2 runs in amber; fifteen reactive runs follow nearly the Nav2 route north of the west pallet and above the brick box, thirteen go east along the south side of the west pallet and then north between it and the brick box. Middle: twenty reactive runs from B to A; eighteen go south past the east side of the brick box and the east pallet and then west along the south wall, one goes from B straight to the north-east corner of the brick box and west above it, one goes south to east of the brick box, turns back north and then west above it. Right: six failures in black, told apart by line style, each ending in a cross: ba4, ba15, ba11 and ba26 turning back north beside the east pallet and stopping east of the brick box, apf_wall_2 stopping in front of the brick box, vfh_wall_2 walking into the corner between the brick box and the east pallet and back north to where it started](figures/trials.png)

<video controls muted playsinline src="media/a_to_b_vfh.mp4"></video>

The video is run `ab6` from the spectator camera, 62.7 s of simulated time sped up 2.6 times to 24.3 s (step 9). It took the
route south of the west pallet and then north between the west pallet and the brick box, the route six of my seven
fresh-spawn legs took.

What the numbers say:

- From A to B the reactive navigator arrived in all 28 of my runs, by one of two routes. Fifteen took almost the route Nav2
  plans on the map, north of the west pallet (10.83 to 11.08 m against Nav2's 11.31 and 11.37 m in w1 and w2). Thirteen went
  south of the west pallet (12.57 to 12.91 m): six of my seven legs that started on a freshly spawned robot facing +x, and
  seven that started facing -119 to +179 degrees through 180. The 2D model takes the south route from the fresh spawn (step 2,
  12.62 m), but `ab43` went north from the same pose as `ab41`, and the later legs, facing roughly west, split 14 north to
  7 south.
  The start heading does not decide the route. All legs reach the same point, about (-3.8, -3.14) facing B, where the bearing
  straight to B is blocked by the end of the west pallet and the free bearings 0.3 rad left and right cost almost the same
  (step 4); the heading sway of the gait tips it. Readers also saw a third route, into the corner by the east pallet and back
  north at x = 0 (15.7 to 15.9 m), which none of my legs took. Without a plan the route is decided by small differences on
  the way, so the mean time and path of a set of trials depend on how many legs happened to take each route.
- On the north route it was faster than Nav2: 38.6 to 41.1 s against 50.9 and 51.5 s. Nav2's controller is set to
  `desired_linear_vel: 0.25` m/s (`src/go2_nav_sim/config/nav2_params.yaml`) and slows down in turns tighter than 0.9 m radius
  (`use_regulated_linear_velocity_scaling`); this node walks at 0.3 m/s whenever the way ahead is clear.
- The minimum clearance was 0.56 to 0.58 m in every one of my 52 reactive legs: the robot always passed one obstacle about as
  close as the corridor half-width (0.55 m) allows. A reader's leg on the corner route reached 0.53 m. The half-width is
  tested along the chosen bearing, not along the path the body walks: the robot turns onto a new bearing at no more than
  0.5 rad/s while it keeps walking, so it cuts the inside of each turn by a few centimetres. Step 7 checks for more than
  0.5 m for that reason. Nav2 kept 0.62 m in w1 and w2 and 0.51 m in w3. Measured from the robot centre; with the 0.33 m
  footprint radius the closest the body came was about 0.23 m.
- B to A is usually about 5 m longer than A to B. The robot arrives on B facing 0 to 63 degrees, and from those headings 18
  of my 20 B-to-A legs that arrived went south down the east side of the arena and west along the south wall (15.73 to
  16.57 m). Two went north of the brick box instead: `ba23` straight from B (11.13 m, the shortest leg back), and `ba21`,
  which first walked south to (2.29, -0.09), into the trap below, then turned back north and went west above the box
  (14.24 m). Readers had legs north of the box as well (14.45, 14.62 and 14.70 m; the 14.70 m one also turned back at about
  (2.3, -0.2)). In the 2D model,
  `arena2d.py --start 3.75 2.9 25 --goal -4.5 -3.5` gives 15.63 m, while the same start facing west (`--start 4 3 180`)
  gives 10.89 m.
- The robot stopped 0.13 to 0.39 m from the goal: the 0.3 m tolerance on its own estimate plus an odometry error of 0.02 to
  0.23 m. Nav2 has the same kind of tolerance (0.25 m) and corrects its odometry with AMCL; this node cannot, and over longer
  routes the error would grow ([project 3](../p03_move-in-shapes/README.md) measures the drift).
- The one potential-field run from A to B (`apf_ab1`) arrived, although the 2D model of step 2 predicted a stall between the
  brick box and the east pallet. The Gazebo run started facing 180 degrees (it had just walked back to A); the model from that
  pose (`--method apf --start -4.26 -3.62 180`) also arrives, after 11.49 m. The local minimum is there, but the robot only
  falls into it from some starting headings.
- Four of my 24 B-to-A legs ended in the same trap east of the brick box (`ba4`, `ba11`, `ba15`, `ba26`): one or two in each
  of the first three sessions, none of 6 in the fourth. Readers got 5 of 6 and 1 of 6 in one session each. So the trap is common from B, and how
  common changes from session to session; 24 legs do not pin it down.
  That is why `trials.sh` retries.

### Where the histogram gets trapped

All the failures in the right panel of the figure are traps: places where every free bearing points away from the goal and
the cheapest one changes as the robot turns.

- `ba4`, 29 s into the run, beside the east pallet at (3.7, -3.1). In `ba3` the robot stood in the same place (3.71, -3.04) and
  chose a bearing of -40 degrees, round the east pallet's south-east corner; 4.5 s later it was walking west below it. In
  `ba4` it chose -49 degrees, then, half a second later, +91 degrees: the corridor round the corner and the corridor back north
  cost almost the same, a few degrees of heading tipped it, and `k_prev` then held it on the way back. It walked north into
  the space between the brick box's east face and the east pallet, where the brick box blocks the way to A, and turned there
  until the stuck rule ended the run at (2.52, -0.12). `ba11`, `ba15` and `ba26` did the same and gave up at (2.48, 0.06),
  (2.63, -0.41) and (2.69, -0.53). `ba21` walked into the same space (lowest point (2.29, -0.09) after 16.8 s) but turned
  north there and got out round the north end of the box.
- `vfh_wall` and `vfh_wall_2` started where the potential field gave up, facing south (-76 and -139 degrees). Both walked south
  past the end of the brick box into the corner between it and the east pallet (closed to the histogram, since
  0.86 m < 2 × 0.55 m) and turned there. In `vfh_wall` the chosen bearing went -2.83, -1.57, -0.49, -2.79 rad over 7.5 s and the
  run ended in the corner at (1.18, -2.89); `vfh_wall_2` turned in the corner at (1.14, -2.91) after 13 s, walked back north and
  ended where it had started, at (-0.02, -0.12). From a start facing north the histogram goes round the north end of the box
  instead and arrives, as the 2D model does from (-1, 0) facing +x ([Try this](#try-this), exercise 2).
- `apf_wall` and `apf_wall_2` are the potential-field minimum, explained above.

A reactive method sees only the current scan. It cannot know that a corner is closed until it is in it, and it has no memory
of where it has been, so it can walk back into the same place. Nav2 plans on the whole map and does not have this problem in
this arena; that is the price of having no map.

## Try this

1. Halve the push and predict where the potential field stalls in front of the brick box.

   ```bash
   python3 projects/p06_avoid-obstacles/arena2d.py --method apf --start -1 0 0 --goal 3 0 --set k_rep=0.5
   ```

   Answer: `stuck after 33.2 s, path 1.07 m, min clearance 0.66 m, end (-0.07, 0.02)`, against 0.78 m with k_rep = 1.0. Halving
   the gain moves the balance only 12 cm closer, because near the wall the push grows like 1/d³: a small step closer makes up
   for a factor of two.

2. Move the goal 1 m to the side and show that the minimum needs symmetry.

   ```bash
   python3 projects/p06_avoid-obstacles/arena2d.py --method apf --start -1 0 0 --goal 3 1
   ```

   Answer: `reached after 21.4 s, path 5.45 m, min clearance 0.63 m, end (2.82, 1.23)`. The pull now points at the upper end of
   the box, the push no longer cancels its sideways part, and the robot slides off the end. For comparison, the histogram from
   the original start, `--start -1 0 0 --goal 3 0` without `--method`, gives
   `reached after 19.5 s, path 5.54 m, min clearance 0.56 m, end (2.85, 0.24)`.

3. Show that the start heading picks the route. Run the histogram from B to A facing west and facing +25 degrees:

   ```bash
   python3 projects/p06_avoid-obstacles/arena2d.py --start 4 3 180 --goal -4.5 -3.5
   python3 projects/p06_avoid-obstacles/arena2d.py --start 3.75 2.9 25 --goal -4.5 -3.5
   ```

   Answer: `reached after 37.5 s, path 10.89 m` and `reached after 58.8 s, path 15.63 m`. The second matches the Gazebo runs
   from B to A along the south wall (15.73 to 16.57 m). Then do it in Gazebo: turn the robot on B to face west before a B-to-A leg (project 4's
   controller, or `ros2 topic pub` on `/cmd_vel` followed by a zero), and the route should be the 11 m one north of the brick box.
   I did not run this last part.

## If it goes wrong

| Symptom | Cause | Fix |
|---|---|---|
| `odom_err_end` of several tenths of a metre or more; the robot stops far from the goal or wanders near it and ends `STUCK` | The estimator had been running for minutes while the robot stood. In my first two runs it had run 7 and 11 minutes: `/odom` ended 0.25 m and 1.87 m from the truth (`results/stood_7min.csv`, `stood_11min.csv`). After about six minutes standing, `/odom` gave a heading of 18.4 degrees while the true heading was 2.3 degrees, and in the 7-minute run the estimated heading jumped 0.41 rad in 0.09 s as the gait started. Anchoring removes a constant offset, but the position estimate kept drifting during the run: in the 11-minute run the estimated direction of travel was 10 to 27 degrees off the estimated heading, while the true direction of travel stayed within 8 degrees of the true heading. My guess is that the lidar odometry's local map was built while the heading drifted, so later scans match a smeared map; I did not confirm this | Restart the estimator just before each trial. `avoid.launch.py` does this; with it, `odom_err_end` was 0.02 to 0.23 m in my 52 scored legs. A reader measured up to 0.31 m. The true miss can be as large as the 0.3 m tolerance plus this error, so with an error of 0.3 m a `REACHED` run can miss by more than step 4's 0.4 m |
| The next trial starts far from A or B (`start at` line), walks only 3 to 4 m, and `analyze.py` prints `skipped ...: started at` | The previous leg ended `STUCK` or `TIMEOUT` and left the robot where it gave up (my `ab5` after `ba4`); a plain loop of launches does not notice | Use `trials.sh` (step 6), which retries, or after a `STUCK` send the robot to the start with one more launch under a new name (step 5). `analyze.py` already leaves the off-start leg out |
| A leg from B to A ends `STUCK` with `true_dist_to_goal` about 7.8 m | The trap east of the brick box ([Where the histogram gets trapped](#where-the-histogram-gets-trapped)); 4 of my 24 legs, 5 of 6 for one reader | Nothing is broken. Keep the log, walk on to A as `..._retry1` (step 5), score the stuck leg as a failure |
| The robot stops facing an obstacle and never turns, in the 2D model or in Gazebo | Potential field with a push too weak for the brake: the brake stops forward motion at `stop` before the push is strong enough to turn the robot. My first parameters (k_rep = 0.06, d0 = 1.2, stop = 0.55) stopped the model 0.55 m from the south-west corner of the west pallet: `--method apf --set k_rep=0.06 d0=1.2 stop=0.55` gives `stuck after 39.8 s, path 2.24 m, ... end (-2.66, -2.26)` | Raise `k_rep` (1.0 is the default) or lower `stop`, and check in `arena2d.py` first |
| The robot turns left and right on the spot in open space | The histogram flips between two corridors of nearly equal cost; with `k_prev` = 0 my first Gazebo version did this and was declared stuck after 25 s | Keep `k_prev` above 0 (0.5 default) |
| The recorder writes only a few frames (`... .mp4: 5 frames`) | `projects/common/record_cam.py` subscribes best effort; on a loaded machine most 960 × 540 images were dropped | Use `projects/p05_sense-and-stop/record.py`, which subscribes reliable (627 frames for the same kind of run) |
| A `KeyboardInterrupt` traceback from `lidar_odom.py` and `process has died ... exit code -2` at the end of every trial | The launch shuts the estimator down with SIGINT when `avoid.py` exits, and `lidar_odom.py` does not catch it | Harmless: the trial's RESULT line is already printed and the log written |
| `UserWarning: Unable to import Axes3D` when running `analyze.py` | Two matplotlib installs on my machine (system and user); this script draws only 2D plots | Harmless |
| `avoid.py` logs its goal line and nothing more | No `/scan`, `/odom` or `/odom_gt` yet: the simulator is not up, or you ran `avoid.py` alone without the estimation stack | Use the launch file, or start `estimation.launch.py` yourself and wait for its `pose=` lines |
