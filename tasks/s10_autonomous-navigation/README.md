# Stage 10: autonomous navigation

By the end of this stage the Go2 walks to a goal with Nav2 in seven rooms of increasing difficulty (in the L-shaped
corridor in 12 of 12 runs on a map that draws the corner block as an outline, 10.06; 14 of 24 on the filled block it had before), replans around a box that appears in its way, refuses goals it cannot reach, stops
when a goal is cancelled, gives way to a keyboard, follows waypoints, patrols (13 of 13 patrols on an outline map, 10.13), comes back to its start, and still arrives when the room no longer matches its map. Every number below
is the true pose from the simulator (`/odom_gt`); the robot itself only uses its lidar-inertial odometry and AMCL.

Run everything (about 2 h on a loaded machine; each task starts and stops its own stack):

```bash
cd go2-nav-sim && source env.sh
python3 tasks/s10_autonomous-navigation/run.py all        # or one task: run.py 10.04
python3 tasks/s10_autonomous-navigation/plot.py           # figures/ from results/runs/
python3 -m pytest -q tasks/s10_autonomous-navigation/tests
```

| Task | Capability | Status | Key number | Where it lives |
|---|---|---|---|---|
| 10.01 | A to B, empty room | verified | 3/3, 22.8 s, ≤ 0.32 m | here, `room` |
| 10.02 | around one obstacle | verified | 3/3, 26.2 s, clearance 0.77 m | here, `one_obstacle` |
| 10.03 | several obstacles | verified | 3/3, 39.8 s | here, `obstacles` |
| 10.04 | narrow passage (1.0 m) | verified | 3/3, clearance 0.44 m | here, `narrow_passage` |
| 10.05 | doorway | verified | 3/3, 42.4 s | here, `doorway` |
| 10.06 | corner | verified | 12/12 in two batches of 6, 33 to 34 s, ≤ 0.26 m, AMCL RMSE ≤ 0.10 m, on the map `corner_outline`; with the filled block 14/24 (AMCL jumped into the block in every abort) | here, `corner` on `corner_outline` |
| 10.07 | connected rooms | verified | 3/3, 63.1 s | here, `rooms` |
| 10.08 | replan when blocked | verified | 3/3, clear plan 0.59 to 1.06 s after the box | here, `room` + spawned box |
| 10.09 | reject an unreachable goal | verified | status 6 for both, 16.9 and 22.1 s | here, `one_obstacle` |
| 10.10 | cancel a goal | verified | 3/3, still after ≤ 0.55 s, ≤ 0.064 m | here, `room` |
| 10.11 | manual override | verified | key to `/cmd_vel` 60 ms, Nav2 back 0.62 s | [project 11](../../projects/p11_command-arbitration/) re-run |
| 10.12 | waypoints | verified | 3/3, no waypoint missed, ≤ 0.28 m | here, `obstacles` |
| 10.13 | patrol | verified | 13/13 patrols on the outline arena map (`results/pooled.json`), 154 to 179 s, ≤ 0.37 m at A, AMCL ≤ 0.24 m off; the filled map failed 1 of 8 earlier, not reproduced in 4 runs | [project 13](../../projects/p13_behaviour-trees/README.md#task-4-write-a-patrol-tree) re-run, `arena` on `10.13_arena_outline` |
| 10.14 | go and return | verified | 3/3, back at A within 0.28 m | here, `obstacles` |
| 10.15 | modified environment | verified | 3/3, 42.3 s, AMCL RMSE ≤ 0.09 m | here, `obstacles_mod` on `obstacles.yaml` |

"3/3, 22.8 s, ≤ 0.32 m" reads: all three runs reached the goal, mean simulated time, largest true distance from the goal
at the end. Per-run numbers are in `results/<id>.json`; the raw tracks in `results/runs/`.

## What all tasks share

**Worlds and maps.** `worlds/make_worlds.py` writes every Gazebo world and its map from one geometry table, with the SDF
helpers of `make_arena.py`. The maps are written as PGM from the known geometry (not built with slam_toolbox), so map and
world agree to one 5 cm cell; stage 9 covers building a map. The robot always spawns on A = (−4.5, −3.5) facing +x.
Doors and passages are 1.0 m wide: the footprint circle needs more than 2 × 0.33 = 0.66 m
([chapter 10, 5.3](../../docs/10-mapping-and-navigation.md#53-the-footprint-and-tight-gaps)).

**Stack.** `up.sh <world> [<map>]` is `scripts/up.sh` with a world and a map argument and without the passive mapper.
AMCL is started from the true pose, as in every run of this repository.

**Mission client.** `nav.py` sends goals with Nav2's Simple Commander and logs the true pose, `/amcl_pose`, `/odom`,
`/plan` and `/cmd_vel`; `score.py` turns a log into numbers (tested in `tests/`). A run *succeeds* when Nav2 returns
SUCCEEDED and the true final position is within 0.5 m of the goal (0.25 m goal tolerance plus AMCL error). *Clearance* is
the smallest distance from the true base centre to an obstacle surface; the body is 0.30 m wide, so the threshold is
0.25 m.

**Nav2 parameters.** `params/nav2_s10.yaml` is the stack's `nav2_params.yaml` with three changes, written by
`params/make_params.py`. They came out of the failures of the first two attempts (below); the thresholds did not change.

| Parameter | Stack | Here | Why |
|---|---|---|---|
| `FollowPath.min_approach_linear_velocity` | 0.05 (default) | 0.12 m/s | CHAMP does not walk below about 0.07 m/s |
| `FollowPath.regulated_linear_scaling_min_speed` | 0.10 | 0.12 m/s | same |
| `general_goal_checker.yaw_goal_tolerance` | 0.3 | 3.14 rad | the final turn on the spot stalled the robot for minutes |

`deadzone.py` holds each forward command for 6 s on a standing robot and measures the true speed
(`results/runs/deadzone.txt`):

| Command (m/s) | 0.03 | 0.05 | 0.07 | 0.09 | 0.11 | 0.13 | 0.15 | 0.20 | 0.25 |
|---|---|---|---|---|---|---|---|---|---|
| True speed (m/s) | 0.011 | 0.011 | 0.031 | 0.054 | 0.078 | 0.104 | 0.124 | 0.186 | 0.240 |

[Project 4](../../projects/p04_go-to-pose/) found the same floor for its own controller.

**First attempts, kept.** `results/runs/attempt1/` (stack parameters) and `attempt2/` (speed floor only) hold the runs that
failed. With the stack's parameters 10.03, 10.06 and 10.07 each reached the goal in 1 of 3 runs. In the failed runs of
10.03 and 10.07 the robot came within 0.2 to 0.3 m of the goal and then stood there for 60 to 190 s until Nav2 aborted.
In attempt 1 the controller asked for 0.04 to 0.05 m/s there, which CHAMP does not walk at. With the floor at 0.12 m/s
(attempt 2) the stall stayed: `/cmd_vel` alternated about once a second between 0.6 s of 0.12 m/s forward and 0.5 s of
turning on the spot. Regulated Pure Pursuit turns to the goal heading once the goal is closer than the goal checker's
0.25 m and drives towards it otherwise; at that boundary each phase is shorter than CHAMP needs to start a step (my
inference from `results/runs/attempt2/10.07_2_cmd.csv` and the dead-zone table). Freeing the final heading removed the
stall: the same tasks then took 40 s (10.03, was 107 to 225 s) and 63 s (10.07, was 76 to 240 s). The final heading
is still measured (`final_yaw_error_deg` in each run). In the failed runs of 10.06 AMCL jumped 2 to 3.7 m along the corridor
after the planner failed and the spin recovery turned the robot, while the odometry stayed within 0.05 m of the truth
(`attempt2/10.06_0`). With the final parameters 10.06 still failed on the stage's filled map: 14 of 24 runs succeeded over five batches, between
1/6 and 3/3 per batch. 10.06 traces the jumps to the filled corner block and passes 12 of 12 on a map that draws it as an outline.

---

### 10.01 A to B in an empty room

**Objective.** Send one Nav2 goal and arrive within 0.5 m of it, in a 7 × 6 m room with nothing in it.

**Prerequisites.** Stage 9 (a map, AMCL); [chapter 10, task 4](../../docs/10-mapping-and-navigation.md#task-4-navigate-to-goals)
(sending goals).

**Theory.** Nav2 plans on a costmap (NavFn A*, 5 cm cells) and Regulated Pure Pursuit follows the plan at up to 0.25 m/s.
The run succeeds when Nav2 returns SUCCEEDED and $\lVert p_T - g \rVert \le 0.5$ m on the true final position $p_T$.

**Implementation.** `worlds/room.world` and `room.yaml`; `nav.py goto`.

**Execution.**

```bash
tasks/s10_autonomous-navigation/up.sh room
python3 tasks/s10_autonomous-navigation/nav.py goto -0.5 -0.5 0.6435 --world room --out /tmp/a2b.json
```

**Demonstration.** `figures/a_to_b.png`, first panel; output of one run:

```
leg 0: SUCCEEDED 22.62 s, final error 0.279 m, clearance 1.415 m
```

**Measurement.** 3 runs: 22.6 to 23.1 s, 4.66 to 4.69 m walked (4.92 m straight line), final error 0.28 to 0.32 m,
AMCL RMSE 0.08 to 0.11 m, final heading 1 to 8° off.

**Acceptance.** 3/3 succeed, final error ≤ 0.5 m, clearance ≥ 0.25 m. Verified.

**Failure analysis.** The final error sits just above the 0.25 m goal tolerance in every run: Nav2 stops as soon as AMCL's
estimate is inside it, and AMCL is about 0.1 m off.

**Next task.** 10.02 puts a box on this straight line.

### 10.02 Around one obstacle

**Objective.** Reach the same goal with a 1 × 1 m box on the straight line.

**Prerequisites.** 10.01.

**Theory.** Inflation makes the planner keep away from obstacles: a cell at distance $d$ from the nearest obstacle costs
$c(d) = 252\,e^{-k(d - r)}$ for $r < d \le R$, with $r = 0.33$ m (robot radius), $R = 0.75$ m, $k = 4$; cells with
$d \le r$ are forbidden. A* minimises length plus cost, so the plan passes the box at about $R$ when the room allows it.

**Implementation.** `worlds/one_obstacle.world`; the same `nav.py goto`.

**Execution.** `up.sh one_obstacle`, then `nav.py goto -0.5 -0.5 0.6435 --world one_obstacle --out /tmp/o1.json`.

**Demonstration.** `figures/a_to_b.png`, second panel.

**Measurement.** 3 runs: 25.9 to 26.4 s, 5.62 to 5.67 m walked (4.94 m straight), final error 0.24 to 0.25 m, clearance
to the box 0.77 to 0.80 m.

**Acceptance.** 3/3, final error ≤ 0.5 m, clearance ≥ 0.25 m. Verified.

**Failure analysis.** The clearance of 0.77 m matches $R = 0.75$ m: the plan follows the edge of the inflation.

**Next task.** 10.03 adds three more obstacles.

### 10.03 Through several obstacles

**Objective.** Reach the goal through two boxes and two pillars.

**Prerequisites.** 10.02.

**Theory.** As 10.02. The path ratio (walked length over straight-line length) shows the detour.

**Implementation.** `worlds/obstacles.world`.

**Execution.** `up.sh obstacles`, then `nav.py goto -0.5 -0.5 0.6435 --world obstacles --out /tmp/o3.json`.

**Demonstration.** `figures/a_to_b.png`, third panel.

**Measurement.** 3 runs: 38.5 to 40.6 s, 6.71 to 7.60 m walked (4.95 m straight), final error 0.17 to 0.23 m, clearance
0.43 to 0.55 m. Two runs went south of the lower pillar, one between it and the lower box (figure). The final heading
was 95 to 106° off the requested one, the price of the freed heading.

**Acceptance.** 3/3, final error ≤ 0.5 m, clearance ≥ 0.25 m. Verified on the third attempt (see "First attempts" above:
1/3 and 2/3 before the parameter changes).

**Failure analysis.** The goal is 0.71 m from a box and is approached from the side, so the robot has to turn on the spot
at the goal; this is the stall described above.

**Next task.** 10.12, 10.14 and 10.15 reuse this room.

### 10.04 Through a narrow passage

**Objective.** Walk through a 1.0 m wide, 1.6 m long passage in a partition.

**Prerequisites.** 10.02.

**Theory.** At the centre of the passage the robot is $d = 0.5$ m from both walls, so every cell costs at least
$c(0.5) = 252\,e^{-4(0.5-0.33)} \approx 128$ of 252. Wider than $2r = 0.66$ m is enough to plan; there is no zero-cost lane.

**Implementation.** `worlds/narrow_passage.world`.

**Execution.** `up.sh narrow_passage`, then `nav.py goto -0.5 -0.5 0.6435 --world narrow_passage --out /tmp/np.json`.

**Demonstration.** `figures/a_to_b.png`, fourth panel.

**Measurement.** 3 runs: 32.8 to 35.6 s, 5.95 to 6.06 m walked, final error 0.19 to 0.23 m, clearance 0.44 to 0.45 m
(0.5 m is the centre line).

**Acceptance.** 3/3, final error ≤ 0.5 m, clearance ≥ 0.25 m. Verified.

**Failure analysis.** In attempt 1 the planner failed 0 to 2 times per run inside the passage (2, 2 and 0 in
`results/runs/attempt1/10.04_<k>_nav_warnings.log`)
(`GridBased: failed to create plan with tolerance 0.30`) and the next plan, 1 s later, succeeded. A passage narrower than
0.66 m is never planned through; between 0.66 and about 0.9 m the robot centre has a few centimetres of allowed space.

**Next task.** 10.05 replaces the passage with a door in a thin wall.

### 10.05 Through a doorway

**Objective.** Reach a goal behind a wall through a 1.0 m door near the wall's far end.

**Prerequisites.** 10.04.

**Theory.** The same inflation as 10.04, but the opening is 0.2 m deep, and the goal is straight ahead behind the wall, so
the plan first turns away from it.

**Implementation.** `worlds/doorway.world`.

**Execution.** `up.sh doorway`, then `nav.py goto -0.5 -3.5 0 --world doorway --out /tmp/door.json`.

**Demonstration.** `figures/a_to_b.png`, fifth panel.

**Measurement.** 3 runs: 42.2 to 42.7 s, 7.20 to 7.31 m walked (3.81 to 3.94 m straight), final error 0.27 to 0.34 m, clearance
0.46 to 0.48 m.

**Acceptance.** 3/3, final error ≤ 0.5 m, clearance ≥ 0.25 m. Verified.

**Failure analysis.** In run 0 the odometry was 1.41 m off the truth at the end (0.06 to 0.07 m in the other two) while
AMCL stayed within 0.15 m: the map corrected it. With the stack's parameters (attempt 1) the same task took 76 to 114 s.

**Next task.** 10.07 chains two doors.

### 10.06 Around a corner

**Objective.** Follow an L-shaped corridor 1.4 m wide around a 90° corner.

**Prerequisites.** 10.04.

**Theory.** Pure pursuit steers towards a carrot on the plan 0.3 to 0.9 m ahead with curvature $\kappa = 2y_c / L^2$
($y_c$ the carrot's lateral offset, $L$ its distance), so it cuts corners by a few centimetres. Regulated Pure Pursuit
slows to 0.12 m/s when the turn radius $1/\kappa$ falls below 0.9 m.

**Implementation.** `worlds/corner.world`, loaded with the map `worlds/corner_outline.yaml` (acceptance.json `map`; made by
`worlds/outline_map.py corner`). Until 2026-11-29 the task loaded `worlds/corner.yaml`, whose block is occupied through its
whole thickness; see Failure analysis and `_changes`.

**Execution.** `up.sh corner corner_outline`, then `nav.py goto -0.75 1.0 1.5708 --world corner --out /tmp/corner.json`.

**Demonstration.** `figures/a_to_b.png`, sixth panel.

**Measurement.** 12 runs on `corner_outline` in two batches of 6 (`results/10.06_outline_b1.json`, `results/10.06.json` =
`results/10.06_outline_b2.json`): all SUCCEEDED in 32.95 to 34.45 s, 7.48 to 7.67 m walked, final error 0.151 to 0.260 m,
clearance 0.605 to 0.643 m, AMCL RMSE 0.063 to 0.096 m (batch 1: 0.074 to 0.096 m, maximum error not kept). In batch 2 AMCL was
never more than 0.105 to 0.170 m off and no run logged `failed to create plan` (`results/runs/10.06_<k>_nav_warnings.log`;
batch 1's were not checked). One bring-up in batch 2 printed `TIMEOUT waiting for: gazebo` and `up()` retried it, which cost a
minute, not a run. The 12 outline-map runs of the failure analysis below (`results/runs/rerun_outline_map{,_2}/`) also all
passed: 24 of 24 on this map.

Before, on the filled map (`results/10.06_before.json`, kept): 6 runs, 3 SUCCEEDED in 33.4 to 34.5 s, 7.55 to 7.62 m walked, final error
0.16 to 0.21 m, clearance 0.62 to 0.65 m. 3 ABORTED after 50.0 to 52.1 s, 0.51 to 1.37 m from the goal, with AMCL up to
2.95 to 3.33 m off the true pose (RMSE 1.01 to 1.43 m) while `/odom` ended 0.05 to 0.16 m off, and 13 to 15
`GridBased: failed to create plan` warnings per run. My rerun of the same 6 runs on another day
(`results/runs/rerun_filled_map/10.06.json`): 5 SUCCEEDED in 32.8 to 34.1 s, final error 0.19 to 0.29 m; 1 ABORTED after
46.4 s, 1.29 m from the goal, AMCL up to 2.77 m off.

**Acceptance.** 6/6, final error ≤ 0.5 m, clearance ≥ 0.25 m, on the map a mapper would draw (`corner_outline`). Passed in both
batches (12/12). On the filled map it was failed: 3/6 (and 5/6 in my rerun).

**Failure analysis.** On the filled map, in each aborted run AMCL's estimate jumped by 1 m or more within half a second while the robot
walked up the north leg of the corridor, 0.5 to 1.6 m before the goal, and every estimate more than 1 m off lies inside the
solid corner block (`results/runs/10.06_{0,2,4}_amcl.csv` against the true track). With the robot placed inside an obstacle
the planner cannot plan, the recoveries run, and Nav2 aborts. The timing, from the same files and `10.06_<k>_cmd.csv`:

| Run | AMCL error before → after | between (s) | robot from the goal | first turn on the spot (`vx` 0) | turn − jump |
|---|---|---|---|---|---|
| 0 | 0.14 → 1.21 m | 53.72 and 53.92 | 0.53 m, at (−0.775, 0.473) | 54.105 s, `wz` 0.28 rad/s | about +0.2 s |
| 2 | 0.11 → 1.05 m | 47.66 and 48.15 | 1.63 m | 47.655 s, `wz` 0.30 rad/s | 0 to −0.5 s |
| 4 | 0.14 → 2.45 m | 53.15 and 53.45 | 0.83 m | 55.42 s, `wz` 1.0 rad/s | about +2.0 s |

In runs 0 and 4 the jump came before the robot first turned on the spot, so a spin recovery is not what starts it; in run 2
it came within 0.5 s after a turn began. The way to get this table: interpolate the true track at each `/amcl_pose` stamp,
take the first sample whose error exceeds 1 m, and compare its time with the first `/cmd_vel` that has `vx` = 0 and
$|w_z| > 0.05$ rad/s. A table like this separates "the recovery broke localisation" from "localisation broke and the
recovery followed", which is the first question to ask about any Nav2 abort. A corridor looks the
same at every point along it, and the block's outer faces are parallel walls like the corridor's, so a scan fits several
poses about equally well (my inference; stage 7.15 shows the same problem for odometry). Below: how often it happens, and a test of a sharper version of that
inference.

*How often.* With the final parameters and the stage's own map, 10.06 has now run 24 times in five batches: 3/3 in the
first run (`results/runs/attempt3/`), 2/3 in a re-run in another ROS domain (AMCL 2.98 m off in the aborted run),
3/6 here (`results/10.06_before.json`), 1/6 in a re-run in a separate copy of this stage (its 5 aborted runs each logged 14 `failed to create
plan` warnings and had AMCL up to 2.68 to 2.87 m off while `/odom` stayed within 0.04 to 0.17 m; not kept here), and 5/6 in
the fifth batch (`results/runs/rerun_filled_map/`, the aborted run 1.29 m from the goal with AMCL 2.77 m off and 14 `failed to create
plan` warnings). That is 14 of 24, and the rate per batch has ranged from 1/6 to 3/3, so "about one run in three" was one
batch's view of it. Every failure looks the same: AMCL jumps, the planner cannot plan, Nav2 aborts.

*Why AMCL can jump into a block, and a test of it.* AMCL here scores a particle $x$ with the likelihood-field model
(`laser_model_type: likelihood_field` in `nav2_s10.yaml`). For each of up to 120 beams it takes the beam's end point in the
map, $\mathbf p_k(x)$, and looks up the distance $d_k$ from that point to the nearest occupied cell (capped at
`laser_likelihood_max_dist`, 2.0 m). The textbook form multiplies one probability per beam. The installed `nav2_amcl` does
not: it adds the cubes of the per-beam terms, as the original ROS AMCL does (its source calls this an ad-hoc weighting
scheme for combining beam probabilities). I checked this in the binary that runs here: in `/opt/ros/humble/lib/libsensors_lib.so`,
`LikelihoodFieldModel::sensorFunction` calls `exp`, multiplies the result by $z_\text{hit}$, adds $z_\text{rand}$ times
$1/r_\text{max}$, multiplies that value by itself twice, adds it to an accumulator, and after the last beam multiplies the
particle's weight by the accumulator (`objdump -d -C`, the `mulsd`/`addsd` lines after `call exp`). Written out:

$$p_{z,k} = z_\text{hit}\,e^{-d_k^2 / 2\sigma_\text{hit}^2} + \frac{z_\text{rand}}{r_\text{max}},\qquad
w(x) \leftarrow w(x)\Big(1 + \sum_k p_{z,k}^3\Big),$$

with $z_\text{hit} = 0.5$, $z_\text{rand} = 0.5$, $\sigma_\text{hit} = 0.2$ m and $r_\text{max}$ = `laser_max_range` = 10 m
(`nav2_s10.yaml`), so $z_\text{rand}/r_\text{max} = 0.05\ \text{m}^{-1}$ and $2\sigma_\text{hit}^2 = 0.08\ \text{m}^2$. The
`z_max: 0.05` in `nav2_s10.yaml` is a different parameter: a mixture weight (of the max-range term
of AMCL's beam model, which this stage's `laser_model_type: likelihood_field` does not use), not a range. The
weights are normalised over the particles afterwards, so only their ratios matter.

The intuition: a beam end that falls on a wall adds the most, one that falls in open floor adds less the further it is from
any wall. The map of this stage is drawn from the geometry, so the corner block is occupied all the way through, 4.5 ×
4.75 m of occupied cells. For a beam end that lands inside it, $d_k = 0$: it scores exactly like a hit on the corridor
wall. A pose estimate shifted into the block therefore loses nothing for the beams that end inside the block, and the
corridor's parallel faces supply the rest. A map built by slam_toolbox (stage 9) never has this: the lidar only sees the
faces, and the inside of a block stays unknown, so a beam end 1 m inside it is 1 m from the nearest occupied cell. In
numbers, per beam:

$$\text{hit } (d = 0):\ p_z = 0.5 \cdot 1 + 0.05 = 0.55,\quad p_z^3 = 0.166;\qquad
\text{1 m inside an outline } (d = 1\ \text{m}):\ p_z = 0.5\,e^{-1/0.08} + 0.05 = 0.5 \cdot 3.7 \times 10^{-6} + 0.05 \approx 0.050,
\quad p_z^3 = 1.25 \times 10^{-4}.$$

The beam inside the outline adds about 1/1300 of what a hit adds; its $e^{-12.5}$ term is negligible, and the floor
$z_\text{rand}/r_\text{max}$ is what is left. Because the terms are summed, a wrong pose is not ruled out by one bad beam
as a product would do; it loses weight in proportion to the number of its beams that miss. With 120 beams the bracket lies
between 1 and $1 + 120 \times 0.166 = 21.0$; a pose whose 30 beams end 1 m inside the block loses $30 \times (0.166 -
0.000125) \approx 5.0$ of it on the outline map and nothing on the filled map. The argument does not depend on the
product: in either form a beam end inside a filled block scores like a hit.

That is a hypothesis, so I tested it. `worlds/outline_map.py corner` writes `worlds/corner_outline.{pgm,yaml}`: the same
map with every occupied cell more than 2 cells (10 cm) from free space made unknown, so the block is a 10 cm ring around an
unknown inside, as slam_toolbox would draw it (10 144 occupied cells become 1960). With nothing else changed (`up.sh corner
corner_outline`, same parameters, same goal), 10.06 succeeded 6 of 6 (`results/runs/rerun_outline_map/`), AMCL RMSE 0.06
to 0.09 m per run and never more than 0.16 m off, against 5 of 6 with the filled map in the batch run just before it.
A second batch on the outline map, after the 11.10 runs had loaded the machine in between, succeeded 6 of 6 again
(`results/runs/rerun_outline_map_2/`), AMCL never more than 0.18 m off. If the filled map made no difference, 12
successes in a row would happen with probability $(14/24)^{12} = 0.0016$ at the pooled rate of the filled map. That is
strong evidence for the cause, though not a proof: the batches were not interleaved run by run, and 12 runs say the
outline map's failure rate is below 22 % with 95 % confidence ($1 - 0.05^{1/12}$, one-sided, for 0 failures in 12), not that
it is zero. The fix is therefore the map, not the controller: `acceptance.json` now gives 10.06 `"map": "corner_outline"` and the
task passes (12 of 12 above, no threshold changed; `_changes` has the old value). The other worlds of this stage keep their
filled maps and pass; drawing them as outlines and rerunning stage 10 has not been done.
`COSTMAPS=1 run.py 10.06` saves the global costmaps of each run.

*Pitfalls.* (1) A map drawn from the world's geometry is easier to make than a scan-built one and is wrong in exactly this
way: check that the map has unknown cells behind every wall face. (2) If a localisation test passes 5 times in 6, do not call it
tuned: compare AMCL's error to the true track (`amcl_max_m`), because a drift of 3 m inside a block is invisible while the robot
is far from it. (3) The aborts looked like a planner problem (`failed to create plan`), but the planner was right: the start
was inside an obstacle. First ask whether the estimate was right. (4) A ring thinner than 2 cells (10 cm) leaves holes a 5 cm
map cannot hold; a ring as thick as the block moves $d$ for interior beam ends back to 0. (5) The cube-sum weighting is flatter
than a product, so a few good beams cannot veto a pose with many bad ones; switching to the `beam` model or raising
`laser_likelihood_max_dist` changes how fast the weight falls off, not the $d = 0$ interior.

**Next task.** 10.07 combines doors and turns.

### 10.07 Across connected rooms

**Objective.** Walk from the west room through a door into the south-east room and through a second door into the
north-east room.

**Prerequisites.** 10.05, 10.06.

**Theory.** As 10.04; two 1.0 m doors in series.

**Implementation.** `worlds/rooms.world` (8 × 8 m, three rooms).

**Execution.** `up.sh rooms`, then `nav.py goto 0 2 3.1416 --world rooms --out /tmp/rooms.json`.

**Demonstration.** `figures/a_to_b.png`, seventh panel.

**Measurement.** 3 runs: 53.5 to 70.2 s, 9.56 to 10.39 m walked (7.02 m straight), final error 0.22 to 0.26 m,
clearance 0.44 to 0.46 m.

**Acceptance.** 3/3, final error ≤ 0.5 m, clearance ≥ 0.25 m. Verified on the third attempt (1/3, then 2/3 before).

**Failure analysis.** The goal heading (west) is 50° from the arrival direction; with the stack's parameters this was the
stall at the goal described above, logged as 11 to 15 `Failed to create a plan from potential` errors per run while the
robot stood 0.29 m from the goal.

**Next task.** 10.08 changes the world during a run.

### 10.08 Replan when the path is blocked

**Objective.** While the robot walks A to B, a 0.3 × 1.6 m box appears across its plan; the robot plans around it and
still arrives.

**Prerequisites.** 10.02.

**Theory.** The obstacle layer of both costmaps marks lidar returns that the static map does not have, and the default
behaviour tree replans once a second. The box is spawned on the current plan 1.5 m ahead of the robot; at 0.25 m/s that
leaves $t = d/v = 1.5/0.25 = 6$ s before contact, so a plan clear of the box within 3 s leaves 0.75 m.

**Implementation.** `nav.py replan`: once the robot has walked 1.0 m, `/spawn_entity` (as in project 11's box test) puts
the box on the latest `/plan`; `score.replan` finds the first plan that keeps the robot radius (0.33 m) from it.

**Execution.** `up.sh room`, then `nav.py replan --world room --out /tmp/replan.json`.

**Demonstration.** `media/10.08_replan.mp4`: run 0 replayed from its logs by `anim.py` (true track, the global plan
as it changes, the box from the moment it appeared; 7.8 s at 5× speed). The spectator camera in `room.world` published
`camera_info` but no image in 25 s while the machine was loaded, so the video is drawn from the data instead.
`figures/behaviours.png`, first panel: dashed, the plan when the box appeared; solid, the first plan clear of it.

<video controls muted playsinline src="media/10.08_replan.mp4"></video>

**Measurement.** 3 runs: the box appeared 5.5, 5.8 and 6.5 s after the goal was sent; the plan at that moment crossed
it every time, and the first plan clear of it came 1.06, 0.91 and 0.59 s later (runs 0, 1, 2 in both lists). The robot passed the box at 0.77 m and arrived in
33.5 to 50.9 s (22.8 s without the box, 10.01), walking 6.13 to 7.06 m instead of 4.7 m; final error 0.24 to 0.30 m.

**Acceptance.** 3/3 succeed; the plan at the spawn crossed the box in every run; a clear plan within 3.0 s; clearance to
the box ≥ 0.25 m. Verified.

**Failure analysis.** The replanning time is set by the behaviour tree's 1 Hz `RateController`, not by the planner: all
three values are at most one tick plus a costmap update. The 0.77 m clearance is again the 0.75 m inflation radius. A box
lower than the scan band (0.09 to 0.69 m above the floor, `scan.yaml`) would not be seen at all; stage 11 deals with that.

**Next task.** 10.15 has the same problem in a room whose map is out of date.

### 10.09 Reject an unreachable goal

**Objective.** Send a goal inside an obstacle and one outside the map, and show that Nav2 refuses both with a result code.

**Prerequisites.** 10.02; [project 13, Task 2](../../projects/p13_behaviour-trees/README.md#task-2-make-the-default-tree-fail-and-log-it)
reads the recoveries that run before Nav2 gives up.

**Theory.** NavigateToPose ends with an `action_msgs/GoalStatus` code: 4 SUCCEEDED, 5 CANCELED, 6 ABORTED. Humble's
NavigateToPose result has no error code of its own, so the planner's log line is the reason.

**Implementation.** `nav.py reject` sends the two goals one after the other: the centre of the 1 × 1 m box
(−2.5, −2.0) and (8, 8), 7 m outside the map.

**Execution.** `up.sh one_obstacle`, then `nav.py reject -2.5 -2.0 0 8 8 0 --world one_obstacle --out /tmp/reject.json`.

**Demonstration.** `figures/behaviours.png`, second panel. Output of `nav.py` and the planner's lines from `nav.log`
(`results/10.09.json`):

```
leg 0: ABORTED 16.9 s, final error 2.732 m, clearance 0.926 m
leg 1: ABORTED 22.09 s, final error 16.702 m, clearance 0.93 m
GridBased: failed to create plan with tolerance 0.30.
Planning algorithm GridBased failed to generate a valid path to (-2.50, -2.00)
The goal sent to the planner is off the global costmap. Planning will always fail to this goal.
Planning algorithm GridBased failed to generate a valid path to (8.00, 8.00)
```

**Measurement.** Status 6 (ABORTED) for both goals, after 16.9 s (inside the box) and 22.1 s (outside the map). The robot
moved 0.48 and 0.54 m meanwhile: the default tree runs its recoveries (clear, spin, wait, back up) before it gives up.

**Acceptance.** Both ABORTED (6), each within 60 s, robot displacement ≤ 0.6 m. Verified.

**Failure analysis.** The two goals differ only in the planner's log line, not in the status code; a client that has to
tell "blocked" from "nonsense goal" must check the goal against the map itself. NavFn's `tolerance` (0.3 m) would accept
a goal up to 0.3 m inside the lethal zone (the box grown by the 0.33 m robot radius); the box centre is 0.83 m inside
that zone, 1.25 m inside the 0.75 m inflated zone. Project 13 shows the recovery order and
how `number_of_retries` shortens the 17 to 22 s.

**Next task.** 10.10 ends a goal from the client side.

### 10.10 Cancel a goal

**Objective.** Cancel a running goal and measure how fast and how far the robot stops.

**Prerequisites.** 10.01.

**Theory.** With the velocity smoother's deceleration $a = 0.8$ m/s², braking from $v = 0.25$ m/s takes
$v/a = 0.31$ s over $v^2/2a = 0.04$ m. The robot counts as still when its true speed, averaged over 0.5 s, stays below
0.02 m/s (`stop_time` from [project 2](../../projects/p02_teleop-and-safety/)).

**Implementation.** `nav.py cancel --n 3`: goal B, `cancelTask()` after 0.8 m of walking, 6 s of watching, three times
on one stack. The stop is measured within those 6 s.

**Execution.** `up.sh room`, then `nav.py cancel --n 3 --world room --out /tmp/cancel.json`.

**Demonstration.** `figures/behaviours.png`, third panel (true speed around each cancel).

**Measurement.** 3 cancels, all status 5 (CANCELED), each about 4 to 5.5 s after the goal was sent. Standstill 0.48,
0.52 and 0.55 s after `cancelTask()`; displacement from the cancel point to the standstill point 0.058 to 0.064 m
(0.066 to 0.074 m along the track).

**Acceptance.** 3/3 CANCELED (5), still within 2.0 s, displacement after the cancel ≤ 0.3 m. Verified.

**Failure analysis.** The measured stop is 0.2 s and 0.02 to 0.03 m longer than the smoother's ramp alone (0.31 s, 0.04 m): the
gait finishes its step. Two earlier versions of this test had bugs in the test itself (a crash, and a second goal back
at A that the robot reached before it had walked 0.8 m); neither measured the robot.

**Next task.** 10.11 takes over from Nav2 without cancelling it.

### 10.11 Manual override

**Objective.** Take over from Nav2 with the keyboard mid-mission and give control back.

**Prerequisites.** 10.01; [project 11](../../projects/p11_command-arbitration/) (twist_mux, collision monitor, dead-man).

**Theory.** twist_mux passes on the input with the highest priority among those that sent a message within their timeout:
teleop 100 (timeout 0.6 s) over Nav2 10 (0.5 s).

**Implementation.** Project 11 unchanged: `arbitration.launch.py` and `measure.py override`, which holds the `j` key for
2 s while Nav2 walks to B in the arena. Nav2 here runs with the stack's parameters.

**Execution.**

```bash
NAV=0 tasks/s10_autonomous-navigation/up.sh src/go2_nav_sim/worlds/arena.world src/go2_nav_sim/maps/arena.yaml
ros2 launch projects/p11_command-arbitration/arbitration.launch.py          # second terminal
python3 projects/p11_command-arbitration/measure.py override --csv /tmp/override.csv
```

**Demonstration.** Recorded output of `run.py 10.11` (`results/runs/10.11_override.txt`):

```
key -> teleop/cmd_vel      0 ms
key -> cmd_vel_mux         1 ms
key -> cmd_vel_cm         11 ms
key -> cmd_vel            60 ms
Nav2 back on cmd_vel 0.62 s (simulated) after the last key event
Nav2 kept publishing during the override: 42 messages in 2.0 s
nav2: RESULT SUCCEEDED  sim_time 71.6 s  ground-truth final error 0.25 m  final pos (3.77, 2.89)
```

**Measurement.** One run: the key reached CHAMP's `/cmd_vel` 60 ms after it was pressed (wall clock, through mux,
collision monitor and dead-man), Nav2 was back 0.62 s after the last key, and the goal still succeeded in 71.6 s with
0.25 m final error. A second invocation of this task measured 63 ms, 0.65 s and 68.6 s.

**Acceptance.** Key to `/cmd_vel` ≤ 500 ms, Nav2 back ≤ 2.0 s after the last key, goal SUCCEEDED. Verified.

**Failure analysis.** Nav2 is not paused during the override: it kept publishing (42 messages in 2 s) and twist_mux
discarded them. Its progress checker allows 20 s without 0.2 m of progress, so an override longer than that makes Nav2
start recoveries; cancel the goal first (10.10) for long takeovers.

**Next task.** 10.12 chains goals.

### 10.12 Follow waypoints

**Objective.** Visit three waypoints in order with FollowWaypoints.

**Prerequisites.** 10.03.

**Theory.** The waypoint follower sends one NavigateToPose per waypoint and moves on when it succeeds; a failed waypoint is
listed in `missed_waypoints` and skipped (`stop_on_failure: false`). The arrival error of waypoint $i$ is the true distance
to it at the moment the follower switches to waypoint $i+1$.

**Implementation.** `nav.py waypoints` with W1 (−4.5, −0.8), W2 (−0.4, −3.8) and B, in the `obstacles` room.

**Execution.** `up.sh obstacles`, then `nav.py waypoints -4.5 -0.8 0 -0.4 -3.8 1.5708 -0.5 -0.5 0.6435 --world obstacles --out /tmp/wp.json`.

**Demonstration.** `figures/behaviours.png`, fourth panel.

**Measurement.** 3 runs, no missed waypoint: 89.3 to 104.2 s, 12.5 to 14.0 m walked. True distance to W1 when the
follower moved on 0.20 to 0.21 m, to W2 0.17 to 0.28 m, to B at the end 0.16 to 0.28 m.

**Acceptance.** 3/3 with no missed waypoint, arrival error ≤ 0.5 m, clearance ≥ 0.25 m. Verified.

**Failure analysis.** Each waypoint is a full NavigateToPose, so the robot slows down and stops at every one (0.2 s
pause, `wait_at_waypoint`). For a route that should flow through intermediate points, send one goal through them
(`NavigateThroughPoses`), which this stage did not test.

**Next task.** 10.13 repeats a route.

### 10.13 Patrol

**Objective.** Patrol A, W1, W2, A twice with no Python in the loop.

**Prerequisites.** 10.12; [project 13, Task 4](../../projects/p13_behaviour-trees/README.md#task-4-write-a-patrol-tree).

**Theory.** A behaviour tree `Repeat` node runs its child sequence `num_cycles` times; the tree runs inside
`bt_navigator`, so planning, recovery and feedback stay in Nav2.

**Implementation.** Project 13's tree unchanged: `trees/patrol.xml` loaded by `nav_bt.launch.py`, logged by `bt_log.py`, started
by `go_to_goal.py` (whose own goal the tree ignores). Arena world, stack parameters. The map AMCL and Nav2 load is
`params/10.13_arena_outline.yaml` (`params/10.13_nav_bt.launch.py` takes it as `map:=`); until 2026-11-29 it was the filled
`maps/arena.yaml`.

**Execution.** `run.py 10.13` runs the patrol 3 times, each on a fresh stack. One patrol is these four commands, each in
its own terminal:

```bash
NAV=0 tasks/s10_autonomous-navigation/up.sh src/go2_nav_sim/worlds/arena.world src/go2_nav_sim/maps/arena.yaml
ros2 launch tasks/s10_autonomous-navigation/params/10.13_nav_bt.launch.py map:=$PWD/tasks/s10_autonomous-navigation/params/10.13_arena_outline.yaml bt_xml:=$PWD/projects/p13_behaviour-trees/trees/patrol.xml
python3 projects/p13_behaviour-trees/bt_log.py --gt /tmp/patrol_gt.csv > /tmp/patrol_bt.log
python3 src/go2_nav_sim/scripts/go_to_goal.py -4.5 -3.5 -2.03
```

Start the third and fourth once `nav_bt.launch.py` has printed `Managed nodes are active` twice.

**Demonstration.** Tree log of the first patrol (`results/runs/10.13_0_bt.log`, simulated seconds, state changes to
SUCCESS only):

```
 21.09 LegW1 SUCCESS     23.13 AtW1 SUCCESS     59.21 LegW2 SUCCESS     ...   78.37 AtHome SUCCESS
 ...                                                                          178.00 AtHome SUCCESS  178.00 Repeat SUCCESS
```

**Measurement.** `results/10.13_fix_outA.json` (`fix_10_13.py outline 10 outA`, now `results/10.13.json`): 10 patrols on fresh
stacks with the outline arena map, 2026-11-29. All 10 ended with `Repeat SUCCESS` and `RESULT SUCCEEDED`, in 153.8 to 178.5 s,
final error 0.30 to 0.37 m (limit 0.5 m); lap 1 ended at 78.8 to 82.8 s in the first four. `/amcl_pose` against the true pose
(`results/runs/10.13f_outA_<k>_track.csv`): maximum 0.188 to 0.243 m, RMS 0.090 to 0.098 m. No patrol logged `Controller
patience exceeded`, `Resulting plan has 0 poses` or a planner failure; Nav2 warnings were 2 to 6 per patrol (start-up,
BT tick-rate overruns). Per run: `10.13f_outA_<k>_{bt.log,gt.csv,track.csv,nav_warnings.log}` in `results/runs/`;
`figures/10.13_amcl_error.png` plots |AMCL − true| over each patrol, filled map against outline.

Before, on the filled arena map:

| Batch | Patrols passed | Final error | Notes |
|---|---|---|---|
| single patrol (`results/runs/10.13_one_run/`) | 1/1 | 0.39 m | 154.2 s, laps 72.4 and 81.8 s |
| single patrol, ROS domain 85 (files not kept) | 0/1 | 1.74 m | lap 1 `AtHome` at 117.11 s, then `LegW1` of lap 2 FAILURE at 184.57 s after 2 `Controller patience exceeded`, 9 `Resulting plan has 0 poses` and one `GridBased failed to generate a valid path to (0.50, -3.50)`; `RESULT FAILED sim_time 186.6 s` |
| `run.py 10.13`, 3 patrols (2026-11-29 08:29) | 3/3 | 0.31 to 0.36 m | 175 to 181 s, 2 to 4 Nav2 warnings (start-up, 2 BT tick-rate overruns) |
| 3-run batch in a separate copy of this stage (files not kept) | 3/3 | 0.33 to 0.35 m | |
| same harness as the outline run, `results/10.13_fix_fillB.json`, `..._fillC.json` | 4/4 | 0.32 to 0.35 m | AMCL max 0.173 to 0.185 m, RMS 0.077 to 0.092 m, 0 warnings of the failure kind |

That is 7 of 8 patrols of this task's earlier harness, plus 4 of 4 in the fix harness. Project 13's Results report 10 of 12
fresh-stack patrols (not pooled, see Acceptance).

**Acceptance.** 3 of 3 patrols with `Repeat` SUCCESS and `RESULT SUCCEEDED`, final error at most 0.5 m. The verdict counts
every patrol of the current method (`results/pooled.json`, `pooled()` in `run.py`): 13 of 13, so 10.13 is **verified**, and
`run.py 10.13` adds its 3 patrols on the same map to the pool. It stays verified only while every one of them passes. The
pool restarted on 2026-11-29 because the map changed (`acceptance.json`, `_changes`); the 8 earlier patrols are the table
above. Until 2026-11-29 the test was one patrol and was published as verified on that one run; the failure in domain 85
showed one run was not enough, and the 3-run test is in `_changes`. Project 13's 10 of 12 is not pooled: those patrols were
brought up by `scripts/up.sh` and `stop.sh nav` instead of `up.sh` with `NAV=0`, on the filled map, and ran on 2026-11-28,
before `src/go2_nav_sim/config/nav2_params.yaml` changed AMCL's alpha1 to alpha4 from 0.2 to 0.02, 0.02, 0.05, 0.02
(2026-11-29 00:43). The pass is by the 10-run bar, not by a measured difference from the filled map (see Failure analysis).

**Failure analysis.** The failures on record share one cause, AMCL losing the robot. In the domain-85 run the planner could
not plan from where AMCL put the robot, the controller stalled, and the tree had no recovery for a wrong pose. In project 13 a
second patrol on the same stack lost AMCL (2.5 m off on leg W1), and one fresh-stack patrol failed on LegHome with
`/amcl_pose` at (−0.86, 0.40) while the robot stood at (−4.23, −3.12), 4.9 m apart. 10.06 shows how AMCL can jump on a map
whose obstacles are filled, with the likelihood-field formula and the test (derivation there). The arena map is filled too:
1752 of its 6288 occupied cells lie more than 2 cells inside an obstacle (`worlds/outline_map.py`'s `outline()` keeps the cells
within 2 cells of free space and makes the rest unknown), and a beam end inside a filled obstacle has $d_k = 0$ and scores
like a hit. With this robot's numbers ($z_\text{hit} = z_\text{rand} = 0.5$, $\sigma_\text{hit} = 0.2$ m,
$r_\text{max} = 10$ m): a particle that puts a beam end 0.30 m deep gets $p_z = 0.5\,e^{-0.09/0.08} + 0.05 = 0.212$,
$p_z^3 = 0.0096$ on the outline map, against $0.166$ on the face, 17 times less; on the filled map it keeps 0.166.

The fix is the map only: `params/10.13_arena_outline.yaml` (6288 → 4536 occupied cells, the 1752 deep ones unknown) is passed
to AMCL and Nav2 by `run.py`'s `patrol`; tree, Nav2 parameters, goal and thresholds are unchanged. **I did not reproduce the
old failure.** On the filled map the fix harness passed 4 of 4, and 6 of 6 patrols (3 here, 3 in the separate copy) passed
after AMCL's alpha values changed, so the one recorded failure may predate that change (its date is not recorded). The
outline map is shown to remove a stated mechanism and to meet the 10-run bar, not to be better: AMCL RMS is 0.09 m on both
maps, and the largest error, 0.243 m, is at the start of one outline run, with the robot standing (first rows of
`10.13f_outA_0_track.csv`, t = 14.7 s). If the task fails again, look at the alpha parameters and the controller first.
*Pitfalls.* (1) Pass counts of a flaky task are comparable only if the bring-up is the same: the fix harness uses the stage's
`up.sh` with `NAV=0` and its own Nav2 launch, as the task does. (2) Compare only runs after the alpha change of
2026-11-29 00:43. (3) Plot `/amcl_pose` against the true track for the minute before the first planner warning
(`fix_10_13_track.py`); if they part, the tree, planner and controller are doing their jobs on a wrong pose.

**Next task.** 10.14 is the shortest patrol: there and back.

### 10.14 Go and return

**Objective.** Walk A to B, then back to A, on one stack.

**Prerequisites.** 10.03.

**Theory.** The return leg starts from wherever AMCL has drifted to after the first; the return error therefore includes
the localisation error accumulated over both legs.

**Implementation.** `nav.py return`: two goals in a row, 2 s apart.

**Execution.** `up.sh obstacles`, then `nav.py return -0.5 -0.5 0.6435 --world obstacles --out /tmp/ret.json`.

**Demonstration.** `figures/behaviours.png`, fifth panel.

**Measurement.** 3 runs, 6 legs, all SUCCEEDED. Out: 41.6 to 45.9 s, error at B 0.16 to 0.26 m. Back: 43.8 to 48.4 s,
error at A 0.24 to 0.28 m. AMCL RMSE per leg 0.05 to 0.11 m; smallest clearance 0.36 m (a return leg passing the
lower box).

**Acceptance.** 3/3 runs with both legs succeeding, error at A ≤ 0.5 m, clearance ≥ 0.25 m. Verified.

**Failure analysis.** [Chapter 10, 4.2](../../docs/10-mapping-and-navigation.md#42-send-goals-from-a-simple-commander-script)
reports the return to the start failing 3 of 3 times on a map built with slam_toolbox, with AMCL jumping 5 m during
recoveries. Here no leg needed a recovery, and the map is exact; the two differ in both, so this run does not tell which
one mattered.

**Next task.** 10.15 changes the room between map and run.

### 10.15 Repeat in a modified environment

**Objective.** Repeat 10.03 after the room changed: one block added on the route the robot took, one pillar moved, the
map left as it was.

**Prerequisites.** 10.03, 10.08.

**Theory.** The static layer keeps the old obstacles lethal and knows nothing of the new ones; the obstacle layer adds what
the lidar sees. AMCL scores each scan against the old map, so returns from the new block count as noise.

**Implementation.** `worlds/obstacles_mod.world`, started with the map `obstacles.yaml`: `up.sh obstacles_mod obstacles`.
`tests/` checks that B can be reached with the old and new obstacles together.

**Execution.** `up.sh obstacles_mod obstacles`, then `nav.py goto -0.5 -0.5 0.6435 --world obstacles_mod --out /tmp/mod.json`.

**Demonstration.** `figures/a_to_b.png`, last panel (old map grey, the real obstacles outlined red).

**Measurement.** 3 runs: 39.4 to 45.4 s (10.03: 38.5 to 40.6 s), 6.79 to 7.87 m walked, final error 0.19 to 0.22 m,
clearance to the real obstacles 0.39 to 0.43 m. AMCL RMSE 0.07 to 0.09 m, the same as in the unchanged room (0.06 to
0.09 m). Run 0 logged no `RegulatedPurePursuitController detected collision ahead!` warning, run 1 six, run 2 one
(`results/runs/10.15_<k>_nav_warnings.log`).

**Acceptance.** 3/3, final error ≤ 0.5 m, clearance to the real obstacles ≥ 0.25 m. Verified.

**Failure analysis.** Two of the three 10.03 tracks pass through the added block and the moved pillar.
The route varied: run 0 went north of every obstacle, crossing x = −2.7 at y = 0.43, a route no 10.03 run took; runs 1
and 2 crossed x = −2.7 at y = −1.25, south of the north pillar at (−2.7, −0.4) and between it and the west block at
(−3.2, −2.1) (last panel of `figures/a_to_b.png`). In a second invocation of `run.py 10.15` all three runs went north. Both new obstacles are
in the lidar's view from A, about 4 m away, so the obstacle layer has most likely marked them before the first plan is
made (my inference; this task does not save its plans). The pillar's old place stays lethal in the static layer, so the
planner also avoids space that is now free; only a new map (stage 9) clears it. One added block among four leaves AMCL
enough matching walls; how much change it tolerates was not measured.

**Next task.** Stage 11 adds obstacles the 2D scan cannot see.
