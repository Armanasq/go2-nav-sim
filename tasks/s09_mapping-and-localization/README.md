# Stage 9: mapping and localization

At the end of this stage the Go2 builds an occupancy map of a room, a corridor and three connected rooms with slam_toolbox,
saves it, reloads it, and localises on it with AMCL from an approximate start pose. Five tasks failed and are kept as
failed: a single wall cannot be mapped (the scan matcher slides along it), the three-room map passed its 3-run test in two
of three invocations (9 of 11 mapping runs), AMCL on the three-room map jumped to the
mirror-image pose of the north-east room while the robot steered on it (RMSE 2.72 m, limit 0.15 m), after a teleport AMCL
settles on the same mirror-image pose, 1.29 m and 174 deg off, and the exact-cell IoU of the maps is 0.33 to 0.37
(limit 0.50) although they are right to within one cell.

Nothing here replaces [chapter 10](../../docs/10-mapping-and-navigation.md): the robot walks with project 7's explorer
([`explore.py`](../../projects/p07_build-a-map/explore.py), steering on `map` to `base_footprint`) and the maps are scored
with project 7's [`mapcmp.py`](../../projects/p07_build-a-map/mapcmp.py). This stage adds four small worlds, a stack
launcher with a mapping and a localisation back end, the teleport, and one acceptance test per task. Every error is
measured against `/odom_gt`, the simulator's ground truth, which is used for nothing else except choosing the initial
pose in 9.08 to 9.10.

```bash
cd go2-nav-sim && source env.sh
cd tasks/s09_mapping-and-localization
/usr/bin/python3 -m pytest -q tests        # 12 passed, no simulator
/usr/bin/python3 run.py all                # every task; each starts and stops its own stack
/usr/bin/python3 run.py 9.02               # one task;  --rescore scores the saved logs and maps again, no simulator
```

| Task | Capability | Status | Key number (ground truth) | Where |
|---|---|---|---|---|
| 9.01 | map one wall | failed | slam_toolbox 15.7 m RMS off; 0.32 m even on perfect odometry | `run.py 9.01` |
| 9.02 | map a room | verified | precision 1.000, recall 1.000 within one 5 cm cell | `run.py 9.02` |
| 9.03 | map a corridor | verified | 20 m corridor mapped at its true length | `run.py 9.03` |
| 9.04 | map connected rooms | failed | flaky: 3 of 3 here and in my rerun, 2 of 3 in a third invocation; 9 of 11 runs pass over every run on record (`results/pooled.json`) | `run.py 9.04` |
| 9.05 | loop closure on return | verified | back on A 0.049 m, 0.13 deg off; /odom 19.5 deg off | `run.py 9.05` |
| 9.06 | save the map | verified | saved file = live `/map` in 100 % of cells | `map_saver_cli` |
| 9.07 | reload it | verified | `map_server` = file in 100 % of cells, after a fix | `map_server` |
| 9.08 | localise from an approximate pose | verified | 0.32 m, 7 deg off at start, 0.084 m at the end | `loc.py init` |
| 9.09 | keep localisation while moving | failed | AMCL jumped to the mirror pose at 92 s; RMSE 2.72 m (limit 0.15) | `run.py 9.09` |
| 9.10 | kidnapped robot | failed | relocalised to the mirror pose, 1.29 m and 174 deg off | `loc.py kidnap` |
| 9.11 | compare map with world | failed | exact-cell IoU 0.33 to 0.37 (limit 0.50) | `analysis.py` |

Each number is from one `run.py all` (12 simulator stacks: 9.01 three times, 9.02, 9.03, 9.04 three times, 9.07 to 9.10
once each; 41 min wall clock) on one machine shared with other simulations
(load average 94 to 104 on 32 cores, read with `uptime` during the run). The results of the run before it are kept in
`results/runs/previous/`, older ones in `results/runs/first/`, and my rerun of 2026-11-29 (21 min at a load average of 8 to
15) in `results/runs/rerun/`; where they differ in a way that matters, both are given
below. Thresholds are in `acceptance.json`, written before the first scored run; two changes, with the old value and the
reason, are recorded there under `_changes`: the map scores (9.02) and the repeat count of 9.04. A task that raises an
exception is written to `results/<id>.json` as `failed` with the error, and `run.py all` goes on with the next one; a map
that the rigid fit cannot place at all, or that has no occupied cell, scores `fit_failed: true` (and `map_empty: true`)
with precision and recall 0 (9.01).

| File | What it does |
|---|---|
| `worlds/make_worlds.py` | the four worlds (`one_wall`, `room`, `corridor`, `rooms`), their true maps and routes, from one table |
| `up.sh` | `up.sh map <world>`: sim, estimation, slam_toolbox owning `map`; `up.sh loc <world> <map.yaml>`: sim, estimation, `map_server` + AMCL |
| `drive.py` | runs project 7's `explore.py` with a world's route; log in `results/runs/<name>.csv` |
| `loc.py` | `/initialpose`, the teleport with `/gazebo/set_entity_state`, `/reinitialize_global_localization`, a copy of `/map` |
| `analysis.py` | anchors, pose errors, map scores (through `mapcmp.py`); no ROS |
| `params/amcl.yaml` | AMCL of `nav2_params.yaml` unchanged except `set_initial_pose: false` |

### 9.01 Map one wall

**Objective.** Walk 3.5 m along a single 6 m wall and back, and map it.

**Prerequisites.** 7.15 (odometry in a feature-poor corridor), 8.09 (waypoints).

**Theory.** Scan matching finds the pose that best fits the scan to the map. For point-to-line matching the information
about the pose is $H = \sum_i \mathbf{n}_i \mathbf{n}_i^\top$ over the matched points' wall normals $\mathbf{n}_i$. A
single straight wall has one normal, so $H$ has rank 1 and its eigenvector along the wall has eigenvalue 0: a shift along
the wall does not change the fit. Only the two wall ends constrain it, and they are a few points per scan.

**Implementation.** `worlds/one_wall.world` has one 6 m wall 1.2 m to the left of A. Its true map stops at the wall's
centre line, because the far side is never in view. `run.py 9.01` maps it three times: on the normal stack, on
ground-truth odometry (`ODOM=gt up.sh`), and on ground-truth odometry with slam_toolbox's scan matching off
(`SLAM_ARGS="-p use_scan_matching:=false"`).

**Execution.** `/usr/bin/python3 run.py 9.01`

**Demonstration.**

![One wall on the normal stack: left, the saved map on the wall with the tracks; right, the whole walk, which leaves the wall and wanders south-east while both estimates stay near the start](figures/9.01_one_wall.png)

*Normal stack. Left: the saved map after the fit, black where it lies within one cell of the wall face (from x = -5.8 to
-3.5 m, recall 0.34), red where it is further off. Right: the whole walk. `/odom` and slam_toolbox's pose slid in the
first 1.4 s; steering on that pose the robot walked 57.3 m away from the wall instead of 6.9 m along it, and both legs
timed out.*

![The same walk on ground-truth odometry](figures/9.01_gtodom_one_wall.png)

*Ground-truth odometry, scan matching on: slam_toolbox's pose leaves the true path by up to 0.57 m and part of the mapped
wall (red) lies more than one cell off the face.*

**Measurement.** `results/9.01.json`:

| Run | slam_toolbox RMS error | error at the end | precision (fitted) | recall (fitted) |
|---|---|---|---|---|
| lidar odometry (the stack) | 15.66 m | 22.26 m | 0.88 | 0.34 |
| ground-truth odometry | 0.32 m | 0.42 m | 0.71 | 0.99 |
| ground-truth odometry, no scan matching | 0.0020 m | 0.0000 m | 0.80 | 1.00 |

The run before (`results/runs/previous/9.01.json`) slid less on the stack (4.98 m RMS, 16.7 m walked) and more on
ground-truth odometry (1.19 m RMS). My rerun (`results/runs/rerun/9.01_scored.json`) slid again on the stack (12.63 m RMS, 39.0 m walked). On
ground-truth odometry slam_toolbox's pose stayed within 0.031 m RMS, yet the map it saved at the end had no occupied cell
at all (22 × 121 cells, all free or unknown), and the scorer raised on the empty set
(`results/runs/rerun/9.01_raised.json`). The task loop wrote 9.01 as failed with that error and went on with 9.02 to
9.11, which is what the loop guard is for; an earlier `run.py all` in a separate copy of this stage had stopped at 9.01 on a different exception (the rigid fit's
assertion, now `fit_failed`). An empty map now scores `map_empty`,
`fit_failed`, precision and recall 0; why slam_toolbox saved it without the wall was not investigated, and that run never
reached the third, no-scan-matching mapping.

**Acceptance.** RMS error at most 0.10 m, end error at most 0.15 m, precision at least 0.90, recall at least 0.80, fit
shift at most 0.10 m. Failed: 15.66 m.

**Failure analysis.** Two estimators fail on the same geometry. `/odom` was more than 0.3 m off 1.4 s after the start
and ended 18.5 m off (`results/runs/one_wall_score.json`); in an unscored smoke run before the scored ones,
`lidar_odom.py` slid 0.95 m along the wall while the robot was still standing, with 41 matched points per scan.
slam_toolbox slides as well: with perfect odometry its pose is first more than 0.3 m off at 9.6 s, and from 32 s on for
good (`results/runs/one_wall_gtodom.csv`), and with scan matching
off it stays within 2 mm of the truth. That map still has precision 0.80; which cells are off the face was not
examined. The
correlative matcher searches a 0.5 m window per scan (`correlation_search_space_dimension` in
`src/go2_nav_sim/config/slam.yaml`) and along a single wall every position in it scores the same. A map needs geometry
in two directions; every other world in this stage has it.

**Next task.** 9.02 adds the other three walls.

### 9.02 Map a room

**Objective.** Map a 7 x 6 m room in one lap.

**Prerequisites.** 9.01, [chapter 10, 1.2](../../docs/10-mapping-and-navigation.md#12-start-slam_toolbox-so-it-owns-the-map-frame).

**Theory.** The saved map is compared with the true map on 5 cm cells. Only the wall faces the robot can see count (the
*visible outline*, mapcmp.py). With $S$ the mapped occupied cells and $T$ the visible outline,
$\text{precision} = |S \cap N(T)|/|S|$ and $\text{recall} = |T \cap N(S)|/|T|$, where $N(\cdot)$ adds the 8 neighbouring
cells: within one cell counts as a hit. The map frame is where slam_toolbox started, so the map is first placed in the
world with a rigid fit of its occupied cells to the true faces; the size of that fit is checked on its own.

**Implementation.** `up.sh map room` starts the simulator, the estimator and slam_toolbox with
`config/slam.yaml` plus the two overrides of project 7 (`map_frame:=map`, `transform_publish_period:=0.05`).
`drive.py room` walks A, (-0.5, -3.5), (-0.5, -0.5), (-4.5, -0.5), A. `map_saver_cli` saves the map at the end.

**Execution.** `/usr/bin/python3 run.py 9.02`

**Demonstration.**

![Room map after the fit with the three tracks](figures/9.02_room.png)

**Measurement.** 14.9 m walked in 68.7 s simulated. slam_toolbox's position error: 0.033 m RMS, 0.102 m max, 0.030 m
at the end. Map after the fit: precision 1.000, recall 1.000, median distance of a mapped cell to the true face 0.022 m.
The fit moved the map 0.039 m.

**Acceptance.** As 9.01. Verified.

**Failure analysis.** The first version of this test scored the map placed by the run's anchor (the true pose and
slam_toolbox's pose at the first tick) instead of the fitted map, and failed at precision 0.87. The anchor is off by
4 cm and 0.5 deg, which moves a wall 7 m away by about one cell. The two numbers are now checked separately (fitted
precision and recall, and the fit shift at most 0.10 m); the placed scores stay in the results as `precision_placed`.

**Next task.** 9.03 removes the constraint along one axis.

### 9.03 Map a corridor

**Objective.** Map a 20 m corridor, 1.8 m wide, walking 13 m in and back.

**Prerequisites.** 9.02, 7.15.

**Theory.** Inside a corridor the side walls constrain only the cross direction (9.01). Along the corridor the only
constraint is an end wall within range: `max_laser_range` is 12 m in `slam.yaml`. Walking to x = 8.5 keeps the east end
5.4 m ahead. The along-axis error shows up as a wrong length: $e = (x_\text{east} - x_\text{west})_\text{map} - 19.85$ m,
measured between the end-wall cell centres.

**Implementation.** `worlds/corridor.world`; route A, (8.5, -3.5), A.

**Execution.** `/usr/bin/python3 run.py 9.03`

**Demonstration.**

![Corridor map and tracks](figures/9.03_corridor.png)

**Measurement.** 26.4 m walked in 97.8 s simulated. Error 0.034 m RMS, 0.039 m at the end. Precision 0.990, recall
0.961. The mapped corridor has the true length: both end walls on their true cells. The run before mapped it 0.05 m (one
cell) too long, west end one cell off, and so did the rerun (`results/runs/rerun/corridor_score.json`: east end one cell
long, `length_error_abs_m` 0.05) and a run in a separate copy of this stage (files not kept): of the four runs, three mapped the corridor one cell long, all within
the 0.10 m limit.

**Acceptance.** As 9.01, plus length error at most 0.10 m. Verified.

**Failure analysis.** No failure here. The robot never had both end walls more than 12 m away; a longer corridor would
test the degenerate case, as 7.15 does for the odometry.

**Next task.** 9.04 joins rooms through doors.

### 9.04 Map connected rooms

**Objective.** Map three rooms joined by two 1 m doors, out and back (24.4 m planned).

**Prerequisites.** 9.02.

**Theory.** As 9.02.

**Implementation.** `worlds/rooms.world`: west room (start), a door in x = -2 at y = -1.5 into the south-east room, a
door in y = 0 at x = 1 into the north-east room. The route goes to (-1.0, 1.8) and back the same way to A. `run.py 9.04`
walks it three times, each on a fresh stack (logs `rooms`, `rooms_2`, `rooms_3`); run 1 is the map 9.05 to 9.11 use.

**Execution.** `/usr/bin/python3 run.py 9.04`

**Demonstration.**

![Three rooms after the fit](figures/9.04_rooms.png)

**Measurement.** Run 1: 27.6 m walked in 146.7 s simulated, error 0.153 m max. `results/9.04.json`, and my rerun of
2026-11-29 (`results/runs/rerun/9.04.json`):

| Run | RMS error | error at the end | precision | recall | fit shift |
|---|---|---|---|---|---|
| 1 (`rooms`) | 0.053 m | 0.049 m | 0.976 | 0.983 | 0.047 m |
| 2 (`rooms_2`) | 0.041 m | 0.038 m | 0.964 | 1.000 | 0.026 m |
| 3 (`rooms_3`) | 0.051 m | 0.074 m | 0.972 | 1.000 | 0.041 m |
| rerun 1 | 0.038 m | 0.010 m | 0.965 | 0.995 | 0.046 m |
| rerun 2 | 0.043 m | 0.008 m | 0.970 | 0.981 | 0.063 m |
| rerun 3 | 0.045 m | 0.010 m | 0.986 | 0.987 | 0.047 m |

A third invocation of `run.py all`, in a separate copy of this stage (its files were not kept), passed only 2 of 3: its
run 1 had precision 0.8745, recall 0.901 and fit shift 0.072 m; runs 2 and 3 passed with precision 0.9745 and 0.9515.

**Acceptance.** As 9.01, in each of 3 runs (pass rate 1.0). Passed here (3 of 3) and in my rerun (3 of 3), failed in the
third invocation (pass rate 0.667). Counting every mapping run of the rooms on this code, 9 of 11 passed. A test that passes
in two invocations of three is not verified: **failed (flaky)**, pooled rate 9 of 11.

`run.py` writes this verdict itself. Every batch on record is listed in `results/pooled.json` (the two single runs, the
three 3-run batches, each with its source), `run.py 9.04` adds its own batch there, and `judge()` writes `verified` only
when every run on record passed. So `results/9.04.json` holds `"status": "failed"` with `pooled_passed` 9, `pooled_runs` 11
and `flaky` true, although its own three runs all passed; `--rescore` re-scores the same logs and adds no batch. When the
code under test changes, the list starts again, and `acceptance.json` says why.

**Failure analysis.** Every failure on record is the same kind: the map is right in shape but some walls are mapped
off their faces, precision 0.897 in the first run (`results/runs/first/9.04.json`) and 0.8745 in the third invocation,
against 0.96 to 0.99 in the runs that passed; which cells were off was not kept in either. Before the repeat count existed
this test was one run; with it, the third invocation failed on its run 1. All 11 runs: 1 failed of 2 single runs, 3/3,
2/3, 3/3, so 9 of 11 (82 %). With 11 runs the 95 % Clopper-Pearson interval of the pass rate is 0.48 to 0.98: the test
cannot yet separate a failure rate of 5 % from one of 40 %, and a 3-run test at 82 % passes with probability
$0.82^3 = 0.55$.

*Where 0.48 to 0.98 and 0.55 come from.* Model each mapping run as a trial that passes with an unknown probability $p$,
the same for every run and independent of the others. The number of passes $K$ in $n = 11$ runs is then binomial (the
same model as 11.02, [Theory](../s11_perceptive-locomotion/README.md#1102-traversable-or-not)):

$$P(K = k \mid p) = \binom{11}{k} p^k (1 - p)^{11 - k} .$$

The Clopper-Pearson 95 % interval keeps every $p$ under which the observed $k = 9$ is in neither 2.5 % tail. Its lower
end is the $p$ at which 9 or more passes are only 2.5 % likely; check it at $p$ = 0.482:

$$\begin{aligned}
P(K \ge 9 \mid p) &= \binom{11}{9} p^9 (1 - p)^2 + \binom{11}{10} p^{10} (1 - p) + \binom{11}{11} p^{11} \\
&= 55\,p^9 (1 - p)^2 + 11\,p^{10} (1 - p) + p^{11} \\
&= 55 \times 0.001404 \times 0.2683 + 11 \times 0.0006768 \times 0.518 + 0.0003262 \\
&= 0.02072 + 0.00386 + 0.00033 = 0.0249 \approx 0.025 .
\end{aligned}$$

Its upper end is the $p$ at which 9 or fewer passes are only 2.5 % likely; check it at $p$ = 0.977:

$$\begin{aligned}
P(K \le 9 \mid p) &= 1 - P(K = 10) - P(K = 11) = 1 - 11\,p^{10} (1 - p) - p^{11} \\
&= 1 - 11 \times 0.7924 \times 0.023 - 0.7742 \\
&= 1 - 0.2005 - 0.7742 = 0.0253 \approx 0.025 .
\end{aligned}$$

Neither equation has a closed-form solution, so `terrain.clopper_pearson(9, 11)` in stage 11 solves both by bisection:
0.482 and 0.977, written 0.48 to 0.98 above. A 3-run test passes only when all three runs pass, so with independent runs
at the pooled rate $\hat p = 9/11$:

$$P(\text{3 of 3}) = \hat p^3 = \Big(\frac{9}{11}\Big)^3 = \frac{9 \times 9 \times 9}{11 \times 11 \times 11} = \frac{729}{1331} = 0.548 \approx 0.55 .$$

At the ends of the interval the same product gives $0.482^3 = 0.11$ and $0.977^3 = 0.93$: eleven runs leave the chance
that the next 3-run test passes anywhere between about one in nine and nine in ten.

The next thing to measure is which walls the failing maps put off their faces; `run.py` keeps each run's
map in `results/maps/`, so the next failure can be looked at.

**Next task.** 9.05 asks what the return did to the pose.

### 9.05 Loop closure on return

**Objective.** Show that slam_toolbox's pose is still right when the robot is back on A, and what it corrected.

**Prerequisites.** 9.04.

**Theory.** slam_toolbox publishes the correction to odometry as the transform $T_{\text{map}\to\text{odom}} =
T_{\text{map}\to\text{base}}\, T_{\text{odom}\to\text{base}}^{-1}$. When `/odom` drifts, this transform changes by the
drift; a loop closure shows as a step in it.

**Implementation.** `run.py 9.05` scores the 9.04 log, `results/runs/rooms.csv` (it maps the rooms first if that log is
missing). It needs no simulator.

**Execution.** `/usr/bin/python3 run.py 9.05`

**Demonstration.**

![Heading and position error of /odom and slam_toolbox over the rooms run](figures/9.05_correction.png)

**Measurement.** Back on A: slam_toolbox 0.049 m and 0.13 deg off, `/odom` 0.042 m and 19.47 deg off. The heading
error of `/odom` reached 23.5 deg, slam_toolbox's 7.0 deg. Over the run $T_{\text{map}\to\text{odom}}$ turned by
-19.6 deg, the heading drift it removed. In the run before, `/odom` ended 8.67 deg off.

**Acceptance.** End error at most 0.10 m and 2.0 deg. Verified.

**Failure analysis.** The correction changes in many small steps, not one step on return, so this run does not show
one discrete loop closure: scan matching against the existing map already holds the heading. `/odom`'s position stays
within 0.166 m of the truth over the whole run (`odom_max_m`, both tracks anchored at the first tick) while its heading
drifts by 19.5 deg, which suggests the EKF's yaw and the lidar odometry's position are
not consistent with each other. That was not investigated here; it belongs to stage 7.

**Next task.** 9.06 writes the map to disk.

### 9.06 Save the map

**Objective.** Save the rooms map to `.pgm` + `.yaml` and check it holds what `/map` held.

**Prerequisites.** 9.04, [chapter 10, 1.4](../../docs/10-mapping-and-navigation.md#14-save-the-map-with-map_saver_cli).

**Theory.** `map_saver_cli` in trinary mode writes occupied (value $\ge 65$) as 0, free (value $\le 100\,f$, with $f$
the free threshold) as 254 and everything else as 205.

**Implementation.** At the end of the 9.04 run: `ros2 run nav2_map_server map_saver_cli -f results/maps/rooms --free
0.19 --ros-args -p use_sim_time:=true` (9.07 explains `--free 0.19`), then `loc.py grab-map` copies the live `/map`.

**Execution.** `/usr/bin/python3 run.py 9.06`

**Demonstration.** `results/maps/rooms.yaml`:

```
image: rooms.pgm
mode: trinary
resolution: 0.05
origin: [-1.51, -1.53, 0]
```

**Measurement.** 159 x 159 cells: 1551 occupied, 22 686 free, 1044 unknown; the `.pgm` is 25 296 bytes. Every cell
equals the live `/map` (in the run before, 4 differed: the map updated between the save and the copy). The saved origin
differs from the live one by 3.6 mm: `map_saver` rounds it to 2 decimals.

**Acceptance.** Both files written, resolution 0.05 m, at least 99.9 % of cells equal. Verified.

**Failure analysis.** The 3.6 mm origin rounding is below one cell and is kept by every reload (9.07).

**Next task.** 9.07 loads the file back.

### 9.07 Reload it

**Objective.** Serve the saved map with `map_server` and check it is the file, cell for cell.

**Prerequisites.** 9.06, [chapter 10, 2.1](../../docs/10-mapping-and-navigation.md#21-serve-the-map-with-map_server).

**Theory.** `map_server` turns a grey value $v$ into $p = 1 - v/255$, occupied if $p > 0.65$, free if $p < f$. The
unknown grey 205 gives $p = 0.196$.

**Implementation.** `up.sh loc rooms results/maps/rooms.yaml` starts `map_server` and AMCL with
`nav2_bringup localization_launch.py`; `loc.py grab-map` copies `/map`.

**Execution.** `/usr/bin/python3 run.py 9.07`

**Demonstration.** First run, map saved with the default free threshold 0.25 (`results/runs/9.07_first_run_free_0.25.json`):
879 of 24 964 cells differ (the first map was 158 x 158 cells, 879 of them unknown: `results/runs/first/9.06.json`), every
one unknown in the file and free on `/map`: $1 - 879/24\,964 = 0.9648$, the 96.5 % below.

**Measurement.** With `--free 0.19`: 100 % of cells equal, same shape, origin difference 0.

**Acceptance.** All cells equal, origin within 1e-6 m. Verified after the fix; the first run failed at 96.5 %.

**Failure analysis.** With the default $f = 0.25$ written by `map_saver_cli`, the unknown grey 205 ($p = 0.196$) is
below the free threshold, so `map_server` reloads everything the robot never saw as free space. Saving with
`--free 0.19` (any value below 0.196) keeps unknown unknown. The command in chapter 10, 1.4 uses the default.
A second error appeared on the way: `localization_launch.py` only rewrites parameters that already exist in the
parameter file, so `params/amcl.yaml` needs a `yaml_filename` entry under `map_server` or the `map:=` argument is
ignored and `map_server` fails to configure.

**Next task.** 9.08 localises on the reloaded map.

### 9.08 Localise from an approximate pose

**Objective.** Start AMCL from a pose 0.3 m, -0.2 m and 8 deg away from the truth and let it converge while walking.

**Prerequisites.** 9.07, [chapter 10, 3.2](../../docs/10-mapping-and-navigation.md#32-give-amcl-its-initial-pose-with-2d-pose-estimate).

**Theory.** AMCL keeps particles $x^{[k]}$ with weights $w^{[k]} \propto p(z \mid x^{[k]}, m)$, the likelihood of the
scan $z$ in the map $m$. `/initialpose` spreads the particles with the given covariance (here 0.5 m and 0.3 rad standard
deviation, wider than the offset). It updates only after 0.05 m or 0.1 rad of motion (`update_min_d`, `update_min_a`).

**Implementation.** `params/amcl.yaml` sets `set_initial_pose: false`, so AMCL waits for `/initialpose`. `loc.py init
--offset 0.3 -0.2 8` reads the true pose once and publishes it with the offset, in the map frame (the map's fit from
9.04 gives the map frame in the world). The robot then walks two legs (7.15 m) steering on `/odom`, so a wrong AMCL
pose cannot steer it into a wall.

**Execution.** `/usr/bin/python3 run.py 9.08`

**Demonstration.**

![AMCL error after an offset initial pose](figures/9.08_error.png)

**Measurement.** Error at start 0.316 m and 7.2 deg; below 0.15 m for good after 19.8 s; at the end 0.084 m and 1.2 deg.
The run before ended at 0.042 m and 2.8 deg (`results/runs/previous/9.08.json`), the first run, on the first rooms map,
at 0.118 m and 0.0 deg (`results/runs/first/9.08.json`).

**Acceptance.** At the end at most 0.15 m and 3 deg. Verified.

**Failure analysis.** No failure. The position error fell from 0.32 m to 0.03 m in the first 6 s of the first leg, rose
to 0.22 m once more, and stayed below 0.15 m from 19.8 s on. Standing still, AMCL does not update at all, so the walk is part of the test.

**Next task.** 9.09 steers on AMCL.

### 9.09 Keep localisation while moving

**Objective.** Walk the whole rooms route steering on AMCL's pose and measure its error.

**Prerequisites.** 9.08.

**Theory.** $\text{RMSE} = \sqrt{\tfrac{1}{N}\sum_t \lVert \hat{\mathbf{p}}_t - \mathbf{p}_t \rVert^2}$ over every 20 Hz
tick, AMCL's pose $\hat{\mathbf{p}}_t$ placed in the world with the map's fit.

**Implementation.** `loc.py init` at the true pose, then `drive.py rooms --steer slam` (`explore.py` reads `map` to
`base_footprint`, here from AMCL).

**Execution.** `/usr/bin/python3 run.py 9.09`

**Demonstration.**

![AMCL error over the rooms route](figures/9.09_error.png)

**Measurement.** 81.4 m in 580.2 s simulated, 5 of 10 legs timed out. RMSE 2.717 m, max 13.868 m and 180 deg, 2.296 m
at the end. Over the first 88 s (out through the three rooms and the first leg back) RMSE 0.173 m and max 0.59 m. The
run before gave RMSE 0.153 m and max 0.367 m with no timeout (`results/runs/previous/9.09.json`), the first run, on the
first rooms map, RMSE 0.215 m and max 0.516 m (`results/runs/first/9.09.json`).

**Acceptance.** No timeout, RMSE at most 0.15 m, max at most 0.30 m. Failed: 5 timeouts, 2.717 m and 13.868 m.

**Failure analysis.** Between 90 s and 92 s, with the robot at (1.2, 1.6) in the north-east room turning towards the
door, AMCL's estimate jumped 1.9 m and 164 deg to (-0.64, 1.41): close to the true pose turned by 180 deg about the room's
centre, the mirror pose that 9.10 ends on. AMCL never came back to the true pose; the robot steered on the wrong one and
every remaining leg timed out. Before the jump the error was already above the limit, 0.173 m RMS, and it grows in the
north-east room mostly across the direction of travel (0.49 m and 33 deg at 80 s, in the turn at the far end). Four
runs gave RMSE 0.215, 0.153, 2.717 and 0.152 m (the last my rerun, `results/runs/rerun/9.09.json`: no timeout and no
jump, but a largest error of 0.53 m, so it failed too), so a repeat count belongs in this test before any tuning is
judged. AMCL's
motion noise (`alpha1` to `alpha5` = 0.2) and 120 beams were not tuned for
this stage; the same AMCL in stage 10 (10.07, three rooms on a map drawn from the geometry) gave 0.063 to 0.093 m RMSE in
the run kept as its result (`../s10_autonomous-navigation/results/10.07.json`) and 0.096 to 0.156 m in its second attempt
(`../s10_autonomous-navigation/results/runs/attempt2/10.07.json`), where the 0.15 m limit of this test comes from.

**Next task.** 9.10 moves the robot without telling AMCL.

### 9.10 Kidnapped robot

**Objective.** Teleport the localised robot 5.8 m into another room and measure whether AMCL notices and recovers.

**Prerequisites.** 9.08.

**Theory.** AMCL can only recover from a pose its particles do not cover if it injects random particles
(`recovery_alpha_slow`, `recovery_alpha_fast`, both 0 here) or is reset. `/reinitialize_global_localization` spreads the
particles over all free cells; 2000 particles cover 57 m² of mapped free space (22 686 cells) and 360 deg of heading, so a
pose and its mirror image in a near-symmetric room start with similar support.

**Implementation.** `loc.py kidnap`: after the first leg, log 3 s, teleport the robot (model `go2`) to (0.5, 1.5)
facing -x in the north-east room with `/gazebo/set_entity_state` (the `gazebo_ros_state` plugin in each world), turn on
the spot for 10 s, call `/reinitialize_global_localization`, turn for 32 s (two turns), stand for 3 s.

**Execution.** `/usr/bin/python3 run.py 9.10`

**Demonstration.**

![AMCL error through the kidnap](figures/9.10_error.png)

**Measurement.** Before the teleport 0.048 m. 10 s after it 3.84 m and 9.7 deg. After global relocalisation and two turns
1.29 m and 174 deg: the estimate ended at (-0.68, 1.24) facing -166 deg, the truth at (0.54, 1.66) facing 20 deg. The run
before gave 1.26 m and 175 deg (`results/runs/previous/9.10.json`), my rerun 1.27 m and 178 deg
(`results/runs/rerun/9.10.json`); the first run's 9.10 result was not kept.

**Acceptance.** At most 0.15 m before, at most 0.30 m at the end. Failed.

**Failure analysis.** AMCL did not notice the kidnap as such. In the 10 s after it the estimate moved 3.07 m (11.7 m of
path) while the robot only turned on the spot; AMCL moves its particles by odometry, so `/odom` must have jumped as well
(it was not logged in this test). The global reset converged on the pose rotated by 180 deg about the room's centre,
(-0.68, 1.24) instead of (0.54, 1.66), in all three runs whose result is kept; 9.09 jumped to the same mirror pose without a teleport. The north-east room is a 4 x 3 m rectangle; only its door on the south wall breaks the symmetry. More particles,
a longer walk instead of turning on the spot, or `recovery_alpha_*` above 0 are the next things to try; none was tried here.

**Next task.** 9.11 scores the four maps against the worlds.

### 9.11 Compare the map with the world

**Objective.** Score every saved map against its world with the intersection over union of occupied cells.

**Prerequisites.** 9.01 to 9.04.

**Theory.** $\text{IoU} = |S \cap T| / |S \cup T|$ on exact cells, $S$ the mapped occupied cells after the fit, $T$ the
true visible outline. If the mapped walls are $k$ cells thick where the outline is one, $|S| = k|T|$ and
$\text{IoU} \le 1/k$ even when every outline cell is hit.

**Implementation.** `analysis.score_map` for each `results/maps/<world>.yaml` against `worlds/<world>.yaml`.

**Execution.** `/usr/bin/python3 run.py 9.11` (no simulator; it maps a world first if its map is missing)

**Demonstration.**

![The four maps after the fit: black within one cell of a true face, red further](figures/9.11_maps.png)

**Measurement.**

| World | IoU, fitted | IoU, placed | precision | recall | mapped cells / outline cells | outline cells hit exactly |
|---|---|---|---|---|---|---|
| room | 0.353 | 0.289 | 1.000 | 1.000 | 1.50 | 65 % |
| corridor | 0.373 | 0.380 | 0.990 | 0.961 | 1.44 | 66 % |
| rooms | 0.329 | 0.291 | 0.976 | 0.983 | 1.53 | 63 % |
| one_wall (9.01) | 0.230 | 0.086 | 0.879 | 0.336 | 0.27 | 24 % |

In the run before, the three closed worlds gave IoU 0.33 to 0.44 (`results/runs/previous/9.11.json`).

**Acceptance.** Exact-cell IoU at least 0.50 on room, corridor and rooms. Failed: 0.33.

**Failure analysis.** The maps are right to within a cell (precision and recall above 0.96), and the IoU is still low:
the mapped walls are 1.4 to 1.5 cells thick, which caps IoU near 0.7, and a wall face that falls on a cell border is
mapped in the cell in front as often as in the cell behind. Exact-cell IoU on 5 cm cells measures the rasterisation as
much as the map; the threshold of 0.50 was set without knowing that. The one_wall map is from the 9.01 run that walked away from
the wall: recall 0.34.

**Next task.** [Stage 10](../s10_autonomous-navigation/README.md), 10.07, navigates the same three rooms.
