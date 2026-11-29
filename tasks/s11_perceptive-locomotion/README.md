# Stage 11. Perceptive locomotion and terrain-aware navigation

At the end of this stage the Go2 in Gazebo finds a step in one depth image to within a few millimetres in height (0.65 to
3.34 mm over ten runs) and 0.7 mm in edge position. It has measured, with 10 blind walks per height in four separate
sweeps, that its raised trot gets up 3 cm every time and 4 cm 37 times in 40, and it decides with a limit of 3 cm and a
height error of 3.4 mm that are both frozen, so that the tests built on them do not move between runs. It walks up to a
step but does not stop where it aims: in three runs of 9 approaches, 7, 6 and 4 ended within 3 cm and 3° (11.04 fails, and
says why: the odometry over the last 0.75 m, walked blind, and the stop and turn back after it, of comparable size,
3.1 to 4.7 cm rms against 1.8 to 4.2 cm rms over the three runs). It climbs
and descends a 2 cm step on its own, and the same perception, handed to the stage 5 MuJoCo crawl, puts that crawl's feet on
the top too. It steps over a 2 cm bar, walks around a 10 cm one, and crosses a course of bars, blocks and rough ground on a
2.5D map that it builds and replans every second, without touching what it cannot climb, in 23 of 25 runs (11.10). Where
this stops, in numbers: CHAMP's gait is blind, so the decision rule trusts it to 3 cm, while the stage 5 crawl, which
chooses its footholds, climbs 11 cm on the same robot model.

Everything that decides uses the robot's own sensors and `/odom` (lidar odometry and EKF). Gazebo's ground truth
(`/odom_gt`, `/gazebo/link_states`) is read to score, to set up a trial (where to spawn a step relative to the robot), and in
three places that are stated where they occur: the goal of 11.07 to 11.10, given in the world, is put into `odom` once at the
start; 11.02 holds the heading on ground truth because it measures the gait, not the estimator; and 11.03 places one view
with the true planar pose to separate the perception error from the odometry error.

Run everything from the repository root:

```bash
cd go2-nav-sim
source env.sh
python3 -m pytest -q tasks/s11_perceptive-locomotion/tests        # 20 tests, no simulator, about 15 s
python3 tasks/s11_perceptive-locomotion/run.py all                 # every task, about 1.5 h; or one id, e.g. run.py 11.01
```

`run.py` starts the simulator (`launch/sim_s11.launch.py`: sim.launch.py plus a `gait` argument, world
`worlds/s11_arena.world`: the arena plus `gazebo_ros_state`) and the estimation launch when they are not running, with logs in
`logs/`. Steps, bars, slabs and rough patches are spawned per trial through `/spawn_entity`, and the robot is put back on
marker A through `/gazebo/set_entity_state`, which is much faster than a restart; the estimation is restarted after each
put-back so that the lidar odometry does not try to register the jump. The stage runs CHAMP with `swing_height` 0.08 m
(stage 4's `params/gait_swing008.yaml`); 11.02 also measures the default 0.04 m. Each task writes `results/<id>.json` with its
metrics, the thresholds from `acceptance.json` (written before the first run, never loosened; every later change to a test,
to its text or to the procedure it checks is listed there under `changes` with the old value and the reason) and the verdict.
11.05 also runs the stage 5 MuJoCo crawl, with `.venv-modules/bin/python` (the stage 5 environment). Failed earlier versions that taught something are kept as
`results/<id>_<what>_v<n>.json`. Stop the stack with `bash scripts/stop.sh`.

| Id | Capability | Status | Key number | Where it lives |
|---|---|---|---|---|
| 11.01 | detect a step (depth, lidar) | verified | depth: height within 1.33 mm, edge within 0.47 mm and 0.10° on 4 steps; lidar: 1.45 mm, 4.9 mm, 0.75° (ten runs: depth height 0.65 to 3.34 mm, lidar edge 2.4 to 11.4 mm; $\sigma$ frozen at 3.4 mm) | `terrain.detect_step`, stage 6 `perception.py` |
| 11.02 | traversable or not | verified | raised gait, 10 trials per height, four sweeps: 2 and 3 cm 10/10 each time, 4 cm 9, 10, 9, 9 of 10, 5 cm 8, 6, 4, 6, 6 cm 0; decision limit 3 cm and $\sigma$ 3.4 mm frozen; 4 decision steps: 2 cm traversable and climbed 10 of 10, 3 of 4 agree with the 10-walk outcome, none unsafe | `run.py ascent_trial`, `terrain.classify`, `terrain.clopper_pearson` |
| 11.03 | foothold estimate | verified | precision 0.998, recall 0.981, nearest valid cell 3.4 cm from the edge | `terrain.foothold_region` (module 14 `foothold_cost`), `terrain.fill_holes` |
| 11.04 | approach and align | failed | 9 approaches per run, 3 runs: 7, 6 and 4 of 9 inside both limits; front-foot error worst −4.4, +3.5, +6.1 cm (limit ±3 cm), heading worst 1.10°, 4.12°, 3.90° (limit 3°); the miss is the blind walk's odometry (3.1 to 4.7 cm rms) plus the stop and the turn back (belief error 1.8 to 4.2 cm rms) | `run.py approach`, `final_walk`, project 4 `polar.py` |
| 11.05 | climb one step | verified | 5 of 5 on a 2 cm step; the stage 5 MuJoCo crawl, planning on the same perception, 5 of 5 | `run.py climb_trial`, `mujoco_path.py` |
| 11.06 | descend one step | verified | 5 of 5 off a 2 cm platform in each of 3 runs; largest drop error 0.04, 3.3 and 2.2 mm (limit 10 mm) | `terrain.detect_step(down=True)` |
| 11.07 | step over vs go around | verified | 2 cm bar stepped over, 10 cm bar walked around, both goals within 0.13 m | `run.py navigate`, `terrain.nav_cost`, module 14 `astar` |
| 11.08 | simple uneven surface | verified | 3 of 3 patches of 2 cm blocks crossed in each of 3 runs, tilt ≤ 7.9°; 6 cm patches refused, and crossed blind 6 of 9 times, at up to 29.9° of tilt | `terrain.local_step` |
| 11.09 | traversability-aware route | verified | around an 8 cm slab that the 2D scan does not see, without touching it, over a 2.5 cm one; 0.12 m from the goal | `run.py navigate`, `planar_plan`, `route_costs` |
| 11.10 | mixed-terrain environment | failed | flaky (`results/pooled.json`): bar, rough patch and 15 cm block on one course: 23 of 25 runs reached the goal since the mixed-pixel fix (5-run batches: 3/5, 5/5, 5/5, 5/5, 5/5); both failures were spurious cells that made the goal lethal | `run.py t1110` |

The order is the order of dependence. 11.01 is perception only. 11.02 turns a height into a decision, and it needs a number
that only an experiment gives: the limit of the gait. 11.03 to 11.06 use one view at a time; 11.07 to 11.10 accumulate views
into a map and plan on it. Each task's Failure analysis lists the versions that did not work; most of what this stage
teaches is in them.

### 11.01 Detect a step

**Objective.** Find a step in front of the robot from one depth view, and from one lidar sweep, and report its height, the
distance to its near edge and the direction of that edge, each with a measured error.

**Prerequisites.** [6.16 and 6.17](../s06_sensors-and-perception/README.md) (a raised platform from depth, the code reused
here), [chapter 5](../../docs/05-frames-and-tf2.md) (TF), [6.08](../s06_sensors-and-perception/README.md) (the lidar cloud).

**Theory.**

*Intuition.* A step is two horizontal planes joined by a vertical one. If you know which plane you are standing on, the step
is "the other plane", its height is the distance between the two, and its edge is where the vertical plane (the riser) meets
the floor. Everything below is that sentence written with numbers.

*Points in a level frame.* Pixel $(u, v)$ with depth $z$ (metres along the optical axis) back-projects through the pinhole model to

$$\mathbf p_C = z\,K^{-1}\begin{bmatrix}u\\v\\1\end{bmatrix} = \begin{bmatrix} z\,(u-c_x)/f_x\\ z\,(v-c_y)/f_y\\ z\end{bmatrix},$$

and into the frame $F$ = `base_footprint` with the TF of the image's own stamp, $\mathbf p_F = R_{FC}\,\mathbf p_C + \mathbf t_{FC}$.
$F$ is gravity aligned (trunk_tf.py removes roll and pitch with the IMU), so "up" is $\mathbf e_z$ and heights can be compared
directly. Use the stamp of the image, not the latest TF: the trunk rocks at the trot frequency (2 Hz here, two 0.25 s
stances per cycle), and a transform from another instant tilts the cloud by however much the trunk moved in between.

*Which plane is the floor.* Fit the floor only to points within 8 mm of the floor height $z_0$ that you measured on flat
ground, then height above it is $h_i = \mathbf n_f^\top \mathbf p_i + d_f$ (unit normal $\mathbf n_f$, from a least-squares
plane fit: $\mathbf n_f$ is the eigenvector of the smallest eigenvalue of the points' covariance). The step top is the most
populated 5 mm bin of $h$ between 1.5 and 50 cm, refined by a plane fit and kept to its largest connected patch.

*The edge as a line.* The riser points ($0.2H < h < 0.8H$) are, seen from above, a line. A line $\mathbf n^\top \mathbf p = c$
with $\lVert\mathbf n\rVert = 1$ that minimises the squared perpendicular distances

$$J(\mathbf n, c) = \sum_i (\mathbf n^\top \mathbf p_i - c)^2$$

has $\partial J/\partial c = 0 \Rightarrow c = \mathbf n^\top \bar{\mathbf p}$ (it passes through the centroid). Substituting,
$J = \mathbf n^\top S\, \mathbf n$ with the scatter matrix $S = \sum_i (\mathbf p_i - \bar{\mathbf p})(\mathbf p_i - \bar{\mathbf p})^\top$.
Minimising $\mathbf n^\top S \mathbf n$ subject to $\mathbf n^\top \mathbf n = 1$ with a Lagrange multiplier gives
$S\mathbf n = \lambda \mathbf n$: $\mathbf n$ is the eigenvector of the smallest eigenvalue, and $J_{\min} = \lambda_{\min}$, so
$\sqrt{\lambda_{\min}/N}$ is the rms distance of the points from the line (`rms_line`). The sign of $\mathbf n$ is chosen to point
from the robot into the step; $c$ is then the distance to the edge (`offset`) and $\operatorname{atan2}(n_y, n_x)$ its direction.

*What each sensor can see.* The depth camera looks horizontally with a vertical half angle
$\alpha = \arctan\!\big((h_{\mathrm{img}}/2)/f_y\big)$. With $f = (640/2)/\tan(1.2/2) = 467.7$ px (sensors.xacro: 640 x 360,
horizontal FOV 1.2 rad), $\alpha = \arctan(180/467.7) = 21.05°$. The camera is 0.260 m above `base_footprint` and the floor is
at $z_0 = 15$ mm in that frame (measured below), so the lens is $0.245$ m above the floor and the first floor point it sees is
$0.245/\tan 21.05° = 0.636$ m in front of it, $0.28 + 0.636 = 0.916$ m in front of the base. The first cloud I recorded on
flat floor started at 0.908 m; with the 8 cm step in view the nearest point is 0.87 m, on the riser, which stands up into the
field of view. Closer than that the camera is blind. The top edge of a step of height $h$ stays visible down to
$0.28 + (0.245 - h)/\tan 21.05°$, 0.84 m for 3 cm.

The lidar (16 beams, $-15°$ to $+15°$ in 2° steps, 0.315 m above the floor) puts beam $k$ on a surface of height $h$ at
range $d_k = (0.315 - h)/\tan\theta_k$. Neighbouring beams land

$$\Delta d \approx \frac{\partial d}{\partial \theta}\,\Delta\theta = \frac{(0.315 - h)\,\Delta\theta}{\sin^2\theta}$$

apart. On the top of the 12 cm step 1.6 m ahead: $\theta = 7°$ lands at $0.195/\tan 7° = 1.59$ m, $\theta = 5°$ at 2.23 m. The
lidar samples that surface in two lines 0.64 m apart; the camera samples it every few millimetres.

*Worked example (8 cm step, 1.0 m, normal 15°).* 49 608 top points and 20 165 riser points from three median-filtered depth
images; height 7.87 cm (true 8.00), edge offset 0.9397 m against 0.9393 m true, direction 15.06° against 15.03°; the riser
points lie within 0.02 mm rms of the fitted line. The lidar on the same step: 463 top points, 97 riser points, height 7.94 cm,
offset error 1.6 mm, direction error 0.04°, riser rms 9.6 mm (its range noise is 1 cm, sensors.xacro).

**Implementation.** `terrain.detect_step()` (floor window, height histogram, riser line), reusing stage 6's `backproject`,
`ransac_plane`, `fit_plane` and `cluster` from `tasks/s06_sensors-and-perception/perception.py`. `terrain.calibrate_floor()`
measures $z_0$. `run.py`: `sense()` takes the median of three depth images and one cloud, both transformed with TF at their own
stamps; `t1101` spawns each step through `/spawn_entity` (`worlds/s11_worlds.py box_sdf`), detects it and compares with the
true edge from the spawned box (`terrain.true_edge`).

**Execution.**

```bash
source env.sh
python3 tasks/s11_perceptive-locomotion/run.py 11.01      # starts the simulator if needed; about 1 min
```

**Demonstration.**

![Depth image of an 8 cm step with the top and the riser coloured, and a top view of depth and lidar points with the true and fitted edge lines](figures/11.01_step_detect.png)

The left image is the depth view of the 8 cm step: amber is what the detector called the top, blue the riser. On the right the
two fitted edges lie on the dashed true edge. The lidar's rings are visible as arcs: two of them cross the top.

**Measurement** (`results/11.01.json`, floor at $z_0$ = 14.9 mm in this run).

| Step | Depth: height error | Depth: edge error | Depth: direction error | Lidar: height error | Lidar: edge error | Lidar: direction error |
|---|---|---|---|---|---|---|
| 3 cm, +12°, 1.2 m | −0.35 mm | 0.47 mm | 0.10° | −0.36 mm | −4.9 mm | 0.75° |
| 5 cm, −8°, 1.2 m | −0.26 mm | −0.19 mm | −0.04° | −0.14 mm | 2.3 mm | 0.08° |
| 8 cm, +15°, 1.0 m | −1.33 mm | 0.35 mm | 0.03° | −0.58 mm | 1.6 mm | 0.04° |
| 12 cm, 0°, 1.6 m | 0.08 mm | 0.14 mm | −0.07° | −1.45 mm | −0.7 mm | 0.08° |

**Acceptance.** Depth found all four steps; largest errors 1.33 mm in height (limit 10 mm), 0.47 mm in edge distance (limit
30 mm) and 0.10° in direction (limit 3°): **verified**. The lidar numbers are reported, not judged.

These numbers move from run to run. `run.py 11.01-repeat` runs the same four steps again without touching
`results/11.01.json`: three times on 2026-11-29 morning (`results/11.01-repeat_v1.json`) and five times later that day
(`results/11.01-repeat.json`, which also keeps each step's height error). A `run.py all` the same day in a separate copy of this stage (ROS domain 85) is kept as
`results/11.01_domain85.json`. Largest errors per run:

| Run | Depth height | Depth edge | Depth direction | Lidar height | Lidar edge | Lidar direction |
|---|---|---|---|---|---|---|
| `results/11.01.json` | 1.33 mm | 0.47 mm | 0.10° | 1.45 mm | 4.9 mm | 0.75° |
| repeat v1, 1 | 2.26 mm | 0.41 mm | 0.02° | 1.06 mm | 2.9 mm | 0.34° |
| repeat v1, 2 | 1.25 mm | 0.50 mm | 0.03° | 0.93 mm | 2.4 mm | 0.50° |
| repeat v1, 3 | 1.11 mm | 0.52 mm | 0.02° | 1.12 mm | 8.3 mm | 0.87° |
| repeat, 1 | 0.65 mm | 0.45 mm | 0.04° | 1.15 mm | 11.3 mm | 0.52° |
| repeat, 2 | 1.23 mm | 0.66 mm | 0.01° | 0.82 mm | 5.4 mm | 0.61° |
| repeat, 3 | 1.23 mm | 0.48 mm | 0.01° | 0.92 mm | 5.1 mm | 0.62° |
| repeat, 4 | 1.21 mm | 0.66 mm | 0.06° | 0.87 mm | 6.8 mm | 0.57° |
| repeat, 5 | 0.71 mm | 0.41 mm | 0.02° | 1.17 mm | 4.9 mm | 0.36° |
| domain 85, `run.py all` | **3.34 mm** | 0.51 mm | 0.05° | 0.76 mm | **11.4 mm** | 0.91° |

Over these ten runs the depth height error ranged from 0.65 to 3.34 mm, a factor of 5, and the lidar edge error from 2.4 to
11.4 mm. The depth edge (thousands of nearly noise-free riser points) stayed within 0.66 mm in every run; the lidar edge
comes from a few dozen riser points with 1 cm of range noise each, so it moves by millimetres. Two things in the
per-step errors of the five later repeats matter for what follows. Every one of the 20 height errors is negative (the step
reads 0.13 to 1.23 mm low), so the error has a bias, not only a spread; and the largest come from the 8 and 12 cm steps,
whose tops are furthest from the floor points the floor fit uses (a residual tilt $\delta$ of the frame turns into a height
error of $\delta$ times that distance: 0.1° over 1 m is 1.7 mm). The domain-85 run's 3.34 mm is the 8 cm step again.

*What this means for $\sigma$.* Later tasks decide with $\hat h + 2\sigma \le h_{\lim}$ (11.02). Until 2026-11-29 every
task read $\sigma$ from the latest `results/11.01.json`, so a decision moved with the noise of one 11.01 run: with the
domain-85 run's 3.34 mm the 2.5 cm decision step of 11.02 flipped to not traversable and 11.02 failed (11.02, Failure analysis).
$\sigma$ is now frozen in `acceptance.json` as `sigma_m` = 3.4 mm, the largest error of all ten runs rounded up, and every
11.01 run from now on reports `within_frozen_sigma`; all ten runs above are within it. With a biased error, $2\sigma$ is not a 97.7 % bound of a
Gaussian; it is a margin twice the worst error seen, which is what a decision near a limit needs.

The RANSAC step in the edge fit (`terrain.ransac_line`) was added after the run in `results/11.01.json`, for 11.04; these
four steps are spawned with no side face in view, the case in which both fits take the same riser points.

**Failure analysis.** The detector went through three versions before this one; the two that ran as acceptance tests are kept.

1. My first detector fitted the floor with RANSAC over all points. With the step filling the lower half of the image, the
   largest plane was the step top: the "floor" came out at 8 cm and nothing was detected. The fix uses what the robot knows:
   it stands on the floor.
2. The second version took the floor from points within 2.5 cm of $z = 0$ in `base_footprint`. That passed, but the 8 cm step
   read 4.46 mm low (`results/11.01_floor_window_v1.json`). Plotting the cloud showed why: the floor is not at $z = 0$ in
   `base_footprint` but at 15.4 mm (trunk_tf.py puts the frame at the kinematic foot height, and in Gazebo the feet sit about
   1.4 cm lower than that; I did not chase where exactly). A 2.5 cm window around 0 therefore held only the lower part of the
   floor plus the bottom of the riser, and the fitted floor tilted by about 0.1°. Over the 1.3 m from the floor points to the
   step top, a 0.11° tilt is $1.3 \times 0.0019 = 2.5$ mm. Measuring $z_0$ on flat ground once and using an 8 mm window cut
   the error to 1.39 mm (`results/11.01_lidar_cluster_v2.json`).
3. The lidar first missed the 12 cm step at 1.6 m by 0.76 m (`results/11.01_lidar_cluster_v2.json`): the two lidar lines on
   its top are 0.64 m apart (Theory), the 0.15 m clustering radius that suits depth split them, the farther line won, and the
   riser was then searched behind it. A 0.8 m radius for the lidar fixed it (offset error 1.0 mm).

Tips: always plot the points in the frame you think you are in before you trust a plane fit; check that the floor reads 0 there.
Give every sensor its own clustering radius, derived from its sampling ($\Delta d$ above), not copied from another. Depth in
this simulator is nearly noise free (riser line rms 0.02 to 1.8 mm, `rms_line_m`); a real RGB-D camera at 1 m has a few millimetres of
noise that grows with the square of the range, and the riser of a 3 cm step would then be a band of noisy points, not a line.

**Next task.** 11.02 compares this height with what the robot can actually climb.

### 11.02 Traversable or not

**Objective.** Decide from a detected height whether the robot can climb a step, using a limit measured on this robot and
this gait, and check the decision by trying.

**Prerequisites.** 11.01; [4.17](../s04_basic-locomotion/README.md) (swing height and the measured foot clearance);
[5.08](../s05_terrain/README.md) (the single-step ascent in MuJoCo).

**Theory.**

*Intuition.* A detected height means nothing until you compare it with what the legs can do, and that number belongs to the
controller, not to the robot. The same Go2 model climbs 11 cm under the stage 5 MuJoCo crawl, which places every foot on
a chosen foothold, and about 3 cm under CHAMP's blind trot. So the limit has to be measured for the gait you will use, the
measurement has to be repeated enough to mean something, and the decision has to leave room for the perception error.

*Why a blind trot stops at a few centimetres.* CHAMP lifts each foot along a fixed curve in the body frame; it does not know
where the edge is. Model the foot height during swing as $z(\varphi) = c\,\sin(\pi\varphi)$, $\varphi \in [0, 1]$ the swing
phase and $c$ the peak clearance, and assume the edge is met at a phase $\varphi_e$ that is uniformly distributed (the gait
does not know where the edge is either). The foot clears the edge when $z(\varphi_e) \ge h$:

$$c\sin(\pi\varphi_e) \ge h \iff \varphi_e \in [a, 1 - a],\quad a = \frac{1}{\pi}\arcsin\frac{h}{c},\qquad
P(\text{clear}) = 1 - 2a = 1 - \frac{2}{\pi}\arcsin\frac{h}{c}\quad (h \le c).$$

Stage 4 measured the peak clearance: $c$ = 2.12 cm with `swing_height` 0.04 m and 6.23 cm with 0.08 m (4.17). For the raised
gait the model gives 0.68 at 3 cm, 0.56 at 4 cm, 0.41 at 5 cm and 0.17 at 6 cm per foot and attempt; for the default gait
the heights above $c$ cannot be cleared at all. A missed edge is not always fatal, which brings in the second piece of
geometry: the foot is a sphere of radius $r$ = 22 mm. When the edge is lower than the sphere's centre ($h < r$), the contact
normal from the edge to the centre points upwards, at $\beta = \arcsin\big((r - h)/r\big)$ above the horizontal, so a foot
that moves up while pushing slides up the edge. When $h > r$ the normal points down and the foot jams under the edge unless it
is already above it. Measurement below says how far this model goes.

*How many trials a limit needs.* If a height succeeds with probability $p$ and the trials are independent, the number of
successes in $n$ trials is binomial, $P(K = k) = \binom nk p^k (1-p)^{n-k}$. Two numbers follow from it.

First, what a clean record proves. All $n$ succeed with probability $p^n$. The smallest $p$ that still makes a clean record
at least 5 % likely solves $p^n = 0.05$:

$$p_{\min} = 0.05^{1/n}:\qquad n = 2 \Rightarrow 0.22,\qquad n = 10 \Rightarrow 0.74,\qquad n = 29 \Rightarrow 0.90 .$$

"2 of 2" is compatible with a height that fails three times in four. To show $p \ge 0.9$ with 95 % confidence and no
failure you need $n \ge \ln 0.05/\ln 0.9 = 28.4$, so 29 clean trials.

Second, an interval for any $k$. The Clopper-Pearson 95 % interval is the set of $p$ for which the observed $k$ is in
neither 2.5 % tail: the lower end solves $P(K \ge k \mid p) = 0.025$, the upper end $P(K \le k \mid p) = 0.025$. Both tails
are monotonic in $p$, so `terrain.clopper_pearson` finds them by bisection (`tests/test_terrain.py` checks them against
$p^{10} = 0.025$ and $(1-p)^{10} = 0.025$). For 10 trials: 10 of 10 gives 0.69 to 1.00, 9 of 10 gives 0.55 to 1.00, 8 of 10
gives 0.44 to 0.97. Ten trials make the limit reproducible to about one sweep step, not certain; they are what the machine
time of this stage allowed (35 min for the 100 walks of one run of 11.02).

*Measured limit and decision limit.* The sweep gives a measured limit: the highest height that, with every lower height,
succeeded at least 9 times in 10. The decision rule uses a decision limit, `limit_m` in `acceptance.json`, frozen at 3 cm
before the 10-trial sweep ran. Every later task builds its test heights from it (11.05 and 11.06 use $h_{\lim} - 1$ cm, and
so does the low bar of 11.07), and while the limit came from a 2-trial sweep, those heights moved with it: the domain-85
run (`results/11.02_domain85.json`) gave 4 cm where the first run gave 3 cm. The sweep now checks the frozen value: `rate_at_limit`, the lowest success
rate at or below 3 cm, must be at least 0.9. If a sweep measures a higher limit, the decision limit is conservative; if it
measures a lower one, 11.02 fails and the frozen value has to come down, with every task that depends on it.

*Decision with uncertainty.* Classify a step as traversable when

$$\hat h + k\,\sigma \le h_{\lim},$$

with $\sigma$ the depth height error of 11.01 and $k = 2$. $\sigma$ is frozen in `acceptance.json` (`sigma_m` = 3.4 mm), the
largest error of all ten 11.01 runs on record (11.01). It used to be read from the latest `results/11.01.json`, and the
decisions then moved with one run's noise (Failure analysis 3). Because the 11.01 errors are biased (all 20 of the last
repeats read low), $2\sigma$ is a margin of twice the worst error seen, not a 97.7 % Gaussian bound.

*Worked example.* The largest height this rule lets through is $h_{\lim} - 2\sigma = 3 - 2 \times 0.34 = 2.32$ cm. The
2 cm decision step was detected at 1.97 cm: $1.97 + 0.68 = 2.65 \le 3$, traversable, and it climbed 10 of 10. The 2.5 cm
step was detected at 2.47 cm: $2.47 + 0.68 = 3.15 > 3$, not traversable, although it climbed 10 of 10. With the old
$\sigma$ of 1.33 mm the limit of the rule was 2.73 cm, and the same step read 2.48 cm and was traversable. That is the price
of a repeatable decision: about 4 mm of climbable height given up, in exchange for decisions that do not change when one
calibration run is noisy. The 4.5 cm step: $4.47 + 0.68 = 5.15 > 3$, not traversable, and with 8 of 10 walks it is not
climbable by the 9-in-10 rule either. The margin that matters most is still the limit, not $\sigma$: the frozen 3 cm sits
one sweep step below the measured 4 cm, whose rate was 9, 10, 9 and 9 of 10 in four sweeps.

*Which decision steps the test needs.* A test of a decision rule has to contain a case the rule lets through, or its safety
check cannot fail. Every step above 2.32 cm is refused by construction, so a test made only of 2.5, 4.5 and 6.5 cm steps
has $n_\text{unsafe} = 0$ whatever the gait does. The 2 cm step is the case that exercises it: classified traversable, it
must then climb at least 9 times in 10, or the decision was unsafe. `n_traversable` ≥ 1 in `acceptance.json` keeps the test
from losing that case again.

**Implementation.** `run.py`: `ascent_trial()` puts the robot on A, spawns the step 0.6 m ahead, walks at 0.2 m/s with the
heading held on ground truth (so this measures the gait, not the estimator) until the base is 0.55 m past the edge or 25 s
pass, stands 1.5 s and reads the four foot centres from `/gazebo/link_states` (stage 4's `foot_from_calf`); a foot is up when
its centre is at least $h/2$ above its standing height (11.05 Theory says why not $h$ + 1 cm). `sweep()` runs 10 trials per
height, 2 cm upwards, and stops after the first height with no success. `t1102` sweeps both gaits (each needs its own
simulator start: CHAMP reads `swing_height` once, at start-up), then runs the decision test with the frozen limit and
the frozen $\sigma$: each test step is detected once, classified, and walked blind 10 times (`DEC_TRIALS`), and it counts as
climbable when at least 9 of the 10 walks succeed (`DEC_MIN`, the sweep's rule).
`terrain.classify()` is the rule above, `terrain.rate_limit()` the 9-in-10 rule. The raised gait is stage 4's
`params/gait_swing008.yaml`, passed through `launch/sim_s11.launch.py gait:=...` (sim.launch.py with one more argument).

**Execution.** `python3 tasks/s11_perceptive-locomotion/run.py 11.02` (two simulator starts, 110 blind walks; 38 min at a
load average of 3).

**Demonstration.**

![Success rate with its 95 % interval per height for both gaits, and the base height over distance past the edge for a 3 cm success and a 4 cm failure](figures/11.02_ascent_limit.png)

On the left, grey is the default gait and blue the raised one; the dotted line is the 9-in-10 rule, the dashed one the frozen
decision limit. On the right, the base of a 3 cm success climbs by 3 cm over the 0.4 m where first the front and then the
rear feet go up; the 4 cm failure climbs, then bounces between 0 and 5 cm at 0.2 m past the edge, where one rear leg
keeps hitting the riser. The diamonds are the four decision steps at their 10-walk success rate, green if classified
traversable: the 2 cm step is green at 10 of 10, and the 2.5 cm step is red at 10 of 10, the cost of the margin (Worked
example). The traces are raw 50 Hz ground truth; the ±1 cm ripple is the trot.

**Measurement** (`results/11.02.json`, 2026-11-29 evening, 10 trials per height). The sweep has now run four times on the
same code: `results/11.02_single_walk_decisions_v2.json`, a run in a separate copy of this stage
(`results/11.02_domain85.json`), `results/11.02_three_steps_v3.json` (the 3-step decision test) and this one.
Successes out of 10, per run in that order:

| Gait | 2 cm | 3 cm | 4 cm | 5 cm | 6 cm | Measured limit (each run) |
|---|---|---|---|---|---|---|
| default (`swing_height` 0.04 m, clearance 2.12 cm) | 8 / 9 / 8 / 8 | 0 / 0 / 0 / 0 | | | | none / 2 cm / none / none |
| raised (0.08 m, clearance 6.23 cm) | 10 / 10 / 10 / 10 | 10 / 10 / 10 / 10 | 9 / 10 / 9 / 9 | 8 / 6 / 4 / 6 | 0 / 0 / 0 / 0 | 4 cm in all four |

Pooled over the four runs: raised 2 and 3 cm 40 of 40 each (Clopper-Pearson 95 %: 0.91 to 1.00), 4 cm 37 of 40 (0.80 to
0.98), 5 cm 24 of 40 (0.43 to 0.75); default 2 cm 33 of 40 (0.67 to 0.93). The ends reproduce exactly (2 and 3 cm always,
6 cm never); the middle moves by as much as its intervals allow: 5 cm went 8, 6, 4, 6 of 10, and the default gait's 2 cm
passed the 9-in-10 rule once in four runs. "4 cm succeeded 9 times in 10" is one run's draw of a rate near 0.93. The default gait did not get worse with more
trials: 2 of 2 in the 2-trial run, then 8, 9, 8 and 8 of 10, a rate near 0.8 that two trials could not see.

How they failed in this run, from `feet_z` (the absolute height of each foot centre at the end, front left, front right,
rear left, rear right; standing on the floor it is 0.7 to 0.9 cm, `feet_z_floor`, and on a step of height $h$ about
$h$ + 0.8 cm). The default gait at 2 cm, both failures: [2.7, 2.8, 0.8, 0.8] and [2.8, 2.8, 0.8, 0.9] cm, front feet up,
rear feet down. At 3 cm, "stuck at the edge" every time: 4 of 10 with all four feet still at 0.7 to 0.9 cm (the front feet
never got up), 6 with the front feet up at 3.7 to 3.9 cm (2 of 10 in the run before: which of the two happens is itself a
rate). The raised gait at 5 and 6 cm failed 14 times: both front feet up and both rear feet down in 9 (all at 6 cm), three
feet up and one rear foot down in 4, front left and rear left up in 1 ([5.9, 0.8, 5.9, 0.9] cm, "not all feet on top"),
the base tilted 17.0 to 29.3°. Its one failure at 4 cm also had three feet up: [5.1, 4.8, 4.9, 0.8] cm, rear right down,
tilted 18.5°. The largest tilt of the successes grows with the height: 5.9 to 7.6° at 2 cm, 7.7 to 10.8° at 3 cm, 10.0 to
20.7° at 4 cm, 14.7 to 24.9° at 5 cm.

Decision test (raised gait, decision limit 3 cm, $\sigma$ = 3.4 mm frozen; each step detected once and walked 10 times):

| True height | Detected | Decision | Blind ascents | Climbable (≥ 9 of 10) | |
|---|---|---|---|---|---|
| 2 cm | 1.97 cm | traversable | 10 of 10 (0.69 to 1.00) | yes | agree, and safe |
| 2.5 cm | 2.47 cm | not traversable | 10 of 10 (0.69 to 1.00) | yes | disagree, on the safe side |
| 4.5 cm | 4.47 cm | not traversable | 8 of 10 (0.44 to 0.97): 2 not all feet on top | no | agree |
| 6.5 cm | 6.47 cm | not traversable | 0 of 10, all stuck at the edge | no | agree |

The run before, without the 2 cm step (`results/11.02_three_steps_v3.json`), gave the same three rows to within 0.2 mm of
detected height: 2.45, 4.48 and 6.46 cm, 10, 8 and 0 of 10. Pooled, the 4.5 cm step climbed 16 of 20 (0.56 to 0.94).

The stage 5 MuJoCo crawl climbs 11 cm (`tasks/s05_terrain/results/5.08.json`: `max_successful_height_m` 0.11,
`ascent_success_rate` 1.0), and 5.08 is now verified, with a largest stance slip of 0.87 mm against its 10 mm budget. 11.05
drives that crawl with this stage's perception.

**Acceptance.** The frozen limit holds: 2 and 3 cm succeeded 10 of 10 (`rate_at_limit` 1.0 ≥ 0.9); the sweep reached a
height below 9 in 10 (`limit_found`); one decision was traversable (`n_traversable` 1 ≥ 1) and it climbed 10 of 10, so no
decision was unsafe (`n_unsafe` 0); 3 of the 4 agreed with the 10-walk outcome (`n_agree` ≥ 2): **verified**. The measured
limit (4 cm) is one step above the decision limit in all four sweeps, so the decision is conservative by one step, and by
another 4 mm from $2\sigma$.

*How likely this test is to pass again.* With four steps, the 2 cm step and the 6.5 cm step agree whenever the gait
behaves as in the sweeps (2 cm: 40 of 40; 6 cm and above: 0 of 40), which already makes `n_agree` 2. The 4.5 cm step no
longer decides the test. It did in the 3-step version: there `n_agree` ≥ 2 held only when 4.5 cm climbed 8 or fewer times
in 10. At a rate $p$, $P(K \ge 9) = 10p^9(1 - p) + p^{10}$; with $p$ = 0.77 (midway between 4 cm, 37/40, and 5 cm, 24/40)
that is 0.29, and with the measured 16 of 20 ($p$ = 0.8) 0.38, so the 3-step test failed about one run in three on that
step alone. Now the test fails when the 2 cm step climbs 8 or fewer times in 10 (then it is unsafe). Which $p$ to use: the 2 cm step
climbed 40 of 40, and the lower end of the Clopper-Pearson 95 % interval for 40 of 40 is the $p$ at which 40 successes
in 40 have probability 2.5 %:

$$p^{40} = 0.025 \;\Rightarrow\; p = 0.025^{1/40} = e^{\ln(0.025)/40} = e^{-3.689/40} = e^{-0.0922} = 0.912 ,$$

the 0.91 of the Measurement. At $p$ = 0.91,

$$\begin{aligned}
P(K \le 8) &= 1 - P(K = 9) - P(K = 10) = 1 - \binom{10}{9} p^9 (1 - p) - p^{10} \\
&= 1 - 10 \times 0.91^9 \times 0.09 - 0.91^{10} \\
&= 1 - 10 \times 0.4279 \times 0.09 - 0.3894 \\
&= 1 - 0.3851 - 0.3894 = 0.2254 \approx 0.23 .
\end{aligned}$$

The same steps at $p$ = 0.99 give $1 - 10 \times 0.9135 \times 0.01 - 0.9044 = 1 - 0.0914 - 0.9044 = 0.004$. So, on the
2 cm step alone, the test fails between about 1 run in 250 and 1 run in 4. Or when its detection reads above 2.32 cm (then
`n_traversable` is 0), 3.2 mm above its true height; the 26 detections of 2 cm steps on record (`results/11.05*.json`, `results/11.06*.json`,
this run) read 1.67 to 2.00 cm, all traversable.

**Failure analysis.**

1. The first version (2026-11-28) ran 2 trials per height and stopped at the first height with a failure. It measured 3 cm;
   a second invocation of the same code in ROS domain 85 measured 4 cm, and the 4.5 cm decision step succeeded in one run and stuck in the
   other. Both were right: 4 cm succeeds about 9 times in 10 and 4.5 cm sits between that and 5 cm's 4 to 8 in 10, and two
   trials cannot tell 0.9 from 0.5 (Theory). The old result file is replaced; its numbers are in `acceptance.json`, changes.
2. The default gait passed 2 of 2 at 2 cm in that first run and 8, 9 and 8 of 10 since: a 2-trial sweep reports the lucky
   draws as a limit.
3. The 10-trial version passed once (`results/11.02_single_walk_decisions_v2.json`) and then failed in the domain-85 run
   of `run.py all` (`results/11.02_domain85.json`): `n_agree` 1, below the minimum of 2. Two things had gone wrong, and
   neither was the gait. That run's 11.01 read the 8 cm step 3.34 mm low, $\sigma$ was taken from it, and the 2.5 cm step
   (detected 2.467 cm) became not traversable: $2.467 + 0.668 = 3.135 > 3$, yet its single blind walk climbed. And the
   4.5 cm step also climbed on its single walk, so its correct "not traversable" counted as a disagreement. The first is a
   decision that moved with one calibration run; the second is a rate judged on one sample. The fixes are the two changes
   of this version, both recorded in `acceptance.json` before the run: $\sigma$ frozen at the largest error seen (3.4 mm),
   and 10 walks per decision step judged with the sweep's 9-in-10 rule. With them the 2.5 cm step is refused every time
   (it would need $\hat h \le 2.32$ cm), which costs one agreement, and the 4.5 cm step's 8 of 10 shows it is not
   climbable by the rule the limit itself uses. The test passes with 2 agreements, not 3. I left the threshold `n_agree`
   ≥ 2 as it was.
4. That version's safety check could not fail. With $h_{\lim}$ and $\sigma$ frozen, every step detected above 2.32 cm is
   not traversable, and all three of its steps (2.5, 4.5, 6.5 cm) were above it: `n_unsafe` was 0 by construction, and the
   verdict hung on whether 4.5 cm climbed 8 or fewer times in 10 (probability about 0.7, Acceptance). The fix, recorded in
   `acceptance.json` before the run: a 2 cm step, which the rule lets through, and the check `n_traversable` ≥ 1. Kept as
   `results/11.02_three_steps_v3.json` and `figures/11.02_ascent_limit_three_steps_v3.png`.
5. The model in Theory is right at the ends and wrong in the middle. Right: the default gait fails at 3 cm, above its 2.12 cm
   clearance and the 2.2 cm foot radius, 10 times in 10, and the raised gait fails at 6 cm, where the model gives 0.17 per
   attempt. Wrong: at 3 cm it predicts 0.68 per foot and attempt, so a clean climb of four feet would be rare, yet 10 of 10
   climbed. A missed edge is not a lost foot: it slides back, the next swing comes 0.5 s later at a new phase, and a foot
   gets several attempts before the body has moved on. With $m$ attempts a foot clears with $1 - (1 - P)^m$; I have not
   fitted $m$. The failures also say which legs limit the climb: the rear ones, which reach the edge with the trunk already
   pitched nose up and the front feet on the top.

Tips: measure the limit of the gait you will actually run, after any gait change, and with enough trials to tell 0.9 from
0.5. When a sweep step fails, look at which foot is stuck (`feet_z`, the foot-centre heights, and `feet_z_floor`, their standing value of about 0.8 cm,
are in the result file): front-left and front-right near $h$ + 0.8 cm and the rear feet near 0.8 cm means the rear legs could not follow, which is a different problem from a
front foot that never got up. Freeze a limit that other tests depend on, and let the experiment check it, rather than let
every rerun move all the tests downstream.

**Next task.** 11.03 looks at where on the top a foot could go.

### 11.03 Foothold estimate

**Objective.** Mark the cells on top of a detected step where a foot can be put down: flat, smooth and far enough from the edges.

**Prerequisites.** 11.01; module 14 (`modules/m14_planning/planning.py`, foothold scoring) and module 12 (the 2.5D elevation
map with variance) for the background.

**Theory.**

*Intuition.* A foothold is a patch where a foot can be put down and stay: flat enough, smooth enough, and far enough from
any edge that a placement error does not put the foot half over it. On a 2.5D grid each of those is a number per cell.

*The three features* (module 14 `foothold_cost`). On the 3 × 3 cells around each cell, using only those within 2 cm of the
centre cell's height (the surface the foot would stand on), a plane $h = a\,\delta x + b\,\delta y + c_0$ is fitted by least
squares; the slope is $s = \arctan\sqrt{a^2 + b^2}$ and the roughness $r$ the rms residual. The edge distance
$d_e$ is the distance from the cell centre to the nearest cell whose height differs by more than 2 cm (unknown cells count as
different). The cost is

$$c = w_s\frac{s}{s_c} + w_r\frac{r}{r_c} + w_e\,\operatorname{clip}\!\Big(\frac{d_\text{safe} - d_e}{d_\text{safe} - r_\text{min}}, 0, 1\Big),
\qquad c = \infty \text{ if } s \ge s_c,\ r \ge r_c \text{ or } d_e < r_\text{min},$$

here with $s_c$ = 20°, $r_c$ = 2 cm, $r_\text{min}$ = 3 cm, $d_\text{safe}$ = 8 cm and unit weights (`terrain.FOOTHOLD`, passed
explicitly because module 14's defaults changed while this stage was being written).

*Where the edge margin comes from.* The foot is a sphere of radius $r_f$ = 22 mm. Put down at horizontal distance $d$ from an
edge with a placement error $e$, it is fully supported when $d - e \ge 0$ for its contact point, and its sphere stays clear
of the riser below when $d - e \ge r_f$ on the way down. With $e$ up to 18 mm (the s05 crawl's measured budget, `lib_step.EDGE`
= 40 mm = 22 + 18) the edge margin should be about 4 cm. Here the margin is $r_\text{min}$ = 3 cm on cells of 2 cm, so the
real margin of a valid cell centre lies between 3 cm and $3 + \sqrt2 \cdot 1$ cm; the acceptance asks only that every valid
cell is at least $r_f$ from the true edge.

*Worked numbers.* A 5 cm step 1.1 m ahead seen at 2 cm resolution: one depth image puts tens of points in every top cell
(the top is seen at about 13° below the horizontal), so a 3-point minimum per cell removes only the shadowed cells behind
the far edge. The near edge is a sharp jump between two adjacent cells. Module 14 measures $d_e$ from the cell centre to the nearest
point of a jump cell: 1 cm for the first top cell (rejected, below $r_\text{min}$), 3 cm for the second (valid, with an edge
cost of $(8 - 3)/(8 - 3) = 1$), 5 cm for the third (edge cost 0.6). The measured nearest valid cell is 3.39 cm from the true
edge: the grid does not line up with the 10° edge, so the distance varies by up to a cell along it.

**Implementation.** `t1103` spawns the step, takes three depth images, levels the points (`terrain.level`: heights above a
floor plane fitted in each view, which removed a 0.14° tilt of `base_footprint` here), moves them into the world with the
ground-truth planar pose of that instant (this isolates the perception error; 11.04 adds the odometry), averages them into
2 cm cells (`terrain.HeightMap`, cells with at least 3 points), fills grazing-angle stripes (`terrain.fill_holes`), and scores
every cell with module 14's `foothold_cost` (`terrain.foothold_region`). The true top is the spawned box.

**Execution.** `python3 tasks/s11_perceptive-locomotion/run.py 11.03` (about 20 s once the simulator runs).

**Demonstration.**

![Left: the 2 cm height grid of the 5 cm step from one depth view; right: valid footholds on the top in green, on the floor in blue, rejected cells in red, with the true step outline dashed](figures/11.03_footholds.png)

The red band along every edge of the green area is the edge margin at work. The white area behind the step's far edge (top
right) is its occlusion shadow; nothing is claimed there.

**Measurement** (`results/11.03.json`): 5077 valid top cells (2.03 m²: 1.59 m² of cells the camera saw plus the filled
stripes); precision 0.998; recall 0.981 of the 3714 true valid cells the camera saw; nearest valid cell 3.39 cm from the true
near edge; top heights between 4.90 and 4.96 cm (5th to 95th percentile, true 5.00 cm); levelling removed a 0.14° tilt.

**Acceptance.** Precision ≥ 0.99, margin ≥ 2.2 cm, recall ≥ 0.8: **verified** on the third version.

**Failure analysis.** Two failed versions came first, and each taught one thing about 2.5D maps.

1. No hole filling (`results/11.03_no_fill_v1.json`, figure `figures/11.03_footholds_no_fill_v1.png`): recall 0.573. The far
   half of the top was striped with empty cells. The reason is geometry: one image row covers a vertical angle
   $\delta = 1/f$ = 2.1 mrad, and on a surface at height $H$ below the camera it covers a ground length
   $\Delta x \approx R^2\delta/H$ at horizontal distance $R$ (differentiate $x = H/\tan\alpha$: $dx = H\,d\alpha/\sin^2\alpha$, and
   $\sin\alpha \approx H/R$). With $H$ = 0.195 m above the 5 cm top, $\Delta x$ is 2 cm at $R$ = 1.36 m and 6 cm at 2.4 m.
   Beyond about 1.4 m from the lens a 2 cm cell can fall between two rows. Every empty cell counted as an edge, and the
   3 cm edge margin then rejected its neighbours.
2. Filling any hole with at least 3 known, level neighbours (console output of that run: precision 0.967, recall 0.995; the
   result file was overwritten by the next run): the stripes filled, but so did the first cells of the shadow behind the far
   edge, which have known top cells on one side only. The top grew past its true far edge, and footholds were offered in the
   air. The rule now asks for known cells on two opposite sides within 2 cells.

Tip: fill holes only where you can interpolate, never where you would extrapolate. Test a map filter on the shadow behind
an edge before you test it anywhere else (`tests/test_terrain.py::test_fill_holes_keeps_the_shadow_behind_an_edge`).

Expert note: CHAMP never uses these footholds. It places its feet where its gait puts them. The region computed here is what a
foothold-aware controller would consume: the stage 5 MuJoCo crawl (`lib_step.foothold`) takes a 4 cm edge margin from its own
known terrain, and on real robots the foothold map is built over many frames with odometry in between, so the map blurs by
the odometry error; the next task measures that error.

**Next task.** 11.04 walks to the step.

### 11.04 Approach and align

**Objective.** Walk to a step seen from up to 2 m away, at an angle and to one side, and stop facing it squarely with the
front feet 8 cm before its edge.

**Prerequisites.** 11.01; [project 4](../../projects/p04_go-to-pose/README.md) (the polar go-to-pose controller and the
difference between odometry error and control error); 4.18 (stopping distance).

**Theory.**

*Intuition.* Walk to a spot you can see the step well from, look again, square up, then make the last short move without
looking, because the camera cannot see the edge any more. Everything that goes wrong in this task goes wrong in that last
move, so most of this section is about what the robot can and cannot know while it makes it.

*Geometry.* The detector returns the edge as a unit normal $\mathbf n$ and an offset $c$ in $F$ = `base_footprint`: the
edge is the line $\mathbf n^\top\mathbf p = c$, and $c$ is the perpendicular distance from the base to it. The front feet
stand `FOOT_X` = 0.203 m ahead of the base (measured from link states standing on A; the hip is at 0.1934 m). Facing the edge
($\mathbf n = \mathbf e_x$), the front feet are $c - \text{FOOT\_X}$ before it, so to stop them $d_\text{stop}$ before it
the base has to move

$$L = c - \text{FOOT\_X} - d_\text{stop}$$

along $\mathbf n$. With $c$ = 1.03 to 1.08 m at the pre-pose (results/11.04.json, `last_offset`), $L$ = 0.75 to 0.80 m.

*Why the last move is blind.* At the goal the edge is $\text{FOOT\_X} + d_\text{stop} = 0.283$ m ahead of the base. The
lens is 0.28 m ahead of the base and 0.245 m above the floor (11.01), so the edge is 3 mm ahead of the lens and 24.5 cm
below it: $\arctan(0.245/0.003) = 89.3°$ below the horizon. The camera looks horizontally and sees down to
$\alpha = 21.05°$ (11.01). From 11.01, the riser is fully in the image only while the base is more than 0.916 m from the
edge. So whatever the controller does, at least $0.916 - 0.283 = 0.63$ m of the approach is dead reckoning; with the
pre-pose at 1.0 m it is about 0.72 m plus the roll-on. Re-detecting after the walk, which is the natural fix, is not
possible with this camera. Robots built to climb carry sensors that look at the ground near the feet for exactly this
reason; one recent design puts eight small time-of-flight sensors in the front shell of an ANYmal because the depth cameras
leave blind spots around the legs (Caroleo et al., arXiv 2609.31008, from the curated research notes; I did not open the
paper for this README).

*The approach.* Three phases: (1) project 4's polar controller takes the base to $1.0$ m before the first detected edge;
(2) the step is detected again from there (that detection is made 1 m away, after the odometry moved, so it replaces the
first one); while it says the robot is more than 1.5° off the normal, the robot turns by what it says and looks again;
(3) the blind walk. In phase 3 the heading reference is the odom heading at the start of the walk plus the direction of the
detected normal in $F$, and $L$ is measured as progress along that normal on `/odom` from where the walk starts. The walk
stops $v\tau$ early for the roll-on, the robot stands 1.5 s, and if `/odom` then says the heading is more than 1° off the
reference, it turns back on the spot.

*Stopping.* After a zero twist CHAMP rolls on: stage 4 measured 0.04 m from 0.3 m/s (4.18), $\tau = 0.04/0.3 = 0.13$ s if the
overshoot scales with speed. At 0.12 m/s that is $0.12 \times 0.13 = 16$ mm, so the walk is cut 16 mm short.

*Error budget for distance.* The front-foot error is a sum,

$$e_\text{front} = e_\text{det} + e_\text{odom} + e_\text{stop},$$

the error of $c$ (11.01: under 1 mm at 1 m), the odometry error over $L$, and the scatter of the roll-on and of the
final turn. If the odometry has a relative error $\varepsilon$ over a short walk, $e_\text{odom} = \varepsilon L$; a 3 cm
budget over $L$ = 0.75 m allows $|\varepsilon| \le 0.03/0.75 = 4\,\%$, with nothing left for the rest. The repository
README quotes an odometry drift of 1.6 to 2.4 % per metre over whole missions. Over these short walks, started from
standing, I measured worse (Measurement): 3.1 cm rms, 4.1 % of the walk.

*Error budget for heading.* Two things set the final heading. The detection says which way the edge runs to about 0.1°
(11.01). The trot rocks the trunk: the true heading during the walk is
$\psi(t) = \bar\psi + A\sin(2\pi f t + \varphi)$, and I measured $f$ = 1.93 to 2.03 Hz (the trot frequency) and an rms of
2.1 to 2.4°, so $A \approx \sqrt2 \times 2.2 = 3.1°$ (spectrum of the gt heading in `walk_trace`, six walks of
results/11.04_v3_rerun_b.json and results/11.04_v5_normal_ref.json). When the robot stops, the phase $\varphi$ is
anything; the stance freezes the trunk at, or near, where it was. If $\varphi$ is uniform, the frozen error exceeds a
threshold $\theta < A$ with probability

$$P(|A\sin\varphi| > \theta) = 1 - \frac{2}{\pi}\arcsin\frac{\theta}{A},$$

which is 0.16 for $\theta = 3°$ and $A = 3.1°$, before any other error is added. In the 9 approaches without the final turn
(results/11.04_v7_walk_relative_9runs.json) 3 ended more than 3° off. The turn after the stop works because over a few
seconds `/odom` sees heading changes well: in those 9 walks the heading change measured by `/odom` and the true one agreed
within 0.95°.

**Implementation.** `run.py`: `approach()` (the three phases), `final_walk()` (phase 3), `go_to_pose()` (project 4's
`polar.GoToPose` on `/odom`), `turn_to()`, `front_foot_error()` (scoring from `/gazebo/link_states`), `blind_walk_stats()`
(the error budget of the last walk from ground truth, scoring only). Every trial restarts the estimation after putting the
robot on A, so `/odom` starts at zero. The three trials run three times (`REPEATS_1104`).

**Execution.** `python3 tasks/s11_perceptive-locomotion/run.py 11.04` (9 approaches, about 7 min).

**Demonstration.**

![Top view of the first three approaches: the base path in ground truth, the step outline, and the final front-foot distance and heading error](figures/11.04_approach.png)

![Left: front-foot error against heading error for all 9 approaches, with the acceptance box; right: front-foot error against the odometry's distance error over the blind walk](figures/11.04_spread.png)

The right panel is the diagnosis in one picture: the points lie along the grey line $e_\text{front} = -(\text{true} -
\text{odom})$. When `/odom` reads the walk long, the robot stops short; when it reads it short, the robot walks too far.

**Measurement** (`results/11.04.json`, 9 approaches). The last column is the robot's own belief, at the end, of where its
front feet are, minus the 8 cm target (`believed_front_dist` − 0.08 m): what it would report if asked. Run $k$ is the
trial with `"repeat": k − 1` in the result file.

| Step | Run | Front feet before the edge (target 8.0 cm) | Heading error | Blind walk: /odom minus truth | Belief error |
|---|---|---|---|---|---|
| 4 cm, +15°, 0.3 m left | 1 / 2 / 3 | 11.2 / 10.7 / 8.3 cm | −0.23 / −1.09 / −0.44° | +5.3 / +3.5 / +1.5 cm | −1.8 / −0.3 / −1.0 cm |
| 4 cm, −12°, 0.3 m right | 1 / 2 / 3 | 7.2 / 6.0 / 3.6 cm | −0.23 / −0.94 / −0.35° | −1.4 / −3.7 / −3.0 cm | +1.0 / +2.1 / −1.1 cm |
| 10 cm, +8° | 1 / 2 / 3 | 11.0 / 10.6 / 8.7 cm | −1.08 / +1.10 / −0.23° | −0.6 / +3.3 / +2.8 cm | +3.7 / −0.6 / −2.0 cm |

Front-foot error 2.5 cm rms, worst −4.4 cm; heading error 0.74° rms, worst 1.10°; 7 of 9 approaches inside both limits; no
foot within its radius of the edge. Over the 9 blind walks (0.73 to 0.79 m) the odometry was off by −3.7 to +5.3 cm,
3.1 cm rms; the belief error was −2.0 to +3.7 cm, 1.8 cm rms.

The same code run again does not give the same numbers. Per run, over its 9 approaches:

| Run | Front-foot error | Heading error, worst | Inside both limits | Belief error | /odom minus truth |
|---|---|---|---|---|---|
| `results/11.04.json` | −4.4 to +3.2 cm (2.5 rms) | 1.10° (0.74° rms) | 7 of 9 | −2.0 to +3.7 cm (1.8 rms) | −3.6 to +5.3 cm (3.1 rms) |
| domain-85 run, `results/11.04_domain85.json` | −2.3 to +3.5 cm (2.1 rms) | **4.12°** (1.76° rms) | 6 of 9 | −2.1 to **+7.6** cm (3.8 rms) | −5.8 to +2.6 cm (3.3 rms) |
| frozen-sigma rerun, `results/11.04_rerun_frozen_sigma.json` | −3.9 to **+6.1** cm (3.4 rms) | **3.90°** (2.17° rms) | 4 of 9 | −1.8 to **+10.2** cm (4.2 rms) | **−8.8** to +4.4 cm (4.7 rms) |

(In this table the odometry error is measured along the edge normal, `gt_along_normal_m`; the table above uses the walked
distance, which differs by up to 1 mm.) The frozen-sigma rerun was the worst of the three. Machine load does not explain it: the 1-minute load average at the end of each run
was 18.6 (first), 5.3 (domain 85) and 7.3 (frozen sigma), and the first, most loaded run was the best. The heading of
the first run, worst 1.10°, did not hold: two approaches of the frozen-sigma rerun ended 3.17° and 3.90° off, and in the domain-85 run the
−12° step of run 3 (`"repeat": 2`) ended 4.12° off, with `/odom` seeing a heading change of 2.83° where the truth turned 3.74°. The turn
back after the stop corrects the heading only as well as `/odom` measures that turn; in that approach it measured it
0.9° short, after a stand that had left the heading 5.0° off its reference.

*Where the front-foot error comes from.* Let $g$ be the distance the robot means to walk along the detected normal (last
detected offset minus the front foot's 0.203 m ahead of the base minus $d_\text{stop}$ = 8 cm), $p_o$ the progress along
that normal that `/odom` reports at the end, and $p_t$ the true progress. The robot believes its front feet are
$b = g + d_\text{stop} - p_o$ before the edge; truly they are $f = g + d_\text{stop} - p_t + \epsilon_\text{det}$, with
$\epsilon_\text{det}$ the error of the detected offset (under 1 mm, 11.01). Subtracting,

$$f - d_\text{stop} = \underbrace{(b - d_\text{stop})}_{\text{belief error}} + \underbrace{(p_o - p_t)}_{\text{odometry error}} + \epsilon_\text{det}.$$

First approach of the table: $-1.8 + 5.3 = +3.5$ cm against the measured $11.2 - 8.0 = +3.2$ cm (the 0.3 cm left over is
the foot position model and the detection). The belief error is the controller's own miss, seen on `/odom`; the odometry
error is the estimator's. They are of the same size: 1.8 and 3.1 cm rms in the first run, 3.8 and 3.3 cm in the
domain-85 run, 4.2 and 4.7 cm in the frozen-sigma rerun.

*Where the belief error comes from.* The walk trace (`walk_trace`: `/odom` and ground truth at 20 Hz) splits it into three
stages. In the first run:

1. The stop. The loop stops commanding when `/odom` progress reaches $g - v\tau$ = $g$ − 1.6 cm (`STOP_TAU` 0.13 s at
   0.12 m/s, from stage 4). At that instant the belief error is +0.3 to +1.5 cm.
2. The stand. During the 1.5 s stand CHAMP rolls on by 0.3 to 1.4 cm (truth), which `/odom` reads as 0.2 to 2.9 cm: belief
   −1.8 to +0.5 cm.
3. The turn back. When `/odom` says the heading is more than 1° off, the robot turns on the spot. CHAMP's turn is not a
   rotation about the base (11.06 saw the same): in the 10 cm, +8° approach of run 1 (`"repeat": 0`) a turn of 3.5° moved the base
   3.2 cm backwards along the normal (truth; `/odom` read 4.7 cm), and the belief error went from −1.0 to +3.7 cm. In the
   domain-85 run the two −12° approaches that turned back by 5.9° and 5.0° moved 5.9 and 3.9 cm backwards: belief +7.6
   and +7.4 cm. In the frozen-sigma rerun the largest belief error, +10.2 cm, is a −12° approach whose turn back `/odom` read as 6.8 cm
   backwards and the truth as 3.5 cm.

So there is a second cause, of the same size as the odometry: the stop and, mostly, the turn back. Would perfect
odometry pass? With $p_o = p_t$ the robot would stop at true progress $g - 1.6$ cm, with its front feet 1.6 cm short of
$d_\text{stop}$. Let $r$ be the true roll-on during the stand, positive forward (towards the edge), and $s$ the true
displacement of the base during the turn back along the normal, positive backward (away from the edge, as in every turn
back above). The roll-on closes the gap and the turn back opens it again, so the front-foot error would be

$$f - d_\text{stop} = 1.6\ \text{cm} - r + s .$$

Example, the 10 cm, +8° approach of run 1 (`"repeat": 0` in `results/11.04.json`): the walk trace gives $r$ = 0.8 cm (ground truth over the 1.5 s stand), and
the turn back moved the base $s$ = 3.2 cm backwards, so $1.6 - 0.8 + 3.2 = +4.0$ cm, outside the ±3 cm limit with no
odometry error at all. From the traces
that is 0.0 to +4.0 cm in the first run, −0.4 to +6.2 cm in the domain-85 run and −0.6 to +4.1 cm in the frozen-sigma rerun: a failure in all
three, from the stop and the turn back alone.

**Acceptance.** Heading ≤ 3° in all 9 (worst 1.10°), no contact, 9 of 9 finished, but front-foot error 4.44 cm > 3 cm
(and 3.2 cm in a second approach): **failed**. The domain-85 run failed on both counts (front feet 3.5 cm, heading
4.12°), and so did the frozen-sigma rerun (6.1 cm, 3.90°). The causes are measured: the odometry over a 0.75 m walk from standing, which this camera cannot avoid, and, of
the same size, the stop and the turn back after it.

**Failure analysis.** This task took eight versions. The first three are from the first day; the others came after
two further runs of version 3 failed (front feet 4.70 cm and heading 3.56°; heading 4.89°; files not kept).

| Version | What changed | Approaches | Worst front-foot error | Worst heading | Result file |
|---|---|---|---|---|---|
| 1 | plain line fit | 3 | | 45.7° | `11.04_plain_line_fit_v1.json` |
| 2 | edge kept as a point in odom | 3 | 11.1 cm | | `11.04_odom_anchor_v2.json` |
| 3 | edge in $F$, walk measured from its start, heading held where the turn left it | 3 + 3 (reruns) | 5.6 cm | 3.82° | `11.04_v3_rerun_a.json`, `_b.json` |
| 4 | re-detect the riser while walking | 3 | (walked onto the step) | 53° | `11.04_track_on_move_v4.json` |
| 5 | walk along the detected normal, goal placed with the odom pose of the image | 3 + 9 | 18.4 cm | 3.42° | `11.04_v5_normal_ref.json`, `11.04_v5_image_anchor_9runs.json` |
| 6 | version 5 at 0.20 m/s | 3 | 8.5 cm | 6.39° | `11.04_v6_speed020.json` |
| 7 | heading and distance relative to the start of the walk | 9 | 4.1 cm | 4.52° | `11.04_v7_walk_relative_9runs.json` |
| 8 | version 7 plus a turn back after the stop | 9 | 4.4 cm | 1.10° | `11.04.json` |

1. Versions 1 and 2 (first day). Version 1 turned to a normal 40° off because, from the side, the camera saw the box's side
   face as well as its front face and one line was fitted through both; a RANSAC fit restricted to faces that look at the
   robot fixed it (`terrain.ransac_line`, `test_side_face_does_not_turn_the_edge`). Version 2 kept the edge as a fixed
   point in `odom` and missed by up to 11 cm: while the robot stood still at the pre-pose, the transform from `odom` to the
   world turned by 1.8°.
2. Version 3 had passed once (2.29 cm, 1.13°) and was published on that single run. When I traced its walks, two causes
   showed. The heading was held where the turn had left it, up to 1.5° off the edge, and the trot added its ±3° on top. And
   the odometry of one trial, the −12° step 0.3 m to the right, read the walk short in every run: by 7.4 cm and 3.4 cm in the
   two traced reruns (`11.04_v3_rerun_a.json`, `_b.json`), 5.2 cm in one of the two further runs that failed. A pass on 3 approaches said very little.
3. Version 4 tried to keep looking while walking in: re-detect the riser every 0.3 s, finish blind only when it left the
   view. The first re-detection came 4.5 to 9.7 s (simulated) after the walk started instead of 0.3 s, because sensing and
   detecting ran inside the control loop on a loaded machine, and all that time the robot walked on with its last turn-rate
   command; two trials ended 38° and 53° off, one with the front feet on the step. The idea is sound, the loop was not: a
   detection thread that never blocks the 20 Hz control loop would be needed, and even then the riser leaves the view at
   0.916 m, which saves only 9 cm of blind walking.
4. Version 5 fixed the heading (worst 1.27° in its first 3 approaches) by walking along the detected normal, but it placed
   the goal with the odom pose of the image, taken seconds before the walk. In 9 approaches the front feet ended up to
   18.4 cm off, while the odometry of the walk itself was off by at most 5.7 cm: `/odom` moved while the robot stood. It is
   version 2's error again, made a second way. I made it because I wanted one consistent frame for the goal, and forgot
   that the frame itself moves.
5. Version 6, version 5 at 0.20 m/s instead of 0.12, was worse on both counts (8.5 cm, 6.39°).
6. Version 7 took both the heading and the distance relative to the start of the walk: 8 of 9 within 3 cm, but three
   headings over 3° (3.46, 3.64, 4.52°), the frozen trot wobble of the Theory.
7. Version 8 adds the turn back after the stop. In its first run the heading was within 1.10° in all 9 approaches. The
   domain-85 run ended one approach 4.12° off: the turn back is only as good as `/odom`'s
   measure of that turn, and the turn itself moves the base backwards by up to 5.9 cm (Measurement). It traded part of the
   heading error for a distance error.

What would make it pass, and what I would try next: two things, and both are needed. The odometry over the blind walk:
with this camera $L \ge 0.63$ m (Theory), so it would need to stay within about 1.5 cm over 0.63 m from standing, leaving
the other half of the 3 cm to the stop; it was 3.1 to 3.3 cm rms here. And the end of the walk: correct the heading while
walking, before the stop, or measure the backwards slide of the turn on `/odom` and walk it back, which needs a walk of a
few centimetres, close to CHAMP's dead zone (below about 0.07 m/s it does not walk, stage 10). A camera or ranging sensor
that sees the edge from the goal would remove both. Leg odometry is not an alternative on this stack: CHAMP's `/odom/raw`
does not move and the stance legs read 13.7 % slow (stage 7, 7.03).

Tips: anchor the final move to the latest observation, and use odometry only as a relative measure over the shortest
possible stretch, starting when the robot starts to move. Log the believed and the true distance separately
(`believed_front_dist` against `front_dist`), and the odometry's own error over the walk (`blind_walk`): if believed and true
agree, the controller is wrong; if they disagree by the odometry error, the estimate is; if they disagree by more, a frame
moved under you. Before you tune a heading controller, take the spectrum of the heading: here the wobble was at the trot
frequency and barely changed when I lowered the gain from 1.5 to 0.8 1/s (rms 2.3 to 2.2°), so the gain was not the
problem. And run a test more than once before
you publish it.

**Next task.** 11.05 walks on, up the step. The climb tolerates the 4 cm miss of this task: it walks 0.5 m past the edge
either way.

### 11.05 Climb one step autonomously

**Objective.** From standing 1.8 m in front of a step, with no help: see it, decide it is climbable, walk to it, square up,
climb it and stand on top with all four feet. Then hand the same perception to the stage 5 foothold crawl in MuJoCo and see
whether it climbs too.

**Prerequisites.** 11.01 to 11.04; [5.08](../s05_terrain/README.md) (the single-step sequence of the MuJoCo crawl).

**Theory.**

*Intuition.* Perception does three jobs here, and none of them is "move the feet": it decides whether to try at all, it
lines the robot up so that both front feet meet the edge together, and it says how far to walk so the robot stops on the
top and not past it. The climbing itself is CHAMP's blind trot. A foothold controller needs a fourth job from perception:
where exactly the edge is, because it puts each foot a chosen distance from it.

*Why square up.* With a heading error $\delta$, the two front feet (0.29 m apart) reach the edge
$\Delta x = 0.29\tan\delta$ apart in distance; at 0.2 m/s and a stance phase of 0.25 s, the second foot then meets the edge
$\Delta x/v$ later. At $\delta$ = 10° that is 5.1 cm and 0.26 s, a full step: one front foot is up and loaded while the other
is still below, and the trunk rolls. At the 1.1° that 11.04 leaves it is 0.6 cm and 0.03 s.

*How far to walk.* After 11.04 the robot believes its front feet are $d_f$ before the edge. To end with the base 0.50 m past
the edge, it walks $d_f + \text{FOOT\_X} + 0.50$ on `/odom`; the rear feet are then
$0.50 - 0.184 = 0.32$ m past the edge (rear feet 0.184 m behind the base, measured standing). The 11.04 miss of up to
4.4 cm only moves where on the 1.6 m top the robot stops; for CHAMP the edge position does not have to be exact.

*Which height.* The decision rule of 11.02 with a margin: the trials use $h = h_{\lim} - 1$ cm = 2 cm. With the frozen
limit of 3 cm (11.02), the step height of this task no longer moves from run to run.

*When is a foot on the top.* Not "higher than $h$ + 1 cm", which the basis first said: the foot sphere has a 22 mm radius,
but in Gazebo its centre stands only 7 to 8 mm above the floor (the soft contact sinks it; `feet_z_floor` in
results/11.02.json), so on a 2 cm top it is at 2.8 cm, below 3 cm. The test is relative instead: a foot is up when its
centre is at least $h/2$ above its own standing height, measured before the trial, which puts the threshold halfway between
floor and top for any $h$ (acceptance.json, changes).

*What a foothold controller needs from perception.* The stage 5 crawl stops the leading feet $D_\text{STOP}$ = 8 cm before
the edge it believes in, then places them $A_\text{ON}$ = 8 cm past it (`lib_step`). If the believed edge is $e$ farther
than the true one, the stop leaves the feet $D_\text{STOP} - e$ before the true edge and the placement puts them
$A_\text{ON} + e$ past it. A foot sphere of radius $r$ = 22 mm must clear the riser on the way and rest fully on the top:

$$D_\text{STOP} - e > r \quad\text{and}\quad A_\text{ON} + e > r \quad\Longrightarrow\quad |e| < 8 - 2.2 = 5.8 \text{ cm}.$$

The height error enters the swing (4 cm of clearance above the believed top) and the landing height; a millimetre error
there is far inside that clearance.

*Worked example.* $h$ = 2 cm detected as 1.93 cm; $1.93 + 2 \times 0.133 = 2.20 \le 3$: traversable ($\sigma$ was
1.33 mm in that run; with the frozen 3.4 mm, $1.93 + 0.68 = 2.61 \le 3$, the same decision). The approach left the
front feet 7.9 cm before the edge while the robot believed 9.7 cm (+1.8 cm belief error); the walk is
$0.097 + 0.203 + 0.50 = 0.80$ m on `/odom`. Handed to the crawl, the +1.8 cm error should put the rear feet
$8 + 1.8 = 9.8$ cm past the edge; they ended 10.3 and 10.7 cm past it.

**Implementation.** `climb_trial()`: `approach()` from 11.04, `terrain.classify()`, then `walk_distance()` at 0.2 m/s with the
heading held; scored from link states (every foot centre at least $h/2$ above its standing height and past the true edge by
more than the foot radius, standing tilt under 5°, never over 30°). Before the climb it records, for scoring only, where the
front feet really are (`front_dist_before_climb_m`) and the belief error (`edge_belief_err_m`). `mujoco_path()` then runs
`mujoco_path.py` once per trial in the stage 5 MuJoCo environment (`.venv-modules`), in parallel: the physics model holds the
true 2 cm step with its edge at 0.49 m (as 5.08), and `lib_step.prepare()` gets a second model, built from the perceived
height and the edge moved by the belief error, as the terrain the crawl plans on. `lib_step.cross_edge()` is imported from
stage 5, not copied. The crawl's own approach uses the true base pose (stage 5 re-anchors on it), so the Gazebo approach's
error enters only through $e$.

**Execution.** `python3 tasks/s11_perceptive-locomotion/run.py 11.05` (5 trials and 5 MuJoCo runs, 8 min); the video:
`flock /tmp/go2_render.lock python3 tasks/s11_perceptive-locomotion/run.py 11.05-video`.

**Demonstration.**

[![The robot standing on the 2 cm step at the end of the climb, seen from the chase camera](media/11.05_climb.png)](media/11.05_climb.mp4)

The video (`media/11.05_climb.mp4`, 5.6 s, chase camera, real time) is the climb of the +5° trial of `run.py 11.05-video`,
recorded from the end of the approach with the version 3 approach of 11.04 (2026-11-28); it shows the walk onto the step and
the stop on top.

![Base height and pitch over time for the five climbs](figures/11.05_climb.png)

Each trace shows the approach (flat, with the ±1 cm trot ripple), the front feet going up (the pitch goes to −3 to −6°:
nose up is negative pitch, REP 103 rotates about $+y$, which points left), the rear feet following (the pitch comes back)
and the base settling 2 cm higher. The largest tilt of each trial (7.5 to 8.4° in the table) is not on the edge: it is the
spike in the first seconds, when CHAMP starts to walk from standing. Check the sign convention of pitch before you threshold
it; a "pitch > 5°" check would never have fired on this climb.

**Measurement** (`results/11.05.json`).

| Edge normal | Detected | Belief error at the edge | Largest tilt | Standing tilt on top | Rear feet past the edge | MuJoCo crawl, same perception |
|---|---|---|---|---|---|---|
| −10° | 2.00 cm | +3.1 cm | 7.5° | 0.37° | 0.36 to 0.37 m | on top, rear feet 11.7 to 12.1 cm past |
| −5° | 1.87 cm | +0.6 cm | 8.0° | 0.37° | 0.31 to 0.32 m | on top, 9.1 to 9.5 cm |
| 0° | 1.93 cm | +1.8 cm | 7.9° | 0.39° | 0.35 to 0.36 m | on top, 10.3 to 10.7 cm |
| +5° | 1.96 cm | −1.7 cm | 7.8° | 0.24° | 0.31 to 0.32 m | on top, 6.8 to 7.2 cm |
| +10° | 1.98 cm | −3.1 cm | 8.4° | 0.55° | 0.28 to 0.29 m | on top, 5.5 to 5.8 cm |

The MuJoCo column follows $A_\text{ON} + e$ to within 1 cm in every trial, which is the geometry of the Theory doing what it
says. All four MuJoCo foot centres ended 9.1 to 9.3 mm above the top, the crawl's own standing height.

**Acceptance.** 5 of 5 climbs, largest standing tilt 0.55° (≤ 5°), no fall: **verified**. The MuJoCo path ran because
`tasks/s05_terrain/results/5.08.json` is now verified (`mujoco_path` in the result file: 5 of 5 on the top); it has no
threshold of its own. The Gazebo climbs again with $\sigma$ frozen at 3.4 mm (`results/11.05_rerun_frozen_sigma.json`): 5 of 5, steps
detected at 1.92 to 1.97 cm, so $\hat h + 2\sigma \le 1.97 + 0.68 = 2.65$ cm, traversable every time; largest standing tilt
0.88°.

**Breaking it on purpose.**

1. Above the limit with CHAMP (`python3 tasks/s11_perceptive-locomotion/run.py 11.05-forced`, `results/11.05-forced.json`,
   2026-11-28, with the version 3 approach of 11.04, no acceptance). I overrode the decision and climbed 4 cm five times and
   5 cm three times. 4 cm: 3 of 5. 5 cm: 3 of 3, largest tilt 15.5°. Both 4 cm failures ended the same way: all four feet past
   the edge, the two feet of one side on the floor (left pair with the edge at +5°, right pair at −5°), the trunk rolled 9.1
   to 9.2°. The robot had not stubbed on the riser; it had slid off the side of the 1.4 m wide step.

   ![Forced 4 cm climbs: base height and pitch, green for success](figures/11.05_forced_4cm.png)

   Squared up by the approach, CHAMP's raised gait gets up 5 cm; what fails first at 4 cm is lateral control on a narrow
   step. The 10-trial sweep of 11.02 measures the same thing without the approach.
2. The edge error the crawl tolerates (`.venv-modules/bin/python tasks/s11_perceptive-locomotion/mujoco_path.py margins
   results/11.05-mujoco-margins.json`). The true step is 2 cm, the edge at 0.49 m; the crawl plans with its edge moved by $e$.
   At $e$ = −5 cm it ended on the top, rear feet 3.6 to 3.9 cm past the edge. At $e$ = −7 cm it did not: the rear feet
   ended 1.6 and 1.9 cm past the edge, inside the 2.2 cm foot radius, resting on the corner. That is the lower bound of the
   window, $e > -5.8$ cm, where the Theory puts it. At $e$ = +5 and +7 cm it ended on the top both times, and +7 cm broke the
   other half of my window: the crawl stopped the front feet where it believed 8 cm before the edge, which is 1 cm before
   the true one, with the sphere pressing against the riser. A foot that stops against a 2 cm riser waits there until the
   next swing lifts it over; a foot that lands on the corner after the edge is what ends a trial. So the lower bound is hard
   and the upper bound soft, at least at 2 cm (I did not try taller steps, where a foot against the riser would block the
   swing). A height read 1 cm low or high (1 and 3 cm planned on the 2 cm step) changed nothing: on top both times, foot
   centres within 0.6 mm of the crawl's standing height. For this crawl, perception has to get the edge right to a few
   centimetres and the height only to about a centimetre; CHAMP needs neither.

**Failure analysis.** Nothing failed at 2 cm, with either controller. The first version of the success test said "higher than
$h$ + 1 cm" and would have failed every climb (Theory); the code had used $h/2$ above standing from the start, and
nothing recorded the difference. The text now matches the code, with the reason in
`acceptance.json`. The result file of 2026-11-28 claimed `mujoco_path: used` once 5.08 had become verified, although no
MuJoCo code ran; `mujoco_path` now records what ran, per trial.

On the same robot model, CHAMP's blind trot is trusted to the 3 cm decision limit (11.02; the step climbed here is 2 cm,
the limit minus one sweep increment) and the stage 5 crawl, which places each foot a
chosen distance from the edge, climbs 11 cm (`tasks/s05_terrain/results/5.08.json`, `max_successful_height_m`, now
verified with a largest stance slip of 0.87 mm). The MuJoCo path shows that this stage's perception is good enough for that
crawl at 2 cm: the belief errors of up to 3.1 cm in these trials (4.4 cm in 11.04) sit inside the $-5.8$ cm bound that
the margin experiment confirmed. It does not show the crawl
climbing a taller step from perception, which needs the crawl on the Gazebo robot (or this perception in MuJoCo); that is
the step from here to a robot that climbs more than its blind gait allows.

**Next task.** 11.06 comes down again.

### 11.06 Descend one step autonomously

**Objective.** Standing on a platform, find its edge, decide the drop is safe, walk off it and stand on the floor.

**Prerequisites.** 11.05.

**Theory.**

*Intuition.* Going down, the robot cannot see the riser: it faces away. What it sees is its own plane ending and a lower
plane starting further on, with a gap between them that it never sees.

*The shadow.* The lens is $H$ = 0.245 m above the platform top. The floor $h$ below the top, just beyond an edge at horizontal
distance $d$ from the lens, is hidden for a length $L$; by similar triangles (the sight line grazing the edge drops $H$ over
$d$ and $H + h$ over $d + L$)

$$\frac{d + L}{H + h} = \frac{d}{H} \ \Rightarrow\ L = \frac{h\,d}{H}.$$

With $h$ = 2 cm and the edge 1.15 m ahead of the base, $d$ = 0.87 m and $L$ = 7.1 cm. Taking the edge at the near boundary
of the lower floor would put it 7 cm too far, the wrong way. The edge of the support plane is seen directly, so
`detect_step(down=True)` takes the farthest support point in each 5 cm strip and fits the line through those
(`edge_src` = `support`).

*The same rule.* The drop $|h|$ is compared with the ascent limit. That is a conservative assumption (stepping down a blind
2 cm is easier than stepping up), stated, not measured.

**Implementation.** `descent_trial()`: the robot is put on a 2.4 m long platform 1.15 m before its far edge, heading
−10 to +10° off the normal; `approach(down=True)` (no pre-pose: the edge is already in the first view), then
`walk_distance()` to 0.55 m past the edge, heading held on the detected normal (the odom heading when the walk starts plus
the direction the last detection gives). Scored from link states: every foot centre less than $h/2$ above the height it
would have standing on the floor (its standing height on the platform minus $h$), past the true edge by more than the foot
radius. The basis first said "below 0.03 m"; with foot centres 8 mm above the surface (11.05 Theory) a robot still on the
2 cm platform has its feet at 2.8 cm, so that test would have passed it (acceptance.json, changes).

**Execution.** `python3 tasks/s11_perceptive-locomotion/run.py 11.06` (5 trials, 5 min).

**Demonstration.**

![Base height and pitch over time for the five descents](figures/11.06_descend.png)

The mirror of 11.05: the base ends 2 cm lower, and while the front feet are down and the rear feet still up the pitch is
positive (nose down), +4 to +6°. The trials start at different times because the turn on the spot takes longer for a larger
heading error.

**Measurement** (`results/11.06.json`, 2026-11-29). Detected drops 1.999 to 2.004 cm at the last view (true
2.000); the first views, taken with the robot up to 10° off the normal, read 1.73 to 2.00 cm. All five ended with the rear
feet 0.38 to 0.41 m past the edge, standing tilt 0.35 to 0.93°, largest tilt 8.2°. The run of 2026-11-28 (heading held where
the turn left it, not on the detected normal) gave drops within 0.17 mm and the same outcome.

**Acceptance.** 5 of 5, largest drop error 0.04 mm (≤ 1 cm), no fall: **verified**. The domain-85 run and the frozen-sigma rerun: 5 of 5 each, largest drop
errors 3.3 and 2.2 mm, no fall, verified as well.

**Failure analysis.** Two observations worth carrying forward.

First, the drop height moves by millimetres from view to view, and squaring up does not remove that. In the run above the
first views, up to 10° off the normal, read 1.73 to 2.00 cm and the last views 1.999 to 2.004 cm. In the domain-85 run
(`results/11.06_domain85.json`) the +10° trial did the opposite: its first view, 11° off, read 1.92 cm, and its last
view, squared up to −0.51° at 1.19 m from the edge, read 1.67 cm (3.3 mm low; `max_drop_height_err_m` 3.3 mm, still inside
the 1 cm limit). In the frozen-sigma rerun (`results/11.06_rerun_frozen_sigma.json`, 5 of 5 down) the +5° trial did the same: 1.99 cm
from its first view, 5.6° off, and 1.78 cm (2.2 mm low) from its last, 0.9° off. So the error is not a matter of the
oblique view alone; over the three runs the largest drop error was 0.04, 3.3 and 2.2 mm. The drop is the distance between two planes fitted
to points at different ranges: the support strip between the blind zone (0.92 m) and the edge (1.15 to 1.24 m), and the
lower floor from about 1.3 m outwards. A residual tilt $\delta$ of the frame $F$ (11.01: trunk_tf.py levels it with the IMU
while the trunk rocks) changes the height of each plane in proportion to its distance, so the difference picks up
$\delta\,\Delta r$, with $\Delta r$ the distance between the two point clouds' centres, about 1 m here: $\delta$ = 0.19° gives
$\tan(0.19°) \times 1\ \text{m}$ = 3.3 mm. That is my inference from the geometry; the tilt of that view was not logged, and
the 11.01 errors (always negative, largest on the steps furthest away) point the same way. The 1 cm limit leaves room for it;
a 2 cm drop judged against a 3 cm limit with $2\sigma$ = 6.8 mm (11.01) does too.

Second, turning on the spot moved the robot back: the edge offset grew from 1.16 to up to 1.24 m between the first and the
last view, with no command to walk. CHAMP's turn is not a pure rotation about the base; 11.04 measures the same effect
(up to 5.9 cm backwards in one turn back). It is one more reason to detect again after turning.

**Next task.** 11.07 meets an obstacle that is not a step up to a new level but a bar to step over.

### 11.07 Step over vs go around

**Objective.** Meet a bar across the path, decide from its measured height whether to step over it or walk around it, and
do it.

**Prerequisites.** 11.01, 11.02; [project 6](../../projects/p06_avoid-obstacles/README.md) and module 14 for planning on a grid.

**Theory.**

*Intuition.* A 2D costmap asks one question per cell: is something there? A legged robot needs a different one: can my feet
get from this cell to the next? That is a height difference, and a 2.5D map, one height per cell, is the smallest map that
can answer it.

*The map.* Every depth point (every third pixel) and every lidar point higher than 9 cm is moved into odom with the pose of
its own stamp and added to its 4 cm cell: the cell keeps a count $n$ and a sum $S$, and its height is $\bar h = S/n$ for
$n \ge 3$. This is the running mean, the Kalman update of a constant with equal measurement variances ($\bar h_n = \bar h_{n-1} + (h_n - \bar h_{n-1})/n$).
Module 12 does the same with per-point variances.

*The cost of a cell.* With $s$ the largest height difference between a cell and its neighbours within two cells (8 cm) and
$\theta$ the slope from central differences,

$$c = w_s\Big(\frac{s}{h_{\lim}}\Big)^2 + w_\theta\frac{\theta}{\theta_c},\qquad c = \infty \text{ if } s > h_{\lim} \text{ or } \theta > \theta_c,$$

$w_s = 4$, $w_\theta = 1$, $\theta_c = 25°$. The square keeps small steps almost free and makes steps near the limit expensive.
Two cells, not one: a cell that straddles a riser holds a mixture of floor, face and top points, so its mean is about half
the step; comparing cells two apart sees the whole step. Lethal cells are grown by 0.25 m (half the trunk width, 0.155 m, plus
the feet's splay and a margin), using module 14's exact distance transform, so the robot can be planned as a point; beyond
that, a cost falling from 3 to 0 between 0.25 and 0.40 m keeps the path away from corners when there is room, because the
trunk's corners are $\sqrt{0.35^2 + 0.155^2} = 0.38$ m from its centre and sweep that far when it turns. These are Nav2's
inscribed and circumscribed radii under other names.
Unknown cells cost 0.5, not infinity: behind every obstacle there is a shadow (below), and a planner that treats unknown as
lethal never plans through the space it cannot yet see.

*The search.* Module 14's A* on the 8-connected grid: moving $l$ cells ($l = 1$ or $\sqrt2$) from cell $u$ to $v$ costs
$\text{res}\cdot l\,(1 + (c_u + c_v)/2)$, so on flat ground the path cost is its length, and the octile distance is an admissible
heuristic. The map is updated and the path replanned every second; a pure pursuit follower steers at 0.2 m/s towards the point
0.4 m ahead on the path.

*Occlusion shadow.* A camera at height $H$ looking over an obstacle of height $h$ at distance $d$ cannot see the floor behind it
for a length $L$; by similar triangles

$$\frac{L + d}{H} = \frac{d}{H - h}\ \Rightarrow\ L = \frac{h\,d}{H - h}.$$

For the 10 cm bar of 11.07 seen from A ($H$ = 0.245 m, $d$ = 1.2 − 0.28 = 0.92 m): $L = 0.10 \times 0.92/0.145 = 0.63$ m.

*What the 2D scan sees.* pointcloud_to_laserscan keeps the points between 0.09 and 0.69 m above the floor
(estimation.launch.py, `BANDS['legs']`). An obstacle lower than 9 cm is not in `/scan` at all, so Nav2's costmap is empty where
the 8 cm slab is.

*The rule.* Step over when $\hat h + 2\sigma \le h_{\lim}$, otherwise go around; it is the 11.02 rule, applied to the highest
cell of a 2 cm grid over the lane ahead. Stepping over a thin bar is assumed to need the same clearance as stepping up a
step; that is an assumption, and the result below is the only test of it here.

*Worked example.* Bars 1.2 m ahead, lens 0.245 m above the floor, $\sigma$ = 3.4 mm (frozen, 11.01). The 2 cm bar: $\hat h$ =
2.24 cm, $2.24 + 2 \times 0.34 = 2.92 \le 3$: step over, by 0.8 mm; its shadow is $0.02 \times 0.92/0.225 = 8$ cm. The
bar height comes from the highest 2 cm cell of the mean-height grid, and one view read 2.01 cm, another 2.24 cm (below):
a bar read 0.1 mm higher still would be walked around. The 10 cm bar: $\hat h$ = 10.23 cm: go around; its shadow is 63 cm, so when the plan is made the floor behind the bar is unknown and costs 0.5
per cell, and the plan is corrected as the robot walks past.

**Implementation.** `terrain.HeightMap`, `terrain.nav_cost`, `terrain.plan` (module 14 `astar` and `edt`), `terrain.carrot`;
`run.py`: `navigate()` (sense, map, plan every second, pure pursuit on `/odom`), `map_frame()` (depth levelled with
`terrain.level` and cut at 2.5 m; lidar above 9 cm), `score_nav()` (ground truth: distance to the goal, true height under
every foot sample, contacts), `bar_height()`, `t1107`. The map of every run is saved as `results/11.07_<low|high>_map.npz`.

**Execution.** `python3 tasks/s11_perceptive-locomotion/run.py 11.07` (2 runs, about 2 min).

**Demonstration.**

![2 cm bar: the robot walks straight over it](figures/11.07_low.png)

![10 cm bar: the bar and its 0.25 m inflation are lethal, the robot walks around its end](figures/11.07_high.png)

Grey is the mapped height, pink the lethal cells after inflation (the arena's south wall at the bottom), the dashed outline the
true bar, blue the base on `/odom`, grey the base in ground truth (they lie on top of each other at this scale).

**Measurement** (`results/11.07.json`).

| Bar | Detected | Decision | Outcome | Distance to goal | Time | Walked | Largest tilt |
|---|---|---|---|---|---|---|---|
| 2 cm | 2.24 cm | step over | crossed the bar, arrived | 0.13 m | 16.3 s | 2.62 m | 6.1° |
| 10 cm | 10.23 cm | go around | arrived, no contact with the bar | 0.15 m | 23.2 s | 3.75 m | 4.4° |

This is the run of 2026-11-29 afternoon, with the frozen $\sigma$ (11.01) and the mixed depth pixels removed from the map
(11.10, Failure analysis 5). No depth view needed more than 1.24° of levelling. The run before it, the same day without
those two changes (`results/11.07_no_drop_mixed_v3.json`, $\sigma$ 1.33 mm), detected 2.01 and 10.05 cm and arrived
0.10 and 0.13 m from the goals in 16.4 and 20.4 s; its walk around the 10 cm bar was 0.36 m shorter. In the run of 2026-11-28 (detected 2.21 and 10.08 cm, both goals within 0.11 m), 3 of the 9 depth views
of the 10 cm run needed more than 1.5° (up to 3.4°) and were left out of the map (`n_views_skipped`); the lidar part of those
views was kept.

**Acceptance.** Both decisions as required, both goals within 0.25 m, no fall, no contact with the 10 cm bar: **verified**
(and in the run before it), first on the fifth run, after one change to the test and three to the map and planner (below and 11.09).

**Failure analysis.**

1. The first run used a 3 cm low bar, as first written in `acceptance.json`, before 11.02 had measured the limit (3 cm then). The
   rule refused it ($3.03 + 0.27 > 3$) and the robot went around both bars (`results/11.07_bar30_v1.json`): correct behaviour,
   failed test. A bar at the limit is the one case the rule must refuse, so the test now uses limit − 1 cm, like 11.05; the old
   value and the reason are under `changes` in `acceptance.json`.
2. In that first run the map was noisy: a 0.7 m blob of lethal cells appeared where there was nothing
   (`figures/11.07_low_bar30_v1.png`), and the robot zig-zagged around it (6.2 m walked for 2.7 m). The cause was height
   error at range: the depth points were heights above $z_0$ in `base_footprint`, and while the robot walks and turns,
   `base_footprint` tilts by a fraction of a degree (trunk_tf.py takes roll and pitch from the IMU). At 3 m, 0.5° is 2.6 cm,
   which at 4 cm cells is a 33° "slope". Levelling every view on its own floor plane (two-pass fit) and dropping depth
   points beyond 2.5 m removed it. Views that still need more than 1.5° are now skipped: one run of 11.10 had one
   view levelled by 3.4°, and it left a 1 m "ramp" of lethal cells where there was floor (`results/11.10_ghost_v1.json`,
   `figures/11.10_mixed_ghost_v1.png`).
3. The third run passed every check except one: the 10 cm bar was touched (`results/11.07_corner_v2.json`,
   `figures/11.07_high_corner_v2.png`). The base never came within 0.25 m of the bar, as planned, but while the robot turned
   round the bar's end, the rear corner of the trunk footprint crossed it by 2.8 cm for 12 samples (0.6 s). The lethal band
   covered the robot's half width, not its corners: the corners are 0.38 m from the centre. The fix is the band of cost
   between 0.25 and 0.40 m (Theory), which keeps the path away from corners when there is room without closing passages
   narrower than 0.8 m.
4. The second and third runs overshot the goal over the 2 cm bar and came back (4.37 and 4.10 m walked for 2.7 m; the
   second run, verified, was replaced by the third and is not kept). Pure pursuit
   aims 0.4 m ahead on the path, and near its end that point is the goal itself, approached at full speed. Slowing down
   within one lookahead of the goal would fix it; I left it because it does not change the decision being tested.

Tips: before you tune a planner, look at its map. Most "planner" problems in this stage were map problems. A cost that uses
slope on a fine grid turns height noise into lethal cells: either level the views, coarsen the grid, or compute the slope
over a wider window (module 12 fits a 7 × 7 plane).

**Next task.** 11.08 replaces the single bar by many small blocks.

### 11.08 Simple uneven surface

**Objective.** Measure how rough a patch of ground is from one depth view, decide whether to walk across it, and check the
decision by walking.

**Prerequisites.** 11.02, 11.07; [5.12](../s05_terrain/README.md) (the same kind of patch, crossed in MuJoCo with known
geometry).

**Theory.**

*Intuition.* For a blind gait, rough ground is a series of small steps in random places. The number that matters is the
largest height difference a foot can meet between two neighbouring spots, not the average height.

*The local step.* On the 2 cm grid of one depth view, $s_{ij} = \max_{|k|,|l| \le 2} |H_{i+k,j+l} - H_{ij}|$ (`terrain.local_step`,
`r` = 2): the largest difference within 4 cm. Over a patch of blocks with heights uniform in $[0, h_{\max}]$, adjacent blocks
differ by $D = |U_1 - U_2|$. Its distribution follows from the unit square of $(U_1, U_2)$ scaled to $[0, h]^2$: $D > d$
in the two corner triangles $u - v > d$ and $v - u > d$, each with legs $h - d$, so

$$P(D > d) = \frac{2 \cdot \tfrac12 (h - d)^2}{h^2} = \Big(1 - \frac{d}{h}\Big)^2,\qquad
f_D(d) = -\frac{\mathrm d}{\mathrm dd}P(D > d) = \frac{2}{h}\Big(1 - \frac{d}{h}\Big),\quad 0 \le d \le h,$$

a triangle falling from $2/h$ at 0 to 0 at $h$. Its mean, from $E[D] = \int_0^h P(D > d)\,\mathrm dd$ (a non-negative
variable's mean is the integral of its tail), is

$$E[D] = \int_0^h \Big(1 - \frac{d}{h}\Big)^2 \mathrm dd = \frac{h}{3}.$$

The decision is about the largest difference, not the mean. A patch of $16 \times 8 = 128$ blocks has
$15 \times 8 + 16 \times 7 = 232$ neighbour pairs; treating them as independent (they are not quite: neighbouring pairs
share a block), the largest $M$ of $n$ differences has $P(M \le d) = \big(1 - (1 - d/h)^2\big)^n$. With $x = 1 - d/h$ small,
$\big(1 - x^2\big)^n \approx e^{-n x^2}$, and

$$E[M] = \int_0^h P(M > d)\,\mathrm dd = h\int_0^1 \Big(1 - (1 - x^2)^n\Big)\,\mathrm dx
\quad\Rightarrow\quad E[h - M] = h\int_0^1 (1 - x^2)^n\,\mathrm dx \approx h\int_0^\infty e^{-n x^2}\,\mathrm dx = \frac{h}{2}\sqrt{\frac{\pi}{n}}.$$

For $n = 232$: $E[M] \approx h\,(1 - 0.058) = 0.94\,h$, so 1.88 cm for the 2 cm patch. A Monte Carlo draw of 2000 patches
(the same uniform heights, the real pairs) gives 0.939 $h$, 5 to 95 % between 0.88 and 0.99 $h$. The grid adds the border:
a block next to the floor shows its own height, and the highest of the about 44 border blocks is near $h\,44/45 = 0.98\,h$.
On the 2 cm grid each block is 5 × 5 cells and each pair edge lights up a strip of cells on both sides, so the 99.5th
percentile of about 3000 cells is the value of the 15 or so highest cells, which belong to the two or three largest
differences. Drawn the same way on a synthetic grid with `terrain.local_step(r=2)` (300 patches), the 99.5th percentile came out at
0.98 $h$ (5 to 95 %: 0.94 to 1.00 $h$) with the floor border in view and 0.94 $h$ without it. So the percentile estimates
the largest step a foot can meet, minus about 2 %, while one stray cell (one in 3000 is the 99.97th percentile) cannot move
it. The measured low patches read 0.94 to 1.00 of their highest block (Measurement). Both numbers are checked by
`tests/test_terrain.py::test_rough_patch_largest_difference_and_percentile`.

The decision uses that 99.5th percentile of $s$ over the seen cells, $\hat s$, and the same rule as before,
$\hat s + 2\sigma \le h_{\lim}$.

*Worked example.* Low patch, seed 1: the highest block is 1.99 cm and the 99.5th percentile local step is 1.99 cm;
with the frozen $\sigma$ = 3.4 mm, $1.99 + 0.68 = 2.67 \le 3$: traversable (the run in the table used the $\sigma$ of its
day, 1.33 mm; the decision is the same). High patch, seed 0: 4.52 cm (true highest block 5.98 cm): not traversable.

**Implementation.** `worlds/s11_worlds.py`: `rough_cells()` (block heights from a seed) and `rough_sdf()` (one static model
with a box per cell, spawned in one call). `run.py t1108`: 1.6 × 0.8 m patches of 10 cm blocks, 0.8 m ahead; each patch is
measured, classified, and then walked blind at 0.2 m/s with the heading held on `/odom`, whatever the decision, to check it.

**Execution.** `python3 tasks/s11_perceptive-locomotion/run.py 11.08` (6 walks, about 3 min).

**Demonstration.**

![Left: local step on the 2 cm grid of the low patch, seed 0; right: detected local step against the true highest block, per patch](figures/11.08_rough.png)

On the left, the block edges are the bright lines, and the patch's border with the floor is brightest. On the right, circles
were classified traversable and crosses not; all six markers are green because all six patches were crossed in that run.

**Measurement** (`results/11.08.json`).

| Patch | Highest block, true | Local step, detected | Decision | Walked across | Largest tilt on the patch | Sideways drift |
|---|---|---|---|---|---|---|
| low, seed 0 | 1.99 cm | 1.88 cm | traversable | yes | 6.5° | −0.01 m |
| low, seed 1 | 1.99 cm | 1.99 cm | traversable | yes | 7.2° | −0.02 m |
| low, seed 2 | 2.00 cm | 1.92 cm | traversable | yes | 6.2° | −0.05 m |
| high, seed 0 | 5.98 cm | 4.52 cm | not traversable | yes | 19.6° | −0.15 m |
| high, seed 1 | 5.96 cm | 5.97 cm | not traversable | yes | 15.0° | −0.16 m |
| high, seed 2 | 5.99 cm | 5.97 cm | not traversable | yes | 20.3° | +0.01 m |

The same six patches walked again, high patches only (the low ones were crossed every time, largest tilt 7.7° and 7.9°):

| Run | high seed 0 | high seed 1 | high seed 2 | crossed |
|---|---|---|---|---|
| `results/11.08.json` (above) | yes, 19.6°, −0.15 m | yes, 15.0°, −0.16 m | yes, 20.3°, +0.01 m | 3 of 3 |
| domain-85 run, `results/11.08_domain85.json` | **no**: 20.0°, drifted +0.30 m | yes, **27.8°** | yes, 15.2° | 2 of 3 |
| frozen-sigma rerun, `results/11.08_rerun_frozen_sigma.json` | **no**: **29.9°**, −0.37 m | **no**: 23.3°, −0.31 m | yes, 21.2° | 1 of 3 |

(largest tilt on the patch and sideways drift at the end; completion needs the base 0.3 m past the patch, tilt under 30° and
drift under 0.3 m.) Pooled: 6 of 9 high patches crossed. The decisions were the same in all three runs.

**Acceptance.** All three low patches classified traversable and crossed, largest tilt 7.2° (≤ 10°), no unsafe decision:
**verified**, and in both reruns (7.7° and 7.9°).

**Failure analysis.** The surprise of the first run was the high patch: CHAMP crossed all three 6 cm patches blind,
although it climbed a 6 cm step 0 times in 10 (11.02). On random blocks most footfalls land on blocks of similar height and
the trunk straddles the differences; a step is the worst case because every foot has to go up the full height, and on the
same edge. The first run alone made the decision look "safe but wrong" three times. The reruns say less: 6 of 9 crossings
over three runs. All three failures failed the drift criterion (|sideways drift| < 0.3 m at the end), and none the tilt
criterion (< 30°):

| Run | Seed | Largest tilt | Sideways drift | Criterion failed |
|---|---|---|---|---|
| `results/11.08_domain85.json` | 0 | 20.0° | +0.303 m | drift |
| `results/11.08_rerun_frozen_sigma.json` | 0 | 29.9° | −0.374 m | drift (the tilt passed by 0.1°) |
| `results/11.08_rerun_frozen_sigma.json` | 1 | 23.3° | −0.315 m | drift |

The crossings that counted include one at 27.8°. A 6 cm patch is crossable sometimes, at a tilt that is a fall risk every time, so refusing it is the
right call for this gait, and "wrong" was a one-run conclusion. Even the crossings were not comfortable: 15 to 28° of
tilt is two to four times the low patch, and 5.12 counts more than 8° as a failure for a reason (a 60 mm patch made
the MuJoCo crawl's calves hit the blocks 4 times in 5, `tasks/s05_terrain/results/5.12.json`). A roughness limit should be
measured on rough patches, not borrowed from a step; that is the next experiment I would run, with 10 seeds per height.

Tip: make the decision from a percentile of the local step, and check what single cells do to it. The lidar's range noise
is 1 cm (sensors.xacro), so the means of two cells with two lidar floor points each differ with a standard deviation of 1 cm, up to about 3 cm, the whole limit; that is why
the map takes lidar points only above 9 cm.

**Next task.** 11.09 plans a route through several obstacles instead of deciding about one.

### 11.09 Traversability-aware route

**Objective.** Plan and walk a route on the 2.5D map that avoids terrain the robot cannot cross and takes terrain it can,
where the 2D map used by Nav2 cannot tell the two apart.

**Prerequisites.** 11.07; [chapter 10](../../docs/10-mapping-and-navigation.md) (Nav2 and its costmap),
[project 12](../../projects/p12_tune-nav2/README.md).

**Theory.**

*What the 2D view misses.* The map, cost and search are those of 11.07. The `/scan` that Nav2 and AMCL use keeps points
between 0.09 and 0.69 m above the floor, so a slab is in Nav2's costmap only if it is higher than 9 cm. The 8 cm slab here
is lethal for the legs (8 cm against a 3 cm limit) and invisible to the 2D map: the worst combination. `planar_plan()` builds
the 2D occupancy from the same 2.5D map (cells with a height in the scan band), inflates it by the same 0.25 m and runs the
same A*, so the two plans differ only in what counts as an obstacle.

*An edge you have not seen is still an edge.* Seen from the start, the far half of the 8 cm slab and the floor behind it are
in the slab's own shadow (11.07 Theory: $L = hd/(H - h)$). Its top cells are known, flat and 8 cm high; their neighbours
behind are unknown. A local step that ignores unknown neighbours finds no step there, so the far edge is not lethal, and a
plan can enter the top from the side it has not seen. `terrain.nav_cost` therefore also computes the local step with unknown
cells taken as floor, and makes a known cell lethal when that step exceeds the limit. Unknown cells themselves still cost
0.5, so the planner still plans through space it has not seen; it only refuses to assume that a high surface ends in a ramp.

*Worked example: when is a 2.5 cm slab worth crossing?* Take one straight crossing of a 2.5 cm edge on 4 cm cells, the edge
on a cell boundary. The two cells on each side see the full 2.5 cm within two cells, so each has a step term
$4\,(2.5/3)^2 = 2.78$. The two cells next to the edge also have a slope from central differences,
$\arctan\big(0.025/(2 \times 0.04)\big) = 17.4°$, which adds $17.4/25 = 0.69$. The four cells cost 2.78, 3.47, 3.47, 2.78.
A move of one cell from $u$ to $v$ costs $0.04\,(1 + (c_u + c_v)/2)$, so the crossing adds

$$0.04\Big(\frac{2.78}{2} + \frac{2.78 + 3.47}{2} + 3.47 + \frac{3.47 + 2.78}{2} + \frac{2.78}{2}\Big) = 0.04 \times 12.5 = 0.50$$

to the cost, as if the route were 0.50 m longer. Up and down the slab is two edges: 1.0 m. On a clean version of this run's
map (the arena walls and objects from the map, the slabs from their true geometry, `route_costs()` in `run.py`,
`metrics.route_costs` of the run in `results/11.09_no_drop_mixed_v2.json`):

| Route | Length | Cost | Cost minus length |
|---|---|---|---|
| over the 2.5 cm slab (the planner's choice) | 5.23 m | 6.54 | 1.31 |
| around both slabs, if the arena object north of the low slab were not there | 5.76 m | 5.76 | 0 |

The 1.31 is the two edges (1.0) plus the clearance band where the route passes the 8 cm slab. Without the object, the detour
is 0.53 m longer and 0.78 cheaper, and the planner takes it. With the object there, inflated by 0.25 m, the strip north of
the low slab is closed, and the passage south of the 8 cm slab (0.5 m of floor between the slab and the wall) is closed by
the inflation of both. Over the low slab is then the only route, whatever it costs. Rule of thumb from the numbers: with
these weights a 2.5 cm step edge is worth about 0.5 m of walking. On the map of the latest run (`results/11.09.json`) the
same computation gives 5.17 m and 7.10 for the planner's route (1.93 over its length) and 5.70 m around both slabs: the
two edges are the same 1.0, so the other 0.9 is clearance band, which I read as the route on that map running closer to
the 8 cm slab; I did not split the sum by term.

**Implementation.** `run.py t1109`, `planar_plan()`, `route_costs()`; slabs from `SLAB_HIGH` and `SLAB_LOW`;
`terrain.nav_cost` (unseen edges, `tests/test_terrain.py::test_unseen_edge_of_a_high_block_is_lethal`).

**Execution.** `python3 tasks/s11_perceptive-locomotion/run.py 11.09` (about 1 min).

**Demonstration.**

![The 8 cm slab with its lethal border, the 2.5 cm slab north of it, the first 2.5D plan, the executed route over the low slab, and the 2D plan straight through the high slab](figures/11.09_route.png)

The first 2.5D plan (thin amber) already goes north over the 2.5 cm slab; the later plans only straighten it. The dotted
violet line is the 2D plan, straight through the 8 cm slab. The arena object north of the low slab is the dark bar at the
top.

**Measurement** (`results/11.09.json`, 2026-11-29 afternoon, with the mixed depth pixels removed from the map, 11.10):
arrived 0.05 m from the goal in 35.6 s, 5.55 m walked, 15 replans; highest true terrain under any foot 2.5 cm (the low
slab); no contact with the 8 cm slab; no fall, largest tilt 6.7°; no depth view skipped for levelling. The 2D plan: 4.00 m,
through terrain 8 cm high. The run before it, without that filter (`results/11.09_no_drop_mixed_v2.json`), arrived 0.12 m
from the goal in 29.0 s, 5.12 m walked, with the same outcome on every check.

**Acceptance.** Reached, highest terrain under the feet 2.5 cm ≤ limit 3 cm, no fall, no contact with the 8 cm slab:
**verified**. The contact check was added on 2026-11-29 (`acceptance.json`, changes), after a rerun in a separate copy of this stage
recorded contacts = 1 with `slab_high` and still passed.

**Failure analysis.**

1. With the contact check added, the code of 2026-11-28 failed it in my rerun too (`results/11.09_unseen_edge_v1.json`,
   `figures/11.09_route_unseen_edge_v1.png`): the trunk footprint overlapped the slab in 24 samples between 13.4 and 15.2 s,
   in 16 of them by more than 1 cm, with the base 0.32 m north of the slab and the robot heading 27 to 47° towards it. The
   plans of that run are not saved, so the cause is my reading of its figure: the path makes a small loop there, the slab's
   far side is unseen (white), and only a plan across that side explains a turn towards the slab. The base never broke the
   0.25 m inflation; the trunk corner swept over the edge while the robot turned towards a goal behind cells that were not
   known to be an edge. The unseen-edge rule (Theory) fixed it, and 11.07 and 11.10 were rerun with it.
2. The very first run of this task walked straight through where the slab should have been, and the map was empty there: my
   calibration of $z_0$ (11.01) puts the robot back on A and removes spawned models, and in that run it was called for the
   first time inside the task, after the slabs had been spawned. `run.py` now calibrates before every task; that run is not
   kept.
3. The cost of unknown cells decides how a run starts: a planner that charges more for them starts where it can see; one
   that charges too much never enters space it has not seen. 0.5 per cell is my choice, not a measured optimum.

Expert note: this is the piece a Nav2 setup on this robot is missing. Feeding `nav_cost` into Nav2 as a costmap layer (lethal
where the step exceeds the limit) would give Nav2 the same plan; elevation-mapping packages built for this
(research/papers.md, Fankhauser et al. 2018 and Miki et al. 2022) also carry a variance per cell, which this map does not.

**Next task.** 11.10 puts several kinds of terrain on one course.

### 11.10 Mixed-terrain environment

**Objective.** Cross a course with terrain the robot should walk over and terrain it must avoid, with no prior knowledge,
sensing and replanning as it goes.

**Prerequisites.** 11.07 to 11.09.

**Theory.** Nothing new: the same map, cost, planner and follower. What is tested is whether the pieces work together when
the terrain types follow each other: a 2.5 cm bar across the lane at 1.2 m, a 0.8 × 0.8 m patch of blocks up to 2 cm at 2.2 m,
a 15 cm block 0.6 × 1.0 m on the direct line at 3.8 m, goal at 5.5 m.

**Implementation.** `run.py t1110` (course in `MIXED` and `rough_cells(..., seed 7)`), 5 runs (`acceptance.json`
`11.10.runs`); the map is `navigate()`'s, with `terrain.drop_mixed` on every depth image (Failure analysis 5). Each run's
map file also keeps the depth-only and lidar-only sums and counts per cell (`sum_depth`, `count_depth`, `sum_lidar`,
`count_lidar`), the sum of squared heights (`sumsq`) and the odom pose of every view (`views`), so that a wrong cell can be
traced to the sensor and the view that put it there. `11.10-mixed` is the one-view experiment of Failure analysis 5;
`11.10-video` records one run.

**Execution.**

```bash
python3 tasks/s11_perceptive-locomotion/run.py 11.10                                     # 5 runs, about 4 min
python3 tasks/s11_perceptive-locomotion/run.py 11.10-mixed                               # one view: the mixed pixels
flock /tmp/go2_render.lock python3 tasks/s11_perceptive-locomotion/run.py 11.10-video   # one run, with the video
```

**Demonstration.**

[![Chase camera, 30 % into the video: the robot has stepped over the bar and walks past the left side of the rough patch, with the red 15 cm block ahead](media/11.10_mixed.png)](media/11.10_mixed.mp4)

The video (`media/11.10_mixed.mp4`, chase camera) is a separate run of the same course by `run.py 11.10-video`
(2026-11-28, before the unseen-edge rule of 11.09): 38.3 s of
walking shown at 1.9 times real speed in 19.7 s; its map is `figures/11.10_video_run.png`. In that run the robot also went
north of the patch and the block. Watch the heading changes: each is a replan after a new view.

![The mixed course in odom: the bar, the rough patch and the block, the mapped heights, lethal cells and the route](figures/11.10_mixed.png)

**Measurement.** The course has been run 27 times on two versions of the map, each run from A on a fresh estimation:

| Run(s) | Map | Reached | Notes |
|---|---|---|---|
| `results/11.10_one_run_v2.json` (2026-11-29 morning) | every depth point | 1 of 1 | 0.145 m from the goal in 34.0 s, 6.19 m, north of the patch and the block |
| domain-85 run, `results/11.10_domain85.json` | every depth point | 0 of 1 | `no path` 1.68 m before the goal after 26.6 s: the shadow band (Failure analysis 5) |
| batch a, `results/11.10_batch_a.txt` (load average 66 to 113) | mixed pixels dropped | 3 of 5 | two `no path`, 1.36 and 1.22 m before the goal; arrivals took 52 to 110 s |
| batch b, `results/11.10_batch_b.json` (load average 8) | mixed pixels dropped | 5 of 5 | 0.04 to 0.14 m from the goal in 33.8 to 35.3 s, 6.08 to 6.37 m walked, 19 to 20 replans |
| batch c, `results/11.10_batch_c.json` (load average 88) | mixed pixels dropped | 5 of 5 | 0.01 to 0.13 m from the goal in 37.6 to 87.1 s, 6.56 to 9.59 m walked; 6 depth views skipped for levelling over the 5 runs |
| `run.py 11.10` in a separate copy of this stage (load average about 17; files not kept) | mixed pixels dropped | 5 of 5 | 0.08 to 0.15 m from the goal in 34.6 to 40.6 s, no view skipped |
| batch d, `results/11.10.json` (2026-11-29 evening, load average 8) | mixed pixels dropped | 5 of 5 | 0.07 to 0.14 m from the goal in 34.2 to 41.3 s, 6.21 to 7.47 m walked, 20 to 26 replans, tilt at most 7.8°; 1 depth view skipped |

In batch b every run stepped over the bar and passed north of the rough patch and of the block; the highest true terrain
under any foot was 2.5 cm (a foot sample on the bar), no foot or trunk touched the block, the largest tilt was 5.6 to
13.1°, and no depth view was skipped for levelling. Batch c ran while other simulations loaded the machine: the same
outcome, with longer and more winding routes (up to 9.6 m for 5.5 m), because each replan used whatever the last, later
views showed. Its first run's map (`results/11.10_batch_c_run1_map.npz`) has no cell on the open floor of the lane more
than 1.5 cm off the truth.

**Acceptance.** Every run of a batch reached the goal with at most 3 cm under the feet, no fall and no contact with the
15 cm block (5 runs per batch since 2026-11-29, `acceptance.json` changes). Batches b, c and d and the batch in the
separate copy: 5 of 5 each. Batch a, on the same code, failed with 3 of 5 (its result file was not written, see
`results/11.10_batch_a.txt`), so this task is **failed (flaky)**: 23 of the 25 runs since the fix reached the goal (95 %
interval 0.74 to 0.99), and both failures are the same failure, a few spurious cells near the goal that make its cell
lethal. `run.py` writes this verdict itself: every batch is listed in `results/pooled.json`, `run.py 11.10` adds its own,
and `write_result()` writes `verified` only when every run on record passed. Batch d passed all its checks, and
`results/11.10.json` still says `"status": "failed"`, with `pooled_passed` 23, `pooled_runs` 25 and `flaky` true. At 23
of 25 (0.92), a 5-run batch passes with probability $0.92^5 = 0.66$.

**Failure analysis.**

1. In the run of 2026-11-28 the highest terrain under any foot was 0.7 cm although the robot walked across the 2.5 cm bar;
   in this run it is 2.5 cm. The feet are sampled at 20 Hz, the bar is 6 cm deep, and with 6 cm of swing clearance a foot
   can pass over it between two samples. The metric says where the feet were at the sample instants, not what they passed
   over; contact with an obstacle needs the contact sensor or a swept check.
2. The route avoided the rough patch although 11.08 showed the robot crosses 2 cm blocks easily. That is the cost function's
   doing: $4\,(s/h_{\lim})^2$ with $s$ near 2 cm charges about 1.8 per cell, so 0.8 m of blocks costs more than a 0.5 m
   detour. The weights encode "avoid rough ground when a detour is short"; whether that is right depends on what the detour
   costs in time and what the blocks cost in falls, which this stage did not measure.
3. One earlier run (`results/11.10_ghost_v1.json`, `figures/11.10_mixed_ghost_v1.png`) arrived too, but only after 68 s and
   9.3 m: one depth view had been levelled by 3.4° (the largest of that run; the median was 0.18°), and the residual tilt
   painted a 1 m ramp of heights south-west of the block that the planner then treated as lethal. Views that need more than
   1.5° are skipped now. The first verified run of this course (38.4 s, 6.5 m, before the corner band and the view filter)
   went south of the patch and the block; the runs of 2026-11-28 (48.3 s, 7.42 m) and 2026-11-29 (34.0 s, 6.19 m) went
   north. The course is the same; the routes are not, because each
   replan depends on what the last views happened to show.
4. In the run of 2026-11-28 the ground truth and `/odom` drifted apart by about 0.2 m over the last 2 m. At the sample where
   the arrival test fired, `/odom` put the base 0.134 m from the goal and the ground truth 0.18 m (last row of `odom` against
   `goal_o` in that run's `results/11.10_mixed_map.npz`, computed before this run replaced it). The 0.15 m of the
   arrival test ("closer than 0.15 m") is a threshold, not a measurement. In this
   run the two ended 0.140 and 0.145 m from the goal. The planner runs in `odom`, so a map built over a longer course inherits
   whatever drift there is; a SLAM back end with loop closure, or AMCL on a known map (chapter 10), is what removes it.

5. The run kept as the result until 2026-11-29 (`results/11.10_one_run_v2.json`) arrived, and the domain-85 run of the same
   code (`run.py all` in a separate copy of this stage) did not: it stopped 1.68 m from the goal after 26.6 s with `no path` (`results/11.10_domain85.json`). Its map
   (`results/11.10_domain85_map.npz`) held 2.2 to 3.7 cm on flat floor 0.4 to 0.9 m east of the 15 cm block, along one
   line: the edge of the block's shadow as seen from where the robot passed it. Those cells have a local step above the
   limit, so they are lethal; the 0.25 m band around them covered the goal cell, A* found no path five times in a row, and
   the run ended.

   *Where the heights come from.* I stood the robot where the course passes the block's north-west corner and took one
   depth image (`run.py 11.10-mixed`, `results/11.10-mixed.json`, `figures/11.10_mixed_pixels.png`). In the image, 590 of the
   2493 vertical depth jumps of more than 20 % have one pixel whose depth lies between the near and the far surface; one
   column reads 3.614, 5.600 and 7.587 m, and 5.600 is the mean of the other two to 1 mm. The depth image is interpolated
   across edges (my reading of these numbers; I did not trace it in Gazebo's renderer), so an occlusion edge gets a pixel
   in between. Back-projected, that pixel is a point in
   mid-air: 186 points between 1 and 14 cm above the floor in the area behind and beside the block, in this one view.

   *Where such a point lands.* Take the lens at height $H$ above the floor, the block's top edge at height $h$ and range $r_1$
   along a pixel's ray, and the floor behind it at range $r_2$ on the same ray. Along the ray the height falls linearly,
   $z(r) = H - (H - h)\,r/r_1$, and it reaches the floor where $z = 0$, so $r_2 = r_1 H/(H - h)$. A pixel that holds the
   fraction $\lambda$ of the way from the near to the far depth gives the point at $r = r_1 + \lambda (r_2 - r_1)$, whose height is

   $$z = H - (H - h)\Big(1 + \lambda\big(\tfrac{H}{H - h} - 1\big)\Big) = h - \lambda h = (1 - \lambda)\,h .$$

   So mixed points fill the triangle between the top edge and the floor behind it: the shadow, where the floor is never
   seen, at heights from $h$ down to 0. With $H$ = 0.245 m (11.06), $h$ = 0.15 m and the edge 1.7 m away horizontally, the
   shadow is $1.7 \times 0.15/(0.245 - 0.15)$ = 2.7 m long. Along its boundary the same cells also get real floor points
   from other views, and the map stores the mean height per cell: one point at 12 cm among five floor points makes 2 cm.
   That is the band the domain-85 map shows, at the place where the goal happens to be.

   *The fix.* `terrain.drop_mixed` removes, before back-projection, every pixel whose depth differs from one of its four
   neighbours by more than 5 % of its own depth. The threshold has to keep the floor, whose depth also changes from row to
   row. For a level camera at height $H$ with focal length $f$ in pixels, a floor point at depth $d$ is seen $v$ rows below
   the image centre with $v/f = H/d$, so $d = Hf/v$ and

   $$\frac{\partial d}{\partial v} = -\frac{Hf}{v^2} = -\frac{d^2}{Hf}\quad\Rightarrow\quad
   \frac{|\Delta d|}{d} \approx \frac{d}{Hf}\ \text{per row.}$$

   The depth camera has a horizontal field of view of 1.2 rad over 640 px (`src/go2_nav_sim/urdf/sensors.xacro`), so
   $f = 320/\tan 0.6 = 468$ px, and $H$ = 0.245 m: $Hf$ = 114.6 m. At the 2.5 m that the map uses, the floor changes by
   $2.5/114.6$ = 2.2 % per row, 0.44 of the 5 % threshold. Exactly, the ratio of two neighbouring rows is $v/(v-1)$ with
   $v = Hf/d$, and it reaches 1.05 at $v$ = 21 rows, $d$ = 5.5 m: inside the map's range the threshold has a factor of
   2.3 to spare. The reproducible check is the formula itself: $2.5/114.6$ = 2.18 % per row at 2.5 m, and over the rows
   that see the floor at 2.4 to 2.6 m ($v = Hf/d$ = 44.1 to 47.8) the change $1/v$ runs from 2.09 to 2.27 %; at 1.25 m it
   is $1.25/114.6$ = 1.09 %. Three depth frames taken from the running simulator during the 11.02 sweep gave medians of
   2.09 % on the floor at 2.4 to 2.6 m and 1.03 % at 1 to 1.5 m; those frames
   were not kept, so the two medians cannot be recomputed. In those frames no two neighbouring rows held equal depths. That matters: an image upsampled by repeating rows in pairs
   would change by 4.4 % at each pair boundary at 2.5 m, a margin of 0.6 percentage points, and a 5 % test would start
   eating the floor near 2.7 m. A trotting robot pitches by a few degrees, which moves the floor's rows but leaves the margin of about two. The
   in-between pixel of an edge differs from both of its neighbours by half the jump, so the test separates them; it also
   drops the last pixel on each side of the edge, which costs 0.2 % of the image (3139 of
   171 905 pixels in that view). The same view then has no point in mid-air behind the block. It is applied in
   `map_frame()`, so it changes the 2.5D map of 11.07 to 11.10 and nothing that uses one view at a time (11.01 to 11.06),
   whose plane fits treat such points as outliers already. `tests/test_terrain.py` checks it on the column above and on a
   floor.

   *What the fix did not settle.* In batch a, with the filter in place, run 1 stopped with `no path` 1.36 m before the goal,
   and its map still held a band of 26 cells 1.5 to 4.3 cm high, 0.2 to 0.7 m east of the block along its shadow edge
   (`results/11.10_batch_a.txt`; that map was overwritten before I kept it). Run 5 stopped 1.22 m before the goal on two
   isolated cells of 3.2 and 3.3 cm, 7 points each, 0.15 m from the goal, on open floor nowhere near the block
   (`results/11.10_batch_a_run5_map.npz`, `figures/11.10_batch_a_run5.png`). So the mixed pixels of a standing view are
   not the only source of false heights while the robot walks. The candidates I can name, untested: lidar points of the
   floor lifted above the 9 cm band by a tilt of the frame at the cloud's stamp (lidar points are not levelled per view, as
   depth points are), and depth images whose stamp and pose disagree while the robot turns. Batches b and c (10 of 10)
   kept no false heights in the lane of their first maps. Since batch b, every map file keeps the depth-only and
   lidar-only sums per cell and the pose of every view, so the next failure will say which sensor and which view put the
   height there; one high point among many floor points also pulls a cell's mean up by its share, and a per-cell median or a
   spread test (the map now keeps the sum of squares) is the fix I would try next.

   Tip: whenever a map shows obstacles that are not there, ask which sensor put a point in that cell, and look at one raw
   frame from the place the robot was. Real RGB-D cameras produce such flying pixels at depth edges too, from the finite
   footprint of each pixel and, in stereo cameras, from matching across the edge; a jump-edge test like this one is a
   cheap first defence, and its threshold has to be checked against the steepest real surface (here the floor at range).

What this course does not contain, and why: a platform to climb onto and leave. The odometry is planar
(`two_d_mode` in the EKF), so on top of a 2 cm platform the robot's frame rises with it, the floor beyond reads −2 cm, and the
map mixes two references. 11.05 and 11.06 work because they use one view at a time; a map over a climb needs 3D odometry or
height-drift compensation per view (Miki et al. 2022 estimate a height offset per scan for this). That, and foothold control
for anything above 3 cm, are the open problems this stage leaves.

**Next task.** This is the last task of the course. The 2.5D map (`terrain.HeightMap`) and its cost (`terrain.nav_cost`) are
the pieces that later work plugs into the rest of the robot, and each is one step from here:

1. Navigation. Published as a Nav2 costmap layer (lethal where the local step exceeds `limit_m`, the cost elsewhere scaled
   to Nav2's 0 to 252), the cost would let the [stage 10](../s10_autonomous-navigation/README.md) stack plan the 11.09 route
   instead of walking into the 8 cm slab that its 2D scan cannot see.
2. Mapping. Module 12 (`modules/m12_perception`) keeps a variance per cell. With it, a cell seen once at 2.4 m counts less
   than one seen ten times at 1 m, and the $2\sigma$ of the decision rule can come from the map instead of from 11.01's
   single-view error.
3. Localisation. Built in the AMCL or SLAM frame of [stage 9](../s09_mapping-and-localization/README.md) instead of `odom`,
   the map would not take in the 0.2 m of drift of Failure analysis 4.
4. Control. With a foothold controller in place of CHAMP (the stage 5 crawl, which 11.05 drives with this stage's perceived
   height), the limit in `nav_cost` rises from 3 cm towards the 11 cm that 5.08 measured, and the same map plans over terrain
   that this robot now has to walk around.
