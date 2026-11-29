# Module 13 · Localization and mapping: 2-D lidar SLAM with a pose graph, loop closures and robust kernels

## Objective

A robot that walks for a minute and integrates its own motion ends up somewhere other than where it thinks it is, and every
wall it drew on the way is drawn in the wrong place by the same amount. This module builds a 2-D lidar SLAM system from first
principles and measures what each part buys. The parts are: scan-matching odometry, keyframes, a pose graph, loop closures found
by scan matching, a Gauss-Newton solver on SE(2) with robust kernels, and an occupancy grid drawn from the optimised poses. It
runs on two kinds of data. The first is the recorded Gazebo bags `bags/w1..w3`, where the Go2 walks from A to B with a 16-ring
lidar flattened to a 2-D `/scan`. The second is a closed loop through the same arena rebuilt in MuJoCo, with a ray-cast lidar
whose range can be cut.

| Level | Content | Applied on the Go2 |
|---|---|---|
| Fundamental | SE(2) poses, point-to-line scan matching, keyframes and drift, log-odds occupancy grid, ATE and IoU | scan-to-keyframe odometry on w1..w3 against `/odom_gt` and the stack's EKF `/odom`; the scan matcher's basin of attraction; the map from true poses against `arena.pgm` |
| Intermediate | pose graph as MAP estimation, edge error and Jacobians on SE(2), Gauss-Newton and its sparsity, edge information from the scan-match Hessian, loop closure by scan matching | the closed MuJoCo loop at 15 m and 4 m lidar range: ATE and map IoU with and without loop closure; own solver against `scipy.optimize.least_squares` |
| Advanced | robust kernels (Huber, Cauchy) by IRLS, wrong closures, multi-session mapping | 3 m range, where wrong closures appear without any injection; 0 to 80 injected false closures; w1+w2+w3 merged into one graph and one map, compared with slam_toolbox's map of the same runs |

After this module a reader can write the pose-graph cost and its Jacobians, set the edge information from data and check it
with NEES, say when loop closure will and will not work for a given drift and sensor range, choose a robust kernel and its
width, and read an occupancy-grid score without being fooled by half-cell effects.

![Method: scan matching, keyframes, closure candidates and verification feed a pose graph; its optimised poses draw the map. Inset: one edge and its error](figures/method_diagram.png)

## Prerequisites

- [12 · Perception](../m12_perception/README.md): rays cast with `mj_multiRay` against geoms in one geom group, and the
  log-odds and variance bookkeeping of a grid map. The MuJoCo lidar here follows the same pattern.
- [04 · Kinematics](../m04_kinematics/README.md): `Leg.ik_closed_form` moves the legs in the videos (cosmetic only).
- [00 · Mathematical foundations](../m00_math/README.md): rotations, Gauss-Newton, robust weights.
- Module 11 (estimation) is not finished. Here the front end is the scan matcher of
  `src/go2_nav_sim/scripts/registration.py`, the same code the stack's `lidar_odom.py` runs.
- Probability: Gaussian likelihood, Bayes' rule for a binary variable, the $\chi^2$ distribution with 3 degrees of freedom.
- Tutorial: [chapter 10](../../docs/10-mapping-and-navigation.md) scores runs w1 to w3, whose bags this module reads, and
  runs slam_toolbox and AMCL on the Gazebo stack; this module rebuilds the SLAM side from first principles.

## Theory

Notation. A planar pose is $x = (t_x, t_y, \theta)$, with homogeneous matrix
$X = \begin{bmatrix} R(\theta) & t \\ 0 & 1\end{bmatrix}$. $X_i$ maps points from robot frame $i$ into the map frame. Edge
$(i, j)$ carries a measurement $z_{ij}$, matrix $Z_{ij}$, of the pose of $j$ seen from $i$, with a 3 x 3 information matrix
$\Omega_{ij}$ (the inverse covariance). Map cells are $c = 0.05$ m squares. Angles are wrapped to $[-\pi, \pi)$.

### The picture to hold on to

Think of every keyframe as a bead and every measurement as a spring between two beads. Its rest length is what the sensor
measured, and its stiffness is how much we trust the measurement. Scan-matching odometry is a chain of springs from one bead to
the next. On its own, the chain bends a little at every joint and the far end wanders. A loop closure is one extra spring from
the last bead back to a bead the robot saw long ago. When you let go, the chain settles so that all springs together are
stretched as little as possible: the far end comes back and the bend spreads over the whole chain. Solving the pose graph means
finding that settled shape. A robust kernel is a spring that goes slack when it is pulled too far, so one wrongly attached
spring cannot drag the chain out of shape. The map is then drawn from the settled beads.

### Fundamental level

#### Poses in the plane

Composing two poses multiplies their matrices. Written out for the vectors:

$$
x_i \oplus z = \begin{bmatrix} t_{x,i} + \cos\theta_i\, z_x - \sin\theta_i\, z_y \\ t_{y,i} + \sin\theta_i\, z_x + \cos\theta_i\, z_y \\ \theta_i + z_\theta \end{bmatrix}.
$$

The relative pose of $j$ seen from $i$ is $X_i^{-1}X_j$. The inverse of $X_i$ is
$\begin{bmatrix} R_i^\top & -R_i^\top t_i \\ 0 & 1\end{bmatrix}$, so

$$
x_i \ominus x_j \equiv \mathrm{t2v}(X_i^{-1}X_j) = \begin{bmatrix} R_i^\top (t_j - t_i) \\ \theta_j - \theta_i \end{bmatrix}.
$$

These are `slam.compose` and `slam.between`. On 200 random pose pairs, $x_i \oplus (x_i \ominus x_j) = x_j$ holds to 8.9e-16
(`se2_roundtrip_max`).

#### Scan matching: where a scan fits

A keyframe scan becomes a reference map. Each point gets a normal $n$ from a PCA over its 8 neighbours, so walls become short
line pieces. A new scan with points $p_k$ (robot frame) at pose guess $x$ (in the keyframe's frame) puts each point at
$q_k = R(\theta)p_k + t$. Its residual is the distance to the nearest map point $m_k$ measured along that point's normal:

$$
r_k(x) = n_k^\top\left(R(\theta)\,p_k + t - m_k\right).
$$

Point-to-line, not point-to-point, matters. A point that slides along a wall has zero residual, as it should, because the two
scans did not sample the wall at the same spots. The derivative with respect to $t$ is $n_k^\top$. For $\theta$, use
$\frac{d}{d\theta}R(\theta) p_k = R(\theta + \tfrac{\pi}{2})p_k = (-(q_{k,y} - t_y),\ q_{k,x} - t_x)^\top \equiv q_k^\perp$:

$$
J_k = \begin{bmatrix} n_{k,x} & n_{k,y} & n_k^\top q_k^\perp \end{bmatrix}.
$$

Gauss-Newton minimises $\frac12\sum_k w_k r_k^2$. With $w_k$ held fixed for one step, setting the gradient of the linearised cost
to zero gives

$$
\Big(\sum_k w_k J_k^\top J_k\Big)\,\Delta x = -\sum_k w_k J_k^\top r_k .
$$

The weight $w_k = c_k\,\big(\sigma^2/(\sigma^2 + r_k^2)\big)^2$ is Geman-McClure with $\sigma = 0.12$ m. It is multiplied by a
line-quality factor $c_k$, so points on clutter count less than points on walls. Association is nearest neighbour inside a
gate that shrinks from 0.8 m to 0.25 m over the iterations. This is `registration.register`. It is reused, not rewritten.

Because association is nearest neighbour, the matcher only converges from a guess that is already close. I measured that region
(the basin of attraction, figure below). I registered 20 keyframe pairs of w2 from guesses displaced from the truth and counted
a success when the result came within 2 cm and 0.5°. In translation it converged in 100 % of trials up to 0.3 m, 97 % at 0.5 m,
79 % at 0.7 m, 27 % at 1.0 m and 3 % at 1.5 m. In yaw it converged in 100 % at 5° and 10°, 27.5 % at 20°, 5 % at 30° and 0 %
from 45° on (`basin`). Remember these numbers. They decide below whether a loop closure can be found at all.

![Basin of attraction of the scan matcher on w2: success rate against the initial translation and yaw error](figures/basin.png)

#### Keyframes and how drift grows

Matching every scan to the previous one adds every scan's error. Matching every scan to the last keyframe, and making a new
keyframe only after 0.25 m or 10°, adds one error per keyframe instead. Suppose each keyframe step of length $\ell$ adds an
independent heading error of standard deviation $\sigma_\theta$. After $k$ steps the heading error has variance
$k\sigma_\theta^2$. On a straight path the lateral error after $N$ steps is
$\sum_{k=1}^{N} \ell\,\delta\theta_{(k)}$, where $\delta\theta_{(k)}$ is the accumulated heading error at step $k$. Its
variance is

$$
\mathrm{Var}(y_N) = \ell^2\sigma_\theta^2 \sum_{k=1}^{N} k^2\ \approx\ \frac{\ell^2\sigma_\theta^2 N^3}{3}
\quad\Rightarrow\quad \sigma_{y,N} \approx \ell\,\sigma_\theta\,\frac{N^{3/2}}{\sqrt 3}.
$$

The heading error therefore makes drift grow as $N^{3/2}$, faster than the $\sqrt N$ of the translation noise itself. This is
why yaw is the quantity to protect in odometry. Worked numbers for the MuJoCo loop at 4 m range: the scan-match Hessian
predicts a median $\sigma_\theta$ = 0.031° = 5.4e-4 rad per keyframe (`odom_pred_sd_loop4_median_xy_mm_yaw_deg`). With
$\ell$ = 0.25 m and $N$ = 154 keyframes this gives
$\sigma_y \approx 0.25 \cdot 5.4\times10^{-4} \cdot 154^{1.5}/\sqrt3$ = 0.15 m. The measured end error without loop closure was
0.129 m (`loop_r4_nolc.end_err_m`). The route is a loop rather than a straight line, so the formula gives the order of
magnitude only.

#### Occupancy grid: a log-odds counter per cell

Each cell $m$ is occupied or free. Given measurements $z_{1:t}$ at known poses, Bayes' rule for a binary variable, applied
once for "occupied" and once for "free", gives the ratio

$$
\frac{p(m\mid z_{1:t})}{1-p(m\mid z_{1:t})} = \frac{p(m\mid z_t)}{1-p(m\mid z_t)}\cdot\frac{1-p(m)}{p(m)}\cdot\frac{p(m\mid z_{1:t-1})}{1-p(m\mid z_{1:t-1})},
$$

under the assumption that a measurement depends on this cell only (the cells are treated as independent). Taking logs with a
prior of 0.5 turns this into a sum, $L_t = L_{t-1} + \ell(z_t)$ with $L = \log\frac{p}{1-p}$. The inverse sensor model
$\ell(z_t)$ is $l_\mathrm{occ}$ = 0.85 ($p$ = 0.70) for the cell a ray ends in, $l_\mathrm{free}$ = −0.4 ($p$ = 0.40) for cells
the ray crossed, and 0 elsewhere. $L$ is clamped to ±5 so a cell can still change its mind. A cell is called occupied above
$L$ = 0.62 (the log-odds of 0.65, `arena.yaml`), which takes one hit, and free below −1.10 (0.25), which takes three misses.

Where exactly does a hit go? A lidar return lies on the obstacle's surface. In this arena every wall surface lies on a cell
boundary, so with range noise $n \sim \mathcal N(0, \sigma^2)$ half the returns land in the last free cell in front of the
wall. That cell then collects hits from some rays and misses from others and ends up occupied or not more or less at random,
so the walls come out two cells thick in places. If the hit is moved $c/2$ further along its ray, it lands in the first wall
cell whenever $|n| < c/2$:

$$
P(\text{hit in the first wall cell}) = P(|n| < c/2) = \mathrm{erf}\!\left(\frac{c}{2\sqrt2\,\sigma}\right) = \mathrm{erf}(1.77) = 0.987
\quad (c = 5\text{ cm},\ \sigma = 1\text{ cm}).
$$

Measured on w2 with the true poses, IoU against the visible walls of `arena.pgm` was 0.460 without the push, 0.790 with 2.5 cm
and 0.603 with a full 5 cm. The full push puts the hits two cells deep (`map_true_pose_push*mm_w2`). Precision within one cell
was 1.0 in all three, so every one of these errors is a single cell. I did not expect a one-line change to move IoU by 0.33.

![True poses, run w2, the box at (1, 0): hits binned as measured (left), moved half a cell into the wall (middle), moved a full cell (right)](figures/hit_push.png)

#### Measuring the result: ATE and IoU

The SLAM map frame is fixed only up to the first pose (the gauge). Absolute trajectory error (ATE, Sturm et al. 2012) is
therefore taken after the rigid alignment that minimises $\sum_k\lVert R(\phi)\,a_k + s - b_k\rVert^2$. Centre both point sets,
$\tilde a_k = a_k - \bar a$, $\tilde b_k = b_k - \bar b$. The cost depends on $\phi$ only through
$-2\sum_k \tilde b_k^\top R(\phi)\tilde a_k = -2(C\cos\phi + S\sin\phi)$ with $C = \sum \tilde a_k\cdot\tilde b_k$ and
$S = \sum \tilde a_k\times\tilde b_k$. Setting the derivative to zero gives

$$
\phi^\star = \operatorname{atan2}\Big(\sum_k \tilde a_k\times\tilde b_k,\ \sum_k \tilde a_k\cdot\tilde b_k\Big),\qquad
s^\star = \bar b - R(\phi^\star)\,\bar a,\qquad
\mathrm{ATE} = \sqrt{\tfrac1N\textstyle\sum_k\lVert R(\phi^\star)a_k + s^\star - b_k\rVert^2}.
$$

This is the 2-D case of Umeyama (1991) without scale (`slam.align_se2`). I also report the unaligned value, with the first
keyframe anchored at its true pose, because alignment hides a constant heading error (see the 0.25° below).

The map is scored against the visible truth: the occupied cells of `arena.pgm` that touch the free region the robot can reach
(1360 cells). IoU is $|P\cap V|/|P\cup V|$, with $P$ the predicted occupied cells. It is a strict score: a wall that is right
but one cell thick in places loses IoU. That is why I also report precision and recall within one cell (8-neighbourhood).

#### Worked example on the bags

The three bags have 640, 636 and 913 scans and give 49, 49 and 55 keyframes (`n_scans_*`, `n_kf_*`). The prediction between
scans is constant velocity. I deliberately did not seed with `/odom`, because that EKF already contains a lidar odometry. The
scan-to-keyframe odometry reached an ATE of 6.0, 6.0 and 6.6 mm against `/odom_gt`. The stack's EKF `/odom` over the same
keyframes reached 11.7, 10.3 and 14.9 mm (`odo_ate_*_m`, `ekf_ate_*_m`).

![Run w2 in the arena frame, and the start-anchored position error of all three runs](figures/bag_odometry.png)

A surprise of 0.25°. The unaligned ATE first came out at 3.2, 2.5 and 2.6 cm, four times the aligned one. The alignment
rotated every run the same way, by +0.34°, +0.22° and +0.25° (`align_deg_nobincorr_*`). A constant rotation of the whole
trajectory means a constant yaw offset between the scan and the robot. `/scan` is made by pointcloud_to_laserscan, which
puts each 3-D point into an angular bin of 0.4°. If it bins by truncation, every scan is rotated by half a bin, 0.2°. I did not
read its source to confirm this. When I added half an increment to `angle_min`, the unaligned ATE dropped to 1.4, 0.85 and
1.0 cm and the rotation to 0.16°, 0.02° and 0.10° (`odo_ate_unaligned_*_m`, `align_deg_*`). The correction stays in, as the
constant `validate.BIN_HALF`. A real robot has the same kind of offset in its lidar mounting yaw, and it is calibrated the
same way.

#### Expert notes, fundamental level

- The bag lidar is a 16-ring 3-D sensor flattened to a 2-D scan through a height band. 3.2 % of the scan points land more than
  15 cm from any obstacle at the true pose, and in 484 of 2189 scans more than 5 % do (`bag_free_space_points`). Their ranges
  are 2.4 to 4.3 m (10th to 90th percentile), median 3.9 m, which is what floor returns entering the band look like when the
  trunk tilts. `config/scan.yaml` explains the margin: with `base_tf:=champ` the band is not tilt-compensated, and
  $0.09\ \mathrm{m}/3.9\ \mathrm{m}$ corresponds to 1.3° of tilt. I did not check which `base_tf` the bags were recorded with.
  The occupancy grid removes these points, because free-space updates from the many rays that cross them outvote the single
  hit. The scan matcher sees them as clutter, and the robust weight has to handle them. The MuJoCo lidar has 0 % of such points.
- Nothing here corrects motion during the 0.1 s sweep (deskewing). At 0.25 m/s the robot moves 2.5 cm during one scan.
- The front end is the module's weakest link. Every later level only redistributes the errors it makes.

### Intermediate level

#### From probability to least squares

Let the keyframe poses be $x = (x_1,\dots,x_N)$, and let each edge be a measurement with Gaussian noise,
$z_{ij} = h(x_i, x_j) \oplus \nu$ with $\nu\sim\mathcal N(0, \Omega_{ij}^{-1})$. The maximum a posteriori estimate with a flat
prior maximises $\prod_{(i,j)}\exp(-\frac12 e_{ij}^\top\Omega_{ij}e_{ij})$. Taking $-\log$ turns this into a sum of squares:

$$
x^\star = \arg\min_x F(x),\qquad F(x) = \frac12\sum_{(i,j)} e_{ij}(x_i, x_j)^\top\,\Omega_{ij}\,e_{ij}(x_i, x_j).
$$

This is the pose graph of Lu and Milios (1997), in the form of the tutorial by Grisetti et al. (2010).

#### The edge error and its Jacobians

The error is the pose that is left over when the measured relative pose is removed from the estimated one:

$$
e_{ij} = \mathrm{t2v}\big(Z_{ij}^{-1}X_i^{-1}X_j\big) = \begin{bmatrix} R_z^\top\big(R_i^\top(t_j - t_i) - t_z\big) \\ \theta_j - \theta_i - \theta_z \end{bmatrix}.
$$

It is zero when the estimate agrees with the measurement. Differentiating term by term:

$$
A_{ij} = \frac{\partial e_{ij}}{\partial x_i} = \begin{bmatrix} -R_z^\top R_i^\top & R_z^\top \dfrac{\partial R_i^\top}{\partial\theta_i}(t_j - t_i) \\ 0\ \ 0 & -1\end{bmatrix},\qquad
B_{ij} = \frac{\partial e_{ij}}{\partial x_j} = \begin{bmatrix} R_z^\top R_i^\top & 0 \\ 0\ \ 0 & 1\end{bmatrix},
$$

with $\frac{\partial R_i^\top}{\partial\theta_i}(t_j - t_i) = \big(-\sin\theta_i\,\Delta x + \cos\theta_i\,\Delta y,\ -\cos\theta_i\,\Delta x - \sin\theta_i\,\Delta y\big)$.
The third column of $A_{ij}$ is the lever arm: turning node $i$ swings node $j$ around it, more so the farther away $j$ is. On
50 random edges these Jacobians agree with central differences to a relative 7.5e-10 (`edge_jac_fd_rel_max`). The loop
version (`slam.edge_error`) and the vectorised version (`PoseGraph._errors`) agree in `test_slam.py`.

#### Gauss-Newton, the normal equations and their sparsity

Linearise every error around the current estimate, $e_{ij}(x\boxplus\Delta x)\approx e_{ij} + A_{ij}\Delta x_i + B_{ij}\Delta x_j$,
and set the gradient of the quadratic model to zero:

$$
H\,\Delta x = -b,\qquad
H = \sum_{(i,j)} J_{ij}^\top\Omega_{ij}J_{ij},\quad b = \sum_{(i,j)} J_{ij}^\top\Omega_{ij}e_{ij},\quad
J_{ij} = [\,0\ \cdots\ A_{ij}\ \cdots\ B_{ij}\ \cdots\ 0\,].
$$

Each edge touches four 3 x 3 blocks of $H$: $(i,i)$, $(i,j)$, $(j,i)$, $(j,j)$. The graph of the 4 m loop has 154 nodes and 246
edges, and $H$ has 646 non-zero blocks out of 23 716 (`hessian_nonzero_blocks`). So it is stored sparse and solved with a
sparse LU. The odometry chain is the band and the loop closures are the off-diagonal corners (figure below). $F$ does not change
if every pose is moved by the same rigid motion, so $H$ has three zero eigenvalues (the gauge). A prior of weight $10^9$ on node
0 fixes them. After the step, $x \leftarrow x + \Delta x$ and the angles are wrapped. `PoseGraph.optimize` implements all of
this.

![Gauss-Newton cost per iteration on the 4 m loop graph, started from dead reckoning; sparsity of H](figures/gn_sparsity.png)

From dead reckoning the cost fell from 2.9e5 to 44.38 in one step, then to 44.167 at the third, and the fourth step changed
nothing (`gn_cost_hist`). It converges this fast because the heading errors are small, a few tenths of a degree, so the
residuals are nearly linear in the poses. SciPy's MINPACK Levenberg-Marquardt, with its own finite-difference Jacobian, reached
the same cost (44.16742) after 2773 evaluations (`scipy_cost`, `scipy_nfev`). The poses agree to 5.8e-9 (`gn_vs_scipy_max`).
In the recorded run Gauss-Newton took 12.7 ms and SciPy 2.07 s, a ratio of 163 in the same process (`gn_batch_time_s`,
`scipy_time_s`, `scipy_over_gn_time`). The machine was shared: the one-minute load average was 74 when the run started and 20
when it ended (`load_avg_1min_start`, `load_avg_1min_end`), so quote the ratio, not the times. Most of the ratio is the
Jacobian. 153 free poses give 459 unknowns, a forward-difference Jacobian costs 459 residual evaluations, and 2773 evaluations
are about six of them. Gauss-Newton writes $A_{ij}$ and $B_{ij}$ in closed form and solves a sparse system instead of a dense
459 x 459 one.

#### Where the information matrix comes from

$\Omega$ decides everything: how far each spring yields. I first used fixed standard deviations of 2 cm and 0.5° for odometry
and 3 cm and 1° for closures. On the bags the keyframe errors were in fact 0.23 times that in translation and 0.085 times in
yaw (`kf_rel_*_over_sigma`). Guesses like these are common, and they cost accuracy here (numbers below).

The better source is the scan match itself. Near its minimum, the match cost is
$\frac{1}{2\sigma_r^2}\sum_k w_k r_k^2 \approx \text{const} + \frac12\,\delta x^\top H_m\,\delta x$, with
$H_m = \sum_k w_k J_k^\top J_k/\sigma_r^2$. The likelihood $\exp(-\text{cost})$ is then a Gaussian in $\delta x$ with
covariance $H_m^{-1}$ (the Laplace approximation). So

$$
\Omega_{ij} = H_m = \frac{1}{\sigma_r^2}\sum_k w_k J_k^\top J_k,
$$

with $\sigma_r^2$ the match's own weighted residual variance (`slam.match_information`). This $\Omega$ is anisotropic, and that
matters. Along a wall seen alone the predicted standard deviation reached 17.4 mm, against a median of 1.8 mm, at 4 m range
(`odom_pred_sd_loop4_*`). The solver then lets a loop closure move the pose along the wall, not across it.

Whether $\Omega$ is right can be checked against the truth. If it is, the normalised error $\mathrm{NEES} = e^\top\Omega e$ of
each edge against the true relative pose is $\chi^2_3$ distributed, with mean 3. On the MuJoCo loop the mean was 3.33 for
odometry edges and 3.87 for closure edges (`nees_odom_loop4`, `nees_loop_loop4`; histogram below). On the bags it was 42.0
(`nees_odom_bags`): the keyframe errors were 3.37 mm, 5.63 mm and 0.042° rms, against predicted standard deviations of 0.93 mm,
1.01 mm and 0.015° (`kf_rel_err_rms_xy_mm_yaw_deg`, `kf_pred_sd_median_xy_mm_yaw_deg`). That miss is discussed under Failure
analysis. The cost at the optimum, $2F/(3m - 3(n-1))$ = 0.317 per degree of freedom (`chi2_per_dof`), is below 1 even though
the edges are consistent with the truth. My reading (an inference, not checked): consecutive edges share a keyframe scan, so
their errors are correlated, and the graph contains less independent information than its edge count suggests.

![NEES per edge against the true relative pose, MuJoCo loop at 4 m, with the chi-square density for 3 degrees of freedom](figures/nees.png)

#### Loop closure detection

After every keyframe $i$ the front end looks for an old keyframe $j$ to close on. Three gates apply:

1. Candidates are keyframes whose current estimate lies within 2.5 m, and which are at least 40 keyframes (about 10 m of path)
   older, or come from another session. Without the age gate every keyframe "closes" on the one 2 m behind it. That is a
   short-baseline edge, not a revisit. In an exploratory run with a separation of 8 keyframes I got 254 such edges on the 15 m loop before I noticed.
2. Each candidate is registered with the relative pose from the current estimate as the initial guess. Gate 1 only works if the
   drift is inside the basin measured above (about 0.5 m and 10°).
3. A match is accepted if at least 60 % of the points were associated and the point-to-line rms is below 5 cm.

Every accepted closure becomes an edge, and the graph is re-optimised right away (`slam.run`), so the next candidate search uses
corrected poses.

#### Worked example: the first closure of the 4 m loop

The first closure links keyframe 122 ($t$ = 63.7 s, the robot coming south along the west wall) to keyframe 0 at the start,
2.4 m away (`worked_edge`). The scan match measured $z$ = (−0.7819 m, 2.2595 m, −1.4947 rad); the true relative pose is
(−0.7813, 2.2554, −1.4940). Its Hessian information predicts standard deviations of 1.3 mm, 1.7 mm and 0.047°.

| | $x_j$ (m, m, rad) | $e_{ij}$ | $s = e^\top\Omega e$ |
|---|---|---|---|
| dead reckoning | (−5.1015, −1.2052, −1.5764) | (9.9 mm, −101.3 mm, −0.282°) | 3798 |
| after Gauss-Newton | (−4.9995, −1.1945, −1.5718) | (−0.87 mm, 0.69 mm, −0.017°) | 0.99 |

Before optimisation this one spring is stretched by 10 cm across the robot's path, $s$ = 3798, which is $\sqrt{3798}$ = 62
standard deviations. Afterwards $s$ = 0.99, an ordinary value for $\chi^2_3$. The third column of $A_{ij}$ at dead reckoning is
(−0.709, 2.302, −1). The 2.30 is the lever arm: 1 mrad of yaw at node 0 moves the predicted position of node 122 by 2.3 mm.
The true $x_j$ has yaw 4.712 rad and the estimate −1.572 rad. These are the same angle, 2π apart, which is why every angle
difference in the code goes through `wrap`.

#### ATE and map with and without loop closure

| MuJoCo loop (40.1 m, 80.3 s, 154 to 156 keyframes) | ATE, no closure | ATE, with closure | closures (wrong) | end error, no closure → with | map IoU, no closure → with |
|---|---|---|---|---|---|
| lidar range 15 m | 2.33 cm | 0.71 cm | 92 (0) | 6.4 → 0.47 cm | 0.477 → 0.720 |
| lidar range 4 m | 5.21 cm | 1.38 cm | 93 (0) | 12.9 → 0.13 cm | 0.399 → 0.669 |

Source: `loop_r15_*`, `loop_r4_*`. Route length and duration from
`.venv-modules/bin/python -c "import sys; sys.path.insert(0,'modules/m13_slam'); import world, numpy as np; t,P=world.route(); print(t[-1], np.hypot(*np.diff(P[:,:2],axis=0).T).sum())"`.

![The closed MuJoCo loop at 4 m and 15 m lidar range: truth, no loop closure, with loop closure and its closure edges. Inset: where the open-loop path ends](figures/loop_trajectories.png)

![Occupied cells at 4 m range, from the poses without closure, with closure, and the true poses](figures/loop_maps.png)

With fixed sigmas instead of the Hessian, the 4 m loop reached 2.54 cm and IoU 0.593 (`loop_r4_lc_fixedinfo`), against 1.38 cm
and 0.669. At 15 m the fixed sigmas did better, 0.42 cm against 0.71 cm (`inject_fixed.l2.0`, `inject.l2.0`). The Hessian is
not better everywhere: there, every scan constrains all three directions well, and how much each edge counts matters less than
the shape of $\Omega$ does along a wall.

Shortening the lidar shows where the method stops working (figure below; `loop_r*`). From 15 m down to 5 m the closures stay
correct and cut the ATE by a factor of 2.5 to 3.3. At 4 m the odometry gets worse along the walls, and closures still fix it. At 3 m the
front end drifts 1.65 m, and 14 of the 94 accepted closures are wrong by up to 1.15 m.

![ATE against lidar range, with and without closure; wrong closures per run](figures/range_sweep.png)

#### Expert notes, intermediate level

- All closures happen in one region, where the route comes back past A. Those 93 edges constrain the start and end of the
  chain relative to each other, but not its shape along the far side. The end error fell from 12.9 cm to 0.13 cm while the ATE
  fell only to 1.38 cm, and that remainder sits on the north side of the loop. More revisits spread through the route would fix
  it, and one loop cannot.
- Gauss-Newton converged in one step here because the heading errors of dead reckoning were small (0.28° on the worked
  edge). With drift of tens of degrees the
  linearisation is poor and a damped step (Levenberg-Marquardt) or a better initial guess is needed. I did not test that regime.
- The gauge prior of weight $10^9$ is 500 times the largest information entry of the worked edge, about $2\times10^6$
  (`worked_edge.Omega`). Node 0 did not move: its pose in `worked_edge` is identical before and after optimisation. A prior
  that is too weak lets the whole map drift during re-optimisation.

### Advanced level

#### Robust kernels by iteratively reweighted least squares

A wrong closure is an edge whose $e^\top\Omega e = s$ can never become small. Least squares charges $s/2$, so one such edge with
$s$ = 10 000 costs as much as 10 000 right edges each at $s$ = 1. Cost and pull are different things, though. The pull of an
edge on the poses is the gradient of its cost. Write the error in standard deviations, $u = \sqrt s = \lVert L^\top e\rVert$
with $\Omega = LL^\top$, and the cost of one edge is $\frac12 u^2$:

$$
\frac{\partial}{\partial x}\,\tfrac12 s = J^\top\Omega e = (L^\top J)^\top (L^\top e),\qquad
\Big\lVert \frac{\partial\,\tfrac12 u^2}{\partial u}\Big\rVert = u .
$$

The pull grows with $u$, not with $s$. The edge at $s$ = 10 000 has $u$ = 100, so it pulls as hard as 100 right edges at
$u$ = 1 lined up in one direction. Least squares lets the force of an edge grow without limit as its error grows. A robust
kernel replaces $\frac12 s$ by $\frac12\rho(s)$, a function that grows more slowly. With $u = \sqrt s$:

$$
\rho_\mathrm{Huber}(s) = \begin{cases} s & u\le k \\ 2ku - k^2 & u > k\end{cases},\qquad
\rho_\mathrm{Cauchy}(s) = k^2\log\!\Big(1 + \frac{s}{k^2}\Big).
$$

Minimising $\frac12\sum\rho(s_{ij})$ is a weighted least-squares problem in disguise. The gradient is
$\sum\frac12\rho'(s_{ij})\,\partial s_{ij}/\partial x = \sum \rho'(s_{ij})\,J_{ij}^\top\Omega_{ij}e_{ij}$. That is the
gradient of ordinary least squares with $\Omega_{ij}$ replaced by $w_{ij}\Omega_{ij}$ and

$$
w_{ij} = \rho'(s_{ij}):\qquad w_\mathrm{Huber} = \min\Big(1, \frac{k}{u}\Big),\qquad w_\mathrm{Cauchy} = \frac{1}{1 + s/k^2}.
$$

Iteratively reweighted least squares recomputes $w$ at the current estimate, takes one Gauss-Newton step with $w\Omega$, and
repeats (`PoseGraph._rho`, `optimize(kernel=...)`). The kernel is applied to closure edges only, because the odometry chain is
what keeps the graph connected. The width comes from the $\chi^2_3$ distribution: 95 % of right edges have $s < 7.81$, so
$k = \sqrt{7.81} = 2.79$. A right edge at $s$ = 3 keeps Cauchy weight 0.72. One at $s = k^2$ keeps 0.5. A wrong one at
$s$ = 100 drops to 0.072 (Huber 0.28), and at the $s$ = 3798 of the worked example to 0.002. Huber's weight only falls as
$1/u$, so a large error still pulls with constant force $k$. Cauchy's falls as $1/u^2$, so its pull decays (Zhang 1997 gives
both; Huber 1964 for the original).

![Left: kernels and their IRLS weights. Middle: ATE against the number of injected false closures, Hessian and fixed information. Right: at 3 m range the front end produces wrong closures by itself](figures/robust.png)

Injected false closures (middle panel; `inject`, `inject_fixed`). I added 5 to 80 closures between keyframes that are truly
within 5 m of each other. Each measurement was off by 0.3 to 1.5 m and up to 15°, and each was given the information matrix of
a randomly drawn true closure, because a false match looks as confident as a right one. Then I solved in batch from dead
reckoning, 3 seeds each. With 20 false closures next to the 92 true ones, least squares reached 54.0 cm ATE and Huber 2.23 cm.
Cauchy reached 0.718 cm, equal to its 0.717 cm without outliers. At 80 false closures Cauchy still held 0.714 cm.

The fixed sigmas changed this picture. With them, Cauchy at 20 false closures reached 2.48 cm and Huber 24.4 cm. A
fixed $\sigma$ of 3 cm makes a 30 cm error only 10 sigmas, while the Hessian $\Omega$ makes it about 200. The kernel can only
reject what $\Omega$ says is impossible. This was my first full run, and it failed the injected criterion. Changing the
information source, not the kernel or its threshold, is what fixed it.

#### Multi-session mapping

Runs w1, w2 and w3 start from the same spawn point A. A robot put back on its charging dock is the physical picture: it knows
roughly where it is, and it has to find out exactly where by recognising what it sees. In this module the three runs share one
graph. A new session starts a new chain whose first keyframe is placed at a guess, the dock, which is the start of the first
session. The chain is tied to the graph only by the closures its first keyframe finds. If it finds none, the graph would fall
apart into two pieces with an unfixed gauge each, and `slam.run` raises an error instead of solving. All later keyframes
search the older sessions for candidates with no age gate.

How good is the guess? The recorded runs were spawned close to the same point. The dock (w1's true start) is 45.3 mm and 1.57°
from w2's true start, and 13.1 mm and 0.16° from w3's (`multi_dock_offset_m`, `multi_dock_offset_deg`). So the unperturbed
experiment says little: w3's guess with no correction at all is already inside a 2 cm criterion. The relocalisation check below therefore moves the guess on purpose.

Where does the corrected pose come from? The first keyframe $k$ of a session has no odometry edge. Its only edges are closures
to older keyframes $j$, each with a measurement $z_{jk}$ that the scan matcher found by starting from
$z^0_{jk} = \hat x_j \ominus g$, the relative pose implied by the guess $g$. If the match converges to the right minimum, the
graph places $k$ where those closures say:

$$
\hat x_k \approx \hat x_j \oplus z_{jk},\qquad
\hat x_k - x_k \approx (\hat x_j - x_j) + R(\theta_j)\,(z_{jk} - \bar z_{jk})\ \text{(translation, first order, heading error of }\hat x_j\text{ neglected)},
$$

with $\bar z_{jk}$ the true relative pose. The guess $g$ appears in neither term. It only decides whether the scan matcher lands
in the right basin. Two predictions follow. Inside the basin, the relocalisation error does not depend on how far off the guess
was. Outside it, the match either fails verification (no closure, the session is refused) or converges to a wrong minimum (a
wrong closure). The second is the dangerous one, because it merges a session at the wrong place without any error.

Perturbed dock (`multi_dock_sweep`). I moved the guess for w2 and w3 in the map frame and reran both sessions on top of the same
w1 graph. The "basin" set stays inside what the fundamental level measured (100 % convergence at 0.3 m and at 10°,
`basin_success_0p3m`, `basin_success_10deg`). The "beyond" set goes past it.

| Guess moved by | Runs | Runs where w2 and w3 both joined | Relocalisation error, max | Wrong closures |
|---|---|---|---|---|
| 0.3 m, directions 0°, 90°, 180°, 270° | 4 | 4 of 4 | 2.23 mm | 0 |
| ±10° yaw | 2 | 2 of 2 | 2.16 mm | 0 |
| 1.0 m, four directions | 4 | 1 of 4 (90°) | 2.37 mm | 0 |
| ±20° yaw | 2 | 1 of 2 (+20°) | 2.52 mm | 0 |
| ±30° yaw | 2 | 0 of 2 | | |
| 0.7 m and +20° yaw, four directions | 4 | 2 of 4 (0°, 90°) | 2.10 mm | 0 |

Inside the basin every run joined, and the first keyframes of w2 and w3 landed 1.7 to 2.2 mm from the truth, the same 2.0 and
1.8 mm as with the unperturbed dock (`multi_reloc_err_m`). The first prediction holds. Beyond the basin, the success rate falls
roughly as the matcher's own basin does (1.0 m: 27 % in `basin.trans_ok`, 1 of 4 here; 20°: 27.5 %, 1 of 2; 30°: 5 %, 0 of 2).
Every failure was a refused session (`multi_dock_failed_runs`), never a wrong merge: 0 wrong closures in the 10 runs that joined.
That was the result I had wanted to see and did not expect to be this clean. The verification gate (60 % of the points
associated, point-to-line rms below 5 cm) turned every bad start into "no closure" rather than a confident wrong one. I did not
find out why +20° joins and −20° does not. The scene around A is not symmetric, and the three nearest candidates differ, but I
did not trace it.

Merged map against slam_toolbox. The merged map scored IoU 0.695, against 0.791 with true poses (`multi_map`,
`multi_true_pose_map`). slam_toolbox's `/slam/map` of each single run scored 0.242 to 0.263 (`slam_toolbox_map`), and 0.280 to
0.289 after its best whole-cell shift (`slam_toolbox_best_shift`). Those two numbers are not like for like. This module's grid
moves every hit half a cell along its ray, which by itself raised the true-pose IoU of w2 from 0.460 to 0.790
(`map_true_pose_push0mm_w2`, `map_true_pose_push25mm_w2`). slam_toolbox's grid is scored on the same strict cell IoU with no
such correction. Drawn from the same graph without the push, the merged map scores 0.429 (`multi_map_push0`). That is the fair
counterpart, and it is still above slam_toolbox's best single run. The check `multi_iou_push0_ge_slam_toolbox` uses it. The
one-cell-tolerance scores do not reward the push, and they show the difference that remains: precision within one cell is 1.000
for the merged map with and without the push, against 0.792 to 0.859 for slam_toolbox. So 14 to 21 % of slam_toolbox's occupied
cells are more than one cell from any wall. Recall within one cell is 0.956 (0.926 without the push) against 0.834 to 0.892.
I did not find out where slam_toolbox's off-wall cells come from. Two more differences remain: the merged map has three runs of
data and slam_toolbox's one, and slam_toolbox ran in one configuration of the stack, passively in its own frame
(`config/slam.yaml`). None of this is a statement about slam_toolbox in general.

![slam_toolbox's map of w2 and this module's merged map, around the tall box, without and with the half-cell hit push. Green: occupied and right; red: occupied where the truth is free; grey: visible wall not mapped](figures/vs_slam_toolbox.png)

#### Expert notes, advanced level

- Robust kernels assume most closures are right and the start is good. Graduated non-convexity (Yang et al. 2020) starts from
  a convex cost and makes it non-convex step by step, so it depends less on the start. Switchable constraints (Sünderhauf and
  Protzel 2012) and dynamic covariance scaling (Agarwal et al. 2013) make the decision per edge in other ways. Pairwise
  consistency (Mangelson et al. 2018) checks closures against each other before they enter the graph. None of these is
  implemented here.
- Multi-session relocalisation here uses a dock guess, and it works only as far as the scan matcher's basin reaches: about
  0.3 m and 10° for certain, 1.0 m or 20° in some directions only (`multi_dock_sweep`). A robot that was carried, or whose dock
  moved, needs a global search for its first keyframe: a correlative matcher over a pose grid (Olson 2009), or a place
  descriptor. That is the same missing piece as in the odometry-only failure below.
- Keep the guard that refuses a session with no closure. Without it, a failed relocalisation leaves the new chain floating
  with no gauge, and the solver either fails on a singular $H$ or, with a weak prior somewhere, puts the session wherever the
  prior says. In the sweep the refusal was the only failure mode, which is the safe one: the robot knows it is lost.
- A merged map is only as good as the agreement between sessions. 1 cm of disagreement is enough to make walls two cells thick.

## Implementation

| File and function | What it implements |
|---|---|
| `slam.compose`, `between`, `v2t`, `t2v` | SE(2) composition and relative pose |
| `slam.edge_error`, `PoseGraph._errors` | $e_{ij}$, $A_{ij}$, $B_{ij}$ (one edge; all edges vectorised) |
| `PoseGraph.optimize` | sparse normal equations, gauge prior, Gauss-Newton, IRLS weights for `kernel='huber'` or `'cauchy'` on closure edges |
| `PoseGraph._rho`, `cost`, `hessian` | kernel cost and weight; total cost; dense $H$ for the sparsity figure |
| `slam.match_information` | $\Omega = \sum w J^\top J/\sigma_r^2$ of a converged scan match |
| `Slam.add_scan`, `_keyframe` | scan-to-keyframe odometry (calls `registration.register`), keyframes, odometry edges |
| `Slam.detect_loops`, `new_session` | candidate gating, verification, sessions sharing one graph |
| `slam.run` | the online pipeline: keyframe, closures, re-optimise; the estimate history for the video |
| `slam.occupancy_grid`, `classify` | log-odds update with the half-cell hit push; thresholds of `arena.yaml` |
| `slam.align_se2`, `ate`, `visible_truth`, `map_scores` | metrics |
| `world.arena_model`, `route`, `lidar`, `leg_odometry`, `Gait` | the arena in MuJoCo from `make_arena.py`, the closed route, `mj_multiRay` lidar with 1 cm noise, the odometry noise model, the trot for the video |
| `extract_bags.py` | bags to `data/w*.npz` (runs under the ROS Python) |
| `validate.py`, `figures.py` | the experiments, `results.json`; figures and videos |

Design choices and their reasons:

- Keyframes every 0.25 m or 10°. This is well inside the basin (100 % convergence up to 0.3 m and 10°), so even a poor
  prediction converges.
- The front end lives in its own odometry frame and the graph in the map frame. Only relative motions $z$ pass between them.
  This is why a re-optimisation never makes the front end jump.
- The MuJoCo robot is posed kinematically, not simulated. This module is about mapping. The bags carry the real walking
  effects (tilt, floor returns, timing). The rays see only geom group 1, the arena, never the robot.
- MuJoCo and SciPy are used as checks only: `mj_multiRay` simulates the sensor, and `least_squares` checks the solver. The
  solver, the information, the kernels, the grid and the metrics are written here.

### Tips and pitfalls

- Wrap every angle difference, and compare angles only after wrapping. The worked example has a true yaw of 4.712 rad and an
  estimate of −1.572 rad for the same heading.
- The third column of $A_{ij}$ is the one people get wrong. Check it with central differences before anything else (the
  first test in `test_slam.py`). A wrong lever arm still converges, to a slightly wrong answer.
- When $\Omega$ is a full matrix, whiten with its Cholesky factor, $r = L^\top e$ with $\Omega = LL^\top$, not with
  $\sqrt{\mathrm{diag}\,\Omega}$. My first SciPy check used the diagonal and disagreed with my solver by 4.8 mm. I looked for
  the bug in my solver first. It was in the check.
- A fresh `MjData` has no geom poses. Every ray missed (range `inf`) until I called `mj_forward`. `world.arena_model` now does it.
- Calibrate before you blame the back end. A constant 0.25° scan rotation shows up as a rotated trajectory and a larger
  unaligned ATE, not as noise.
- Read NEES before tuning a kernel. A mean near 3 means $\Omega$ is usable for gating. A mean of 42 means a "3 sigma" gate is
  really less than 1 sigma.
- What healthy looks like. The cost falls by orders of magnitude in the first Gauss-Newton step and then stays flat. Closure
  edges in the trajectory figure are short and parallel. Walls in the map are one cell thick.
- What broken looks like. The cost goes up or oscillates (look for a Jacobian sign or a missing wrap). Closure edges cross the
  map at odd angles (wrong closures). Walls are doubled side by side (pose error, or hits not pushed into the wall). The whole
  map is rotated (sensor yaw).
- Debugging order: one edge (finite differences), a ring of 40 synthetic nodes (`test_slam.ring_graph`), one real sequence
  without closures, then closures, then kernels.
- Before you trust a relocalisation result, measure how far the guess was from the truth. My first multi-session check
  passed at 2.0 mm, but the dock guess was only 13 mm off for w3, so the check could not have failed. Move the guess on
  purpose, past the scan matcher's basin, and count both outcomes: refused sessions and wrong merges.
- Compare maps from different systems only after drawing them the same way. The half-cell hit push alone moved IoU from
  0.460 to 0.790 here. Precision and recall within one cell are much less sensitive to such binning choices, so quote them
  next to the strict IoU.

## Experiment

```bash
# once, under ROS (bags -> data/w*.npz, includes the last /slam/map)
bash -c 'source /opt/ros/humble/setup.bash && cd modules/m13_slam && /usr/bin/python3 extract_bags.py w1 w2 w3'
# all levels, figures and videos (372 s wall time; load average 74 at the start, 20 at the end, on this shared machine)
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python modules/m13_slam/validate.py
.venv-modules/bin/python -m pytest -q modules/m13_slam
```

Inputs: bags w1, w2 and w3 (`/scan` 901 beams at 0.4°, range 0.4 to 15 m, header stamps; `/odom_gt` at 50 Hz, interpolated
to the scan stamps; `/odom`; `/slam/map`). The MuJoCo loop: `world.route()` at 0.5 m/s with a scan every 0.1 s, 900 beams,
1 cm Gaussian range noise with seed 0, leg odometry with a 3 % stride error, 0.3°/s heading drift and seed 1. Ranges are cut
to 15, 8, 6, 5, 4 and 3 m. Basin: seed 2, 20 keyframe pairs, 5 random directions per translation offset, ± for yaw.
Injected closures: seeds 3 + 100 s + count, 3 seeds per count. Everything is deterministic: two full runs gave identical values for
every check.

Measured: ATE (aligned and start-anchored), end error, closures accepted and wrong (wrong = more than 10 cm or 2° from the true
relative pose), NEES, solver cost and agreement, map IoU, and precision and recall within one cell against `arena.pgm`.

## Validation

Thresholds were written in `validate.ACCEPT` before the first full run. Three NEES rows were added after that run, when the edge
information changed from fixed sigmas to the scan-match Hessian. Their range (1.5 to 6, a factor of 2 around the ideal 3) was
set before they were first computed. Three more rows were changed after the recorded run had been examined again. The
relocalisation check from the unperturbed dock (`multi_reloc_err_max_m`, 2.0 mm, < 2 cm) was replaced by the two perturbed-dock
rows, because the dock is only 45 mm and 13 mm from the true session starts. The slam_toolbox row now compares this module's map
drawn without the half-cell hit push, because slam_toolbox's grid gets no such correction (the old row,
`multi_iou_ge_slam_toolbox`, is still in `results.json`). The perturbed-dock thresholds were set from the basin measured at the
fundamental level, but after a scratch run had shown 2.0 to 2.2 mm, so they are not blind.
`test_slam.py` asserts the same table and pins the six missed rows.

| Check | Measured | Acceptance | Source (`results.json`) |
|---|---|---|---|
| $x_i\oplus(x_i\ominus x_j) - x_j$, 200 random pairs, max abs | 8.9e-16 | < 1e-12 | `se2_roundtrip_max` |
| $A_{ij}$, $B_{ij}$ vs central differences, 50 edges, max relative | 7.5e-10 | < 1e-6 | `edge_jac_fd_rel_max` |
| scan-to-keyframe odometry ATE, w1 | 6.0 mm | < 2 cm | `odo_ate_w1_m` |
| same, w2 | 6.0 mm | < 2 cm | `odo_ate_w2_m` |
| same, w3 | 6.6 mm | < 2 cm | `odo_ate_w3_m` |
| runs where own odometry ATE ≤ EKF `/odom` ATE | 3 of 3 | 3 | `odo_ate_le_ekf_runs` |
| keyframe error rms / assumed fixed sigma, translation, 150 edges | 0.23 | < 1 | `kf_rel_trans_rms_over_sigma` |
| same, yaw | 0.085 | < 1 | `kf_rel_yaw_rms_over_sigma` |
| scan matcher converged from 0.3 m initial error | 100 % | ≥ 95 % | `basin_success_0p3m` |
| same from 10° | 100 % | ≥ 95 % | `basin_success_10deg` |
| map from true poses, w2, IoU | 0.790 | ≥ 0.75 | `map_true_pose_iou_w2` |
| same, precision within one cell | 1.000 | ≥ 0.98 | `map_true_pose_prec_tol1_w2` |
| own Gauss-Newton vs SciPy LM, 154-node graph, max pose difference | 5.8e-9 | < 1e-6 | `gn_vs_scipy_max` |
| Gauss-Newton iterations from dead reckoning | 4 | ≤ 10 | `gn_iters_batch` |
| cost per degree of freedom at the optimum | 0.317 | < 3 | `chi2_per_dof` |
| ATE with / without closure, 15 m | 0.31 | < 0.5 | `loop15_ate_ratio` |
| ATE with / without closure, 4 m | 0.27 | < 0.5 | `loop4_ate_ratio` |
| ATE with closure, 4 m | 1.38 cm | < 5 cm | `loop4_ate_m` |
| wrong closures accepted, 15 m | 0 of 92 | 0 | `loop15_wrong_closures` |
| wrong closures accepted, 4 m | 0 of 93 | 0 | `loop4_wrong_closures` |
| map IoU with closure / map IoU with true poses, 4 m | **0.775 (missed)** | ≥ 0.9 | `loop4_map_iou_over_true` |
| 3 m, Cauchy: wrong closures with weight < 0.1 | **0.889 (missed)** | ≥ 0.9 | `robust3_wrong_rejected_frac` |
| 3 m, Cauchy: right closures with weight > 0.5 | **none accepted (missed)** | ≥ 0.9 | `robust3_right_kept_frac` |
| 3 m: ATE Cauchy / ATE least squares | **1.15 (missed)** | < 0.5 | `robust3_cauchy_ate_over_l2` |
| 20 injected false closures, Cauchy ATE | 0.72 cm | < 2 cm | `inject20_cauchy_ate_m` |
| same, ATE least squares / ATE Cauchy | 75 | ≥ 5 | `inject20_l2_ate_over_cauchy` |
| multi-session: dock guess moved 0.3 m (4 directions) or ±10°, error of the w2 and w3 first keyframes, max over 6 runs | 2.23 mm | < 2 cm | `multi_dock_basin_reloc_err_max_m` |
| same 6 runs and 12 beyond the basin (1.0 m, ±20°, ±30°, 0.7 m with 20°): wrong closures accepted | 0 | 0 | `multi_dock_wrong_closures` |
| multi-session: unaligned ATE per session, max | 1.08 cm | < 2 cm | `multi_ate_max_m` |
| merged map drawn without the hit push, IoU ≥ slam_toolbox map IoU (all three runs) | yes (0.429 vs ≤ 0.263) | yes | `multi_iou_push0_ge_slam_toolbox` |
| merged map IoU / IoU with true poses | **0.879 (missed)** | ≥ 0.95 | `multi_iou_over_true` |
| largest video | 2.06 MB | < 6 MB | `media_mp4_under_6MB` |
| mean NEES, odometry edges, bags | **42.0 (missed)** | 1.5 to 6 | `nees_odom_bags` |
| mean NEES, odometry edges, MuJoCo loop 4 m | 3.33 | 1.5 to 6 | `nees_odom_loop4` |
| mean NEES, closure edges, MuJoCo loop 4 m | 3.87 | 1.5 to 6 | `nees_loop_loop4` |

29 of 35 criteria pass.

Checks against libraries: `mj_multiRay` is the sensor model, and `test_mujoco_lidar_range_to_the_west_wall` checks one beam
against the arena geometry to 1e-9 m. The pose-graph solver is checked against `scipy.optimize.least_squares` (MINPACK LM,
finite-difference Jacobian) to 1e-6 on the 4 m loop graph and on a synthetic 40-node ring in the tests. The arena in MuJoCo is
checked against `arena.pgm`: the map built from true poses scored precision 1.0 and recall 0.99 within one cell
(`loop_true_pose_map`).

Videos (`sim.Recorder`, 960 x 540, H.264, 24 s each). Blue boxes are the map points of all keyframes at the graph's estimate
at that moment. The blue line is the estimated trajectory, violet lines are closure edges, and violet dots are the live scan.
The caption gives the newest keyframe's position error against the truth.

[![Loop closure on the MuJoCo loop at 4 m range](media/loop_closure.png)](media/loop_closure.mp4)
[video](media/loop_closure.mp4): watch the caption when the robot comes back past A at about 64 s of simulated time. Closures
start, and the newest keyframe's error falls to about a millimetre.

[![Three bag sessions merged into one graph](media/multi_session.png)](media/multi_session.mp4)
[video](media/multi_session.mp4): w1, w2 and w3 one after the other. Sessions 2 and 3 relocalise on their first keyframe. The
streaks of points in open floor are the floor returns of the bag lidar described above.

## Failure analysis

### Odometry only: the closure search cannot find the start

Front end without scan matching between keyframes, so the chain is leg odometry with a 3 % stride error and 0.3°/s heading drift,
15 m lidar. By the time the robot came back past A, its estimate was 1.74 m and 26.3° off (`odoonly_end_drift`). 130 closure
candidates were registered, and none passed verification (`loop_r15_odoonly_lc`). The ATE stayed at 69.9 cm. The cause is
measured above: 26° is far outside the matcher's basin (27.5 % success at 20°, 5 % at 30°). Each candidate was started from the
drifted guess and converged to nothing that fits. A loop closure that relies on the current estimate as its initial guess can
only correct drift it could almost do without. Large drift needs a global search (Olson 2009; Hess et al. 2016 use
branch-and-bound for this) or appearance-based place recognition. Neither is built here.

### Short range: wrong closures that a kernel cannot fix (four rows missed)

At 3 m range the front end drifts 1.65 m along the walls before any revisit (`loop_r3_nolc.end_err_m`). From that drift the only
scans that verify are those that match a wrong stretch of the same featureless wall. Least squares accepted 94 closures, 14 of
them wrong by up to 1.15 m, and reached 49.7 cm ATE. Cauchy, which keeps the estimate where the odometry put it, never came
close enough to the right candidates: it accepted 9 closures, all 9 wrong, and reached 57.1 cm (`robust3`). Huber came out best,
at 15.0 cm. I have not worked out why its online run took a different path from the other two. The rows `robust3_*` fail because a robust back end can only choose among the closures the
front end offers. Here it was offered almost nothing right. The fix belongs in the front end: longer range, a better yaw source
(module 11's gyro), or a closure check across several closures at once (Mangelson et al. 2018).

![The 3 m case: wrong closures in red](figures/robust.png)

### Strict map IoU against sub-cell pose errors (two rows missed)

At 4 m the closed-loop map scored 0.669 against 0.863 with true poses (ratio 0.775, criterion 0.9). The merged multi-session map
scored 0.695 against 0.791 (0.879, criterion 0.95). In both, precision within one cell was 1.0, and recall within one cell was
within 0.002 of the true-pose map or above it (0.990 vs 0.992; 0.956 vs 0.937). The SLAM maps have more occupied cells: 1794 vs
1528 and 1690 vs 1459. The walls are right but one cell thick where the pose error of 1 cm pushed some hits across a boundary. At 4 m the
remaining 1.38 cm ATE sits on the far side of the loop, where no closure reaches (see the expert notes of the intermediate
level). I set the ratio criteria from the idea that a 1 cm error is a fifth of a cell. The measurement says a fifth of a cell is
enough to add 266 and 231 occupied cells next to the right ones. The criterion stays as written and the row stays missed.

### Hessian information is 3 to 6 times optimistic on the bags (one row missed)

On the MuJoCo loop the NEES of the Hessian information is 3.3 to 3.9. On the bags it is 42.0 (median 33.8): the actual keyframe
errors are 3.6x, 5.6x and 2.9x the predicted standard deviations in x, y and yaw. Earlier I checked for a link to yaw rate or
speed and found none (correlation 0.00 and 0.11 on w2, a scratch check not in `results.json`). The candidate causes are effects
the MuJoCo lidar does not have: floor returns (3.2 % of points), 0.1 s of motion per sweep without deskewing, the 0.4° angular
binning, and timing between `/scan` stamps and `/odom_gt`. I did not separate them. Censi (2007) shows that the plain Hessian
ignores the error from data association and is therefore optimistic. Scaling all $\Omega$ by 3/42 would not change the
least-squares optimum, because the scale is common to every edge. It would change every robust kernel and every gate.

### First full run with fixed sigmas

The first full run used fixed sigmas (2 cm, 0.5° odometry; 3 cm, 1° closures). It missed six criteria, among them both injected
rows. That run's `results.json` was overwritten. The final run repeats the fixed-sigma experiments as `inject_fixed` and
`robust3_fixed`, with different random draws for the false closures. There, Cauchy reaches 2.48 cm at 20 false closures
(criterion 2 cm), and Huber gives a weight below 0.1 to 0 % of the natural wrong closures at 3 m. Changing the edge information
to the match Hessian fixed the injected rows. It did not fix the 3 m rows, for the reason above.

### What this experiment does not test

Dynamic objects, a changed environment between sessions, a 3-D environment (ramps, stairs), real hardware timing, and maps
larger than the sensor range in every direction. The MuJoCo robot does not walk, so trunk motion reaches only the bag data. The
odometry noise model in `world.leg_odometry` is chosen, not measured on the Go2.

### Where this sits in the robot

The occupancy grid is what the planner of module 14 searches. A wall drawn two cells thick narrows a doorway by 10 cm. A wall
drawn in two places blocks a passage that exists. The front end's yaw drift is what module 11's gyro fusion has to bound. With a
better yaw, the 3 m case above stays inside the basin and its closures become right ones. The bag NEES shows that the
uncertainty a front end reports can be off by a factor of ten on real data even when it is right in simulation. Every
uncertainty-aware use of the map downstream, whether gating, change detection between sessions or risk-aware planning, inherits
that factor until it is calibrated. Detecting that a wall moved between w1 and w3, rather than merging the sessions, would need
exactly this per-edge uncertainty to be right.

## References

- F. Lu, E. Milios, "Globally consistent range scan alignment for environment mapping", Autonomous Robots 4(4), 1997: the pose
  graph of relative scan constraints.
- G. Grisetti, R. Kümmerle, C. Stachniss, W. Burgard, "A tutorial on graph-based SLAM", IEEE Intelligent Transportation Systems
  Magazine 2(4), 2010: error $\mathrm{t2v}(Z^{-1}X_i^{-1}X_j)$, Gauss-Newton on the pose graph, gauge.
- S. Thrun, W. Burgard, D. Fox, Probabilistic Robotics, MIT Press, 2005, chapter 9: occupancy grid mapping in log-odds.
- J. Sturm, N. Engelhard, F. Endres, W. Burgard, D. Cremers, "A benchmark for the evaluation of RGB-D SLAM systems", IROS 2012:
  absolute trajectory error.
- S. Umeyama, "Least-squares estimation of transformation parameters between two point patterns", IEEE TPAMI 13(4), 1991: the
  closed-form alignment, used here in 2-D without scale.
- A. Censi, "An accurate closed-form estimate of ICP's covariance", ICRA 2007: why the Hessian covariance of a scan match is
  optimistic.
- J. Zhang, M. Kaess, S. Singh, "On degeneracy of optimization-based state estimation problems", ICRA 2016: the degenerate
  directions of a scan match (cited by `registration.py`).
- E. Olson, "Real-time correlative scan matching", ICRA 2009: global search over a pose grid for closures.
- W. Hess, D. Kohler, H. Rapp, D. Andor, "Real-time loop closure in 2D LIDAR SLAM", ICRA 2016: branch-and-bound closure search.
- P. J. Huber, "Robust estimation of a location parameter", Annals of Mathematical Statistics 35(1), 1964.
- Z. Zhang, "Parameter estimation techniques: a tutorial with application to conic fitting", Image and Vision Computing 15(1),
  1997: M-estimators and IRLS, the Huber and Cauchy weights.
- N. Sünderhauf, P. Protzel, "Switchable constraints for robust pose graph SLAM", IROS 2012.
- P. Agarwal, G. D. Tipaldi, L. Spinello, C. Stachniss, W. Burgard, "Robust map optimization using dynamic covariance
  scaling", ICRA 2013.
- J. G. Mangelson, D. Dominic, R. M. Eustice, R. Vasudevan, "Pairwise consistent measurement set maximization for robust
  multi-robot map merging", ICRA 2018.
- H. Yang, P. Antonante, V. Tzoumas, L. Carlone, "Graduated non-convexity for robust spatial perception: from non-minimal
  solvers to global outlier rejection", IEEE RA-L 5(2), 2020.
- S. Macenski, I. Jambrecic, "SLAM Toolbox: SLAM for the dynamic world", Journal of Open Source Software 6(61), 2021: the
  reference map in the bags.
