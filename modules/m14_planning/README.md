# Module 14 · Motion planning: grid search, a local planner, footholds and a kinodynamic check

## Objective

A legged robot has to decide two things at different scales: which way to go through a building, and where to put each foot
on the next metre of ground. This module builds both decisions for the Go2 from first principles and tests each against an
independent reference.

| Level | Content | Applied on the Go2 |
|---|---|---|
| Fundamental | occupancy map from the repository's `arena.pgm`, exact Euclidean distance transform, inflation, Dijkstra, A* and weighted A* on the 8-connected grid | own map reader against the arena generator; EDT against `scipy.ndimage`; search against `scipy.sparse.csgraph.dijkstra` on 20 random start-goal pairs; cost, cells expanded and time |
| Intermediate | unicycle model, the dynamic window approach (DWA) with a footprint collision check, pure pursuit, a back-up recovery with replanning | closed loop from A to B in the arena, with an unknown box and an unknown wall that closes the planned gap |
| Advanced | foothold cost on module 12's elevation map (slope, roughness, edge distance), a statically stable crawl, a kinodynamic check of the footstep sequence (reach, contact forces with friction and torque limits, swing clearance) whose failures feed back into the crawl's parameters; the route is a fixed straight line | the crawl over module 12's course (block field, three 12 cm stairs, platform, 12° slope); footholds scored against the true terrain; every plan executed in MuJoCo with the terrain collidable |

After this module a reader can turn a map into a costmap with a defensible inflation radius, choose between Dijkstra, A* and
weighted A* knowing the cost of each, write a local planner that respects the robot's footprint and acceleration limits, score
footholds on an elevation map, and check a footstep plan for reach, balance and friction before a robot tries it.

![Method: the two planning chains of this module](figures/method_diagram.png)

## Prerequisites

- [04 · Kinematics](../m04_kinematics/README.md): `Leg.ik_closed_form` decides whether a foot position is reachable, and
  `Leg.jacobian` maps contact forces to joint torques.
- [08 · Balance](../m08_balance/README.md): centre of mass (`balance.com`), support polygon and static margin, the
  friction-pyramid and torque-limit idea, and the GRF quadratic program `solve_grf` (own active-set solver), which is reused here.
- Tutorial: [chapter 10](../../docs/10-mapping-and-navigation.md) plans the same A-to-B task with Nav2's costmap and planners on
  the Gazebo stack; this module derives the costmap, the grid search and the local planner.
- [12 · Perception](../m12_perception/README.md): the course, its true height, and the fused elevation map built from 51 depth
  images. This module rebuilds that map with module 12's own functions.
- [13 · Localization and mapping](../m13_slam/README.md): the occupancy grid that a planner searches is what SLAM produces. The
  grid search here runs on `arena.pgm`, the arena's reference map written by the generator `scripts/make_arena.py`, and not
  on module 13's map, for two reasons. Module 13's grid holds only the walls the lidar saw: it is scored against the 1360
  visible wall cells, and its merged map reaches 0.879 of the IoU that true poses give (`multi_iou_over_true`, module 13
  `results.json`). Searching that map would mix map errors into every planning number below, while on `arena.pgm` each
  search result can be checked exactly against scipy. The second reason is that the ROS 2 stack's Nav2 also plans on a
  map from the same generator (`arena_xfine.yaml`, 1.25 cm cells, the default in `src/go2_nav_sim/launch/nav.launch.py`), so the two
  planners see the same walls. Planning on a SLAM map is the step after this module:
  the unknown cells, which count as occupied here, then decide whether a path exists at all.
- Graph search at the level of a first algorithms course (priority queues, shortest paths); linear programming duality is not
  needed, only what an LP optimum looks like (a vertex of the feasible set).

## Theory

Notation: the world frame $\mathcal{W}$ has z up; a 2-D pose is $(x, y, \theta)$. Grid cells are squares of side $c$ ($c$ = 0.05 m for
both the arena map and module 12's elevation map), and $c$ means the cell size everywhere below. The costmap cost is $\phi$, the
centre of mass is $p_\text{com}$, and $L$ and $W$ are the footprint's length and width. The cell $(i, j)$ covers
$[x_0 + i c, x_0 + (i+1)c) \times [y_0 + j c, y_0 + (j+1) c)$, where $(x_0, y_0)$ is the map origin.

### Fundamental level

#### The picture to hold on to

Pour water at the start cell of a floor plan. It spreads one cell at a time, and the order in which cells get wet is the order
of their travel cost from the start; the first time the goal gets wet, the wet trail back to the start is the cheapest path.
That flood is Dijkstra's algorithm. A* is the same flood on a floor tilted toward the goal: cells that lie in the goal's
direction fill first, so the water reaches the goal after wetting a narrow band instead of the whole building. The tilt is the
heuristic. Tilt too steeply (weighted A*) and the water races down a corridor that may turn out to be a detour. The costmap
is the floor's texture: cells near walls are sticky, so the water prefers the middle of a corridor. And because the robot is
a 0.74 m box and not a point, the walls are first made fatter by the robot's half-width, so that a point can stand in for the
whole robot.

#### The occupancy map and its conventions

ROS `map_server` stores a map as a greyscale image plus a YAML file. With `negate: 0` a pixel value $v \in [0, 255]$ is read as
the occupancy probability

$$p = \frac{255 - v}{255},$$

and `mode: trinary` makes a cell occupied if $p > 0.65$, free if $p < 0.25$, unknown in between. Unknown counts as occupied
here. The image's first row is the top of the map (largest $y$), while the grid index $j$ grows with $y$. So the image is
flipped vertically and transposed before use: `occ = (~free)[::-1].T`. The origin in the YAML is the lower-left corner of the
lower-left cell, so a world point maps to

$$i = \left\lfloor \frac{x - x_0}{c} \right\rfloor, \qquad j = \left\lfloor \frac{y - y_0}{c} \right\rfloor,$$

and the centre of cell $(i, j)$ is $(x_0 + (i + \tfrac12)c,\ y_0 + (j + \tfrac12)c)$. Getting the flip or the half cell wrong
gives a planner that works on symmetric test maps and drives into walls on the real one. The check below compares the parsed
grid with the generator `scripts/make_arena.py` cell by cell for exactly this reason.

#### From robot to point: inscribed and circumscribed radius

A grid planner moves a point. The Go2 is not a point: its collision geometry spans $x \in [-0.371, 0.340]$ m and
$y \in [-0.164, 0.164]$ m in the base frame (measured from `geom_aabb` of the standing model). Model it as a rectangle of
length $L$ and width $W$ centred on the base, and let $d$ be the distance from the base centre to the nearest obstacle.

- If $d < W/2$ (the inscribed radius $r_i$), the obstacle is inside the rectangle for every heading: collision is certain.
- If $d > \sqrt{(L/2)^2 + (W/2)^2}$ (the circumscribed radius $r_c$), no heading collides.
- In between, the answer depends on the heading, and only a footprint check can decide it.

With $L$ = 0.742 m (made symmetric: $2 \times 0.371$) and $W$ = 0.328 m, $r_i$ = 0.164 m and $r_c$ = 0.406 m. The
requirement is a true footprint clearance of $m$ = 0.05 m. The local planner judges clearance by looking it up in a sampled
field, and that lookup can be optimistic by up to $\delta$ (derived below; 18.3 mm measured). So the local planner keeps
$m_p = m + \delta_p$ on the looked-up value, with the pad $\delta_p$ = 0.02 m, and the global planner treats cells within
$r_\ell = r_i + m_p$ = 0.234 m as lethal. Inflating by $r_c$ instead would close every passage narrower than 0.81 m;
inflating by less than $r_i + m_p$ lets the global path enter places where the local planner refuses to go.

#### Distance transform: the lower envelope of parabolas

The inflation needs the distance from every cell to the nearest occupied cell. Brute force costs
$O(N^2)$ for $N$ cells (57 200 for the arena). The squared Euclidean distance transform of a mask $M$,

$$D(p) = \min_{q \in M} \lVert p - q \rVert^2 = \min_{q_x} \Big[ (p_x - q_x)^2 + \min_{q_y} (p_y - q_y)^2 + f(q) \Big],
\qquad f(q) = \begin{cases} 0 & q \in M \\ \infty & \text{otherwise} \end{cases}$$

separates: first solve the 1-D problem along every column, then run the same 1-D problem along every row on the result
(Felzenszwalb and Huttenlocher, 2012). In 1-D, $D(p) = \min_q \big[(p - q)^2 + f(q)\big]$ is the lower envelope of parabolas
rooted at each $q$ with height $f(q)$. Two parabolas rooted at $q$ and $v$ ($q > v$) are equal where

$$(p - q)^2 + f(q) = (p - v)^2 + f(v) \;\Longrightarrow\; p^2 - 2pq + q^2 + f(q) = p^2 - 2pv + v^2 + f(v)
\;\Longrightarrow\; s = \frac{\big(f(q) + q^2\big) - \big(f(v) + v^2\big)}{2q - 2v}.$$

Scanning $q$ from left to right, a new parabola removes the previous ones from the envelope while its intersection $s$ lies left
of where they became minimal. Each parabola enters and leaves the envelope once, so a row costs $O(n)$ and the map $O(N)$.
`planning._edt1d` is this scan; `planning.edt` applies it to columns, then rows.

The EDT measures centre to centre. The clearance of a point at a cell centre to the occupied squares is $D - c/2$ along the
axes, but $D - c/\sqrt2$ along a diagonal. `clearance_field` uses $D - c/2$, which overestimates by up to
$c(\sqrt2 - 1)/2$ = 10.4 mm diagonally. Bilinear lookup between cell centres (`lookup`) adds interpolation error on top: a
distance field has a kink (a ridge or a corner) wherever the nearest obstacle switches, and a bilinear patch spanning the
kink can sit above the true distance. A bound follows from two facts. The true clearance $d$ is 1-Lipschitz
($d(a) \le d(p) + \lVert a - p \rVert$), and each stored value is at most 10.4 mm above the true clearance at its centre. With
bilinear weights $w_k$ on the four surrounding centres $a_k$,

$$\text{lookup}(p) = \sum_k w_k F(a_k) \le \sum_k w_k \big(d(a_k) + 10.4\ \text{mm}\big) \le d(p) + \sum_k w_k \lVert a_k - p \rVert + 10.4\ \text{mm}
\le d(p) + \frac{c}{\sqrt2} + 10.4\ \text{mm},$$

because the weighted distance to the corners is largest in the middle of the patch, where all four are $c/\sqrt2$ = 35.4 mm
away. The rigorous bound is therefore 45.8 mm. The acceptance test uses the tighter 35.4 mm as its scale, which is the
stricter choice. The measured worst case on 60 random footprints (`lookup_err_max_m`) is in the validation table; the pad
$\delta_p$ has to cover it.

#### The costmap

Being exactly at $r_\ell$ is legal but not wise: localisation error, a late stop or a swinging foot all eat clearance. The
costmap adds a cost that decays with distance:

$$\phi(d) = \begin{cases} \infty & d \le r_\ell \\ e^{-k (d - r_\ell)} & r_\ell < d < r_\text{inf} \\ 0 & d \ge r_\text{inf} \end{cases}$$

with $k$ = 4.0 m⁻¹ and $r_\text{inf}$ = 0.75 m, the `cost_scaling_factor` and `inflation_radius` in this repository's
`src/go2_nav_sim/config/nav2_params.yaml`. Nav2's inflation layer uses the same exponential, scaled to its 0 to 252 cost range. Worked example:
a cell 0.40 m from the nearest wall has $\phi = e^{-4(0.40 - 0.234)} = e^{-0.664}$ = 0.515; at 0.60 m it is
$e^{-1.464}$ = 0.231.
At $d = r_\ell$ the cost is 1, so with weight $\alpha$ = 1 a step next to an obstacle costs twice a step in the open.

#### Graph search: Dijkstra, A* and weighted A*

Each free cell is a node with eight neighbours. A move of length $\ell$ cells (1 or $\sqrt2$) between cells $u$ and $v$ costs

$$e(u, v) = c\, \ell \left(1 + \alpha \frac{\phi(u) + \phi(v)}{2}\right) \;\ge\; c\, \ell .$$

A diagonal move is allowed only if both side cells are free, so the path never squeezes between two lethal cells that touch at
a corner.

Dijkstra keeps the cost-to-come $g$ of every reached node and always expands the open node of smallest $g$. When a node is
expanded its $g$ is final: any other route to it would have to pass through an open node whose $g$ is already larger, and edge
costs are non-negative. A* expands by $f = g + h$, with $h(n)$ an estimate of the cost from $n$ to the goal. If $h$ is
consistent,

$$h(u) \le e(u, v) + h(v) \quad \text{for every edge, and } h(\text{goal}) = 0,$$

then $f$ never decreases along a path and the same finality argument holds, so A* returns the optimal cost and expands no node
with $f$ above it (Hart, Nilsson and Raphael, 1968).

The heuristic here is the octile distance. On an empty 8-connected grid with $\Delta_i \ge \Delta_j$ cells to go, the shortest
route takes $\Delta_j$ diagonal steps and $\Delta_i - \Delta_j$ straight ones:

$$h = c \left[ (\Delta_i - \Delta_j) + \sqrt2\, \Delta_j \right] = c \left[ \max(\Delta_i, \Delta_j) + (\sqrt2 - 1) \min(\Delta_i, \Delta_j) \right].$$

Obstacles only lengthen routes and $e \ge c\,\ell$, so $h$ never overestimates. It is consistent because it is the exact
shortest-path distance of a graph (the empty grid) whose edges are no more expensive than ours, and shortest-path distances obey
the triangle inequality.

Weighted A* expands by $f = g + w h$ with $w > 1$. It is no longer optimal but bounded. The textbook proof takes the first
open node $n$ on an optimal path and uses $g(n) = g^*(n)$. That step needs a node to be reopened whenever a cheaper route to
it appears after it was closed, and `planning.astar` never reopens (`if closed[v]: continue`). With $w > 1$ a node can be
closed with a $g$ that is too large, so the textbook step does not cover this code. The bound still holds without reopening
when $h$ is consistent (Likhachev, Gordon and Thrun, 2003, prove it for ARA*, whose first search is this one). My version of
the argument:

Claim: every node $u$ is closed with $g(u) \le w\, g^*(u)$. Induction over the order of expansion; the start has $g = 0$.
Take $u$ about to be expanded and an optimal path $s = v_0, \dots, v_k = u$. Let $v_i$ be the first node on it that is not yet
closed ($i \ge 1$, since $s$ is closed). Its predecessor $v_{i-1}$ is closed, so by induction $g(v_{i-1}) \le w g^*(v_{i-1})$,
and when $v_{i-1}$ was expanded it relaxed the edge to $v_i$, which was not closed then either:

$$g(v_i) \le g(v_{i-1}) + e(v_{i-1}, v_i) \le w\, g^*(v_{i-1}) + e(v_{i-1}, v_i) \le w\, g^*(v_i) \qquad (w \ge 1).$$

If $v_i = u$ the claim holds. Otherwise $v_i$ is open, and $u$ was popped first, so $f(u) \le f(v_i)$:

$$g(u) + w h(u) \le g(v_i) + w h(v_i) \le w\, g^*(v_i) + w \big(g^*(u) - g^*(v_i) + h(u)\big) = w\, g^*(u) + w h(u),$$

where the middle step uses consistency summed along the optimal path from $v_i$ to $u$: $h(v_i) \le (g^*(u) - g^*(v_i)) + h(u)$.
So $g(u) \le w\, g^*(u)$. For $u$ = goal this is the bound $C \le w\, C^*$. Closed nodes keep their $g$, which is what lets
the induction hypothesis stay true; without consistency the claim can fail and reopening is needed. The measured ratio
(`wastar2_cost_over_w_max` in Validation) is well inside the bound.

Worked example for the arena: from A = (−4.5, −3.5) to B = (4.0, 3.0), $\Delta x$ = 8.5 m and $\Delta y$ = 6.5 m, so the octile
lower bound is $8.5 + 0.414 \times 6.5$ = 11.19 m. A* returns the cost 11.95 (lengths and inflation together, see
Validation), so the heuristic is 94% of the answer and A* goes almost straight to the goal.

### Intermediate level

#### The picture to hold on to

The global path was drawn on an old map. The robot now walks with its eyes open, and ten times a second it asks one
question: of the speeds I can actually reach in the next 0.1 s, which one, held for two seconds, keeps my body clear of
everything I see and still gets me closer to a point 1.5 m ahead on the path? A walking robot at 0.5 m/s cannot be at
0.1 m/s a tenth of a second later, so most of the speed-and-turn grid is simply out of reach; the small reachable rectangle is
the dynamic window. Everything else in this level is about answering that question honestly: rolling the body forward
exactly, measuring clearance for a box and not a point, and noticing that the clearance number the planner sees is itself
an approximation.

#### The unicycle model and its exact rollout

For local planning the walking Go2 is modelled as a unicycle with forward speed $v$ and yaw rate $\omega$:
$\dot x = v\cos\theta$, $\dot y = v\sin\theta$, $\dot\theta = \omega$. For constant $(v, \omega)$, $\theta(t) = \theta_0 + \omega t$ and

$$x(t) = x_0 + \int_0^t v \cos(\theta_0 + \omega \tau)\, d\tau = x_0 + \frac{v}{\omega}\big(\sin\theta(t) - \sin\theta_0\big),\qquad
y(t) = y_0 - \frac{v}{\omega}\big(\cos\theta(t) - \cos\theta_0\big),$$

which tends to the straight line $x_0 + v t \cos\theta_0$ as $\omega \to 0$ (`planning.unicycle` switches below
$|\omega|$ = 1e-9 rad/s). Using the exact arc rather than Euler steps removes one error source from the collision check. The
model ignores lateral velocity, which the Go2 has; a holonomic window $(v_x, v_y, \omega)$ is the natural extension.

#### The dynamic window

DWA (Fox, Burgard and Thrun, 1997) searches velocities, not paths. With current velocity $(v_0, \omega_0)$, control period
$\Delta t$ and acceleration limits $a_v$, $a_\omega$, the velocities reachable in one period form the window

$$V_d = [v_0 - a_v \Delta t,\ v_0 + a_v \Delta t] \times [\omega_0 - a_\omega \Delta t,\ \omega_0 + a_\omega \Delta t],$$

intersected with the speed limits $[v_\min, v_\max] \times [-\omega_\max, \omega_\max]$. Each candidate is rolled out for a horizon
$T$ and scored:

$$G(v, \omega) = w_\text{h}\,\text{heading} + w_\text{c}\,\frac{\min(\text{clearance}, d_\text{sat})}{d_\text{sat}} + w_\text{v}\,\frac{v}{v_\max} + w_\text{p}\,\text{progress},$$

where heading is $1 - |\text{bearing error at the end}|/\pi$, progress is the fraction of the distance to the carrot (a point
1.5 m ahead on the global path) gained by the rollout, and clearance is the smallest footprint clearance along it. Fox et al.
call a velocity admissible if the robot can still stop before the nearest obstacle on its arc: braking at $a_v$ from $v$ takes
$v/a_v$ seconds and covers

$$s_b = \int_0^{v/a_v} (v - a_v t)\, dt = \frac{v^2}{2 a_v},\qquad\text{so admissible} \iff v \le \sqrt{2\, a_v\, \text{dist}(v, \omega)} .$$

Two admissibility tests are implemented. `brake=True` checks the footprint along the path of holding $(v, \omega)$ for one
period and then braking to rest (`brake_rollout`), which is Fox's definition. `brake=False` (the default) requires the whole
$T$-second constant-velocity rollout to stay clear. The experiment shows why the default is the stricter one.

Worked example with this module's parameters ($\Delta t$ = 0.1 s, $a_v$ = 0.8 m/s², $a_\omega$ = 2.5 rad/s², $T$ = 2 s,
$v \in [-0.15, 0.6]$ m/s, $|\omega| \le 1.2$ rad/s, a 9 × 21 grid of candidates): at full speed the window is
$v \in [0.52, 0.60]$ m/s, the braking distance from 0.6 m/s is $0.36/1.6$ = 0.225 m and takes 0.75 s, and a 2 s rollout at
0.52 m/s covers 1.04 m. So with the default test, a robot moving at full speed 1 m in front of a wall has no admissible
velocity and stops (`test_dwa_avoids_and_stops`). In `drive` that stop is applied in one period, faster than $a_v$ allows; a
real controller would brake at its limit.

#### Footprint check on the clearance field

A pose is checked by placing points every 10 cm on the footprint rectangle's boundary and looking up the clearance field at
each; the pose clearance is the minimum. Two sampling limits follow. An obstacle corner that touches the boundary midway
between two points is 5 cm from both, so the planner margin $m_p$ = 7 cm still rejects it. And an obstacle can be entirely
inside the rectangle with every boundary point clear; that cannot happen to a robot that starts clear and moves less than the
margin between rollout samples (0.6 m/s × 0.1 s = 6 cm, so $T$ is sampled at $\Delta t$ and not coarser).

#### Measuring clearance exactly, to check the planner

A planner must not be graded by its own ruler. The planner's clearance is a sampled, interpolated lookup, so the experiment
measures the true clearance a different way: the exact distance between the footprint rectangle and every occupied cell
square (`validate.rect_clearance`). Both shapes are convex polygons. If two convex polygons $A$ and $B$ do not intersect, the
closest pair of points has at least one vertex in it (if both points were interior to edges, the two edges would be
parallel and an end of one would be just as close), so

$$\operatorname{dist}(A, B) = \min\Big(\min_{a \in \text{vert}(A)} \operatorname{dist}(a, B),\ \min_{b \in \text{vert}(B)} \operatorname{dist}(b, A)\Big).$$

The distance from a point to an axis-aligned box with centre $o$ and half sizes $(h_x, h_y)$ has a closed form,

$$\operatorname{dist}(p, \text{box}) = \Big\lVert \big(\max(|p_x - o_x| - h_x, 0),\ \max(|p_y - o_y| - h_y, 0)\big) \Big\rVert,$$

used once for the rectangle's corners against each square, and once for each square's corners written in the rectangle's
frame (where the rectangle is the axis-aligned box). Intersection is decided by the separating-axis theorem: two convex
polygons are disjoint if and only if their projections are disjoint on one of their edge normals, here the world $x$ and $y$
axes and the rectangle's two axes. On 40 random clear poses near walls it agreed with the distance of a 149 × 149 point
sampling of the filled rectangle to 81 µm (`rect_vs_sampling.max_abs_m`). The sampling was never below it, as it cannot be,
since the samples are a subset of the rectangle, and its excess stays far inside the half sampling-cell diagonal of 2.7 mm
that bounds it (`test_recorded_referee_and_tie_break`). It is also unit-tested on hand-computed cases
(`test_rect_clearance_exact`).

#### Pure pursuit

Pure pursuit (Coulter, 1992) steers along the circle that is tangent to the robot's heading and passes through the carrot. In
the body frame the carrot is at $(x_b, y_b)$ with $x_b^2 + y_b^2 = l^2$, and a circle tangent to the $x$ axis at the origin has
its centre at $(0, R)$:

$$x_b^2 + (y_b - R)^2 = R^2 \;\Longrightarrow\; x_b^2 + y_b^2 = 2 y_b R \;\Longrightarrow\; \kappa = \frac1R = \frac{2 y_b}{l^2},
\qquad \omega = v \kappa .$$

Worked example with the lookahead 0.6 m of `RegulatedPurePursuitController` in `src/go2_nav_sim/config/nav2_params.yaml`: a carrot 0.1 m to
the left gives $\kappa$ = 0.556 m⁻¹, and at that controller's 0.25 m/s, $\omega$ = 0.139 rad/s. Pure pursuit has no collision
check. It follows the global path well and drives into anything the global path did not know about.

### Advanced level

#### The picture to hold on to

Cross a stream on stepping stones and you do three things without thinking. You look for a stone that is flat, big enough
and not about to tip, and you aim for its middle, not its edge. Before lifting a foot you lean your weight over the feet that
stay down, so that lifting it does not tip you. And you check that you can actually reach the next stone without
overstretching or folding up. The planner does the same, in numbers. The foothold cost scores flatness, roughness and distance
to an edge from module 12's height map. The crawl shifts the body over the triangle of the three standing feet before each
step. The kinodynamic check asks, at every 50 ms of the plan, whether the legs reach and whether ground forces exist that hold
the body up without slipping. Its margin $s^*$ has a physical reading: how hard the least-loaded foot still presses on the
ground. When $s^*$ drops to zero, that foot carries nothing and the robot is about to tip over the opposite edge. When a check
fails, the planner changes the parameter that the failure points at and plans again.

#### Where a foot can stand

Module 12 provides a height $h$ per 5 cm cell. A foothold is scored by three features of the cell and its neighbours.

The edge threshold comes from the foot. The Go2 foot is a sphere of radius $r$ = 0.022 m (`sim.FOOT_RADIUS`). Pushed sideways against
a step of height $h_s$, it touches the step's corner. The contact normal points from the corner to the sphere centre, which is
at height $r$ above the lower floor, so its vertical component is $(r - h_s)/r$. For $h_s < r$ the normal has an upward
component and the foot rides over the step; for $h_s \ge r$ the step is a wall to the foot. A height jump larger than $r$
between neighbouring cells is therefore called an edge (`edge_thr` = $r$), and a foot centre closer than $r$ to an edge touches
the riser (`r_min` = $r$).

Slope and roughness come from the surface under the foot. A least-squares plane $h = a\,\delta x + b\,\delta y + c_0$ is fitted to
the cells of the 3 × 3 window whose height is within `edge_thr` of the centre cell (`surface_fit`). With rows
$A_k = [\delta x_k, \delta y_k, 1]$ and weights $w_k \in \{0, 1\}$, the normal equations are

$$\Big(\sum_k w_k A_k^\top A_k\Big) \begin{bmatrix} a \\ b \\ c_0 \end{bmatrix} = \sum_k w_k A_k^\top h_k,\qquad
\text{slope} = \arctan\sqrt{a^2 + b^2},\qquad \text{rough} = \sqrt{\frac{\sum_k w_k e_k^2}{\sum_k w_k - 3}},$$

with residuals $e_k$. The surface normal is $(-a, -b, 1)/\sqrt{a^2 + b^2 + 1}$. Excluding the cells across an edge matters: a
plain 3 × 3 fit across a 12 cm riser reports a 50° "slope" on a level tread. On the 12° slope, neighbours differ by
$0.05 \tan 12°$ = 1.06 cm (1.5 cm diagonally), inside the 2.2 cm threshold, so the slope stays one surface.

The edge distance $d_e$ is the distance from the cell centre to the nearest point of a cell whose height differs by more than
`edge_thr` (unknown cells count as edges). A cell offset by $(\Delta_i, \Delta_j)$ cells has its nearest point at

$$d = c\,\sqrt{\max(|\Delta_i| - \tfrac12, 0)^2 + \max(|\Delta_j| - \tfrac12, 0)^2},$$

so on a 5 cm grid $d_e$ can only be 0.025 m (side neighbour), 0.0354 m (diagonal neighbour), 0.075 m, 0.0791 m, 0.106 m,
0.125 m, 0.127 m, or the search radius when no edge is found. `foothold_cost` searches within
$\max(d_\text{safe}, r_\min) + c$ = 0.13 m.

The three features enter one cost. With critical values $s_c$ = 20°, $\sigma_c$ = 2 cm (roughness is an rms residual, hence $\sigma$) and a soft edge band from $r_\min$ = 0.022 m to $d_\text{safe}$ = 0.08 m,

$$J = \frac{\text{slope}}{s_c} + \frac{\text{rough}}{\sigma_c} + \operatorname{clip}\left(\frac{d_\text{safe} - d_e}{d_\text{safe} - r_\min}, 0, 1\right),$$

and $J = \infty$ if the cell is unknown, slope $\ge s_c$, rough $\ge \sigma_c$ or $d_e < r_\min$. The selected foothold minimises
$J + 0.5\,|p - p_\text{nom}|/r_s$ over cells within $r_s$ = 0.08 m of the nominal one. Worked example on a stair tread: a cell
two rows from the riser has slope 0, roughness 0 and $d_e$ = 0.075 m, so $J = (0.08 - 0.075)/0.058$ = 0.086; the cell next to
the riser has $d_e$ = 0.025 m and $J$ = 0.95; moving 5 cm costs $0.5 \times 0.05/0.08$ = 0.31, so the foot moves back from the
riser.

#### A statically stable crawl

The crawl moves one leg at a time in the order RL, FL, RR, FR, each by one step of 0.20 m, and advances the body by a quarter
step per leg. Before a leg lifts, the body shifts so that the ground projection of the centre of mass (CoM) lies inside the
triangle of the other three feet, shrunk by a margin $m_s$ = 3 cm. Each edge of a counter-clockwise triangle with unit outward
normal $a_i$ gives a half-plane $a_i^\top x \le b_i - m_s$. The shift is the point of that shrunk triangle closest to where the
body would otherwise be:

$$\min_x \tfrac12 \lVert x - p \rVert^2 \quad\text{s.t.}\quad a_i^\top x \le b_i - m_s .$$

The KKT conditions give $x = p - \sum_i \lambda_i a_i$ with $\lambda_i \ge 0$ only on active constraints. In 2-D at most two
constraints can be active at the optimum, so the candidates are $p$ itself, its projection on each of the three lines and the
three pairwise line intersections; the feasible candidate nearest $p$ is optimal (`project_polygon`, checked against SLSQP in
`test_project_polygon_equals_slsqp`).

#### Body height and pitch

The body pitch follows half the terrain pitch between the front and rear feet (pitch gain 0.5), and
the body height starts from the nominal standing height above the mean foot height. A swing over a 12 cm riser lifts the foot
17 cm above the lower tread (12 cm, plus the 5 cm swing clearance), and module 04's leg cannot fold below a hip-to-foot distance
in the leg plane of

$$\rho^2 = l_1^2 + l_2^2 + 2 l_1 l_2 \cos(q_3 + \gamma),\qquad \rho_\min = \rho(q_{3,\min}) = 0.0905\ \text{m},$$

with $l_1$ = 0.213 m, $l_2$ = 0.213 m, $\gamma$ = 0.0094 rad and the knee limit $q_{3,\min}$ = −2.72 rad (MJCF); the stand pose has
$\rho$ = 0.266 m, and at the knee's straightest limit ($q_{3,\max}$ = −0.84 rad) $\rho$ = 0.390 m, short of the
geometric $l_1 + l_2$ = 0.426 m. So the planner searches the body height offset in 2.5 mm steps over
[−8, +10] cm, smallest $|\Delta z|$ first, until the three stance feet, the swing foot's lift-off and touch-down, and six points
along its transfer at apex height all have a closed-form IK solution.

#### Swing trajectory

The foot rises vertically to the apex (first quarter), moves across at apex height (half), then lowers (last quarter),
each part on a minimum-jerk profile $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$. The apex is the highest cell of a 3 × 3 max-filtered
map along the straight line, plus the foot radius and 5 cm. The max filter widens the line by one cell on each side, which
covers the foot radius and the mixed heights at mapped edges.

#### The kinodynamic check

A footstep sequence is checked every 50 ms of plan time. At each sample it tests reach, contact forces and swing clearance,
the three names its failure messages use:

1. Every foot, relative to the planned base pose, must have a closed-form IK solution within the joint limits
   (module 04).
2. The stance forces $f_i$ (world frame, applied by the ground) must satisfy the centroidal Newton-Euler
   equations with the planned CoM acceleration $\ddot p_\text{com}$ and, as an assumption, zero rate of change of angular momentum:

   $$\sum_i f_i = m(\ddot p_\text{com} + g e_z),\qquad \sum_i (p_i - p_\text{com}) \times f_i = 0 .$$

   Each force stays inside the inner friction pyramid of its contact normal $n_i$ with tangents $t_{1,i}$, $t_{2,i}$:
   $|t_{k,i}^\top f_i| \le (\mu/\sqrt2)\, n_i^\top f_i$. The pyramid's corners lie on the cone $\lVert f_t \rVert = \mu f_n$ and its
   faces inside it, so it is conservative. The joint torques $\tau_i = -J_i^\top R^\top f_i$ (module 04's Jacobian $J_i$ in the
   base frame, base rotation $R$) stay within the actuator limits ±23.7, ±23.7, ±45.43 N m.
3. During the transfer at apex height, the swing foot's sphere must stay above the map.

Feasibility of step 2 is a linear programme:

$$\max_{f,\, s}\ s \quad\text{s.t.}\quad \text{the equalities above},\ \text{pyramid},\ \text{torque limits},\ n_i^\top f_i \ge s\ \ \forall i .$$

The forces exist with every normal force positive if and only if $s^* > 0$, and $s^*$ in newtons is a margin: the smallest
normal force the best distribution can keep. On flat ground with vertical normals this reduces to the support polygon test.
With vertical forces only, the moment equations read $\sum_i f_{z,i}(p_i - p_\text{com})_{xy} = 0$, so

$$p_{\text{com},xy} = \sum_i \frac{f_{z,i}}{\sum_k f_{z,k}}\, p_{i,xy},$$

a convex combination of the foot positions when all $f_{z,i} \ge 0$: the CoM must lie in their convex hull. With friction, let all
contacts lie in the plane $z = z_0$ and write $f_i = f_{h,i} + f_{z,i} e_z$. Static balance gives $\sum_i f_{h,i} = 0$, so the
horizontal forces contribute

$$\sum_i (p_i - p_\text{com}) \times f_{h,i} = \sum_i p_i \times f_{h,i} - p_\text{com} \times \sum_i f_{h,i}
= \sum_i p_{i,xy} \times f_{h,i} + z_0 e_z \times \sum_i f_{h,i} = \sum_i p_{i,xy} \times f_{h,i},$$

because $\sum_i f_{h,i} = 0$ removes both the CoM term and the common height $z_0$. That sum points along $e_z$. They only twist the body about the vertical; the two tilting-moment equations contain the vertical
forces alone, and the condition is the same (checked on 300 random stances in the validation table). On stairs the contacts are not coplanar and friction can hold
a CoM slightly outside the polygon.

#### Which forces to command

An LP optimum sits on a vertex of the feasible set, and stage 1 maximises only $s$: every
tangential force that leaves the wrench balanced is equally optimal, and the simplex method returns a basic solution, which
puts some feet on faces or corners of the friction pyramid. At a corner both tangential faces are active, so
$\lVert f_t \rVert = \sqrt2\, (\mu/\sqrt2) f_n = \mu f_n$: the foot pushes exactly at the edge of MuJoCo's elliptic cone
(μ = 0.8). The forces used as feedforward therefore come from a second stage: module 08's GRF QP,
$\min \lVert A f - w \rVert^2_{S} + 10^{-3} \lVert f \rVert^2$ with $S = 10^4 I$, under the same inequalities and started from
the stage-1 forces. Minimum-norm forces share the load evenly and keep the tangential components small.

Worked example, three-leg stance on flat ground, the stance used while RR swings: feet FL (0.19, 0.14), FR (0.19, −0.14) and
RL (−0.19, 0.14) m, CoM over (0.05, 0.03) m, $m$ = 15.206 kg (`mass_kg`), so $m g$ = 149.18 N. With vertical forces only and
three feet, the three equations (total vertical force and two tilting moments) fix the three normal loads. They are the
CoM's barycentric coordinates in the stance triangle times $m g$:

$$\begin{bmatrix} 0.19 & 0.19 & -0.19 \\ 0.14 & -0.14 & 0.14 \\ 1 & 1 & 1 \end{bmatrix}
\begin{bmatrix} \lambda_\text{FL} \\ \lambda_\text{FR} \\ \lambda_\text{RL} \end{bmatrix} = \begin{bmatrix} 0.05 \\ 0.03 \\ 1 \end{bmatrix}
\;\Longrightarrow\; \lambda = (0.2387,\ 0.3929,\ 0.3684),$$

from the first row $0.19 (1 - \lambda_\text{RL}) - 0.19 \lambda_\text{RL} = 0.05$, so $\lambda_\text{RL}$ = 0.3684, and the second
row $\lambda_\text{FL} - \lambda_\text{FR} = 0.03/0.14 - \lambda_\text{RL}$. The loads are 35.61, 58.60 and 54.96 N, and
$s^*$ = 35.61 N, the FL load: the CoM sits nearest the opposite edge FR–RL, so FL is the foot that would unload first. When I ran
`contact_lp(..., stage2=False)` on this stance it printed $s^*$ = 35.611 N with exactly those normal loads, and tangential
forces of (−20.14, −20.14) N on FL, a friction ratio of 0.800 = μ: FL on a pyramid corner, while FR and RL sat at 0.57 and
0.50. Stage 2 returned the same normal loads with tangential forces below 1e-3 N and the wrench reproduced to 5.2e-6 N in force and 8.2e-6 N m in moment (rerun in this
revision; `test_contact_lp` asserts the loads, $s^*$ and the friction ratios). On four flat feet with the CoM over the centre the LP happened to return no friction
at all: stage 1 gave 37.29 N on every foot and ratio 0, because $s$ is then pinned by all four normal loads ($s^* = m g/4$) and
HiGHS chose the zero tangential solution. Which vertex the solver returns is the solver's choice, not physics, which is the
reason not to command it.

#### From a failed check back to the planner

A check that only says no leaves the fix to a person. Earlier in this module, the reach failures of the naive body were fixed
by hand: I added the body-height search and halved the pitch gain. `plan_until_feasible` makes that a loop. Each failure
reason the check can return points at one planner parameter, because each has one physical cause:

| First failure | Physical cause | Parameter change, then replan |
|---|---|---|
| contact forces ($s^* \le 0$) | the CoM projection is at or outside an edge of the stance triangle, so some foot would have to pull | shift margin $m_s$ + 1 cm |
| reach leg $i$ (or the planner's "no reachable body height") | the foot is closer to the hip than the folded knee allows, or farther than the straight leg | body-height search on; if it is already on, pitch gain × 0.5 |
| swing clearance | the swing foot passes below the mapped surface | swing clearance + 2 cm |
| no valid foothold, unknown height, empty support triangle | the map has no place to stand, or the margin left no triangle | stop and report |

The last row is deliberate: no crawl parameter repairs a hole in the map, and a loop that kept changing parameters there
would hide the real problem (perception) behind a planner that never finishes. The loop is a greedy search over a handful of
discrete settings, not an optimiser; it terminates because every rule moves a parameter one way and `max_iter` = 8 caps it.

Worked example (`replan_loop_flat` in `results.json`). I started the flat stretch x 0.6 to 1.4 m with a shift margin of
−3 cm. The check failed with "contact forces at t = 1.50 s" at −3, −2 and −1 cm and at t = 1.80 s at 0 cm, and passed at
+1 cm: five plans and checks in 11.9 s. The zero margin fails for the reason found in the margin experiment (Validation): the
planned CoM is the standing robot's, and the full-body CoM moves with the swing leg. Replayed in MuJoCo, the +1 cm plan tilted
at most 1.65° and left the plan by at most 22 mm, as the +3 cm default did (1.4°, 22 mm). On the whole course
(`replan_loop_course_est`), starting from the naive body on the estimated map, the first plan failed on "reach leg 1 at
t = 35.70 s", the loop turned on the body-height search, the second plan failed on "reach leg 2 at t = 56.75 s", the loop
halved the pitch gain from 1 to 0.5, and the third plan passed: three plans in 33.1 s. Its footholds equal those of the
default estimated-map plan (`equals_default_plan` = 1), the plan that the full-course replay executes. The settings I had
found by hand earlier in this module are what the loop finds on its own.

Expert note: the loop stops at the first parameter value that passes, which is the edge of feasibility (1 cm margin here),
not a plan with any margin left. On hardware I would step one notch past the first pass, or put a minimum on $s^*$ and on the CoM margin
instead of only their sign. Replanning the whole crawl after every failure is affordable at 0.3 s per plan, but a planner
that runs while walking would repair only the steps after the failing sample.

#### Executing the plan

Each plan is run in MuJoCo with the course's boxes made collidable. Joint targets come from closed-form IK every 2 ms, joint PD
with $k_p$ = 80 N m/rad and $k_d$ = 2 N m s/rad tracks them, and the stage-2 stance torques are added as feedforward. Stance legs
track the planned foot relative to the planned base, which moves the body over the feet as planned. The swing leg tracks its
planned world foothold relative to the measured base pose. MuJoCo's base pose stands in here for module 11's state estimator.
Without it, a base that is 3 cm off its plan places the next foot 3 cm off its foothold, and the error is never corrected
(Failure analysis).

## Implementation

All planning code is in `planning.py`; it never calls MuJoCo. `validate.py` runs the experiments and uses MuJoCo for the
CoM model parameters, the footprint measurement and the physics replay; scipy only for checks.

| Function | Equation or role | Design choice and reason |
|---|---|---|
| `read_pgm`, `read_map`, `cell_of`, `centre_of` | map conventions | own PGM parser (P5, comments allowed); unknown counts as occupied |
| `_edt1d`, `edt` | lower envelope of parabolas, separable | exact, $O(N)$; pure Python is about 60 times slower than scipy (`edt_own_s`, `edt_scipy_s`), fine for a static map |
| `clearance_field`, `costmap` | $D - c/2$; exponential inflation | lethal radius from the measured footprint, decay and radius from the Nav2 config |
| `astar` | Dijkstra ($w$ = 0), A* ($w$ = 1), weighted A* | binary heap with lazy deletion (stale entries skipped on pop); ties broken on smaller $h$; no corner cutting |
| `grid_edges`, `path_cost` | the same graph as an edge list | lets scipy's Dijkstra solve exactly the problem `astar` solves |
| `unicycle`, `brake_rollout` | exact arc; hold-then-brake path | vectorised over all candidates and times |
| `DWA`, `dwa` | dynamic window, score $G$ | 9 × 21 candidates, $T$ = 2 s; whole-rollout admissibility by default |
| `pure_pursuit` | $\kappa = 2 y_b / l^2$ | baseline without collision checking |
| `drive` | 10 Hz closed loop | stuck if < 0.10 m in 3 s: reverse 1.5 s at −0.15 m/s, then replan with A*; the true world enters only through `clear_true`, so the planner's ruler and the referee's are separate; logs the carrot of every step |
| `surface_fit`, `edge_distance`, `foothold_cost`, `select_foothold` | foothold features and cost | same-surface plane fit; thresholds from the foot radius |
| `project_polygon`, `support_margin`, `ccw` | shrunk-triangle projection | active-set enumeration, exact in 2-D |
| `crawl_plan`, `Plan`, `swing_point`, `reachable`, `max_filter` | crawl | body height by search over reachability; swing apex on the max-filtered map |
| `contact_lp`, `check_plan` | LP feasibility margin $s^*$; stage-2 GRF QP | HiGHS through `scipy.optimize.linprog` for the LP; module 08's `solve_grf` for stage 2 |
| `plan_until_feasible` | check failure → parameter change → replan | one rule per failure reason (contact forces: shift margin + 1 cm; reach: body-height search on, then pitch gain halved; swing clearance: + 2 cm); a missing foothold or unknown height stops the loop |

`validate.rect_clearance` is the referee for the local planner: the exact signed distance from the footprint rectangle to the
occupied squares. `validate.replay` executes a plan (joint PD, feedforward, swing to the world foothold); `validate.trot_qpos`
poses the robot along a DWA run for the arena video only (kinematic, no dynamics).

What level 3 of the roadmap ("terrain-aware and kinodynamic planning") covers here, and what it does not: footholds are
terrain-aware (chosen on the elevation map), and the kinodynamic check feeds its failures back into the crawl's parameters.
The route itself is fixed: the crawl walks a straight line along y = 0, and no search chooses between routes over the
terrain. A* over a traversability cost (module 12's labels or the foothold cost) would be that missing piece.

## Experiment

```bash
.venv-modules/bin/python modules/m14_planning/validate.py        # writes results.json, figures/, media/
.venv-modules/bin/python -m pytest -q modules/m14_planning
```

- Map: `src/go2_nav_sim/maps/arena.yaml` (260 × 220 cells of 5 cm), start A = (−4.5, −3.5), goal B = (4.0, 3.0) from
  `scripts/make_arena.py`. 20 random start-goal pairs more than 3 m apart in free space, seed 0.
- Local planning: DWA at 10 Hz from A to B for up to 90 s, in three worlds. `free`: the prior map. `box`: a 0.6 × 0.6 m box
  on the A* path (index 90 of 190 cells) that the prior map does not contain. `wall`: a 0.4 × 2.0 m wall at path index 120 that
  closes the gap between the brick block and the blue pillar. The local planner sees the true world; the global planner and
  pure pursuit use the prior map. The planner keeps 7 cm (5 cm required plus a 2 cm pad) on its looked-up clearance; the
  true clearance is the exact rectangle-to-squares distance (`rect_clearance`), and collision means a true clearance
  $\le 0$. The box run and the wall run with recovery are repeated with the planner margin at 5 cm and no pad
  (`box_dwa_nopad`, `wall_dwa_replan_nopad`).
- Footstep planning: module 12's course (seed 0) and its elevation map, rebuilt by module 12's `setup`, `collect_scans` and
  `build_map` (51 depth images, noise seed 1). Crawl from base x = 0.6 m to 5.0 m along y = 0. The robot's first depth image
  sees nothing closer than x = 0.47 m (module 12 `results.json`, `first_scan_nearest_point_x_m`), so the map is blind under
  the robot's start; the start feet come from leg kinematics on the true floor.
- Footholds are scored against the true terrain: for each one the distance to the nearest true height jump larger than the
  foot radius (rings of 2 mm, 48 directions, up to 6 cm) and the touch-down height error (true surface minus planned).
- Physics: the Go2 in MuJoCo (2 ms step) on the course with collisions, 1 s stand, then the plan. A run counts as fallen if
  roll or pitch error exceeds 30° or the base sinks 10 cm below the plan. CoM margin experiment on x 0.6 to 1.4 m with margins
  +3, 0 and −3 cm; open-loop swing against world-frame swing on the block field (x 0.6 to 2.4 m); stage-1 against stage-2
  forces on the slope (x 3.8 to 5.0 m); the full course for the plans on the true and on the estimated map.
- Check-to-planner loop (`plan_until_feasible`): the flat stretch x 0.6 to 1.4 m starting from a shift margin of −3 cm, then
  replayed in MuJoCo; and the whole course on the estimated map starting from the naive body (no body-height search, pitch
  gain 1).
- Timings are wall-clock in one process on a shared machine. The recorded run logs the 1-minute load average at its start
  and after each stage (`load_avg_1min`: 34, 33, 23 and 29). Ratios between methods run in the same process are more
  reliable than absolute values.

### Tips and pitfalls from running it

These cost me time in this module; each one is backed by a run named in Validation or Failure analysis.

- Check the map orientation against its generator, not by eye. A transposed or unflipped PGM still looks like a plausible
  arena. The cell-by-cell comparison with `make_arena.occupancy` (0 differences) is the only check that catches it.
- A map's free border is not reachable space. `arena.pgm` has a 0.5 m free strip outside the walls. My first random
  start-goal pairs included cells there; Dijkstra returned infinity for those pairs, the relative error became NaN, and Python's
  `max` silently skipped it, so a "4.4e-16" agreement was computed over fewer pairs than claimed. Pairs are now drawn inside the
  walls and required to be reachable (`assert np.isfinite(ref)`). The same strip made footprint points fall off the grid in
  the lookup check, where `lookup` returns its `outside` value −1 and the "error" read 1.66 m.
- Never grade a planner with its own ruler. The earlier version of this module measured the DWA clearance with the same
  lookup the planner uses and reported "exactly 0.0500 m, as required". Measured exactly, that run came to 37.5 mm. Any
  margin the planner enforces on an approximation needs a pad of at least the approximation's measured error, and the
  check needs an independent measurement.
- Tie the global inflation to the local margin. $r_\ell = r_i + m_p$ keeps the two planners consistent; with a larger local
  margin than the global one, the local planner refuses paths the global one keeps sending. When I raised $m_p$ from 5 to
  7 cm, $r_\ell$ had to move with it.
- Equal-cost paths are common on a grid, and A* picks one by tie-breaking. While testing I computed $r_\ell$ once as
  `0.164 + 0.05` (= 0.21400000000000002) and once as `0.214`, one floating-point step apart. The two A* paths from A to B
  have 190 cells each, differ in 29 of them, and their costs differ by 1.8e-15 (`tie_break` in `results.json`, which
  reruns this with the 5 cm margin of that time). The unknown box at path index 90 lands in the same cell on both paths, but
  the route DWA follows up to it does not: on one path DWA with recovery reached B in 23.0 s, on the other it stayed in
  front of the box for the full 90 s through 25 replans. Define test obstacles in world coordinates, and expect a local
  planner's success to depend on where exactly an obstacle sits relative to the route.
- An LP gives you a corner. If you command LP forces, you may command friction at its limit (the three-leg example above:
  FL at μ). Use the LP for the yes/no and the margin $s^*$, and a strictly convex objective (minimum norm) for the forces you
  send.
- A foothold is in the world frame; a swing target is not. Compute the swing leg's IK from the estimated base pose, or the
  base's error becomes the next foothold's error.
- A healthy check plot (`figures/crawl_check.png`): the CoM margin drops to the shift margin (about 3 cm) every time a leg
  lifts and never crosses zero; $s^*$ dips to about 14 to 20 N in three-leg stance and sits at about 30 to 40 N in four-leg stance (read off the figure); the
  friction ratio stays at or below the dashed μ line (it touches μ only where stage 2 fell back to the LP vertex). A broken
  plan shows margin or $s^*$ touching zero during a swing.
- Debug order for a falling replay: is the plan infeasible (check), are the feet where the plan says (foot error), are the
  feet slipping (stance foot velocity), are the forces at the cone edge (friction ratio). In this module those were, in order,
  a reach violation, an open-loop swing, and vertex forces.
- Report a planar error as a distance. The earlier `replay` returned the largest single x or y component and called it the
  base xy error. The Euclidean error can be up to √2 times larger; on the full course it is 48 mm for the true-map plan,
  where the per-axis maximum of the earlier run read 38 mm.

## Validation

All thresholds are in `validate.ACCEPT`. They were written before the recorded run, but after prototype runs of the same
experiments during development, so the advanced thresholds in particular were set knowing roughly what the prototypes gave
(for example a prototype touch-down error of 3.96 cm on the estimated map, with an earlier swing and cost design; the
prototypes' code and logs were not kept, so this and the other prototype numbers below are development notes without a
file behind them). Two rows
were added in this revision, before its run: `lookup_err_max_m` ≤ 0.02 m (the pad must cover the measured lookup error) and
`replan_loop_feasible`. `test_planning.py` asserts the same table from `results.json`. Recorded run: 27 of 27 checks pass,
wall time 430 s on a shared machine (`load_avg_1min` 23 to 34).

### Fundamental: map, distance transform, search

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| own map reader against the generator `make_arena.occupancy`: differing cells plus origin mismatches | 0 | ≤ 0 | `map_vs_generator_mismatch_cells` |
| EDT against `scipy.ndimage.distance_transform_edt`, max absolute | 0 m | ≤ 1e-12 m | `edt_vs_scipy_max_m` |
| Dijkstra cost against `scipy.sparse.csgraph.dijkstra` on the same graph, 20 pairs, max relative | 0 | ≤ 1e-9 | `dijkstra_vs_scipy_cost_rel_max` |
| A* cost against scipy, 20 pairs, max relative | 1.7e-15 | ≤ 1e-9 | `astar_vs_scipy_cost_rel_max` |
| weighted A* (w = 2): cost / (w × optimal), max of 20 pairs | 0.695 | ≤ 1 | `wastar2_cost_over_w_max` |
| cells expanded, A* / Dijkstra, median of 20 pairs | 0.156 | ≤ 0.5 | `astar_over_dijkstra_expanded_median` |

From A to B (`AB` in `results.json`), with $r_\ell$ = 0.234 m, $k$ = 4 m⁻¹, $\alpha$ = 1:

| Method | Cost | Length (m) | Cells expanded | Time (ms) |
|---|---|---|---|---|
| Dijkstra | 11.950 | 11.75 | 33919 | 705 |
| A* | 11.950 | 11.75 | 6041 | 224 |
| weighted A*, w = 1.5 | 12.200 | 11.54 | 1377 | 46 |
| weighted A*, w = 2 | 12.486 | 11.51 | 407 | 16 |
| weighted A*, w = 5 | 12.749 | 11.51 | 182 | 9 |
| scipy Dijkstra (all cells, compiled) | 11.950 | | | 16 |

The octile lower bound from A to B is 11.19 m (Theory), 94% of the optimal cost 11.95. Over the 20 random pairs, A* expanded a
median 15.6% of Dijkstra's cells and took 21% of its time; weighted A* with w = 2 expanded 0.8% and its cost was at most 1.389
times the optimum (median 1.187), within the bound of 2. Median times: Dijkstra 501 ms, A* 108 ms, weighted A* 6.8 ms, and
scipy's compiled Dijkstra over the whole map 15 ms. scipy's compiled Dijkstra settles every reachable cell about 33 times
faster than the pure-Python Dijkstra; the ratios between methods are what carries over to compiled code. The own EDT took
0.25 s against scipy's 4.4 ms.

The inflation weight trades length for clearance (`alpha_sweep`): with α = 0 the path is 11.51 m long and passes 0.267 m from
an obstacle (centre clearance, just above $r_\ell$); with α = 1 it is 11.75 m and keeps 0.577 m; α = 5 adds 29 mm of length
for 34 mm more clearance. Most of the benefit comes from the first unit of weight.

![Cells expanded (blue) and paths (amber) for Dijkstra, A* and weighted A*](figures/global_search.png)

![Cells expanded and cost per method from A to B; path length against clearance for three inflation weights](figures/search_comparison.png)

### Intermediate: the local planner

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| unicycle closed form against `solve_ivp` (rtol 1e-12), 10 (v, ω) pairs, 2 s, max | 9.2e-11 m | ≤ 1e-6 m | `unicycle_vs_ivp_max_m` |
| clearance lookup against the exact distance to the occupied squares, 1320 footprint points, max error / (c/√2) | 0.518 | ≤ 1 | `lookup_err_max_over_bound` |
| same, max error, against the 2 cm pad the planner adds to its margin | 18.3 mm | ≤ 20 mm | `lookup_err_max_m` |
| DWA reaches B on the prior map | 1 | ≥ 1 | `dwa_free_reached` |
| smallest exact footprint clearance (rectangle to occupied squares), DWA and DWA + recovery, all three worlds | 0.0545 m | ≥ 0.05 m | `dwa_min_clearance_all_m` |
| pure pursuit hits the unknown box, exact clearance ≤ 0 (it has no collision check; expected) | 1 | ≥ 1 | `pp_box_collided` |
| DWA with recovery and replanning reaches B in all three worlds | 1 | ≥ 1 | `dwa_replan_reached_all` |
| decision time of DWA + recovery, 95th percentile, worst world | 15.6 ms | ≤ 100 ms (10 Hz) | `dwa_decision_ms_p95` |

The lookup was above the exact clearance at 43% of the 1320 points (`lookup_underestimates_frac` = 0.57), so it is
optimistic almost as often as not, by up to 18.3 mm there. Along the closed-loop runs the largest optimism was 23.3 mm
(`box_dwa_brake_replan.lookup_minus_exact_max_m`), more than on the random points and more than the pad; see Failure analysis.

Every run, with the exact clearance (`min_clear_m`), the clearance the planner saw (`min_clear_lookup_m`) and the 95th
percentile of the decision time:

| World | Controller | Reached | Collided | Time (s) | Exact min clearance (m) | Looked-up min (m) | Length (m) | Replans | Decision p95 (ms) |
|---|---|---|---|---|---|---|---|---|---|
| prior map | pure pursuit | 1 | 0 | 19.0 | 0.181 | 0.191 | 11.4 | 0 | 0.10 |
| prior map | DWA | 1 | 0 | 21.8 | 0.236 | 0.246 | 11.3 | 0 | 14.6 |
| prior map | DWA + recovery | 1 | 0 | 21.8 | 0.236 | 0.246 | 11.3 | 0 | 15.6 |
| prior map | DWA (braking test) + recovery | 1 | 0 | 21.8 | 0.236 | 0.246 | 11.3 | 0 | 47.2 |
| unknown box | pure pursuit | 0 | 1 | 8.4 | −0.050 | −0.016 | 5.0 | 0 | 0.11 |
| unknown box | DWA | 1 | 0 | 22.9 | 0.059 | 0.070 | 11.7 | 0 | 28.1 |
| unknown box | DWA + recovery | 1 | 0 | 22.9 | 0.059 | 0.070 | 11.7 | 0 | 13.0 |
| unknown box | DWA (braking test) + recovery | 1 | 0 | 28.3 | **0.047** | 0.070 | 12.2 | 1 | 44.9 |
| unknown box | DWA, margin 5 cm, no pad | 1 | 0 | 23.2 | **0.038** | 0.050 | | 0 | |
| unknown wall | pure pursuit | 0 | 1 | 11.9 | −0.013 | −0.013 | 7.1 | 0 | 0.11 |
| unknown wall | DWA | 0 | 0 | 90.0 | 0.071 | 0.071 | 7.8 | 0 | 14.0 |
| unknown wall | DWA + recovery | 1 | 0 | 34.9 | 0.054 | 0.070 | 14.7 | 1 | 13.4 |
| unknown wall | DWA (braking test) + recovery | 0 | 0 | 90.0 | 0.059 | 0.070 | 8.3 | 24 | 35.3 |
| unknown wall | DWA + recovery, margin 5 cm, no pad | 1 | 0 | 34.8 | **0.036** | 0.050 | | 1 | |

Bold: below the required 5 cm of true clearance. The acceptance row covers DWA and DWA + recovery, the configurations this
module recommends; the braking variant and the unpadded runs are shown because they fail it.

Pure pursuit reaches B on the prior map 2.8 s sooner than DWA, cutting closer to the boxes (0.181 m against 0.236 m exact). With
the unknown box it drives into it after 8.4 s. DWA passes the box on its own with 59 mm of true clearance while it saw 70 mm.
The unknown wall closes the gap the global path uses; DWA alone stays in front of it for the full 90 s, and only the stuck
detector, a 1.5 s back-up and an A* replan on the updated map get the robot around the blue pillar (14.7 m instead of 11.3 m).

Decision times: the p95 of DWA + recovery is at most 15.6 ms over the three worlds. Plain DWA reached 28.1 ms in the box
world against 13.0 ms with recovery, with the same decisions; the difference between two runs of identical computation is
machine load. The braking variant reached 47.2 ms (`dwa_brake_decision_ms_p95_max`), inside the 100 ms budget of a 10 Hz
loop. The same code gave 90.5 ms in the previous recorded run of this module and 107.1 ms in the one before, over the
budget: its p95 doubles with the machine's load, so on this machine it does not reliably run in real time.

![Pure pursuit, DWA and DWA with recovery in the three worlds; red cross: collision](figures/local_planner.png)

![Footprint clearance along the box and wall runs: the planner's lookup (blue) against the exact rectangle distance (grey), with the planner margin at 5 cm (dashed) and at 7 cm (solid); dots: the exact minimum of each run](figures/clearance_exact.png)

![One recorded DWA decision in the box world, 1.16 m before the box: every candidate rollout, admissible (green) or not (red), the step's carrot and the command the run chose](figures/dwa_window.png)

The decision in `dwa_window.png` is step 73 of the recorded box run (t = 7.3 s, base 1.16 m from the box surface,
`dwa_window_fig`), recomputed from the logged velocity and carrot and asserted equal to the logged command: v = 0.60 m/s,
ω = −0.35 rad/s, 109 of 189 candidates admissible. The carrot lies on the global path, inside the box the prior map does not
contain. The candidates that turn left toward it are rejected because the footprint's front corners would come within 7 cm of
the box (by the lookup) within 2 s, and the chosen arc swings right of it at full speed.

[Video: the Go2 posed along the DWA run in the wall world (kinematic trot, 2x speed)](media/arena_dwa.mp4)

![Still from the arena video](media/arena_dwa.png)

### Advanced: footholds, the kinodynamic check and MuJoCo

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| LP: s* > 0 exactly when the CoM is inside the stance triangle, 300 random flat stances | 1.000 | ≥ 1 | `lp_vs_polygon_agree` |
| stage-2 forces: wrench residual, max over force (N) and moment (N m) components | 5.1e-05 | ≤ 1e-3 | `lp_wrench_residual_max_N` |
| infeasible check samples, plan on the true map | 0 of 1761 | ≤ 0 | `check_infeasible_true` |
| infeasible check samples, plan on the estimated map | 0 of 1761 | ≤ 0 | `check_infeasible_est` |
| check-to-planner loop ends with a check-feasible plan, from both bad starts | 1 | ≥ 1 | `replan_loop_feasible` |
| selected footholds closer than a foot radius to a true edge, true map | 0.000 | ≤ 0.02 | `foot_on_edge_frac_selected_true` |
| same, estimated map | 0.000 | ≤ 0.05 | `foot_on_edge_frac_selected_est` |
| touch-down height error (true surface − planned), 95th percentile, estimated map | 2.3 mm | ≤ 20 mm | `touchdown_err_p95_est_m` |
| touch-down height error, max, estimated map | 15.1 mm | ≤ 30 mm | `touchdown_err_max_est_m` |
| checker verdict against MuJoCo (tilt > 5° or planar base error > 5 cm) for CoM margins +3, 0, −3 cm | 1.00 | ≥ 1 | `checker_vs_physics_agree` |
| full course in MuJoCo, true-map plan: no fall and final base error < 0.10 m | 1 | ≥ 1 | `replay_true_ok` |
| full course in MuJoCo, estimated-map plan: same | 1 | ≥ 1 | `replay_est_ok` |
| full course, true-map plan: planar base error against the plan, $\max_t \lVert (e_x, e_y) \rVert$ | 0.048 m | ≤ 0.10 m | `replay_true_xy_err_max_m` |

Each crawl plan has 88 footholds and lasts 88 s (0.050 m/s). Planning took 307 ms and the check 5.9 ms per sample (two LPs
and one QP) on the estimated map. Nominal footholds put 6.8% of the feet within a foot radius of a true edge; the selected
ones put none, on either map. In the replays the planar base error stayed within 0.048 m (true-map plan) and 0.044 m
(estimated-map plan) of the plan, with tilt at most 4.7° and 5.7°, and ended 4.4 mm and 4.7 mm from the planned final pose.
The base ran a median 10.8 mm below the plan, which is the foot's soft-contact sink (MODULE_SPEC: 13 mm) and not a planning
error.

CoM margin and physics (`margin_+0.03`, `margin_+0.00`, `margin_-0.03`):

| Shift margin | Infeasible samples | Smallest CoM margin in the check | Max tilt in MuJoCo | Max planar base error |
|---|---|---|---|---|
| +3 cm | 0 | 26.1 mm | 1.4° | 22 mm |
| 0 | 10 | −1.1 mm | 14.1° | 105 mm |
| −3 cm | 17 | −15.9 mm | 23.1° | 191 mm |

With a zero shift margin the planned CoM sits on the triangle's edge, but the full-body CoM moves with the swing leg, and the
check measured 1.1 mm outside. In MuJoCo the base then rolled up to 14.1°; it did not fall (`fell` = 0), but it left the
plan by 105 mm.

The check fed back into the planner (`replan_loop_flat`, `replan_loop_course_est`; `log` holds every iteration):

| Start | Iteration | Shift margin | Height search | Pitch gain | First failure of the check |
|---|---|---|---|---|---|
| flat stretch, margin −3 cm | 1 | −3 cm | on | 0.5 | contact forces at t = 1.50 s |
| | 2 | −2 cm | on | 0.5 | contact forces at t = 1.50 s |
| | 3 | −1 cm | on | 0.5 | contact forces at t = 1.50 s |
| | 4 | 0 | on | 0.5 | contact forces at t = 1.80 s |
| | 5 | +1 cm | on | 0.5 | none; in MuJoCo 1.65° tilt, 22 mm planar base error |
| whole course, estimated map, naive body | 1 | +3 cm | off | 1.0 | reach leg 1 at t = 35.70 s |
| | 2 | +3 cm | on | 1.0 | reach leg 2 at t = 56.75 s |
| | 3 | +3 cm | on | 0.5 | none; equal to the default plan |

![Foothold cost on the true and on the estimated map, nominal and selected footholds](figures/footholds.png)

![The check along the estimated-map plan: body height and pitch, CoM margin, LP margin s*, friction ratio of the commanded forces (grey bands: RL swings)](figures/crawl_check.png)

![MuJoCo against the check: roll for three shift margins; foot error with open-loop and world-frame swing; planar base error along the course](figures/physics_replay.png)

![Touch-down height error of every foothold along the course](figures/touchdown_error.png)

[Video: the true-map plan executed in MuJoCo over the whole course, footholds in amber (4.1x speed)](media/crawl_course.mp4)

![Still from the crawl video](media/crawl_course.png)

## Failure analysis

Numbers here come from `results.json` unless a sentence says "prototype": those are from development runs whose code and
logs were not kept, reported as I saw them and not reproducible from this repository.

### The planner's own clearance was optimistic

`clearance_exact.png` shows it. In the earlier version of this module the planner kept 5 cm on its looked-up clearance and the
experiment measured the result with the same lookup, so the run reported exactly 0.0500 m. Measured exactly against the
occupied squares, the same configuration comes to 37.5 mm in the box world (`box_dwa_nopad`, at step 136, where the lookup
read 51.6 mm) and 36.3 mm in the wall world (`wall_dwa_replan_nopad`). The planner sat on its 5 cm line for seconds at a time
(the dashed blue curves), and wherever the field's interpolation was optimistic, the true distance was up to 14 mm less (51.6 against 37.5 mm, 50.1 against 36.3 mm). A
planner that rides its margin turns any optimism of its clearance estimate directly into lost clearance.

The fix is a pad: the planner keeps 7 cm on the lookup, 5 cm required plus 2 cm, the measured 18.3 mm lookup error rounded up,
and the global lethal radius moves with it to 0.234 m. With it, the exact minimum over DWA and DWA + recovery is 54.5 mm. The
pad is an engineering number and not a bound. On the braking variant the lookup was 23.3 mm optimistic at one pose, more
than the pad, and its exact minimum was 46.8 mm (`box_dwa_brake_replan`), below the requirement. The rigorous bound derived in
Theory is 45.8 mm, and a pad that large would remove most of the arena's narrow passages from the costmap. The better repair
is to check the chosen rollout once more with the exact distance (`rect_clearance` took 0.58 ms per pose on 300 random arena poses in the recorded run, `rect_clearance_ms_per_pose`) and
keep the cheap lookup for scoring the 189 candidates.

### A local planner cannot leave a dead end

The figure `local_planner.png` (right) shows it. With the wall closing the gap, DWA without recovery spends 90 s in front of it
(`wall_dwa`: reached 0, 7.8 m driven). Every admissible velocity scores lower than staying near the carrot, which is on the far side of the wall. Nothing in the dynamic window can know that the way round is
behind the robot; that knowledge is in the global map.

The first fix I tried was Fox's own admissibility (`brake=True`: admissible if the robot can still brake to rest). It made things
worse. Only a short braking path is checked, so the robot drives up to the obstacle until its footprint is at the margin, and
from there every turn sweeps a corner of the 0.742 × 0.328 m rectangle into it. In the wall world it stayed pinned for 90 s
through 24 recoveries (`wall_dwa_brake_replan`). Its decisions are also slower: in the prior-map world 35.7 ms median against
12.4 ms (`free_dwa_brake_replan`, `free_dwa_replan`), because the braking path is integrated in 20 ms steps. In the wall world the
medians are 16.6 and 10.5 ms, because the pinned robot is nearly at rest and its braking paths are short. In a
prototype with forward-only velocities, the robot turned in place at 0.05 rad/s for 20 s at 5.3 cm clearance, because faster
turns broke the margin within the 2 s rollout. A rectangular footprint, not the planner, is what makes turning in place
expensive; a circular robot of radius $r_i$ would not have had the problem, a circle of radius $r_c$ would never have fit.

### The swing foot placed relative to the planned base

`blockfield_openloop` against `blockfield_world`, `physics_replay.png` middle. When every leg tracks its foot relative to the
planned base, the worst stance foot drifts away from its foothold step after step and the robot falls in the block field
(max tilt 180°). With the swing leg aimed at its world foothold through the measured base pose,
the stance feet stay within 10.7 mm of their footholds (95th percentile, xy) and the tilt stays at or below 2.1°. The cause, found by logging the feet in a prototype: the base was 3 cm ahead of its plan,
each new foot landed 3 cm off its foothold, the body then followed the feet, and nothing corrected it. On the blocks, 3 to 4.5 cm
was enough for a foot to land on a block edge. This is the point where planning depends on state estimation: the replay uses
MuJoCo's base pose, and an estimator's drift would come back as foothold error.

### Vertex forces on the slope

`slope_vertex` against `slope_qp`. Commanding the stage-1 LP forces with vertical normals on the 12° slope, the median friction
ratio of the commanded forces was 0.80, exactly μ: the LP put every foot on the corner of the friction
pyramid. In MuJoCo the robot fell (base error 0.57 m, tilt
180°). In an earlier prototype with different footholds the same forces made all four feet creep down
the slope together at about 2 cm/s; module 03's creep model predicts 0.04 mm/s for this model's `impratio` = 100, so that was
friction saturation, not soft-contact creep. Stage-2 forces with the map's normals keep the median ratio at
0.34 and the base within 0.020 m. The maximum ratio is still
0.80: in 5 samples over all plans of the run, module 08's active-set solver did
not converge from the degenerate stage-1 vertex within its 300 iterations, and the stage-1 forces were kept. On the slope in
three-leg stance the minimum-norm forces also load the lightly loaded foot's tangential direction as much as the others, so
its ratio reaches the pyramid face (0.57) where vertical forces would need only tan 12° = 0.21. A friction-weighted objective
would fix both.

### The body height that ignores the swing

`naive_body`: the crawl with the body at the nominal height above the mean foot height and the full terrain pitch. The check
flags 11 samples, all reach (reach leg 0, reach leg 2, reach leg 3), the first at base x = 2.49 m, with pitch up to
25°. In each, the swing foot lifted over a riser comes closer to the hip than the folded-knee limit of 0.0905
m. This is the check doing its job: closed-form IK has no solution there, so no joint target exists for that foot. I did not
execute this plan in MuJoCo. I first fixed it by hand (body-height search, half the terrain pitch); `plan_until_feasible` now
reaches the same settings from the check's failure reasons in three plans (Theory, "From a failed check back to the planner").

### A 5 cm grid is coarse for a 2.2 cm foot

On a 5 cm grid the edge distance of a cell can only be 0.025, 0.0354, 0.075, 0.0791 m and so on (enumerated with
`edge_distance` on a single raised cell), so the hard limit $d_e \ge r_\min$ = 0.022 m
never rejects a cell: every labelled region of the true map is 100% valid (`foothold_valid_frac_true`), and edges act only through
the soft term. In the block field, 10 cm blocks are 2 × 2 cells, every cell touches a block edge, and the same-surface plane fit
still reports a median slope of 6.5° on level block tops (`rough_slope_median_deg`), because
neighbouring blocks within 2.2 cm of each other enter the fit. The selection still worked here: no selected foothold is within a
foot radius of a true edge, against 6.8% of the nominal ones. A 2 cm map, or foothold candidates between cell
centres, would be needed for terrain finer than this course.

### What the estimated map does not show

The map knows 65% of its cells (`map_known_frac`): nothing under the robot's start, and less behind stair risers
and at the sides. With the estimated map, 59% of flat interior cells and 78% of stair cells are valid footholds
(`foothold_valid_frac_est`); of the invalid ones, 98% and 77% are unknown cells (`foothold_invalid_unknown_frac_est`). The
largest touch-down error, 15.1 mm, is at x = 3.025 m, the first cell of a tread, where the map holds 22.5 cm
against a true 24.0 cm (`touchdown_err_max_est_at`): a cell whose height mixes the two levels (module 12, "Mixed cells at
stair edges"). The foot then touches down earlier than planned. The swing apex uses the max-filtered map, which kept the swing clear of every true riser in this
run, but the check would not see a riser that the map misses entirely.

### What this experiment does not test

- The crawl is quasi-static (0.05 m/s). The check assumes zero rate of angular momentum; a trot or any dynamic gait needs the
  full centroidal model and contact timing.
- The replay uses MuJoCo's base pose for the swing targets. Module 11's estimator would replace it, and its drift would add
  directly to foothold error.
- DWA plans for a unicycle. The arena video poses the Go2 kinematically along that plan; the gait itself is not simulated there.
- Timings were measured on a shared machine (`load_avg_1min` 23 to 34 during the recorded run); compare ratios, not
  absolute times.
- Only one course, one seed of the block field and one map noise seed.
- Everything here runs once, offline, before the robot moves. Corbères et al. (2025) run the same two decisions while walking
  on ANYmal: the combinatorial choice of a contact surface by a mixed-integer program at 3 to 5 Hz, and the foot position on
  that surface by a QP projection at 50 Hz, inside a whole-body MPC. The foothold cost and `project_polygon` of this module are
  the offline versions of those two pieces.
- The crawl's route is fixed (y = 0). Footholds and body motion adapt to the terrain, but no search chooses a route around
  terrain that has no valid footholds; a planner over a traversability cost would.

## References

- P. E. Hart, N. J. Nilsson, B. Raphael, "A formal basis for the heuristic determination of minimum cost paths", *IEEE
  Transactions on Systems Science and Cybernetics*, 4(2), 1968 (A*, admissibility and optimality).
- E. W. Dijkstra, "A note on two problems in connexion with graphs", *Numerische Mathematik*, 1, 1959.
- I. Pohl, "Heuristic search viewed as path finding in a graph", *Artificial Intelligence*, 1(3), 1970 (weighted heuristic search).
- M. Likhachev, G. Gordon, S. Thrun, "ARA*: Anytime A* with provable bounds on sub-optimality", NIPS, 2003 (the $w$-bound
  for weighted A* without reopening closed nodes, under a consistent heuristic).
- P. F. Felzenszwalb, D. P. Huttenlocher, "Distance transforms of sampled functions", *Theory of Computing*, 8, 2012, section 2
  (the 1-D lower envelope algorithm used in `_edt1d`).
- D. Fox, W. Burgard, S. Thrun, "The dynamic window approach to collision avoidance", *IEEE Robotics & Automation Magazine*,
  4(1), 1997 (dynamic window, admissible velocities, objective function).
- R. C. Coulter, "Implementation of the pure pursuit path tracking algorithm", Carnegie Mellon University, CMU-RI-TR-92-01, 1992.
- S. Macenski, F. Martín, R. White, J. Ginés Clavero, "The Marathon 2: A Navigation System", IROS, 2020 (Nav2, whose inflation
  layer and controllers this repository's `src/go2_nav_sim/config/nav2_params.yaml` configures).
- R. B. McGhee, A. A. Frank, "On the stability properties of quadruped creeping gaits", *Mathematical Biosciences*, 3, 1968
  (static stability of the crawl).
- M. Wermelinger, P. Fankhauser, R. Diethelm, P. Krüsi, R. Siegwart, M. Hutter, "Navigation planning for legged robots in
  challenging terrain", IROS, 2016 (slope, roughness and step features against critical values; via module 12).
- T. Corbères, C. Mastalli, W. Merkt, J. Shim, I. Havoutis, M. Fallon, N. Mansard, T. Flayols, S. Vijayakumar, S. Tonneau,
  "Perceptive locomotion through whole-body MPC and optimal region selection", *IEEE Access*, 13, 2025 (contact surfaces
  from an elevation map with about 4 cm safety margins, footstep projection by QP; the step beyond this module's crawl).
- J. Nocedal, S. J. Wright, *Numerical Optimization*, 2nd ed., Springer, 2006, ch. 12 and 16 (KKT conditions, active sets),
  through module 08's solver.
