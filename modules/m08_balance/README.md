# Module 08 · Balance and stability

## Objective

Decide whether the standing Go2 is balanced, how much margin it has, and which foot forces keep it balanced. The fundamental
level computes the centre of mass (CoM), the support polygon and the static stability margin, and predicts the foot loads
from statics. The intermediate level distributes the ground reaction forces (GRF) with a quadratic program (QP) that keeps
every force inside a friction pyramid and every joint torque inside its limit, solved by an active-set method written here,
and builds a standing balance controller on it. The advanced level pushes the robot with impulses of increasing size,
measures the largest impulse it survives without stepping, compares that with a capture-point bound, and checks the
centroidal momentum against Pinocchio, MuJoCo and Newton's laws. Afterwards the reader can write a GRF-distribution balance
controller, say why a push is or is not recoverable, and compute the momentum quantities that locomotion controllers use.

## Prerequisites

Chapter link: [chapter 7, Make it walk](../../docs/07-make-it-walk.md), Task 4, tilts and lowers the Gazebo Go2's trunk through
CHAMP's body-pose command with the feet on the ground. This module computes when such a pose can be held at all (support
polygon, margin), which foot forces hold it, and how large a push it survives.

[Module 05](../m05_dynamics/README.md) (`Tree`: kinematics, RNEA, body Jacobians, spatial inertias) and
[module 07](../m07_control/README.md) (contact Jacobian, the split $\tau = g_j - J_j^\top f$ of the standing robot, friction
loss as a torque disturbance). Convex hulls, linear least squares, the Karush-Kuhn-Tucker (KKT) conditions of a convex QP,
and the linear inverted pendulum. Python with NumPy; SciPy and Pinocchio only for checking.

## Theory

Notation: $m$ = 15.2064 kg total mass (`fundamental.stand.mass_kg`), $g$ = 9.81 m/s², $e_z$ the world up axis,
$p_i \in \mathbb{R}^3$ the contact point of foot $i$ (on the floor under the foot-sphere centre), $f_i$ the force the ground
applies to foot $i$ (world frame), $f = [f_1; \dots; f_4] \in \mathbb{R}^{12}$, $c$ the CoM, $[a]_\times$ the cross-product
matrix of $a$. Joint vectors are in FL, FR, RL, RR × hip, thigh, calf order.

### Centre of mass

Body $k$ has mass $m_k$, COM offset $c_k$ in its own frame, and world pose $(R_k, o_k)$ from forward kinematics:

$$ c = \frac{1}{m}\sum_k m_k\,(o_k + R_k c_k), \qquad m = \sum_k m_k. $$

### Support polygon and static margin

On flat ground with no adhesion, $f_{i,z} \ge 0$. The centre of pressure (CoP) is the point on the floor about which the
contact forces have no horizontal moment:

$$ p_{\mathrm{cop}} = \frac{\sum_i f_{i,z}\,p_i}{\sum_i f_{i,z}}, $$

a convex combination of the contact points, so it lies in their convex hull, the support polygon. Standing still, the
horizontal moment of gravity about the CoP must vanish, which forces $p_{\mathrm{cop}} = (c_x, c_y)$. The robot can therefore
stand still only if the CoM ground projection lies in the support polygon. With the polygon's vertices $v_k$ in
counter-clockwise order and edges $e_k = v_{k+1} - v_k$, the signed distance of a point $x$ to the line of edge $k$ is
$(e_k \times (x - v_k))_z / \|e_k\|$, and the static stability margin (McGhee and Frank, 1968) is

$$ s = \min_k \frac{e_{k,x}(c_y - v_{k,y}) - e_{k,y}(c_x - v_{k,x})}{\|e_k\|}, $$

positive inside. For a point inside a convex polygon this equals the distance to the boundary.

### Static foot loads

With no friction used, force and moment balance about the CoM projection give three equations in the four normal forces:

$$ \begin{bmatrix} 1 & 1 & 1 & 1 \\ p_{1,x} - c_x & \cdots & \cdots & p_{4,x} - c_x \\ p_{1,y} - c_y & \cdots & \cdots & p_{4,y} - c_y \end{bmatrix}
   \begin{bmatrix} f_{1,z} \\ \vdots \\ f_{4,z} \end{bmatrix} = \begin{bmatrix} m g \\ 0 \\ 0 \end{bmatrix}. $$

One direction is free: the diagonal "twist" $(+,-,-,+)$ that loads one diagonal pair and unloads the other. The minimum-norm
solution $f_z = A^\top (A A^\top)^{-1} b$ sets it to zero.

Worked example, the Go2 after `sim.stand` (`fundamental.stand`): CoM at (−0.0233, 0.0000, 0.2355) m, contact points at
x = +0.1901 m (front) and −0.1968 m (rear), y = ±0.1428 m. The polygon's middle is at x = −0.0033 m, so the CoM is 2.0 cm
behind the middle of the 0.387 m long polygon (2.3 cm is its distance from x = 0), and the rear legs carry more: the formula
gives 33.45 N per front foot and 41.13 N per rear foot. The margin is 14.28 cm, set by the side edges. Lifting one foot
leaves a triangle whose diagonal passes 1.18 cm from the CoM: lifting a front foot keeps the CoM inside (s = +1.18 cm),
lifting a rear foot puts it outside (s = −1.18 cm) (`fundamental.tripod_margin_m`). A static walk must shift the CoM before
it lifts a rear leg.

### Whole-body Newton-Euler and the desired wrench

For the whole robot, only gravity and the contact forces are external. With $L_G$ the angular momentum about the CoM,

$$ m\ddot c = \sum_i f_i - m g\,e_z, \qquad \dot L_G = \sum_i (p_i - c) \times f_i
   \quad\Longleftrightarrow\quad
   \underbrace{\begin{bmatrix} I_3 & \cdots & I_3 \\ [p_1 - c]_\times & \cdots & [p_4 - c]_\times \end{bmatrix}}_{A_w(c,\,p)} f
   = \begin{bmatrix} m(\ddot c + g e_z) \\ \dot L_G \end{bmatrix}. $$

The balance controller chooses $\ddot c$ and $\dot L_G$ by PD laws on the CoM and on the base orientation $R$ (target $R_d$):

$$ F_d = m\left(K_p (c_d - c) - K_d \dot c + g e_z\right), \qquad
   \tau_d = I_c\left(K_r \log(R_d R^\top) - K_\omega\,\omega\right), \qquad w_d = [F_d;\ \tau_d], $$

with $K_p = \omega_n^2$, $K_d = 2\zeta\omega_n$ (and the same for the attitude with $\omega_r$, $\zeta_r$), $\log$ the
axis-angle vector, $\omega$ the base angular velocity in the world frame and $I_c$ the locked rotational inertia about the CoM
(next section but one). The gains used are $\omega_n$ = 12 rad/s, $\zeta = \zeta_r = 1$, and $\omega_r$ = 15 rad/s for the CoM sweep, the pushes and the break-it runs, but
$\omega_r$ = 30 rad/s for standing and the two steps (`GAINS_HOLD`): the steady attitude error of a held pose falls as $1/\omega_r^2$,
while a stiffer tilt loop lowers the push limit (Failure analysis, friction loss).

### The GRF quadratic program

Coulomb friction keeps each force in the cone $\sqrt{f_{i,x}^2 + f_{i,y}^2} \le \mu f_{i,z}$, with $\mu$ = 0.8 for the Go2
foot (MJCF). The cone is not linear; the pyramid $|f_{i,x}| \le \mu' f_{i,z}$, $|f_{i,y}| \le \mu' f_{i,z}$ with
$\mu' = \mu/\sqrt 2$ = 0.566 lies inside it (its corners touch the cone), so any force the pyramid allows is one the cone
allows. The joint torques follow from the static rows of the floating-base equation
$M\ddot q + h = S^\top\tau + J_c^\top f$ (module 07) with $\ddot q = 0$, $\dot q = 0$:

$$ \tau = g_j(q) - J_j^\top f, $$

where $g_j$ are the joint rows of the gravity vector and $J_j$ the joint columns of the 12 × 18 contact Jacobian. The torque
limits $|\tau| \le \tau_{\max}$ (23.7, 23.7, 45.43 N m) are therefore linear in $f$. The QP is

$$ \min_f\ (A_w f - w_d)^\top S\,(A_w f - w_d) + \alpha\|f\|^2
   \quad \text{s.t.}\quad
   \begin{cases} \pm f_{i,x} - \mu' f_{i,z} \le 0,\ \ \pm f_{i,y} - \mu' f_{i,z} \le 0 \\ 0 \le f_{i,z} \le f_{\max} \\
   -J_j^\top f \le \tau_{\max} - g_j,\ \ J_j^\top f \le \tau_{\max} + g_j \end{cases} $$

with $S$ = diag(1, 1, 1, 20, 20, 10), $\alpha = 10^{-3}$ and $f_{\max}$ = 150 N: 12 unknowns, 24 friction, 24 torque and
0 equality constraints. Writing it as $\tfrac12 f^\top H f + g^\top f$ gives $H = 2(A_w^\top S A_w + \alpha I)$, positive
definite for any $\alpha > 0$, so the optimum is unique. The $\alpha$ term picks the internal forces: among force sets that
produce the same wrench, the smallest. The constraints $A f \le b$ make $f$ optimal if and only if multipliers $y$ exist
with (KKT)

$$ H f + g + A^\top y = 0, \qquad y \ge 0, \qquad A f \le b, \qquad y_k\,(b - A f)_k = 0. $$

The primal active-set method (Nocedal and Wright, algorithm 16.3) keeps a working set $W$ of constraints held as equalities
and solves the equality-constrained step

$$ \begin{bmatrix} H & A_W^\top \\ A_W & 0 \end{bmatrix}\begin{bmatrix} p \\ \lambda \end{bmatrix}
   = \begin{bmatrix} -(H f + g) \\ 0 \end{bmatrix}. $$

If $p = 0$ and $\lambda \ge 0$, the KKT conditions hold and it stops. If $p = 0$ and some $\lambda_k < 0$, constraint $k$ pulls
the wrong way and leaves $W$. If $p \ne 0$, it moves $f \leftarrow f + \alpha p$ with the largest $\alpha \le 1$ that stays
feasible and adds the blocking constraint to $W$. A step with $\alpha > 0$ lowers the cost strictly, so a working set left by
such a step cannot recur. A zero-length step ($\alpha = 0$: the blocking constraint is already at its bound, a degenerate
point) changes $W$ without lowering the cost, and a run of such steps can cycle; the finite-termination argument for
algorithm 16.3 assumes nonzero steps. Finite termination on degenerate problems then rests on an anti-cycling rule. The
solver here takes the lowest index among tied blocking constraints, after Bland's rule (Bland, 1977), but drops the constraint
with the most negative multiplier, so it is not Bland's rule in full and termination is not proven for it. In the
experiments no solve failed to converge (the solver raises an error), and the most iterations over the 300 random problems
was 32 (`qp_iterations_max`). It needs a feasible start: the previous tick's solution, else equal vertical loads, else
$f = 0$, which is feasible whenever the legs' own gravity torques are inside the limits.

### Centroidal momentum

The centroidal momentum $h_G = [m\dot c;\ L_G]$ is linear in the generalised velocity $v$ (module 05's native velocity:
base linear and angular velocity in the base frame, then $\dot q$). Body $k$ has spatial velocity $J_k v$ and spatial inertia
$I_k$, both in its own coordinates (Featherstone's [angular; linear] order), so its spatial momentum is $I_k J_k v$. Let $G$ be
the frame at the CoM with world axes and ${}^k X_G$ the motion transform from $G$ to body $k$. Momenta are force-like, and
${}^G X_k^* = ({}^k X_G)^\top$, so

$$ h_G = \sum_k ({}^k X_G)^\top I_k J_k\, v = A_G(q)\,v. $$

$A_G$ is the centroidal momentum matrix (Orin, Goswami and Lee, 2013). Its rows for $L_G$ against the base angular velocity
give the locked inertia: with the joints still, the robot is one rigid body and $L_G = I_c\,\omega$, so with
$\omega_{\mathrm{body}} = R^\top\omega$, $I_c = A_G[4{:}6, 4{:}6]\,R^\top$. The whole-body Newton-Euler law becomes

$$ \dot h_G = \begin{bmatrix} \sum_i f_i - m g e_z + f_{\mathrm{push}} \\ \sum_i \left((p_i - c)\times f_i + n_i\right) + (p_{\mathrm{push}} - c)\times f_{\mathrm{push}} \end{bmatrix}, $$

with $n_i$ the contact torques (the Go2 foot contact has condim 6, so MuJoCo transmits torsional and rolling torques).
Internal torques (motors, joint damping, friction loss) do not appear: they cannot change the total momentum.

### Push recovery and the capture point

Holding the CoM height $z$ constant and neglecting $\dot L_G$, the horizontal Newton-Euler rows reduce to the linear inverted
pendulum (LIP) (Kajita et al., 2001), here along the push direction with CoP $p$ and an external acceleration $a$ from the push:

$$ \ddot x = \omega_0^2 (x - p) + a, \qquad \omega_0 = \sqrt{g/z}. $$

The capture point $\xi = x + \dot x/\omega_0$ (Pratt et al., 2006; the extrapolated CoM of Hof et al., 2005) obeys
$\dot\xi = \omega_0(\xi - p) + a/\omega_0$. After the push ($a = 0$) the CoM comes to rest over $p$ only if $\xi$ can be held
at $p$; with $p$ confined to the polygon, the robot can stop without stepping iff $\xi$ ends the push inside the polygon. Let
the far edge be at distance $e$ along the push and hold the CoP there from the start, $p = e$, which is the most a
controller can do within the LIP model. With $\sigma = \xi - e$, $\sigma(0) = -e$ (start at rest, $x = 0$) and a constant push
$a = F/m$ for $\Delta t$:

$$ \dot\sigma = \omega_0\sigma + a/\omega_0 \ \Rightarrow\ \sigma(\Delta t) = -e\,e^{\omega_0\Delta t} + \frac{a}{\omega_0^2}\left(e^{\omega_0\Delta t} - 1\right). $$

Recovery needs $\sigma(\Delta t) \le 0$, and the impulse is $J = m a \Delta t$, so

$$ J_{\max} = m\,\omega_0\,e \cdot \frac{\omega_0\Delta t\; e^{\omega_0\Delta t}}{e^{\omega_0\Delta t} - 1}
   \ \xrightarrow{\ \Delta t \to 0\ }\ m\,\omega_0\,e. $$

The second factor is the gain from a push that lasts long enough for the CoP to work against it. On the Go2,
$\omega_0$ = √(9.81/0.2355) = 6.45 rad/s and $\omega_0\Delta t$ = 0.645 for a 0.1 s push, so the factor is 1.357. Sideways,
$e$ = 0.1428 m: an instantaneous impulse of 15.2 × 6.45 × 0.1428 = 14.0 N s, and 19.0 N s for the 0.1 s push
(`advanced.lip`). The bound ignores friction (the horizontal force $m\omega_0^2(x - p)$ must stay below $\mu' m g$, which caps
the CoP lead at $\mu' z$ = 0.133 m with the pyramid), tipping of the whole body about a support edge, and angular momentum.
It is a bound of the model, not of the robot: the measured limits exceed it forward and sideways (Validation, Failure
analysis).

## Implementation

All of it is in `balance.py`; `validate.py` runs the experiments, `test_balance.py` asserts the thresholds on shorter runs.

| Function | Equation / role |
|---|---|
| `com(T, q)` | CoM from module 05's `Tree.kinematics` and the MJCF body masses and COM offsets |
| `hull(P)` | support polygon, Andrew's monotone chain (counter-clockwise) |
| `margin(c, V)` | static margin $s$ (signed distance to the nearest edge line) |
| `static_forces(P, c, m)` | minimum-norm static foot loads |
| `wrench_matrix(P, c)` | $A_w$ |
| `friction_rows`, `torque_rows` | pyramid, $0 \le f_z \le f_{\max}$, and $|g_j - J_j^\top f| \le \tau_{\max}$ as $A f \le b$ |
| `active_set_qp(H, g, A, b, x0)` | primal active set; returns $f$, the multipliers and the iteration count |
| `solve_grf(...)` | builds $H$, $g$ from the weighted least-squares cost and picks the feasible start |
| `centroidal_map(T, q)` | $A_G$ and $c$; `composite_inertia` gives $I_c$ |
| `capture_impulse(V, c, z, m, u, dt)` | LIP bound $J_{\max}$ along $u$ |
| `Balance` | the controller: PD wrench, QP, $\tau = g_j - J_j^\top f$; a `sim.run` controller callback |

Design choices and their reasons:

- Module 04 already has an active-set QP (`diffik.qp_active_set`). Inside the balance controller it raised a singular KKT
  matrix once the robot had fallen (all 12 forces pinned), because a constraint enters the working set when
  $a_k^\top p > 10^{-12}$ in absolute terms, and rounding lets a row that depends on the working set pass that test. The
  module 08 solver tests $a_k^\top p > 10^{-10}\|a_k\|\|p\|$, takes the lowest index among tied blocking constraints
  (after Bland's rule; Theory), solves the KKT system by least squares, and calls $\|p\| < 10^{-9}(1 + \|f\|)$ stationary
  (forces in newtons). Module 04's solver is kept as a cross-check.
- The contact points are placed on the floor ($z = 0$) under the foot-sphere centres. MuJoCo applies the force at the middle
  of the 13 mm penetration (`MODULE_SPEC.md`); the 6.5 mm difference changes the moment arm of the horizontal forces only.
- The torque map is static ($\ddot q = 0$, $\dot q = 0$). It ignores leg inertia and Coriolis terms, which the push
  experiment shows to matter (Failure analysis).
- The controller reads the true state from MuJoCo (`qpos`, `qvel`) every 2 ms; there is no estimator, delay or noise.
- No joint-space feedback is added. With four feet on the ground the base pose fixes all 12 joint angles, so the wrench PD is
  the only loop.
- `Balance` uses the composite inertia $I_c$ from $A_G$ for the attitude gains, so $\omega_r$ is a natural frequency of the
  locked robot.

## Experiment

```bash
.venv-modules/bin/python modules/m08_balance/validate.py              # 431 s in the run behind results.json (wall_time_s); --no-media skips the videos
.venv-modules/bin/python -m pytest -q modules/m08_balance             # 11 tests, 16 s at load average 3
.venv-modules/bin/python modules/m08_balance/break_it.py              # 11 s; the attitude-error sign on purpose, adds `break_it` to results.json (Pitfalls and checks)
```

The test suite is meant to finish in under 60 s (`MODULE_SPEC.md`). Before the change below it took 56 s at load average 25
in my run and 71.3 s at load average 18.7 in an independent rerun, so it missed that limit on a busy machine. Most of the
time went into push trials that had already failed: a trial counts as a fall at the first floor contact of a base, hip or
thigh geom, yet it kept simulating the full 2 s with a QP solve every 2 ms.
`trial(..., stop_on_fall=True)` now ends the trial at that contact. The verdict cannot change, because a fall is never a
recovery; I checked it on the nine trials of `test_push_limits_against_joint_pd_and_lip`, which gave the same nine verdicts
with and without the early stop. The falls were detected 0.43 to 1.18 s after the push. That test went from 31.7 to 16.7 s and
`test_push_recovery_and_fall` from 11.1 to 3.8 s (back-to-back runs at load average 25 and 33). The bisection in
`validate.py` still runs every trial to the end, so `ms_per_tick` stays a cost per step over full trials. A rerun of
`validate.py --no-media` (319 s) reproduced every value in `results.json` except the wall times and load averages.

Two details from that check are worth knowing before you change the push tests. First, a fall is a contact event, not an end
state. The forward QP trial at 1.1 times the LIP bound touched the floor 0.43 s after the push and then stood up again: its
final tilt was 0.34°. Without the contact rule it would have counted as recovered. Second, both backward checks fail on the
slip limit alone and only just: joint PD at 13.5 N s slid 0.051 m and the QP at 25.4 N s slid 0.056 m, against a 0.05 m
limit. A change to the friction or the stance that moves the feet by a few millimetres can flip these verdicts. Look at
`slip_m` first when a backward check changes.

- Fundamental: 200 random floating-base configurations (seed 0; base position N(0, 0.5) m, random unit quaternion, joints
  uniform in their limits) for the CoM against MuJoCo (`mj_comPos`, `subtree_com`) and Pinocchio (`centerOfMass`); 200 random
  point sets (3 to 8 points) for the hull against `scipy.spatial.ConvexHull` (area, and the orientation must come out
  counter-clockwise); 2000 random interior points for the margin against the brute-force distance to every edge segment.
  Static loads against MuJoCo after `sim.stand` (joint PD 60/2, 1 s). Lateral CoM sweep: the balance controller moves the
  CoM target sideways by 0 to 16 cm in 2 cm steps, 1 s per step; the last target lies outside the polygon.
- Intermediate: 300 random GRF problems (seed 1): standing pose with joints perturbed by N(0, 0.08) rad, wrench demand
  $m g e_z$ + N(0, (40, 40, 60)) N and N(0, 8) N m, torque limits scaled by U(0.25, 1). Each is solved by the module 08
  solver, by `scipy.optimize.minimize(method='SLSQP', ftol=1e-14)` from $f = 0$, and by module 04's solver from $f = 0$.
  Two hand-made cases: the standing wrench with every knee limited to 5 N m (the standing knees need 5.78 and 7.21 N m), and a
  lateral force demand of 0.8 $m g$ (more than the pyramid allows). Then the controller on the robot: 2 s standing, a 2 cm
  lateral CoM step and a 5° pitch step (each read 1.5 s after the step), and the same steps with friction loss set to zero.
- Advanced: 100 random states (seed 2; velocities N(0, 1)) for $A_G$ and $I_c$ against Pinocchio (`computeCentroidalMap`,
  `ccrba`) and $h_G$ against MuJoCo (`mj_subtreeVel`: `subtree_linvel`, `subtree_angmom`). Newton-Euler: a 100 N, 0.1 s
  lateral push under the balance controller, 1 s of 2 ms steps, forward difference of $h_G$ against the external wrench built
  from `mj_contactForce` (forces and condim-6 torques at the contact points), gravity and the push.
- Push recovery. Each trial: `sim.stand` (0.5 s joint PD), 0.3 s under the controller tested, a horizontal force
  $J/0.1$ s applied for 0.1 s at the base COM (`xfrc_applied`), then 2 s of observation. A trial counts as recovered if no
  base, hip or thigh geom touched the floor (a shin touching is allowed), and at the end the base tilt is below 5°, the base
  height within 3 cm of its start, the base speed below 0.05 m/s, and every foot within 5 cm of where it stood. Directions:
  forward (+x), sideways (+y; the robot is left-right symmetric) and backward (−x). Controllers: the balance controller and
  the joint PD of `sim.stand` (60 N m/rad, 2 N m s/rad, no gravity compensation). Coarse scan 4 to 40 N s in 4 N s steps,
  then bisection on [0, 48] N s to 0.375 N s.
- Load average on the 32-core machine at the start of the run: in `results.json` (`load_average_start`); timings below are
  from that run.

## Validation

Thresholds were set after a coarse prototype (the 4 N s scan with two gain sets) and before the full run. All 24 pass; no threshold was changed.

| Check | Measured | Acceptance | Source (`results.json`) |
|---|---|---|---|
| CoM vs MuJoCo, max abs, 200 configurations | 6.7e-16 m | < 1e-12 m | `com_vs_mujoco_max_m` |
| CoM vs Pinocchio, max abs | 4.4e-16 m | < 1e-12 m | `com_vs_pinocchio_max_m` |
| hull area vs SciPy, max relative, 200 sets | 5.1e-15 | < 1e-12 | `hull_area_vs_scipy_max_rel` |
| margin vs brute force, max abs, 2000 points | 9.4e-17 m | < 1e-12 m | `margin_vs_bruteforce_max_m` |
| static loads vs MuJoCo, standing, max abs | 0.039 N | < 1 N | `static_forces_vs_mujoco_max_N` |
| CoM sweep: MuJoCo loads vs statics, max abs, 8 steps inside the polygon | 0.50 N | < 3 N | `com_shift_force_err_max_N` |
| QP vs SLSQP, max abs force difference, 300 problems | 1.8e-5 N (SLSQP on whitened variables; 5.4e-3 N on the raw variables, `qp_vs_slsqp_raw_force_max_N`) | < 1e-3 N | `qp_vs_slsqp_force_max_N` |
| QP cost above SLSQP's, max relative | 1.9e-14 | ≤ 1e-9 | `qp_vs_slsqp_cost_excess_max_rel` |
| QP constraint violation, max | 9.0e-13 | < 1e-9 | `qp_constraint_violation_max` |
| QP KKT stationarity $\|Hf + g + A^\top y\|_\infty$, max | 1.0e-11 | < 1e-6 | `qp_kkt_stationarity_max` |
| QP vs module 04's solver, max abs | 1.1e-10 N | < 1e-6 N | `qp_vs_m04_force_max_N` |
| knee limit 5 N m: largest excess | 2.2e-14 N m | ≤ 1e-9 N m | `qp_torque_case_excess_max_Nm` |
| lateral demand 0.8 m g: $\max |f_t|/f_z - \mu'$ | 0 | ≤ 1e-9 | `qp_friction_case_ratio_excess_max` |
| standing: command vs MuJoCo forces, RMS of 12 components, last 1 s | 0.0022 N | < 0.5 N | `stand_cmd_vs_measured_rms_N` |
| standing: largest lateral foot force (MuJoCo) | 0.00084 N | < 0.5 N | `stand_internal_lateral_max_N` |
| 2 cm CoM step: error 1.5 s later | 1.93 mm | < 5 mm | `com_step_final_err_mm` |
| attitude error after the pitch step, $\|\log(R_d R^\top)\|$, 1.5 s later | 0.27° (roll 0.25°, pitch 0.09°; 1.35° at $\omega_r$ = 15 rad/s) | < 0.5° | `attitude_step_final_err_deg`, components `attitude_step_final_err_rpy_deg` |
| $A_G$ vs Pinocchio, max abs, 100 states | 8.9e-15 | < 1e-9 | `ag_vs_pinocchio_max` |
| $h_G$ vs MuJoCo, max abs | 2.8e-14 | < 1e-9 | `hg_vs_mujoco_max` |
| $I_c$ vs Pinocchio, max abs | 4.4e-16 kg m² | < 1e-9 kg m² | `ic_vs_pinocchio_max_kgm2` |
| $\dot h_G$ vs external force, relative RMS, lateral push | 6.2e-4 | < 0.05 | `newton_euler_lin_rel_rms` |
| $\dot h_G$ vs external moment, relative RMS | 9.6e-4 | < 0.05 | `newton_euler_ang_rel_rms` |
| largest recoverable impulse, QP / joint PD, min over 3 directions | 1.13 | ≥ 1 | `push_qp_over_pd_min` |
| largest recoverable impulse, QP / LIP bound, max over 3 directions | 1.03 | ≤ 1.1 | `push_qp_over_lip_max` |

24 of 24 checks pass. The two earlier misses, `qp_vs_slsqp_force_max_N` and `attitude_step_final_err_deg`, are explained under Failure analysis.

### Fundamental: CoM, polygon, static loads

The CoM, hull and margin agree with MuJoCo, Pinocchio, SciPy and the brute-force distance to rounding. The static loads
predict MuJoCo's standing normal forces to 0.039 N: 33.45 / 41.13 N predicted against 33.49 / 41.10 N measured (front /
rear, `fundamental.stand`).

![Support polygon, static margin, tripod margin, capture point and friction pyramid](figures/balance_diagram.png)

In the CoM sweep the balance controller moved the CoM 13.7 cm sideways, to 1.44 cm from the edge
(`fundamental.com_shift_max_reached_m`, `com_shift[7].margin_m`). The right-hand feet unloaded linearly, as the statics
predict, to 0.8 N (FR) and 6.8 N (RR); the largest difference from the prediction over the eight steps inside the polygon
was 0.50 N. The ninth target, 16 cm, lies 0.69 cm outside the polygon and cannot be held (Failure analysis).

![Foot loads and margin during the lateral CoM sweep](figures/com_shift.png)

[video: lateral CoM sweep to and past the polygon edge](media/com_shift.mp4)

![Still from the CoM sweep (14 cm step): white support polygon, green CoM projection](media/com_shift.png)

### Intermediate: GRF QP and the standing controller

Over the 300 random problems a friction constraint was active in 223, a torque constraint in 39; the median problem had 3
active constraints and took 6 iterations (at most 32). The module 08 solver meets the KKT conditions to 1.0e-11 and agrees
with module 04's solver to 1.1e-10 N. Its cost is never more than 1.9e-14 (relative) above that of SLSQP run on whitened variables, and
the forces differ by up to 1.8e-5 N (plain SLSQP: 5.4e-3 N, a conditioning artefact of SLSQP; Failure analysis). A solve took 0.84 ms
median and 3.6 ms at the 95th percentile (`qp_time_median_ms`, `qp_time_p95_ms`) at a one-minute load average of 21.

With the knees limited to 5 N m, the unconstrained solution needs 5.78 N m (front) and 7.21 N m (rear). The torque rows
bring all four knees to exactly 5.00 N m (4 rows active): the QP pushes the feet outward (±18.7 N front, ±17.1 N rear) and
backward, which lowers the knee torque, and still gives up 22.6 N of the 149 N vertical support (`intermediate.torque_case`).
A robot with such knees cannot hold this pose; the QP says by how much. With a lateral demand of 0.8 $m g$ = 119 N, every
foot sits on a pyramid face ($|f_y|/f_z$ = 0.5657) and the QP delivers 92.8 N (`intermediate.friction_case`).

![Standing forces, torque-limited QP, active constraints over the random problems](figures/grf_qp.png)

Standing under the balance controller, MuJoCo reproduces the commanded forces to 0.0022 N RMS. The QP's $\alpha\|f\|^2$ term
asks for no internal force, and MuJoCo's feet carry less than 0.001 N sideways. Under the joint PD of `sim.stand` the same
pose carries ±7.15 N (front) and ±9.93 N (rear) of lateral internal force (`fundamental.stand.fy_mujoco_N`; module 07 found
the same). The two are both equilibria; the QP picks one and the ground follows.

![CoM step, then roll and pitch during the pitch step, under the balance controller](figures/balance_steps.png)

[video: 2 cm CoM step and 5° pitch step](media/balance_steps.mp4)

![Still after the steps](media/balance_steps.png)

### Advanced: centroidal momentum and push recovery

$A_G$ agrees with Pinocchio to 8.9e-15, $I_c$ with Pinocchio to 4.4e-16 kg m², and $h_G$ with MuJoCo to 2.8e-14
(`ag_vs_pinocchio_max`, `ic_vs_pinocchio_max_kgm2`, `hg_vs_mujoco_max`). During a 10 N s lateral push the forward difference of
$h_G$ matches the external wrench to 0.013 N and 0.0014 N m RMS, 6e-4 and 1e-3 of the signal.

![Centroidal checks and whole-body Newton-Euler during a push](figures/centroidal.png)

Largest recoverable impulse (bisection to 0.375 N s, `advanced.push_max`) against the LIP bound for a 0.1 s push
(`advanced.lip.*.J_dt`):

| Direction | Balance QP | Joint PD | LIP bound, 0.1 s push | LIP bound, instantaneous | QP / LIP |
|---|---|---|---|---|---|
| forward (+x), edge 21.3 cm | 29.2 N s | 24.8 N s | 28.4 N s | 20.9 N s | 1.03 |
| sideways (+y), edge 14.3 cm | 19.5 N s | 17.2 N s | 19.0 N s | 14.0 N s | 1.03 |
| backward (−x), edge 17.4 cm | 20.6 N s | 13.1 N s | 23.1 N s | 17.0 N s | 0.89 |

The balance controller survives 13% (sideways), 18% (forward) and 57% (backward) more than joint PD. Forward and sideways the
measured limits exceed the LIP bound: by 2.9% and 2.5% at the lower end of the bisection bracket (`push_qp_over_lip`), and
the robot fails only at the upper end, 4.2% and 4.5% above the bound (`push_max.qp_*.J_fail`), so the true limits lie in
between. For this robot the LIP value is not an upper bound (Failure analysis). Backward it stops at 89% of the bound because
the feet slide. The measured limits exceed the instantaneous bound $m\omega_0 e$ by 40% (forward), 39% (sideways) and 21%
(backward): the 0.1 s duration of the push matters.

![Push recovery: scan, bisection limits and LIP bounds](figures/push_recovery.png)

![CoM and capture point during pushes](figures/push_support.png)

![Commanded and measured foot forces, friction use, lateral push](figures/push_grf.png)

[video: forward, sideways and backward pushes at 0.9 of the limit, then sideways at 1.2 of the limit](media/push_recovery.mp4)

![Still after the sideways push at 0.9 of the limit](media/push_recovery.png)

## Failure analysis

### The SLSQP reference was ill-conditioned, not the active set

**What was wrong.** The first comparison ran SLSQP on the raw forces $f$ and found differences up to 5.4e-3 N from the module's
active-set solution, against a criterion of 1e-3 N. Module 08's solution was not the suspect: it satisfies the KKT conditions to 1.0e-11
and agrees with module 04's independent solver to 1.1e-10 N. The suspect was the reference. The cost is
$\tfrac12 f^\top H f + g^\top f$ with $H = 2(A_w^\top S A_w + \alpha I)$, and the weights span $S$ = 20 against $\alpha = 10^{-3}$: the
largest-to-smallest eigenvalue ratio of $H$ reaches 1.2e4 over the 300 problems (`qp_hessian_cond_max`). SLSQP builds its curvature model
by BFGS updates from the identity, and on a problem stretched that far it stops with an error that its own `ftol` cannot see. The solvers
differ along the directions the cost barely weights (the internal forces): the net wrenches of the two solutions differed by only 2.4e-4,
22 times less than the forces.

**The fix.** Remove the stretching from the reference rather than from the criterion. With the Cholesky factor $H = LL^\top$ and
$f = L^{-\top}y$ the cost becomes $\tfrac12\|y\|^2 + \dots$ (condition number 1), the constraints stay linear, $A L^{-\top}y \le b$, and SLSQP
solves for $y$ with the cost divided by $\max|H|$ and `ftol` 1e-20. Same 300 problems, same solver, same criterion:

| SLSQP variables | max abs force difference to the active-set QP |
|---|---|
| raw $f$ (before) | 5.4e-3 N (`qp_vs_slsqp_raw_force_max_N`) |
| raw $f$, cost scaled to O(1) | 7.4e-4 N (`qp_vs_slsqp_scaled_force_max_N`) |
| whitened $y$ (used) | 1.8e-5 N (`qp_vs_slsqp_force_max_N`) |

Scaling the cost alone moves the miss under the criterion by a small margin; whitening is what removes the cause, and gives a 55-fold
margin. Two other numbers fell with it: SLSQP's own stationarity residual (2.3e-4 to 6.7e-6, `intermediate.slsqp_stationarity_max`) and the
net-wrench difference (2.4e-4 to 1.2e-6 N, `qp_vs_slsqp_wrench_max`). The cost excess of the module's solution over the reference fell
from 2.6e-11 to 1.9e-14. The lesson: when a general-purpose solver and an exact one disagree, check the conditioning of the problem you handed
to the general-purpose one before blaming either. The threshold stayed at 1e-3 N.

### Friction loss sets the steady error, and the tilt stiffness sets how large it is

**What was wrong.** With $\omega_r$ = 15 rad/s the attitude error 1.5 s after the 5° pitch step was 1.35°
(criterion 0.5°), in world axes (−1.11, +0.76, −0.04)°: the base pitched 4.24° of the 5° target and carried 1.11° of roll. The error is
$\log(R_d R^\top)$, target minus actual, so for a small tilt its roll component is minus the roll angle $\log(R R_0^\top)$ that the
balance_steps figure plots. The roll is not a remainder of the lateral CoM step: it settles near a value fixed by the joint friction
loss. With the MJCF friction loss (0.2 N m per joint) set to zero the same run ended at 0.12° (roll 0.09°, pitch 0.08°) and 0.18 mm, so
friction loss caused about 90% of each error. The controller has no integral term and no friction model; module 07 measured the same
disturbance for joint-space control (1.08° attitude error).

**The derivation.** With the feet fixed and the legs still, the friction-loss torques $\tau_{\mathrm{fl}}$
($|\tau_{\mathrm{fl},k}| \le$ 0.2 N m) enter the joint rows next to the commanded torques, so the contact forces differ from
the QP's by $\Delta f$ and the net wrench by $A_w\Delta f$:

$$ g_j - J_j^\top f_{\mathrm{act}} = \underbrace{g_j - J_j^\top f_{\mathrm{cmd}}}_{\tau_{\mathrm{cmd}}} + \tau_{\mathrm{fl}}
   \ \Rightarrow\ \Delta f = -J_j^{-\top}\tau_{\mathrm{fl}}, \qquad
   |\Delta w_i| \le \sum_k \left|(A_w J_j^{-\top})_{ik}\right| \tau_{\mathrm{fl},\max}, \qquad
   \Delta\theta_i \approx \frac{\Delta w_{3+i}}{I_{c,ii}\,\omega_r^2}. $$

At the standing pose ($J_j$ is block diagonal with one invertible 3 × 3 block per leg) the wrench bound is 1.10 N m about x and
1.62 N m about y, whatever the gains. $I_c$ has $I_{xx}$ = 0.166 and $I_{yy}$ = 0.478 kg m², so the attitude stiffness
$I_c\omega_r^2$ is 37.3 N m/rad in roll and 107.6 N m/rad in pitch at 15 rad/s, and friction loss can hold the base up to 1.69° off in
roll and 0.86° in pitch (the measured 1.11° and 0.76° lie inside). The bound scales as $1/\omega_r^2$, so the worst-case norm
$\sqrt{1.69^2 + 0.86^2}$ = 1.90° at 15 rad/s is $1.90 (15/\omega_r)^2$; below 0.5° it needs $\omega_r \ge 29.2$ rad/s. At
$\omega_r$ = 30 rad/s the stiffness is 149 and 431 N m/rad and the bounds are 0.42° (roll) and 0.22° (pitch)
(`intermediate.frictionloss_bound`).

**The fix and the numbers.** Standing and the two steps now use $\omega_r$ = 30 rad/s (`GAINS_HOLD`), nothing else changed. After the
pitch step the error is 0.27° (−0.25, +0.09, −0.01)°, inside the bounds, against 1.35° before; with friction loss off it is 0.0075°
(`attitude_step_final_err_deg_no_frictionloss`), so friction loss is now 97% of it. The CoM step is unchanged, 1.93 mm against
1.89 mm, as it must be: it depends on $\omega_n$ (the 5.66 N lateral bound allows 2.6 mm at $m\omega_n^2$), and with friction off it ends at
0.13 mm. In the re-run of `break_it.py` the plotted roll during the CoM step stayed between −0.27° and −0.21° (mean −0.23°) and ended
at +0.249°, while the error's roll is −0.250°; the two sum to −0.0005°, so the sign convention is unchanged.

**What stiffness costs.** I first set $\omega_r$ = 30 rad/s for every test. The checks all passed, but the push limits fell to 25.5, 17.25
and 17.25 N s (forward, sideways, backward), the sideways one equal to joint PD's 17.25 N s (`push_qp_over_pd_min` = 1.00 instead of
1.13); a stiffer tilt loop asks the QP for larger moments during the push, which the friction pyramid cannot all supply (my inference;
not measured). The pushes therefore stay at 15 rad/s, where the limits are 29.25, 19.5 and 20.6 N s. Attitude hold and push recovery want different tilt stiffness; a controller that schedules it by
the size of the tilt error would give both, and was not built. An integral term was tried on the CoM and tilt errors (with the error
zone and clamp as wind-up guards); with friction loss it ended 0.1° to 2.4° off depending on the gain, because dry friction makes the
integrator hunt, so it was dropped.

### A CoM target outside the polygon cannot be held

The last sweep target, 16 cm, lies 0.69 cm outside the polygon. The QP cannot produce the wrench without negative normal
forces: it sets FR and RR to zero and leaves a 57.7 N / N m wrench error (`com_shift[8].wrench_err`). Without the moment it
needs, the base rolls: after 1 s the measured CoM has gone to 17.4 cm, 2.1 cm outside the polygon, with 8.8° of tilt and the
right feet off the ground. The left loads (67.5 and 80.9 N) no longer follow the statics (76.0 and 84.0 N), which assume a
standing robot (com_shift figure, last point; end of the CoM-sweep video).

### The static margin does not predict a fall; the capture point does

The sideways push of 17.6 N s (0.9 of the limit) tips the robot onto its left feet: the right feet leave the ground for about
0.5 s (push_grf figure, left), the tilt reaches 30.8°, and the robot falls back onto four feet and recovers. Through all of
it the static margin of the CoM never drops below 7.3 cm (`trial_lat_ok.margin_min_m`). The capture point, computed from the
logged CoM velocity, comes to 2.5 cm from the edge at the end of the push and stays inside (`cp_margin_min_m`). At 23.4 N s
(1.2 of the limit) the capture point leaves the polygon at 0.082 s, before the push has ended, and is 3.9 cm outside when it
ends; the CoM's static margin is still positive then and turns negative only at 0.268 s (`trial_lat_fail.*_negative_from_s`).
The robot rolls over (tilt 179°). The static margin describes a robot at rest; during a push the capture point, which
includes the velocity, separated the recovered from the failed trial at the end of the push, 0.19 s before the static
margin did.

The measured limits exceed the LIP bound forward (29.25 against 28.42 N s) and sideways (19.5 against 19.02 N s), and these
are the lower ends of the bisection brackets. For this robot the LIP value is not an upper bound. The model leaves out what
the robot uses: it tips about the support edge (at 0.9 of the sideways limit the right feet leave the ground and the
tilt reaches 30.8°) instead of keeping its CoM height; the rate of angular momentum, which lets the horizontal ground force
differ from $m\omega_0^2(x - p)$; and with it the friction limit as the real cap on that force. MuJoCo's cone allows
$|f_t| \le 0.8 f_z$ (measured up to 0.797, next section), a horizontal force of up to $\mu m g$, which in LIP terms is a CoP
lead of $\mu z$ = 0.188 m, more than the 0.143 m side edge (my inference from the model; the share of each effect was not
measured). A rigid-body tipping model about the edge would separate them.

### The commanded forces are not the forces on the ground during a push

The QP never asks for more than $\mu'$ = 0.566 of the normal force, yet the measured ratio $|f_t|/f_z$ reaches 0.797 during
the sideways push and 0.800 during the forward push (`trial_*.ft_over_fz_max`), the MJCF cone itself, so the feet slide
(3.0 cm and 1.7 cm). The commanded normal forces miss the measured ones by 9.2 N RMS during the sideways push
(`trial_lat_ok.cmd_vs_meas_fz_rms_N`) against 0.0022 N standing. The torque map $\tau = g_j - J_j^\top f$ is static: it
ignores the inertia of the legs, whose joint accelerations are large while the body tips and lands. Backward,
this ends the recovery: from 24 to 36 N s the robot stays upright but the feet slide 5 to 9 cm (`push_scan.qp_back`), beyond
the 5 cm criterion, so the backward limit (20.6 N s) is 89% of the LIP bound. A controller that used the full dynamics in the
torque map (module 07's contact-consistent inverse dynamics with the QP forces) would address it; it is not implemented.

### Other limits

- Every controller reads the true MuJoCo state at 500 Hz with no delay or noise. One controller call (centroidal map,
  contact Jacobian, QP, torque map) took 4.8 ms median and 5.8 ms at the 95th percentile while standing
  (`stand_ctl_tick_median_ms`, `stand_ctl_tick_p95_ms`, load average 14 to 17). In the push runs each direction took 77 to
  131 s for 18 trials of 1200 controlled 2 ms steps, 3.6 to 6.0 ms of wall time per step including the stand phases
  (`advanced.push_max.qp_*.ms_per_tick`). The simulation runs 1.8 to 3 times slower than real time; the controller would not
  keep a 2 ms period in this Python form.
- Joint PD with 60 N m/rad is a stiff baseline. Its backward limit (13.1 N s) ends with the rear shins on the floor and the
  feet sliding 7 cm; whether gravity compensation would raise it was not tested.
- The push is applied at the base COM; a push higher on the body would add a moment and lower every limit.

## Pitfalls and checks

### Sign and frame conventions

- The attitude error is $\log(R_d R^\top)$, a world-frame rotation vector from the actual to the target orientation. The
  plotted tilt is $\log(R R_0^\top)$, the other way round, so for small angles the error is the target minus the plotted
  angle; at the end of the pitch step (`GAINS_HOLD`) the error's roll is −0.250° and the plotted roll +0.249° (`break_it.steps_rerun`). Writing
  $\log(R R_d^\top)$ by mistake gives exactly the negative, $\log(A^\top) = -\log(A)$, and turns the tilt loop unstable
  (break-it experiment below).
- `rot_log` divides by $\sin\theta$. Near 180° the axis is undefined; the failed sideways push in Validation ends at 179° of
  tilt. Stop trusting the controller's error once a fall contact is detected.
- $\omega$ in the moment law is in world axes, `R @ v[3:6]`, where `v[3:6]` from module 05 is in base axes. At the start pose the
  base is level and at zero yaw, so the two are equal and a missing `R` passes every standing test; check at a yawed pose.
- $f_i$ is the force of the ground on foot $i$, $f_{i,z} \ge 0$, and $\tau = g_j - J_j^\top f$. The contact points sit on the
  floor under the sphere centres. Taking the sphere centre instead raises each point by the 22 mm foot radius and changes the
  moment of every horizontal force about the CoM by 22 mm times that force; MuJoCo's own contact point is 6.5 mm from the
  floor point (Implementation).
- The friction pyramid with $\mu' = \mu/\sqrt2$ = 0.566 lies inside MuJoCo's cone ($\mu$ = 0.8). A QP that uses $\mu$ on the
  pyramid's faces allows corner forces of $\sqrt2\,\mu f_z$, which MuJoCo's cone does not.

### Units

- The wrench $w = [F; \tau]$ mixes newtons and newton metres; $S$ = diag(1, 1, 1, 20, 20, 10) is in those units. Work in
  millimetres or N mm and the same $S$ means something else.
- $\alpha\|f\|^2$ with $\alpha = 10^{-3}$ is in N²; the entries of $S$ are 1 to 20, so a newton of foot force costs at least
  a thousand times less than a newton of wrench error, and the term only decides directions the wrench does not fix (the internal forces; Failure analysis, SLSQP).
- Check the weight first: $m g$ = 15.2064 × 9.81 = 149.18 N must be the sum of the standing $f_z$.

### What a healthy plot looks like, and a broken one

| Figure | Healthy | Broken, and the usual cause |
|---|---|---|
| `balance_steps` | after the 5° pitch step the pitch rises towards the target and stops at 4.91°; the roll sits near ±0.25° (friction loss, $\omega_r$ = 30 rad/s) | the pitch moves away from the target and grows as a straight line on a log scale: the attitude error has the wrong sign |
| `com_shift` | the right feet unload linearly, within 0.50 N of the statics, until the target leaves the polygon | loads that do not follow the statics inside the polygon: the CoM, the contact points or $A_w$ are wrong |
| `push_grf` | standing, commanded and measured forces agree to 0.0022 N RMS | a gap of newtons while standing: the torque map ($g_j$, $J_j$, or the sign of $J_j^\top f$); during a push a gap of 9.2 N RMS is expected (static torque map) |

### Quick checks, in order

1. Static loads against MuJoCo after `sim.stand`: 33.45 / 41.13 N predicted, 0.039 N worst difference.
2. The QP alone on the standing wrench: forces summing to 149.18 N and a KKT residual near the 1e-11 of the 300 random
   problems.
3. The sign of every feedback term: tilt the target by a degree about one axis and check that the commanded moment has the sign
   of the error about that axis, before the robot is simulated.
4. Standing under the controller: commanded against measured forces (0.0022 N RMS), lateral internal force below 0.001 N.
5. Only then steps and pushes.

### Break it on purpose: the attitude-error sign

For one tilt axis with small angles, $\log(R_d R^\top) \approx \theta_d - \theta$, and the moment law with the locked inertia
$I$ gives

$$ I\ddot\theta = I\left(K_r(\theta_d - \theta) - K_\omega\dot\theta\right) \quad\Longrightarrow\quad \ddot x + 2\zeta\omega_r\dot x + \omega_r^2 x = 0, \qquad x = \theta - \theta_d . $$

With the error written the wrong way round the stiffness changes sign and the damping does not:

$$ \ddot x + 2\zeta\omega_r\dot x - \omega_r^2 x = 0 \quad\Longrightarrow\quad s = \omega_r\left(-\zeta \pm \sqrt{\zeta^2 + 1}\right), $$

and at $\omega_r$ = 15 rad/s, $\zeta$ = 1 the unstable root is $15(\sqrt2 - 1)$ = 6.21 s⁻¹, an e-folding time of 0.16 s.

I ran the 5° pitch step from the same start as the Validation run with the flipped error (`break_it.py`). The pitch went the
wrong way, through −10° at 0.424 s and −30° at 0.726 s, and a thigh or the base touched the floor at 0.846 s
(`flipped_sign`). Fitted between 6° and 20° from the target, the error grew at 2.75 s⁻¹, less than half the prediction. That
surprised me, because the tilt model above has no other term that could slow it. Zeroing the MJCF joint damping (2 N m s/rad) raised the rate to
5.49 s⁻¹, and zeroing joint damping and friction loss together to 6.00 s⁻¹, 3.4% below the prediction
(`flipped_sign_no_joint_damping`, `flipped_sign_no_damping_no_frictionloss`). The joint damping was the missing term.

Its size follows from the stance kinematics. With the feet fixed, $J_b\nu_b + J_j\dot q = 0$, so a base rotation about the CoM
at rate $\dot\theta$ (unit twist $\hat\nu$) moves the joints at

$$ \dot q = a\,\dot\theta, \qquad a = -J_j^{-1}J_b\,\hat\nu \quad \text{(rad per rad)} . $$

The damping torques $-b\dot q$ do the power $-b\,\dot q^\top\dot q = -b\|a\|^2\dot\theta^2$, so on the tilt coordinate they act
as a moment $-D\dot\theta$ with

$$ D = b\,\|a\|^2, \qquad I\ddot x + (2\zeta\omega_r I + D)\,\dot x - \omega_r^2 I\,x = 0 . $$

At the start state the rear thighs turn 1.41 rad and the calves about 1.1 rad per radian of pitch, and $D$ = 18.5 N m s/rad in
pitch and 7.66 N m s/rad in roll, against the designed $2\zeta\omega_r I$ = 14.4 and 4.98 N m s/rad (`reflected_damping`). With
$I$ = 0.478 kg m² the unstable root becomes

$$ s = \frac{-(14.35 + 18.54) + \sqrt{(14.35 + 18.54)^2 + 4 \cdot 0.4784^2 \cdot 225}}{2 \cdot 0.4784} = 3.13\ \mathrm{s^{-1}}, $$

against the measured 2.75 s⁻¹ with friction loss still in.

This does not contradict Theory, where internal torques "cannot change the total momentum". Joint damping is internal, so it
cannot slow the tilt by itself. With the feet fixed, the damping torques $-b\dot q$ load the stance legs, and the legs pass that
load to the ground: the forces the ground actually applies differ from the QP's commanded forces by a reaction that opposes the
rotation (or the damping moves some momentum into the legs). $D$ is that difference written as a moment on the tilt coordinate.
So the moment the ground delivered in the flipped runs was not the commanded one; commanded and measured contact forces were
not logged there, so the size of the gap is inferred from $D$ and the growth rates, not measured. The same term acts on the correct-sign controller: its tilt loop has
an effective damping ratio $(2\zeta\omega_r I + D)/(2\omega_r I)$ of 2.29 in pitch and 2.54 in roll, not the designed 1 (my
inference from the model; the closed-loop step was not refitted). Adding $b\dot q$ to the joint torques, as module 07's
model-based laws do, would remove it; that was not tried here.

### Debugging order

Statics first (CoM, polygon, static loads against MuJoCo), then the QP on its own against SLSQP, then the sign of each
feedback term without simulating, then standing, then steps, then pushes. When a step goes the wrong way, check the error
convention before the gains; when it is slower than designed, look for a torque the controller does not model (joint damping,
friction loss) before raising the gains.

### What it means for the rest of the robot

A walking controller is a balance controller whose support polygon changes every step: module 09's trot keeps two feet down,
so its polygon is a line and the static margin is zero, and only the capture-point view of this module's push experiments
carries over. The GRF QP and the torque map are the output stage of module 10's MPC. The reflected joint damping found above
belongs in the model of any controller that runs on this MJCF, and on hardware the damping and friction of the real
actuators take its place, with values that have to be identified.

## References

- R. B. McGhee and A. A. Frank, "On the stability properties of quadruped creeping gaits", *Mathematical Biosciences*, 3,
  1968 (static stability margin).
- A. M. Andrew, "Another efficient algorithm for convex hulls in two dimensions", *Information Processing Letters*, 9(5),
  1979 (monotone chain).
- J. Nocedal and S. J. Wright, *Numerical Optimization*, 2nd ed., Springer, 2006, ch. 12 (KKT conditions) and ch. 16
  (algorithm 16.3, active-set method for convex QP).
- R. G. Bland, "New finite pivoting rules for the simplex method", *Mathematics of Operations Research*, 2(2), 1977.
- M. Focchi, A. del Prete, I. Havoutis, R. Featherstone, D. G. Caldwell, C. Semini, "High-slope terrain locomotion for
  torque-controlled quadruped robots", *Autonomous Robots*, 41, 2017 (GRF distribution by QP with friction constraints).
- G. Bledt, M. J. Powell, B. Katz, J. Di Carlo, P. M. Wensing, S. Kim, "MIT Cheetah 3: Design and control of a robust,
  dynamic quadruped robot", IROS, 2018 (balance controller: PD wrench and force distribution QP).
- D. E. Orin, A. Goswami, S.-H. Lee, "Centroidal dynamics of a humanoid robot", *Autonomous Robots*, 35, 2013 (centroidal
  momentum matrix).
- R. Featherstone, *Rigid Body Dynamics Algorithms*, Springer, 2008, ch. 2 (spatial force transforms), through module 05.
- S. Kajita, F. Kanehiro, K. Kaneko, K. Yokoi, H. Hirukawa, "The 3D linear inverted pendulum mode: a simple modeling for a
  biped walking pattern generation", IROS, 2001.
- J. Pratt, J. Carff, S. Drakunov, A. Goswami, "Capture point: a step toward humanoid push recovery", Humanoids, 2006.
- A. L. Hof, M. G. J. Gazendam, W. E. Sinke, "The condition for dynamic stability", *Journal of Biomechanics*, 38, 2005
  (extrapolated centre of mass).
- J. Carpentier et al., "The Pinocchio C++ library", IEEE/SICE SII, 2019 (`computeCentroidalMap`, `ccrba`, used as a check).
- MuJoCo documentation, Computation chapter (contact forces, condim, elliptic cone); MuJoCo Menagerie `unitree_go2` model
  (foot friction 0.8, actuator limits, friction loss 0.2 N m).
