# Module 10 · Motion control (MPC)

## Objective

Replace module 09's stance-force controller with a convex model-predictive controller (MPC) on a single-rigid-body (SRB)
model, after Di Carlo et al. (2018), put a small whole-body QP below it, and measure what each layer buys. The MPC plans the
ground-reaction forces of the stance feet over the next 0.4 s, inside the friction pyramid, and applies the first part of
the plan; a QP solver written here solves it every 20 ms and at every touchdown. The whole-body controller (WBC) turns those
forces into joint torques with the full mass matrix of module 05 instead of the static map $\tau = g - J^\top f$.
Afterwards the reader can write a convex MPC for a legged robot, derive its equivalent feedback gains, write a small QP
solver for it, write the whole-body layer below it, and tell from a plot whether the model, the solver, the torque map or
the tuning is at fault.

The roadmap (`site/data/roadmap.json`, module 10) names three levels. Where each one is done:

| Roadmap level | Where it is done | Status |
|---|---|---|
| Joint and foot trajectories | [module 09](../m09_locomotion/README.md): Bezier swing curve, Raibert footholds, Cartesian swing PD. Used here unchanged; the WBC adds the curve's feed-forward acceleration | delegated to module 09 |
| Body pose and velocity tracking | here: velocity staircases, trot in place, standing pose and pushes, the 6 cm body shift | done, all criteria met |
| MPC, whole-body control, trajectory optimization | here: the MPC; a minimal whole-body QP (task-space accelerations and contact forces, module 05's mass matrix); sequential convex trajectory optimisation | done; all 44 criteria pass (the WBC's roll needed an attitude loop, the push limit needed a foothold gain of 0.8, Failure analysis) |

Inside this chapter the experiments still run in three steps of increasing difficulty. The fundamental step builds and
checks each piece against an exact reference: the SRB model against MuJoCo's own momentum, the discretisation against
`scipy.linalg.expm`, the solver against module 08's active set and SciPy. The intermediate step runs the MPC and module 09
on the same commands and the same pushes. The advanced step varies the horizon, uses the same model and solver for
trajectory optimisation (a 6 cm sideways body shift as fast as friction allows, checked against an analytical bound and
executed in MuJoCo), and puts the whole-body QP below the MPC.

## Prerequisites

[Module 05](../m05_dynamics/README.md) (the mass matrix by CRBA, the bias forces by RNEA, point Jacobians and $\dot J v$, all
in the floating-base coordinates used by the WBC), [module 08](../m08_balance/README.md) (CoM, locked inertia `composite_inertia`, the friction pyramid and torque rows, the
active-set QP solver, centroidal momentum) and [module 09](../m09_locomotion/README.md) (gait scheduler, Raibert footholds,
swing control, the command integration and its anti-windup clip, and its Theory section "what two feet cannot do"). This
module subclasses module 09's controller and changes only where the stance forces come from, so every difference measured
below is the force planner. Maths: matrix exponential, convex QPs and their KKT conditions, the augmented Lagrangian,
proximal operators (only the projection onto a box is needed).

Tutorial: [chapter 7](../../docs/07-make-it-walk.md) drives CHAMP's trot in Gazebo, and
[chapter 1](../../docs/01-legged-robot-foundations.md) sets CHAMP, convex MPC and a learned policy side by side; this module
builds the convex MPC column of that comparison.

## Theory

Notation: $m$ = 15.2064 kg total mass, $g$ = 9.81 m/s², world $z$ up. $c$ is the CoM, $p_i$ the contact point of foot $i$
on the floor (world), $f_i$ the force the ground applies to foot $i$ (world), $r_i = p_i - c$ its lever arm. $I_b$ is the
locked whole-body inertia about the CoM at the standing pose (module 08, `composite_inertia`): diagonal
(0.170, 0.484, 0.535) kg m² in the base axes (`fundamental.nominal.I_b_diag`), with one off-diagonal term,
$I_{xz}$ = −0.0165 kg m² (−0.01647 from `composite_inertia` at the standing pose; the others are below 1.2 × 10⁻⁴), from the
head-heavy trunk.
$\mu = 0.8/\sqrt2 = 0.566$ is the inscribed friction pyramid of module 08. Heading-frame commands $(v_x, v_y, \omega_z)$ are
module 09's.

The picture to keep. Module 09 asks, every 4 ms, "which foot forces give the body the push it needs right now?". On two
diagonal feet some pushes are impossible right now: two point feet make no moment about the line through them (module 09,
Theory), so a sideways push that would tip the body about that line is refused or traded for attitude error. The MPC asks a
different question: "which forces over the next 0.4 s, on whichever feet will be down then, bring the body closest to the
plan?". It can accept a small roll now because it knows the other diagonal lands in 0.2 s and can correct it. Everything below
is the machinery that makes this question a quadratic program that a laptop solves in about a millisecond.

### The single rigid body

Assumptions: the legs are massless or, equivalently, their mass is lumped into one rigid body with a constant inertia; the
feet do not slip; the only external forces are gravity and the foot forces. Keep the size of the first assumption in mind:
the four legs weigh 8.29 kg of the robot's 15.21 kg (module 09, `fundamental.nominal.leg_mass_kg`), 55%. On the Go2 the
"massless legs" are more than half of the robot, which is the quantitative reason the angular part of the model fails in a
trot (Failure analysis) and the reason the whole-body layer at the end of this section exists. Newton for the whole robot is exact, whatever the
legs do, because internal forces cancel:

$$ m\,\ddot c = \sum_i f_i - m g\, e_z . $$

The angular part about the CoM is also exact if written with the centroidal angular momentum $k$ (Orin et al., 2013):

$$ \dot k = \sum_i (p_i - c) \times f_i + \sum_i \tau_i , $$

with $\tau_i$ the small contact torques MuJoCo's `condim` 6 feet can carry. The approximation is the next step. A single rigid
body has $k = I_w\,\omega$ with $I_w = R I_b R^\top$, so

$$ \frac{d}{dt}(I_w \omega) = I_w \dot\omega + \omega \times I_w \omega = \sum_i r_i \times f_i
   \quad\Longrightarrow\quad \dot\omega = I_w^{-1}\Big(\sum_i r_i \times f_i - \omega \times I_w \omega\Big). $$

Three further simplifications make this linear, as in Di Carlo et al. (2018):

1. Drop the gyroscopic term $\omega \times I_w\omega$. Size check: it is zero about a principal axis; for $\omega$ in the
   x-z plane at angle $a$ it is $|\omega|^2 \sin a \cos a\,(I_{zz} - I_{xx})$, at most 0.18 N m at 1 rad/s, against
   stance moments of order $m g \times 0.1$ m = 15 N m.
2. Use roll, pitch and yaw $\Theta = (\phi, \theta, \psi)$ (ZYX, $R = R_z(\psi)R_y(\theta)R_x(\phi)$) as the attitude state.
   The world angular velocity is the sum of the three rates, each about its own axis as the rotation has placed it:
   $\dot\psi$ about $e_z$, $\dot\theta$ about $R_z e_y$, $\dot\phi$ about $R_z R_y e_x$. Writing those axes out,
   $$ \omega = E(\Theta)\,\dot\Theta, \qquad
      E(\Theta) = \begin{bmatrix} \cos\psi\cos\theta & -\sin\psi & 0\\ \sin\psi\cos\theta & \cos\psi & 0\\ -\sin\theta & 0 & 1\end{bmatrix}
      = R_z(\psi)\begin{bmatrix} \cos\theta & 0 & 0\\ 0 & 1 & 0\\ -\sin\theta & 0 & 1\end{bmatrix}, $$
   $$ \dot\Theta = E^{-1}\omega = \begin{bmatrix} 1/\cos\theta & 0 & 0\\ 0 & 1 & 0\\ \tan\theta & 0 & 1\end{bmatrix} R_z(\psi)^\top\omega . $$
   Roll does not appear at all (in world axes), and to first order in $\theta$ the matrix is $I$ plus a single entry
   $\theta$ in the yaw row. The MPC uses $\dot\Theta = R_z^\top\omega$, so it drops two terms. In the roll row it drops
   $(1/\cos\theta - 1)\,\omega'_x \approx (\theta^2/2)\,\omega'_x$, second order in pitch. At the pitch amplitude of the
   fastest trot, $\theta$ = 0.66° (half the 1.31° peak-to-peak at 1.5 m/s, `intermediate.sweeps.mpc.rows`), that is
   $6.5 \times 10^{-5}$ of the roll rate. Roll does not enter this term; even a pitch as large as the 2.6° roll amplitude
   at that speed would give only $1.0 \times 10^{-3}$. In the yaw row it drops $\tan\theta\,\omega'_x$
   ($\omega' = R_z^\top\omega$, heading-frame rates), which is first order in pitch times the roll rate. My estimate of its size
   at 1.5 m/s: roll 5.16° peak-to-peak at the 2.5 Hz gait frequency is a roll-rate amplitude of
   $0.045\ \text{rad} \times 15.7\ \text{rad/s}$ = 0.71 rad/s, and the pitch amplitude there is 0.66° (1.31° peak-to-peak,
   `intermediate.sweeps.mpc.rows`), so the dropped yaw rate is at most $\tan(0.66°) \times 0.71$ = 0.008 rad/s, a third
   of the 0.025 rad/s yaw drift the tuning record shows at 1 m/s. Small, but it is first order, not second: the claim in
   most short descriptions of this model ("valid for small roll and pitch") is right about the roll row only.
3. Evaluate $\psi$ and the lever arms $r_i$ on the reference trajectory, not on the unknown future state. Then the products
   $r_i \times f_i$ are linear in $f_i$.

With the state $x = [\Theta;\ c;\ \omega;\ \dot c;\ g] \in \mathbb{R}^{13}$ (the constant $g$ is carried as a state so that
gravity enters as $A x$ instead of an affine term) and the input $u = [f_1; \dots; f_n]$ over the $n$ feet in stance:

$$ \dot x = A_c(\psi)\, x + B_c(\psi, r)\, u, \qquad
   A_c = \begin{bmatrix} 0 & 0 & R_z^\top & 0 & 0\\ 0 & 0 & 0 & I & 0\\ 0 & 0 & 0 & 0 & 0\\ 0&0&0&0&-e_z\\ 0&0&0&0&0\end{bmatrix},\quad
   B_c = \begin{bmatrix} 0 & \cdots & 0\\ 0 & \cdots & 0\\ I_w^{-1}[r_1]_\times & \cdots & I_w^{-1}[r_n]_\times\\
   I/m & \cdots & I/m\\ 0 & \cdots & 0\end{bmatrix}. $$

Units check, row by row: $R_z^\top\omega$ in rad/s, $I_w^{-1}[r]_\times f$ in (kg m²)⁻¹ · m · N = s⁻², $f/m$ in m/s².

Worked example (nominal pose, `fundamental.nominal`): the FL contact sits at $r$ = (0.194, 0.142, −0.267) m from the CoM. A
vertical newton there gives a moment $r \times e_z$ = (0.142, −0.194, 0) N m, so a roll acceleration
0.142 / 0.170 = 0.835 rad/s² per newton and a pitch acceleration −0.194 / 0.484 = −0.40 rad/s² per newton. Roll is
twice as sensitive as pitch, because the body is long and narrow: a 10 N error between the left and right foot of a trot
diagonal spins the body in roll at 8.4 rad/s² (10 N × 0.142 m / 0.170 kg m²), which is 0.38° after 0.04 s, one MPC step.

### Exact discretisation: three terms and done

The MPC holds each force constant for one step of $\Delta t$ (zero-order hold, ZOH). The exact discrete model comes from the
matrix exponential of the augmented system $\dot{[x; u]} = M [x; u]$ with $M = \begin{bmatrix} A_c & B_c \\ 0 & 0\end{bmatrix}$:

$$ \begin{bmatrix} A_d & B_d \\ 0 & I \end{bmatrix} = e^{M\Delta t} = I + M\Delta t + \tfrac12 M^2\Delta t^2 + \tfrac16 M^3 \Delta t^3 + \cdots $$

Look at what $A_c$ does to each block: $\omega$ feeds the rate of $\Theta$, $\dot c$ feeds the rate of $c$, $g$ feeds
the rate of $\dot c_z$, and nothing is fed by $\Theta$ or $c$. So $A_c^2$ sends $g$ to position (that is $c_z = -g t^2/2$) and
$A_c^3 = 0$. $B_c$ writes only into the $\omega$ and $\dot c$ rows, which $A_c$ maps into $\Theta$ and $c$, which $A_c$ maps
to nothing: $A_c^2 B_c = 0$. Since $M^3 = \begin{bmatrix} A_c^3 & A_c^2 B_c \\ 0 & 0\end{bmatrix} = 0$, the series stops
after three terms:

$$ A_d = I + A_c\Delta t + \tfrac12 A_c^2 \Delta t^2, \qquad B_d = B_c \Delta t + \tfrac12 A_c B_c \Delta t^2 . $$

The second term of $B_d$ is the position (and angle) a constant force adds during its own step: $\Delta c = f\Delta t^2/(2m)$.
Forward Euler, $A_d = I + A_c\Delta t$, $B_d = B_c \Delta t$, drops it, so in an Euler model a force moves the body only one
step later. Worked numbers at $\Delta t$ = 40 ms: the velocity entry is $\Delta t/m$ = 2.63 × 10⁻³ m/s per N and the dropped
position entry $\Delta t^2/(2m)$ = 5.26 × 10⁻⁵ m per N. Module 09's PD wrench asks for 30.8 N forward at 0.6 m/s
(`qp_budget.asked_Fx_N` in module 09's results), its stance QP commands 15.4 N (`forces.net_fx_cmd_N`) and MuJoCo delivers
10.3 N (`forces.stance_fx_meas_N`). The 15.4 N actually commanded moves the CoM 0.81 mm within the step (1.6 mm for the
30.8 N asked), and Euler books that displacement one step late. Vertically Euler drops both the stance forces' term and
gravity's ($g\Delta t^2/2$ = 7.8 mm), and the two nearly cancel, so the error is in the horizontal plane and in attitude. `discretisation_checks` confirms $M^3 = 0$ to the bit and the three-term
form against `scipy.linalg.expm`.

### Condensing the horizon into one QP

Over $N$ steps with time-varying $A_k$, $B_k$ (the yaw and the lever arms change along the reference), stack
$X = [x_1; \dots; x_N]$ and $U = [u_0; \dots; u_{N-1}]$. Unrolling $x_{k+1} = A_k x_k + B_k u_k$:

$$ x_{k+1} = \Big(\prod_{j=k}^{0} A_j\Big) x_0 + \sum_{j=0}^{k} \Big(\prod_{l=k}^{j+1} A_l\Big) B_j u_j
   \quad\Longrightarrow\quad X = A_{qp}\, x_0 + B_{qp}\, U . $$

$B_{qp}$ is block lower-triangular: a force can only change the future. The cost is a weighted distance to the reference
$X_{ref}$ plus a small force penalty:

$$ J(U) = (A_{qp}x_0 + B_{qp}U - X_{ref})^\top L\, (A_{qp}x_0 + B_{qp}U - X_{ref}) + \alpha\, U^\top U
       = \tfrac12 U^\top H U + g^\top U + \text{const}, $$

$$ H = 2\,(B_{qp}^\top L B_{qp} + \alpha I), \qquad g = 2\,B_{qp}^\top L\,(A_{qp}x_0 - X_{ref}), $$

with $L = \mathrm{diag}(Q, \dots, Q)$. Only the forces are unknowns: the states were eliminated ("condensed"), which gives a
dense but small problem. Swing feet have no force, so their columns are removed rather than constrained to zero: with the
trot's two feet down, $N$ = 10 gives 60 unknowns instead of 120. The constraints, per stance force and step:

$$ |f_x| \le \mu f_z, \quad |f_y| \le \mu f_z, \quad 0 \le f_z \le 150\ \text{N}, $$

and on the first step only, module 08's joint-torque rows $|g_j + b\dot q - J^\top f| \le \tau_{max}$ (the Jacobian of later
steps is not known). Why the pyramid and not the cone: the true cone $\sqrt{f_x^2 + f_y^2} \le 0.8 f_z$ is a second-order
cone and would need a conic solver; the square $|f_x|, |f_y| \le 0.8/\sqrt2\, f_z$ is the largest axis-aligned square inside
the circle (its corner sits on it), so every pyramid force is a cone force, at the cost of 29% of the friction along the
axes.

### What the MPC is, as feedback

Without active constraints the minimiser is $U^\star = -H^{-1} g$, and $g$ is linear in $x_0$. Take an equilibrium the
reference is consistent with ($x_0 = \bar x$ gives $U^\star = \bar U$); then

$$ U^\star - \bar U = -\underbrace{2 H^{-1} B_{qp}^\top L A_{qp}}_{K_{all}}\,(x_0 - \bar x), \qquad
   u_0 = \bar u_0 - K\,(x_0 - \bar x), $$

where $K$ is the first $3n$ rows of $K_{all}$. The applied force is a linear state feedback: the unconstrained MPC is a
full-state PD (plus attitude coupling) with gains computed from $Q$, $\alpha$, $N$, $\Delta t$ and the contact geometry. Sum
the rows of $K$ over the feet to get the net-force gains $\partial F/\partial c$ (N/m) and $\partial F/\partial \dot c$
(N s/m), and read off an equivalent $\omega_n = \sqrt{k_p/m}$, $\zeta = k_d/(2 m \omega_n)$. `equivalent_gains` does this,
and checks the closed form against a finite difference of module 08's exact active-set solver on the same matrices.

| Contacts | $k_p$ x, y, z (N/m), closed form | $\omega_n$ y (rad/s) | $\zeta$ y | $k_p$ x, y, z (N/m), as built | source |
|---|---|---|---|---|---|
| four feet, standing | 2120, 2069, 2296 | 11.7 | 1.13 | 2107, 2045, 2296 | `fundamental.gains_stand` |
| FL + RR for the whole horizon | 1361, 750, 2259 | 7.0 | 0.68 | 1159, 389, 2259; cross term $\partial F_x/\partial y$ = $\partial F_y/\partial x$ = −1221 | `fundamental.gains_trot` |
| module 09 PD, for comparison | 547, 547, 2190 | 6, 6, 12 | 1 | same | module 09, Theory |

"Closed form" is $K$ above with the matrices frozen at the nominal state. "As built" is the controller itself: central
differences of ±1 mm in the CoM through `MPCProblem.solve`, which rebuilds the first step's lever arms from the displaced
CoM (`K_rebuilt_N_per_m`; ±0.1 mm and ±5 mm give the same numbers to 1.4%). The sign convention is $F = -K\,\delta c$, so
$\partial F_x/\partial y$ = −1221 N/m means a CoM displaced to $+y$ also gets pushed towards $-x$.

Standing, the two agree to 1.2% (`gain_rebuild_vs_closed_rel` 0.0116). On one diagonal they do not: the closed form is off
by 37% (`fundamental.gains_trot.gain_rebuild_vs_closed_rel` 0.373), and the as-built sideways stiffness is 389 N/m, 0.19 of
the standing 2045 N/m and below module 09's 547 N/m. The cross term explains it. Take the eigen-decomposition of the
horizontal 2 × 2 block (`K_rebuilt_xy_eig_N_per_m`, `K_rebuilt_xy_eigvec`):

$$ K_{xy} = \begin{bmatrix} 1159 & 1221\\ 1221 & 389 \end{bmatrix}
   = 2054\; t t^\top - 506\; n n^\top, \qquad t = (0.806, 0.591), $$

and $t$ is the direction of the support line from RR to FL to four digits (`support_line_dir`). Along the line the MPC is as
stiff as standing (2054 against 2045 N/m). Across it the stiffness is negative, −506 N/m. A negative stiffness across the
line of support is the inverted pendulum: move the CoM a distance $\delta$ off the line and gravity makes a moment
$m g \delta$ about the line that two point feet cannot answer (module 09, "what two feet cannot do"). The only way to keep the
body from rolling is a horizontal force whose moment about the CoM, $F_n h$, cancels it, so $F_n = m g \delta / h$, pointing
away from the line: a stiffness of $-m g/h$ = −149 N / 0.267 m = −559 N/m (`mg_over_h_N_per_m`). The MPC as built finds
−506 N/m, 91% of the pendulum value; the rest is the position weight pulling back. So on one diagonal the plan does not
hold the body above the support line at all; it lets the body fall across it, keeps it level, and catches it with the next
diagonal 0.2 s later. That is the trot. The frozen-matrix closed form cannot see this, because the gravity moment
$m g\,\delta$ comes from the lever arms $r_i = p_i - c$ moving with the CoM, which is exactly what freezing removes.
Projected back on the body axes, the pendulum mode is what turns 2054 N/m along the line into 389 N/m sideways and
1221 N/m of cross-coupling: $k_{yy} = 2054\,t_y^2 - 506\,t_x^2$.

Two practical things follow. First, standing, the MPC is about four times stiffer in position than module 09, which is why it
reaches a body-shift target that module 09's PD, against the 0.2 N m joint friction loss, approaches only slowly (Failure
analysis). Second, the gains follow from $Q$ and the contact geometry over the horizon; they are not set directly. Tune by
changing $Q$, recomputing $K$ and looking at $\omega_n$ and $\zeta$ before running anything, but compute $K$ through the
solver with the lever arms rebuilt, not from the frozen formula, or a diagonal will look about twice as stiff sideways as
it is (750 N/m from the formula against 389 N/m rebuilt, `fundamental.gains_trot`). Holding the matrices fixed, the finite difference and the formula agree to 5 × 10⁻¹¹ (`gain_fd_vs_closed_rel`),
which checks the algebra and nothing else.

### Solving the QP: ADMM with polishing

The QP is $\min \tfrac12 U^\top H U + g^\top U$ subject to $A U \le b$. I wrote the splitting of OSQP (Stellato et al.,
2020) because each iteration costs one matrix-vector product with a matrix factored once. Introduce $z = AU$ and the set
$\mathcal C = \{z \le b\}$:

$$ \min_{U, z}\ \tfrac12 U^\top H U + g^\top U + \mathcal I_{\mathcal C}(z) \quad \text{s.t.}\quad AU = z . $$

The intuition first. The QP has two kinds of difficulty: a smooth quadratic coupling all forces through the dynamics, and
a set of simple one-sided bounds. ADMM (Boyd et al., 2011) gives each difficulty its own copy of the variables, solves each
part where it is easy (a linear system for the quadratic, a clip for the bounds), and uses a price $y$ on the disagreement
between the copies to pull them together. OSQP's version (Stellato et al., 2020) adds a second copy $\tilde U$ of the forces,
tied to $U$ by a weak spring $\sigma$, so that the hard step never needs $H$ to be invertible on its own.

Write the split problem over $(\tilde U, \tilde z)$ and $(U, z)$ with the consensus constraints $\tilde U = U$,
$\tilde z = z$, and the coupling $\tilde z = A\tilde U$ kept inside the first block as an indicator:

$$ \min\ \underbrace{\tfrac12\tilde U^\top H\tilde U + g^\top\tilde U + \mathcal I_{\{A\tilde U = \tilde z\}}(\tilde U, \tilde z)}_{f(\tilde U, \tilde z)}
   + \underbrace{\mathcal I_{\mathcal C}(z)}_{h(z)} \quad\text{s.t.}\quad \tilde U = U,\ \tilde z = z . $$

Its augmented Lagrangian, with multiplier $y$ (one per constraint row, units N for the friction rows) and penalties
$\sigma$ and $\rho$:

$$ \mathcal L_{\sigma\rho}(\tilde U, \tilde z, U, z, w, y) = f(\tilde U, \tilde z) + h(z)
   + \tfrac\sigma2\|\tilde U - U\|^2 + w^\top(\tilde U - U) + \tfrac\rho2\|\tilde z - z\|^2 + y^\top(\tilde z - z). $$

ADMM minimises over the first block, then the second, then takes a dual step. Three facts make each step cheap.

Step 1, the linear system. The $U$-update of the second block has no constraint, and its optimality condition is
$\sigma(U - \tilde U) - w = 0$; with the relaxed update below this keeps $w = 0$ for all iterations, so $w$ drops out
(Stellato et al., 2020). Substitute $\tilde z = A\tilde U$ and complete the square in the last two terms:

$$ \tilde U^{k+1} = \arg\min_{\tilde U}\ \tfrac12\tilde U^\top H\tilde U + g^\top\tilde U + \tfrac\sigma2\|\tilde U - U^k\|^2
   + \tfrac\rho2\big\|A\tilde U - z^k + y^k/\rho\big\|^2 . $$

The gradient is $H\tilde U + g + \sigma(\tilde U - U^k) + \rho A^\top(A\tilde U - z^k + y^k/\rho)$; setting it to zero:

$$ (H + \sigma I + \rho A^\top A)\,\tilde U^{k+1} = \sigma U^k - g + A^\top(\rho z^k - y^k) . $$

The matrix is fixed while $\rho$ is, so it is factored once and each iteration is two triangular solves (here one product
with a cached inverse). $\sigma > 0$ makes it positive definite even when $H$ is only semidefinite.

Step 2, the projection. With relaxation $a \in (0, 2)$ (here 1.6) the first-block output is blended with the old iterate,
$\hat z = a A\tilde U^{k+1} + (1-a)z^k$ and $U^{k+1} = a\tilde U^{k+1} + (1-a)U^k$. The $z$-update minimises
$h(z) + \tfrac\rho2\|\hat z - z + y^k/\rho\|^2$, which is the proximal operator of the indicator of $\mathcal C$:

$$ z^{k+1} = \operatorname{prox}_{\mathcal I_{\mathcal C}/\rho}(\hat z + y^k/\rho) = \Pi_{\mathcal C}(\hat z + y^k/\rho)
   = \min\big(\hat z + y^k/\rho,\ b\big) \text{ componentwise}, $$

because the prox of an indicator is the Euclidean projection onto its set, and $\mathcal C = \{z \le b\}$ is a product of
half-lines, whose projection clips each coordinate independently. Box-like constraints are where ADMM is cheapest.

Step 3, the price update. The multiplier takes a gradient-ascent step on the dual function, with step $\rho$, along the
residual of the constraint it prices:

$$ y^{k+1} = y^k + \rho\big(\hat z - z^{k+1}\big). $$

The step size $\rho$ is not arbitrary. The optimality condition of the $z$-step is
$0 \in \partial\mathcal I_{\mathcal C}(z^{k+1}) - \rho(\hat z - z^{k+1} + y^k/\rho)$, that is
$y^{k+1} \in N_{\mathcal C}(z^{k+1})$, the normal cone. For $\mathcal C = \{z \le b\}$ that means $y^{k+1} \ge 0$ and
$y_j^{k+1} = 0$ on every row below its bound: after every iteration the multipliers are dual feasible and complementary by
construction. Only primal feasibility ($A U = z$) and stationarity ($H U + g + A^\top y = 0$) remain to converge, and those
are the two residuals the solver tests. It stops when the
primal residual $\|AU - z\|_\infty$ and the dual residual $\|HU + g + A^\top y\|_\infty$ fall below
$\epsilon_{abs} + \epsilon_{rel}\cdot$scale. Two practical points:

- $\rho$ sets the balance between the two residuals. On the first trot QP I tried, a fixed $\rho$ = 0.1 took 140
  iterations and three factorisations, $\rho$ = 3 × 10⁻⁴ took 40. The code now starts from
  $\rho_0 = 0.002\,\mathrm{tr}(H)/\mathrm{tr}(A^\top A)$, which is 1.3 × 10⁻⁴ on that QP. Every 25 iterations $\rho$ is rescaled by $\sqrt{(r_{prim}/\text{scale}_p)/(r_{dual}/\text{scale}_d)}$, and the
  matrix is refactored only if that changes $\rho$ by more than five times.
- ADMM reaches about 10⁻⁴ N quickly and then crawls. Polishing finishes the job: take the rows with $y > 0$ or on their
  bound as the active set $\mathcal A$, with $A_a$ and $b_a$ their rows, and solve the equality-constrained QP on it, whose
  KKT conditions are one linear system:
  $$ \begin{bmatrix} H & A_a^\top \\ A_a & 0 \end{bmatrix}\begin{bmatrix} U \\ \lambda_a \end{bmatrix}
     = \begin{bmatrix} -g \\ b_a \end{bmatrix}. $$
  Keep the answer if it is feasible ($A U \le b$) and $\lambda_a \ge 0$: those two plus the system itself are the full KKT
  conditions, so the point is the exact optimum. Otherwise keep it only if it is feasible and no worse. At a foot with zero force, $f_z \ge 0$ and all four pyramid faces are active on three unknowns, so the KKT matrix is
  singular; a least-squares solve of the consistent system handles it, and rows the polished point violates are added and the
  system re-solved (up to five rounds). The first version polished 94% of the controller's solves and few of the
  trajectory-optimisation solves; the fixes and what each one cost me are in Failure analysis.

### Trajectory optimisation of a fast body shift

The body motion is a sideways shift of the CoM by $D$ = 6 cm in $T$ seconds, rest to rest, all four feet fixed, then held.
It is the kind of motion a robot makes before lifting a foot onto a step. The optimiser uses the same model, condensing and
solver over the whole motion ($\Delta t$ = 10 ms, $T$ + 0.2 s, 12 forces per knot: up to 720 unknowns). The cost leaves the
sideways path free, puts light weights on attitude and height while moving and heavy weights on the goal from $T$ on;
the CoM height may move within −5 cm to +3 cm of standing. The lever arms depend on the CoM path, which is what is being
optimised, so the problem is solved by sequential convex programming: linearise around the previous iterate's path, solve
the QP, repeat until the path moves less than 1 µm.

How fast can it be done? Friction caps the net sideways force by the net normal force, $|F_y| \le \mu \sum f_z$, and
$\sum f_z = m(g + \ddot c_z)$:

$$ |\ddot c_y| \le \mu\,(g + \ddot c_z). $$

Level body ($\ddot c_z = 0$): $|\ddot c_y| \le \mu g$ = 5.55 m/s². The fastest rest-to-rest move of a double integrator
with bounded acceleration is bang-bang, half the time at $+a$ and half at $-a$, covering $D = aT^2/4$:

$$ T_{level} = 2\sqrt{\frac{D}{\mu g}} = 2\sqrt{\frac{0.06}{0.566 \times 9.81}} = 0.208\ \text{s}. $$

With vertical motion allowed, push down hard while accelerating and braking (the body rises), and let it fall in between.
The instantaneous limit then moves, but the time integral of the normal force cannot: rest to rest, $\int_0^T \sum f_z\,dt
= m g T + m\,\Delta\dot c_z = m g T$. So the sideways impulse budget is fixed, $\int_0^T |F_y|\,dt \le \mu m g T$. To cover
$D$ the body needs a peak speed $v \ge D/T$, and it must gain it and lose it again, $\int |\ddot c_y|\,dt \ge 2v$:

$$ \frac{2D}{T} \le \mu g T \quad\Longrightarrow\quad T_{impulse} = \sqrt{\frac{2D}{\mu g}} = 0.147\ \text{s}. $$

Both are necessary conditions, so they are the falsification test for the optimiser: if it ever reached the goal below
0.147 s, the bound, the model or the solver would be wrong. Between 0.147 and 0.208 s a solution needs vertical pumping. A
minimum-jerk path, $y = D(10s^3 - 15s^4 + 6s^5)$, peaks at $5.77\,D/T^2$ = 8.66 m/s² for $T$ = 0.2 s, 1.6 times the level
limit: it cannot be followed at that speed.

Tipping adds a second limit of the same form: for a level body the roll moment balance about the CoM gives
$|F_y|\,h \le d \sum f_z$, with $d$ the distance from the CoM to the foot line that unloads. At the nominal pose
$d/h$ = 0.142 / 0.267 = 0.532 < $\mu$, so tipping, not slipping, is the first limit when standing still. During the shift
$d$ grows on the accelerating side and shrinks to 0.082 m on the braking side (ratio 0.307), and lowering the body raises
$d/h$, so the tipping bound depends on the path. I report it (`advanced.to_sweep.bounds`) but test only the friction bounds,
which hold for any path.

### Whole-body control below the MPC

The picture. The MPC decides how hard the ground should push on each foot. Something still has to decide what the twelve
motors do so that the ground pushes exactly that hard. Module 09 and the MPC so far use the static map
$\tau = g_j - J^\top f$: the torque that would hold the force if the leg were massless and still. The Go2's legs are 55% of
its mass and a swing foot in the 0.5 m/s trot comes down at 1.96 m/s when it touches (Failure analysis), so the static map leaves out exactly the
part of the robot the SRB also leaves out. The whole-body controller (WBC) puts that part back with module 05's mass
matrix.

The equations. In module 05's floating-base coordinates ($\nu = [v_b; \omega_b; \dot q]$, base velocities in the base
frame, 18 entries) the whole robot obeys

$$ M(q)\,\dot\nu + h(q, \nu) = S^\top\tau + J_c^\top f, \qquad S = \begin{bmatrix} 0_{12\times 6} & I_{12}\end{bmatrix}, $$

with $M$ the 18 × 18 mass matrix (CRBA, rotor armature on the diagonal), $h$ the Coriolis, centrifugal and gravity terms
(RNEA with zero acceleration), $J_c$ the stacked $3 \times 18$ Jacobians of the stance feet and $f$ their forces. The joint
rows read $M_j\dot\nu + h_j = \tau + J_{c,j}^\top f$. Set $\dot\nu = 0$ and $\nu = 0$ and they give
$\tau = g_j - J_{c,j}^\top f$: the static map is these rows with the legs frozen. Every newton-metre the WBC adds is
$M_j\dot\nu + (h_j - g_j)$, the legs' inertia and velocity terms.

Each foot has a task. A stance foot must not accelerate (no slip); a swing foot follows module 09's Bezier curve with its
feed-forward acceleration and the same PD, divided by the foot's operational mass so the closed loop keeps module 09's
43 rad/s ($m_z$ = 0.536 kg, module 09 Theory):

$$ J_i\dot\nu + \dot J_i\nu = a_i, \qquad a_i = \begin{cases} 0 & \text{stance}\\
   \ddot p_{ref} + \big(K_{sw}(p_{ref} - p) + D_{sw}(\dot p_{ref} - \dot p)\big)/m_z & \text{swing.}\end{cases} $$

Split $J_i = [J_{ib}\ J_{ij}]$ into its 6 base columns and its own leg's 3 joint columns (the other legs' columns are zero).
The Go2 leg has three joints and the task three rows, so away from the knee singularity $J_{ij}$ is invertible and the
leg's joint accelerations follow from the base acceleration $\dot\nu_b$:

$$ \ddot q_i = J_{ij}^{-1}\big(a_i - \dot J_i\nu - J_{ib}\dot\nu_b\big)
   \quad\Longrightarrow\quad \dot\nu = T\,\dot\nu_b + t_0,\qquad
   T = \begin{bmatrix} I_6 \\ -J_{ij}^{-1}J_{ib} \end{bmatrix}_{i},\ \ t_0 = \begin{bmatrix} 0 \\ J_{ij}^{-1}(a_i - \dot J_i\nu)\end{bmatrix}_{i}. $$

The first six rows of the dynamics carry no motor torque. With $\dot\nu$ substituted they fix the base acceleration as an
affine function of the stance forces:

$$ \underbrace{M_b T}_{\Lambda\ (6\times 6)}\,\dot\nu_b = J_{c,b}^\top f - h_b - M_b t_0
   \quad\Longrightarrow\quad \dot\nu_b = G f + a_0,\quad G = \Lambda^{-1}J_{c,b}^\top,\ a_0 = -\Lambda^{-1}(h_b + M_b t_0). $$

$\Lambda$ is the trunk's inertia as the stance forces see it with every foot doing its task. Units: the rows of $G$ are
m/s² per N (linear) and rad/s² per N (angular). The forces then come from a small QP that stays close to the plan and asks
the trunk to rotate as the SRB predicted:

$$ \min_f\ w_f\,\|f - f_{mpc}\|^2 + w_\omega\,\|G_\omega f + a_{0,\omega} - \dot\omega_{srb}\|^2
   \quad\text{s.t. the friction pyramid,}\qquad \dot\omega_{srb} = R^\top I_w^{-1}\textstyle\sum_i r_i\times f_{mpc,i}, $$

with $G_\omega$, $a_{0,\omega}$ the angular rows. Finally $\tau = (M\dot\nu + h - J_c^\top f)_{[6:18]}$, plus the damping
cancellation $b\dot q$ of module 09. Why a trunk task and no CoM task: the six base rows are Newton and Euler for the whole
robot, so for any $f$ the CoM accelerates by $\sum f/m - g$ exactly as the MPC assumed. What the legs change is how the
trunk turns, and the SRB's attitude prediction is about the trunk. With $w_\omega$ = 0 the forces stay the MPC's and the
WBC is pure inverse dynamics; I report both.

The trunk target as written is an acceleration at one instant; it has no stiffness against a roll that has already
happened. The only stiffness the loop has is the MPC's, which sees the attitude every 20 ms and holds its forces in between
(Failure analysis, "The WBC rolled 1.9° at 0.5 m/s"). So the WBC adds an attitude term to the target, at the 4 ms control
rate, on roll only:

$$ \dot\omega_{des} = \dot\omega_{srb} + R^\top\!\big(-K_p\,e - K_d\,\omega_{w}\big),\qquad e = (\phi, 0, 0),\ \omega_w = (\omega_{w,x}, 0, 0), $$

with $\phi$ the roll angle, $K_p$ = 2500 rad/s² per rad and $K_d = 2\sqrt{K_p}$ = 100 rad/s²  per rad/s (critically damped, natural
frequency $\sqrt{K_p}$ = 50 rad/s = 8 Hz, 31 control ticks per period). Pitch has the same two gains available
(`kp_att`, `kd_att` in `WBCLocomotion`) and they are zero by default.

Worked example (`advanced.wbc.unit_response`, standing pose, zero velocity, every foot held by its task). One newton of
vertical force at FL. The SRB predicts a roll acceleration of 0.837 rad/s² and a pitch acceleration of −0.402 rad/s²
($I_b^{-1}(r\times e_z)$, the worked example above). The full model gives 2.59 and −0.509 rad/s². In roll the trunk is
3.1 times more sensitive than the SRB says: with the feet held, the legs do not roll with the trunk, and the effective roll
inertia is 0.142 m / 2.59 rad/s² per N = 0.055 kg m² against the locked 0.170 kg m². Vertically the two agree to 0.8%
(0.0663 against $1/m$ = 0.0658 m/s² per N). This single number is the size of the SRB's angular error that the Failure
analysis measures from MuJoCo's momentum, seen from the other side.

## Implementation

| Function (`mpc.py`) | Equation / role |
|---|---|
| `srb_continuous(psi, r, I_b, m)` | $A_c$, $B_c$ of the SRB, linearised at zero roll and pitch |
| `discretise(A, B, dt, method)` | three-term exact ZOH, or Euler for the ablation |
| `condense(As, Bs)`, `rollout` | $A_{qp}$, $B_{qp}$ for time-varying steps; `rollout` is the definition it is checked against |
| `qp_admm(P, q, A, b, ...)` | ADMM with OSQP's splitting, adaptive $\rho$, polishing with active-set refinement |
| `MPCProblem.build`, `.solve` | $H$, $g$, pyramid rows per stance force, torque rows on step 0; returns forces (N, 4, 3) |
| `MPCLocomotion` | module 09's `Locomotion` with the stance forces taken from the plan; `horizon()` builds mask, footholds, reference |
| `optimise_body_motion` | sequential convex programming for a fixed-feet body motion |
| `srb_nonlinear_rhs` | full SRB (rotation matrix, gyroscopic term, moving lever arms), only to check the plan |
| `wbc_solve(T, q, v, ...)` | the whole-body QP: $\dot\nu = T\dot\nu_b + t_0$, $\dot\nu_b = Gf + a_0$, the force QP, $\tau = (M\dot\nu + h - J_c^\top f)_{[6:]}$ |
| `WBCLocomotion` | `MPCLocomotion` with `wbc_solve` after the plan; swing tasks from module 09's curve (`swing_accelerations`) |

Design choices and why:

- Horizon $N$ = 10 steps of 40 ms, 0.4 s, one trot cycle: every foot appears in stance at least once in the plan. The
  horizon ablation (Validation) shows nothing gained beyond $N$ = 5 on roll and twice the solve time per doubling.
- Re-solve every 5 control ticks (20 ms) and whenever the stance mask changes. Between solves the controller applies the
  force of the plan step that contains the current time, not the first force: a 40 ms step lasts ten ticks and the plan
  already says what the force should become. Re-solving at every touchdown keeps the first step's mask equal to the real one;
  without it a new stance foot would carry no force until the next scheduled solve.
- The reference starts from module 09's integrated target $p_d$ (with its 5 cm anti-windup clip), so both controllers chase
  the same point and the comparison isolates the force planner.
- Contact points are the current feet for feet in stance, module 09's live Raibert target for a swinging foot that lands
  within the horizon, and a Raibert prediction on the reference for a foot that will lift and land again.
- The CoM is the state, not the base: the CoM offset from the base (module 08 `com`) is added to the reference.
- Module 09's own stance QP still runs inside `super().__call__` and its result is discarded. I turned off its torque rows
  because they raised "no feasible start" during falls at 35 N s, which ended MPC runs that had not failed (Failure analysis).
- The WBC's unknowns are the stance forces only (6 in the trot): the base acceleration is eliminated through $\Lambda$ and
  the joint accelerations through the leg Jacobians, so module 08's active set solves it exactly in a fraction of a
  millisecond. That elimination needs square, invertible leg Jacobians. A leg with more joints than task rows, or a task on
  the trunk with priorities, needs the general form: all of $\dot\nu$, $f$ and $\tau$ as unknowns, or null-space
  projections as in Kim et al. (2019). Contact points are the foot sphere centres, as in module 09's Jacobians; the SRB
  term $\dot\omega_{srb}$ uses the floor points, as the plan does. The WBC has no torque-limit rows; `sim.run` clips.
  Weights $w_f$ = 1 N⁻², $w_\omega$ = 100 s⁴: one rad/s² of trunk error costs as much as 10 N of force change. In the
  prototype $w_\omega$ = 10, 30, 100 and 1000 gave the same roll at 0.5 m/s to 0.01°: the trunk term dominates at any of them.
- One BLAS thread (`OMP_NUM_THREADS=1`, set at the top of `validate.py`). With the default threads the p95 solve time was
  80 ms at a load average of 56 against 2.6 ms single-threaded at 22 to 34: on a loaded machine the thread pool, not the
  arithmetic, sets the tail.

Weights, $Q$ per state (roll, pitch, yaw; x, y, z; $\omega$; $v$): (200, 200, 200; 900, 900, 1000; 10, 10, 10; 20, 20, 20),
$\alpha$ = 10⁻⁵ N⁻². They came out of one tuning pass on the trot, recorded in `advanced.tuning`:

| Variant | 0.3 m/s sideways: $v_y$ | roll p-p | 1.0 m/s forward: $v_x$ | yaw drift |
|---|---|---|---|---|
| first guess (position 300, yaw 50, $\omega$ 1) | 0.222 m/s | 4.7° | 0.894 m/s | 0.040 rad/s |
| position × 3 | 0.299 m/s | 6.4° | 0.966 m/s | 0.050 rad/s |
| velocity × 5 | 0.158 m/s | 4.5° | 0.846 m/s | 0.047 rad/s |
| chosen: position × 3, yaw × 4, $\omega$ × 10 | 0.287 m/s | 5.9° | 0.949 m/s | 0.025 rad/s |

The surprise in this table: a heavier velocity weight made the robot slower, not faster. The swing legs drag the body
backwards with a steady force (module 09, anti-windup), and the only term that answers a steady disturbance is the position
error, which acts as the integral of the velocity error. A larger velocity weight shifts the balance of the cost towards
"match the speed now" and away from "close the position gap", which lowers the effective position gain and so the force
available against the drag. The position weight is the one to raise. The yaw and $\omega$ weights halved the heading drift
at 1 m/s at the price of some lateral speed.

### Tips and pitfalls

- Sign of the stance torque: $\tau = g_j - J^\top f$ with $f$ the force the ground applies to the foot. The leg pushes the
  ground with $-f$; with $+J^\top f$ the stance legs pull on the floor instead of pushing on it.
- Frames: MuJoCo's `qvel[3:6]` is body-frame $\omega$; the SRB wants world-frame $\omega$ (`R @ qvel[3:6]`). The yaw state
  must be unwrapped near the reference yaw (`state()` does it); a raw `atan2` jumps by $2\pi$ at ±180° and the MPC then
  commands a full turn.
- Gravity as a thirteenth state keeps the model linear ($\dot v_z = -x_{13}$); give it zero weight and the reference
  value 9.81.
- Remove swing-foot columns instead of bounding them to zero; in the trot that halves the unknowns (60 instead of 120) and
  ADMM, which meets bounds only to its tolerance, has nothing to leave slightly non-zero.
- Warm-start ADMM only when the mask over the horizon is unchanged (`MPCLocomotion` checks it): a plan with the other
  diagonal in stance has its forces in different columns and is not a nearby point.
- Quick sanity checks, in this order: (1) standing with all four feet, the planned vertical forces must sum to
  $m g$ = 149 N; MuJoCo's own split is about 33 N per front foot and 41 N per rear foot (`sim.py` demo); (2) the equivalent gains are positive and $\zeta$ is near 1 (if a gain is
  negative, a sign in $B_c$ is wrong; a negative eigenvalue across a two-foot support line is correct, see the gains table);
  (3) the predicted roll and pitch over the horizon decay towards the reference (block diagram, lower right); (4) the solve
  time distribution has no tail at the iteration cap.
- What a healthy run looks like here: the commanded $f_z$ of FR rises from about 18 N at touchdown to about 96 N late in
  stance and drops to zero at lift-off (`grf` figure); roll peak-to-peak below 1° in place and at 0.5 m/s; ADMM median 35
  iterations. Signs I would look for first if it broke: forces pinned at the 150 N cap (the reference is unreachable: check
  it and the clip), roll that grows over seconds (yaw wrap or a sign in $B_c$), iterations at the 4000 cap (an infeasible
  QP, for instance torque rows that cannot be met).
- Tuning order I used: stand; trot in place; trot at 0.5 m/s; then the sideways and the fast command, raising the position
  weight until the speed error was inside the band. What I would do differently: compute the equivalent gains first. I
  wrote `equivalent_gains` after the tuning pass, and its trot row (sideways stiffness 389 N/m as built, a fifth of the
  standing value, negative across the support line) would have told me before the first run that the sideways command was
  the one to tune on.
- Mean height is a cheap and telling diagnostic. Plot it against speed next to the target before anything else: a body that
  sinks with speed while the force tracking looks fine is a cost trade (here the plan deferring vertical force to steps it
  never executes, Failure analysis), and a body that rides above its target at low speed is unplanned load, usually
  touchdown impacts.
- Check every mean contact force against momentum before interpreting it: over a window of length $T$ the mean net
  vertical ground force must equal $mg + m\,\Delta v_z/T$. A log taken at control ticks, when control runs slower than
  physics, can miss this by 5 N here (Failure analysis); the physics-step log matches it to 0.03 N.
- When the plan and the robot disagree, ask which layer is wrong with one number: the RMS error of the one-step attitude
  prediction against a "no change" predictor (`prediction_errors`). Above 1, the model is worse than ignoring it, and the
  feedback is doing the work. With the static map at 0.5 m/s the ratio is 1.10 in roll and 1.33 in pitch; with the WBC it
  is 0.51 and 0.79 (`advanced.wbc.rows`).
- WBC pitfalls I hit or checked: module 05's floating-base velocity has the base linear velocity in the base frame and
  MuJoCo's `qvel` has it in the world frame (`from_mj_vel`, `to_mj_acc`); comparing accelerations without converting
  leaves an error of $\omega \times v$. $\dot J\nu$ must be the point's acceleration at zero joint acceleration, gravity
  off. Check the WBC open loop before closing the loop: feed its $\tau$ and $f$ to the forward dynamics and require its own
  $\dot\nu$ back to rounding (`wbc_closure_fd_max`, 2.3 × 10⁻¹³ here). A sign error in $J_c^\top f$ passes every
  closed-loop smoke test for a second and then folds the legs.

## Experiment

```bash
DISPLAY=:0 MUJOCO_GL=glfw .venv-modules/bin/python modules/m10_mpc/validate.py      # 387 to 2295 s, see below
OMP_NUM_THREADS=1 .venv-modules/bin/python -m pytest -q modules/m10_mpc             # 12 tests, 60 to 65 s at load 5 to 9
```

Every closed-loop trial: `place_on_ground`, 0.5 s under the stand gait, then the gait starts at $t$ = 0 (module 09's protocol
and helpers: `profile`, `staircase`, `shifted`, `force_errors`, `GaitRecorder`). Control at 250 Hz, physics at 500 Hz. The
simulation is deterministic; the only random numbers are the discretisation test models (seed 0) and the condensing test
vectors (seed 3). A run took 387 s at a 1-minute load average of 7.5 at the start and 5.4 at the end; the latest run,
with the physics-step force log added to the height study, took 857 s while the load rose from 1.3 to 40.7; the run after module 09 gained its stance foot damper and rising swing start, with the push gain scan, took 543 s at a load of 2.4 rising to 4.1. Both include
six serialised renders. The run after the roll loop was added to the WBC took 2295 s while the load fell from 26 to 11 (full run,
no quick mode). Apart from the WBC rows, solve times and the earlier height-study fields, the runs wrote identical numbers.

The tests assert every threshold of the table below on shortened runs (each shortening is stated in `test_mpc.py`) and
check that `results.json` misses no criterion (`KNOWN_MISSES` is empty). Their run time is a known miss of the module contract's
60 s budget on this machine. One run took 59.8 s at a load average of 5; a later one 58.4 s at load 4 to 5. I then cut
2.1 simulated seconds (the shared 0.5 m/s trot to 2.5 s, module 09's 0.6 m/s run to 2.0 s, three of the five push runs to
2.0 s; the N = 1 run could not be cut, see `test_mpc.py`) and timed the old and the new suite back to back, alternating:
65.2 and 60.5 s for the old, 62.9 and 61.9 s for the new, at loads of 5 to 9 (`pytest -q`, 12 passed each time, user CPU
time equal to wall time). The saving is smaller than the run-to-run spread, and the suite sits at or just over 60 s. At
load 8 to 20 the new suite took 84 and 108 s with the user CPU time again equal to the wall time, so the core itself was
slower, not shared. The cost is the closed loop itself, about 1 s of wall time per simulated second (14.5 s for the 15.5
simulated seconds of `test_place_sweep_levels_and_horizon` in the 58.4 s run).
Getting real headroom needs either a faster controller loop or fewer closed-loop seconds per criterion; I did neither.
My first version took 67 s; sharing the 0.5 m/s runs between tests and putting the in-place trot, the 0.6 m/s horizon row
and three sweep levels into one run brought it to 60. The whole `pytest -q modules` suite passed with them, 188 tests in
225 s.

| Level | Trial | Measured |
|---|---|---|
| fundamental | 30 random SRB models (1 to 4 feet, any yaw) at 10, 40, 100 ms; 20 MPC QPs recorded in a 0.5 m/s trot | ZOH vs `expm`; Euler gap; ADMM vs active set vs SLSQP: objective, violation, time |
| fundamental | standing and trot-diagonal MPC at the nominal pose | equivalent PD gains, finite-difference check |
| fundamental | 2 s MPC trot at 0.5 m/s, logged every physics step (also at 1 ms); 2 s standing with a sideways push and a torque push | Newton, centroidal angular momentum and the SRB's $\dot\omega$ against MuJoCo, 0.1 s windows |
| fundamental | stand 2 s; stand with an 8 N s sideways push, both controllers | height, tilt, return to target |
| intermediate | trot in place 4 s; trot 0.5 m/s 6 s, both controllers | drift, height, tilt, speed, roll, commanded vs MuJoCo force, solve time |
| intermediate | module 09's staircases, both controllers: $v_x$ = 0.2 to 1.5 m/s, −0.2, −0.4; $v_y$ = ±0.2, ±0.3; $\omega_z$ = ±0.5, ±1, ±1.5 (2.5 s per level, last 1.5 s measured) | tracking, roll |
| intermediate | sideways push on the base, 0.1 s, 1.5 s into a 0.5 m/s trot, 10 to 50 N s, both controllers, until two falls in a row | fall (tilt > 60°, base < 0.15 m or a solver exception), peak tilt, sideways excursion, recovery time (last time the sideways speed averaged over one 0.4 s cycle exceeds 0.1 m/s) |
| advanced | trot 0.6 m/s 4 s for $N$ = 1, 2, 5, 10, 20 (40 ms), 20 (20 ms), and 10 with Euler | speed, roll, pitch, solve time |
| intermediate | FR touchdowns in the 6 s trots at 0.5 m/s (10 per run), both controllers, and the MPC with the touchdown aimed at the resting height (`z_td` = +0.009 m) | first contact (f_z > 1 N) against the schedule, foot vertical speed, force peak and the force commanded then |
| intermediate | 3 s MPC trots at 1.0 m/s with one change at a time (torque rows off, pyramid μ = 1.5, f_z cap 400 N, height weight × 10), at 1.5 m/s and 0.3 m/s sideways with and without the height weight × 10; the recorded QPs re-solved with one group of state errors set to zero | mean base height (last 1.5 s), planned and measured net f_z, contribution of each error to the planned f_z |
| intermediate | yaw rate −0.5 and +0.5 rad/s from a standstill, and −0.5 rad/s after +1.5 rad/s, both controllers | mean yaw rate over the last 1.5 s |
| advanced | 6 cm sideways shift, move time 0.40 to 0.14 s; nonlinear SRB rollout of the 0.2 s plan; the 0.2 s shift in MuJoCo with module 09, the MPC on a minimum-jerk reference, the MPC on the optimised plan | goal error, SCP convergence, bounds, defect, settle time, roll, minimum foot load |
| advanced | WBC: 30 states of the 0.5 m/s WBC trot re-checked offline; 4 s trots at 0.5, 1.0, 1.5 m/s (last 2 s) with the static map, the WBC, the WBC without its roll loop and the WBC without its trunk task (the last two at 0.5 and 1.5 m/s); roll-loop gain sweep at 0.5 m/s | closure against module 05 and MuJoCo, speed, height, roll, pitch, force tracking, one-step attitude prediction error |

## Validation

44 of 44 criteria pass. Two groups of checks missed and were fixed in the controller, not in a threshold. The push checks: after module 09 gained its rising swing start and stance foot damper the MPC fell at 37 and 38 N s in a 4 s run, where the acceptance test needs it to survive 38 N s (Failure analysis, "The push limit moved with module 09's touchdown work"); the foothold gain of 0.8 restored it. The other, `wbc_roll_ptp_ratio_0.5`, missed in the first full run (3.21 against <= 1.00); it was
fixed in the controller, not in the threshold (Failure analysis, "The WBC rolled 1.9° at 0.5 m/s"). The nine WBC rows were
added in a second pass, after prototypes of the WBC at 0.5, 1.0 and 1.5 m/s with trunk weights 0 to 1000, and before the
first full run; the roll row encodes what a WBC must not do. The other thresholds were set after prototypes of each experiment
and before the first full run. Three
were changed before the full run, after a prototype showed my first expectation was wrong, and each change is explained here
and in Failure analysis: the Newton check (first 1e-6 m/s, see "MuJoCo's step does not conserve the CoM momentum exactly"),
the trajectory-optimisation defect (first a 2 mm position bound, which the exact linear part met trivially; replaced by the
attitude check), and the SCP convergence check (first "at most 15 iterations", which a run stopped at the 15-iteration cap
also met). Some thresholds sit close to the prototype values they were set from: the settle ratio 0.8 against prototypes of
0.69 and 0.78, the 18 N s tilt ratio 0.5 against 0.48. Those two rows say "reproduction check" in the Result column: read
them as "the prototype result reproduced", not as margin.

| Level | Check | Measured | Acceptance | Result | `results.json` key (`checks.`) |
|---|---|---|---|---|---|
| fundamental | three-term ZOH against `scipy.linalg.expm`, 30 random models, max entry error | 2.78e-17 | < 1.00e-12 | pass | `zoh_vs_expm_max` |
| fundamental | Euler against ZOH, $B_d$ max entry difference at 40 ms (must be visible) | 0.00167 | > 1.00e-4 | pass | `euler_vs_zoh_Bd_max_dt0.04` |
| fundamental | condensed prediction against step-by-step rollout, 5 recorded QPs, max rel. | 5.79e-16 | < 1.00e-10 | pass | `condense_vs_rollout_max` |
| fundamental | ADMM against module 08 active set, objective, 20 recorded trot QPs, max rel. | 1.26e-15 | < 1.00e-6 | pass | `qp_admm_vs_aset_obj_rel_max` |
| fundamental | ADMM constraint violation, max | 4.97e-14 N | < 1.00e-6 N | pass | `qp_admm_viol_max_N` |
| fundamental | SciPy SLSQP against active set, objective, 8 QPs, max rel. | 6.52e-13 | < 1.00e-5 | pass | `qp_scipy_vs_aset_obj_rel_max` |
| fundamental | equivalent gain: finite difference of the solver against $-2H^{-1}B^\top LA$, rel. | 4.74e-11 | < 1.00e-6 | pass | `gain_fd_vs_closed_rel` |
| fundamental | Newton: CoM velocity change over 0.1 s from MuJoCo foot forces, 28 windows, max | 0.00146 m/s | < 0.00500 m/s | pass | `srb_linear_dv_err_max_mps` |
| fundamental | same error at 1 ms over 2 ms physics step, |ratio − 0.5| | 0.0319 | < 0.150 | pass | `srb_linear_err_dt_ratio_dev` |
| fundamental | angular momentum change about the CoM from foot forces and contact torques, rel. RMS | 0.00761 | < 0.0500 | pass | `centroidal_dk_err_rel` |
| fundamental | SRB yaw-rate change against MuJoCo, trot, rel. RMS | 0.142 | < 0.300 | pass | `srb_dw_yaw_err_rel` |
| fundamental | MPC standing, mean height against target, 1.5 s | 4.30e-5 m | < 0.00500 m | pass | `stand_height_err_m` |
| fundamental | MPC standing, max tilt | 0.0149 ° | < 0.500 ° | pass | `stand_tilt_max_deg` |
| fundamental | MPC standing, 8 N s sideways push, distance from target 2.4 s later | 5.00e-4 m | < 0.0100 m | pass | `stand_push_return_err_m` |
| intermediate | trot in place 4 s, horizontal drift | 1.12e-3 m | < 0.0500 m | pass | `trot_place_drift_m` |
| intermediate | trot in place, height std | 0.00121 m | < 0.00500 m | pass | `trot_place_height_std_m` |
| intermediate | trot in place, max of roll and pitch std | 0.253 ° | < 1 ° | pass | `trot_place_tilt_std_deg` |
| intermediate | trot 0.5 m/s, |mean speed − command|, 4 s | 5.98e-4 m/s | < 0.0500 m/s | pass | `trot_speed_err_mps` |
| intermediate | trot 0.5 m/s, roll peak-to-peak, MPC over module 09 | 0.090 | < 0.500 | pass | `trot_roll_ptp_ratio_mpc_over_m09` |
| intermediate | trot 0.5 m/s, ADMM solve time, median | 1.10 ms | < 4 ms | pass | `solve_ms_median` |
| intermediate | trot 0.5 m/s, ADMM solve time, p95 | 1.71 ms | < 20 ms | pass | `solve_ms_p95` |
| intermediate | $v_x$ ∈ {−0.4 … 0.8}: max of error − (0.05 + 0.1 |v|) | -0.0697 m/s | <= 0 m/s | pass | `sweep_vx_max_excess_upto_0.8_mps` |
| intermediate | $v_y$ ∈ {±0.2, ±0.3}: max of error − band | -0.0612 m/s | <= 0 m/s | pass | `sweep_vy_max_excess_mps` |
| intermediate | $\omega_z$ ∈ {±0.5, ±1, ±1.5}: max error | 0.0321 rad/s | < 0.100 rad/s | pass | `sweep_wz_max_err_radps` |
| intermediate | roll peak-to-peak at 0.6 m/s, MPC over module 09 | 0.112 | < 0.500 | pass | `sweep_roll_ptp_ratio_0.6` |
| intermediate | largest sideways impulse survived during the 0.5 m/s trot, MPC over module 09 | 1.62 | >= 1.25 | pass | `push_max_survived_ratio` |
| intermediate | peak tilt after an 18 N s push, MPC over module 09 | 0.440 | < 0.500 | pass, reproduction check (prototype 0.48) | `push_tilt_ratio_18` |
| advanced | roll peak-to-peak at 0.6 m/s, N = 10 over N = 1 | 0.236 | < 0.500 | pass | `horizon_roll_ratio_N10_over_N1` |
| advanced | SCP runs with T ≥ $T_{impulse}$ not converged in 15 iterations | 0 | <= 0 | pass | `to_unconverged_feasible` |
| advanced | optimised forces outside the pyramid, max over the sweep | 2.76e-12 N | < 1.00e-6 N | pass | `to_friction_viol_max_N` |
| advanced | move times below $T_{level}$ reached within 1 mm | 1 | >= 1 | pass | `to_reached_below_flat_bound` |
| advanced | move times below $T_{impulse}$ reached within 1 mm (falsification test) | 0 | <= 0 | pass | `to_reached_below_impulse_bound` |
| advanced | plan against nonlinear SRB with the same forces, CoM path, max | 3.89e-16 m | < 1.00e-9 m | pass | `to_nonlinear_defect_m` |
| advanced | same, roll, max | 2.26 ° | < 3 ° | pass | `to_nonlinear_roll_defect_deg` |
| advanced | MuJoCo, time to stay within 5 mm of the 6 cm shift, optimised over minimum-jerk reference | 0.782 | < 0.800 | pass, reproduction check (prototypes 0.69 and 0.78) | `shift_settle_ratio_to_over_minjerk` |
| advanced | WBC: module 05 forward dynamics with the WBC's $\tau$, $f$ returns its $\dot\nu$, 30 states, max | 1.71e-13 | < 1.00e-9 | pass | `wbc_closure_fd_max` |
| advanced | WBC: MuJoCo `mj_inverse` at $(q, \nu, \dot\nu)$ against $S^\top\tau + J_c^\top f$, max | 8.53e-14 N, N m | < 1.00e-8 | pass | `wbc_vs_mj_inverse_max` |
| advanced | WBC: stance feet at zero acceleration, swing feet on their task, max | 1.42e-14 m/s² | < 1.00e-9 m/s² | pass | `wbc_task_acc_err_max` |
| advanced | WBC over static map, mid-stance $f_z$ RMS, 0.5 m/s | 0.486 | < 0.700 | pass | `wbc_fz_rms_mid_ratio_0.5` |
| advanced | WBC, 1.0 m/s: |mean speed − command| | 1.09e-4 m/s | < 0.0200 m/s | pass | `wbc_speed_err_1.0_mps` |
| advanced | WBC, 1.5 m/s: |mean base height − target| | 0.00071 m | < 0.0100 m | pass | `wbc_height_err_1.5_m` |
| advanced | WBC, 0.5 m/s: one-step roll prediction RMS over "no change" | 0.735 | < 1.00 | pass | `wbc_pred_ratio_roll_0.5` |
| advanced | same, pitch | 0.790 | < 1.00 | pass | `wbc_pred_ratio_pitch_0.5` |
| advanced | WBC over static map, roll peak-to-peak, 0.5 m/s | 0.763 | <= 1.00 | pass (first full run 3.21, fixed by the roll loop) | `wbc_roll_ptp_ratio_0.5` |

Comparison on the same commands and pushes (same process, `intermediate.trot`, `intermediate.sweeps`, `intermediate.pushes`):

| Quantity | Module 09 | MPC |
|---|---|---|
| trot 0.5 m/s: mean speed | 0.4978 m/s | 0.4994 m/s |
| trot 0.5 m/s: roll / pitch peak-to-peak | 6.33° / 0.644° | 0.566° / 0.595° |
| trot 0.5 m/s: height peak-to-peak | 5.90 mm | 5.89 mm |
| trot 0.5 m/s: mean base height (target 0.2884 m) | 0.3013 m (+12.9 mm) | 0.2942 m (+5.8 mm) |
| 0.6 / 1.0 / 1.5 m/s: mean base height | 0.3019 / 0.3048 / 0.3098 m | 0.2931 / 0.2785 / 0.2706 m |
| ±0.3 m/s sideways: mean base height | 0.2997 / 0.2991 m | 0.2819 / 0.2811 m |
| trot 0.5 m/s: $f_z$ commanded vs MuJoCo, RMS mid-stance / whole stance | 3.65 / 8.80 N | 10.3 / 13.2 N |
| 0.6 / 1.0 / 1.5 m/s: achieved speed | 0.581 / 0.878 / 1.200 m/s | 0.599 / 0.939 / 1.316 m/s |
| 0.6 / 1.0 / 1.5 m/s: roll peak-to-peak | 7.60 / 12.31 / 16.72° | 0.850 / 2.28 / 3.72° |
| 0.3 m/s sideways: achieved, roll peak-to-peak | 0.248 m/s, 5.43° | 0.286 m/s, 6.28° |
| −0.5 rad/s yaw: achieved | -0.499 rad/s | -0.468 rad/s |
| largest sideways push survived / first fall | 26 / 30 N s | 42 / 46 N s |
| 18 N s push: peak tilt, sideways excursion, recovery | 25.7°, 0.166 m, 0.408 s | 11.3°, 0.209 m, 0.428 s |
| 30 N s push: peak tilt, sideways excursion | 63.7° (counted as a fall; recovers), 0.687 m | 24.1°, 0.465 m |
| standing, 8 N s push: distance from target 2.4 s later | 7.65 mm | 0.500 mm |
| stance-force computation per solve | module 08 QP, 12 unknowns | 1.10 ms median, 1.71 ms p95, 60 unknowns |

What I read from it. The MPC's clearest gain is attitude: roll in the forward trot drops by a factor of 11
at 0.5 m/s and is 3.72° at 1.5 m/s, where module 09 reaches 16.7°. This is the effect module 09's
theory predicted: on one diagonal the one-step QP must refuse sideways force that would tip the body, while the MPC plans the
tipping and its correction across the next stance. The same mechanism carries the push result. After a 30 N s push module 09
rolls to 63.7°, past the 60° line I set as a fall, and in this run comes back; at 34 N s it falls for real (tilt
152°, base down to 0.145 m). The MPC keeps the tilt at 24.1° after 30 N s and survives up to
42 N s. The 60° rule is strict for module 09: counting its 30 N s recovery as survived, the ratio would be
1.40 instead of 1.62, still above the 1.25 criterion. The price is visible in the
same rows: the MPC lets the body travel further sideways (0.209 m against 0.166 m at 18 N s), because its
cost trades position for attitude, and its mid-stance force tracking is worse (10.3 N against 3.65 N RMS).
I first put that on the staircase command, which changes every 40 ms; the WBC tracks the same staircase to 5.03 N, so the
larger part was the static torque map. In the sideways trot the MPC is faster (closer to the
command) but rolls more than module 09; the position weight that bought the speed also asks for more sideways force, and
sideways force on a diagonal is what makes roll. Turning is close for both: the largest yaw-rate error is 0.0113 rad/s for module 09 and
0.0321 rad/s for the MPC.

Figures:

![MPC block diagram and one plan](figures/block_diagram.png)

*Left: one control tick. The horizon builder takes the schedule and module 09's footholds and builds the time-varying SRB
model; the QP returns forces for every stance foot of every step; the controller applies the step that contains the current
time. Right: a real plan from the 0.5 m/s trot at t = 3.00 s. Top: planned normal force per leg over the 10 steps; the
diagonals alternate every 0.2 s, and within a diagonal the two loads are far from equal (RL 124 N against FR 33 N in the
first step of their stance): moving the centre of pressure along the diagonal is how two feet make pitch and roll moments.
Bottom: the predicted pitch decays from 1.6° to 0.5° over the 0.4 s horizon and does not reach the reference (amber); the
predicted roll stays below 0.25°. A plan does not have to reach the reference within the horizon: the position and
velocity terms pull against the attitude terms, and the plan is rebuilt 20 ms later anyway.*

![Velocity tracking](figures/velocity_tracking.png)

*Left: the forward staircase, commanded (amber), module 09 (violet), MPC (blue). Right three: achieved against commanded
over the last 1.5 s of each level, with module 09's acceptance band. Above 0.8 m/s both fall short of the command, for the
same reason (the 5 cm position clip, Failure analysis); the MPC stays inside the band up to 1.5 m/s (1.32 m/s), module 09
leaves it at 1.5 m/s (1.20 m/s).*

![Roll against speed and horizon](figures/roll_and_horizon.png)

*Left: roll peak-to-peak per forward speed. Right: the horizon ablation at 0.6 m/s: roll peak-to-peak (blue) and median
solve time (amber, right axis). One step of look-ahead already halves module 09's roll, but pitches by 7.59° (Failure
analysis); two steps take most of the rest;
beyond five there is nothing left to gain and the solve time keeps growing.*

![Commanded and MuJoCo normal force](figures/grf.png)

*FR normal force over three trot cycles at 0.5 m/s. Grey: MuJoCo. Amber: commanded. Both controllers show a touchdown
spike that neither commanded: 152 N (module 09) and 140 N (MPC), 16 ms before the scheduled touchdown, while the leg is
still a swing leg and its commanded stance force is zero. The foot touches 24 ms (module 09) and 28 ms (MPC) early at 1.9 m/s downwards (Failure
analysis). The MPC's command is a staircase that follows the plan steps; between steps MuJoCo's force wanders around it.*

![Solve time](figures/solve_time.png)

*Left and middle: solve time and ADMM iterations of the 347 solves in the 0.5 m/s trot. Right: median time per solver on the
20 recorded QPs, same machine and process (ratio is the meaningful number; absolute times depend on the load).*

![Sideways push during the trot](figures/push_recovery.png)

*Left and middle: sideways speed and roll after a 30 N s push (grey band: the push). Module 09 rolls past 60° (a fall by
the definition used here) and its roll is back inside 5° 1.56 s after the push; the MPC's roll stays above −24.1° and is inside
5° after 1.08 s. Right: peak tilt against impulse; open red markers are falls, squares for module 09 (30 and
34 N s) and circles for the MPC (46 and 50 N s), drawn at 90° when the tilt went past it.*

![Trajectory optimisation of the sideways shift](figures/trajectory_optimisation.png)

*Left: the optimised 0.2 s shift. The CoM rises 16.4 mm (z drawn × 3) while it accelerates and falls back while it
brakes; the minimum-jerk path (dashed) is what a planner without the model would ask for. Second: net sideways force against
the friction limit $\mu \sum f_z$; the plan sits on the limit while accelerating, the normal force (and so the limit) drops
to zero in mid-motion, and the braking rides a rising limit; the dashed line is the limit of a level body. Third: goal error
against move time, with the two bounds of Theory. Right: the 0.2 s shift executed in MuJoCo.*

![SRB model against MuJoCo's momentum](figures/srb_model_check.png)

*Angular momentum about the CoM in the 0.5 m/s trot: MuJoCo's (grey) against the SRB's $I_w\omega_{base}$ (blue). In pitch
the two are out of phase: the swinging diagonal carries most of the pitch momentum, which the SRB attributes to the body.*

![Whole-body control below the MPC](figures/wbc.png)

*The same MPC with the static torque map (violet), with the WBC (blue) and with the WBC without its trunk task (grey),
4 s trots, last 2 s (`advanced.wbc.rows`). Left: FR normal force at 1.5 m/s, commanded (solid) and delivered by MuJoCo
(dotted). With the WBC the delivered force follows the planned staircase through mid-stance; with the static map it lags
it by tens of newtons. Middle: achieved speed; the WBC reaches 1.000 and 1.505 m/s where the static map reaches 0.946 and
1.334. Right: mean base height against the target (amber) and module 09's staircase (grey crosses). The static map sinks by
14 mm at 1.5 m/s; the WBC stays within 0.7 mm of the target. Without the trunk task the WBC sinks as well (0.272 m at
1.5 m/s): the height comes from the trunk task, the speed mostly from the inverse dynamics.*

Videos (amber discs: Raibert targets of the swing feet; green discs: stance feet; amber arrow: commanded velocity; grey
arrow: base velocity; module 09's overlay recorder):

[![MPC trot](media/mpc_trot.png)](media/mpc_trot.mp4) [MPC trot at 0.5 m/s, 6 s](media/mpc_trot.mp4)

[![Push, module 09](media/push_m09.png)](media/push_m09.mp4) [module 09, 30 N s sideways push: rolls to 64° and recovers](media/push_m09.mp4)

[![Push, MPC](media/push_mpc.png)](media/push_mpc.mp4) [MPC, the same 30 N s push](media/push_mpc.mp4)

[![Shift, optimised](media/shift_mpc_to.png)](media/shift_mpc_to.mp4) [6 cm shift in 0.2 s, MPC tracking the optimised plan, 5× slow motion](media/shift_mpc_to.mp4)

[![Shift, minimum jerk](media/shift_mpc_minjerk.png)](media/shift_mpc_minjerk.mp4) [the same shift on a minimum-jerk reference, 5× slow motion](media/shift_mpc_minjerk.mp4)

[![WBC trot](media/wbc_trot_1p5.png)](media/wbc_trot_1p5.mp4) [MPC with the whole-body QP, trot at 1.5 m/s, 4 s](media/wbc_trot_1p5.mp4)

The WBC against the static map, all on the same MPC (`advanced.wbc.rows`, 4 s trots, last 2 s):

| Quantity | static map | WBC | WBC, no roll loop | WBC, no trunk task |
|---|---|---|---|---|
| 0.5 m/s: speed, mean height | 0.4995 m/s, 0.2942 m | 0.5000 m/s, 0.2882 m | 0.5000 m/s, 0.2885 m | 0.5000 m/s, 0.2871 m |
| 0.5 m/s: roll / pitch peak-to-peak | 0.566° / 0.595° | 0.432° / 0.432° | 1.91° / 0.468° | 0.673° / 1.22° |
| 0.5 m/s: $f_z$ RMS mid-stance / whole stance | 10.3 / 13.2 N | 5.03 / 13.5 N | 4.97 / 13.4 N | 5.20 / 13.6 N |
| 0.5 m/s: one-step prediction RMS, roll / pitch (no-change predictor) | 0.213° / 0.223° (0.187° / 0.228°) | 0.076° / 0.143° (0.104° / 0.181°) | 0.169° / 0.149° (0.332° / 0.187°) | 0.123° / 0.316° (0.165° / 0.467°) |
| 1.0 m/s: speed, mean height | 0.946 m/s, 0.2810 m | 1.000 m/s, 0.2879 m | not run | not run |
| 1.0 m/s: roll / pitch peak-to-peak | 2.08° / 1.31° | 0.453° / 1.10° | not run | not run |
| 1.5 m/s: speed, mean height | 1.334 m/s, 0.2744 m | 1.505 m/s, 0.2891 m | 1.505 m/s, 0.2891 m | 1.471 m/s, 0.2719 m |
| 1.5 m/s: roll / pitch peak-to-peak | 3.20° / 1.41° | 0.695° / 3.18° | 1.87° / 2.99° | 1.84° / 1.90° |
| 1.5 m/s: $f_z$ RMS mid-stance / whole stance | 18.4 / 22.5 N | 11.5 / 15.5 N | 11.3 / 14.9 N | 11.2 / 14.2 N |
| force change from the MPC's, median / p95 over 30 states at 0.5 m/s | 0 | 7.4 / 10.8 N | not recorded | 0 |

What I read from it. The inverse dynamics alone (no trunk task) buys most of the force tracking (mid-stance RMS halves at
0.5 m/s, 18.4 to 11.2 N at 1.5 m/s) and most of the speed (1.334 to 1.471 m/s). The trunk task buys the rest of the speed,
the height and, at speed, roll. Without the roll loop it cost roll at 0.5 m/s (1.91°, 3.4 times the static map's) and it
still costs pitch at 1.5 m/s (3.18° against 1.41°); the roll loop is what turns the 0.5 m/s roll into 0.432° and the 1.5 m/s
roll into 0.695° (Failure analysis). The one-step prediction row is the most telling: with the static map at 0.5 m/s the SRB's prediction of roll
and pitch 40 ms ahead is no better than predicting no change at all (ratios 1.14 and 0.98); with the WBC it is better (0.74 and
0.79; 0.51 and 0.80 without the roll loop, the ratio rising towards 1 as the loop removes the roll there is to predict). The WBC makes the model the MPC plans with come true; whether the plan is then a good one is a separate question.

### Results of the trajectory optimisation

| Move time T | goal error at T | SCP iterations | CoM rise | peak $\ddot c_y$ | peak roll |
|---|---|---|---|---|---|
| 0.40 s | 0.00734 mm | 5 | 0.0020 mm | 2.39 m/s² | 0.0057° |
| 0.30 s | 0.0168 mm | 5 | 0.24 mm | 3.78 m/s² | 0.0097° |
| 0.25 s | 0.0374 mm | 5 | 5.7 mm | 6.12 m/s² | 0.044° |
| 0.22 s | 0.0917 mm | 5 | 13 mm | 9.96 m/s² | 0.11° |
| 0.20 s | 0.506 mm | 6 | 16 mm | 10.7 m/s² | 0.18° |
| 0.18 s | 1.99 mm | 6 | 16 mm | 11.0 m/s² | 0.51° |
| 0.16 s | 5.14 mm | 7 | 16 mm | 11.2 m/s² | 1.2° |
| 0.15 s | 7.54 mm | 9 | 16 mm | 11.2 m/s² | 1.9° |
| 0.14 s | 10.6 mm | 15 (cap, not converged) | 15 mm | 11.2 m/s² | 2.6° |

Bounds (`advanced.to_sweep.bounds`): $T_{level}$ = 0.208 s, $T_{impulse}$ = 0.147 s; tipping at the nominal pose
$d/h$ = 0.532, which would give 0.214 s for a level body if $d$ did not change.

The optimiser reaches the goal within 1 mm down to 0.20 s, below the level-body bound, and misses by
7.5 mm at 0.15 s and 10.6 mm at 0.14 s, consistent with the impulse bound of 0.147 s. Between the bounds the
plan does exactly what the derivation says it must: the CoM rises 16.4 mm while accelerating, so the feet press with
more than the body weight and friction allows more sideways force; then the normal force drops to zero for 30 ms (knots
5 to 7 of the plan) and the body is ballistic over still feet. Peak sideways acceleration is 10.7 m/s², almost twice the
level-body limit of 5.55 m/s². At 0.4 s nothing of this happens: the CoM sinks 2.4 mm and the peak acceleration
is 2.39 m/s².

What stops the optimiser between the impulse bound and 0.2 s is friction acting on a normal force that is itself capped. The
bound assumes the normal-force impulse can be concentrated at will; the plan cannot. Printing the forces of `optimise_shift(nom, 0.2)`: for the first 30 ms FR and RR
carry 150 N each and FL and RL nothing, so the body is at the tipping limit (all load on the outer feet) and each of those
feet sits at module 08's 150 N cap. The net normal force is then 300 N, twice the weight, which is why the peak upward
acceleration is 9.92 m/s², almost exactly $g$, at every move time from 0.2 s down. At 0.15 s the braking phase saturates the
other two feet in the same way. The cap was chosen in module 08 to keep the QP bounded (about four times the standing load),
not from the motors; a real limit would come from the knee torque, 45.4 N m, through the leg Jacobian.

Executed in MuJoCo (`advanced.shift_execution`): with the optimised plan as reference the MPC stays within 5 mm of the
goal from 0.388 s, against 0.496 s on the minimum-jerk reference. The CoM rises 10.3 mm (`mpc_to.dz_max_mm`) against the
plan's 16.4 mm (`to_sweep`, T = 0.2 s, `dz_mm`), 63% of the planned rise: the MPC follows the plan's direction but not its
full vertical pumping. Both runs come within a newton of lifting a foot: the minimum foot load during the move is 1.02 N
with the optimised plan and 0.61 N with minimum jerk (`fz_min_N`), and the foot centres move by up to 5.2 and 9.1 mm
(`foot_centre_move_mm`; rolling of the foot sphere and sliding are not separated in that number). At
$t$ = $T$ the CoM is at 51.1 mm (optimised) and 48.2 mm (minimum jerk) of 60. Both end 3.0 mm short
(Failure analysis). Module 09 with its clip removed reaches 39.2 mm after 1 s.

## Failure analysis

### The SRB is wrong about roll and pitch in a trot, and right about yaw

The model check (`fundamental.srb_trot`) separates three claims. Newton for the whole robot holds to
0.00146 m/s over 0.1 s (next section for the residual). The exact angular balance $\dot k = \sum (p_i - c)\times f_i + \tau_i$
closes to 0.76% of the measured change. The SRB's step from there, $k = I_w\omega$, is where it breaks: predicted
from the same exact $\Delta k$, the change of the base angular velocity is off by 118% (roll),
190% (pitch) and 14% (yaw) of its RMS. The reason is in the figure above: the RMS of
$k - I_w\omega$ is 0.106 N m s in pitch against a pitch $k$ of 0.0894 N m s. The swinging diagonal moves its two feet
forward together, below the CoM, and that is angular momentum about the pitch axis that the body does not have. Standing
(`fundamental.srb_stand`), with no leg swinging, Newton holds to 4.24e-6 m/s and $k - I_w\omega$ drops to
8.57e-4 N m s in pitch.

The size of the error follows from the mass split. The legs are 8.29 of the 15.21 kg (55%), and two of them swing at a
time; the WBC's worked example (Theory) puts a number on it from the other side: with the feet held by their tasks the trunk
turns 3.1 times faster in roll per newton than the locked SRB inertia says.

So the MPC plans with an angular model that is wrong by more than 100% in two axes, and the closed loop still holds roll
and pitch below 1° at 0.5 m/s. It works because the error is periodic and the plan is rebuilt every 20 ms from the
measured state: a model error becomes a disturbance the next solve sees. Two consequences to watch for: the horizon
prediction of roll and pitch should not be trusted beyond one step (do not use it, for instance, to decide whether a step
is safe), and the error grows with swing speed, which is one reason the roll rises with speed in the table above. The fix in
the literature is to plan with the centroidal model and the leg momentum, or to add a whole-body controller below the MPC
that maps the forces with the full dynamics (Kim et al., 2019). This chapter now does the second: with the WBC the one-step
roll and pitch prediction beats "no change" (ratios 0.74 and 0.79 at 0.5 m/s, against 1.14 and 0.98 with the static map).

### MuJoCo's step does not conserve the CoM momentum exactly

I first set the Newton check to 10⁻⁶ m/s, expecting $m\Delta\dot c = \Delta t\sum(f + m g)$ to hold to rounding. The prototype
gave 1.3 × 10⁻³ m/s over 0.1 s. Checks I made: the per-step residual has median 1.2 × 10⁻⁴ N s with no spikes at touchdown,
so no contact is missed; standing it is 4.24e-6 m/s; halving the physics step gives 7.77e-4 m/s, a ratio of
0.532. The error is first order in the step and appears only when the legs move. That fits MuJoCo's
semi-implicit Euler: it updates $M_k v_{k+1} = M_k v_k + \Delta t\,\tau$, which conserves momentum computed with the mass
matrix of the start of the step, while the CoM momentum at the end is $M_{k+1}v_{k+1}$; the difference is $(M_{k+1} - M_k)v_{k+1}$,
zero when the configuration does not change. The bookkeeping in `physics_row` was right; the criterion was changed before the
full run to 5 × 10⁻³ m/s plus the step-halving ratio.

### The touchdown force spike happens before the scheduled touchdown

In the `grf` figure MuJoCo's FR force spikes before the amber commanded force starts. I measured it on all ten FR
touchdowns between 2 and 6 s of the 0.5 m/s trot (`intermediate.touchdown`, control ticks of 4 ms, so times are quantised to
4 ms; all ten touchdowns gave the same numbers to 0.1%):

| | module 09 | MPC | MPC, touchdown aimed at +9 mm |
|---|---|---|---|
| first contact ($f_z$ > 1 N) relative to the scheduled touchdown | −24 ms | −28 ms | −16 ms |
| swing progress $s$ at contact | 0.88 | 0.86 | 0.92 |
| foot centre vertical speed just before contact | −1.91 m/s | −1.93 m/s | −1.79 m/s |
| Bezier reference vertical speed at that $s$ | −0.98 m/s | −1.06 m/s | −0.69 m/s |
| force peak, and its time relative to the schedule | 152 N, −16 ms | 140 N, −16 ms | 92 N, −8 ms |
| force commanded at the peak | 0 | 0 | 0 |
| mid-stance / whole-stance $f_z$ RMS | 3.65 / 8.8 N | 10.3 / 13.2 N | 9.8 / 17.6 N |

So the spike is a swing-phase event: the foot hits the floor 24 ms (module 09) and 28 ms (MPC) before the controller switches it to stance, while its
commanded stance force is still zero, and it hits it at about twice the speed of the curve it is following (1.91 against 0.98 m/s for module 09). The speed is the
cause; the early time is why nothing in the stance plan can respond. Module 09 aims the touchdown 10 mm into the floor
(`z_td` = −0.01 m), so the sphere (22 mm radius, resting centre at +9 mm) meets the ground at $s$ = 0.88, on the steep part
of the descent, and the underdamped swing PD ($\zeta$ = 0.43, module 09) is still catching up with the curve, so the foot
moves faster than the reference. A rough impact estimate (my inference): stopping the 0.536 kg vertical foot mass from
1.93 m/s in the 8 ms between contact and peak takes $0.536 \times 1.93 / 0.008$ = 129 N, close to the 140 N peak.

Changing one parameter, the aim to the resting height (+9 mm), moves contact to 16 ms early and cuts the peak to 92 N,
but the whole-stance force error rises from 13.2 to 17.6 N (module 09 measured the same trade in its touchdown sweep). Neither aim removes the cause. The fixes are a swing curve that reaches
the floor with a small, controlled speed slightly before the schedule, and a touchdown that is detected (foot force or
joint torque residual, module 11) instead of scheduled, so the leg switches to stance when it really lands. I did not
implement either. The WBC does not touch this either: it tracks the same curve and the same schedule.

The other force error is the MPC's own: its mid-stance RMS (10.3 N) is worse than module 09's (3.65 N) because its command
changes in 40 ms steps and holds a value MuJoCo cannot follow instantly. With the WBC the same staircase is tracked to
5.03 N, so most of that error was the static torque map, not the staircase.

### No integral action: the shift stops 3 mm short and the speed falls short above 0.8 m/s

Both MPC shifts end at 57.0 mm of 60 mm. The joint friction loss (0.2 N m per joint, module 07) needs a steady force,
and the MPC is a proportional controller in position (Theory): a steady force needs a steady error. With $k_p$ about
2069 N/m standing, the measured 3.0 mm corresponds to about 6.1 N. Module 09's $k_p$ is a quarter of that, so
its error is larger and it is still 21 mm short after 1 s. In the forward staircase both controllers fall short of
the command above 0.8 m/s, and in the first version of this chapter I gave module 09's reason: the reference is the clipped
target $p_d$, and a 5 cm clip times the position gain caps the force available against the swing-leg drag. The WBC
experiment refutes that for the MPC. With the same MPC, the same clip and the same gain, the WBC reaches 1.000 m/s at 1.0
and 1.505 m/s at 1.5 (`advanced.wbc.rows`), against 0.946 and 1.334 with the static map. What fell short was the force the
static map delivered, not the force the plan asked for: at 1.5 m/s the mid-stance force error is 18.4 N with the static
map and 11.5 N with the WBC. For the remaining 3 mm of the shift, an integral state in the MPC, or a disturbance estimate
added to the model, is the standard remedy.

### The MPC body sinks at speed: a cost trade, not a force limit

The comparison table shows it: the MPC's mean base height is 0.293 m at 0.6 m/s, 0.279 m at 1.0, 0.271 m at 1.5 and
0.282 m at ±0.3 m/s sideways, against a target of 0.2884 m. Module 09 holds 0.299 to 0.310 m on the same commands, so the
gap between the two reaches 39 mm at 1.5 m/s. Module 09 is itself 11 to 21 mm above its target, and so is the MPC at low
speed (+5.8 mm at 0.5 m/s): the swing feet land before the schedule (previous section) and carry load no plan contains.

How much load that is follows from Newton before any measurement. Picture the robot as a bag of mass $m$ that the ground
pushes on through the feet. Over a whole gait cycle it ends with the vertical velocity it started with, so on average the
ground must have pushed with exactly its weight. Integrating the vertical momentum balance of the whole robot from $t_1$ to
$t_1 + T$:
$$ m\,\dot v_z = \sum_i f_{z,i} - m g
   \quad\Rightarrow\quad
   \bar f_z \equiv \frac1T\int_{t_1}^{t_1+T} \sum_i f_{z,i}\,dt = m g + m\,\frac{v_z(t_1+T) - v_z(t_1)}{T}. $$
Units: N = kg × m/s². In a periodic gait, over whole cycles, the last term vanishes, so the mean ground force is
$mg$ = 149.17 N whatever the controller does. A controller decides where the body sits and when the force comes, not how
much arrives on average. The part the plan does not ask for therefore arrives unplanned, and its size is $mg$ minus the
commanded force. In 3 s trots, measured over the last 1.5 s (`intermediate.height.rows`), the commanded net $f_z$ is
130.6 N at 0.5 m/s and 130.1 N at 1.0 m/s, so 18.6 N and 19.1 N arrive unplanned.

The low-speed offset follows if the plan's height row acts as a spring. With the standing gain $k_z$ = 2296 N/m
(`fundamental.gains_stand`), the body settles where the spring asks for 18.6 N less than $mg$:
$\Delta z = 18.6 / 2296$ = 8.1 mm high at 0.5 m/s. Measured: +5.6 mm in that run, +5.8 mm in the 6 s comparison. The
estimate has the right size and is 45 % high, because the height row is not the only term that lowers the plan. At
0.5 m/s, zeroing the height error alone raises the planned step-0 force by 11.0 N (`intermediate.height.attribution['0.5']`),
which at the 5.6 mm mean error is 1960 N/m, close to $k_z$; the 2.1 cm forward lag accounts for another 7.7 N.

I first got this wrong, and the way I got it wrong is a trap worth knowing. The earlier version of this section said the
stance feet deliver 154 N on average at 1.0 m/s, 5 N more than $mg$, which the equation above forbids. The number came from
the control-tick log, and it had two biases:

- The log samples one physics step in two. Control runs every 4 ms and physics every 2 ms; the force read at a tick
  belongs to the step that ends on it, the second of the two steps under each held torque. Over three whole cycles
  (1.8 to 3.0 s) at 1.0 m/s those steps average 151.3 N and the other steps 147.1 N; all steps together give 149.20 N,
  $mg$ to 0.03 N (`fz_meas.cycles`). At 0.5 m/s: 151.0, 147.4 and 149.18 N. I did not find out why the two steps of one
  hold differ by 4 N; the pattern is locked to the torque update, which is all I can say.
- The window 1.5 to 3.0 s is 3.75 cycles, so $v_z$ does not return to its start value. The momentum term adds 3.2 N at
  1.0 m/s: every step averages 152.41 N over that window, and $mg + m\Delta v_z/T$ gives 152.37 N (`fz_meas.window`).

Both biases point the same way and add to the 5 N. The sanity check to copy: before reading anything into a mean contact
force, compare it with $mg + m\,\Delta v_z/T$ on the same window. If they disagree by more than a newton, the sampling is
wrong, not the physics. Every row of the height study passes it to 0.06 N.

The sag at speed is something else. I changed one thing at a time on 3 s trots at 1.0 m/s (`intermediate.height.rows`,
mean base height over the last 1.5 s, target 0.2884 m):

| Change | mean height | speed |
|---|---|---|
| none | 0.2806 m | 0.949 m/s |
| torque rows off | 0.2858 m | 0.939 m/s |
| friction pyramid μ = 1.5 instead of 0.566 | 0.2809 m | 0.950 m/s |
| $f_z$ cap 400 N instead of 150 N | 0.2761 m | 0.954 m/s |
| height weight $Q_z$ × 10 | 0.2890 m | 0.945 m/s |
| none, 1.5 m/s / $Q_z$ × 10, 1.5 m/s | 0.2745 / 0.2869 m | 1.331 / 1.316 m/s |
| none, 0.3 m/s sideways / $Q_z$ × 10 | 0.2818 / 0.2880 m | 0.285 / 0.289 m/s |

Friction and the force cap are not it (the cap, if anything, lowers the body by 4.5 mm). Turning the torque rows off removes 5.2 of the 7.8 mm at 1.0 m/s, two thirds, and costs 0.010 m/s of speed; the torque rows are a real part of the sag now, the cost weights the rest. Ten times the height weight puts the
body on its target at every command at no cost in speed (0.945 against 0.949 m/s). So the sag is a trade inside the cost. To find what it trades
against, I re-solved every third QP of the 1.0 m/s run with one group of state errors set to zero (against the reference
at the solve time) and took the change of the planned step-0 net $f_z$ as that group's contribution
(`intermediate.height.attribution['1.0']`): the forward position lag of 5.0 cm (the anti-windup clip) lowers the planned
vertical force by 41 N, the height error raises it by 12 N and the sideways error by 15 N. At 0.5 m/s the forward lag is
2.1 cm and contributes −7.7 N.

These are sensitivities at the recorded state, not shares of the deficit, and they do not add up. At 1.0 m/s the seven
groups sum to −13.4 N, the planned force is 24.6 N below $mg$ (124.6 against 149.2 N), and zeroing every group at once
raises it by only 9.5 N, to 133.5 N (`contribution_N.all`). Two things make the planned force nonlinear in the errors.
The step-0 lever arms are taken from $x_0$ itself (`MPCProblem.build`: the CoM of step 0 is $x_0$, later steps use the
reference), so zeroing a position error also moves the CoM relative to the feet and changes the matrices of the QP, not
only its gradient. And the torque rows and the friction pyramid can bind: in a check I ran while writing this section (not
in `results.json`), removing the torque rows from the recorded 1.0 m/s problems raised the mean step-0 force from 123.9 to
128.5 N.

The sideways contribution needs one more sentence, because the mean sideways error is only −0.74 mm. The contribution is
averaged per solve, and the sway is not small per solve. With the FR-RL diagonal in stance the body sits 7.0 mm to one
side and with FL-RR 8.2 mm to the other (`y_by_diagonal`), and both give about +15 N (14.2 and 15.3 N). Flipping the sign
of the sideways error in each problem flips its contribution (+15.2 to −14.9 N in the same check as above), so per solve
the effect is linear in the error; what makes the mean nonzero is that the error and the sign of its effect on $f_z$ both
change with the diagonal, so their product does not average out. A mean error near zero says nothing about a quantity
that changes sign twice a cycle.

The joint test says more than the single groups. With every error zero, so the robot exactly on its reference, the plan's
step-0 force is 145.3 N at 0.5 m/s and 133.5 N at 1.0 m/s, while the mean over its ten steps is 148.3 and 147.4 N
(`zero_error_step0_fz_N`, `zero_error_horizon_mean_fz_N`). At speed the plan puts 14 N less vertical force into the step
it executes than into the steps after it. It re-solves 20 ms later and defers again; a receding horizon never executes the
later steps, so the deferral becomes a steady deficit, and the body sinks until the height error pays for it (+11.7 N at
7.8 mm low). Ten times $Q_z$ raises the zero-error step-0 force to 141.3 N (same check), which is why it removes the sag.
What makes the plan defer at speed I did not isolate. The candidate I would test first is geometry: at 1.0 m/s the
reference CoM runs 5.0 cm ahead of the body that placed the feet, so on the reference the stance diagonal lies behind the
CoM, every newton of $f_z$ on it pitches the trunk forward, and a smaller force now with more after the next touchdown
is cheaper in pitch cost. The WBC also removes the sag (0.2891 m at 1.5 m/s) while keeping $Q_z$; my reading, not
measured, is that with forces delivered as planned the forward lag shrinks, and with it the deferral. Raising $Q_z$ is the
one-line fix for the static map; I left the weights as frozen for the comparison.

### The WBC rolled 1.9° at 0.5 m/s: a trunk target without stiffness

What was wrong. With the WBC the roll peak-to-peak at 0.5 m/s was 1.91°, 3.2 times the static map's 0.597°
(`wbc_roll_ptp_ratio_0.5` = 3.21 against <= 1.00 in the first full run; rerun with module 09's stance foot damper and rising swing start, the WBC without the loop gives 1.91° against the static map's 0.567°, 3.4 times). The roll is a smooth sway once per gait cycle, from −0.5° to +1.3°
(logged every 20 ms in a prototype), not a touchdown spike.

My first reading was wrong, and the measurement behind it measured the wrong thing. I read "the plan's one-step roll
prediction varies by 1.91° (`planned_roll_ptp_deg`)" as "the sway is in the plan". That prediction is the first state of the
horizon, the measured state advanced by 40 ms, so it repeats the measured roll whatever the plan does: with the WBC it
read 1.912° against 1.913° measured, with the static map 0.703° against 0.597°. It cannot tell a plan that asks for a sway
from a trunk that sways. The same reading led to the remedy "raise the roll weight of the MPC". I tried it: $Q_\phi$ × 5,
20 and 50 gave 1.78°, 1.70° and 1.65° (prototype runs, not in `results.json`). A fifty times stiffer cost buys 14%, so the
sway is not the MPC choosing to roll. The weight of the trunk task makes no difference either ($w_\omega$ = 10, 100, 1000
gave 1.92°, 1.91°, 1.91°): the task is already met to 0.16 rad/s² (`trunk_wdot_residual_max_radps2`).

What the trunk task is. It asks for the angular *acceleration* the SRB would have, computed from the plan's forces. It says
nothing about the angle: a trunk that has rolled 1° gets the same target as one that has not. Angle stiffness has to come
from somewhere, and the only source is the MPC, which sees the attitude every 20 ms and then holds its forces while the
legs and the trunk move. A body with stiffness $K$ (rad/s² per rad) pushed by a gait-periodic disturbance of fixed size
sways by an amplitude $\propto 1/K$. Adding an attitude loop at the 4 ms control rate adds $K_p$ to the MPC's stiffness $K_0$,
so the prediction is

$$ \mathrm{ptp}(K_p) = \frac{c}{K_0 + K_p}. $$

Fix the two unknowns from the no-loop and the $K_p$ = 2500 runs: $K_0 = 2500 \cdot 0.432/(1.907 - 0.432) = 733$ rad/s²
per rad (natural frequency $\sqrt{733}$ = 27 rad/s = 4.3 Hz) and $c = 1.907 \cdot 733 = 1398$°rad/s²/rad. Then the three
other gains of the sweep are predictions (`advanced.wbc.roll_loop_sweep`, $K_d = 2\sqrt{K_p}$):

| $K_p$ (rad/s² per rad) | 0 | 400 | 1000 | 2500 | 6000 |
|---|---|---|---|---|---|
| predicted roll peak-to-peak | 1.907° | 1.23° | 0.81° | 0.432° | 0.21° |
| measured | 1.907° | 1.195° | 0.825° | 0.432° | 0.200° |

The two free points are fitted, the three others agree to within 5% (3.3, 2.2 and 3.7%). Pitch peak-to-peak stays at 0.432 to 0.445° and the
speed and height do not move across the sweep. (My inference: where the disturbance comes from I did not isolate; in a
prototype the WBC changed the net horizontal force by ±13 N and the trunk moment by up to ±4.9 N m about pitch and ±0.8 N m about roll
relative to the MPC's forces, the size of the 7.9 N median force change in `closure`.)

The fix. `WBCLocomotion` adds $-K_p\phi - K_d\omega_x$ (rotated to the base frame) to the trunk target, roll only, with
$K_p$ = 2500 and $K_d$ = 100 (Theory, "Whole-body control below the MPC"). I took 2500 because it brings the roll under the
static map's with margin (ratio 0.76) while the one-step prediction ratios stay below 1 (0.74 and 0.79): the loop removes
the roll there is to predict, so the ratio against "no change" rises with the gain. I did not measure the ratios at 6000;
the all-axes version at 2500 gave 1.00 in pitch (prototype). Pitch was never the
problem at 0.5 m/s (0.47° with the task, 1.22° without), so it has no loop by default; at 1.5 m/s a pitch loop of the same gain
cut the pitch from 3.4° to 0.9° and let the body sag to 0.2786 m, 9.8 mm under the target (prototype), so the 3.18° pitch
at 1.5 m/s stays.

| WBC, 4 s trots, last 2 s | roll peak-to-peak before → after | static map | pitch before → after | height error before → after |
|---|---|---|---|---|
| 0.5 m/s | 1.907° → 0.432° | 0.566° | 0.468° → 0.432° | 0.0002 m → 0.0002 m |
| 1.0 m/s | 1.682° → 0.453° | 2.079° | 1.157° → 1.097° | 0.0004 m → 0.0005 m |
| 1.5 m/s | 1.873° → 0.695° | 3.199° | 2.995° → 3.178° | 0.0007 m → 0.0007 m |

The criterion is now 0.763 (0.432/0.567); the speeds (1.000 and 1.505 m/s at 1.0 and 1.5 m/s) and the force tracking are as before. The
threshold is unchanged. The 1.0 m/s "before" values are from the prototype; the 1.0 m/s no-loop run is not in `validate.py`.

### The yaw-rate error at −0.5 rad/s is a transient of the staircase

The sweep shows a yaw-rate error of 0.032 rad/s at −0.5 rad/s and 0.0005 rad/s at +0.5 rad/s for the MPC. Run alone from a
standstill, the two are symmetric: −0.503 and +0.496 rad/s (`intermediate.yaw_isolated`). In module 09's staircase the
−0.5 rad/s level comes straight after +1.5 rad/s, a reversal of 2 rad/s. After the switch the MPC's yaw rate is 1.65 rad/s at
2.6 s, −0.20 at 3.5 s, overshoots to −0.67 at 4.0 s and is −0.47 rad/s at 4.5 and 4.9 s, all inside the
measurement window (3.5 to 5.0 s); module
09 reverses faster (−0.34 rad/s at 3.5 s) and averages −0.500 over the window. The yaw angle error built up during the
reversal is still being paid back in the window. The asymmetry is the order of the staircase, not the direction.

### Larger sideways excursion after a push

From 18 N s on the MPC travels further sideways than module 09 (0.209 against 0.166 m at 18 N s). The cost
weighs 1° of roll like 8.2 mm of position ($\sqrt{Q_\phi/Q_y}$), and a push excites both; the MPC chooses to keep the
body level and let it drift. Whether that is right depends on the surroundings: next to a wall the drift is the failure.
Raising $Q_y$ reduces the drift and raises roll (the tuning table shows the same trade in the sideways trot).

### The push limit moved with module 09's touchdown work

What was wrong. `test_pushes` asserts that the MPC survives a 38 N s sideways push where module 09 falls at 30 N s. With module
09's new swing start (the foot leaves the floor already rising, `a_lo` = 0.02) and stance foot damper (`d_st` = 90 N s/m) the MPC fell at 38 N s
(and at 37 N s): a peak tilt of 180° in the 4 s run, against 33° with the fix. The survival of every level from 10 to 34 N s and the criterion
`push_max_survived_ratio` (42 N s over 26 N s) did not change, which is why the sweep alone did not show it.

My first suspect was the damper, because the module 09 change was the damper. It was the wrong suspect, and the way to see it is to read where the
stance torque comes from. `MPCLocomotion` computes $\tau = g - J^\top f_{\mathrm{MPC}}$ for the stance legs and discards module 09's
stance torque, so the damper that module 09 adds to its own stance force never reaches the MPC. I then added the same damper on top of the plan
($f \leftarrow f + D_{st} v_{foot}$), as module 09 does. That did stop the fall at 37 and 38 N s, but it raised
the roll peak-to-peak of the 0.6 m/s trot from 0.69° to 1.45° (`intermediate.pushes.gain_scan.damper_roll_ptp`) and the 34 N s peak tilt from 31.0° to 36.1°. A damper that makes the
MPC's best result, its attitude, twice as bad is not a fix, so `MPCLocomotion` takes `d_st` = 0 by default.

The scan below (`intermediate.pushes.gain_scan`; each cell is the peak tilt after the push, "fell" is tilt over 60°, base under 0.15 m or a solver
exception) shows the actual edge. Without the damper and with module 09's foothold gain the MPC falls at 37 and 38 N s, survives 42 N s
and falls at 46 N s: the fall is not monotone in the impulse, which is the signature of a boundary that small changes in the swing timing move
back and forth. I checked that by setting `a_lo` = 0 in a scratch run (not in `results.json`): with the full gain the fall moves to 37 N s alone
(178° tilt at 37, 37° at 38 N s); with the gain of 0.8 it survives every level up to 42 N s with either `a_lo`.

| Variant (MPC, 0.5 m/s trot, push at 1.5 s) | 30 N s | 34 N s | 37 N s | 38 N s | 42 N s | 46 N s |
|---|---|---|---|---|---|---|
| full gain, no damper | 26.4° | 31.0° | fell (64°) | fell (180°) | 44.9° | fell (180°) |
| full gain, damper 90 | 26.1° | 36.1° | 36.0° | 37.2° | 41.9° | fell (171°) |
| gain x 0.9 | 25.4° | 29.9° | 33.2° | 50.2° | 43.0° | fell (180°) |
| gain x 0.8 (chosen) | 24.1° | 29.3° | 35.3° | 33.2° | 38.9° | fell (180°) |
| gain x 0.7 | 22.0° | 28.1° | 39.1° | fell (59°) | 44.2° | fell (169°) |
| gain x 0.6 | 19.6° | 25.0° | 32.7° | fell (64°) | 51.5° | fell (166°) |

The mechanism, by one measurement and one derivation. Module 09 places the swing foot at $p_{hip}(t_{td}) + k\,(v - v_d)$ with
$k = \sqrt{h/g}$ = 0.171 s, the capture-point gain of a point mass on a stiff leg, and $p_{hip}(t_{td})$ already includes the body's
predicted travel. That gain assumes that nothing else brakes the body before the foot lands. The MPC does: its plan decelerates the body
during the swing (my inference, from the plan's forces; I did not isolate it), so the full capture step is too long and the next stance
overshoots. At 37 N s the first touchdowns after the push, in `overshoot_37`:

| 37 N s push, 4 s run | full gain | gain × 0.8 |
|---|---|---|
| FL and FR feet at 1.80 s, y offset from the CoM | 0.122 and 0.289 m | 0.085 and 0.248 m |
| sideways speed at that touchdown | 1.29 m/s | 1.61 m/s |
| next diagonal at 2.00 s, first foot y offset | 0.352 m | 0.104 m |
| sideways speed at 2.20 s | -0.98 m/s | 0.94 m/s |
| peak roll, and when | 63.0° at 2.29 s | -35.1° at 1.99 s |

Worked check: at 1.80 s the sideways speed is about 1.3 m/s, so the feedback term is $k v$ = 0.171 × 1.29 = 0.22 m at gain 1 and 0.176 m at
gain 0.8, 0.044 m shorter; the two feet of the table are 0.037 m and 0.041 m closer to the CoM. Then the body's sideways speed reverses to
-0.98 m/s at 2.2 s at the full gain, an overshoot to the other side, and rolls to 63° at 2.29 s; with 0.8 it
stays on the same side (0.94 m/s) and rolls to 35°. The hypothesis "the full gain overshoots" could have been refuted by the
speed not reversing at the full gain; it reversed.

What I would watch for. The window is narrow on one side: at 38 N s gains of 0.8 and 0.9 survive and 0.7 and 0.6 fall (my inference, not measured: the touchdown comes too
short), while at 37 N s every gain below 1 survives. So 0.8 is the lower edge of a working range 0.8 to 0.9 at this level, not a
tuned optimum, and a foothold gain that depends on the size of the disturbance is the cleaner fix; I did not build it. The limit of 42 and the fall at
46 N s are the same at every gain scanned. `MPCLocomotion` applies `k_scale` = 0.8 only when the caller did not pass `k_raibert`. The
acceptance test adds a 37 N s run next to the 38 N s one, since the full gain failed there first.

### The horizon of one step pitches

With $N$ = 1 the trot at 0.6 m/s runs, but with 7.59° pitch peak-to-peak (against 0.871° at $N$ = 10) and
13.6 mm of height oscillation, and only 0.547 m/s. It also rides high: mean base height 0.327 m against the 0.288 m target
and 0.293 m at $N$ = 10 (`advanced.horizon.rows`, `z_mean`). My reading, not tested: a 40 ms horizon sees almost no
position consequence of a force ($\Delta t^2/2m$ = 5.3 × 10⁻⁵ m per N), so the height weight barely acts and the
unplanned touchdown load (about 19 N on average at $N$ = 10: $mg$ minus the commanded net $f_z$ in the height study)
lifts the body without much position feedback. A one-step MPC sees 40 ms ahead, which is less than the time
to correct a pitch rate with the two feet it has, and the cost of the attitude error inside the step is small next to the
position terms. Two steps remove the pitching (0.680°). Euler discretisation at $N$ = 10 changes roll from
0.686° to 0.843° and speed from 0.5994 to 0.5995 m/s: the dropped term matters for the model (0.81 mm per step at the
15.4 N module 09 commands, Theory) but the closed loop re-solves before it accumulates.

### The trajectory-optimisation plan is not exactly the nonlinear SRB

Integrated through the full SRB with the plan's forces, the CoM path agrees to 3.89e-16 m (the linear part is exact) and roll
differs by up to 2.26°. The plan freezes each lever arm at the start of its 10 ms step while the CoM moves sideways at up to
0.43 m/s (4.3 mm per step); halving the step halved the defect in my prototype (2.26° to 1.14°). It is a modelling error of the transcription,
not a solver error, and the MPC that tracks the plan absorbs it.

### Solver failures I hit and fixed

- ADMM with $\rho$ fixed at 0.1 took 140 iterations and three factorisations on a trot QP; the scaled start fixed it
  (Theory).
- `np.linalg.solve` on the triangular Cholesky factors (a general LU each time) took 20 ms on the first trot QP; a cached
  explicit inverse took 7.9 ms on the same QP, and 1 to 3 ms once $\rho$ was scaled. For
  $n \le 720$ the inverse is fine; above that a sparse factorisation is the upgrade (comment in `qp_admm`).
- Polishing first required a non-singular KKT matrix, and failed whenever a foot had zero force (five active rows on three
  unknowns). Then it compared objectives with the ADMM iterate and rejected 10% of the trot solves, because the iterate is
  about 10⁻³ N infeasible and so can undercut the optimum. Now: least squares on the KKT system, add violated rows, accept
  if feasible and the multipliers are non-negative (13 of 103 solves had been rejected in a 2 s check). Recorded QPs: ADMM equals the active set to
  2.97e-9 N, and 99.7% of the trot solves are polished.
- `MPCLocomotion` inherits module 09's call, which still solves module 08's QP and threw "no feasible start" when the robot
  was falling at 35 N s; that exception ended runs in which the MPC itself was fine. Module 09's torque rows are now off inside
  the MPC controller.
- A bug in my own experiment: the reference override received MuJoCo's absolute time while the plan was indexed from the
  gait start, so the shift ran 0.5 s early, before the measurement window, and the first execution showed no motion at all.

### Solve time under load

In the full staircase the solve time is higher than in the 0.5 m/s trot: median 1.28 ms, p95 4.13 ms,
max 7.57 ms, with 95.9% polished; the fast levels need more ADMM iterations (p95 255). All
of it fits the 20 ms MPC period, but the maximum is more than two control ticks. On a robot the plan would run in its own thread and
the controller would keep applying the last plan; here the simulation waits, so a slow solve costs wall time, not
stability. In the first full run, at a load average of 17, the same staircase gave a p95 of 13.2 ms and a maximum of 28 ms.
Timings depend on the machine's load (2.4 at the start of the run); the ratios between solvers in one process are the
numbers to compare. The WBC adds its own cost every tick: a 4.5 s simulated trot at 0.5 m/s took 6.0 s of wall time with
the WBC against 3.4 s with the static map in the same process (`advanced.wbc.rows`, `wall_s`), about 2.3 ms per 4 ms
control tick, most of it the Python CRBA, RNEA and four foot Jacobians of module 05. That is affordable here and would be
the first thing to move to compiled code on a robot.

### What this leaves for the rest of the robot

The MPC reads the true state from the simulator. Module 11's estimator replaces it, and the MPC's attitude gain is the first
thing an estimate's noise and delay will hit: roll is controlled to below 1° here with a perfect state. The horizon gives a
place to put what perception knows: footholds from an elevation map instead of the Raibert rule, a terrain normal in the
friction rows. The open problems are the ones the failure analysis names: the SRB's angular model with swinging legs (the WBC makes the
trunk follow it, which exposes the sway the plan asks for), no integral action against unmodelled forces, and touchdown,
which is scheduled while the foot lands 24 ms earlier at 2 m/s. The whole-body layer here is the minimal one: one task per
foot, one on the trunk's rotation, no torque limits and no priorities. A hardware version adds the torque rows, a
contact-state estimate in place of the schedule, and the motors' torque bandwidth, which the simulation treats as
infinite.

## References

- J. Di Carlo, P. M. Wensing, B. Katz, G. Bledt, S. Kim, "Dynamic Locomotion in the MIT Cheetah 3 Through Convex
  Model-Predictive Control", IROS 2018, doi:10.1109/IROS.2018.8594448: the SRB model, its linearisation about the
  commanded yaw, the condensed QP with the friction pyramid. The repository's research notes record from it horizons up to
  0.5 s solved in under 1 ms at 20 to 30 Hz (`research/papers.md`); I did not use its weights.
- D. Kim, J. Di Carlo, B. Katz, G. Bledt, S. Kim, "Highly Dynamic Quadruped Locomotion via Whole-Body Impulse Control and
  Model Predictive Control", arXiv:1909.06586, 2019: the MPC plus whole-body controller split. Its whole-body impulse
  controller also keeps the reaction forces near the MPC's and relaxes the floating-base acceleration in a small QP, the
  structure of `wbc_solve`; it orders the tasks by null-space projection, which this module leaves out.
- R. Featherstone, Rigid Body Dynamics Algorithms, Springer 2008: CRBA (table 6.2) and RNEA (table 5.1), used through
  module 05 for $M$ and $h$ in the WBC.
- B. Stellato, G. Banjac, P. Goulart, A. Bemporad, S. Boyd, "OSQP: an operator splitting solver for quadratic programs",
  Mathematical Programming Computation 12, 2020: the splitting, step-size adaptation and polishing used in `qp_admm`.
- S. Boyd, N. Parikh, E. Chu, B. Peleato, J. Eckstein, "Distributed Optimization and Statistical Learning via the
  Alternating Direction Method of Multipliers", Foundations and Trends in Machine Learning 3(1), 2011: ADMM, relaxation.
- J. Nocedal, S. J. Wright, Numerical Optimization, 2nd ed., Springer 2006: KKT conditions (ch. 12), the active-set method
  (algorithm 16.3, module 08's solver used here as the reference).
- D. E. Orin, A. Goswami, S.-H. Lee, "Centroidal dynamics of a humanoid robot", Autonomous Robots 35, 2013: centroidal
  momentum and $\dot k = \sum (p_i - c) \times f_i$.
- P. M. Wensing, M. Posa, Y. Hu, A. Escande, N. Mansard, A. Del Prete, "Optimization-Based Control for Dynamic Legged Robots",
  IEEE T-RO 2024, doi:10.1109/TRO.2023.3324580: survey; the place to read what comes after the SRB.
