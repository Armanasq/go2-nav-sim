# Module 05 · Dynamics

## Objective

Compute the joint torques that produce a given motion of the Go2 (inverse dynamics), its joint-space mass matrix, and the
motion that given torques produce (forward dynamics), written from first principles with spatial vector algebra and checked
against Pinocchio and MuJoCo. The fundamental level does this for one leg with the base welded, and derives the thigh-calf
chain by Lagrange's equations as an independent check. The intermediate level extends the same three algorithms (RNEA, CRBA,
ABA) to the floating-base robot with 18 degrees of freedom, uses RNEA for computed-torque control and integrates a free-flying
robot with its own ABA. The advanced level adds rigid point contacts: the robot standing and squatting on four feet is solved
as a KKT system, and the contact forces are compared with MuJoCo's. Afterwards the reader can write the equations of motion
of a legged robot in any of the three forms (Newton-Euler recursion, Lagrangian, constrained KKT), knows which conventions
differ between MuJoCo and Pinocchio, and knows which parts of MuJoCo's contact model a rigid point-contact model leaves out.

## Prerequisites

[Module 04](../m04_kinematics/README.md) (leg geometry, Jacobians, statics $\tau = J^\top f$) and
[module 00](../m00_math/README.md) (rotations, skew matrices). [Module 03](../m03_simulation/README.md) covers MuJoCo's
integrators and soft contacts, which explain two of the failures below. Newton-Euler equations of a rigid body, Lagrange's
equations, and the KKT conditions of an equality-constrained quadratic program. Python with NumPy; MuJoCo, Pinocchio and SciPy
only for checking.

In the tutorial, [chapter 1, task 3.2](../../docs/01-legged-robot-foundations.md#32-compare-champ-with-other-controllers)
places the controllers that use these equations (MPC with a whole-body controller on the full model) next to CHAMP, which
drives the Gazebo robot from inverse kinematics and joint PID without any model of the robot's dynamics.

## Theory

### Spatial vectors

Velocities and forces are 6-vectors in body coordinates, in Featherstone's order: a motion vector is
$\hat v = [\omega;\, v]$ (angular velocity, velocity of the point at the frame origin), a force vector is
$\hat f = [n;\, f]$ (moment about the origin, force). For a frame $B$ whose origin sits at $p$ and whose axes are the columns
of $R$, both in frame $A$, motion vectors transform with

$$ {}^B X_A = \begin{bmatrix} R^\top & 0 \\ -R^\top [p]_\times & R^\top \end{bmatrix}, \qquad
{}^B \hat f = {}^A X_B^{\top}\, {}^A \hat f ,$$

where $[p]_\times$ is the skew matrix of $p$. The two cross products are

$$ \hat v \times = \begin{bmatrix} [\omega]_\times & 0 \\ [v]_\times & [\omega]_\times \end{bmatrix}, \qquad
\hat v \times^* = -(\hat v \times)^\top .$$

A body with mass $m$, centre of mass $c$ and rotational inertia $\bar I_c$ about the centre of mass (both in body coordinates)
has the spatial inertia

$$ I = \begin{bmatrix} \bar I_c + m [c]_\times [c]_\times^\top & m [c]_\times \\ m [c]_\times^\top & m\, \mathbf 1 \end{bmatrix} .$$

The MJCF gives $\bar I_c$ as principal moments and a quaternion for the principal axes: $\bar I_c = R_i \operatorname{diag}(I_1, I_2, I_3) R_i^\top$.

### The tree

The Go2 has 13 bodies: the base and, per leg, hip, thigh and calf. Body $i$ has a parent $\lambda(i)$, a fixed offset
$(R_i, p_i)$ in the parent (`body_quat`, `body_pos`), and one joint at its origin. A hinge about the unit axis $a_i$ has the
motion subspace $S_i = [a_i;\, 0]$ and adds the rotation $\mathrm{Rot}(a_i, q_i)$ after the offset, so

$$ {}^iX_{\lambda(i)} = X\!\left(R_i\, \mathrm{Rot}(a_i, q_i),\ p_i\right) .$$

The floating base is a 6-dof joint from the world. Its velocity coordinates are those of Pinocchio's free flyer,
$\nu_b = [v_b;\, \omega_b]$, both in the base frame, so $S_\text{base} = \begin{bmatrix} 0 & \mathbf 1 \\ \mathbf 1 & 0\end{bmatrix}$
only reorders them, and ${}^bX_0 = X(R, p)$ comes from the base pose. Both subspaces are constant in body coordinates, which
keeps the recursions below the same for the base and the legs. The generalised velocity is
$\nu = [v_b;\, \omega_b;\, \dot q] \in \mathbb R^{18}$. The derivative of body-coordinate velocity components is the spatial
acceleration in body coordinates ($\tfrac{d}{dt}{}^B\hat v = {}^B\hat a$, because $\dot X = -(\hat v\times) X$ and
$\hat v \times \hat v = 0$), so $\dot\nu$ is what the algorithms take as the base acceleration.

MuJoCo's `qvel` differs in one block: its linear base velocity is in the world frame. With $T = \operatorname{diag}(R, \mathbf 1, \mathbf 1)$,

$$ \dot q_\text{mj} = T \nu,\qquad \tau_\text{mj} = T^{-\top} \tau,\qquad M_\text{mj} = T^{-\top} M\, T^{-1},\qquad
\ddot q_\text{mj, lin} = R\,(\dot v_b + \omega_b \times v_b) .$$

The force and mass-matrix maps follow from power and kinetic energy being the same in both coordinates. The last term is why
$\dot J \nu$ from this code and MuJoCo's `mj_jacDot` times `qvel` differ by $R(\omega_b \times v_b)$ for any point on the robot.
Pinocchio takes the quaternion as $(x, y, z, w)$, MuJoCo as $(w, x, y, z)$.

### Inverse dynamics: recursive Newton-Euler (RNEA)

Gravity enters as a fictitious upward acceleration of the world, $\hat a_0 = [0;\, -g]$. A forward pass gives the velocity
and acceleration of every body, and the force it needs:

$$ \hat v_i = {}^iX_{\lambda(i)} \hat v_{\lambda(i)} + S_i \dot q_i ,\qquad
\hat a_i = {}^iX_{\lambda(i)} \hat a_{\lambda(i)} + S_i \ddot q_i + \hat v_i \times S_i \dot q_i ,\qquad
\hat f_i = I_i \hat a_i + \hat v_i \times^* I_i \hat v_i .$$

A backward pass sums the forces toward the root and projects them on the joint axes:

$$ \tau_i = S_i^\top \hat f_i + b_i \ddot q_i ,\qquad \hat f_{\lambda(i)} \mathrel{+}= {}^iX_{\lambda(i)}^\top \hat f_i ,$$

with $b_i$ the rotor inertia (`armature` = 0.01 kg m² on every Go2 joint). The result is
$\tau = M(q)\ddot q + C(q, \dot q)\dot q + g(q)$; the bias $h = C\dot q + g$ is the same call with $\ddot q = 0$, and $g$ the
call with $\dot q = \ddot q = 0$. For the floating base the first six entries of $\tau$ are the wrench the base would need,
in base coordinates: zero for a motion the robot can make without external forces.

### Mass matrix: composite rigid bodies (CRBA)

Let $I^c_i$ be the inertia of body $i$ and everything below it, rigidly locked:
$I^c_{\lambda(i)} \mathrel{+}= {}^iX_{\lambda(i)}^\top I^c_i\, {}^iX_{\lambda(i)}$, summed from the leaves. Column $i$ of $M$
is the generalised force that a unit acceleration of joint $i$ needs from the robot at rest without gravity, which is the
force $F = I^c_i S_i$ carried up the chain:

$$ M_{ii} = S_i^\top I^c_i S_i + b_i ,\qquad M_{ji} = M_{ij}^\top = S_j^\top F ,\quad F \leftarrow {}^kX_{\lambda(k)}^\top F
\ \text{ for } k = i, \lambda(i), \dots \text{ up to } j .$$

Entries between joints on different legs are zero because no body of another leg lies in the subtree of joint $i$. The
force $F = I^c_i S_i$ is carried up only through the ancestors of joint $i$ (its own leg and the base), so it is never
projected onto the $S_j$ of another leg. The figure below shows this block structure.

### Forward dynamics: two ways

With $M$ and $h$, $\ddot q = M^{-1}(\tau - h)$ by a Cholesky factorisation ($M$ is symmetric positive definite). The
articulated-body algorithm (ABA) gets the same answer in $O(n)$ without forming $M$. With $c_i = \hat v_i \times S_i \dot q_i$,
$I^A_i = I_i$ and $p^A_i = \hat v_i \times^* I_i \hat v_i$ initially, a backward pass computes

$$ U_i = I^A_i S_i,\quad D_i = S_i^\top U_i + b_i,\quad u_i = \tau_i - S_i^\top p^A_i ,$$
$$ I^a = I^A_i - U_i D_i^{-1} U_i^\top ,\quad p^a = p^A_i + I^a c_i + U_i D_i^{-1} u_i ,\quad
I^A_{\lambda(i)} \mathrel{+}= {}^iX_{\lambda(i)}^\top I^a\, {}^iX_{\lambda(i)} ,\quad p^A_{\lambda(i)} \mathrel{+}= {}^iX_{\lambda(i)}^\top p^a ,$$

and a forward pass

$$ \hat a'_i = {}^iX_{\lambda(i)} \hat a_{\lambda(i)} + c_i ,\qquad \ddot q_i = D_i^{-1}(u_i - U_i^\top \hat a'_i) ,\qquad
\hat a_i = \hat a'_i + S_i \ddot q_i .$$

For the base, $D$ is the 6×6 articulated inertia of the whole robot seen from the base.

### Lagrangian of the thigh-calf chain

With the hip abduction held at zero, the thigh and calf of one leg move in the sagittal $x$-$z$ plane of the thigh joint,
both rotating about $+y$. Let $\theta_1$ be the thigh angle, $\theta_2$ the knee angle, $l_1$ the thigh length, $m_k$ the link
masses, $c_k = (c_{kx}, c_{kz})$ the centres of mass in each link's own frame and $I_k$ the $yy$ entry of $\bar I_c$ of link
$k$. A rotation about $+y$ acts on $(x, z)$ as

$$ R(\theta) = \begin{bmatrix} \cos\theta & \sin\theta \\ -\sin\theta & \cos\theta \end{bmatrix},\qquad
\tfrac{d}{d\theta}R(\theta)\,u = R(\theta)\,Ju,\quad J(x, z) = (z, -x) .$$

The centres of mass are $p_1 = R(\theta_1) c_1$ and $p_2 = R(\theta_1)(0, -l_1) + R(\theta_1 + \theta_2) c_2$, so

$$ \dot p_1 = \dot\theta_1 R(\theta_1) J c_1 ,\qquad
\dot p_2 = \dot\theta_1 R(\theta_1) J (0, -l_1) + (\dot\theta_1 + \dot\theta_2) R(\theta_1 + \theta_2) J c_2 .$$

$J$ preserves length, so $|\dot p_1|^2 = \dot\theta_1^2 |c_1|^2$. The cross term of $|\dot p_2|^2$ is
$2\dot\theta_1(\dot\theta_1 + \dot\theta_2)\,k(\theta_2)$ with

$$ k(\theta_2) = \langle J(0, -l_1),\ R(\theta_2) J c_2 \rangle = l_1 \left( c_{2x}\sin\theta_2 - c_{2z}\cos\theta_2 \right) .$$

The kinetic energy $T = \tfrac12 m_1|\dot p_1|^2 + \tfrac12 I_1\dot\theta_1^2 + \tfrac12 m_2|\dot p_2|^2 + \tfrac12 I_2(\dot\theta_1 + \dot\theta_2)^2 + \tfrac12 b(\dot\theta_1^2 + \dot\theta_2^2)$
is $\tfrac12 \dot\theta^\top M(\theta)\dot\theta$ with

$$ M = \begin{bmatrix} I_1 + m_1|c_1|^2 + I_2 + m_2\left(l_1^2 + |c_2|^2 + 2k\right) + b & I_2 + m_2\left(|c_2|^2 + k\right) \\
I_2 + m_2\left(|c_2|^2 + k\right) & I_2 + m_2 |c_2|^2 + b \end{bmatrix} .$$

Only $\theta_2$ appears, through $k$. With $\beta = m_2 k'(\theta_2) = m_2 l_1 (c_{2x}\cos\theta_2 + c_{2z}\sin\theta_2)$, the
Christoffel symbols of $M$ give

$$ C(\theta, \dot\theta) = \begin{bmatrix} \beta\dot\theta_2 & \beta(\dot\theta_1 + \dot\theta_2) \\ -\beta\dot\theta_1 & 0 \end{bmatrix},\qquad
\dot M - 2C = \begin{bmatrix} 0 & -\beta(2\dot\theta_1 + \dot\theta_2) \\ \beta(2\dot\theta_1 + \dot\theta_2) & 0\end{bmatrix} ,$$

skew-symmetric as it must be (the property passivity-based controllers rely on). The potential energy
$V = g(m_1 z_1 + m_2 z_2)$ with $z_1 = -c_{1x}\sin\theta_1 + c_{1z}\cos\theta_1$ and
$z_2 = -l_1\cos\theta_1 - c_{2x}\sin\theta_{12} + c_{2z}\cos\theta_{12}$, $\theta_{12} = \theta_1 + \theta_2$, gives

$$ g_2 = -m_2 g \left(c_{2x}\cos\theta_{12} + c_{2z}\sin\theta_{12}\right),\qquad
g_1 = -m_1 g\left(c_{1x}\cos\theta_1 + c_{1z}\sin\theta_1\right) + m_2 g\, l_1 \sin\theta_1 + g_2 ,$$

and $\tau = M\ddot\theta + C\dot\theta + g$. The planar model is exact for these two joints: with
$\omega = (0, \omega_y, 0)$ the $y$ component of $\omega \times \bar I_c\omega$ is $\omega_z L_x - \omega_x L_z = 0$, and the
$y$ moment of a force in the $x$-$z$ plane does not depend on the lever arm's $y$ component. So the lateral COM offsets and the
off-diagonal inertia entries of the real links drop out, and RNEA's thigh and calf torques must equal these expressions to
rounding.

![Planar thigh-calf chain](figures/two_link_diagram.png)

### Worked example: the FL leg and the whole robot at the standing pose

Parameters from `assets/unitree_go2/go2.xml` (`fundamental.worked` in `results.json`): $l_1$ = 0.213 m, $m_1$ = 1.152 kg,
$m_2$ = 0.241352 kg, $c_1$ = (−0.00374, −0.0327) m, $c_2$ = (0.00630, −0.1414) m, $I_1$ = 0.00580 kg m², $I_2$ = 0.00149 kg m²,
$b$ = 0.01 kg m². At the standing angles $\theta = (0.9, -1.8)$ rad:

$$ M = \begin{bmatrix} 0.03039 & 0.00436 \\ 0.00436 & 0.01633 \end{bmatrix} \text{kg m}^2,\qquad
g = \begin{bmatrix} 0.439 \\ -0.272 \end{bmatrix} \text{N m (leg hanging, base level)} .$$

The armature is 33% of $M_{11}$ and 61% of $M_{22}$: on the calf the rotor inertia reflected through the gearbox outweighs
the link. RNEA and CRBA on the full 3-dof leg give the same 2×2 block and add the hip row
$(0.03357, 0.00423, -0.00264)$ kg m² and $g_\text{hip}$ = 1.065 N m.

For the floating robot at the keyframe pose (`intermediate.M_stand`), the top-left block is $m\mathbf 1$ with
$m$ = 15.2064 kg, and $M_{v\omega} = m[c]^\top_\times$ holds the whole-robot COM in the base frame: $M_{0,4}$ = −0.3255 and
$M_{1,5}$ = −0.0330 give $c_z$ = −21.4 mm and $c_x$ = −2.2 mm, which equals MuJoCo's `subtree_com` of the base
minus the base position (−2.17, 0, −21.41) mm. The rotational block has diagonal (0.177, 0.491, 0.535) kg m²: about the base origin the roll inertia is
36% of the pitch inertia.

![Mass matrix at the standing pose](figures/mass_matrix.png)

### Contact-constrained dynamics as a KKT system

With $k$ feet in contact at points $p_c$, the equations of motion gain the contact forces $\lambda \in \mathbb R^{3k}$ (world
frame, from the ground on the feet), and a rigid no-slip contact keeps each contact point's acceleration at zero:

$$ M \dot\nu + h = S^\top \tau + J_c^\top \lambda ,\qquad J_c \dot\nu + \dot J_c \nu = 0 ,$$

where $S^\top\tau = [0_6;\ \tau_\text{joints}]$, $J_c$ stacks the 3×18 point Jacobians
$J_p = R_i\left(J_{i,v} - [r]_\times J_{i,\omega}\right)$ (body Jacobian of the calf, lever arm $r$ in calf coordinates) and
$\dot J_c\nu$ is the point acceleration with $\dot\nu = 0$ and gravity off,
$R_i\left(a_{i,v} + a_{i,\omega} \times r + \omega_i \times (v_i + \omega_i \times r)\right)$. As one linear system:

$$ \begin{bmatrix} M & -J_c^\top \\ J_c & 0 \end{bmatrix} \begin{bmatrix} \dot\nu \\ \lambda \end{bmatrix} =
\begin{bmatrix} S^\top\tau - h \\ -\dot J_c\nu \end{bmatrix} .$$

These are the KKT conditions of Gauss's principle of least constraint,
$\min_{\dot\nu} \tfrac12 (\dot\nu - \dot\nu_\text{free})^\top M (\dot\nu - \dot\nu_\text{free})$ subject to the contact
constraint, with $\lambda$ the multiplier. Eliminating $\dot\nu$ gives the Schur complement form used as a check,

$$ \lambda = \left(J_c M^{-1} J_c^\top\right)^{-1} \left(-\dot J_c\nu - J_c M^{-1}(S^\top\tau - h)\right) ,$$

which needs $J_c$ to have full row rank (12 for four feet, true away from leg singularities). Standing still,
$\nu = 0$, so $h = g$ and $\dot J_c\nu = 0$. Unilateral contact ($\lambda_z \ge 0$) and the friction cone are not imposed;
they are checked afterwards. This is the model a whole-body controller inverts. MuJoCo's contact model differs in two ways
that matter below: its contacts are soft (a constraint force pulls the contact acceleration toward a reference
$-b\,v - k\,r$ instead of zero, module 03), and the Menagerie feet have `condim="6"`, which adds torsional and rolling
friction torques that a point force cannot represent.

### Computed-torque control and MuJoCo's implicit damping

RNEA as a controller: with $e = q_d - q$,

$$ \tau = M(q)\left(\ddot q_d + k_p e + k_d \dot e\right) + h(q, \dot q) + B\dot q $$

cancels the dynamics and the joint damping $B$ (2 N m s/rad per joint) and leaves $\ddot e + k_d \dot e + k_p e = 0$
for every joint. MuJoCo's Euler integrator treats damping implicitly: it solves $(M + \Delta t\, B)\,\ddot q = f$
with $f$ the explicit forces. The controller above makes $f = M a_c$, so the robot accelerates at
$(M + \Delta t B)^{-1} M a_c$, not $a_c$. For the calf, $\Delta t\, b / M_{22}$ = 0.002 × 2 / 0.0163 = 0.25 at the standing
pose: about 20% less acceleration than commanded. Adding $\Delta t\, B a_c$ to $\tau$ cancels it exactly. What remains is the
error of a first-order integrator: semi-implicit Euler advances $q_{k+1} = q_k + \Delta t\,\dot q_k + \Delta t^2 \ddot q_k$
where the exact flow has $\tfrac12 \Delta t^2 \ddot q$, a per-step defect proportional to $\Delta t^2$ that the feedback turns
into a tracking error proportional to $\Delta t$.

The second error is removable by changing what the controller compares, not the plant. Euler gives $\dot q_{k+1} = \dot q_k + \Delta t\,a_k$
and $q_{k+1} = q_k + \Delta t\,\dot q_{k+1}$, so $\dot q_{k+1} = (q_{k+1} - q_k)/\Delta t$ is the mean velocity over the step, which
equals the true velocity at the step's midpoint to $O(\Delta t^2)$: the velocity MuJoCo reports at $t_k$ is the one at
$t_k - \Delta t/2$. A controller that subtracts $\dot q_d(t_k)$ from it sees a velocity error $\tfrac12 \Delta t\,\ddot q_d$ that is
not there, and the damping term turns it into a force $k_d \tfrac12 \Delta t\,\ddot q_d$, a steady disturbance of the tracking loop of
size $e \approx k_d \Delta t\,\ddot q_d / (2 k_p)$. For the calf, $\ddot q_d$ peaks at 0.6 × (2π 1.5)² = 53 rad/s², which at 2 ms gives
$40 \times 0.002 \times 53 / (2 \times 400)$ = 5.3e-3 rad, the observed order. Using $\dot q_d(t_k - \Delta t/2)$ in the velocity
error removes this term; what is left is $O(\Delta t^2)$.

## Implementation

| File | What | Equations |
|---|---|---|
| `dynamics.py` `Tree` | tree read from any MJCF (hinge, free and welded bodies); `kinematics`, `rnea`, `bias`, `gravity_torque`, `crba`, `fd` (CRBA + Cholesky), `aba` | spatial vectors, RNEA, CRBA, ABA above |
| `Tree.point_jacobian`, `point_bias_acceleration` | $J_p$ and $\dot J_p \nu$ for a point fixed to a body | KKT section |
| `Tree.contact_kkt`, `contact_schur` | the KKT solve, and the Schur complement as a check | KKT section |
| `from_mj_vel`, `from_mj_acc`, `to_mj_acc`, `to_mj_force`, `to_mj_matrix`, `to_pin_q` | MuJoCo and Pinocchio conventions | conversion formulas |
| `TwoLink` | closed-form $M$, $C$, $g$ of the thigh-calf chain | Lagrangian section |
| `validate.py` | the experiment, the reference models (MjSpec single leg, Pinocchio reduced model, welded robot) and the figures | |

Design choices and their reasons:

- One algorithm for the fixed and the floating base. The base is a joint with a constant 6×6 subspace, so the single-leg
  model (base welded, no joint) and the 18-dof robot run through the same code; the fixed-base leg is the floating code with
  zero base rows and uses no second implementation.
- Native velocity coordinates are Pinocchio's ($v_b$ in the base frame). With them the motion subspace of the base is
  constant and the recursions need no special case. The MuJoCo comparison pays for this with the explicit conversions above.
- Rotor inertia is part of the model (`dof_armature`). Joint damping and friction loss are not rigid-body terms; the checks
  against MuJoCo turn them off (`dof_damping = 0`, all constraints disabled), and the controllers add $B\dot q$ themselves.
- `dynamics.py` reads masses, offsets and axes from the compiled MuJoCo model and never calls a MuJoCo or Pinocchio dynamics
  function. Pinocchio builds its own model from the same MJCF (`buildModelFromMJCF`), so the comparison also checks that
  both libraries read the file the same way.
- The KKT system is solved with `numpy.linalg.solve` on the full 30×30 matrix; at this size a structured solver would save
  nothing measurable.

## Experiment

```bash
.venv-modules/bin/python modules/m05_dynamics/validate.py              # 500 random states per check, about 3.5 min
.venv-modules/bin/python modules/m05_dynamics/validate.py --no-media   # same numbers, no video
.venv-modules/bin/python modules/m05_dynamics/validate.py --pitfalls-only   # only the broken-on-purpose runs, 5 to 7 s
.venv-modules/bin/python -m pytest -q modules/m05_dynamics             # 9 tests, 16 to 18 s at load average 3
```

Videos need an X display (`MUJOCO_GL=glfw`). When the first `sim.Recorder` fails, `validate.py` skips the later ones (a
second GL context attempt after a failed one aborts the process), still writes `results.json`, and reports
`media_mp4_under_6MB` as not evaluated (`not_evaluated` in `results.json`).

All random draws come from `numpy.random.default_rng(0)`; the tests use seeds 10 and 11 and smaller samples.

| Part | Inputs | Measured |
|---|---|---|
| Single leg (FL, base welded at the origin) | 500 states: $q$ uniform in the joint limits, $\dot q \sim N(0, 2^2)$ rad/s, $\ddot q \sim N(0, 5^2)$ rad/s², $\tau \sim N(0, 3^2)$ N m | RNEA, CRBA, ABA, CRBA+Cholesky against Pinocchio (`buildReducedModel` locking the free flyer and the other 9 joints) and MuJoCo (`MjSpec` model with the other legs deleted; `mj_inverse`, `mj_fullM`, `mj_forward`) |
| Lagrangian | 500 states with $q_\text{hip} = \dot q_\text{hip} = \ddot q_\text{hip} = 0$ | `TwoLink` against RNEA/CRBA rows 2-3; $x^\top(\dot M - 2C)x$ with $\dot M$ by central differences ($h$ = 1e-6) |
| Floating base | 500 states: base position $N(0,1)$ m, random unit quaternion, base velocity $N(0,1)$, joints as above | the same against Pinocchio (`rnea`, `crba`, `aba`) and MuJoCo; foot Jacobian and $\dot J\nu$ against `mj_jac`, `mj_jacDot`; wall time per call |
| Trajectory torques | welded robot, every joint $q_\text{stand} + s(t)\,A \sin(2\pi\, 1.5\,t + \phi)$, $A$ = (0.25, 0.5, 0.6) rad, 1 s minimum-jerk ramp $s$, 4 s at 10 ms | own RNEA, Pinocchio `rnea`, MuJoCo `mj_inverse`; split into $M\ddot q$, $C\dot q$, $g$ |
| Computed torque | same trajectory, welded base at 0.6 m, 4 s at 2 ms, $k_p$ = 400 s⁻², $k_d$ = 40 s⁻¹ | joint error RMS and max for $t$ > 1 s: computed torque, computed torque + $\Delta t B a_c$, the same with the staggered velocity reference ("discretisation-aware"), and PD + gravity with the same per-joint stiffness ($\operatorname{diag} M(q_\text{stand})\,k_p$), each with friction loss off and on; step sweep 2, 1, 0.5 ms |
| Free flight | zero gravity, no constraints, base at 0.6 m, joint PD (20 N m/rad, 0.5 N m s/rad) to swinging targets, 3 s | own ABA + semi-implicit Euler + `mju_quatIntegrate`-equivalent update against `mj_step`, both from the same state |
| Standing | `sim.stand(settle=2.0)` (joint PD 60 / 2), friction loss off and on | KKT forces from the applied actuator torques and damping, against `sim.foot_forces` |
| Squat | friction loss off, joint PD (80 / 3) to thigh +0.35, calf −0.7 rad at 0.75 Hz, 4 s; feet `condim` 6 (MJCF) and 3 | at every 2 ms step, after `mj_forward` at the current state: KKT forces against MuJoCo's; residual of the equations of motion with MuJoCo's own $\ddot q$ and foot forces |

## Validation

`results.json` holds every number below; `checks.<key>` has value, threshold, pass flag and whether the check was added
post-hoc. all 35 pre-registered checks pass (`passed_pre_registered`) and so do the three post-hoc ones, 38 of 38 in total. The one
earlier miss, `ct_rms_no_friction_rad` (9.8e-3 rad against 1e-3), is fixed in the controller, not in the threshold; see the first
note under Failure analysis.

### Fundamental: one leg and the Lagrangian

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| RNEA vs Pinocchio `rnea`, max abs. error over 500 states | 7.8e-16 N m | < 1e-10 N m | `leg_rnea_vs_pinocchio_max_Nm` |
| RNEA vs MuJoCo `mj_inverse` | 1.1e-15 N m | < 1e-10 N m | `leg_rnea_vs_mujoco_max_Nm` |
| CRBA vs Pinocchio `crba` | 2.1e-17 kg m² | < 1e-12 | `leg_crba_vs_pinocchio_max` |
| CRBA vs MuJoCo `mj_fullM` | 4.2e-17 kg m² | < 1e-12 | `leg_crba_vs_mujoco_max` |
| ABA vs Pinocchio `aba` | 2.3e-13 rad/s² | < 1e-9 | `leg_aba_vs_pinocchio_max` |
| ABA vs MuJoCo `mj_forward` `qacc` | 4.5e-13 rad/s² | < 1e-9 | `leg_aba_vs_mujoco_max` |
| ABA vs CRBA + Cholesky | 1.7e-13 rad/s² | < 1e-9 | `leg_aba_vs_cholesky_max` |
| Smallest eigenvalue of $M$ over the 500 states | 0.0123 kg m² | > 0 | `leg_M_min_eigenvalue` |
| Lagrangian $\tau$ vs RNEA (thigh, calf) | 4.4e-16 N m | < 1e-12 N m | `lagrange_tau_vs_rnea_max_Nm` |
| Lagrangian $M$ vs CRBA block | 1.4e-17 kg m² | < 1e-13 | `lagrange_M_vs_crba_max` |
| $\lvert x^\top(\dot M - 2C)x\rvert$, $\dot M$ by central differences | 5.7e-11 | < 1e-7 | `lagrange_skew_max` |

### Intermediate: floating base, computed torque, free flight

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| RNEA vs Pinocchio, 18 rows, 500 states | 1.1e-13 | < 1e-9 (N, N m) | `float_rnea_vs_pinocchio_max` |
| RNEA vs MuJoCo `qfrc_inverse` (after $T^{-\top}$) | 3.7e-13 | < 1e-9 | `float_rnea_vs_mujoco_max` |
| CRBA vs Pinocchio | 5.3e-15 | < 1e-12 | `float_crba_vs_pinocchio_max` |
| CRBA vs MuJoCo `mj_fullM` (after $T^{-\top} M T^{-1}$) | 2.5e-14 | < 1e-12 | `float_crba_vs_mujoco_max` |
| ABA vs Pinocchio | 2.3e-13 | < 1e-8 | `float_aba_vs_pinocchio_max` |
| ABA vs MuJoCo `qacc` | 7.4e-13 | < 1e-8 | `float_aba_vs_mujoco_max` |
| ABA vs CRBA + Cholesky | 3.4e-13 | < 1e-8 | `float_aba_vs_cholesky_max` |
| $M_{0:3,0:3}$ vs $m\mathbf 1$ | 5.3e-15 kg | < 1e-12 kg | `float_M_mass_block_err_kg` |
| Foot-point Jacobian vs `mj_jac`, 4 feet | 1.8e-15 | < 1e-12 | `foot_jac_vs_mujoco_max` |
| $\dot J\nu$ vs `mj_jacDot` · `qvel` + $R(\omega_b\times v_b)$ | 4.4e-14 m/s² | < 1e-10 | `foot_jacdot_v_vs_mujoco_max` |
| Trajectory torques vs Pinocchio, max over 12 joints and 400 samples | 1.1e-15 N m | < 1e-10 N m | `traj_torque_vs_pinocchio_max_Nm` |
| Trajectory torques vs MuJoCo | 2.7e-15 N m | < 1e-10 N m | `traj_torque_vs_mujoco_max_Nm` |
| Computed torque (discretisation-aware), friction loss off, RMS joint error | 4.2e-6 rad (plain controller: 9.8e-3) | < 1e-3 rad | `ct_rms_no_friction_rad` |
| Computed torque (discretisation-aware), friction loss on (MJCF), RMS joint error | 0.0129 rad (plain controller: 0.0190) | < 0.02 rad | `ct_rms_friction_rad` |
| PD + gravity RMS / computed torque RMS, friction loss on | 6.82 (plain controller: 4.64) | ≥ 3 | `pdg_over_ct_rms_ratio_friction` |
| Order in $\Delta t$ of the residual with $\Delta t B a_c$ only (post-hoc) | 0.998 | ≥ 0.9 | `ct_error_order_in_dt` |
| Order in $\Delta t$ of the discretisation-aware residual, step sweep 2, 1, 0.5 ms (post-hoc) | 2.10 | ≥ 1.8 | `ct_discrete_error_order_in_dt` |
| Free flight, own ABA vs `mj_step`, max base position difference over 3 s | 4.3e-16 m | < 1e-8 m | `flight_base_pos_dev_max_m` |
| Free flight, max joint difference | 6.7e-16 rad | < 1e-8 rad | `flight_joint_dev_max_rad` |

Diagnostics without a threshold: the base orientations differ by at most 1.2e-14 rad over 3 s
(`flight_base_rot_dev_max_rad`, the angle of $q_\text{mj}^{-1} q_\text{own}$ as $2\,\mathrm{atan2}(\lVert\mathrm{vec}\rVert, |w|)$,
which resolves about 1e-16 rad), and the swinging legs turn the floating base by 10.7° in 3 s with zero angular momentum
(`flight_base_rotation_final_deg`). The dashed line in the free-flight figure is the threshold for base position and joints
only. Wall time per call in Python, 500 floating-base states on the shared machine: RNEA 1.7 ms, CRBA 2.0 ms, ABA 2.7 ms,
CRBA + Cholesky 4.0 ms (`timing_ms_per_call`).
Tracking RMS for every controller is under `intermediate.tracking`: computed torque + $\Delta t B a_c$ reaches 2.4e-3 rad with
friction loss off and 0.0129 rad with it on; the discretisation-aware controller 4.2e-6 and 0.0129 rad; PD + gravity 0.087 and 0.088 rad.

![Inverse dynamics along the swing](figures/torque_comparison.png)

The top panel overlays the three inverse-dynamics results; the middle one shows that on the calf the inertial term
$M\ddot q$ dominates at 1.5 Hz, with gravity a third of it and the velocity term smaller; the bottom one shows the
differences at the rounding level, five orders below the threshold.

![Computed-torque tracking](figures/computed_torque.png)

[Video: computed-torque control of the welded robot, friction loss on](media/computed_torque.mp4)

![Computed torque, still](media/computed_torque.png)

![Free flight](figures/flight_deviation.png)

[Video: free flight in zero gravity, integrated with the own ABA](media/flight.mp4)

![Free flight, still](media/flight.png)

### Advanced: contact-constrained dynamics

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| KKT vs Schur complement, standing, max over $\lambda$ and $\dot\nu$ | 8.8e-14 | < 1e-9 | `kkt_vs_schur_max_N` |
| Standing, KKT vs MuJoCo foot forces, max component, friction loss off | 0.021 N | < 0.1 N | `stand_kkt_vs_mujoco_max_N` |
| Standing, $\lvert\sum \lambda_z / (m g) - 1\rvert$ | 9.1e-5 | < 1e-3 | `stand_weight_ratio_err` |
| Standing, max $\lvert\dot\nu\rvert$ from the KKT solve | 0.0118 | < 0.1 (m/s², rad/s²) | `stand_kkt_acc_max` |
| Squat, RMS over steps and feet of $\lVert\lambda - F_\text{mj}\rVert$ / $mg$ | 0.0127 (1.89 N) | < 0.02 | `squat_force_rms_over_mg` |
| Squat, max of the same / $mg$ | 0.0246 (3.67 N) | < 0.1 | `squat_force_max_over_mg` |
| Squat with feet `condim` 3, equations of motion with MuJoCo's $\ddot q$ and forces, max residual (post-hoc) | 1.8e-13 | < 1e-9 | `squat_condim3_eom_residual_max` |
| MP4 files written in this run under 6 MB | computed torque 365, flight 273, squat 473 kB | < 6 MB (not evaluated without video) | `media_mp4_under_6MB` |

Standing with friction loss off, the KKT forces are FL/FR (1.27, ∓6.93, 33.34) N and RL/RR (−1.27, ∓9.80, 41.24) N
(`advanced.stand_frictionloss_off.F_kkt_N`); the largest tangential-to-normal ratio is 0.24 against the foot friction
coefficient 0.8, so the unchecked friction cone holds. The lateral components are not zero: the ground pushes each foot toward the
body's centre line. These internal forces are set by the standing PD controller's joint torques, and the KKT system
reproduces them from the torques alone.

![Standing forces](figures/standing_forces.png)

![Squat forces](figures/squat_forces.png)

[Video: squat with MuJoCo's contact forces drawn](media/squat.mp4)

![Squat, still](media/squat.png)

## Failure analysis

### Computed torque missed its threshold by a factor of 10: fixed in the controller

The check `ct_rms_no_friction_rad` (friction loss off, so the controller's model equals the plant; threshold 1e-3 rad RMS) read
9.8e-3 rad with the textbook law $\tau = \mathrm{RNEA}(q, \dot q, a_c) + B\dot q$. The controller's inverse dynamics equals
`mj_inverse` to 2.7e-15 N m (`traj_torque_vs_mujoco_max_Nm`), so the model was right; the error was how MuJoCo's Euler step
turns torque into motion, in two layers, each measured.

1. Implicit damping. MuJoCo solves $(M + \Delta t B)\,\ddot q = f$, so a torque built for $a_c$ yields $(M + \Delta t B)^{-1} M a_c$,
   about 20% too little on the calf. Adding $\Delta t B a_c$ cancels it: 9.8e-3 -> 2.4e-3 rad (`ct_implicit_no_friction`). The residual
   halves with the step, 2.42e-3, 1.21e-3, 6.07e-4 rad at 2, 1, 0.5 ms (slope 0.998): first order, so a property of the scheme.
2. Velocity sampled half a step late (derived under Computed-torque control). The controller subtracts $\dot q_d(t_k)$ from a
   velocity that is the mean over $[t_k - \Delta t, t_k]$. The false error $\tfrac12 \Delta t\,\ddot q_d$ times $k_d$ is a disturbance
   $e \approx k_d \Delta t\,\ddot q_d / 2k_p$ = 5.3e-3 rad at the calf's peak, the size of the residual above. Replacing $\dot q_d(t_k)$
   by $\dot q_d(t_k - \Delta t/2)$ (`computed_torque(mode='ct_discrete')`) gives 4.2e-6, 1.0e-6, 2.3e-7 rad at 2, 1, 0.5 ms: the
   slope is 2.10 (`ct_discrete_error_order_in_dt`, post-hoc, threshold 1.8), second order as the derivation predicts. Halving
   the step alone needs 0.8 ms or less to reach 1e-3 rad (first order); correcting the reference reaches it at 2 ms with 240x margin.

With friction loss on the same controller gives 0.0129 rad (plain: 0.0190) and PD + gravity is 6.8 times worse instead of 4.6
times. What remains is static friction, which the model does not contain (0.2 N m per joint in the MJCF), and shows as dips at
velocity reversals. The headline checks now measure the discretisation-aware controller; the plain and $\Delta t B a_c$-only
runs stay in `intermediate.tracking` and in the figure as the reference for the two effects.

### Point contacts leave out the Menagerie feet's friction torques

The squat criteria pass, but the KKT forces differ from MuJoCo's by 1.89 N RMS and 3.67 N at most, with a pattern that
repeats every cycle (red curve, middle panel of the squat figure). Inserting MuJoCo's own accelerations and foot forces into
the equations of motion leaves a residual of up to 1.69 (N, N m) (`squat_eom_residual_max`): MuJoCo applies something at the
feet that is not a point force. The feet have `condim="6"` with torsional friction 0.02 and rolling friction 0.01, so each
contact carries up to about 0.01 m × 41 N ≈ 0.4 N m of rolling resistance while the feet roll during the squat. Rerunning the
squat with `condim` 3 on the feet (`squat_condim3_*`): the residual drops to 1.8e-13, the RMS force error to 0.14 N and
the RMS net-force error from 7.4 N to 0.52 N. A whole-body controller built on point contacts would see these torques as an
unmodelled disturbance of the order of 2 to 4 N per foot in this motion.

### What remains with point contacts is the soft constraint

With `condim` 3 the force error is still 0.14 N RMS and 2.73 N at the first steps, when the controller switches from the
standing PD gains to the squat gains (`squat_condim3_force_max_N`). MuJoCo's contacts are soft: the contact points
accelerate at up to 4.3 m/s² (0.24 m/s² RMS, `squat_condim3_contact_point_acc_max`, feet `condim` 3) where the rigid
model imposes zero, and the force needed to stop that acceleration is the difference. It is largest when the commanded
torques jump.

### Static friction is invisible to the KKT system

Standing with friction loss on (the MJCF default), the KKT error grows from 0.021 N to 0.30 N, mostly in the lateral
components (right panel of the standing figure, `stand_frictionloss_on_kkt_vs_mujoco_max_N`). At rest the joints carry up
to 0.081 N m of static friction (`joint_friction_force_max_Nm`) that the controller's torque does not show; the KKT system
assigns that torque to the contact forces. A friction-loss force at rest is indeterminate within ±0.2 N m, so no rigid model
of the joint can predict it; it can only be estimated.

### Smaller approximations

- The contact point is fixed to the calf at MuJoCo's contact position. A sphere foot rolls, and a material point at the
  contact has a centripetal acceleration $\lvert\omega\rvert^2 r$ along the normal. In the squat the calf turns at up to
  0.97 rad/s, a bound of 0.021 m/s² (`squat_rolling_normal_acc_bound`), 0.2% of $g$.
- The implementation is plain Python: 1.7 ms per RNEA call on 18 dof. A 1 kHz controller that needs $M$, $h$ and a KKT solve
  per tick (about 4 ms here) would not keep up; Pinocchio's C++ was not timed here.

## Pitfalls and checks

The mass matrix, the bias force and the contact KKT system of this module are what a model-predictive or whole-body controller
inverts at every tick ([module 10](../m10_mpc/README.md) builds one). An error in them shows up there as a robot that sags,
lags or leans, with no hint that the model is the cause. This section lists the conventions to fix first, the checks that find
the usual mistakes, and two mistakes made on purpose.

### Conventions to fix before writing code

- Velocity coordinates. Here $\nu = [v_b;\ \omega_b;\ \dot q]$ with $v_b$ in the base frame, as in Pinocchio's free flyer.
  MuJoCo's `qvel` has the base linear velocity in the world frame and its `qacc` the world-frame acceleration of the base
  origin. Convert with `from_mj_vel` and `from_mj_acc` before calling `rnea`, `aba` or `contact_kkt`, and back with `to_mj_*`.
  The first experiment below shows why a test at the standing pose does not find this mistake.
- Spatial vector order. Inside the recursions a motion vector is $[\omega;\ v]$ (Featherstone). Pinocchio's `Motion` stores the
  linear part first. Only the generalised velocity is shared, so compare $\tau$, $M$ and $\ddot q$ with Pinocchio, not
  internal spatial vectors.
- Quaternion order. MuJoCo stores $(w, x, y, z)$, Pinocchio $(x, y, z, w)$ (`to_pin_q`). A swapped quaternion that is still
  normalised gives a valid but wrong orientation, so nothing raises an error.
- Gravity. RNEA puts gravity in as an upward acceleration of the world, $\hat a_0 = [0;\ -g]$ with $g = (0, 0, -9.81)$ m/s².
  With the sign flipped, the thigh and calf gravity torques of the FL leg at the standing pose come out as $(-0.439, +0.272)$
  N m instead of $(0.439, -0.272)$ N m (worked example).
- Units and what is in $M$. Armature (reflected rotor inertia) is in kg m² and belongs on the diagonal of $M$. Joint damping
  (N m s/rad) and friction loss (N m) are not rigid-body terms; turn them off when comparing with Pinocchio or `mj_inverse`, and
  add $B\dot q$ in a controller.
- Contact forces. $\lambda$ is the force of the ground on each foot, in the world frame; standing, every $\lambda_z$ is
  positive and they sum to $mg$.
- MuJoCo's integrator. Its Euler step treats damping implicitly, so a computed-torque controller must add $\Delta t\,B a_c$ to
  reach the commanded acceleration (Theory, computed torque).

### Quick sanity checks, in this order

1. $M$ is symmetric with a positive smallest eigenvalue (0.0123 kg m² over 500 single-leg states, `leg_M_min_eigenvalue`).
2. The top-left 3×3 block of the floating-base $M$ is $m\mathbf 1$ with $m$ = 15.2064 kg, and $M_{v\omega} = m[c]^\top_\times$
   returns the whole-robot centre of mass, (−2.2, 0, −21.4) mm from the base origin at the keyframe (worked example).
3. Entries of $M$ between joints of different legs are exactly zero (`mass_matrix` figure). A non-zero entry there means a
   force was carried through a body that is not an ancestor.
4. RNEA with $\dot q = \ddot q = 0$ equals the gravity torque, and for the FL leg at the standing pose it is
   $(1.065, 0.439, -0.272)$ N m (hip, thigh, calf).
5. Forward and inverse dynamics agree: ABA and CRBA + Cholesky give the same acceleration to 1.7e-13 rad/s²
   (`leg_aba_vs_cholesky_max`), and RNEA at that acceleration has to return the applied torque.
6. Compare with Pinocchio at random states with random base orientation and velocity, not at the standing pose.
7. Standing on four feet, the KKT forces satisfy $\sum\lambda_z = mg$ = 149.2 N (`stand_weight_ratio_err`, 9.1e-5) and every
   $\lambda_z > 0$.
8. In free flight with zero gravity, the base turns (10.7° in 3 s here) although the angular momentum is zero. A base that does
   not turn while the legs swing means the base rows of $M$ are missing.

### Healthy and broken plots

- `computed_torque`, lower right panel. A healthy computed-torque error halves when the time step halves (slope 0.998 here,
  `ct_error_order_in_dt`; 2.10 for the discretisation-aware controller, `ct_discrete_error_order_in_dt`). An error that does not shrink with the step is a model error, such as the missing armature below;
  an error that shrinks with the step is the integrator.
- `squat_forces`, middle panel. A difference between the KKT forces and MuJoCo's that repeats every squat cycle is an
  unmodelled force with the same period, here the rolling friction torques of `condim` 6. Random scatter would point at noise or
  at the soft contact instead.
- `mass_matrix`. Four 3×3 leg blocks coupled only to the 6 base rows and columns. Anything else in the off-diagonal leg
  blocks is a bug in the tree.

### Break it on purpose

`validate.py --pitfalls-only` reruns the two experiments below in 5 to 7 s and adds the key `pitfalls` to `results.json`
without changing the other keys; a full run computes it too. `test_pitfalls_frame_and_armature` in `test_dynamics.py` asserts
both effects.

#### MuJoCo's velocity fed to RNEA as the native one

I passed MuJoCo's `qvel` and `qacc` to `rnea` without `from_mj_vel` and `from_mj_acc`. With $R$ the base orientation,
MuJoCo's linear parts are

$$\dot q_\text{mj,lin} = R\,v_b,\qquad \ddot q_\text{mj,lin} = R\,(\dot v_b + \omega_b \times v_b),$$

so RNEA receives $v_b' = R v_b$ and $\dot v_b' = R(\dot v_b + \omega_b\times v_b)$ instead of $v_b$ and $\dot v_b$. RNEA forms the
base's classical acceleration in body coordinates as $\dot v_b + \omega_b \times v_b$, so the base acceleration it uses is off by

$$\delta a = \big(R(\dot v_b + \omega_b\times v_b) + \omega_b \times R v_b\big) - \big(\dot v_b + \omega_b\times v_b\big),$$

and for a robot whose joints are at rest the base force is off by $m\,\delta a$, applied at the centre of mass. Two special cases
follow. With $R = I$ and $\omega_b = 0$, $\delta a = 0$: a level robot at zero yaw that does not rotate shows no error at all,
whatever it does along a straight line. With $R = I$ and a steady turn ($\dot v_b = 0$), $\delta a = \omega_b \times v_b$: the
centripetal acceleration is counted twice.

What I measured (`pitfalls.mujoco_qvel_as_nu.cases`, standing joint angles, joints at rest):

| State | Base force error | Base moment error | Largest joint torque error |
|---|---|---|---|
| level, yaw 0, accelerating 1 m/s² forward | (0, 0, 0) N | (0, 0, 0) N m | 0 |
| the same, base turned 90° in yaw | (15.21, 15.21, 0) N | (0.326, −0.326, −0.033) N m | 0.072 N m |
| level, 1 m/s forward, turning at 1 rad/s | (0, 15.21, 0) N | (0.326, 0, −0.033) N m | 0.072 N m |

15.21 N is $m$ = 15.2064 kg times 1 m/s². In the yawed case MuJoCo's world-frame (1, 0, 0) m/s² is (0, −1, 0) m/s² in the
base frame, so $\delta a = (1, 1, 0)$ m/s². In the turn, $\delta a = \omega_b\times v_b = (0, 1, 0)$ m/s². The moment errors are
$m\,c \times \delta a$ with the centre of mass $c$ = (−2.2, 0, −21.4) mm. Over 200 random floating-base states (base velocities
$N(0, 1)$, accelerations $N(0, 5^2)$, random orientation) the base wrench error had a median of 121 and a maximum of 464 (N or
N m), and the joint torque error a median of 0.96 N m and a maximum of 3.6 N m, against 3.7e-13 for the converted call
(`float_rnea_vs_mujoco_max`).

The first row is the trap: every check at the standing pose, at yaw 0, passes with the mistake in place. I would test any
new dynamics code at a random yaw first.

#### Rotor inertia left out of the controller

I removed the armature (0.01 kg m² per joint) from the model inside the computed-torque controller, the variant with
$\Delta t\,B a_c$, and left it in MuJoCo. Intuition: the controller now believes the calf is a light link and asks for too
little torque to accelerate it, so the calf falls behind on every swing.

For one joint, with the controller's inertia $\hat M = M - b$, the plant $M\ddot q + h = \tau$ and the controller
$\tau = \hat M a_c + h$ with $a_c = \ddot q_d + k_p e + k_d\dot e$ give

$$\ddot q = \alpha\,a_c,\quad \alpha = \frac{\hat M}{M}
\quad\Rightarrow\quad \ddot e + \alpha k_d\,\dot e + \alpha k_p\,e = (1 - \alpha)\,\ddot q_d .$$

The gains shrink by $\alpha$, and the missing feed-forward $(1 - \alpha)\ddot q_d$ drives the error. For $q_d = A\sin\omega t$ the
error amplitude is

$$\lvert e\rvert = \frac{(1 - \alpha)\,A\,\omega^2}{\big\lvert \alpha k_p - \omega^2 + j\,\alpha k_d\,\omega\big\rvert} .$$

At the standing pose the FL diagonal of $M$ is (0.03357, 0.03039, 0.01633) kg m² (`M_diag_FL_stand_kg_m2`), so $\alpha$ = 0.702,
0.671 and 0.388 for hip, thigh and calf: on the calf the rotor is 61% of the inertia. With $\omega = 2\pi \times 1.5$ = 9.42 rad/s,
$k_p$ = 400, $k_d$ = 40 and the amplitudes (0.25, 0.5, 0.6) rad, the formula gives 0.020, 0.047 and 0.203 rad. The damping ratio
$\sqrt{\alpha}\,k_d/(2\sqrt{k_p})$ also drops from 1 to 0.62 on the calf.

What I measured (`pitfalls.no_armature_in_controller`, friction loss off, $t$ > 1 s):

| Controller model | Friction loss | RMS error, 12 joints | Max error |
|---|---|---|---|
| with armature | off | 2.42e-3 rad | 4.34e-3 rad |
| without armature | off | 0.0506 rad | 0.123 rad |
| with armature | on | 0.0129 rad | 0.0274 rad |
| without armature | on | 0.0547 rad | 0.135 rad |

With friction loss off the RMS error grew 21 times. The calf carries most of it: maximum 0.123 rad against 0.029 and 0.045 rad
for hip and thigh, RMS 0.083 rad against 0.016 and 0.024 rad (`rms_by_joint_rad`, `max_by_joint_rad`). The
one-joint formula matches the thigh (0.047 against 0.045 rad) but overestimates the calf by 65% (0.203 against 0.123 rad) and
underestimates the hip (0.020 against 0.029 rad). It leaves out the off-diagonal entries of $M$, which the controller still
models; I expect that coupling is the difference but did not separate it. Without armature the computed-torque controller is
still better than PD + gravity (0.087 rad RMS, `intermediate.tracking`), but it has lost most of its advantage.

On a real geared motor the reflected rotor inertia grows with the square of the gear ratio, so on a light distal link it can
outweigh the link, as here. When a model-based controller lags on the lightest joint and not on the others, check the armature
first.

### How to debug a dynamics mismatch

1. Turn off damping, friction loss and contacts (`no_passive`), and compare RNEA with `mj_inverse` at one random state.
2. If they differ, compare $M$ first (no velocity, no gravity), then $g$ ($\dot q = 0$, $\ddot q = 0$), then the velocity terms.
   The first one that differs names the bug.
3. If only the base rows differ, check the velocity convention (experiment above) and the quaternion order.
4. If only one leg differs, check the mirrored offsets and the body inertia rotation $R_i \operatorname{diag}(I) R_i^\top$.
5. For contact, solve the KKT system at rest and check $\sum\lambda_z = mg$ before comparing component by component with
   MuJoCo, whose soft contact and `condim` 6 feet differ from point contacts (Failure analysis).

## References

- R. Featherstone, *Rigid Body Dynamics Algorithms*, Springer, 2008: ch. 2 (spatial vector algebra, Plücker transforms,
  spatial inertia), ch. 4 (kinematic trees, joint models), ch. 5 (recursive Newton-Euler), ch. 6 (composite-rigid-body
  algorithm and Cholesky), ch. 7 (articulated-body algorithm), ch. 9 (floating bases), ch. 11 (contact).
- B. Siciliano, L. Sciavicco, L. Villani, G. Oriolo, *Robotics: Modelling, Planning and Control*, Springer, 2009: ch. 7
  (Lagrange formulation, the two-link planar arm, skew symmetry of $\dot B - 2C$, $B$ being their mass matrix), ch. 8 (inverse dynamics control).
- K. M. Lynch and F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017, ch. 8
  (Lagrangian and Newton-Euler dynamics of open chains; constrained dynamics).
- E. Todorov, T. Erez, Y. Tassa, "MuJoCo: a physics engine for model-based control", IROS, 2012; MuJoCo documentation,
  Computation chapter (Euler integrator with implicit damping, soft constraints, contact dimensionality `condim`).
- J. Carpentier et al., "The Pinocchio C++ library", IEEE/SICE SII, 2019.
- MuJoCo Menagerie, `unitree_go2` model (masses, inertias, armature, damping, friction loss, foot contact parameters).
