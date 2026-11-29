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
.venv-modules/bin/python -m pytest -q modules/m05_dynamics             # 8 tests, 46 to 55 s depending on machine load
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
| Computed torque | same trajectory, welded base at 0.6 m, 4 s at 2 ms, $k_p$ = 400 s⁻², $k_d$ = 40 s⁻¹ | joint error RMS and max for $t$ > 1 s: computed torque, computed torque + $\Delta t B a_c$, and PD + gravity with the same per-joint stiffness ($\operatorname{diag} M(q_\text{stand})\,k_p$), each with friction loss off and on; step sweep 2, 1, 0.5 ms |
| Free flight | zero gravity, no constraints, base at 0.6 m, joint PD (20 N m/rad, 0.5 N m s/rad) to swinging targets, 3 s | own ABA + semi-implicit Euler + `mju_quatIntegrate`-equivalent update against `mj_step`, both from the same state |
| Standing | `sim.stand(settle=2.0)` (joint PD 60 / 2), friction loss off and on | KKT forces from the applied actuator torques and damping, against `sim.foot_forces` |
| Squat | friction loss off, joint PD (80 / 3) to thigh +0.35, calf −0.7 rad at 0.75 Hz, 4 s; feet `condim` 6 (MJCF) and 3 | at every 2 ms step, after `mj_forward` at the current state: KKT forces against MuJoCo's; residual of the equations of motion with MuJoCo's own $\ddot q$ and foot forces |

## Validation

`results.json` holds every number below; `checks.<key>` has value, threshold, pass flag and whether the check was added
post-hoc. 34 of the 35 pre-registered checks pass (`passed_pre_registered`); the miss is `ct_rms_no_friction_rad`. With the
two post-hoc checks, both passing, the total is 36 of 37.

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
| Computed torque, friction loss off, RMS joint error | 9.8e-3 rad | < 1e-3 rad (**missed**) | `ct_rms_no_friction_rad` |
| Computed torque, friction loss on (MJCF), RMS joint error | 0.0190 rad | < 0.02 rad | `ct_rms_friction_rad` |
| PD + gravity RMS / computed torque RMS, friction loss on | 4.64 | ≥ 3 | `pdg_over_ct_rms_ratio_friction` |
| Order in $\Delta t$ of the computed-torque residual with $\Delta t B a_c$ (post-hoc, added after the miss) | 0.998 | ≥ 0.9 | `ct_error_order_in_dt` |
| Free flight, own ABA vs `mj_step`, max base position difference over 3 s | 4.3e-16 m | < 1e-8 m | `flight_base_pos_dev_max_m` |
| Free flight, max joint difference | 6.7e-16 rad | < 1e-8 rad | `flight_joint_dev_max_rad` |

Diagnostics without a threshold: the base orientations differ by at most 1.2e-14 rad over 3 s
(`flight_base_rot_dev_max_rad`, the angle of $q_\text{mj}^{-1} q_\text{own}$ as $2\,\mathrm{atan2}(\lVert\mathrm{vec}\rVert, |w|)$,
which resolves about 1e-16 rad), and the swinging legs turn the floating base by 10.7° in 3 s with zero angular momentum
(`flight_base_rotation_final_deg`). The dashed line in the free-flight figure is the threshold for base position and joints
only. Wall time per call in Python, 500 floating-base states on the shared machine: RNEA 1.7 ms, CRBA 2.0 ms, ABA 2.7 ms,
CRBA + Cholesky 4.0 ms (`timing_ms_per_call`).
Tracking RMS for every controller is under `intermediate.tracking`: computed torque + $\Delta t B a_c$ reaches 2.4e-3 rad with
friction loss off and 0.0129 rad with it on; PD + gravity 0.087 and 0.088 rad.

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

### Computed torque misses its threshold by a factor of 10

With friction loss off the model in the controller equals the plant, and the threshold of 1e-3 rad was set on the
expectation that the error would be close to zero. It was 9.8e-3 rad RMS (`ct_rms_no_friction_rad`). Two causes, both
measured. First, MuJoCo's implicit damping: adding $\Delta t B a_c$ to the torque lowers the error to 2.4e-3 rad
(`intermediate.tracking.ct_implicit_no_friction`), so 75% of the error came from the integrator scaling the commanded
acceleration by $(M + \Delta t B)^{-1}M$. Second, the integrator's order: with the implicit term cancelled, the error is
2.42e-3, 1.21e-3 and 6.07e-4 rad at steps of 2, 1 and 0.5 ms (`ct_timestep_sweep_rms_rad`), a fitted slope of 0.998.
Both effects come from MuJoCo's integrator: the controller's inverse dynamics equals `mj_inverse` to 2.7e-15 N m
(`traj_torque_vs_mujoco_max_Nm`). The bottom-right panel of the computed-torque figure shows the sweep, the 2 ms result
without the $\Delta t B a_c$ term and the RMS threshold. With friction loss on (0.2 N m per joint, the MJCF value) the error is 0.019 rad and passes its threshold with a 5% margin;
the controller has no model of static friction, so the remaining error tracks the velocity reversals (dips in the top panel).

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
