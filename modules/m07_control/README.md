# Module 07 · Low-level control

## Objective

Turn a joint or foot reference into joint torques for the Go2, and predict before running how well each control law will
follow it. The fundamental level tunes a joint PD controller on one leg with the base welded, predicts its damping ratio,
rise time, overshoot and settling time from the joint inertia, and removes the gravity offset with module 05's RNEA. The
intermediate level makes the foot behave as a spring of chosen stiffness (Cartesian impedance) and compares PD, PD + gravity,
PD + gravity + damping cancellation, impedance and computed torque on the same foot circle, all designed for the same
closed-loop poles. The advanced level does the same on the standing robot, where the feet are on the ground and gravity
compensation and inverse dynamics must share the load between joint torques and contact forces. Afterwards the reader can
choose gains from a pole placement, say which model term removes which tracking error, and write an inverse-dynamics
controller for a robot in four-point contact.

## Prerequisites

Chapter link: [chapter 7, Make it walk](../../docs/07-make-it-walk.md) runs the Gazebo Go2 under CHAMP, whose only feedback is a
joint PID, and measures the trunk 1.6 to 1.8 cm below its commanded height (Task 4.4). This module derives that kind of joint
loop from the joint inertia and shows which model term removes which error.

[Module 05](../m05_dynamics/README.md) (RNEA, CRBA, point Jacobians, the KKT contact solve, MuJoCo's implicit damping) and
[module 04](../m04_kinematics/README.md) (leg FK, Jacobian, closed-form IK, statics $\tau = J^\top f$). The step response of
a second-order system, Laplace transforms, linear least squares and the pseudo-inverse. Python with NumPy; SciPy only for
checking.

## Theory

Notation used throughout: $q \in \mathbb{R}^{12}$ joint angles, $e = q_d - q$ the joint error, $M(q)$ the joint-space mass
matrix (rotor inertia included), $h(q, \dot q)$ the Coriolis, centrifugal and gravity torques, $g(q) = h(q, 0)$,
$B = b\,I$ the joint damping of the MJCF ($b$ = 2 N m s/rad on every joint), $\tau_f$ the friction loss (0.2 N m per joint).
Gains $K_p$, $K_d$ are diagonal.

### Joint PD as a second-order system

With the other joints held, joint $i$ under $\tau_i = k_p e_i + k_d \dot e_i + g_i(q)$ obeys, for a constant target,

$$ I_i\,\ddot e_i + (k_d + b)\,\dot e_i + k_p e_i = 0, \qquad I_i = M_{ii}(q_d). $$

Its natural frequency and damping ratio are

$$ \omega_n = \sqrt{k_p / I_i}, \qquad \zeta = \frac{k_d + b}{2\sqrt{k_p I_i}}, $$

and placing the poles at a chosen $(\omega_n, \zeta)$ inverts this:

$$ k_p = I_i\,\omega_n^2, \qquad k_d = 2\zeta\omega_n I_i - b. $$

For $\zeta < 1$ the unit step response is
$y(t) = 1 - e^{-\zeta\omega_n t}\left(\cos\omega_d t + \tfrac{\zeta}{\sqrt{1-\zeta^2}}\sin\omega_d t\right)$ with
$\omega_d = \omega_n\sqrt{1-\zeta^2}$. Its first peak is at $t_p = \pi/\omega_d$, so the overshoot and its inverse are

$$ M_p = e^{-\pi\zeta/\sqrt{1-\zeta^2}}, \qquad \zeta = \frac{-\ln M_p}{\sqrt{\pi^2 + \ln^2 M_p}}. $$

The second formula turns a measured overshoot into a measured damping ratio. Rise time is taken from 10% to 90% of the step,
settling time as the last exit from a ±2% band around the target; both are read from sampled responses by `step_metrics`.

Worked example, FL calf at the standing pose: $M_{33}$ = 0.01633 kg m² (`fundamental.inertia.M_ii`, 0.01 of it rotor
inertia). With the hand-set gains $k_p$ = 40, $k_d$ = 1, $\omega_n$ = 49.5 rad/s and $\zeta$ = (1 + 2)/(2√(40 × 0.01633)) =
1.86: the joint damping alone gives $\zeta$ = 1.24, so no positive $k_d$ makes this joint underdamped at this stiffness.
Placing the poles at $\omega_n$ = 30 rad/s, $\zeta$ = 0.3 needs $k_p$ = 14.7 N m/rad and $k_d$ = −1.71 N m s/rad: the
controller cancels most of the physical damping. Design B below does this to get a measurable overshoot.

### What MuJoCo integrates: the coupled, discrete loop

Two things separate the scalar model from the simulation. The leg's joints are coupled through the off-diagonal terms of
$M$, and MuJoCo's Euler step treats the joint damping implicitly while the controller's torque is explicit (module 05). For
the error vector $e$ of all joints, linearised at the target with constant $M$, one step of length $\Delta t$ is

$$ (M + \Delta t B)(v_{k+1} - v_k) = \Delta t\,(-K_p e_k - K_d v_k - B v_k), \qquad e_{k+1} = e_k + \Delta t\, v_{k+1}, $$

with $v = \dot e$ for a constant target. `discrete_step` iterates this; it keeps the coupling and the integrator and drops
only the configuration dependence of $M$, the velocity terms and friction.

### Gravity and friction offsets

Without gravity compensation the joint settles where the spring balances gravity:

$$ k_p\,(q_d - q_\infty) = g(q_\infty), $$

solved by the fixed-point iteration $q \leftarrow q_d - g(q)/k_p$, a contraction while $k_p$ exceeds the gravity stiffness
$\lVert\partial g/\partial q\rVert$. Adding $g(q)$ to the torque removes the offset exactly. Friction loss holds any
position where the spring torque is below $\tau_f$, so with friction the steady state is anywhere in

$$ |e_\infty| \le \tau_f / k_p . $$

### Cartesian impedance of a foot

With $p(q)$ the foot position in the base frame and $J = \partial p/\partial q$ (module 04),

$$ \tau = J^\top\left[K(p_d - p) + D(\dot p_d - J\dot q)\right] + g(q) + B\dot q . $$

At rest under an external force $F$ at the foot, the joint torques balance: $J^\top K(p_d - p) + J^\top F = 0$ (gravity and
damping cancel). For a non-singular $J$ this gives

$$ K\,(p - p_d) = F , $$

exactly, for any non-singular $J$: the foot is a spring of stiffness $K$ whatever the leg's configuration. Friction loss
holds up to $\tau_f$ on each joint, which the foot feels as a force $J^{-\top}\tau_f$. With $\tau_f = \pm$0.2 N m on all
three joints the worst case along axis $i$ is

$$ f_{f,i} = \tau_f \sum_j \left|(J^{-\top})_{ij}\right| , $$

which at the standing pose is 0.75, 1.40 and 1.81 N along x, y and z (`intermediate.friction_foot_force_pred_N`;
$J^{-\top}$ has entries up to 6.0 m⁻¹). Against $F$ = 10 N that is a stiffness error of up to 7.5, 14 and 18%.
For tracking, the foot's apparent mass is the operational-space inertia

$$ \Lambda(q) = \left(J M^{-1} J^\top\right)^{-1}, $$

and the choice $K = \Lambda_0\omega_n^2$, $D = 2\zeta\omega_n\Lambda_0$ with $\Lambda_0 = \Lambda(q_\text{stand})$ gives
the foot error the same poles as the joint designs near the standing pose. At the standing pose $\Lambda_0$ has diagonal
0.426, 0.487, 0.710 kg (`intermediate.opspace_inertia_kg`).

### Tracking error of each law

For one joint, PD with velocity reference, $\tau = k_p e + k_d \dot e$, on $I\ddot q + b\dot q = \tau$ gives

$$ I\ddot e + (k_d + b)\dot e + k_p e = I\ddot q_d + b\,\dot q_d , $$

so the reference's acceleration and velocity drive the error. With the poles of the design ($\omega_n$ = 30 rad/s, $\zeta$ =
1) and a 1.5 Hz reference ($\omega$ = 9.42 rad/s), $|E/Q_d| = |{-I\omega^2} + j b \omega| / |I(\omega_n^2 - \omega^2) + j2\zeta\omega_n I\omega|$.
For the calf this is |−1.45 + 18.8j| / |13.2 + 9.2j| = 1.17: the damping term $b\dot q_d$ is 13 times the inertial one,
and the error is as large as the motion. PD + gravity + damping (`validate.py` `tracking`, mode `pdgb`) raises the error
damping gain by $b$ and adds $b\dot q$:

$$ \tau = k_p e + (k_d + b)\,\dot e + g(q) + b\dot q = k_p e + k_d\,\dot e + g(q) + b\,\dot q_d , $$

so against PD + gravity its net change is the velocity feed-forward $b\dot q_d$. The poles stay where they were and the
damping term leaves the error equation, $I\ddot e + (k_d + b)\dot e + k_p e = I\ddot q_d$, so
$|E/Q_d| = I\omega^2 / |I(\omega_n^2 - \omega^2) + j2\zeta\omega_n I\omega|$ = 1.45 / |13.2 + 9.2j| = 0.09 for the calf.
Adding $b\dot q$ with $k_d$ unchanged would cancel the physical damping instead and leave a loop damping of
$k_d$ = 2 · 30 · 0.01633 − 2 = −1.02 N m s/rad on the calf, which is unstable. Computed torque removes the remaining
$I\ddot q_d$.

### Computed torque, fixed base

As in module 05, one RNEA call evaluates

$$ \tau = M(q)\,a_c + h(q, \dot q) + B\dot q + \Delta t\, B a_c, \qquad a_c = \ddot q_d + K_p e + K_d \dot e , $$

which leaves $\ddot e + K_d\dot e + K_p e = 0$ for every joint; the term $\Delta t B a_c$ cancels the implicit damping of
MuJoCo's step. Here $K_p = \omega_n^2$, $K_d = 2\zeta\omega_n$ with the same $(\omega_n, \zeta)$ as the joint PD designs.

### The standing robot: contact-consistent inverse dynamics

With the base free, $\nu = (v_b, \omega_b, \dot q) \in \mathbb{R}^{18}$ (module 05's native velocity), the four feet held,
$J_c(q) \in \mathbb{R}^{12\times18}$ their stacked point Jacobians and $f \in \mathbb{R}^{12}$ the world-frame ground forces,

$$ M\dot\nu + h = S^\top\tau + J_c^\top f, \qquad J_c\dot\nu + \dot J_c\nu = 0, \qquad S = [0_{12\times6}\ I_{12}] . $$

Split $J_c = [J_b\ J_j]$ (base and joint columns). Given desired joint accelerations $a_j$, the base acceleration that keeps
the feet best in place is the least-squares solution of $J_b a_b = -\dot J_c\nu - J_j a_j$ (12 equations, 6 unknowns;
exact when $a_j$ is consistent with fixed feet). With $r = M\dot\nu + h$ from one RNEA call, the six base rows contain no
$\tau$:

$$ J_b^\top f = r_b , \qquad \tau = r_j - J_j^\top f . $$

$J_b^\top$ is 6 × 12, so $f$ is fixed up to a 6-dimensional null space: forces that squeeze the feet against each other and
cancel on the base. The controller takes the minimum-norm member $f = (J_b^\top)^+ r_b$, which puts no internal squeeze on
the feet. At rest ($\nu = 0$, $a_j = 0$) this is gravity compensation for the standing robot (`static_torques`). With
$a_j = \ddot q_d + K_p e + K_d\dot e$ it is joint-space computed torque in contact (`stance_computed_torque`). Neither
imposes $f_z \ge 0$ or the friction cone; the experiment checks both afterwards.

## Implementation

| File | What | Equations |
|---|---|---|
| `control.py` `second_order`, `pd_gains`, `overshoot`, `zeta_from_overshoot`, `step_response`, `step_metrics` | the scalar joint model, pole placement, step metrics | joint PD section |
| `control.py` `discrete_step` | coupled linear loop as MuJoCo's Euler step integrates it | discrete loop section |
| `control.py` `gravity_offset`, `pd`, `pd_gravity` | PD, PD + $g(q)$ with $g$ from module 05's `Tree.gravity_torque`, the predicted offset | gravity section |
| `control.py` `impedance`, `opspace_inertia` | foot impedance with module 04's `Leg.fk` / `Leg.jacobian`, $\Lambda$ from module 05's CRBA | impedance section |
| `control.py` `computed_torque` | fixed-base computed torque by one RNEA call | computed-torque section |
| `control.py` `contact_jacobian`, `contact_bias`, `contact_consistent_id`, `static_torques`, `stance_computed_torque` | the standing robot | contact-consistent section |
| `validate.py` | experiments, references (scipy step responses, `qfrc_bias`, module 05's KKT), figures, video | |

Design choices and their reason:

- Every controller is a function of the measured state and returns 12 torques, so `sim.run` drives all of them at the 2 ms
  physics step without a wrapper. The state is MuJoCo's (ground truth); module 11 covers estimating it.
- All fixed-base tracking laws are tuned to the same poles at the standing pose ($\omega_n$ = 30 rad/s, $\zeta$ = 1). The
  differences in tracking error then come from the model terms each law uses, not from different gains.
- The damping term $B\dot q$ is part of every law that has a model. Design B and the PD tracking gains come out with
  negative $k_d$ because the MJCF damping is larger than the damping the poles ask for; the total damping $k_d + b$ is positive.
- `contact_jacobian` computes the body Jacobians once and forms the four point Jacobians from them, instead of calling
  `Tree.point_jacobian` four times; each call of that recomputes the whole tree. `contact_bias` does the same for
  $\dot J_c\nu$ (equal to `Tree.point_bias_acceleration` to 1e-12, asserted in `test_control.py`) and skips the pass at rest.
- The standing-robot reference is module 04's closed-form IK of each foot, held at its world position, in a moving base
  frame. Its derivatives are central differences with $h$ = 1 ms.

## Experiment

```bash
.venv-modules/bin/python modules/m07_control/validate.py              # 176 s at load average 45 (start) to 22 (end); writes results.json, figures/, media/
.venv-modules/bin/python -m pytest -q modules/m07_control              # 7 tests, shorter runs, same thresholds; 15 s at load average 3.7
.venv-modules/bin/python modules/m07_control/break_it.py              # 2.5 s; two sign errors on purpose, adds `break_it` to results.json (Pitfalls and checks)
.venv-modules/bin/python modules/m07_control/break_it.py --split-only # under 1 s; adds only `break_it.jtf_sign_split`, the torque split at Q_STAND
```

| Level | Setup | Measured |
|---|---|---|
| Fundamental | base welded at 0.6 m, legs hanging; each FL joint steps by 0.2 rad from the standing pose under PD + $g(q)$, 1 s; gains A ($k_p$ 40, $k_d$ 1 on every joint) and B (poles at 30 rad/s, $\zeta$ 0.3 from $M_{ii}$); friction loss off and on | rise, overshoot, settling, final error; $\zeta$ from the overshoot; against the scalar model (scipy `signal.step`) and the coupled discrete model |
| Fundamental | gains A, hold the standing pose 2 s, PD and PD + $g(q)$, friction loss off | steady offset against the fixed-point prediction; $g(q)$ against MuJoCo's `qfrc_bias` at zero velocity on 200 random poses (seed 7) |
| Intermediate | FL foot impedance $K$ = 400 N/m isotropic, $D$ = 40 N s/m, other feet the same; ±10 N at the foot centre along x, y, z, 0.8 s each | stiffness matrix from the 6 end displacements (mean of the last 0.1 s), least squares |
| Intermediate | FL foot circle, radius 5 cm, 1.5 Hz, x-z plane about the standing foot, radius ramped in over 1 s, 4 s; 5 laws at $\omega_n$ = 30 rad/s, $\zeta$ = 1; friction loss off and on | foot-centre error (MuJoCo) against the reference, RMS and max for $t$ > 1 s |
| Advanced | robot on the floor: `place_on_ground`, 0.5 s of stance computed torque holding the standing pose, then 5 s of base motion with the feet fixed: height −4 cm (1 − cos) at 1 Hz, pitch ±0.12 rad at 0.7 Hz, roll ±0.08 rad at 0.5 Hz, ramped in over 1 s | base position and attitude error, joint error, foot slip, MuJoCo foot forces, for PD (60 / 2), PD + static torques, computed torque ($\omega_n$ 20 rad/s); plus computed torque without friction loss, at $\omega_n$ = 40 rad/s, and with the foot spheres shrunk from 22 to 2 mm (same centres) |
| Advanced | `sim.stand` 1 s, friction loss off | static torques fed to module 05's `contact_kkt` at zero velocity; 2 s hold with PD and PD + static torques |

## Validation

All thresholds were written into `validate.py` before its first run and none has been changed. 22 of 22 checks pass
(`passed`); module status: verified. `test_control.py` asserts every threshold on shorter runs (`test_every_threshold_is_tested` fails if one is
left out).

![The control laws compared in this module](figures/control_laws.png)

### Fundamental: joint PD and gravity compensation

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| closed-form overshoot vs scipy step response, $\zeta$ = 0.1 to 0.9 | 1.4e-10 | < 1e-4 | `overshoot_formula_vs_scipy_max` |
| $g(q)$ (module 05 RNEA) vs MuJoCo `qfrc_bias`, 200 poses | 1.3e-15 N m | < 1e-9 N m | `gravity_torque_vs_mujoco_max_Nm` |
| design B: $\zeta$ from measured overshoot vs predicted 0.3, worst of 3 joints, friction loss off | 2.9% | < 10% | `stepB_zeta_rel_err_max` |
| design B: overshoot, measured vs predicted 37.2% | 1.2 points | < 5 points | `stepB_overshoot_abs_err_max` |
| rise time, measured vs scalar model, 6 steps | 7.6% | < 10% | `step_rise_rel_err_max` |
| settling time, measured vs coupled discrete model, 6 steps (scalar model: 41%, `step_settling_scalar_rel_err_max`) | 0.50% | < 30% | `step_settling_rel_err_max` |
| coupled discrete model vs MuJoCo, whole response, 6 steps | 0.63 mrad | < 2 mrad | `step_discrete_model_max_err_rad` |
| friction loss on: final error × $k_p$ / $\tau_f$, 6 steps | 0.70 | ≤ 1 | `step_friction_final_over_deadband_max` |
| PD without gravity: steady offset vs fixed-point prediction | 3.6e-15 rad | < 1e-4 rad | `gravity_offset_pred_err_max_rad` |
| PD + $g(q)$: steady offset | 7.8e-18 rad | < 1e-4 rad | `gravity_comp_offset_max_rad` |

![Step responses](figures/step_response.png)

In design B the measured damping ratios are 0.296, 0.307 and 0.291 for hip, thigh and calf against 0.30
(`fundamental.steps.B_*.nofriction.zeta_from_overshoot`); the rise times are 0.0457, 0.0457 and 0.0474 s against 0.0441 s.
Design A is overdamped on every joint ($\zeta$ 1.29, 1.36, 1.86), and the scalar model gets its rise and settling times to
within 0.8% (settling 0.78, 0.77 and 0.72%, rise 0.50, 0.49 and 0.47%). The coupled discrete model (violet circles) lies
on the grey MuJoCo curve in every panel; the bottom row plots their difference, at most 0.63 mrad
(`step_discrete_model_max_err_rad`). With friction loss the
joints stop short of the target by up to 70% of the deadband $\tau_f/k_p$, and the friction lowers the overshoot (B hip: 34%
against 38%).

![Gravity offset](figures/gravity_offset.png)

Holding the standing pose with $k_p$ = 40, the hanging leg sags by −26.1, −10.8 and +6.8 mrad (hip, thigh, calf;
`fundamental.gravity.pd_offset_rad`); the fixed-point prediction gives the same numbers to 3.6e-15 rad. The gravity torques
at the pose are 1.06, 0.44 and −0.27 N m (`g_stand_Nm`). With $g(q)$ added the offset is zero to rounding.

### Intermediate: impedance and tracking

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| static stiffness of the FL foot, max element error / 400 N/m, friction loss off | 4.1e-4 | < 0.01 | `imp_stiffness_rel_err_max` |
| computed torque, foot RMS error, friction loss off | 0.81 mm | < 1 mm | `track_ct_rms_mm_nofriction` |
| PD + gravity RMS / computed torque RMS, friction loss off | 60.2 | ≥ 3 | `track_pdg_over_ct_nofriction` |
| computed torque, foot RMS error, friction loss on | 2.81 mm | < 5 mm | `track_ct_rms_mm_friction` |
| PD + gravity RMS / computed torque RMS, friction loss on | 17.6 | ≥ 2 | `track_pdg_over_ct_friction` |

![Impedance stiffness](figures/impedance_stiffness.png)

Without friction loss the measured stiffness matrix has diagonal 400.16, 400.12, 400.07 N/m and off-diagonal terms below
0.09 N/m (`intermediate.stiffness_nofriction.K_measured_N_per_m`). With friction loss the diagonal reads 430, 458 and 476 N/m
(7.4, 14.5 and 18.9% above $K$) and the largest off-diagonal term is 76 N/m (19% of $K$). The worst-case friction forces of
the theory section, 0.75, 1.40 and 1.81 N against 10 N, predict 7.5, 14.0 and 18.1% per axis: the diagonal errors sit at
that worst case, as expected when each push drives all three joints against their friction. The 0.5 and 0.8 points by which
y and z exceed it were not traced further; the estimate is first order in $\tau_f/F$ and the measured $K$ is the inverse of
a fitted compliance, so the off-diagonal errors feed into the diagonal.

[Video: FL foot under impedance, ±10 N pushes along x, y and z, friction loss on](media/impedance_push.mp4)

![Impedance push](media/impedance_push.png)

| Law | RMS, friction loss off | RMS, friction loss on | max, friction loss off |
|---|---|---|---|
| PD | 49.3 mm | 49.9 mm | 68.8 mm |
| PD + gravity | 48.9 mm | 49.5 mm | 62.4 mm |
| PD + gravity + damping ($b\dot q_d$ feed-forward) | 5.84 mm | 6.04 mm | 7.20 mm |
| impedance | 7.19 mm | 8.10 mm | 10.7 mm |
| computed torque | 0.81 mm | 2.81 mm | 0.86 mm |

(`intermediate.tracking.*`, foot circle of radius 50 mm, $t$ > 1 s.) The order follows the error equation of the theory
section. Gravity compensation changes little here: the hanging leg's gravity torques are about 1 N m and the motion is fast.
Cancelling the joint damping removes 88% of the error, as predicted from $b\dot q_d \gg I\ddot q_d$. Impedance cancels
damping and gravity but has no acceleration feed-forward, so it ends near PD + gravity + damping. Computed torque removes the
inertial term and is 7 times better again; with friction loss it is limited by the friction it does not model.

![Foot tracking](figures/foot_tracking.png)

[Video: computed torque, FL foot circle, friction loss on](media/leg_tracking.mp4)

![Leg tracking](media/leg_tracking.png)

### Advanced: the standing robot

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| static torques into module 05's KKT solve: max acceleration | 1.6e-13 | < 1e-9 | `stance_static_kkt_acc_max` |
| static torques into module 05's KKT solve: contact forces vs min-norm forces | 1.4e-14 N | < 1e-8 N | `stance_static_kkt_force_err_max_N` |
| hold, friction loss off: joint RMS error, PD / PD + static torques | 1.5e5 | ≥ 5 | `stance_hold_pd_over_pdg` |
| computed torque, base position RMS error, friction loss on | 1.52 mm | < 5 mm | `stance_ct_base_rms_mm` |
| PD RMS / computed torque RMS, base position | 21.3 | ≥ 3 | `stance_pd_over_ct_base_rms` |
| computed torque, foot centre horizontal shift, max | 3.47 mm | < 5 mm | `stance_ct_foot_slip_max_mm` |
| computed torque, smallest foot normal force (MuJoCo) | 31.6 N | > 0 N | `stance_ct_min_normal_force_N` |

The static torques hold the robot: in the 2 s hold without friction loss the joint error is 4.2e-7 rad RMS with them and
0.064 rad with PD 60 / 2 alone, where the base sinks 19.6 mm (`advanced.hold`). The min-norm forces carry 33.35 N on each
front foot and 41.24 N on each rear foot, 1.0000 of the weight, with tangential components below 0.005 N
(`advanced.static_forces_N`).

| Law, friction loss on | base position RMS | base height RMS | attitude RMS | joint RMS |
|---|---|---|---|---|
| PD 60 / 2 | 32.5 mm | 22.5 mm | 1.41° | 0.070 rad |
| PD + static torques | 5.05 mm | 4.12 mm | 0.97° | 0.020 rad |
| computed torque, $\omega_n$ 20 rad/s | 1.52 mm | 1.04 mm | 1.08° | 0.014 rad |
| computed torque, $\omega_n$ 40 rad/s | 1.18 mm | 0.29 mm | 0.30° | 0.0042 rad |
| computed torque, $\omega_n$ 20 rad/s, friction loss off | 1.27 mm | 0.37 mm | 0.17° | 0.0034 rad |
| computed torque, $\omega_n$ 20 rad/s, 2 mm foot spheres | 1.20 mm | 1.03 mm | 1.09° | 0.014 rad |

(`advanced.tracking.*`, $t$ > 1 s after settling.) Under computed torque the normal forces stay between 31.6 and about 43 N and the
largest tangential-to-normal ratio is 0.068 against the foot friction coefficient 0.8, so the unimposed cone holds.

![Standing robot tracking](figures/stance_tracking.png)

[Video: computed torque on the standing robot, base height, pitch and roll, friction loss on](media/stance_ct.mp4)

![Standing robot](media/stance_ct.png)

## Failure analysis

### The settling time was compared with a model that leaves out what MuJoCo does (fixed)

What was wrong: `step_settling_rel_err_max` compared the measured settling time with the scalar model
$I\ddot e + (k_d + b)\dot e + k_p e = 0$ and read 0.41 against 0.30. The worst joint was the B calf, which settles in
0.532 s where the scalar model says 0.376 s. The simulation was right and the prediction was incomplete: the coupled
discrete model, which integrates the same linear loop the way MuJoCo's Euler step does, gives 0.534 s for the calf
(`fundamental.steps.B_calf.nofriction.discrete_model_metrics`). Two terms separate the models. (1) The step is explicit in the PD
force and implicit in the joint damping, $(M + \Delta t\,B)(v^+ - v) = \Delta t(-K_p e - K_d v - B v)$, so it damps
implicitly what the negative $k_d$ of design B removes explicitly and the loop is less damped than $\zeta$ = 0.3: with the
coupling removed and the step kept, the calf settles at 0.514 s and hip and thigh at 0.480 and 0.484 s, with overshoots of 39
to 41% (`discrete_decoupled_metrics`). (2) The off-diagonal terms of $M$ (0.004 kg m$^2$ against 0.016 to 0.034 on the
diagonal) shorten settling for hip and thigh and lengthen it for the calf; only the two together reproduce MuJoCo. A 2% band
also makes the settling time jump by half a period of $\omega_d$ (0.11 s at 30 rad/s, $\zeta$ 0.3) when a peak crosses the
band, so a model that is 10% off in damping can be 40% off in settling time. Comparing against a model that omits the coupling
and the step was therefore a measurement of the model, not of the controller.

How it was fixed: the check now compares the measured settling time with the coupled discrete model, the same model the
`step_discrete_model_max_err_rad` check already validates over the whole response. The threshold stays at 30%. Settling-time
error, worst of 6 steps: 41% against the scalar model before; 0.50% against the discrete model after (B calf 0.532 s
measured, 0.534 s predicted; B hip 0.402 and 0.404 s; B thigh 0.420 and 0.418 s). The scalar-model number is kept as
`step_settling_scalar_rel_err_max` (0.41) and a test asserts that it stays above 0.30, so the lesson is not lost: a scalar
model is good for rise time (7.6%) and overshoot, and not for the settling time of an underdamped loop with coupled joints.

### Joint damping, not gravity, dominates PD tracking

PD and PD + gravity track the circle with 49 mm RMS error on a 50 mm radius: the foot path in the tracking figure is a
tilted ellipse far from the circle. The cause is the $b\dot q_d$ term of the error equation, measured by switching it off:
PD + gravity + damping, the same poles with the feed-forward $b\dot q_d$ added ($k_d + b$ on $\dot e$ plus $b\dot q$, theory
section), reaches 5.84 mm. A controller tuned on this model with a
negative $k_d$ (design B, and the tracking gains of thigh and calf) relies on the MJCF damping being right; on hardware it
would inject energy if the true damping were lower.

### Friction loss sets the floor of every model-based law

Friction loss is the one torque none of the controllers models. It costs computed torque a factor of 3.5 on the fixed base
(0.81 to 2.81 mm), turns the 400 N/m foot spring into one with 19% element errors, and on the standing robot raises the
attitude error from 0.17° to 1.08°. The attitude error is a near-constant offset that appears within 0.5 s of the start
(figure, top right), where PD + static torques has the same size. It scales with the gains as a torque disturbance should:
doubling $\omega_n$ to 40 rad/s, four times the stiffness, lowers the attitude error to 0.30° (factor 3.6) and the joint
error from 0.0136 to 0.0042 rad (factor 3.2).

### The feet roll, the reference assumes they do not

The standing-robot reference holds each foot-sphere centre at its world position. A sphere that rolls moves its centre by
$r\,\Delta\theta$ with $r$ = 22 mm and $\Delta\theta$ the calf's pitch change. Under computed torque the centres shift by up
to 3.47 mm in x; the rolling prediction is 3.73 mm and the difference between the two is at most 1.59 mm
(`advanced.tracking.ct.rolling_pred_max_mm`, `foot_x_minus_rolling_max_mm`; figure, bottom right). Most of the foot shift is
rolling.

Whether the rolling also causes the base position error was tested with a point-like foot: the same computed-torque run with
the four foot spheres shrunk from 22 to 2 mm, centres unchanged (`advanced.tracking.ct_point_foot`). The foot shift falls
from 3.47 to 1.32 mm and the rolling prediction from 3.73 to 0.35 mm, but the base position RMS only from 1.52 to 1.20 mm.
Split into parts (`base_xy_rms_mm`, `base_z_rms_mm`), the horizontal error falls from 1.11 to 0.63 mm and the height error
stays at 1.04 and 1.03 mm. Rolling therefore causes about half of the horizontal base error and none of the height error.
The height error follows the friction loss and the gains (0.37 mm without friction loss, 0.29 mm at $\omega_n$ = 40 rad/s),
as the torque disturbance of the previous section would. The remaining 0.63 mm horizontal error is not isolated. The
1.32 mm foot shift that is left with 2 mm spheres points at the soft contact (hypothesis, not tested); a run with a stiffer
foot contact (smaller `solref` time constant) would test it, and the hypothesis fails if the horizontal error stays near
0.6 mm.

### Minimum-norm forces are not MuJoCo's forces

The contact forces of a four-legged stance are not unique. Standing still after `sim.stand`, MuJoCo's feet carry lateral
forces of ∓7.29 N (front) and ∓10.23 N (rear) that cancel on the base (`advanced.mujoco_forces_N`); the min-norm solution has
none. The vertical forces agree to 0.003 N, but the hip torques differ: −2.15 N m (min-norm) against −0.21 N m (MuJoCo) on
FL. Both are equilibria. Which internal force a real robot ends up with depends on how its feet were placed, and a controller
that wants a particular one has to choose it, for example with a QP over the friction cones.

### Other limits

- Computed torque on the fixed base reaches 0.81 mm against a 1 mm threshold. Module 05 measured the cause: semi-implicit
  Euler is first order, so the residual halves with the step.
- Every controller reads MuJoCo's state at the physics rate (500 Hz), with no delay, no sensor noise and no torque bandwidth.
- The standing laws impose no friction cone or $f_z \ge 0$; they hold here because the motion is gentle (normal forces stay
  above 31 N).

## Pitfalls and checks

### Sign and frame conventions

- The joint error is $e = q_d - q$, and every law adds torque along the joint axis of the MJCF. The gravity term $g(q) = h(q, 0)$
  is the torque the motor must supply to hold the leg, the same sign as MuJoCo's `qfrc_bias` at zero velocity
  ($M\ddot q + h = \tau$). A library that returns the generalised gravity force $-\partial U/\partial q$ instead gives the
  opposite sign, and adding it doubles the sag (break-it experiment below).
- $f$ is the force the ground applies to the foot, so the stance split is $\tau = r_j - J_j^\top f$. With $+J_j^\top f$ the
  legs pull the robot towards the floor.
- Module 05's floating-base velocity has the base linear velocity in the base frame; MuJoCo's `qvel[0:3]` has it in the world
  frame. Every standing-robot law here calls `from_mj_vel` first. At the start pose the base is level and the two agree, so
  the mistake only shows once the base has tilted.
- Joint vectors are FL, FR, RL, RR × hip, thigh, calf (`common.LEGS`, `common.JOINTS`). The hip axes of the left and right
  legs point the same way, so a symmetric load gives hip numbers of opposite sign: the hanging leg sags −26.1 mrad at FL and
  +26.1 mrad at FR, with equal thigh and calf values (`fundamental.gravity.pd_offset_rad`). Unequal magnitudes mean the
  order or a sign is wrong.

### Units

- $k_p$ in N m/rad, $k_d$ and $b$ in N m s/rad, $K$ in N/m, $D$ in N s/m, $M_{ii}$ in kg m², $\Lambda$ in kg. A gain tuned in
  degrees is 57.3 times too stiff when the code works in radians.
- The implicit-damping term $\Delta t\,B a_c$ has units s × N m s/rad × rad/s² = N m, the same as the torque it corrects;
  at $\Delta t$ = 2 ms and $b$ = 2 N m s/rad it is 0.004 N m per rad/s² of $a_c$.
- Check $k_d + b > 0$ on every joint before a run. Design B has $k_d$ = −1.71 N m s/rad on the calf and is stable only
  because $b$ = 2; on a joint whose real damping is lower the same gains add energy.

### What a healthy plot looks like, and a broken one

| Figure | Healthy | Broken, and the usual cause |
|---|---|---|
| `step_response` | design B overshoots about 37%, rings at $\omega_d$ = 28.6 rad/s (period 0.22 s); the violet discrete-model circles lie on the grey MuJoCo curve | a constant offset at the end: $g(q)$ missing or of the wrong sign; an oscillation that grows: $k_d + b < 0$ |
| `gravity_offset` | PD alone sags by tens of mrad, PD + $g(q)$ sits at zero | PD + $g(q)$ sags about twice as far as PD alone: the gravity sign |
| `foot_tracking` | computed torque draws the circle (0.81 mm RMS); PD draws a tilted ellipse (49 mm RMS) | an ellipse even with the model terms on: the velocity feed-forward $b\dot q_d$ is missing |
| `stance_tracking` | normal forces stay between 31.6 and 43 N, tangential/normal at most 0.068 | the base sinks centimetres and one normal force approaches zero: a sign in $J_j^\top f$ |

### Quick checks, in order

1. $g(q)$ against `qfrc_bias` at zero velocity: 1.3e-15 N m here (`gravity_torque_vs_mujoco_max_Nm`).
2. The hanging leg under PD alone sags to the fixed point of the theory section (3.6e-15 rad); under PD + $g(q)$ it does not
   move.
3. The standing min-norm forces sum to the weight: 2 × 33.35 + 2 × 41.24 = 149.18 N, `weight_ratio` 1.0000.
4. The static torques fed to module 05's KKT solve give zero accelerations (1.6e-13).
5. Only then close the loop on the standing robot, and compare its sag with the PD-alone hold (19.6 mm, 0.064 rad). A run that
   is worse than PD alone has a feed-forward term of the wrong sign.

### Break it on purpose: two sign errors

`break_it.py` makes each sign error once and predicts the result first (`break_it` in `results.json`).

Gravity sign. Holding the welded FL leg with $\tau = k_p e - k_d\dot q - g(q)$ in place of $+g(q)$, the steady state of
$M\ddot q + g(q) = \tau$ is

$$ g(q_\infty) = k_p\,(q_d - q_\infty) - g(q_\infty) \quad\Longrightarrow\quad \frac{k_p}{2}\,(q_d - q_\infty) = g(q_\infty), $$

which is the PD-alone fixed point with $k_p$ halved, so `gravity_offset(T, q_d, kp / 2)` predicts it. I ran it with gains A
($k_p$ = 40) and friction loss off. The leg settled at −51.3, −21.3 and +13.6 mrad (hip, thigh, calf) and the prediction
matched to 3.6e-15 rad (`gravity_sign.pd_minus_g_pred_err_max_rad`). That is 1.96, 1.97 and 2.00 times the PD-alone sag
rather than exactly 2, because the leg sags into a pose where gravity pulls differently and $g$ is not constant.

Contact-force sign. On the standing robot the static torques are $\tau = r_j - J_j^\top f$. Writing $+J_j^\top f$ changes the
feed-forward by $2J_j^\top f$, so the PD loop has to supply

$$ \tau_{\mathrm{PD}} = \left(r_j - J_j^\top f\right) - \left(r_j + J_j^\top f\right) = -2\,J_j^\top f , $$

against $r_j - J_j^\top f$ with no feed-forward at all. The two differ by the leg-gravity term $r_j$, the torque that holds the
legs' own weight, so "twice the PD-alone torque" holds only if $r_j = 0$. In general the ratio of the torques the PD must supply is

$$ \frac{\lvert 2\,(J_j^\top f)_i\rvert}{\lvert r_{j,i} - (J_j^\top f)_i\rvert}\ \text{per joint}, \qquad
\frac{\lVert 2\,J_j^\top f\rVert}{\lVert r_j - J_j^\top f\rVert}\ \text{over all 12} . $$

At `Q_STAND` on the ground (`break_it.py --split-only`, `jtf_sign_split`), FL has $r_j$ = (1.065, 0.439, −0.272) N m and
$J_j^\top f$ = (3.544, 0.046, −6.146) N m (hip, thigh, calf), so the static torques are (−2.48, 0.393, 5.875) N m. The thigh's
support torque nearly cancels: the PD supplies 0.393 N m without feed-forward and only 0.093 N m with the flipped term, a ratio
of 0.24. The ratio is 2.85 to 2.86 at the hips and 2.09 at the calves, and 2.22 over all 12 joints
(`flipped_over_pd_alone_torque_norm`). With the same $k_p$ on every joint, a decoupled linear model has joint error
$\tau_\mathrm{PD}/k_p$, so the RMS joint error scales with that norm, and the prediction is 2.22 times the PD-alone error, 0.142 rad.
I held the robot for 2 s with PD 60 / 2 and the flipped term (friction loss off): the joint error was 0.170 rad RMS, 2.66 times
PD alone, 1.20 times the linear prediction; the base height error 62.3 mm RMS, 3.18 times; the attitude error 5.0°; and the
smallest foot normal force fell to 2.1 N (`jtf_sign.*`). The remaining 20 % is plausibly the knees bending further, so that the
weight's moment about them grows with the bend (my inference, not separated). What surprised me is that the robot did not
collapse: the base height error was 62 mm RMS over the 2 s hold and all four feet stayed loaded (smallest normal force 2.1 N).
A smoke test that only checks "still upright after 2 s" passes this
bug, which is why the check list above compares the sag with the PD-alone number.

### Debugging order

Fixed base, one joint, gravity compensation, then the other joints; impedance with the static stiffness test before any
tracking; the standing robot last, first at rest (KKT check, hold) and only then moving. When a standing run looks wrong,
print the 12 torques of one tick next to `static_torques` at the same state: a sign error shows as torques of the right size
and the wrong sign on all four knees.

### What it means for the rest of the robot

The trunk of the Gazebo Go2 sits 1.6 to 1.8 cm below CHAMP's commanded height in [chapter 7](../../docs/07-make-it-walk.md),
Task 4.4, and its only feedback is a joint PID. In MuJoCo, PD 60 / 2 without a model term sinks the base 19.6 mm, and the
static torques of this module remove it (`advanced.hold`). The gains of the two simulators differ, so the similar size is a
pointer, not a proof. The same split $\tau = r_j - J_j^\top f$, with forces from a QP instead of the minimum norm, is the
output stage of module 08's balance controller and of module 10's MPC, so a sign error here travels into both.

## References

- B. Siciliano, L. Sciavicco, L. Villani, G. Oriolo, *Robotics: Modelling, Planning and Control*, Springer, 2009: ch. 8
  (PD control with gravity compensation, inverse dynamics control), ch. 9 (compliance and impedance control).
- K. M. Lynch and F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017, ch. 11
  (computed-torque control, task-space motion control, impedance control).
- N. Hogan, "Impedance control: an approach to manipulation", Parts I to III, *ASME Journal of Dynamic Systems, Measurement,
  and Control*, 107(1), 1985.
- O. Khatib, "A unified approach for motion and force control of robot manipulators: the operational space formulation",
  *IEEE Journal of Robotics and Automation*, 3(1), 1987 (the operational-space inertia $\Lambda$).
- L. Righetti, J. Buchli, M. Mistry, S. Schaal, "Inverse dynamics control of floating-base robots with external constraints:
  a unified view", ICRA, 2011 (inverse dynamics with contact constraints and the freedom in the contact forces).
- K. Ogata, *Modern Control Engineering*, Prentice Hall (transient-response specifications of a second-order system:
  rise time, peak overshoot, settling time).
- R. Featherstone, *Rigid Body Dynamics Algorithms*, Springer, 2008, ch. 5 (RNEA), through module 05.
- E. Todorov, T. Erez, Y. Tassa, "MuJoCo: a physics engine for model-based control", IROS, 2012; MuJoCo documentation,
  Computation chapter (implicit damping in the Euler integrator, friction loss).
- MuJoCo Menagerie, `unitree_go2` model (inertias, armature, joint damping 2 N m s/rad, friction loss 0.2 N m).
