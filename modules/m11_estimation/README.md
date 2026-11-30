# Module 11 · State estimation: leg odometry, a contact-aided EKF and the invariant EKF

## Objective

A legged robot has to know its own velocity and attitude hundreds of times a second, from sensors it carries: a gyro, an
accelerometer, twelve joint encoders and some sense of which feet are on the ground. This module builds the three
estimators that do this on the Go2, runs them on module 09's trot in MuJoCo, and scores them against the simulator's ground
truth.

| Level | What is built | What is measured |
|---|---|---|
| Fundamental | the stance-foot velocity $R^\top v = -\omega\times f(q) - J(q)\dot q$, a rolling-foot correction, leg odometry by dead reckoning, Umeyama alignment, ATE and RPE | the formula against MuJoCo's foot velocity; how the soft MuJoCo foot moves in stance; an error budget of leg odometry, one factor at a time |
| Intermediate | an error-state EKF with IMU propagation, foot positions as states and online gyro and accelerometer biases, in the style of Bloesch et al. (2012) | Jacobians against finite differences; ATE, velocity and tilt error, bias convergence and NEES over 8 noise seeds; what happens when the IMU is decimated wrongly and when the contact noise is mistuned |
| Advanced | the contact-aided invariant EKF of Hartley et al. (2020) on $SE_6(3)$, a chi-square slip detector | log-linearity of the invariant error; observability of both filters; convergence from 30° attitude errors; slip detection on a low-friction stretch |

The scan-registration step of the ROS stack's lidar odometry, the exteroceptive half of state estimation, is written up
separately in [m11_state_estimation](../m11_state_estimation/README.md).

After this module a reader can derive and implement both filters, read a NEES plot, tell which states a legged robot can and
cannot estimate from its own sensors, and recognise the three modelling errors that dominated here: a foot that rebounds
after touchdown, a foot that rolls, and impacts aliased by sampling.

## Prerequisites

- [Module 00](../m00_math/README.md): SO(3) exponential and logarithm, skew matrices, the left and right Jacobians
  $J_l$, $J_r$ (`rotations.py`, `lie.py`).
- [Module 04](../m04_kinematics/README.md): `Leg.fk`, `Leg.jacobian` and `Leg.frames` (joint origins and axes); this module
  uses them unchanged.
- [Module 06](../m06_sensors/README.md): the IMU noise model (white noise $N$, bias random walk $K$, quantisation), the
  14-bit encoder with backward-difference rate, the foot-force hysteresis detector, and the sensor sites in `build_model()`.
- [Module 09](../m09_locomotion/README.md): the trot controller. It reads the simulator state; the estimators here run
  alongside it and do not close the loop (a closed loop is the next step, see below).
- Maths: Gaussian random vectors and covariance propagation $\mathrm{Cov}(Ax) = A\,\mathrm{Cov}(x)A^\top$, the Kalman update,
  the chi-square distribution, a singular value decomposition.
- Tutorial: [chapter 9](../../docs/09-state-estimation.md) builds the ROS 2 stack's lidar-inertial EKF in Gazebo and shows
  why CHAMP's leg odometry fails there; this module builds the leg-based estimators that chapter leaves out.

## Theory

### The picture to keep

A foot in stance is a landmark the robot carries on the end of its leg. While it is down, it does not move in the world, and
the joint encoders say exactly where it is relative to the body. So the legs measure the body's motion relative to a few
points that are fixed for 0.2 s and then replaced. The IMU measures the body's motion relative to inertial space, with
drifting biases. Each sensor fills the other's gap: the legs cannot see gravity or anything between steps, the IMU cannot
stop its own velocity from drifting. Everything below is this sentence written carefully enough that a computer can do it.

Two things this picture leaves out turned out to dominate the errors on the simulated Go2, and most of this module is about
them: the "fixed" foot is a soft rubber-like sphere that rebounds and rolls, and the sensors are sampled, which aliases the
foot impacts.

### Frames and notation

World frame $W$ with $z$ up, gravity $g = (0, 0, -9.81)$ m/s². The body frame $B$ is the IMU frame: the `imu` site of
`go2.xml`, aligned with the base and offset from the base origin by $r_{imu} = (-0.0256, 0, 0.0423)$ m (`Legs.r_imu`).
$R \in SO(3)$ maps body to world, $p$ and $v$ are the IMU position and velocity in $W$, $\omega$ the body angular velocity in
$B$. Leg $i$ has joint angles $q_i \in \mathbb R^3$ (hip, thigh, calf). $f_i(q_i) \in \mathbb R^3$ is the foot-sphere centre
in $B$ (module 04's `Leg.fk` minus $r_{imu}$) and $J_i = \partial f_i / \partial q_i$ its $3\times3$ Jacobian. $d_i$ is the
world position of a stance foot. $[a]_\times$ is the skew matrix with $[a]_\times b = a \times b$; $\mathrm{Exp}$ and
$\mathrm{Log}$ are the SO(3) exponential and logarithm of module 00.

### The stance-foot velocity

The foot's world position is the body position plus the rotated leg vector:

$$ d_i = p + R\,f_i(q_i). $$

Differentiate in time. $\dot R = R[\omega]_\times$ (body-frame angular velocity, module 00) and
$\dot f_i = J_i \dot q_i$ (chain rule), so

$$ \dot d_i = v + R[\omega]_\times f_i + R J_i \dot q_i = v + R\,(\omega \times f_i + J_i \dot q_i). $$

If the foot does not move, $\dot d_i = 0$. Multiply by $R^\top$:

$$ \boxed{\;R^\top v = -\,\omega \times f_i(q_i) - J_i(q_i)\,\dot q_i\;} $$

Units: rad/s × m and m/rad × rad/s, both m/s. The right side needs no orientation, no position and no integration: one gyro
sample and one leg give the body velocity in body coordinates. With several feet down, each gives its own estimate.

The identity before setting $\dot d_i = 0$, $R^\top v = R^\top \dot d_i - \omega \times f_i - J_i \dot q_i$, is exact for any
foot, in contact or not. `identity_check` evaluates it on the whole course log with MuJoCo's own foot-sphere velocity
(`mj_objectVelocity`) in place of $\dot d_i$; that tests module 04's FK and Jacobian, the IMU lever arm and the frame
conventions together.

**Worked example** (course log, $t$ = 2.124 s, FL in its settled stance with 61.1 N on it; `results.json` key
`worked_example`, values rounded):

| quantity | value |
|---|---|
| $q_{FL}$ | (−0.054, 0.870, −1.702) rad |
| $\dot q_{FL}$ | (0.249, 1.440, −0.225) rad/s |
| $f_{FL}$ | (0.212, 0.127, −0.329) m |
| $\omega$ | (−0.466, 0.031, 0.024) rad/s |
| $-\omega \times f$ | (0.013, 0.149, 0.066) m/s |
| $-J\dot q$ | (0.374, −0.074, −0.065) m/s |
| sum: leg estimate of $R^\top v$ | (0.387, 0.075, 0.001) m/s |
| MuJoCo truth $R^\top v$ | (0.410, 0.077, −0.012) m/s |
| MuJoCo FL sphere-centre velocity (world) | (0.023, 0.002, −0.013) m/s |

Three lessons sit in this one row. The thigh rate of 1.44 rad/s through a 0.28 m lever ($J_{12}$ = −0.282 m) gives most of
the forward speed. The roll rate of −0.466 rad/s, which a trot produces every step, contributes 0.149 m/s sideways through
$-\omega \times f$; drop that term and the lateral velocity is wrong by twice its true value. And the estimate is 0.023 m/s
short in $x$: MuJoCo says the FL sphere centre is itself moving forward at 0.023 m/s at that instant. The foot is not still.

### The rolling foot

The Go2 foot is a sphere of radius 22 mm on the end of the calf. When the calf pitches during stance, a sphere that does not
slip rolls, and its centre moves. Take the contact point $c$ at distance $r$ below the centre along the ground normal $n$.
No slip means the material point at $c$ has zero velocity:

$$ 0 = \dot d_i + \Omega \times (c - d_i) = \dot d_i - r\,\Omega \times n \quad\Rightarrow\quad \dot d_i = r\,\Omega \times n, $$

where $\Omega$ is the calf's angular velocity, the body rate plus the joint rates about their axes $z_j$ (module 04's
`Leg.frames`): $\Omega_B = \omega + \sum_j z_j \dot q_j$. In body coordinates with $n_B = R^\top e_z$, the stance-foot
model becomes

$$ R^\top v = -\,\omega \times f_i - J_i \dot q_i + r\,\Omega_B \times n_B . $$

In the worked example $\Omega_B$ = (−0.218, 1.244, −0.042) rad/s, and with the fitted $r$ = 12.5 mm the term adds
(0.016, 0.003, 0) m/s (`worked_example.v_roll`), which closes two thirds of the 0.023 m/s gap. Sign check: in forward walking the calf pitches positive about $y$ during stance,
$\Omega \times e_z$ points along $+x$, so the centre rolls forward and a point-foot model reads the body speed low. The
effective $r$ is not the 22 mm radius: MuJoCo's soft contact lets the sphere sink about 13 mm, and the friction acts at a
point inside the overlap. `rolling_fit` therefore fits $r$ by least squares on a separate calibration trot. On that trot it
removes 29 % of the settled-stance foot xy speed rms, but that is in-sample. Applied unchanged to the course log, which it
was not fitted on, the same $r$ removes 33 % (22.1 → 14.9 mm/s, `rolling_speed_reduction_course`), so the fit carries over
to turning and sideways walking.

### Dead reckoning

Leg odometry integrates the mean of the stance-foot velocities with the gyro attitude:

$$ R_{k+1} = R_k\,\mathrm{Exp}\big((\tilde\omega_k - b_g)\,\Delta t\big), \qquad
p_{k+1} = p_k + R_k\,\bar v_{B,k}\,\Delta t . $$

With no foot in stance the horizontal velocity is held and the vertical one set to zero (gravity has reversed the true vertical
velocity by the time the next foot lands). Optionally each foot's velocity gets the soft foot's vertical term, $V_i \leftarrow V_i -
\kappa\,\dot F_{z,i}\,R^\top e_z$ with $\kappa$ fitted on the calibration trot (Failure analysis, height).

A constant velocity error $\delta v$ grows the position error linearly, $\delta p = \delta v\,t$; a yaw error $\delta\psi$
turns a path of length $s$ into a lateral error of about $s\,\delta\psi$; white velocity noise grows it as $\sqrt t$. Nothing
ever pulls the position back. This is the baseline every filter must beat, and the place to find modelling errors, because
there is no filter to hide them.

### IMU model

The gyro and accelerometer (module 06) read

$$ \tilde\omega = \omega + b_g + n_g, \qquad \tilde a = R^\top(\dot v - g) + b_a + n_a, \qquad \dot b_g = n_{bg},\ \dot b_a = n_{ba}, $$

with white densities $N_g$ = 1.0e-4 rad/s/√Hz, $N_a$ = 1.0e-3 m/s²/√Hz and random-walk densities $K_g$ = 2.0e-5, $K_a$ =
1.0e-4 (module 06's configured MEMS values). Over one sample of length $\Delta t$ the white noise has variance $N^2/\Delta t$;
the bias random walk adds $K^2\Delta t$. Exact integration with the input held over the sample gives

$$ R^+ = R\,\mathrm{Exp}(\omega\Delta t), \quad v^+ = v + (R a + g)\Delta t, \quad p^+ = p + v\Delta t + \tfrac12 (R a + g)\Delta t^2, $$

$a = \tilde a - b_a$, $\omega = \tilde\omega - b_g$ (the rotation inside the sample is ignored for $v$ and $p$; at 250 Hz and
1 rad/s that is a 4 mrad rotation).

What the held input should be matters. A 250 Hz IMU on a 500 Hz simulation can either keep every second accelerometer sample
or average the two. Picking samples is wrong on a legged robot: touchdown impacts last a few milliseconds, the trot period
(0.4 s, 200 physics steps) is an even number of steps, so every impact lands on the same sample parity and the picked
samples carry a systematic error. On the course log the world-frame vertical acceleration averages −0.066 m/s² over even
samples and +0.093 m/s² over odd ones (`acc_world_z_mean_even`, `_odd`), against a true mean change of velocity of 0.003
m/s² (`dvz_over_T`). Averaging (what an IMU's internal delta-velocity output does) is `decimate(..., 'mean')`; the failure case
below shows what picking does to the bias estimate.

### The contact-aided EKF (Bloesch et al. 2012 style)

State: $x = (p, v, R, d_1, \dots, d_4, b_g, b_a)$, 27 error dimensions. The foot positions are states: when a foot touches
down it is added at the position the legs say, while it stays down it is a fixed landmark, and when it lifts it is dropped.
The measurement is the leg's forward kinematics, the foot seen from the body:

$$ y_i = f_i(\tilde q_i) = R^\top (d_i - p) + n_{y}, \qquad
\mathrm{Cov}(n_y) = \sigma_q^2 J_i J_i^\top + \sigma_{fk}^2 I . $$

$\sigma_q$ = 1.1e-4 rad is the 14-bit encoder's quantisation sd ($2\pi/2^{14}/\sqrt{12}$, module 06) and $\sigma_{fk}$ = 4 mm
covers what the model leaves out (foot compliance, link flex on hardware).

Error state. The true state is the estimate "plus" an error: $p = \hat p + \delta p$, $v = \hat v + \delta v$,
$R = \hat R\,\mathrm{Exp}(\delta\theta)$ (attitude error in the body frame), $d_i = \hat d_i + \delta d_i$,
$b = \hat b + \delta b$.

Propagation. Substitute into the integration step and keep first-order terms. With
$\omega = \hat\omega - \delta b_g - n_g$ ($\hat\omega = \tilde\omega - \hat b_g$):

$$ \hat R\,\mathrm{Exp}(\delta\theta^+) = \hat R\,\mathrm{Exp}(\delta\theta)\,\mathrm{Exp}\big((\hat\omega - \delta b_g - n_g)\Delta t\big). $$

Using $\mathrm{Exp}(a + b) \approx \mathrm{Exp}(a)\,\mathrm{Exp}(J_r(a)\,b)$ and moving $\mathrm{Exp}(\delta\theta)$ through
$\mathrm{Exp}(\hat\omega\Delta t)$ (adjoint of SO(3)):

$$ \delta\theta^+ = \mathrm{Exp}(-\hat\omega\Delta t)\,\delta\theta - J_r(\hat\omega\Delta t)\,\Delta t\,(\delta b_g + n_g). $$

For velocity, $R a \approx \hat R (I + [\delta\theta]_\times)(\hat a - \delta b_a - n_a) \approx \hat R\hat a - \hat R[\hat a]_\times
\delta\theta - \hat R\,\delta b_a - \hat R n_a$, so

$$ \delta v^+ = \delta v - \hat R[\hat a]_\times\Delta t\;\delta\theta - \hat R\Delta t\;\delta b_a - \hat R\Delta t\; n_a, \qquad
\delta p^+ = \delta p + \Delta t\,\delta v - \tfrac12 \hat R[\hat a]_\times\Delta t^2\,\delta\theta - \tfrac12\hat R\Delta t^2\,\delta b_a, $$

and the foot and bias errors are random walks, $\delta d_i^+ = \delta d_i + \hat R\,\Delta t\,n_{d}$ (a stance foot may creep;
$n_d$ has density $\sigma_d$ = 0.03 m/s/√Hz, a tuning value discussed below) and $\delta b^+ = \delta b + \Delta t\,n_b$.
These rows are `QEKF.predict`'s matrix `F`; `jacobian_checks` compares them against propagating a perturbed state.

Measurement Jacobian. With $\hat h = \hat R^\top(\hat d_i - \hat p)$ and $R^\top = \mathrm{Exp}(-\delta\theta)\hat R^\top \approx
(I - [\delta\theta]_\times)\hat R^\top$:

$$ h = \hat h + \hat R^\top(\delta d_i - \delta p) - \delta\theta \times \hat h
     = \hat h + \hat R^\top(\delta d_i - \delta p) + [\hat h]_\times\,\delta\theta , $$

so $H_p = -\hat R^\top$, $H_{d_i} = \hat R^\top$, $H_\theta = [\hat h]_\times$. Units: $\hat h$ is in metres and
$\delta\theta$ in radians, so $[\hat h]_\times\delta\theta$ is in metres, as $y$ is.

Touchdown. A new foot is placed at $\hat d_i = \hat p + \hat R y_i$. Its error is
$\delta d_i = \delta p + R y_i - \hat R y_i + \hat R n_y \approx \delta p - \hat R[y_i]_\times\delta\theta + \hat R n_y$,
a linear map $A$ of the existing error plus noise. The new rows and columns of $P$ are $A P$ and the new diagonal block
$A P A^\top + \hat R\,\mathrm{Cov}(n_y)\hat R^\top$ (`QEKF.touchdown`). Lift-off needs nothing: the slot is overwritten at
the next touchdown, which is the same as marginalising it out.

Update. Stack the stance feet, $S = HPH^\top + N$, $K = PH^\top S^{-1}$, $\delta\hat x = K(y - \hat h)$, inject the
correction into the estimate and update $P$ in Joseph form, $P = (I - KH)P(I-KH)^\top + KNK^\top$, which stays symmetric
positive definite in floating point where $(I-KH)P$ does not.

Worked numbers. In the worked example $\hat h = f_{FL}$ = (0.212, 0.127, −0.329) m, so

$$ H_\theta = [\hat h]_\times = \begin{pmatrix} 0 & 0.329 & 0.127 \\ -0.329 & 0 & -0.212 \\ -0.127 & 0.212 & 0 \end{pmatrix} \text{m}. $$

A 1° (17.5 mrad) roll error moves the predicted foot by (0, −5.8, −2.2) mm, about the size of $\sigma_{fk}$: one foot
measurement resolves attitude to about a degree, and the filter gets up to 250 of them a second per anchored foot.

### What the legs and the IMU cannot tell

Two motions of the whole world leave every measurement unchanged. Shift everything by $t$: $p \to p + t$, $d_i \to d_i + t$;
$R^\top(d_i - p)$ does not change and the IMU does not see position. Rotate everything about the vertical by $\alpha$:
$R \to R_z(\alpha)R$, $p, v, d_i \to R_z(\alpha)(\cdot)$; the leg measurement does not change, and the accelerometer does not
either, because gravity is along $z$ and $R_z(\alpha)^\top g = g$. So absolute position (3) and yaw (1) are unobservable. If in
addition the body never changes its attitude, a tilt error changes the predicted gravity in body coordinates: with
$R = \hat R\,\mathrm{Exp}(\delta\theta)$, $R^\top g \approx \hat R^\top g + [\hat R^\top g]_\times\delta\theta$. For a level
body $[\hat R^\top g]_\times\delta\theta = 9.81\,(\delta\theta_y, -\delta\theta_x, 0)$ m/s², a horizontal specific force
that a horizontal accelerometer bias of the same size produces too. The two cannot be separated until the body changes its
attitude: 2 more directions while standing still. Bloesch et al. (2012) analyse the observability of this filter and find
absolute position and yaw unobservable in general, with further directions lost for special motions. The `observability` experiment
measures it: run each filter on noise-free sensors with a unit prior on every base and bias state, and count the directions
whose variance is still above 0.1 at the end.

Here the standard EKF has a known defect. Its Jacobians are evaluated at the current estimate, and as the estimate changes
between steps, the linearised system can appear to observe yaw. The filter then gains yaw information it cannot have, its
yaw variance shrinks, and it becomes overconfident. The invariant EKF removes this by construction.

### The invariant EKF (Hartley et al. 2020)

Put the attitude and the vectors that rotate with it into one matrix group, $SE_6(3)$:

$$ X = \begin{pmatrix} R & v & p & d_1 & \cdots & d_4 \\ 0 & 1 & 0 & 0 & \cdots & 0 \\ \vdots & & \ddots & & & \vdots \\ 0 & \cdots & & & & 1 \end{pmatrix}, \qquad
X_1 X_2 = \big(R_1 R_2,\; R_1 c_2 + c_1\big), $$

where $c$ stands for each of the $K = 6$ column vectors. Write $X = \begin{pmatrix} R & C \\ 0 & I \end{pmatrix}$ with
$C = (c_1 \cdots c_K)$ the $3\times K$ block of columns. The inverse is $X^{-1} = \begin{pmatrix} R^\top & -R^\top C \\ 0 & I
\end{pmatrix}$ (multiply out: the top right block is $-RR^\top C + C = 0$).

The exponential, from its series. A tangent vector $\xi = (\phi, \rho_1, \dots, \rho_K)$, with $\phi = \xi_R$ in radians and
$\rho_k$ in the units of column $k$ (m/s for $v$, m for $p$ and the feet), is the matrix

$$ \xi^\wedge = \begin{pmatrix} [\phi]_\times & P \\ 0 & 0 \end{pmatrix}, \qquad P = (\rho_1 \cdots \rho_K). $$

The bottom block row is zero, so every power keeps the same shape, and only the top left block multiplies on:

$$ (\xi^\wedge)^2 = \begin{pmatrix} [\phi]_\times^2 & [\phi]_\times P \\ 0 & 0 \end{pmatrix}, \qquad
(\xi^\wedge)^n = \begin{pmatrix} [\phi]_\times^n & [\phi]_\times^{n-1} P \\ 0 & 0 \end{pmatrix} \quad (n \ge 1). $$

Sum the matrix exponential term by term:

$$ \exp(\xi^\wedge) = \sum_{n \ge 0} \frac{(\xi^\wedge)^n}{n!}
= \begin{pmatrix} \sum_{n \ge 0} \frac{[\phi]_\times^n}{n!} & \Big(\sum_{n \ge 1} \frac{[\phi]_\times^{n-1}}{n!}\Big) P \\ 0 & I \end{pmatrix}
= \begin{pmatrix} \mathrm{Exp}(\phi) & J_l(\phi)\,P \\ 0 & I \end{pmatrix}, \qquad
J_l(\phi) = \sum_{m \ge 0} \frac{[\phi]_\times^m}{(m+1)!} . $$

To close the series, use $[\phi]_\times^3 = -\theta^2 [\phi]_\times$ with $\theta = |\phi|$ (the skew matrix of a unit axis cubed
is minus itself). Every odd power $m = 2j + 1$ reduces to $(-1)^j\theta^{2j}[\phi]_\times$ and every even power $m = 2j + 2$ to
$(-1)^j\theta^{2j}[\phi]_\times^2$, so

$$ J_l(\phi) = I + \Big(\sum_{j \ge 0} \frac{(-1)^j \theta^{2j}}{(2j+2)!}\Big)[\phi]_\times + \Big(\sum_{j \ge 0} \frac{(-1)^j \theta^{2j}}{(2j+3)!}\Big)[\phi]_\times^2
= I + \frac{1 - \cos\theta}{\theta^2}[\phi]_\times + \frac{\theta - \sin\theta}{\theta^3}[\phi]_\times^2 , $$

because $1 - \cos\theta = \theta^2/2! - \theta^4/4! + \dots$ and $\theta - \sin\theta = \theta^3/3! - \theta^5/5! + \dots$. Each column
therefore maps as $c_k = J_l(\phi)\rho_k$, all with the same $J_l$, which is module 00's left Jacobian of SO(3). $J_l$ has no
units, so $c_k$ has the units of $\rho_k$. For small $\phi$, $J_l \approx I + \tfrac12[\phi]_\times$: moving along $\rho$ while
rotating by $\phi$ traces an arc, and the end point lies half the rotation to the side of the straight line. `sek_exp`
implements this. As a one-off check for this section (not in `validate.py`) I compared it with `scipy.linalg.expm` of the
$9\times9$ matrix for one random $\xi$ with $K = 6$: the largest difference was 3.3e-16.

The adjoint, in two block products. $\mathrm{Ad}_X$ is the matrix that moves a tangent vector across $X$,
$X\,\mathrm{Exp}(\xi)\,X^{-1} = \mathrm{Exp}(\mathrm{Ad}_X\xi)$, which follows from $(X\xi^\wedge X^{-1})^\vee = \mathrm{Ad}_X\xi$
because $X(\xi^\wedge)^nX^{-1} = (X\xi^\wedge X^{-1})^n$ term by term in the series. Multiply:

$$ X\xi^\wedge = \begin{pmatrix} R[\phi]_\times & RP \\ 0 & 0 \end{pmatrix}, \qquad
X\xi^\wedge X^{-1} = \begin{pmatrix} R[\phi]_\times R^\top & -R[\phi]_\times R^\top C + RP \\ 0 & 0 \end{pmatrix}. $$

With $R[\phi]_\times R^\top = [R\phi]_\times$ (a rotated cross product) and $-[R\phi]_\times c_k = c_k \times R\phi = [c_k]_\times R\phi$,
read off the new tangent vector: $\phi' = R\phi$ and $\rho_k' = [c_k]_\times R\,\phi + R\,\rho_k$. As a matrix,

$$ \mathrm{Ad}_X = \begin{pmatrix} R & & & \\ [v]_\times R & R & & \\ [p]_\times R & & R & \\ [d_i]_\times R & & & R \end{pmatrix}. $$

The off-diagonal blocks are the physics. A rotation error $\phi$ on the right of $X$ (body side) becomes, on the left (world
side), the rotation $R\phi$ plus a displacement $c_k \times R\phi$ of every column: rotating the world about its origin by a
small angle moves a point at $p$ by $\delta\theta \times p$. That is why the InEKF's bias columns below grow with the speed
($[v]_\times$) and with the distance from the origin ($[p]_\times$). `sek_adjoint` builds exactly these blocks; against
$(X\xi^\wedge X^{-1})^\vee$ for one random $X$ and $\xi$ ($K$ = 6) it agreed to 4.4e-16 in the same one-off check.

The error is right-invariant: $\eta = \hat X X^{-1} = \mathrm{Exp}(\xi)$. It is a world-frame error: its first block is
$\hat R R^\top$.

Propagation as a product. The integration step of the IMU model can be written exactly as three group products,

$$ X^+ = G\;\Phi(X)\;U, \qquad \Phi(X) = (R,\; v,\; p + v\Delta t,\; d_i), $$
$$ U = \big(\mathrm{Exp}(\omega\Delta t),\; a\Delta t,\; \tfrac12 a\Delta t^2,\; 0\big), \qquad G = \big(I,\; g\Delta t,\; \tfrac12 g\Delta t^2,\; 0\big). $$

Check the position column: $\Phi(X)U$ gives $R\,\tfrac12 a\Delta t^2 + p + v\Delta t$, and $G$ on the left adds
$\tfrac12 g\Delta t^2$. $\Phi$ is a group automorphism, $\Phi(X_1X_2) = \Phi(X_1)\Phi(X_2)$ (expand the position column:
$R_1 p_2 + p_1 + (R_1 v_2 + v_1)\Delta t = R_1(p_2 + v_2\Delta t) + (p_1 + v_1\Delta t)$). If the estimate uses the same
$U$ (known biases), the error propagates as

$$ \eta^+ = \hat X^+ (X^+)^{-1} = G\,\Phi(\hat X)\,U\,U^{-1}\,\Phi(X)^{-1}G^{-1} = G\,\Phi(\eta)\,G^{-1}, $$

which does not depend on the estimate or on the IMU readings, and is linear in $\xi$ exactly, not only to first order:
$\xi^+ = \mathrm{Ad}_G\,M_\Phi\,\xi$, with $M_\Phi$ adding $\Delta t\,\xi_v$ to $\xi_p$ and $\mathrm{Ad}_G$ adding
$[g\Delta t]_\times\xi_R$ to $\xi_v$ and $[\tfrac12 g\Delta t^2]_\times \xi_R$ to $\xi_p$. In continuous time this is Hartley
et al.'s $A$ matrix, whose only off-diagonal entries are $I$ ($\xi_v \to \xi_p$) and $[g]_\times$ ($\xi_R \to \xi_v$). This is
the log-linear property (Barrau and Bonnabel 2017); `loglinear_checks` tests it from errors of up to 57°.

The biases break it. With $\hat b = b + \delta b$, $U(\hat b)U(b)^{-1} \approx \mathrm{Exp}(-\Delta t\,(\delta b_g, \delta b_a, 0, \dots))$
to first order in $\Delta t$, and pulling that through $\Phi(\hat X)$ with the adjoint gives

$$ \xi^+ = \mathrm{Ad}_G M_\Phi\,\xi \;-\; \Delta t\,\mathrm{Ad}_{G\Phi(\hat X)}\,(\delta b_g, \delta b_a, 0, 0)\;-\;\Delta t\,\mathrm{Ad}_{G\Phi(\hat X)}\,w, $$

with $w$ the gyro, accelerometer and foot noises. Only these bias columns depend on the estimate; this is the "imperfect"
InEKF of Hartley et al. The approximation is first-order accurate: it keeps the terms of order $\Delta t$ and drops those of order $\Delta t^2$, so its
one-step error scales with $\Delta t^2$, which `inekf_F_fd_order` measures (slope 2).

Worked numbers for one step. At 250 Hz, $\Delta t$ = 4 ms and $g\Delta t$ = 9.81 × 0.004 = 0.0392 m/s. `InEKF.phi_matrix(0.004)`
has three blocks that are not identity (printed by a one-off script; the error ordering is $\xi_R, \xi_v, \xi_p, \dots$):

$$ \frac{\partial \xi_v^+}{\partial \xi_R} = [g\Delta t]_\times = \begin{pmatrix} 0 & 0.0392 & 0 \\ -0.0392 & 0 & 0 \\ 0 & 0 & 0 \end{pmatrix} \text{m/s}, \qquad
\frac{\partial \xi_p^+}{\partial \xi_R} = [\tfrac12 g\Delta t^2]_\times \ (\text{entries } 7.85\times10^{-5}\ \text{m}), \qquad
\frac{\partial \xi_p^+}{\partial \xi_v} = 0.004\,I\ \text{s}. $$

Take a 1° roll error, $\xi_R$ = (0.01745, 0, 0) rad. One step puts $(0, -6.85\times10^{-4}, 0)$ m/s into $\xi_v$ and
$(0, -1.37\times10^{-6}, 0)$ m into $\xi_p$. The physical reading: the filter's gravity is tilted by 1°, so it integrates
$g\sin 1°$ = 0.171 m/s² of sideways acceleration that is not there, 0.171 m/s of velocity error after one second if nothing
corrected it. The legs measure velocity to a few cm/s, so this coupling is what lets them remove a tilt error, and it is the
same matrix whatever the estimate is. The bias columns are not. At a level state moving at the course's 0.4 m/s along $x$,
the block from $\delta b_g$ into $\xi_v$ is $-\Delta t\,[\hat v + g\Delta t]_\times$:

$$ \frac{\partial \xi_v^+}{\partial \delta b_g} = \begin{pmatrix} 0 & -1.57\times10^{-4} & 0 \\ 1.57\times10^{-4} & 0 & 1.6\times10^{-3} \\ 0 & -1.6\times10^{-3} & 0 \end{pmatrix} \text{m/s per rad/s}. $$

The $1.6\times10^{-3}$ entries are $0.4 \times 0.004$: a z-gyro bias error of 1 mrad/s turns the velocity estimate by
$\omega \times v$, 0.4 mm/s per second. Standing still they vanish and only the $g\Delta t$ entries remain; the corresponding
block into $\xi_p$, $-\Delta t[\hat p]_\times\hat R$, grows with the distance from the world origin. Those are the
estimate-dependent entries that make the biased InEKF only approximately log-linear.

Measurement in left-invariant form. The kinematic measurement is $y_i = R^\top(d_i - p)$, i.e. $Y = X^{-1}b$ with $Y = (y_i;
0; 1; -1)$ and $b = (0; 0; 1; -1)$ picking the $p$ and $d_i$ columns. Then

$$ \hat X Y - b = \hat X X^{-1} b - b = (\eta - I)\,b \approx \xi^\wedge b = \xi_p - \xi_{d_i}, $$

so the innovation is $z = \hat R y_i + \hat p - \hat d_i$ and $H = [\,0\;\;0\;\;I\;\;-I\,]$ is constant; the noise enters as
$\hat R n_y$. Touchdown is equally simple: $\hat d_i = \hat p + \hat R y_i$ has error $\xi_{d_i} = \xi_p + \hat R n_y$, so the new
rows of $P$ are a copy of the $p$ rows plus the rotated measurement noise. The update applies the correction on the left,
$\hat X \leftarrow \mathrm{Exp}(-K z)\hat X$, because the error was defined as $\hat X X^{-1}$.

Because neither $H$ nor the core of the propagation depends on the estimate, the linearised system has the true unobservable
directions for every estimate. A yaw rotation and a translation of the world are $\xi$ vectors that $A$ and $H$ leave alone
whatever the estimate is, so the filter cannot gain information along them.

### Consistency: NEES

A filter is consistent when its covariance describes its actual errors. The normalised estimation error squared of block
$e$ with covariance $P_e$ is $\epsilon = e^\top P_e^{-1} e$. For a consistent filter it is chi-square distributed with
$\dim e$ degrees of freedom, so its mean is $\dim e$. With $M$ independent runs (here $M$ = 8 noise seeds on the same physics
log), the average $\bar\epsilon$ satisfies $M\bar\epsilon \sim \chi^2_{M\dim e}$, which gives the 95 % band
$[\chi^2_{0.025}(48)/8,\ \chi^2_{0.975}(48)/8] = [3.84, 8.63]$ for the 6-dof attitude and velocity block (Bar-Shalom et al. 2001). Healthy: $\bar\epsilon$ wanders inside the band. Overconfident (covariance too small): above it, often by
orders of magnitude after a bad linearisation. Underconfident: below it, which wastes information but is safe.

### Slip detection

With the filter state and one leg, the world velocity of foot $i$ follows from the stance-foot relation run backwards,

$$ \hat v_{f,i} = \hat v + \hat R\,(\hat\omega \times f_i + J_i\dot q_i - v_{c,i}), $$

which should be zero (rolling term $v_{c,i}$ removed). To first order its covariance is the filter's velocity covariance plus
the leg-rate and gyro noise mapped through the leg, plus a floor for unmodelled creep:

$$ S_i = P_{vv} + \hat R\big(\sigma_{\dot q}^2 J_iJ_i^\top + \sigma_\omega^2 [f_i]_\times[f_i]_\times^\top\big)\hat R^\top + \sigma_s^2 I, $$

with $\sigma_{\dot q}$ = 0.074 rad/s (module 06's backward-difference encoder rate noise, rms), $\sigma_\omega$ =
1e-3 rad/s and $\sigma_s$ = 0.014 m/s (the rms of the horizontal speed of a settled foot on normal ground in the slip trial,
`slip_foot_speed_*`, 0.0139 m/s per axis). Only the horizontal components enter: with $\Pi$ the 2 × 3 selection of $x, y$,
slip is the statistic $\hat v_{f,i}^\top\Pi^\top(\Pi S_i\Pi^\top)^{-1}\Pi\hat v_{f,i}$, and a foot whose value exceeds $\chi^2_2(0.99)$ = 9.21 is
not used, and it is re-anchored at its new position once it passes the test again. For the InEKF, the velocity error is
$\delta v = \xi_v - [\hat v]_\times\xi_R$ (from $\hat v = \mathrm{Exp}(\xi_R)v + J_l\xi_v$), so $P_{vv} = APA^\top$ with
$A = [\,-[\hat v]_\times\;\; I\;\; 0\,]$.

### Scoring: ATE with Umeyama alignment, RPE

The absolute trajectory error (ATE) is the RMS position error after the rigid motion (or similarity) that best maps the
estimated positions $x_k$ onto the true ones $y_k$, $k = 1..n$. Umeyama's closed form minimises

$$ e(s, R, t) = \frac1n\sum_k \big|y_k - (sRx_k + t)\big|^2 . $$

Translation first. $\partial e/\partial t = -\frac2n\sum_k (y_k - sRx_k - t) = 0$ gives $t^\star = \bar y - sR\bar x$ for any
$s, R$. Substitute it and work with the centred points $x_k' = x_k - \bar x$, $y_k' = y_k - \bar y$:

$$ e = \frac1n\sum_k |y_k'|^2 \;-\; \frac{2s}{n}\sum_k y_k'^\top R\,x_k' \;+\; s^2\sigma_x^2, \qquad \sigma_x^2 = \frac1n\sum_k |x_k'|^2 , $$

using $|Rx'| = |x'|$. The cross term is a trace: $y'^\top R x' = x'^\top R^\top y' = \mathrm{tr}(R^\top y' x'^\top)$, so with the
cross-covariance $\Sigma = \frac1n\sum_k y_k' x_k'^\top$ (units m²)

$$ e = \sigma_y^2 - 2s\,\mathrm{tr}(R^\top\Sigma) + s^2\sigma_x^2 . $$

The first and last terms do not depend on $R$, so for any $s > 0$ the best rotation maximises $\mathrm{tr}(R^\top\Sigma)$.

The rotation from the SVD. Write $\Sigma = UDV^\top$ with $D = \mathrm{diag}(d_1, d_2, d_3)$, $d_1 \ge d_2 \ge d_3 \ge 0$, and let
$W = U^\top R V$, which is orthogonal. Then

$$ \mathrm{tr}(R^\top\Sigma) = \mathrm{tr}(R^\top U D V^\top) = \mathrm{tr}(V^\top R^\top U\,D) = \mathrm{tr}(W^\top D) = \sum_i W_{ii}\,d_i . $$

The columns of $W$ are unit vectors, so $W_{ii} \le 1$ and the trace is at most $d_1 + d_2 + d_3$, reached at $W = I$,
$R = UV^\top$. That $R$ is a rotation only if $\det(UV^\top) = +1$. If $\det(UV^\top) = -1$, every rotation $R$ gives
$\det W = \det U \det R \det V = -1$. Regroup the sum,

$$ \sum_i W_{ii}d_i = (d_1 - d_2)\,W_{11} + (d_2 - d_3)\,(W_{11} + W_{22}) + d_3\,\mathrm{tr}\,W , $$

where every coefficient is $\ge 0$, $W_{11} \le 1$, $W_{11} + W_{22} \le 2$, and $\mathrm{tr}\,W \le 1$ because an orthogonal
matrix with determinant $-1$ has eigenvalues $-1$ and $e^{\pm i\alpha}$, so $\mathrm{tr}\,W = -1 + 2\cos\alpha$. The bound
$d_1 + d_2 - d_3$ is reached by $W = \mathrm{diag}(1, 1, -1)$. Both cases are one formula, $W = S$:

$$ R^\star = U S V^\top, \quad S = \mathrm{diag}(1, 1, \det(UV^\top)), \qquad \mathrm{tr}(R^{\star\top}\Sigma) = \mathrm{tr}(DS) . $$

Scale last. $\partial e/\partial s = -2\,\mathrm{tr}(DS) + 2s\sigma_x^2 = 0$ gives

$$ s^\star = \frac{\mathrm{tr}(DS)}{\sigma_x^2}, \qquad t^\star = \bar y - s^\star R^\star \bar x . $$

Units: $\mathrm{tr}(DS)$ and $\sigma_x^2$ are both m², so $s^\star$ has none. For ATE the scale is fixed at 1 (`ate(...,
scale=False)`), and only $R^\star$ and $t^\star$ are used. The sign fix costs only $2d_3$ in the trace, and $d_3$ is what is
small when the points are nearly planar, which a walking trajectory at almost constant height is: there, noise can flip
$\det(UV^\top)$, and without $S$ the "best" alignment is a mirror image (`umeyama_reflection_det` tests this case). Here every estimator starts at the true pose, so the alignment
changes little; it matters when comparing against methods that start elsewhere. The relative pose error (RPE) over a lag
$\Delta$ compares the motion between $k$ and $k + \Delta$ in the estimate and the truth,
$E_k = (T_{gt,k}^{-1}T_{gt,k+\Delta})^{-1}(T_{est,k}^{-1}T_{est,k+\Delta})$, and reports the RMS of its translation and
rotation angle (Sturm et al. 2012). ATE tells you where the robot ended up, RPE how good its local motion is, which is what a
controller or a local map needs.

## Implementation

`estimation.py` holds the methods; `validate.py` the simulation, the sensor models and the experiments. Nothing in
`estimation.py` calls a MuJoCo or Pinocchio function; MuJoCo is read for model parameters through module 04's `Leg`.

| Equation | Where |
|---|---|
| $f_i(q)$, $J_i(q)$ relative to the IMU, joint axes for $\Omega$ | `Legs.__call__` (one `Leg.frames` call per leg) |
| $R^\top v = -\omega\times f_i - J_i\dot q_i\ (+\,r\,\Omega_B\times n_B)$ | `leg_velocity`, `rolling_velocity` |
| dead reckoning, flight hold, foot compliance $\kappa$ | `LegOdometry.step`; fit in `compliance_fit` |
| EKF propagation rows $F$, noise map, mean | `QEKF.predict` |
| $H_p = -\hat R^\top$, $H_d = \hat R^\top$, $H_\theta = [\hat h]_\times$ | `QEKF.measurement` |
| touchdown map $\delta d_i = \delta p - \hat R[y]_\times\delta\theta + \hat R n$ | `QEKF.touchdown` |
| $SE_K(3)$ product, inverse, Exp, Log, adjoint | `sek_mul`, `sek_inv`, `sek_exp`, `sek_log`, `sek_adjoint` |
| $X^+ = G\Phi(X)U$, $\xi^+ = \mathrm{Ad}_G M_\Phi\xi - \Delta t\,\mathrm{Ad}_{G\Phi(\hat X)}(\delta b + w)$ | `InEKF.predict`, `InEKF.phi_matrix` |
| $z = \hat R y + \hat p - \hat d_i$, $H = [0\ 0\ I\ {-I}]$ | `InEKF.measurement` |
| $\hat X \leftarrow \mathrm{Exp}(-Kz)\hat X$ | `InEKF.correct` |
| Joseph update, contact slots, settle and slip logic | `_Filter.step`, `_Filter.update`, `_Filter.joseph` |
| slip statistic | `slip_test` |
| Umeyama, ATE, RPE, NEES | `umeyama`, `ate`, `rpe`, `nees` |

Design choices and their reasons:

- The body frame is the IMU frame. The accelerometer measures the acceleration of its own site. Estimating the base
  origin instead would need the lever-arm terms $\dot\omega\times r + \omega\times(\omega\times r)$ in the propagation, and
  $\dot\omega$ is not measured. The leg vectors are shifted by $r_{imu}$ instead, which costs nothing.
- Four fixed contact slots. A slot is overwritten at touchdown (rows copied as derived above) and ignored in swing. This is
  the same as marginalising a lifted foot and augmenting a new one, without resizing $P$ every 0.2 s.
- Joseph form for the update, and $P$ symmetrised after it. It costs two extra matrix products and keeps $P$ symmetric
  positive definite in floating point, which the short form $(I - KH)P$ does not guarantee; with 12 measurement rows per step
  at 250 Hz there is plenty of opportunity for round-off to accumulate.
- Contact accepted after 60 ms of force above 12 N (`SETTLE_S`), from the rebound measurement below.
- The IMU stream is the mean of the two physics samples of each 4 ms interval (`decimate`), from the aliasing measurement
  above.
- Both filters share all bookkeeping (`_Filter`) and differ only in `predict`, `measurement`, `touchdown`, `correct`
  and `error`. A difference in their results is then a difference in the error definition, nothing else.

## Experiment

```bash
DISPLAY=:0 MUJOCO_GL=glfw .venv-modules/bin/python modules/m11_estimation/validate.py      # 12.6 min with media (758 s, `wall_time_s`, with other jobs holding the render lock and the CPU)
.venv-modules/bin/python modules/m11_estimation/validate.py --no-media                              # no videos; media_under_6MB is reported NOT RUN and left out of the count. The run time is set by machine load more than by rendering
.venv-modules/bin/python -m pytest -q modules/m11_estimation      # 12 passed in 97 s (filter test on the full course log, seed 1, no media)
```

Logs (MuJoCo, 2 ms step, module 09 controller at 250 Hz, after 0.5 s of standing):

| Log | Command profile (vx, vy, wz in the heading frame) | Duration | Used for |
|---|---|---|---|
| course | 0.4 m/s for 3 s; 0.4 m/s turning 0.5 rad/s for 5 s; (0.2, 0.2) for 3 s; 0.5 m/s turning −0.4 rad/s for 4 s; turn in place 0.8 rad/s for 3 s; stop 2 s | 20 s, 6.08 m of horizontal path | everything on the course |
| calibration | straight trot 0.5 m/s | 5 s | fitting the rolling radius and the foot compliance only |
| slip | 0.4 m/s; foot friction 0.8 → 0.3 from 3 to 5 s | 8 s | slip detection |
| stand, straight, turn | stand; 0.4 m/s; 0.3 m/s turning 0.8 rad/s | 2, 3, 3 s | observability |

Each physics step logs the state the sensors saw. MuJoCo computes sensors, contacts, geom poses and `cvel` inside `mj_forward`
at the start of `mj_step`, then integrates, so after the step `d.sensordata` belongs to the previous `qpos`. The recorder
keeps the previous state for the pairing. Pairing the gyro with the state after the step is wrong by up to 0.193 rad/s
(`pairing_gyro_next_state_max`); paired correctly it matches to 5.8e-15 rad/s.

Sensors (module 06 values): gyro $N$ = 1.0e-4 rad/s/√Hz, $K$ = 2.0e-5; accelerometer $N$ = 1.0e-3 m/s²/√Hz, $K$ = 1.0e-4;
16-bit quantisation; initial biases drawn per seed with sd 5 mrad/s and 0.1 m/s²; 14-bit encoders at 500 Hz with
backward-difference rates; foot normal force with 3 N white noise into a 12 / 3 N hysteresis detector. Filters run at
250 Hz with contact noise 0.03 m/s/√Hz and kinematic sd 4 mm (`NOISE`). Each filter starts from the truth perturbed by a draw
from its prior (attitude 2° per axis, velocity 0.1 m/s) with zero bias estimates.

Seeds: the physics is deterministic. Sensor noise seed 0 was used for the prototype runs that set the thresholds; the
reported single runs use seed 1, and the Monte Carlo uses seeds 1 to 8 on the same physics log. The thresholds in
`ACCEPT` were written after those prototype runs and not changed after the final run; two of them turned out to be wrong
expectations, and the table keeps them as misses.

## Validation

![Stance-foot velocity: the foot vector, the joint-rate term, the gyro term and the rolling sphere](figures/diagram_leg_velocity.png)

![Filter block diagram: IMU, encoders and foot force into prediction, kinematics and contact logic](figures/diagram_filter.png)

Status verified: 40 of 40 checks pass (`results.json` → `passed`, `total`; a check that was not run is left out of both). Values from `results.json`.

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| gyro reading vs the state it was computed from, max | 5.3e-15 rad/s | < 1e-12 | `pairing_gyro_max` |
| $R^\top v = R^\top\dot d - \omega\times f - J\dot q$ vs MuJoCo foot velocity, 2000 samples × 4 feet, max | 1.0e-14 m/s | < 1e-9 | `legvel_identity_max_mps` |
| Umeyama on an exact similarity: max error of $s, R, t$ | 6.7e-16 | < 1e-10 | `umeyama_known_err` |
| Umeyama rotation vs scipy `align_vectors`, noisy points | 4.4e-16 | < 1e-10 | `umeyama_vs_scipy_rot` |
| $\det R$ on a mirrored point set | 1.0 | = 1 | `umeyama_reflection_det` |
| rolling radius fitted on the calibration trot | 14.2 mm | 9 to 22 mm | `rolling_radius_m` |
| settled-stance foot xy speed rms removed by the rolling term, in-sample (r fitted and measured on the calibration trot) | 59 % (24.0 → 9.9 mm/s) | > 20 % | `rolling_speed_reduction` |
| leg odometry ATE, 60 ms delay / no delay | 0.42 | < 0.7 | `legodo_settle_ate_ratio` |
| leg odometry ATE, rolling / no rolling | 0.42 | < 0.8 | `legodo_rolling_ate_ratio` |
| best leg odometry (delay, rolling, foot compliance): final horizontal error / path | 1.17 % | < 3 % | `legodo_best_xy_drift_pct` |
| best leg odometry: final height error, exact gyro, joints and force (with the sensors: 0.077 m, `legodo_best_z_drift_sensors_m`; before the compliance term: 0.270 m) | 0.037 m | < 0.05 m | `legodo_best_z_drift_m` |
| QEKF propagation $F$ vs perturbed propagation, relative | 4.4e-8 | < 1e-6 | `qekf_F_fd_rel` |
| QEKF $H$ vs perturbed measurement, relative | 2.1e-6 | < 1e-4 | `qekf_H_fd_rel` |
| QEKF ATE, course | 15.9 mm | < 60 mm | `qekf_ate_m` |
| QEKF velocity RMSE | 0.029 m/s | < 0.05 | `qekf_vel_rmse_mps` |
| QEKF tilt (roll and pitch) RMS | 0.479° | < 0.5° | `qekf_tilt_rms_deg` |
| QEKF gyro bias x, y error at 20 s, max | 1.2e-4 rad/s | < 5e-4 | `qekf_bg_xy_err_max` |
| QEKF gyro bias z error at 20 s | 3.3e-4 rad/s | < 1e-3 | `qekf_bg_z_err` |
| QEKF accelerometer bias x, y error at 20 s, max | 0.018 m/s² | < 0.03 | `qekf_ba_xy_err_max` |
| QEKF accelerometer bias z error at 20 s | 0.011 m/s² | < 0.02 | `qekf_ba_z_err` |
| QEKF attitude + velocity ANEES / 6, 8 seeds | 0.78 | 0.5 to 2 | `qekf_anees_attv_ratio` |
| failure case: $b_{a,z}$ error with picked instead of averaged IMU samples | 0.069 m/s² | > 0.05 | `imu_pick_ba_z_err` |
| InEKF error after 200 steps vs linear prediction, up to 0.6 rad, relative | 1.1e-11 | < 1e-10 | `inekf_loglinear_dev_max` |
| InEKF $F$ vs perturbed propagation, relative, $\Delta t$ = 4 ms | 9.3e-5 | < 2e-4 | `inekf_F_fd_rel` |
| slope of that error over $\Delta t$ (8 to 1 ms): one-step error of a first-order scheme, $\Delta t^2$ | 2.00 | 1.8 to 2.2 (was 0.8 to 1.2) | `inekf_F_fd_order` |
| InEKF ATE, course | 15.0 mm | < 60 mm | `inekf_ate_m` |
| InEKF velocity RMSE | 0.029 m/s | < 0.05 | `inekf_vel_rmse_mps` |
| InEKF tilt RMS | 0.478° | < 0.5° | `inekf_tilt_rms_deg` |
| InEKF attitude + velocity ANEES / 6, 8 seeds | 0.78 | 0.5 to 2 | `inekf_anees_attv_ratio` |
| InEKF yaw drift: change of the yaw error over 20 s (error at 20 s: 2.98°, from 2.51° at the start) | 0.47° | < 2° | `inekf_yaw_drift_deg` |
| InEKF tilt error 1 s after a 30° sd start, worst of 3 draws | 0.999° | < 1° | `large_init_inekf_tilt_1s_deg_max` |
| QEKF takes longer than the InEKF to get and stay under 1.2° tilt, all 3 draws (QEKF: never in 5 s, 1.92 s, 0.47 s; InEKF: 0.33, 0.30, 0.18 s) | yes | yes | `large_init_qekf_slower_all` |
| unobservable directions, standing, InEKF | 6 | 6 | `obs_stand_inekf` |
| unobservable directions, turning trot, InEKF | 4 | 4 | `obs_turn_inekf` |
| unobservable directions, turning trot, QEKF (yaw falsely observable) | 3 | 3 | `obs_turn_qekf` |
| slip test precision (flags on truly slipping settled feet) | 0.983 | > 0.7 | `slip_precision` |
| slip test recall | 0.720 | > 0.7 | `slip_recall` |
| slip test firing rate on settled feet outside the low-friction window | 0.0 % | < 3 % | `slip_fp_rate_normal` |
| InEKF velocity RMSE in the window, with / without slip test | 0.66 | < 0.7 | `slip_vel_rmse_ratio` |
| videos under 6 MB (1.87 and 0.98 MB); `not run`, and not counted, when no video was written | yes | yes | `media_under_6MB` |

### Leg odometry and the soft foot

![Left: one FL stance, sphere-centre height and normal force over 260 ms. Right: rms foot-centre speed per axis against time since the force crossed 12 N](figures/foot_rebound.png)

The left panel is the observation this module is built around. At $t$ = 1.98 s the FL foot arrives with its centre at
about 12 mm, sinks to −1.3 mm (a 23 mm overlap with the floor for a 22 mm sphere: module 09 aims the swing 10 mm below the
ground), rebounds to 11.6 mm 45 ms later while carrying 20 to 30 N, and settles near 8 mm under 60 to 75 N. Over all 209
touchdowns on the course, the median centre height is 16.4 mm when the force first exceeds 12 N, −0.8 mm at its lowest and
8.6 mm at lift-off (`rebound_td_z_mm`, `rebound_min_z_mm`, `rebound_lo_z_mm`). The right panel bins the foot-centre speed by
time since touchdown: in the first 10 ms the vertical rms is 1.5 m/s, and the foot only becomes slower than 0.12 m/s
vertically after 60 ms (`rebound_table`). A stance lasts 200 ms. For the first third of it, the "fixed" foot is moving.

![Left: leg odometry paths for six variants against the truth. Right: final horizontal error as a percentage of the 6.08 m path, with the final height error](figures/legodo_budget.png)

| Variant (seed 1) | ATE | final xy error | % of path | final z error | RPE 1 s |
|---|---|---|---|---|---|
| true gyro, joint angles and rates, force contact, no delay | 0.128 m | 0.314 m | 5.2 % | +0.156 m | 33 mm |
| sensors, no delay | 0.123 m | 0.312 m | 5.1 % | +0.123 m | 32 mm |
| sensors, 60 ms delay | 0.052 m | 0.154 m | 2.5 % | −0.299 m | 22 mm |
| sensors, delay, rolling term | 0.022 m | 0.071 m | 1.2 % | −0.299 m | 15 mm |
| gait-clock contact, delay, rolling term | 0.042 m | 0.086 m | 1.4 % | −0.377 m | 22 mm |
| sensors, delay, rolling term, foot compliance | 0.016 m | 0.071 m | 1.2 % | −0.077 m | 6 mm |
| exact inputs, delay, rolling term | 0.019 m | 0.009 m | 0.15 % | −0.270 m | 15 mm |
| exact inputs, delay, rolling term, foot compliance | 0.011 m | 0.010 m | 0.17 % | −0.037 m | 6 mm |

The first two rows are the lesson I did not expect. Replacing every sensor by its exact value changes the final horizontal error
by less than 1 %: the encoders, the gyro and the contact detector are not what limits leg odometry here. The model is. Waiting 60 ms
after touchdown halves the horizontal drift, and the rolling term halves it again, to 1.2 % of the path. The last four rows are
the height story, told in the failure analysis: the foot compliance term does not touch the horizontal error and removes 87 %
of the height error of the exact-input run (−0.270 → −0.037 m).

### Filters on the course

![Top view of the course with truth, leg odometry, QEKF and InEKF, and the IMU height over time](figures/course_trajectories.png)

![Horizontal position error, x velocity error with the InEKF 3-sigma band, tilt error, and yaw error with the InEKF 3-sigma band](figures/course_errors.png)

| Seed 1 | ATE | final xy | final z | RPE 1 s | velocity RMSE | tilt RMS | yaw at 20 s |
|---|---|---|---|---|---|---|---|
| QEKF | 15.9 mm | 0.146 m | +0.170 m | 11.0 mm | 0.029 m/s | 0.479° | 2.79° |
| InEKF | 15.0 mm | 0.152 m | +0.171 m | 11.2 mm | 0.029 m/s | 0.478° | 2.98° |

Over the 8 seeds the ATE ranges from 13.6 to 34.4 mm (QEKF) and 14.0 to 35.0 mm (InEKF) (`qekf_mc_ate_m`, `inekf_mc_ate_m`).
The tilt RMS of 0.479° passes its 0.5° threshold narrowly, and most of it comes from the first 5 s (after 5 s alone it is
0.147°, `qekf_tilt_rms_after_5s_deg`, information only; the acceptance row and `test_filters_on_the_course` both use the
whole-run value on the same course log, seed, rolling radius and slip-test setting). The tilt error is about 1° until the accelerometer bias in x has converged after the first turn; after 5 s its RMS is 0.147° (`qekf_tilt_rms_after_5s_deg`), with single peaks of several tenths of a degree in the turns (tilt panel). On a run that
does not turn, the tilt stays at the level set by the accelerometer bias, $b_a/g$, 0.6° per 0.1 m/s².

On this course, from a 2° start, the two filters are the same to within 6 % on every metric. That is what theory predicts
for small errors: both linearise the same model, and with errors of a degree the first-order terms dominate. Their
differences appear below, where the errors are large or where the question is what the covariance claims.

The final horizontal error of both filters (0.15 m) is larger than the best leg odometry's (0.071 m), yet their ATE is
smaller. The yaw panel shows why: the filters start with the yaw error drawn from their 2° prior, 2.5° for seed 1, and yaw
is unobservable, so they keep it for the whole run; leg odometry was given the true initial attitude. A constant yaw offset
rotates the whole path about the start, which ATE's alignment removes and the end-point error does not. When comparing
estimators by end-point error, start them with the same yaw.

![Gyro and accelerometer bias estimates of the InEKF against the truth with 3-sigma bands; the accelerometer z panel adds the QEKF with picked IMU samples](figures/bias_convergence.png)

The gyro bias converges in x by 5 s and in y by 12 s; the accelerometer bias in x moves only after the turn that starts
at 3 s, as the observability section predicts: until the body changes attitude, $b_{a,x}$ and pitch cannot be separated.
The gyro bias in z barely moves: its 3σ band is still ±12 mrad/s at 20 s. It is observable only through the slow rotation
of the stance feet in the body frame, and with 0.03 m/s/√Hz of contact noise the feet are allowed to drift more than that
rotation moves them.

### Consistency

![Monte Carlo average NEES of attitude and velocity over time for both filters with the 95 % band, and the mean yaw standard deviation](figures/nees_consistency.png)

| ANEES, 8 seeds (dof) | attitude (3) | velocity (3) | att. + vel. (6) | position (3) | gyro bias (3) | acc. bias (3) |
|---|---|---|---|---|---|---|
| QEKF | 2.58 | 1.61 | 4.68 | 2.01 | 2.44 | **37.0** |
| InEKF | 2.58 | 1.35 | 4.69 | 2.05 | 2.44 | **36.8** |

The attitude and velocity NEES of both filters averages 4.68 to 4.69 for 6 dof, slightly underconfident, and stays inside the
95 % band [3.84, 8.63] for 46 to 47 % of the samples (`*_nees_attv_frac_in_band`); outside it, it is mostly below in the first
12 s and swings across it, up to about 16, in the turning sections after 12 s. The accelerometer bias block is ten
times overconfident in both filters. Failure analysis has the cause. The yaw standard deviation grows from 2° to 4.6° in both
filters, as an unobservable state must.

### Advanced: invariance, observability, large errors, slip

![Relative deviation of the propagated error from the linearised prediction after 200 steps, against the initial attitude error](figures/loglinear.png)

From 57° of attitude error, 200 steps of the InEKF's linear error model predict the true error to 1.8e-14 (relative); the
QEKF's to 1.3e-2, and the QEKF deviation grows in proportion to the error (1.3e-5 at 0.057°, 1.3e-3 at 5.7°)
(`loglinear_rel_dev`). The InEKF's deviation at the smallest error (1.1e-11) is round-off relative to a 1e-3 rad error. This is
the log-linear property measured, not assumed.

![Posterior variances of the 15 base and bias states after each observability window; count above 0.1](figures/observability.png)

| Unobservable directions (variance > 0.1 of a unit prior) | QEKF | InEKF | directions found (InEKF) |
|---|---|---|---|
| standing, 1.3 s | 6 (yaw variance 0.40) | 6 | $p_x$, $p_y$, $p_z$, yaw, $b_{a,x}$ with pitch, $b_{a,y}$ with roll |
| straight trot, 2 s | 3 | 5 | $p_x$, $p_z$, yaw combined with $p_y$ (yaw about the world origin), and a tilt / bias pair at variance 0.102, just over the 0.1 line (`obs_straight_inekf_eigs`) |
| turning trot, 2 s | 3 | 4 | position and yaw |

The InEKF finds exactly the directions derived in Theory: position and yaw always, plus the two tilt/bias pairs while the
body holds its attitude. The trot's body roll and pitch oscillation is enough to separate the tilt/bias pairs. The QEKF
loses one direction in both trots, and it is always yaw. Standing it does not cross the 0.1 line with the current pose (6 and 6),
but its yaw variance still fell from 1 to 0.40 while the InEKF's stayed at 0.98 (`obs_stand_qekf_eigs`, `obs_stand_inekf_eigs`),
with noise-free sensors that carry no yaw information at all (an earlier standing pose gave 0.086, count 5). That is the false observability of the
standard EKF, measured. In practice it shows up as an overconfident yaw.

![Tilt and velocity error after starting with 30° roll and pitch and 1 m/s sd, three draws, both filters](figures/large_initial_error.png)

| Draw | initial tilt | QEKF tilt at 1 s | InEKF tilt at 1 s | QEKF ANEES first s | InEKF ANEES first s |
|---|---|---|---|---|---|
| 1 | 98.1° | 19.5° | 0.98° | 1257 | 2.9 |
| 2 | 61.0° | 3.5° | 0.92° | 71.7 | 30.3 |
| 3 | 21.7° | 0.61° | 1.00° | 3.5 | 2.6 |

From 98° (the robot believes it is lying on its side) the InEKF's tilt stays below 1.2° from 0.33 s on and the filter stays
consistent (`large_init[0].inekf.t_tilt_below_1_2deg_s`); the QEKF still has 11.2° of tilt error at the end of the 5 s run (`large_init[0].qekf.tilt_end_deg`) with a mean
attitude-velocity NEES of 903 over 1 to 5 s (6 dof, expected 6; `large_init[0].qekf.nees_attv_rest`), so it is confidently
wrong. From 22° the QEKF has a lower tilt error at 1 s (0.61°
against 1.00°) because it is still in transit towards the same floor, so the comparison in `large_init_qekf_slower_all` is the time
after which the tilt stays below 1.2°: the InEKF takes 0.33, 0.30 and 0.18 s, the QEKF never within 5 s, 1.92 s and 0.47 s
(`large_init[*].*.t_tilt_below_1_2deg_s`). Failure analysis shows that the InEKF's 1° plateau is the 0.93° tilt floor set by
the accelerometer bias, and explains the draw-2 yaw.

![FL foot speed on the low-friction stretch with the slip-test decisions, and the velocity error of the InEKF with and without the test](figures/slip.png)

On the low-friction stretch (foot friction 0.3 for 2 s at 0.4 m/s), 15 % of the settled-stance samples slip faster than 0.1
m/s, and the 95th percentile of foot speed rises from 0.026 to 0.21 m/s (`slip_true_frac_window`, `slip_foot_speed_*`). The
chi-square test on the horizontal foot velocity catches 72 % of them (116 of 161), with 98 % precision (2 false flags), and
fires on none of the settled feet on normal ground. Using it cuts the velocity RMSE in the window from 0.038 to 0.025 m/s and
the velocity NEES there from 1.46 to 0.53. It barely changes the final position (0.142 m without, 0.137 m with): the slipping
feet still push the body forward, and the drift they cause is small compared with the rest of the run.

On the full-friction course, the QEKF with the test switched on rejects no contact update at all (`qekf_course_slip_test`:
`fire_rate` 0), so the course numbers are the same with the test on or off. That was not so for the first version of the
test, which used all three velocity components and rejected 2.9 % of the course's contact updates (failure analysis). The
0 % firing rate in the table (`slip_fp_rate_normal`) is measured on the slip trial outside its low-friction window.

### Videos

[media/course.mp4](media/course.mp4): the course replayed from the log. Grey trail: ground truth; blue: leg odometry;
violet: InEKF; green discs: feet the InEKF is using as anchors (they appear 60 ms after touchdown).

![Still from the course video at 12 s](media/course.png)

[media/slip.mp4](media/slip.mp4): the slip trial, 3 to 5 s on low friction. Green discs: anchors; red discs: feet rejected by
the slip test; blue trail: InEKF without the test; violet: with it.

![Still from the slip video at 4 s](media/slip.png)

## Failure analysis

Five checks missed at first. Each note says what was wrong and how it was fixed. Two were fixed in the method (height, slip),
one criterion was corrected (transition-error order) and two measurements were corrected (yaw drift, large-error comparison); the
corrected ones say why.

### The height drifted 0.25 to 0.30 m in 20 s: the foot is a spring (`legodo_best_z_drift_m`, fixed in the method)

What the picture is. A soft foot is a spring. Under load the sphere centre sits lower; unloaded it sits higher. Leg odometry
assumes the centre of a stance foot does not move, so when the load changes during a stance it reads the centre's vertical
travel as the body moving the other way.

The model. With penetration proportional to force, the centre height is $z_c = z_0 - \kappa F_z$. The stance-foot relation
with a moving centre is $V_i = R^\top u_c - \omega\times f_i - J_i\dot q_i$, and until now $u_c$ was the rolling term alone.
The spring adds $u_c = \dot z_c\,e_z = -\kappa\dot F_z\,e_z$, so the body velocity implied by foot $i$ is

$$ V_i \;\leftarrow\; V_i - \kappa\,\dot F_{z,i}\,R^\top e_z . $$

Summed over a stance this telescopes: the net height error of one stance is $\kappa\,(F_{\text{anchor}} - F_{\text{lift-off}})$ of
the force at the 60 ms anchor and at lift-off, and the noise of the measured force enters only through its two end points.
Numbers: in the rebound figure's example stance the foot carries 20 to 30 N when it is anchored and 60 to 75 N once settled, so a stance is about
45 N × 61 µm/N = 2.8 mm out, and about 100 stances in 20 s (two feet averaged over 200 stances) give 0.28 m. The measured
drift without the term is −0.299 m with the sensors and −0.270 m with exact inputs (−0.247 m in the first run, with a
different gait).

Fitting it. `compliance_fit` regresses the true centre height on the true force over the 4105 settled-stance samples of the
5 s calibration trot, like the rolling radius: $z_0$ = 12.3 mm, $\kappa$ = 61.5 µm/N, 0.41 mm rms residual (`compliance_*`).
On the course, which the fit never saw, the same fit gives 60.7 µm/N (`compliance_m_per_N_course`), 1.3 % apart. The
estimator then differentiates the measured force, `LegOdometry(..., kappa)`.

A second, smaller bug sat next to it. With no foot in stance (flight phases of the trot) the old code held the last body velocity
including its vertical part, so the estimate kept climbing or sinking through a phase in which gravity has reversed the true
vertical velocity. In a scratch run on the first gait, the flight samples alone carried −0.249 m of that run's −0.251 m, and the
compliance term alone, at that gait's fitted 56.7 µm/N, overshot to +0.110 m because the last, large $\dot F_z$ at lift-off was
held through the flight. Holding the horizontal velocity and setting the vertical
one to zero in flight fixes it, and is in `LegOdometry.step` for every variant.

Before and after (seed 1, `legodo`): exact inputs −0.270 → −0.037 m; with the sensors −0.299 → −0.077 m; horizontal drift
unchanged (1.17 %); ATE 0.022 → 0.016 m; RPE 1 s 15 → 6 mm. The check uses the exact-input number, and this is a
change of what is measured, not of the limit (0.05 m): with the sensors the attitude is integrated from the gyro alone, a gyro
bias $b$ tilts it by $bt$, and horizontal travel at $v$ then shows up as height, up to $v\,b\,t^2/2$ (0.4 m/s, 5 mrad/s, 20 s:
0.4 m). Over seeds 1 to 4 (`legodo_z_by_seed`) the sensor value is −0.077, −0.008, +0.220 and −0.072 m for gyro bias norms of
4.8, 3.5, 16.5 and 9.0 mrad/s, while the exact-input value is −0.037, −0.045, −0.052 and −0.046 m. The spring error is the part
a leg-odometry model can fix; the bias part is what the filters estimate. The exact-input number still moves by 0.015 m with
the seed because the contact flags come from the noisy force, and seed 3 (0.052 m) is over the limit; I would not trust
the margin to more than that. `legodo_best_z_drift_sensors_m` (0.077 m) stays in `results.json` and the table.

Where it stops. Both filters still end 0.17 m high (+0.170 and +0.171 m): they do not carry the spring term, and height remains
unobservable, so they inherit it. The next step is the same term in the filters' contact measurement, or a ground height
from a map (module 12). The gait-clock contact variant has no force to differentiate and drifts −0.377 m.

### The InEKF transition error is second order in $\Delta t$, and the criterion was wrong (`inekf_F_fd_order`, criterion corrected)

I expected the one-step error of the InEKF's bias terms to scale with $\Delta t$ and set the band to 0.8 to 1.2. It scales
with $\Delta t^2$: 1.88e-4, 4.70e-5, 1.18e-5, 2.94e-6 for 8, 4, 2, 1 ms, successive ratios 4.00, 3.98, 4.01, slope 2.00.

Derivation. The transition matrix $F$ is the first-order expansion of the one-step map: the bias column $-\Delta t\,\mathrm{Ad}(\cdot)$
is kept, the next terms (the second-order terms of $U(\hat b)U(b)^{-1}$, the Baker–Campbell–Hausdorff term, the adjoint
evaluated at the start of the step instead of its middle) are dropped, and they are $O(\Delta t^2)$. A scheme of order $p$ has a
local error of $O(\Delta t^{p+1})$ and a global one, after $T/\Delta t$ steps, of $O(\Delta t^p)$; here $p = 1$, so the local
slope is 2 and the global slope (not measured here) is 1. The criterion asked the global order of a local quantity.

The band is now 1.8 to 2.2, centred on the derived slope with the same ±10 % the old one had around its value; the measurement
did not move (2.0001). The old band and the reason are kept in `ACCEPT_CHANGES` in `validate.py`. A tolerance on a convergence
order is a derived number, not a tuning knob: derive it before the run.

### Yaw "drift" of 3° was the prior, not drift (`inekf_yaw_drift_deg`, measurement corrected)

The check took the yaw error at 20 s. Seed 1 starts 2.51° off (a draw from the 2° prior) and ends 2.98° off; only the 0.47° in
between is drift. Yaw is unobservable (observability table), so the initial offset is never removed or added to: the yaw error
obeys $\dot\psi_e = -\delta b_{g,z}$ (the gyro bias error about the vertical), $\psi_e(20) = \psi_e(0) - \int\delta b_{g,z}\,dt$.
The drift is therefore the integral of the $b_{g,z}$ error: 0.47° = 8.2 mrad over 20 s, a mean bias error of 0.41 mrad/s, of the
order of the 0.33 mrad/s end error of the QEKF's $b_{g,z}$ (`qekf_bg_z_err`). The QEKF drifts 0.28°. A limit of 2° on the end error could not hold with
a 2° prior and it measured the draw of the initial yaw, which no estimator influences. `inekf_yaw_drift_deg` is now the change of the yaw
error, 0.47° against the unchanged 2°; the old quantity is `inekf_yaw_err_end_deg` (2.98°), the initial one
`inekf_yaw_err_start_deg` (2.51°). What the filters cannot do is remove the 2.5°: that needs a heading reference (lidar or
camera, module 13), and the 3σ yaw band of ±14° at 20 s says so.

### After a large initial error both filters head for the same 0.93° floor, and the criterion compared them too early (`large_init_qekf_slower_all`, measurement corrected)

The criterion asked whether the QEKF's tilt at 1 s was larger than the InEKF's in every draw. In draw 3 (22° start) the QEKF,
still in transit, passes through 0.61° at 1 s while the InEKF sits at its floor of 1.00°, so the comparison fails (2 of 3 draws,
`large_init_qekf_tilt_1s_larger_count`). The floor is the accelerometer bias, not the filter. In all three draws the InEKF's tilt
drops below 1.2° after 0.33, 0.30 and 0.18 s and stays near 1° until the first turn (0.98°, 0.92°, 1.00° at 1 s; 1.04 to 1.05°
at 2.9 s). The floor is the tilt / accelerometer-bias pair of the observability section. The course runs straight for its first
3 s, the trot's small roll and pitch oscillation barely separates the pair, and the filter starts with $\hat b_a = 0$. A
horizontal bias and a tilt produce the same specific force, so the best explanation the filter has for the biased
accelerometer is a tilt of

$$ |\delta\theta_{xy}| \approx \frac{|b_{a,xy}|}{g} = \frac{\sqrt{0.130^2 + 0.091^2}}{9.81} = 0.0162\ \text{rad} = 0.93° $$

for the seed-1 bias $b_a$ = (−0.130, 0.091, 0.045) m/s² (`seed1_ba_true`, `seed1_ba_xy_over_g_deg`). The xy norm sets the
floor: $b_{a,x}$ tilts the gravity estimate in pitch and $b_{a,y}$ in roll, and the two add in quadrature. The nominal 2° start
has the same floor: the QEKF on seed 1 is at 0.62°, 0.92° and 0.96° at 1, 2 and 3 s (`qekf_tilt_at_1_2_3s_deg`). To test the
explanation I reran each large-error draw with $\hat b_a$ started at the true bias and nothing else changed. The InEKF's tilt at
1 s dropped to 0.14°, 0.096° and 0.097° (`large_init[*].inekf.tilt_1s_true_ba0_deg`), seven to ten times lower. The floor belongs
to the bias, not to the large start. At 5 s the InEKF's $b_a$ errors are (0.082 to 0.087, −0.071 to −0.077) m/s² against (0.073,
−0.055) for the nominal QEKF run, and the tilt still matches the bias that is left: 0.62° against $|\delta b_{a,xy}|/g$ = 0.65 to
0.66°, 0.556° against 0.54° from the nominal one (`qekf_tilt_at_5s_deg`).

What was wrong is the quantity: tilt at a fixed time compares two filters on their way to the same floor, and being below the
floor at 1 s is not being faster. The question is how long the estimate takes to settle. The check is now the time after which the
tilt stays below 1.2° (the floor plus margin), taken over the 5 s run, with "never" counted as infinite: InEKF 0.33, 0.30 and
0.18 s; QEKF never in draw 1 (11.2° left at 5 s), 1.92 s and 0.47 s. The QEKF is slower in all three draws, and by a
distance that grows with the starting error, which is what the log-linear property predicts. The tilt at 1 s stays in
`large_init`, and `large_init_inekf_tilt_1s_deg_max` (0.999° < 1°) measures the floor, not convergence to the truth. When a tilt
error stops at a value, divide the horizontal accelerometer bias by $g$ before blaming the filter.

In draw 2 the InEKF ends with a yaw error of −27° (initial yaw drawn with 5° sd) and a velocity error that settles at 0.17 m/s with
NEES 32: the large roll and pitch correction, applied as a world-frame rotation $\mathrm{Exp}(-Kz)$, also turned the estimate
about the vertical, and yaw is never corrected afterwards. The velocity error is the yaw error seen in world coordinates
($2\sin(13.5°) \times 0.4$ m/s ≈ 0.19 m/s). Log-linearity guarantees convergence of the invariant error, not that the
unobservable part of a large transient lands in the right place.

### Slip precision was 0.68: the test was reading the rebound (`slip_precision`, fixed in the method)

What I believed. The first write-up blamed feet that move just under the 0.1 m/s label and the last samples before lift-off. I
did not look; when I did, both were wrong. In the first run's trial there were 125 true positives, 58 false positives and 35
misses. For each false positive I split the statistic $\hat v_f^\top S^{-1}\hat v_f$ into its horizontal part and the vertical
part $\hat v_{f,z}^2/S_{zz}$: the vertical part was 12.5 (median; 11.3 to 14.5 over the 10th to 90th percentile), the horizontal one 0.24
(0.07 to 0.50). All 58 were vertical, they sat 4 to 10 samples (16 to 40 ms) after the accepted anchor, that is 76 to 100 ms after
touchdown, and the true foot speed there was 0.027 m/s. That is the soft-foot rebound tail (rebound table: the foot is still
moving vertically after 60 ms), which the test took for slip. Slip is motion along the ground.

The fix is in the statistic. Test only the horizontal components, $\Pi\hat v_f$ with $S_{xy} = \Pi S\Pi^\top$, which is a 2-dof
chi-square, so the threshold is $\chi^2_2(0.99)$ = 9.21 instead of $\chi^2_3(0.99)$ = 11.34 (`SLIP_CHI2`). On the same trial the 58 false positives became 0
(precision 0.683 → 1.0, recall 0.78 → 0.76, re-scored offline on the recorded statistics), and the 2.0 % firing rate on normal
ground was 0.

Then recall dropped to 0.43 on the trial under the gait of the final run, and the reason was the noise model. On normal
ground the statistic should average its degrees of freedom, 2, and its 99th percentile should be 9.21; I measured a mean of 0.57 and
a 99th percentile of 2.34 (scratch run, $\sigma_s$ = 0.02): $S$ was about 3.5 times too wide. Two inflated inputs: the encoder rate noise
(0.1 rad/s, module 06 gives 0.074 rad/s rms) and the creep floor $\sigma_s$ = 0.05 m/s, against 0.0139 m/s rms per axis of
a settled foot on normal ground (`slip_foot_speed_*`). With the measured values (0.074 rad/s, 0.014 m/s) the same trial gives
precision 0.983 (116 of 118 flags), recall 0.720 (116 of 161), 0 % firing on normal ground, velocity RMSE ratio 0.66. A sweep
of the two floors on that trial gave recall 0.43 for (0.1, 0.05), 0.68 for (0.1, 0.014) and 0.72 for (0.074, 0.014): the
floors were the cause. Recall 0.72 against 0.7 is thin by construction. Feet slipping at 0.10 to 0.15 m/s are flagged 12 % of
the time, 0.15 to 0.20 m/s 63 %, 0.20 to 0.30 m/s 92 %, above 0.3 m/s always (scratch run, $\sigma_s$ = 0.02): the label
threshold of 0.1 m/s is below what encoders with 0.074 rad/s of rate noise can resolve in a single sample. Average over several samples (a
sliding window) or use faster encoders to lower it.

### The accelerometer bias is overconfident (ANEES 37 for 3 dof)

The accelerometer bias converges to within 0.018 m/s², but its 1σ at 20 s is 0.0047, 0.0086 and 0.0011 m/s² in x, y and z
(`qekf_ba_sd_end`, seed 1): the x error is 3.9σ and the z error (0.011 m/s², `qekf_ba_z_err`) is 10.3σ. Two systematic errors
feed it, and neither is in the noise model. First, the soft-foot height cycle above biases the vertical leg velocity, which the
filter can only explain with $b_{a,z}$. Second, over the course the mean world-frame vertical acceleration from all MuJoCo
accelerometer samples is 0.013 m/s², against 0.003 m/s² from the actual change of velocity (`acc_world_z_mean_all`,
`dvz_over_T`). I did not isolate the cause of that 0.01 m/s²; MuJoCo's Euler integrator applies joint damping implicitly
after the sensors are computed (module 05 found 75 % of its computed-torque residual there), which would produce such a
mismatch, but I did not test it. Both errors are a few hundredths of a m/s² and are invisible in the velocity and attitude
NEES.

### The failure shown: decimating the IMU by picking samples

The red dashed line in the bias figure is the QEKF fed every second accelerometer sample instead of the mean of two. It
converges, confidently (accelerometer-bias NEES 1281), to a $b_{a,z}$ that is 0.069 m/s² wrong (`imu_pick_ba_z_err`).
0.066 m/s² of that is the even-sample mean of the vertical acceleration (`acc_world_z_mean_even`): impacts happen at the
same sample parity in every cycle, so the picked samples see a different average acceleration from the real one. Nothing
in the innovations looks wrong; I only found it because I had the truth to compare against. On hardware, use the IMU's
delta-velocity output or its internal anti-alias filter at the full rate, and check that the gait period is not a
multiple of the sample period you decimate by.

### Notes from the runs

- My first EKF run gave a $b_{a,z}$ estimate of −0.041 m/s² for a true +0.036, with a 1 mm/s² standard deviation. My first
  explanation was the foot rebound; checking the sample parity took one line and accounted for the whole offset. When a bias converges
  confidently to the wrong value, look for a systematic input error first, then the model.
- Cutting the contact noise to a third (0.01 m/s/√Hz, from the default 0.03 in `NOISE`) made the single-run attitude and
  velocity NEES 14.6 (overconfident); raising it to 0.1 made the velocity RMSE 0.050 m/s against 0.029 (`contact_noise_sweep`). The contact noise is the knob that sets how
  much the filter believes the feet, and it trades yaw-bias observability (better with low noise: 0.9 mrad/s error at 0.01,
  1.6 mrad/s at 0.1) against consistency.
- A foot friction of 0.2 or 0.12 in the slip trial made the trot fall within a second (module 08's QP found no feasible
  forces); 0.3 was the lowest I tried that the controller survived.
- Each foot touches down 50 times on the course (`touchdowns`), so the hysteresis detector counts no bounces with this gait; an
  earlier gait of module 09 made the FL foot bounce once in some cycles (59 touchdowns), which the 60 ms delay keeps out of the filter.

### Tips and pitfalls

- Frames. Write down whether $\omega$ is body or world, and whether the attitude error is on the left (world) or the right
  (body). The QEKF here uses a body-frame error, the InEKF a world-frame one; their attitude covariances are not comparable
  without rotating by $\hat R$ (`run_filter` does this for the yaw standard deviation).
- Lever arms. The gyro term $-\omega\times f$ was 0.149 m/s of the 0.077 m/s lateral velocity in the worked example. Drop it
  and the trot's roll oscillation becomes lateral velocity noise. The IMU is 4.2 cm above the base origin; estimate the IMU
  frame, or carry the lever arm everywhere.
- Timing. Sensor values and state must belong to the same instant. In MuJoCo, after `mj_step` the sensors belong to the
  previous state. On hardware, the encoder and IMU timestamps must be aligned to well under a millisecond (module 06 measured
  a 6 ms offset between two IMUs by cross-correlation).
- Tuning order. Set the IMU densities from the datasheet or an Allan plot (module 06) and do not touch them. Then tune the
  kinematic sd and the contact noise on a run with ground truth until the velocity NEES is near 3 per 3 dof. Only then tune
  the slip test. Tuning all three at once hides which one is wrong.
- What healthy plots look like. Velocity and tilt errors bounded and inside their 3σ bands; position and yaw errors that
  wander and covariances that grow; biases that converge after the body has turned; ANEES near the dimension. Broken: a yaw
  σ that shrinks (false observability), a bias that converges to a value with a σ ten times smaller than its error (an
  unmodelled systematic input), a NEES in the hundreds after a transient (linearisation at a bad estimate).
- Sanity checks that cost one line. The leg-velocity identity against the simulator's foot velocity (it should be
  1e-14, not 1e-3); the robot standing still for 2 s (velocity estimate below 1 cm/s, biases moving); the filter run with
  noise-free sensors (it should be nearly perfect, otherwise there is a bug and not a tuning problem).
- Contact. The gait clock and a 12 N threshold on the true force agree on 94.6 % of samples (`schedule_vs_force_agreement`). Neither
  tells you when the foot has stopped moving; that is what the delay and the slip test are for.

### Limits and what hardware changes

- MuJoCo's foot is a soft sphere with a 23 mm peak overlap; the Go2's rubber foot is stiffer but compresses, and real
  ground is not rigid. The rebound and rolling effects keep their form on hardware, with different constants: fit the
  delay and the effective radius on the robot, the same way `rolling_fit` does.
- Real legs flex under load; this is a kinematic bias of the same kind as the rolling foot, and VILENS-style estimators model it as a velocity bias of the leg
  factor (chapter 9 of this repository describes it).
- Encoders on geared motors see backlash and gear compliance that the kinematic model does not. Joint velocity from
  backward differences at 500 Hz already had 0.074 rad/s rms noise in module 06; a real joint-velocity estimate needs a
  filter that does not add delay at touchdown.
- Everything here is open loop: the controller reads the simulator's state. Closing the loop (module 09 on the InEKF
  estimate) adds the coupling where estimation errors change the gait that produces them; the velocity RMSE of 0.03 m/s is
  inside module 09's tracking band of ±(0.05 + 0.1|v|) m/s, which suggests it would work, but I did not run it.

### Where this sits in the robot

Velocity and attitude from these filters are what the balance and locomotion controllers of modules 08 and 09 need at the
control rate, and they are the part that is observable: 0.03 m/s and half a degree here. Position and yaw are not
observable from the robot's own sensors, and the 1 to 3 % drift per distance measured here is what the lidar odometry and
pose graph of module 13 have to remove, and what the elevation map of module 12 inherits between scans. A factor-graph
smoother over the same leg and IMU factors (preintegrated, as in the SLAM Handbook's leg-odometry chapter) is the natural
next step when exteroceptive measurements arrive late or need relinearising. The open problems are the ones the failures
above point at: contact that is neither on nor off (soft, slipping, rolling feet), height without a map, and biases that
absorb model errors without anyone noticing.

## References

- M. Bloesch, M. Hutter, M. A. Hoepflinger, S. Leutenegger, C. Gehring, C. D. Remy, R. Siegwart, "State estimation for
  legged robots: consistent fusion of leg kinematics and IMU", Robotics: Science and Systems 2012. State with foot positions,
  the kinematic measurement $R^\top(d_i - p)$, observability of position and yaw.
- M. Bloesch, C. Gehring, P. Fankhauser, M. Hutter, M. A. Hoepflinger, R. Siegwart, "State estimation for legged robots on
  unstable and slippery terrain", IROS 2013. Rejecting kinematic measurements of slipping feet.
- R. Hartley, M. Ghaffari, R. M. Eustice, J. W. Grizzle, "Contact-aided invariant extended Kalman filtering for robot state
  estimation", International Journal of Robotics Research 39(4), 2020; arXiv:1904.09251. $SE_{K+2}(3)$ state, right-invariant
  error, the $A$ matrix with $g$, the bias augmentation, the left-invariant kinematic measurement and contact augmentation.
- A. Barrau, S. Bonnabel, "The invariant extended Kalman filter as a stable observer", IEEE Transactions on Automatic
  Control 62(4), 2017. Group-affine dynamics and the log-linear property.
- J. Solà, J. Deray, D. Atchuthan, "A micro Lie theory for state estimation in robotics", arXiv:1812.01537. Exp, Log,
  adjoints and Jacobians used for $SE_K(3)$ here.
- S. Umeyama, "Least-squares estimation of transformation parameters between two point patterns", IEEE Transactions on
  Pattern Analysis and Machine Intelligence 13(4), 1991.
- J. Sturm, N. Engelhard, F. Endres, W. Burgard, D. Cremers, "A benchmark for the evaluation of RGB-D SLAM systems", IROS
  2012. ATE and RPE definitions.
- Y. Bar-Shalom, X. R. Li, T. Kirubarajan, *Estimation with Applications to Tracking and Navigation*, Wiley 2001. NEES and its
  chi-square bounds for Monte Carlo averages.
- SLAM Handbook (2025), leg-odometry chapter: the stance-foot velocity with the lever-arm term, contact estimation from force
  patterns, contact and velocity preintegration (via the repository's notes, `handbook-leg-odometry`).
- Modules [00](../m00_math/README.md), [04](../m04_kinematics/README.md), [06](../m06_sensors/README.md),
  [09](../m09_locomotion/README.md) of this repository, and [chapter 9](../../docs/09-state-estimation.md) (leg odometry on the
  Gazebo stack, where the legs read 12 % slow).
