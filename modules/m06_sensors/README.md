# Module 06 · Sensors: IMU, joint encoder and foot contact models, Allan variance, calibration and time offset

## Objective

A state estimator for the Go2 reads a gyro, an accelerometer, twelve joint encoders and some measure of foot contact. This module
builds models of those sensors on top of MuJoCo's noise-free sensors, then measures what the models predict: how the Allan
variance of a static record recovers the noise parameters, how well a static gyro bias and an accelerometer calibration can be
estimated, how a time offset between two IMUs is found by cross-correlation, and how often a thresholded contact force is wrong
during a gait.

| Level | Content | Applied on the Go2 |
|---|---|---|
| Fundamental | gyro, accelerometer, encoder and touch sensors in a derived MJCF; white noise, bias random walk, quantisation, saturation, scale and misalignment; encoder quantisation and finite-difference velocity | MuJoCo's sensors checked against the kinematics of a rig-driven base motion; encoders during an open-loop trot |
| Intermediate | Allan variance from first principles, fitted to $N$, $K$, $Q$; static gyro bias and its optimal averaging time; six-parameter-per-axis accelerometer calibration from known orientations | 4 h static records; a 30 s MuJoCo stand; 18 poses of a welded calibration rig |
| Advanced | orientation-free accelerometer calibration; time offset between two IMUs by cross-correlation with sub-sample interpolation; contact detection with threshold and hysteresis | base IMU against a second IMU on the lidar mount of the Gazebo URDF; 8 s open-loop trot |

After this module a reader can write a discrete IMU noise model from datasheet densities, read $N$ and $K$ off an Allan plot,
choose how long to average a static bias, calibrate an accelerometer with or without a rig, and say when a cross-correlation
time offset or a contact threshold can be trusted.

![Sensor models of this module](figures/sensor_model_diagram.png)

## Prerequisites

- [00 · Mathematical foundations](../m00_math/README.md): the SO(3) logarithm (`rotations.log_so3`) and the Levenberg-Marquardt
  solver (`optim.levenberg_marquardt`), both reused here.
- [02 · Robot description](../m02_description/README.md): the Gazebo URDF and its parser. The second IMU is placed at
  `lidar_link` as parsed from that URDF, and the Gazebo IMU noise settings are read from it.
- Probability: mean, variance, independent Gaussian and uniform variables, Brownian motion as the integral of white noise.
  Rigid-body kinematics: angular velocity, the derivative of a rotating vector.

In the tutorial, [chapter 8, task 2.5](../../docs/08-robot-and-sensors.md#25-imu-gravity-points-up) checks the sign and noise
of the Gazebo IMU on the running stack, [task 4](../../docs/08-robot-and-sensors.md#task-4-compare-with-the-real-go2) compares
the simulated sensors with the real Go2's, and [chapter 9](../../docs/09-state-estimation.md#failures-worth-knowing-about)
shows what an unestimated gyro bias does to the odometry.

## Theory

Notation: $R$ rotates base-frame vectors into the world frame, $\omega$ is the base angular velocity in the base frame,
$\alpha = \dot\omega$, $g = (0, 0, -9.81)$ m/s² is gravity in the world frame, $\Delta t$ is a sample period, and $h = 2$ ms the
physics step. A continuous white noise of density $N$ has $E[n(t)n(s)] = N^2\delta(t-s)$.

### Fundamental level

#### What an IMU measures

A gyro at a point of a rigid body measures $\omega$ in its own frame; every point of the body has the same $\omega$. An
accelerometer measures specific force, the acceleration minus gravity, in its own frame:

$$f = R^\top(\ddot p - g).$$

At rest $\ddot p = 0$ and $f = R^\top(0, 0, 9.81)$: a level accelerometer reads $+g$ upward. Two IMUs on the same body at
$p_A$ and $p_B = p_A + R r$, $r$ constant in the base frame, see different specific forces. Differentiating twice with
$\dot R = R[\omega]$:

$$\dot p_B = \dot p_A + R(\omega\times r),\qquad \ddot p_B = \ddot p_A + R\big(\alpha\times r + \omega\times(\omega\times r)\big)
\quad\Rightarrow\quad f_B = f_A + \alpha\times r + \omega\times(\omega\times r).$$

On the Go2 the Menagerie MJCF puts its `imu` site at $(-0.02557, 0, 0.04232)$ m in the base frame (`go2.xml`), while the Gazebo URDF
puts `imu_link` at the trunk origin (`go2_gazebo.urdf`, `imu_joint`): 4.94 cm apart. At 1 rad/s the centripetal term alone is
$\omega^2\lvert r\rvert = 0.049$ m/s², three times the per-sample accelerometer noise configured below.

#### MuJoCo's sensors and its integrator

MuJoCo's `gyro`, `accelerometer`, `framequat`, `jointpos`, `jointvel` and `touch` sensors return noise-free values at the current
state. The checks below rely on how the default (Euler) integrator steps the state $(p_k, v_k)$ with the acceleration $a_k$
computed at that state:

$$v_{k+1} = v_k + h\,a_k,\qquad p_{k+1} = p_k + h\,v_{k+1}\quad\Rightarrow\quad p_{k+1} - 2p_k + p_{k-1} = h(v_{k+1} - v_k) = h^2 a_k ,$$

$$R_{k} = R_{k-1}\,\mathrm{Exp}(h\,\omega_{k})\quad\Rightarrow\quad \omega_k = \mathrm{Log}(R_{k-1}^\top R_k)/h .$$

The rotation identity is exact, so the gyro must agree with it to rounding. The position identity is exact for the base origin;
for the IMU site, which also moves by rotation, it holds to first order in $h$.

#### Discrete noise from continuous densities

A sensor sampled every $\Delta t$ averages the continuous white noise over the sample. The average of $n(t)$ over $\Delta t$ has
variance $\frac{1}{\Delta t^2}\int_0^{\Delta t}\!\!\int_0^{\Delta t} N^2\delta(t-s)\,ds\,dt = N^2/\Delta t$, so the discrete model is

$$y_k = Q\big(\mathrm{sat}(M x_k + b_k + n_k)\big),\qquad n_k \sim \mathcal N(0, N^2/\Delta t),\qquad
b_{k+1} = b_k + K\sqrt{\Delta t}\,w_k,\quad w_k \sim \mathcal N(0, 1),$$

with $x_k$ the truth, $M$ scale factor and misalignment, $b$ a bias that random-walks with density $K$ ($\mathrm{Var}\,b(t) = K^2 t$),
$\mathrm{sat}$ the range limit and $Q$ a uniform quantiser of step $q$. When the noise spans several steps the quantisation error
is close to uniform on $[-q/2, q/2]$, with variance

$$\frac1q\int_{-q/2}^{q/2} e^2\,de = \frac{q^2}{12}.$$

Per sample it adds to the white noise, so the effective density is $N_{\mathrm{eff}}^2 = N^2 + q^2\Delta t/12$.

Configured values (chosen for this module, of the order of a consumer MEMS IMU; not a Go2 datasheet), at 250 Hz:

| | white $N$ | bias walk $K$ | step $q$ | per-sample sd $N/\sqrt{\Delta t}$ | $N_{\mathrm{eff}}$ |
|---|---|---|---|---|---|
| gyro | $1.0\cdot10^{-4}$ rad/s/√Hz | $2.0\cdot10^{-5}$ rad/s²/√Hz | 2000 °/s / 32768 = $1.07\cdot10^{-3}$ rad/s | $1.58\cdot10^{-3}$ rad/s | $1.019\cdot10^{-4}$ |
| accelerometer | $1.0\cdot10^{-3}$ m/s²/√Hz | $1.0\cdot10^{-4}$ m/s³/√Hz | 16 g / 32768 = $4.79\cdot10^{-3}$ m/s² | $1.58\cdot10^{-2}$ m/s² | $1.004\cdot10^{-3}$ |

The accelerometer also has $M = \mathrm{diag}(1.010, 0.992, 1.004)(I + E)$ with off-diagonal misalignments $E$ up to $4\cdot10^{-3}$
and a bias $b_0 = (0.05, -0.03, 0.08)$ m/s². For comparison, the Gazebo IMU of this repository (`go2_gazebo.urdf`,
`imu_sensor`) has 100 Hz, a per-sample gyro sd of $2\cdot10^{-4}$ rad/s and no bias model: $N = 2\cdot10^{-4}\sqrt{0.01} = 2\cdot10^{-5}$
rad/s/√Hz, five times lower than the gyro above, and $K = 0$.

#### Joint encoder

An encoder of step $\delta$ reports $\hat\theta_k = \delta\,\mathrm{round}(\theta_k/\delta)$ with error $e_k$ of variance $\delta^2/12$. The
backward-difference velocity $(\hat\theta_k - \hat\theta_{k-1})/\Delta t$ carries the error $(e_k - e_{k-1})/\Delta t$. If successive errors
are independent, its distribution is the triangle on $\pm\delta/\Delta t$ and

$$\mathrm{Var} = \frac{2\,\delta^2/12}{\Delta t^2}\quad\Rightarrow\quad \mathrm{rms} = \frac{\delta}{\sqrt6\,\Delta t}.$$

With 14 bits per joint revolution, $\delta = 2\pi/2^{14} = 3.83\cdot10^{-4}$ rad, and at 500 Hz the velocity noise is 0.0783 rad/s rms,
while the angle error is only $1.11\cdot10^{-4}$ rad rms. Independence fails when a joint moves less than $\delta$ per sample.

### Intermediate level

#### Allan variance

Integrate the rate, $\theta(t) = \int_0^t y$, and form averages over clusters of length $\tau = m\Delta t$:
$\bar y_j = (\theta_{(j+1)m} - \theta_{jm})/\tau$. The Allan variance is half the mean squared difference of successive averages,

$$\sigma^2(\tau) = \tfrac12 E\big[(\bar y_{j+1} - \bar y_j)^2\big] = \frac{1}{2\tau^2} E\big[(\theta_{k+2m} - 2\theta_{k+m} + \theta_k)^2\big].$$

The overlapping estimator averages the right-hand side over every start $k$, not only multiples of $m$. A constant added to $y$
adds a linear term to $\theta$, which the second difference removes, so the code subtracts the mean before integrating.

White noise: each average has variance $N^2/\tau$ and two averages are independent, so $\sigma^2 = N^2/\tau$, a line of slope $-1/2$ in
Allan deviation; it reads $N$ at $\tau = 1$ s.

Bias random walk: $\bar y_{j+1} - \bar y_j = \frac1\tau\int_0^\tau \big(b(s+\tau) - b(s)\big)ds$. Two increments of $b$ over windows of
length $\tau$ starting at $s$ and $s'$ have covariance $K^2(\tau - \lvert s - s'\rvert)$, and

$$\mathrm{Var}(\bar y_{j+1} - \bar y_j) = \frac{K^2}{\tau^2}\int_0^\tau\!\!\int_0^\tau (\tau - \lvert s - s'\rvert)\,ds\,ds' = \frac{K^2}{\tau^2}\cdot\frac{2\tau^3}{3}
\quad\Rightarrow\quad \sigma^2 = \frac{K^2\tau}{3},$$

slope $+1/2$, reading $K$ at $\tau = 3$ s. Angle quantisation (an integrated signal quantised, as an encoder differentiated to a rate)
gives $\bar y_{j+1} - \bar y_j = (e_{k+2m} - 2e_{k+m} + e_k)/\tau$ with $\mathrm{Var}\,e = Q^2 = \delta^2/12$, so $\sigma^2 = 6Q^2/(2\tau^2) = 3Q^2/\tau^2$.
Per-sample rate quantisation, as in the IMU model, is white and goes into $N_{\mathrm{eff}}$, not $Q$. The fitted model is

$$\sigma^2(\tau) = \frac{3Q^2}{\tau^2} + \frac{N^2}{\tau} + \frac{K^2\tau}{3},$$

linear in $(3Q^2, N^2, K^2/3)$. Each row is divided by the measured $\sigma^2(\tau)$ so every octave of $\tau$ weighs the same.

The minimum of the white plus random-walk curve is at $\tau = \sqrt3 N/K$: 8.8 s for the gyro and 17.4 s for the accelerometer.

#### Static gyro bias

Averaging the gyro over $[0, T]$ while still estimates the bias. Relative to the bias at the end of the window, where it will be
used, the error is $\bar n + \frac1T\int_0^T (b(t) - b(T))\,dt$. With $b(T) - b(t) = \int_t^T K\,dW$, the integral equals
$\int_0^T s\,K\,dW(s)$, of variance $K^2T^3/3$. Hence

$$\mathrm{sd}(\hat b - b(T)) = \sqrt{\frac{N_{\mathrm{eff}}^2}{T} + \frac{K^2 T}{3}},\qquad T^\star = \frac{\sqrt3\,N_{\mathrm{eff}}}{K}.$$

Worked on the gyro: $T^\star = \sqrt3\cdot1.019\cdot10^{-4}/2\cdot10^{-5} = 8.8$ s, with an error sd of $4.9\cdot10^{-5}$ rad/s at $T = 10$ s.
Averaging longer makes it worse: at 200 s the sd is $1.6\cdot10^{-4}$ rad/s.

#### Accelerometer calibration with known orientations

At static pose $i$ the true specific force is $f_i = R_i^\top(0, 0, g)$ and the averaged reading is $y_i = M f_i + b$. Transposed and
stacked, this is linear in the 12 unknowns:

$$\begin{bmatrix} f_i^\top & 1\end{bmatrix}\begin{bmatrix} M^\top \\ b^\top\end{bmatrix} = y_i^\top,\qquad i = 1\dots n,$$

solved by least squares. It needs at least four poses whose $f_i$ are not coplanar. The rig here holds 18 poses: gravity along
$\pm x, \pm y, \pm z$ of the base and along the 12 edge diagonals.

### Advanced level

#### Orientation-free accelerometer calibration

Without a rig, only $\lvert f_i\rvert = g$ is known. Any rotation $Q$ leaves the norm unchanged, so from magnitudes only the
upper-triangular factor $U$ of $M^{-1} = QU$ (QR decomposition) is observable: 6 entries plus 3 biases. The residual and its
Jacobian, with $z_i = y_i - b$ and $w_i = U z_i$:

$$r_i = \lvert w_i\rvert - g,\qquad \frac{\partial r_i}{\partial U_{jk}} = \frac{w_{ij}\,z_{ik}}{\lvert w_i\rvert}\ (j \le k),\qquad
\frac{\partial r_i}{\partial b} = -\frac{w_i^\top U}{\lvert w_i\rvert}.$$

Nine unknowns need at least nine poses in general position; module 00's Levenberg-Marquardt solves it from $U = I$, $b = 0$.

#### Time offset by cross-correlation

If sensor B reports at time $t$ what A sees at $t - d$, $b(t) = a(t - d)$, then $c(k) = \sum_n a_n b_{n+k}$ peaks at $k = d/\Delta t$. A
parabola $c(k_0 + x) \approx c_0 + \beta x + \gamma x^2$ through the peak and its two neighbours gives $\beta = (c_+ - c_-)/2$,
$\gamma = (c_+ - 2c_0 + c_-)/2$ and the sub-sample peak

$$x^\star = -\frac{\beta}{2\gamma} = \frac{c_- - c_+}{2(c_- - 2c_0 + c_+)},\qquad \hat d = (k_0 + x^\star)\,\Delta t .$$

Two gyros on one rigid body see the same $\omega$, each in its own frame; the norm $\lvert\omega\rvert$ does not depend on the mounting
rotation, so it is the signal correlated here. If the motion is periodic with period $P$, then $c(k) = c(k + P/\Delta t)$, and an
offset larger than $P/2$ cannot be told from one shifted by $P$.

#### Contact from force

A foot force sensor reads $\tilde F = F + \epsilon$, $\epsilon \sim \mathcal N(0, \sigma_F^2)$. The detector reports contact when
$\tilde F > F_{\mathrm{th}}$; with hysteresis it switches on above $F_{\mathrm{on}}$ and off below $F_{\mathrm{off}} < F_{\mathrm{on}}$. In swing, $F = 0$
and a false contact occurs with probability $1 - \Phi(F_{\mathrm{th}}/\sigma_F)$. Worked: at $F_{\mathrm{th}} = 6$ N, $\sigma_F = 3$ N this is
2.3% of swing samples; the trot below spends 27.6% of foot-samples in swing (`contact_truth_duty`), so 0.63% of all samples. The
measured false-contact rate is 0.64%. Missed contacts come from the force ramp at touch-down and lift-off, where $F < F_{\mathrm{th}}$
while the foot already touches. The truth is geometric: the foot sphere overlaps the floor (MuJoCo contact distance < 0).

### Worked example: the standing Go2 through the sensor models

The numbers below follow one standing Go2 through the models of this module. They are computed by `worked_example()` in
`validate.py` and stored under `worked_example` in `results.json`. The physical picture: the robot stands still, so its
accelerometer feels only the floor pushing up against gravity, its gyro feels nothing, and every deviation from that in the
readings is a sensor error that an estimator downstream would take for motion.

*Accelerometer.* On the MuJoCo stand the true specific force is $f = (0.1388,\ 0.0000,\ 9.8090)$ m/s² (`static_acc_truth_mean`).
Its direction gives the tilt: with $f = R^\top(0, 0, g)$ and a pure pitch $\theta$, $f_x = -g\sin\theta$, so

$$\theta = -\arcsin\frac{f_x}{\lvert f\rvert} = -\arcsin\frac{0.1388}{9.8100} = -0.81^\circ ,$$

nose up in REP-103 signs. Averaging many samples removes the white noise but not the scale, misalignment and bias, so the mean
raw reading is $\bar y = M f + b_0$. Row by row, with $M = \operatorname{diag}(1.010, 0.992, 1.004)(I + E)$ and the entries
of $E$ from `M_ACC` in `validate.py`:

$$Mf = \begin{pmatrix} 1.010\,(0.1388 + 0.003 \cdot 0.0000 - 0.002 \cdot 9.8090) \\ 0.992\,(0.001 \cdot 0.1388 + 0.0000 + 0.004 \cdot 9.8090) \\ 1.004\,(0.002 \cdot 0.1388 - 0.001 \cdot 0.0000 + 9.8090)\end{pmatrix}
= \begin{pmatrix} 0.1204 \\ 0.0391 \\ 9.8485\end{pmatrix}\ \text{m/s}^2,\qquad
\bar y = Mf + \begin{pmatrix} 0.05 \\ -0.03 \\ 0.08\end{pmatrix} = \begin{pmatrix} 0.1704 \\ 0.0091 \\ 9.9285\end{pmatrix}\ \text{m/s}^2 .$$

Read as gravity, $\bar y$ says the base is tilted 0.985° instead of 0.811°: the angle between $\bar y$ and $f$ is 0.180°
(`attitude_err_deg`), and $\lvert\bar y\rvert$ exceeds $g$ by 0.120 m/s². A lidar point 5 m away, placed with that attitude, lands
$5 \tan 0.180^\circ = 15.7$ mm too high or too low (`height_err_at_5m_m`). That is how an uncalibrated accelerometer shows up in a
height map ([module 12](../m12_perception/README.md)): as a tilted floor. Calibration (intermediate level) brings the direction
error to 0.021°.

*Gyro.* Still, the true rate is close to zero (Failure analysis has the creep), so the reading is the bias plus noise. The largest
configured bias, 4 mrad/s on $x$, integrates to $0.004 \times 60 = 0.24$ rad (13.8°) of roll in one minute. After a 10 s still
average the bias error has the standard deviation of the static-bias formula,

$$\mathrm{sd} = \sqrt{\frac{N_{\mathrm{eff}}^2}{T} + \frac{K^2 T}{3}} = \sqrt{\frac{(1.019\cdot10^{-4})^2}{10} + \frac{(2.0\cdot10^{-5})^2 \cdot 10}{3}} = 4.87\cdot10^{-5}\ \text{rad/s},$$

which integrates to $4.87\cdot10^{-5} \times 60 = 2.9\cdot10^{-3}$ rad (0.17°) per minute. The white noise alone integrates to an angle random
walk of $N\sqrt{T} = 10^{-4}\sqrt{60} = 7.7\cdot10^{-4}$ rad (0.044°) over the same minute. After a good static calibration the
left-over bias still drifts four times more than the white noise, which is why the estimators of [module 11](../m11_estimation/README.md)
keep the bias in their state. [Chapter 9](../../docs/09-state-estimation.md#failures-worth-knowing-about) measured the cost on
the Gazebo stack: with a 0.005 rad/s bias injected, estimating it online cut a mission's ATE from 32 to 2.6 cm.

*Encoders.* With a 14-bit encoder, $\delta = 2\pi/2^{14} = 3.83\cdot10^{-4}$ rad, and at 500 Hz the backward-difference velocity
noise is $\delta/(\sqrt6\,\Delta t) = 3.83\cdot10^{-4}/(2.449 \times 0.002) = 0.0783$ rad/s per joint. Leg odometry turns joint
velocities into a foot velocity with the leg Jacobian of [module 04](../m04_kinematics/README.md), $\dot p = J\dot q$. With
independent joints of equal noise $\sigma_{\dot q}$, each foot velocity component $i$ has

$$\sigma_{\dot p_i} = \sqrt{\textstyle\sum_j J_{ij}^2\,\sigma_{\dot q}^2} = \sigma_{\dot q}\,\lVert J_{i,:}\rVert .$$

At the standing pose the FL rows of $J$ have lengths 0.298, 0.266 and 0.191 m/rad (from `J_FL_stand`), so the foot velocity noise is
(23.3, 20.9, 15.0) mm/s per sample (`foot_vel_sd_xyz`) while the joints move, while the position noise from the same encoders is only
(0.033, 0.029, 0.021) mm (`foot_pos_sd_xyz`). Differentiation, not resolution, sets the noise of leg odometry: at the 0.2 m/s walking
speed of chapter 9, the forward component of one 500 Hz sample of one foot carries noise of 12% of that speed before any averaging.
These figures assume successive quantisation errors are independent, which holds while each joint moves at least one step per
sample. On a joint that stands still the error is constant, so the differentiated noise is near zero, with a one-step spike of
$\delta/\Delta t = 0.19$ rad/s whenever the reading flips (Failure analysis).

## Implementation

| Equation | Function | Notes |
|---|---|---|
| derived model | `sensors.build_model()` | `MjSpec` from `scene.xml`; adds `imu_lidar` at `lidar_link` of the Gazebo URDF (`lidar_mount()`, via module 02's `parse_urdf`), gyro/accelerometer/framequat at both sites, `jointpos`/`jointvel` for 12 joints, a touch site of radius 1.2 × foot radius per foot, and a mocap body `rig` with an inactive weld to the base (time constant 4 ms) |
| discrete noise model | `Inertial.corrupt()` | order: $M$, bias walk, white noise, saturation, quantisation; vectorised over time |
| encoder | `encoder()` | mid-tread quantiser, backward difference |
| Allan variance | `allan()`, `allan_nonoverlap()`, `log_taus()` | cumulative sum after removing the mean; non-overlapping version kept as an independent check |
| $\sigma^2(\tau)$ fit | `allan_fit()` | weighted least squares with an active set that drops a negative coefficient |
| $\mathrm{sd}(\hat b)$ | `bias_sd()` | |
| known-orientation calibration | `calib_known()` | `lstsq` on the $n \times 4$ system |
| orientation-free calibration | `calib_unknown()`, `triangular_factor()` | analytic Jacobian, module 00's `levenberg_marquardt` |
| cross-correlation, parabola | `xcorr()`, `xcorr_offset()` | normalised over the overlap at each lag |
| contact detector | `detect_contact()`, `smooth_force()`, `toggles()` | |

`sensors.py` calls MuJoCo only to build and compile the model. `validate.py` runs the simulations: after every physics step it
calls `mj_forward` so that sensor data, site poses and `qpos` refer to the same time, which the finite-difference checks need.

Design choices:
- Noise is added in Python to MuJoCo's noise-free sensors, so one simulation can be corrupted many times with different seeds and
  the truth stays available.
- The IMU runs at 250 Hz (every second physics step), encoders and force sensors at 500 Hz.
- The calibration rig is a weld to a mocap body. With the default weld time constant (20 ms) the base sagged 0.09° under gravity in a
  prototype run (not in `results.json`); at 4 ms the sag is 0.0075° (`rig_sag_deg_max`), which puts at most $1.3\cdot10^{-3}$ m/s² of error into the rig's
  reference specific force (`rig_truth_vs_ref_max`).
- The trot is open loop: joint PD ($k_p = 60$, $k_d = 2$) to the standing pose plus $\sin^2$ swing bumps of 0.3 rad (thigh) and
  −0.6 rad (calf), diagonal pairs alternating, period 0.5 s. After 8 s the base is at 0.232 m height and tilted 4.6°
  (`trot_final_base_z`, `trot_final_tilt_deg`).

## Experiment

```bash
.venv-modules/bin/python modules/m06_sensors/validate.py            # results.json, figures/, media/; 96 s wall on this shared machine
.venv-modules/bin/python modules/m06_sensors/validate.py --no-media # same numbers, no rendering
.venv-modules/bin/python modules/m06_sensors/validate.py --pitfalls-only   # rig session, pitfalls and worked example, about 5 s
.venv-modules/bin/python -m pytest -q modules/m06_sensors           # 16 tests, 4 s at load 2
```

Seeds are fixed in `validate.py` (`default_rng(1)` to `default_rng(8)`, 100 to 149 for the scatter check). The runs, in order:

1. Rig motion: the base welded to the rig, which follows sinusoids in position (3 to 5 cm) and rotation (0.2 to 0.4 rad) that ramp
   in over 0.5 s, logged for 3 s.
2. Static stand: `sim.stand` with 3 s settling, then 30 s logged; then 60 s more and 10 s logged to see whether the base has stopped.
3. Noise statistics: $10^6$ white samples, 2000 bias walks of 100 s, $10^6$ quantised uniform values.
4. Allan variance: 4 h at 250 Hz per sensor, the noise model applied to the mean static truth of run 2. Simulating 4 h step by
   step would take 7.2 M physics steps, which this shared machine was not used for; the 30 s of simulated stand show that the truth
   is constant except for the creep discussed in Failure analysis. Also 1 h of white noise alone, and 1 h of the Gazebo IMU setting.
5. Gyro bias: 400 synthetic records of 200 s (one axis each) for $T$ from 0.5 to 200 s; then the 30 s MuJoCo stand corrupted once.
6. Calibration rig: 18 poses, each 0.4 s of min-jerk slerp and 0.8 s of hold; the accelerometer is averaged over the last 0.6 s of
   each hold. The bias walk runs through the whole 21.6 s session.
7. Trot: 1 s standing, then 8 s of trot, logged at 500 Hz. Used for the encoders, the time offset and contact detection. The
   lidar IMU's gyro is delayed by 3 physics steps (6 ms, 1.5 IMU samples); both gyros get independent noise.

## Validation

Thresholds were fixed in `validate.ACCEPT` before the first full run; `test_sensors.py` asserts the same ones and that no row is missed.
Three rows that missed in the first run were fixed by a better detector, a better-designed estimator test and a corrected measurement (see Failure analysis); no threshold changed.

| Check | Measured | Acceptance | Source (`results.json`) |
|---|---|---|---|
| MuJoCo gyro vs free-joint $\omega$, max abs, rig motion | 4.2e-15 rad/s | < 1e-12 | `gyro_vs_base_omega_max` |
| `framequat` vs normalised base quaternion, max abs | 1.0e-15 | < 1e-12 | `quat_vs_base_quat_max` |
| `jointpos` vs `qpos`, max abs | 0 | < 1e-12 | `jointpos_vs_qpos_max` |
| `jointvel` vs `qvel`, max abs | 0 | < 1e-12 | `jointvel_vs_qvel_max` |
| `touch` vs `sim.foot_forces` normal force, trot, max abs | 0 N | < 1e-6 N | `touch_vs_foot_forces_max_N` |
| gyro vs $\mathrm{Log}(R_{k-1}^\top R_k)/h$, relative rms | 2.4e-14 | < 1e-2 | `gyro_vs_rotation_fd_rel_rms` |
| accelerometer vs $R^\top(\ddot p - g)$ by second difference, relative rms | 8.3e-5 | < 1e-2 | `acc_vs_position_fd_rel_rms` |
| lidar IMU vs base IMU + $\alpha\times r + \omega\times(\omega\times r)$, relative rms | 1.1e-4 | < 1e-2 | `lever_arm_rel_rms` |
| static stand: $\lvert\bar f\rvert - g$ | 1.4e-5 m/s² | < 1e-3 | `static_acc_norm_minus_g` |
| white noise sample sd vs $N/\sqrt{\Delta t}$, max relative error, 3 axes | 1.7e-3 | < 0.01 | `white_sd_rel_err` |
| bias walk variance at 100 s vs $K^2 T$, 2000 runs | 0.026 | < 0.10 | `bias_rw_var_rel_err` |
| quantisation error rms vs $q/\sqrt{12}$ | 2.1e-4 | < 0.02 | `quant_err_rms_rel_err` |
| encoder angle error rms vs $\delta/\sqrt{12}$, trot | 0.017 | < 0.05 | `encoder_angle_err_rms_rel_err` |
| encoder velocity quantisation error rms vs $\delta/(\sqrt6\Delta t)$ | 0.054 (0.0741 vs 0.0783 rad/s) | < 0.10 | `encoder_vel_quant_rms_rel_err` |
| overlapping Allan sum at $k = jm$ vs cluster-mean estimator, max relative | 2.2e-13 | < 1e-12 | `allan_overlap_subset_identity` |
| white noise $\sigma^2$ vs $N^2/\tau$, mean of 16 records, every $\tau$ with ≥ 100 clusters, max relative | 0.019 (one record: 0.081) | < 0.05 | `allan_white_rel_err_max` |
| fitted gyro $N$ vs $N_{\mathrm{eff}}$ | 1.0e-3 | < 0.03 | `allan_gyro_N_rel_err` |
| fitted gyro $K$ vs configured | 5.2e-3 | < 0.25 | `allan_gyro_K_rel_err` |
| fitted accelerometer $N$ vs $N_{\mathrm{eff}}$ | 1.1e-3 | < 0.03 | `allan_acc_N_rel_err` |
| fitted accelerometer $K$ vs configured | 0.078 | < 0.25 | `allan_acc_K_rel_err` |
| fitted $N$ of the Gazebo IMU setting vs $\sigma\sqrt{\Delta t}$ | 5.0e-3 | < 0.03 | `allan_gazebo_N_rel_err` |
| static bias error sd, Monte Carlo / predicted, max deviation over 9 values of $T$ | 0.072 | < 0.15 | `gyro_bias_mc_sd_ratio_max_dev` |
| 30 s MuJoCo stand: sensor bias error (true rate removed) / predicted sd, max over axes | 2.25 | < 3 | `gyro_bias_mujoco_err_in_sd` |
| known-orientation calibration: $M$ error, max entry | 1.1e-4 | < 1e-3 | `calib_known_M_err_max` |
| known-orientation calibration: $b$ error, max | 8.9e-4 m/s² | < 3e-3 | `calib_known_b_err_max` |
| orientation-free: $U$ error vs triangular factor of $M^{-1}$, max entry | 2.1e-4 | < 2e-3 | `calib_unknown_U_err_max` |
| orientation-free: $b$ error, max | 6.8e-4 m/s² | < 5e-3 | `calib_unknown_b_err_max` |
| orientation-free: LM converged (gradient test, 5 iterations) | 1 | 1 | `calib_unknown_converged` |
| own unnormalised correlation vs `scipy.signal.correlate`, max relative | 0 | < 1e-10 | `xcorr_vs_scipy_rel` |
| time offset 6 ms during the trot, abs error | 7.8e-4 ms | < 1 ms | `time_offset_err_ms` |
| time offset sweep 0 to 20 ms in 2 ms steps, max abs error | 0.011 ms | < 1 ms | `time_offset_sweep_max_err_ms` |
| 250 ms offset, record with the stand-to-trot start, abs error | 6.3e-3 ms | < 1 ms | `time_offset_with_transient_err_ms` |
| contact: lowest error rate over window (1 to 15 samples) and threshold (0 to 60 N), 4 feet × 8 s | 3.8% (15 samples, 2 N; plain threshold 6.7% at 6 N; fresh noise 4.0%) | < 5% | `contact_best_error_rate` |
| contact with 15-sample average and hysteresis (on 3.5 N, off 1 N): detected / true transitions | 1.00 (127 / 127) | ≤ 1.1 | `contact_hysteresis_toggle_ratio` |
| both MP4 files under 6 MB | 1 (1.33 MB, 1.06 MB) | 1 | `media_mp4_under_6MB` |

35 of 35 checks pass. Status: complete.

### MuJoCo's sensors against the kinematics

![MuJoCo sensors against finite differences and the lever-arm formula](figures/mujoco_sensor_checks.png)

The gyro equals $\mathrm{Log}(R_{k-1}^\top R_k)/h$ to $2.4\cdot10^{-14}$, as the Euler step predicts. The accelerometer equals the
second difference of the site position to $8.3\cdot10^{-5}$ relative; the residual is the first-order term of the site's rotation
about the base origin. Between the base IMU and the lidar IMU, $r = (0.0256, 0, 0.0577)$ m, the specific forces differ by 0.30 m/s²
rms during the rig motion (`lever_arm_acc_diff_rms`), and the lever-arm formula reproduces that difference to $1.1\cdot10^{-4}$.
On the standing robot the accelerometer mean is $(0.139, 0.000, 9.809)$ m/s² (`static_acc_truth_mean`): its norm is $g$ to
$1.4\cdot10^{-5}$ m/s² and the base is tilted 0.81° about $y$.

### Noise models and encoders

![Bias random walk, quantisation error, encoder velocity error](figures/noise_models.png)

The ±2 sd envelope of 200 bias walks follows $\pm 2K\sqrt t$. The quantiser error is flat on $\pm q/2$. The encoder velocity error
during the trot follows the triangle except for a peak at zero, discussed in Failure analysis.

### Allan variance

![Allan deviation of the gyro and accelerometer, 4 h static](figures/allan_deviation.png)

The fit returns $N = 1.020\cdot10^{-4}$ rad/s/√Hz and $K = 1.99\cdot10^{-5}$ rad/s²/√Hz for the gyro, against $N_{\mathrm{eff}} = 1.019\cdot10^{-4}$
and $K = 2.0\cdot10^{-5}$; for the accelerometer $N = 1.003\cdot10^{-3}$ and $K = 1.08\cdot10^{-4}$, against $1.004\cdot10^{-3}$ and
$1.0\cdot10^{-4}$. Compared with the unquantised $N$, the gyro fit is 2.0% high (`allan_gyro_N_rel_err_vs_unquantised`): the
quantisation term $q^2\Delta t/12$ has to be included before an Allan fit is compared with a datasheet density. The gyro fit puts
$Q = 0$, as expected for per-sample quantisation. The Gazebo setting has no bias walk: its Allan deviation falls with slope $-1/2$ at every
$\tau$, and the fit finds $K = 0$, $N = 1.97\cdot10^{-5}$ rad/s/√Hz.

### Static gyro bias

![Bias error against averaging time, and the creeping stand](figures/gyro_bias_averaging.png)

The Monte Carlo sd follows $\sqrt{N_{\mathrm{eff}}^2/T + K^2T/3}$ within 7.2% over $T$ = 0.5 to 200 s, with the minimum near $T^\star = 8.8$ s.
On the MuJoCo stand the estimate misses by 3.9 predicted sd when the robot's own creep is left in the error, and by 2.3 once the known true rate is removed; the right panel shows why.

### Accelerometer calibration

![Magnitude error per rig pose, raw and calibrated](figures/accel_calibration.png)

Raw readings miss $g$ by up to 0.160 m/s² (`calib_norm_err_raw_max`). After the known-orientation calibration the largest
magnitude error is $2.7\cdot10^{-3}$ m/s² and the largest direction error 0.021°; after the orientation-free calibration the
magnitude error is $2.0\cdot10^{-3}$ m/s². The known-orientation $M$ is within $1.1\cdot10^{-4}$ of the configured one per entry. The
calibration rig video shows the 18 poses: [calibration_rig.mp4](media/calibration_rig.mp4).

![Calibration rig, last pose](media/calibration_rig.png)

### Time offset

![Cross-correlation of the two gyros, offset sweep, periodic failure](figures/time_offset.png)

On the trot the 6 ms offset (1.5 samples) is recovered as 5.9992 ms, and every offset from 0 to 20 ms within 0.011 ms. The
parabola is accurate here because the correlation peak of $\lvert\omega\rvert$ spans several 4 ms samples (left panel).

### Contact detection

![Force, true and detected contact for FL; error rate against threshold](figures/contact_sensing.png)

The plain threshold is best at 6 N with 6.7% wrong samples: 0.64% false contacts and 6.1% missed contacts. Without noise the same
threshold rule still gets 1.7% wrong (`contact_ideal_best`). A plain threshold at 6 N switches 4.35 times as often as the truth,
because the noise crosses it repeatedly near touch-down and lift-off. Averaging the force over $w$ samples first cuts the noise to
$\sigma_F/\sqrt{w}$ and lets the threshold drop into the ramp: the lowest error over the threshold is 6.7, 5.4, 4.6, 4.3, 4.1, 4.0
and 3.8% for $w$ = 1, 3, 5, 7, 9, 11, 15 (`contact_error_rate_by_window`). The chosen detector is $w$ = 15 (30 ms), threshold 2 N, with
1.1% false and 2.7% missed contacts (`contact_best_window`, `contact_best_error_rate`); on a second noise realisation it gets 4.0%
(`contact_best_error_rate_fresh_noise`). Hysteresis with on = th + 2σ_F/√w = 3.5 N, off = max(th − 2σ_F/√w, th/2) = 1 N (rule fixed before the run)
gives 127 detected for 127 true transitions and 2.5% wrong samples; 92% of those lie within 10 ms of a true transition. The plain
threshold on the averaged force switches 1.14 times as often as the truth, so the hysteresis still helps. The average is centred
(non-causal); a causal one of the same length delays every transition by 7 samples (14 ms). The trot video shows MuJoCo's contact points and forces:
[trot_contacts.mp4](media/trot_contacts.mp4).

![Open-loop trot with contact forces](media/trot_contacts.png)

## Failure analysis

### The standing robot is not still

Shown in the right panel of the static gyro bias figure. After `sim.stand` with 3 s of settling, the base pitches at
$-2.9\cdot10^{-4}$ rad/s over the first 10 s of the record and $-1.7\cdot10^{-4}$ rad/s over the last 10 s
(`static_pitch_rate_first_10s`, `_last_10s`). Over the 30 s the base sinks 3.5 mm and pitches −0.39° (`static_base_z_change_mm`,
`static_pitch_change_deg`), and the feet slide up to 3.0 mm in the next 60 s (`static_foot_xy_drift_60s_mm`). The mean true rate
over the window is 3.4 predicted sd of the bias estimate (`gyro_bias_mujoco_truth_mean_in_sd`). From 93 to 103 s the
rate is down to $-1.6\cdot10^{-5}$ rad/s, 0.24 sd (`static_pitch_rate_t93_103s`). The cause of the
creep (soft contact, foot sliding, joint friction loss) was not separated. Check the truth, or the accelerometer, for
stillness before using a window for bias estimation; on this model that means waiting about 90 s after standing up.

What was wrong in the check: it compared the mean of the corrupted record with the sensor bias, $\bar y - b$. The record is
$y = \omega_{\mathrm{true}} + b + n$, so $\bar y - b = \bar\omega_{\mathrm{true}} + \bar n + (\bar b - b)$ and the first term, the robot's
creep, is not an error of the sensor model that the predicted sd $\sqrt{N_{\mathrm{eff}}^2/T + K^2T/3}$ describes. With
$\bar\omega_{\mathrm{true}}$ = 3.4 sd on the worst axis the criterion could not hold whatever the sensor does. The simulator knows
$\omega_{\mathrm{true}}$, so the check now removes it: $\overline{(y - \omega_{\mathrm{true}})} - b$. The largest of three axes is
then 2.25 sd (before 3.87), as expected for the maximum of three standard normals. A real robot has no $\omega_{\mathrm{true}}$; there
the window must be shown still, as above.

### Periodic motion hides a large time offset

Shown in the right panel of the time offset figure. With a 250 ms offset and a ±0.6 s search window on
the steady trot, the correlation has peaks every 0.25 s (half the trot period, since the two diagonal pairs produce the same
$\lvert\omega\rvert$) and the second-highest is 0.999996 of the highest (`time_offset_periodic_peak_ratio`). The estimate is 500 ms,
wrong by one half-period. Including the stand-to-trot start breaks the periodicity: the estimate is 249.994 ms, but the margin is
small, with the next peak at 0.94 of the true one. The search window must be shorter than half the period of the motion, or the
record must contain aperiodic motion.

### Contact error rate above 5%

Shown in the contact figure. With the plain threshold the missed contacts sit on the force ramps: the median true force of a missed
contact sample at 6 N was 1.35 N and 90% were below 4.9 N (recorded before the fix, not kept in `results.json`). A threshold below the
ramp lets the noise through (14.3% wrong at 0.5 N), so with σ_F = 3 N no single-sample threshold reaches 5%: the best is 6.7% at 6 N.

How it was fixed: the noise is white and the force ramp lasts several samples, so averaging $w$ samples cuts the noise to
$\sigma_F/\sqrt{w}$ (3 N to 0.77 N at $w$ = 15) while the ramp is only blurred. The threshold can then move down to 2 N, 2.6
filtered sd above zero, where the false-contact probability is $1 - \Phi(2/0.77)$ = 0.5% per swing sample, 0.14% of all samples at the trot's
27.6% swing share. The measured false rate is 1.1%; the excess is probably the blurred ramp edges lying on the wrong side of the geometric contact (my inference, not
separated). Missed contacts fall from 6.1% to 2.7%, total error from 6.7% to 3.8% (`contact_best_error_rate`), 4.0% on fresh
noise. The floor is the 1.7% where noise-free force disagrees with geometric contact (`contact_ideal_best`), and the window pays with
edge blur of up to $(w-1)/2$ samples, so the gain slows from $w$ = 9 on.

### Allan white-noise criterion set tighter than the estimator's own scatter

What was wrong: the criterion asked for $\sigma^2(\tau) = N^2/\tau$ within 5% at every one of the 30 values of $\tau$ with at least 100
clusters, from one 900 s record. At 100 clusters one record's 3-axis mean scatters by about 3% (50 seeds at the worst $\tau$ of the new run,
8.3 s: 2.6%, `allan_white_rel_err_sd_at_max_err_50_seeds`; 3.26% at 11.1 s in the recorded run), and the maximum over 30 correlated
values of $\tau$ lies 1.5 to 2.5 sd out, so a correct estimator misses 5% often. The recorded error was 5.44% at $\tau$ = 11.12 s; the single record of the
new run gives 8.1% (`allan_white_single_record_rel_err_max`). That is scatter, not bias of the estimator. A bias test needs the scatter well
below the bound, and the mean of $R$ independent records scatters $\sqrt{R}$ times less. The check now averages the Allan variance of
$R$ = 16 records (`allan_white_n_records`): scatter about 3%/4 = 0.8% per $\tau$, and the maximum over the 30 values of $\tau$ is 1.86%
(before 5.44%). The threshold stays at 5%.

### Rounding in the cumulative sum

The first full run integrated the gyro with its 4 mrad/s bias: $\theta$ grows to about 3 rad
over 800 s while the second differences are about $10^{-4}$ rad, and the identity check gave $3.7\cdot10^{-12}$ relative, above its
$10^{-12}$ threshold. Subtracting the mean before the sum (which leaves $\sigma^2$ unchanged) brought it to $2.2\cdot10^{-13}$.

### Too few poses for the orientation-free calibration

With only the 6 axis-aligned poses there are 6 equations for 9 unknowns. LM
still stops on its gradient test (`calib_unknown_6pose_status`: `grad`), at a $U$ that is off by $7.5\cdot10^{-3}$
(`calib_unknown_6pose_U_err_max`), 36 times the 18-pose error. The solver's status alone does not say that the problem is underdetermined;
counting poses against unknowns does.

### Encoder velocity below the independence prediction

The velocity quantisation error is 0.0741 rad/s rms against 0.0783 predicted
(5.4% low). The histogram has a peak at zero: when a joint moves less than one step between samples, successive errors are
correlated and their difference is small. Hips move at 0.27 rad/s rms in this trot, against 1.21 rad/s rms over all joints
(`encoder_hip_speed_rms`, `encoder_vel_signal_rms`), and have the lowest error (0.0720 rad/s against 0.0751 for thighs and calves).

### Limits of the time-offset result

Both IMUs read the same simulated $\omega$, with no difference in filtering, bandwidth or
mounting compliance between them, and the offset is a whole number of physics steps. The 0.011 ms accuracy is therefore a best case;
it shows the interpolation works, not what two real sensors would give.

## Pitfalls and checks

Every estimator later in the course reads these sensors: the filters of [module 11](../m11_estimation/README.md), the height
map of [module 12](../m12_perception/README.md), the lidar odometry of [chapter 9](../../docs/09-state-estimation.md). A wrong
sign, unit or noise level here becomes a filter that is overconfident or a map that is tilted, so this section lists the
conventions to fix first, the checks that catch the usual mistakes, and two mistakes made on purpose.

### Conventions to fix before writing code

- Sign of the accelerometer. It measures specific force $f = R^\top(\ddot p - g)$, so a level sensor at rest reads
  $+9.81$ m/s² on its $z$ axis and a sensor in free fall reads 0. A mean near −9.81 m/s² at rest means the frame is upside down
  ([chapter 8, task 2.5](../../docs/08-robot-and-sensors.md#25-imu-gravity-points-up) uses this check on the Gazebo IMU).
- Frame and mounting point. Gyro and accelerometer read in the frame of their site. The Menagerie `imu` site and the Gazebo
  `imu_link` are 4.94 cm apart, so their accelerometers differ by $\alpha\times r + \omega\times(\omega\times r)$, of which
  the centripetal part alone is 0.049 m/s² at 1 rad/s (Theory); no run here measured that pair. The pair this module does
  measure is the base `imu` site and the `imu_lidar` site, 6.3 cm apart ($r$ = (0.0256, 0, 0.0577) m, `lever_arm_m`): during
  the rig motion their accelerometers differed by 0.30 m/s² RMS (`lever_arm_acc_diff_rms`). The gyros read the same $\omega$.
- Units of noise densities. $N$ is in rad/s/√Hz, which is rad/√s; $K$ in rad/s²/√Hz. The per-sample standard deviation is
  $N/\sqrt{\Delta t}$, not $N$ (first experiment below). Datasheets often give the angle random walk in °/√h: since
  $\sqrt{\text{h}} = 60\sqrt{\text{s}}$, $1\ ^\circ/\sqrt{\text{h}} = (\pi/180)/60 = 2.91\cdot10^{-4}$ rad/√s.
- Quantisation is noise too. Per-sample rate quantisation of step $q$ adds $q^2\Delta t/12$ to $N^2$; compare an Allan fit with
  $N_{\mathrm{eff}}$, not with the datasheet $N$ (2.0% here for the gyro, `allan_gyro_N_rel_err_vs_unquantised`).
- Time. After `mj_step`, `sensordata` was computed before the integration and `qpos` after it. I checked it with the FL hip
  `jointpos` sensor and 5 N m on every motor: right after `mj_step` the sensor equalled the angle before the step and differed
  from `qpos` by 0.78 mrad; after `mj_forward` the difference was 0 (`pitfalls.mj_step_sensor_lag`). `validate.py` calls
  `mj_forward` after every step so that both refer to the same time; without it, every finite-difference check is off by one step.
- Contact truth. Here a foot is in contact when its sphere overlaps the floor. MuJoCo's soft contact can push at a small
  positive distance, so even a noise-free force threshold disagrees with that truth on 1.7% of samples (`contact_ideal_best`).

### Quick sanity checks, in this order

1. At rest, $\lvert\bar f\rvert = g$ to 1.4e-5 m/s² (`static_acc_norm_minus_g`) and the mean $z$ reading is positive.
2. Before estimating a gyro bias, check that the robot is still: on this model the standing base still pitches at
   $-2.9\cdot10^{-4}$ rad/s in the first 10 s after `sim.stand` (Failure analysis).
3. A white-noise record has sample standard deviation $N/\sqrt{\Delta t}$: $1.58\cdot10^{-3}$ rad/s for this gyro at 250 Hz.
4. The Allan deviation of a static record falls with slope −1/2 at short $\tau$ and reads $N$ at $\tau$ = 1 s; it rises with
   slope +1/2 at long $\tau$ and reads $K$ at $\tau$ = 3 s; its minimum is near $\sqrt3 N/K$, 8.8 s for this gyro.
5. For a calibration, count the poses against the unknowns and check that the gravity directions span three dimensions:
   the matrix with rows $[f_i^\top\ 1]$ must have rank 4 (second experiment below).
6. For a time offset, compare the two highest peaks of the correlation. A ratio near 1 (0.999996 on the steady trot,
   `time_offset_periodic_peak_ratio`) means the answer is ambiguous.

### Healthy and broken plots

- `allan_deviation`. Healthy: a straight −1/2 slope, a rounded minimum, a +1/2 slope, and the fitted curve on top of the
  measured one. The whole curve lower by a factor 15.8 than the datasheet density predicts is the unit mistake of the first
  experiment. A curve that keeps falling with no minimum has no bias walk, as the Gazebo setting.
- `gyro_bias_averaging`, left panel. Healthy: a U shape with its minimum near $T^\star$. A static window that is not still shows
  an error far above the U at every $T$ (right panel).
- `contact_sensing`. Healthy detection switches once per true transition (127 for 127 with hysteresis). Bursts of switching at
  touch-down and lift-off are noise crossing a single threshold (4.35 times the true switch count).
- `time_offset`. One dominant peak. Equal peaks every half period mean periodic motion (right panel).

### Break it on purpose

`validate.py --pitfalls-only` reruns the calibration rig, the step-timing check above and the two experiments below in about 5 s and adds the keys `pitfalls`
and `worked_example` to `results.json` without changing the other keys; a full run computes them too. The rig session reproduced
the recorded run: `calib_known_M_err_max` came out as 1.0808e-4 and `calib_known_b_err_max` as 8.857e-4 m/s², the same values as
in `results.json`. `test_pitfalls_density_units_and_coplanar_calibration` in `test_sensors.py` asserts both effects.

#### Datasheet density used as the per-sample standard deviation

I generated 1 h of gyro white noise at 250 Hz with the per-sample standard deviation set to $N = 10^{-4}$ instead of
$N/\sqrt{\Delta t} = 1.58\cdot10^{-3}$ rad/s, and fitted its Allan curve as `allan_experiment` does.

With per-sample variance $s^2$, an average over $m$ samples, $\tau = m\Delta t$, has variance

$$\frac{s^2}{m} = \frac{s^2\,\Delta t}{\tau} \quad\Rightarrow\quad \sigma^2(\tau) = \frac{s^2\Delta t}{\tau} = \frac{N_\text{fit}^2}{\tau}
\quad\Rightarrow\quad N_\text{fit} = s\sqrt{\Delta t} .$$

With $s = N$ the fit must return $N\sqrt{\Delta t}$, and $\sqrt{0.004} = 0.0632$. The fit returned $N = 6.34\cdot10^{-6}$ rad/s/√Hz,
0.0634 of the configured density (`pitfalls.density_as_sample_sd`). The simulated gyro was 15.8 times quieter in standard
deviation, 250 times in variance, than the datasheet it was meant to copy. A filter tuned on that simulation would weight the
gyro 250 times too much and look excellent until it met the real sensor. The reverse mistake, a per-sample standard deviation
used as a density, makes the noise 15.8 times too large. Nothing in the simulation fails either way; only an Allan plot read at
$\tau$ = 1 s against the datasheet value shows it.

#### Calibration poses that leave one axis out

I calibrated the accelerometer by least squares (`calib_known`) from the 8 rig poses whose gravity lies in the base $x$-$y$
plane: $\pm x$, $\pm y$ and the four $x$-$y$ diagonals. The two poses with gravity along $\pm z$ were held out.

In $y_i = M f_i + b$ the third column of $M$ multiplies $f_{i,z}$, which is 0 in every one of the 8 poses. The regressor
$[f_i^\top\ 1]$ has a zero third column, so it has rank 3, not 4, and the data say nothing about $M_{:,3}$. `numpy.linalg.lstsq`
does not report this: it returns the minimum-norm solution, which sets $M_{:,3} = 0$.

What I measured (`pitfalls.coplanar_calibration`): rank 3, singular values (19.62, 19.62, 2.83, 1.2e-15). The first two columns
of $M$ came out within 8.6e-5 of the configured ones and the bias within 2.0e-3 m/s² (`b_err_max`), against 1.1e-4 and 8.9e-4 m/s² for the 18-pose calibration
(`calib_known_M_err_max`, `calib_known_b_err_max`): close, with the bias 2.3 times worse. The third column was off by 1.004, the whole of $M_{zz}$. On the 8 poses used for the fit the largest residual was 2.9e-3 m/s², so the
calibration looked perfect. On the 2 held-out poses it was 9.85 m/s²: the calibrated sensor read zero along gravity.

Two lessons I would keep: check the rank or the smallest singular value of the regressor before trusting a least-squares
calibration, and always hold poses out. A legged robot standing on a flat floor in different yaw angles sees gravity along its
own $z$ in every pose, so a calibration from standing poses alone has the opposite problem: only the third column and the bias
are observed, and those two not separately (my inference from the same rank argument; not run). The rig, or tilting the robot,
is what makes the full calibration possible.

### How to debug a sensor model

1. At rest, check the sign and size of the mean accelerometer reading, and that the gyro mean is the configured bias.
2. Check the units with an Allan plot of a still record: $N$ at $\tau$ = 1 s must match the density, not the per-sample
   standard deviation.
3. Check MuJoCo's sensors against finite differences of the state after `mj_forward` (fundamental level); a disagreement of
   one physics step points at the `mj_step` timing above.
4. For a lever arm, check the sign of $r$ (from the reference IMU to the second one, in the base frame) against
   $\omega\times(\omega\times r)$ in a pure rotation.
5. For a calibration, print the rank and singular values of the regressor and the residual on held-out poses.
6. For contact, plot the force and the geometric contact over one touch-down before choosing a threshold.

## References

- D. W. Allan, "Statistics of atomic frequency standards", *Proceedings of the IEEE* 54(2), pp. 221-230, 1966: the two-sample
  variance used in Theory.
- IEEE Std 952-1997, *IEEE Standard Specification Format Guide and Test Procedure for Single-Axis Interferometric Fiber Optic Gyros*,
  Annex C: Allan variance noise terms (quantisation $3Q^2/\tau^2$, angle random walk $N^2/\tau$, rate random walk $K^2\tau/3$) and
  reading $N$ at $\tau$ = 1 s and $K$ at $\tau$ = 3 s.
- N. El-Sheimy, H. Hou, X. Niu, "Analysis and modeling of inertial sensors using Allan variance", *IEEE Transactions on
  Instrumentation and Measurement* 57(1), 2008: the same terms applied to MEMS IMUs; section numbers not checked.
- B. Widrow, I. Kollár, *Quantization Noise*, Cambridge University Press, 2008: the uniform model of quantisation error and its
  variance $q^2/12$.
- D. Tedaldi, A. Pretto, E. Menegatti, "A robust and easy to implement method for IMU calibration without external equipments",
  IEEE ICRA, 2014: accelerometer calibration from the constraint $\lvert f\rvert = g$ over static poses, with a triangular
  misalignment model; section numbers not checked.
- MuJoCo documentation: XML reference, `sensor` elements (`gyro`, `accelerometer`, `framequat`, `jointpos`, `jointvel`, `touch`);
  Computation chapter, numerical integration (Euler).
- Modules [00](../m00_math/README.md) (SO(3) logarithm, Levenberg-Marquardt) and [02](../m02_description/README.md) (Gazebo URDF,
  sensor links).
