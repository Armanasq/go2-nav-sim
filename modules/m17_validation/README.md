# Module 17 · System validation: randomised runs, honest statistics, and finding the cause of a failure

## Objective

Module 15 put the whole stack together in MuJoCo: the contact-aided InEKF of module 11, A* and DWA from module 14, and the
trot of module 09, with ground truth read only to score. It worked on 10 seeded missions. This module asks the next
question: how often does it work when the world is not the one the software was written for, and when it fails, why?

The harness here perturbs the physics and sensors the stack never sees (trunk mass ±10 %, foot friction 0.4 to 1.2, sensor
noise ×1 to ×3, torque latency 0 to 12 ms). It runs 20 paired missions per condition, reports success rates with intervals
that keep their promised coverage at n = 20, measures accuracy, stability and loop timing, and then traces every failure to
a cause with targeted experiments. Two explanations were refuted on the way (the delay-margin one, set up by this module's
first, interrupted build, and my handover one), and the chapter keeps both. The goal misses were traced to leg odometry
under slip by a quantitative prediction and an intervention on the estimator.

Afterwards you can:

- set up a randomised validation of a robot stack so that the robot's software is not told about the perturbation;
- say how sure 20 successes out of 20 makes you, and how many runs a stated failure bound needs;
- compare conditions run on the same seeds with a paired test;
- separate a correlation (the fall onset matched a delay margin) from a mechanism (an intervention that changes one thing);
- list which of the simulation's assumptions would break on a real Go2, and what to measure first.

The roadmap (`site/data/roadmap.json`, module 17) names three levels. This is where each one is done:

| Roadmap level | Experiment here | Status |
|---|---|---|
| fundamental: functional testing | the statistics against SciPy and exact coverage; the randomisation plumbing (mass, friction, noise and latency reach the physics, and only the physics); the hidden-mass worked example; delay margins of the controller's loops | all 15 checks pass |
| intermediate: accuracy, stability, robustness, latency | 6 conditions × 20 paired missions = 120 runs: success with Wilson and Clopper-Pearson intervals, falls, ATE, cross-track and speed tracking, 4 ms tick timing | partial: 9 of 13 pass. Misses: `latency_success_rate`, `all_success_rate`, `all_ate_p95_m`, `ctrl_deadline_miss_median` |
| advanced: failure analysis, domain randomisation, sim-to-real | latency sweep 0 to 24 ms (56 runs), soft-swing intervention (48), split-delay diagnostics (32), swing-foot probe (6), signed slip of the anchored feet (32 re-runs), oracle-feet intervention on the estimator (8), classification of the 113 failed runs, one-at-a-time re-runs of the one lost harness run below 16 ms (6); sim-to-real assessment with its first row tested sim-to-sim (sensor-path delay, 32 runs), the other rows assessed only | partial: 10 of 12 pre-registered checks pass (11 of 13 with the post-hoc `goal_miss_short_frac`). Misses: `soft_swing_falls_at_16_20ms`, `handover_decisive` (two refuted hypotheses) |

34 of 40 pre-registered checks pass (35 of 41 with 1 post-hoc, `goal_miss_short_frac`; `results.json`, `passed_pre_registered`,
`total_pre_registered`, `passed`, `total`).

## Prerequisites

- [Module 15](../m15_navigation/README.md): the mission (`run_mission`), its success definition, the box world, the
  `Navigator`, the online `Proprioception` sensor models and the `rec` hook. Everything here wraps module 15 without editing it.
- [Module 11](../m11_estimation/README.md): the InEKF, `umeyama` and `ate`, and why position and yaw are unobservable from
  legs and IMU alone.
- [Module 09](../m09_locomotion/README.md): the trot controller (gait clock, Raibert foothold, Bezier swing with Cartesian PD,
  stance-force QP). Its swing gains `kp_sw = 1000 N/m`, `kd_sw = 20 N s/m` and the CoM gains are the subject of the advanced level.
- [Module 08](../m08_balance/README.md): the force QP, whose infeasibility shows up here as a `fault`.
- [Module 06](../m06_sensors/README.md): the IMU model $y = Q(x + b + n)$ with white noise density $N$, bias walk $K$ and
  quantisation step $q$.
- [Module 16](../m16_learning/README.md) is a prerequisite of the roadmap, but nothing here uses a learned policy: the stack
  under test is module 15's model-based one. Running module 16's DAgger student through this harness is the obvious next
  experiment (see "Where this sits in the whole robot").
- Maths: the binomial distribution, a normal quantile, Newton's method, Bode phase margin, eigenvalues of a linear map.
- Tutorial: [chapter 13](../../docs/13-toward-the-real-go2.md) lists what changes between this simulation and a real Go2;
  this module measures in simulation which of those changes (mass, friction, sensor noise, delay) the stack survives.
  Chapters [11](../../docs/11-record-and-visualise.md) and [12](../../docs/12-troubleshooting.md) teach recording a run and
  finding a failure where nothing crashes.

## Theory

### Fundamental level

#### The picture to hold on to

A validation run is an experiment on a population of worlds. Each run draws one world (a mass, a friction, a noise level,
a delay) and records one outcome. Twenty runs are twenty coin tosses with an unknown bias. The software must not know which
world it is in, otherwise the test measures nothing. The numbers it produces (a success rate, an ATE) are estimates with
error bars, and a single failure is a clue to follow, not a statistic to average away.

![harness](figures/harness.png)

*The harness. Run i draws its parameters from `rng([17, i])`; MuJoCo gets the perturbed mass and friction, the sensors get
scaled noise, the torques arrive L × 4 ms late. The InEKF, planner and trot controller are module 15's, built on the nominal
model. Ground truth flows only to the scoring.*

#### What one draw changes, and what the robot is told

Four factors are drawn per run, in a fixed order, from `np.random.default_rng([17, i])` (`validation.sample`). A condition
keeps the factors it randomises and resets the others to nominal, so run i sees the same draws in every condition. That is
the pairing used below.

| Factor | Range | Where it acts | What the stack keeps |
|---|---|---|---|
| mass factor $s$ | U(0.9, 1.1) | the trunk absorbs $(s-1)M$, $M$ = 15.21 kg; its inertia scales by the same ratio | the controller's mass, gravity tree and inertia from the nominal model |
| friction $\mu$ | U(0.4, 1.2) | the foot geoms and the floor | the QP's friction pyramid $\mu = 0.8/\sqrt2 = 0.566$ (module 08) |
| noise factor $k$ | U(1, 3) | gyro and accelerometer white noise, bias walk and initial bias, foot-force noise, all × k | the InEKF's noise model, unchanged |
| latency $L$ | {0, 4, 8, 12} ms | the full 12-joint torque, a pure transport delay on the 4 ms control grid | nothing: the controller does not know |

Three details decide whether the perturbation is real.

1. Friction has to be set on the feet. The Menagerie MJCF gives the foot geoms `priority="1"`, and MuJoCo then takes
   the higher-priority geom's friction for the contact, not the larger or the mean. Setting only the floor to 0.4 leaves every
   contact at 0.8 (`friction_floor_only_contact_mu` = 0.8, `friction_floor_only_effect` = 0). `perturb` sets both, and the
   contacts then read exactly 0.4 (`friction_applied_err` = 0).
2. After changing a mass, call `mj_setConst`. `body_subtreemass` and other derived constants are computed at compile
   time. Without the call, the mass you think you set is not the one any code that reads `body_subtreemass` sees.
   With it, the total mass is $1.1M$ to $1.8 \times 10^{-15}$ kg (`mass_applied_err_kg`).
3. Build the controller from a second, unperturbed model. Module 09's `Locomotion` reads `body_subtreemass` and the
   inertia once at construction. `randomised()` swaps module 15's `make_controller` so that it builds from `m_nom`. I checked
   in `locomotion.py` that `__call__` never reads the model it is passed, so the true mass cannot reach the controller.

#### Worked example: what a hidden 10 % mass error does

The CoM height loop of module 09 commands a vertical force
$F_z = \hat m\,(k_{p,z}\,e_z + k_{d,z}\,\dot e_z + g)$ with the nominal mass $\hat m$. At rest, $\dot e_z = 0$ and the feet
must carry the true weight $m g$:

$$
\hat m\,(k_{p,z}\,e_z + g) = m g \quad\Rightarrow\quad e_z = \Big(\frac{m}{\hat m} - 1\Big)\frac{g}{k_{p,z}}.
$$

Units: $(\text{m/s}^2)/(\text{s}^{-2}) = \text{m}$. With $m/\hat m = 1.1$, $g$ = 9.81 m/s² and $k_{p,z} = \omega_n^2 = 12^2 = 144\ \text{s}^{-2}$,
the base sits $0.1 \times 9.81 / 144$ = 6.81 mm low (`mass_sag_pred_mm`). Measured over t = 2 to 4 s on the real controller:
−6.37 mm standing and −6.93 mm trotting in place at $s = 1.1$; +6.30 and +6.95 mm at $s = 0.9$ (`mass_sag_stand_mm`,
`mass_sag_trot_mm`). The standing case is 7 % short of the prediction; the QP delivers the commanded force, so the
difference is torque the legs carry outside the QP, which I did not trace further. The lesson for the harness: ±10 % mass is a
7 mm height offset to this controller, small against its 0.29 m stance height, which is why the mass condition passes 20/20
below. A controller with an integral term would remove it; one that estimates mass would not need it removed.

#### Worked example: noise scaling

Module 06 draws the white noise of one IMU sample of length $\Delta t$ from
$\mathcal N(0, N^2/\Delta t)$ and quantises with step $q$. Quantisation of a signal that moves across many steps adds an
independent uniform error of variance $q^2/12$. The standard deviation of a still gyro is then

$$
\sigma(k) = \sqrt{\frac{k^2 N^2}{\Delta t} + \frac{q^2}{12}}.
$$

With $N = 1.0\times10^{-4}$ rad/s/√Hz, $\Delta t$ = 4 ms (two physics samples averaged) and $q = 2000°/32768$ = 1.065 mrad/s:
$\sigma(1)$ = 1.61 mrad/s and $\sigma(3)$ = 4.75 mrad/s, ratio 2.95 (`noise_sd_pred_k1`, `noise_sd_pred_k3`,
`noise_sd_ratio_pred`). Measured on 500 samples of a standing robot with the bias walk off: 1.59 and 4.65 mrad/s, ratio 2.93
(`noise_gyro_sd_k1`, `noise_gyro_sd_k3`, `noise_sd_ratio_gyro_k3`). The ratio is below 3 because the quantisation term does
not scale with $k$.

The latency wrapper `Delayed` keeps the last $L+1$ torque vectors and sends the oldest. A test with a counter controller checks that
the torque out at tick $j$ is the one computed at $j - L$ (`latency_wrapper_err` = 0). It forwards attribute reads and writes
to the wrapped controller, which matters because module 15 sets `c.gait` and writes `c.cmd[:]` in place.

#### How sure is 20 out of 20

Let $X$ be the number of successes in $n$ independent runs with success probability $p$, so
$P(X = k) = \binom{n}{k} p^k (1-p)^{n-k}$, and $\hat p = X/n$. Three intervals for $p$ are in common use.

The Wald interval starts from the central limit theorem, $\hat p \approx \mathcal N(p, p(1-p)/n)$. Replacing $p$ by $\hat p$ inside the
variance gives

$$
\hat p \pm z\sqrt{\hat p(1-\hat p)/n}, \qquad z = \Phi^{-1}(0.975) = 1.960.
$$

At $X = n$ the width is zero: 20/20 gives [1, 1] (`wald_20_of_20`). That interval excludes every $p < 1$, so if the true $p$ is
0.99, the interval misses whenever all 20 runs succeed, which happens with probability $0.99^{20}$ = 0.818. Its coverage at
$p$ = 0.99 is therefore at most 0.182; the exact sum gives 0.182 (`wald_coverage_min_n20`). For a robot that usually works,
the textbook interval is wrong most of the time.

The Wilson interval keeps $p$ in the variance and solves for the $p$ that the test $|\hat p - p| \le z\sqrt{p(1-p)/n}$ accepts. Squaring,

$$
(\hat p - p)^2 = \frac{z^2}{n}p(1-p)
\;\Longleftrightarrow\;
\Big(1 + \frac{z^2}{n}\Big)p^2 - \Big(2\hat p + \frac{z^2}{n}\Big)p + \hat p^2 = 0,
$$

whose roots are

$$
p_\pm = \frac{\hat p + \dfrac{z^2}{2n} \pm z\sqrt{\dfrac{\hat p(1-\hat p)}{n} + \dfrac{z^2}{4n^2}}}{1 + \dfrac{z^2}{n}}.
$$

For 20/20: $z^2/n$ = 0.1921, the centre is $(1 + 0.0960)/1.1921$ = 0.9194 and the half-width
$(1.960/1.1921)\sqrt{3.8415/1600}$ = 0.0806, so [0.839, 1] (`wilson_20_of_20`).

The Clopper-Pearson interval inverts the two one-sided exact binomial tests: the lower bound is the $p$ at which
$P(X \ge k) = \alpha/2$, the upper bound the $p$ at which $P(X \le k) = \alpha/2$. Both tails are monotone in $p$, so
bisection finds them (`clopper_pearson`). For $k = n$ the lower bound solves $p^n = 0.025$: $p = 0.025^{1/20}$ = 0.832
(`cp_20_of_20`).

Coverage can be computed exactly. For a rule $\text{CI}(k)$, the probability that it contains the true $p$ is
$\sum_{k} P(X = k)\,[p \in \text{CI}(k)]$, with no simulation needed (`exact_coverage`). Over $p \in [0.01, 0.99]$ at
$n$ = 20: Clopper-Pearson never drops below 0.959 (mean 0.976), Wilson averages 0.954 with a minimum of 0.925, and Wald falls to
0.182 (`cp_coverage_min_n20`, `wilson_coverage_mean_n20`, `wilson_coverage_min_n20`).

![coverage](figures/coverage.png)

*Exact coverage of the three 95 % intervals at n = 20. Clopper-Pearson (grey) is conservative, Wilson (blue) oscillates
around 95 %, Wald (red) collapses near p = 0 and p = 1, which is where robot success rates live.*

I report both Wilson and Clopper-Pearson: Wilson is the better estimate of where $p$ is; Clopper-Pearson is the one to quote
when someone will rely on the bound.

The same tail answers how many runs a claim needs. With zero failures in $n$ runs, the one-sided 95 % upper bound $p_f$ on the failure rate
solves $(1 - p_f)^n = 0.05$, so

$$
p_f = 1 - 0.05^{1/n} \approx \frac{-\ln 0.05}{n} = \frac{3.0}{n}
$$

(the "rule of three"; the approximation is $\ln(1 - p_f) \approx -p_f$). For 20/20: $p_f$ = 0.139. Twenty clean runs say
the failure rate is below 14 %, not that it is zero. To bound it below 5 % needs
$n \ge \ln 0.05 / \ln 0.95$ = 58.4, so 59 clean runs; below 1 %, 299 (`runs_needed_p05`, `runs_needed_p01`).

#### Paired runs and the test that uses them

Run i of every condition uses the same seed (sensor noise, initial biases) and the same draws (common random numbers). For
a metric $A$ under one condition and $B$ under another,

$$
\operatorname{Var}(B - A) = \operatorname{Var}A + \operatorname{Var}B - 2\operatorname{Cov}(A, B),
$$

so a positive correlation between the paired runs shrinks the variance of the difference. For the ATE of the noise condition
against nominal, the correlation is 0.903 and $\operatorname{Var}(B-A)$ is 0.294 of $\operatorname{Var}A + \operatorname{Var}B$
(`crn_corr_noise_ate`, `crn_var_ratio_noise_ate`): the comparison needs about a third of the runs it would need unpaired.

For success, McNemar's test uses only the discordant pairs: $n_{01}$ runs that failed under A and succeeded under B, and
$n_{10}$ the reverse. Under "no difference" each discordant pair is a fair coin, so the exact two-sided p-value is
$2\,P(\text{Bin}(n_{01} + n_{10}, \tfrac12) \le \min(n_{01}, n_{10}))$. Latency against nominal: $n_{01} = 0$, $n_{10} = 11$,
$p = 2 \cdot 0.5^{11}$ = 0.00098 (`mcnemar_vs_nominal`). The concordant pairs carry no information about the difference, and
that is the point: the test does not dilute the effect with runs that behave the same.

#### Delay margin of a PD loop

A PD controller on a mass $m$, $u = -k_p x - k_d \dot x$, with the force arriving $\tau$ late, has the loop transfer function

$$
L(s) = \frac{k_d s + k_p}{m s^2}\,e^{-s\tau}.
$$

The gain crossover $\omega_c$ solves $|L(j\omega)| = 1$ (the delay has unit gain):

$$
\sqrt{k_p^2 + k_d^2\omega^2} = m\omega^2
\;\Rightarrow\;
m^2\omega^4 - k_d^2\omega^2 - k_p^2 = 0
\;\Rightarrow\;
\omega_c^2 = \frac{a^2 + \sqrt{a^4 + 4b^2}}{2},\quad a = \frac{k_d}{m},\ b = \frac{k_p}{m}.
$$

Without delay, the phase at $\omega_c$ is $\arctan(k_d\omega_c/k_p) - 180°$, so the phase margin is
$\varphi_m = \arctan(k_d\omega_c/k_p)$. The delay subtracts $\omega\tau$ from the phase and leaves the gain alone, so the loop
reaches −180° at crossover when $\omega_c\tau = \varphi_m$:

$$
\tau_{\max} = \frac{\varphi_m}{\omega_c}.
$$

For a critically damped loop ($k_p = \omega_n^2 m$, $k_d = 2\omega_n m$): $\omega_c = \omega_n\sqrt{2+\sqrt5}$ = 2.058 $\omega_n$
and $\varphi_m$ = 76.3°, so $\tau_{\max}$ = 0.648/$\omega_n$. The CoM loops of module 09 ($\omega_n$ = 6, 12, 15 rad/s for x-y, z,
attitude) get 108, 54 and 43 ms.

The swing foot is the fast loop. Its effective mass along a direction is an eigenvalue of the operational-space inertia
$\Lambda = (J M^{-1} J^\top)^{-1}$ of the leg, with $M$ the leg's joint-space inertia and $J$ the foot Jacobian (base held
fixed). For the FL leg in the standing pose the eigenvalues are 0.273, 0.451 and 0.899 kg (`swing_lambda_eig_kg`).

#### Worked example: swing foot, light direction

$m$ = 0.273 kg, $k_p$ = 1000 N/m, $k_d$ = 20 N s/m: $a$ = 73.3 s⁻¹,
$b$ = 3663 s⁻², $\omega_c^2 = (5366 + \sqrt{2.879\times10^7 + 5.366\times10^7})/2$ = 7223, so $\omega_c$ = 85.0 rad/s;
$\varphi_m = \arctan(20 \cdot 85.0/1000)$ = 59.5° = 1.039 rad; $\tau_{\max}$ = 1.039/85.0 = 12.2 ms. The other two directions
give 14.8 and 17.2 ms (`swing_delay_margin_ms`). Halving $\omega_n$ at the same damping ratio (the "soft swing",
$k_p$ = 250, $k_d$ = 10) halves $\omega_c$ and keeps $\varphi_m$, so $\tau_{\max}$ doubles: 24.5 to 34.4 ms
(`soft_swing_delay_margin_ms`). Hold on to that prediction: the advanced level tests it, and it fails.

A check without the frequency domain: `discrete_delay_limit` integrates the double integrator exactly over each 2 ms
physics step, holds the PD force for a 4 ms tick, queues it $L$ ticks, and returns the smallest $L$ whose closed-loop matrix
has spectral radius ≥ 1. It agrees with $\varphi_m/\omega_c$ to within 1.95 ms on all nine loops (`delay_margin_disc_vs_cont_max_ms`),
less than one tick.

![delay margins](figures/delay_margins.png)

*Delay margins of the PD loops inside the trot controller (bars: $\varphi_m/\omega_c$; black tick: discrete-time onset).
Only the swing loops come near the randomised 0 to 12 ms band.*

### Intermediate level

#### What a run reports

A run is module 15's fundamental mission: start at (0, 0), goal at (4, 0), one 0.4 × 0.6 m box in between, 25 s limit. The
outcome and its cause come from a fixed order (`validation.cause`): `fault` (module 08's QP found no feasible start and the
mission stopped), `fall` (base below 0.12 m or tilted more than 50°), `collision`, `timeout`, `goal_miss` (the navigator
stopped because the estimate was within 0.15 m of the goal, but the true base is more than 0.30 m away), else success. In
the statistics below a `fault` counts as lost, like a fall (see Failure analysis, "A fault is a fall").

Accuracy is measured on the drive phase only:

| Metric | Definition | Why it is there |
|---|---|---|
| ATE (Sturm et al. 2012) | RMS position error after the rigid Umeyama alignment of the estimate onto the truth (module 11's `ate`, no scale) | the standard number, comparable with other papers |
| unaligned error (`err_rms_raw_m`) | RMS of $p - \hat p$ as logged | the robot starts at a known pose and acts on the unaligned estimate, so this is the error the navigator lived with; it differs from the ATE when the error is a scale or a rotation, which an alignment absorbs (this matters below) |
| cross-track | distance of the true base to the plan in force at each time (the polyline of the latest A* path) | how well the stack follows its own plan |
| speed tracking | RMS of commanded minus true forward body speed | the gait's share of the error |
| tick time | wall time of each 4 ms control tick (estimator + controller, plus the navigator every 25th tick), against the 4 ms deadline | Python on a shared 32-core machine: what transfers is the ratio between tick types, not the milliseconds |

The median ATE gets a 95 % percentile bootstrap interval: resample the 20 values with replacement $B$ times, take the median of
each, report the 2.5 and 97.5 % quantiles. I checked the implementation against `scipy.stats.bootstrap` (percentile method) on a synthetic sample: 20 lognormal
values drawn with median 20 mm and log-sd 0.4 (an ATE-like spread), $B$ = 20 000 resamples in both. The interval ends agree exactly
(`bootstrap_vs_scipy_rel` = 0). That check did not use the ATE values. The ATE intervals in the tables use `bootstrap_ci`'s
default $B$ = 4000. I ran that case afterwards: on the 20 nominal ATE values with $B$ = 4000 in both, the interval ends agree
exactly as well, [15.0, 17.3] mm (`bootstrap_nominal_ate_vs_scipy_rel` = 0), although the two draw different resamples. The
exact agreement is not luck: the median of a resample of 20 values is the mean of two of the original values, so it
takes at most 210 distinct values, and both implementations' 2.5 and 97.5 % quantiles land on the same ones.

### Advanced level

#### A fragility curve, and when it cannot be fitted

Sweeping the delay over levels $x_j$ with 8 runs each gives lost / not lost outcomes $y_i$. The logistic model
$P(y = 1 \mid x) = \sigma(\beta_0 + \beta_1 x)$, $\sigma(t) = 1/(1 + e^{-t})$, has the log-likelihood

$$
\ell(\beta) = \sum_i y_i \eta_i - \ln(1 + e^{\eta_i}),\qquad \eta_i = \beta_0 + \beta_1 x_i,
$$

with gradient $X^\top(y - p)$ and Hessian $-X^\top W X$, $W = \operatorname{diag}(p_i(1-p_i))$. Newton's step is
$\beta \leftarrow \beta + (X^\top W X)^{-1} X^\top(y - p)$; it converged in 9 iterations on a test set and agrees with SciPy's BFGS
to $1.3\times10^{-6}$ (`logistic_newton_iters`, `logistic_vs_scipy_max_abs`). The point of 50 % failure is
$x_{50} = -\beta_0/\beta_1$, with delta-method standard deviation from $\nabla x_{50} = (-1/\beta_1,\ \beta_0/\beta_1^2)$.

When one threshold splits the outcomes (all runs below 14 ms survive, all above are lost), the likelihood keeps increasing as
$\beta_1 \to \infty$ and the maximum does not exist (Albert and Anderson 1984). Newton's method then runs off without an
error message. `separated` checks for this first; when it holds, `fragility` reports the linear interpolation of the per-level
fraction and the bracket of levels instead of a fitted curve. The latency sweep is separated, so its "x50" is an interpolation
with a 4 ms bracket, and I say so.

#### From a matching number to a mechanism

A predicted number that matches a measured one is a correlation. To call it a mechanism, change the thing the explanation
says matters and check that the outcome changes the predicted way. Here the explanation is "the robot falls when the delay
exceeds the swing loop's delay margin". It makes two testable predictions:

1. halving the swing loop's $\omega_n$ (soft swing) should roughly double the tolerated delay, so the soft controller should
   survive 16 and 20 ms where the stock one is lost;
2. delaying only the swing-leg torques should reproduce the loss, and delaying only the stance-leg torques should not.

`Delayed(legs=...)` makes the second test possible: the leg's mode is read from the controller's schedule at each tick, and
only legs in that mode get the late torque. Two finer modes split a swing into its first $L$ ticks (`handover`, in which the leg
still receives the stance torque computed before lift-off) and the rest (`swing_loop`, a pure delay inside the swing PD loop).

#### A three-joint model of the swing leg

The single-mass model leaves out two things the real leg has: the MJCF joint damping $B$ = 2 N m s/rad per joint, which acts
at once, and the controller's term $+B\dot q$ that cancels it, which arrives late with the rest of the torque. Linearised with
the base fixed:

$$
M\ddot q = u(t - \tau) - B\dot q(t), \qquad u = -k_p J^\top J\, q - k_d J^\top J\,\dot q + b_c\,\dot q,
$$

with $b_c$ = 2 (as in module 09) or 0. `leg_delay_limit` integrates this the way MuJoCo's Euler step treats damping
(implicitly): $v^+ = v + h(M + hB)^{-1}(u - Bv)$, $q^+ = q + hv^+$, with $h$ = 2 ms, two steps per tick and a queue of $L$
torques, and returns the smallest unstable $L$. With $B = 0$, $J = I$ and $M = mI$ it reproduces `discrete_delay_limit` exactly
(test `test_leg_model_reduces_to_scalar_and_ranks_gains`).

The physical damping matters more than the PD's own: in Cartesian terms it is $B(JJ^\top)^{-1}$, whose largest eigenvalue is
113 N s/m (`leg3_damping_cartesian_Ns_per_m`), against $k_d$ = 20 N s/m. With it, the model puts the onset at 24 ms for the stock
gains and 60 ms for the soft gains (28 and 132 ms without the cancellation term; `leg3_onset_ms`). Both linear models agree
on the ranking: the soft swing tolerates more delay.

## Implementation

| Function (file) | What it does | Equation or source |
|---|---|---|
| `sample` (validation.py) | draws run i's factors from `rng([17, i])`; a condition keeps only its own | common random numbers |
| `perturb` | trunk mass and inertia × ratio, foot and floor friction, `mj_setConst` | table "What one draw changes" |
| `NoisyProprioception` | module 15's sensors with $N$, $K$, $b_0$ and foot-force noise × k | $\sigma(k)$ above |
| `Delayed` | transport delay of L ticks, optionally on stance, swing, handover or swing-loop joints only | pure delay |
| `NoisyProprioception(L)` | the same sensors, every reading held L ticks (sensor-path delay) | $L_\text{sensor} = L_\text{torque}$ |
| `TappedBridge` | module 15's state bridge; exposes the filter to meters; `oracle_feet` feeds it the true foot-centre velocities | intervention |
| `AnchoredSlipMeter` (validate.py) | signed x-velocity of the contact points the filter anchors, integrated | $-\int \bar s_x\,dt$ |
| `randomised` | context manager that makes module 15 build its controller from the nominal model and its sensors noisy | |
| `run`, `cause`, `metrics`, `cross_track` | one mission and its outcome, ATE, unaligned error, cross-track, speed tracking, tick times | Intermediate |
| `down` | lost = fall or QP fault | Failure analysis |
| `wald`, `wilson`, `clopper_pearson`, `z_of`, `binom_cdf` | binomial intervals; $z$ by bisection on `erf`; CP by bisection on the binomial tail | Fundamental |
| `runs_needed` | $n = \lceil \ln(1-c)/\ln(1-p_{\max}) \rceil$ | rule of three |
| `mcnemar`, `bootstrap_ci` | exact paired test; percentile bootstrap | Fundamental, Intermediate |
| `logistic_fit`, `x50`, `separated`, `fragility` | Newton on the logistic likelihood, delta method, separation check, interpolation fallback | Advanced |
| `delay_margin`, `discrete_delay_limit`, `leg_delay_limit` | $\varphi_m/\omega_c$; discrete onset of the scalar loop; of the 3-joint leg with damping | Fundamental, Advanced |
| `validate.py` | runs the experiments, caches every run in `runs_<level>.json`, writes `results.json`, figures and videos | |

Design choices and their reason:

- Module 15 is wrapped, not edited. `randomised()` swaps two module-level factories of `navigation.py` for one run and restores
  them in a `finally`. The alternative, a copy of `run_mission` with hooks, would test a copy.
- Latency lives on the control grid. The delay is a whole number of 4 ms ticks, so 0, 4, 8, 12 ms are exact and the wrapper is a
  list. Sub-tick delays would need the physics loop changed.
- Every run is cached as it finishes. The first two sessions' 256 full missions (120 harness, 56 sweep, 48 soft-swing, 32
  split) took 33.8 minutes on one core (sum of `wall_s` in the run caches: 20.2 min for the 120 harness runs, 13.6 min for the
  136 others); the 6 swing-probe runs are 4 s missions on top. The third session added 64 missions (8 oracle-feet, 32 signed
  slip, 24 sensor-path) in 10.4 min, the fourth 14 (8 sensor-path at 4 ms, 6 trace runs of seed 1006) in 2.3 min. Each finished run is written at once, so an interrupted session resumes where it stopped.
  This module's first build was cut off by a reboot and the caches survived it.
- The method never calls SciPy. The normal quantile, the binomial tail, the intervals, the logistic fit and the bootstrap
  are written out; SciPy appears only in `validate.py` and the tests, as the reference.

## Experiment

```bash
.venv-modules/bin/python modules/m17_validation/validate.py                      # all levels, resumes from runs_*.json
.venv-modules/bin/python modules/m17_validation/validate.py --level fundamental  # 10 s
.venv-modules/bin/python modules/m17_validation/validate.py --cached             # statistics, figures, videos from the caches
.venv-modules/bin/python -m pytest -q modules/m17_validation                     # 17 tests, under 3 s
```

Rendering needs an X display: `DISPLAY=:0 MUJOCO_GL=glfw`. Renders take the lock `/tmp/go2_render.lock` so that they run
one at a time on this shared machine.

| Experiment | Runs | Seeds | Parameters |
|---|---|---|---|
| harness | 6 conditions × 20 | 1000 to 1019 (run i: seed 1000 + i, draws `rng([17, i])`) | nominal, mass, friction, noise, latency, all four |
| latency sweep | 7 levels × 8 | 1000 to 1007 | 0, 4, 8, 12, 16, 20, 24 ms on all joints, nothing else perturbed; slip meter on |
| soft swing | 6 levels × 8 | 1000 to 1007 | $k_{p,sw}$ = 250 N/m, $k_{d,sw}$ = 10 N s/m at 0, 8, 12, 16, 20, 24 ms |
| split delay | 4 modes × 8 | 1000 to 1007 | 16 ms on stance only, swing only, handover only, swing loop only |
| swing probe | 6 × 1 | 1000 | 4 s missions; swing apex and contact against schedule |
| signed slip | 4 levels × 8 | 1000 to 1007 | the sweep's 0, 4, 8, 12 ms runs again with `AnchoredSlipMeter` |
| oracle feet | 1 × 8 | 1000 to 1007 | 12 ms on all joints, true foot-centre velocity into the InEKF |
| sensor path | 4 levels × 8 | 1000 to 1007 | 8, 12, 16 ms (third session) and 4 ms (fourth) on IMU, encoders and contact flags; torque fresh |
| trace of seed 1006 | 6 × 1 | 1006 | the all-four draw of harness run 6 (mass 0.921, μ 0.440, noise ×2.94, 12 ms) as drawn, with one of the four put back to nominal, and with only μ and delay kept |
| mass sag | 6 | (no noise) | stand and trot in place, $s$ = 0.9, 1.0, 1.1, controller on true state |

Every run uses module 15's box world, start (0, 0, 0), goal (4, 0), `t_max` 25 s, InEKF estimator, trot controller.

What was run when. The first build of this module simulated the 120 harness runs, the 56 sweep runs and 4 of the 48
soft-swing runs before a machine reboot (run caches dated 08:30 to 09:01). In this session I read the code those runs depend
on (the sections above say what I checked), finished the soft-swing runs, added and ran the split-delay diagnostics, the swing
probe and the mass-sag example, recomputed every summary from the per-run records, and re-ran three cached missions for the
videos. Their final errors matched the cache bit for bit (seed 1000 nominal 0.12013 m, seed 1006 at 12 ms 0.54305 m, seed 1000
at 16 ms 2.74809 m; `video_*` keys against the cache). The 8 sweep runs at 0 ms repeat the nominal seeds with a ground-truth
meter attached and match them to 0 (`determinism_max_diff_m`). In a third session, after a verifier pointed out that the slip
explanation rested on correlations and that no sim-to-real row was measured, I wrote the four ‡ thresholds, then ran the
oracle-feet, signed-slip and sensor-path experiments (64 runs) and changed no threshold afterwards. In a fourth session, after a
second verifier pointed out that one lost harness run was never traced and that three sensor-path levels did not bracket the
failure onset, I ran the 6 trace runs of seed 1006 and the sensor path at 4 ms (14 runs, 2.3 min of `wall_s`). They added no
threshold and moved none; the ‡ sensor-path row still scores only 8, 12 and 16 ms.

Thresholds. All rows in the tables below were set by the first build before its advanced summaries were computed, except
those marked † and ‡. Its record of what had already run when it set them did not survive, so I can only vouch that none was
moved afterwards. The † rows were written in the second session. Two of them, `split_delay_decisive` and `handover_decisive`,
were written before the runs they score. The third, `goal_miss_short_frac`, was not: the 32 goal misses it scores come from
the 120 harness runs and the 8 and 12 ms sweep runs, which the first build had simulated before the reboot, so the threshold
was set after those runs existed. Their records already held each run's end-of-run estimate error (`est_err_end`) and true
final error, and nothing records whether anyone had looked at them before the threshold was written. I count that row as a
post-hoc description, not a test: `validate.py` lists it in `POST_HOC` and leaves it out of `passed_pre_registered`. The ‡ rows were written in the third session before any of the runs they score (the
oracle-feet intervention, the signed slip meter and the sensor-path delay). One definition changed after the per-run causes
were visible and before any advanced summary was computed: "lost" includes the QP fault (justified in Failure analysis).

## Validation

### Fundamental: functional tests of the harness

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| normal quantile $z_{0.975}$ by bisection vs SciPy | 4.4e-16 | ≤ 1e-12 | `z95_vs_scipy` |
| Clopper-Pearson by bisection vs `scipy.stats.beta.ppf`, n = 10, 20, 50, all k | 9.4e-16 | ≤ 1e-9 | `cp_vs_scipy_max_abs` |
| Wilson vs `scipy.stats.binomtest(...).proportion_ci` | 2.2e-16 | ≤ 1e-9 | `wilson_vs_scipy_max_abs` |
| Clopper-Pearson exact coverage, min over p ∈ [0.01, 0.99], n = 20 | 0.959 | ≥ 0.95 | `cp_coverage_min_n20` |
| Wilson exact coverage, mean over p, n = 20 | 0.954 | 0.93 to 0.97 | `wilson_coverage_mean_n20` |
| Wald exact coverage, min over p, n = 20 (failure case shown) | 0.182 | ≤ 0.5 | `wald_coverage_min_n20` |
| McNemar p vs `scipy.stats.binomtest`, all 0 ≤ n01, n10 ≤ 8 | 0 | ≤ 1e-12 | `mcnemar_vs_scipy_max_abs` |
| bootstrap median CI vs `scipy.stats.bootstrap`, relative to the median | 0 | ≤ 0.05 | `bootstrap_vs_scipy_rel` |
| logistic Newton vs SciPy BFGS, max coefficient difference | 1.3e-6 | ≤ 1e-4 | `logistic_vs_scipy_max_abs` |
| delay margin: discrete onset vs $\varphi_m/\omega_c$, max over 9 loops | 1.95 ms | ≤ 4 ms | `delay_margin_disc_vs_cont_max_ms` |
| total mass after `perturb(s = 0.9, 1.1)` vs $sM$ | 1.8e-15 kg | ≤ 1e-9 kg | `mass_applied_err_kg` |
| contact friction after `perturb(μ = 0.4)` vs 0.4 | 0 | ≤ 1e-12 | `friction_applied_err` |
| contact friction change when only the floor is set to 0.4 (failure case shown) | 0 | ≤ 1e-12 | `friction_floor_only_effect` |
| still-gyro sd ratio at k = 3 vs k = 1 (predicted 2.95) | 2.93 | 2.8 to 3.1 | `noise_sd_ratio_gyro_k3` |
| latency wrapper: torque out at tick j vs torque computed at j − L, L = 0, 1, 3 | 0 | 0 | `latency_wrapper_err` |

### Intermediate: 120 randomised missions

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| runs per condition | 20 | ≥ 20 | `runs_per_condition_min` |
| nominal success rate | 1.00 (20/20) | ≥ 0.95 | `nominal_success_rate` |
| mass success rate | 1.00 (20/20) | ≥ 0.90 | `mass_success_rate` |
| friction success rate | 1.00 (20/20) | ≥ 0.90 | `friction_success_rate` |
| noise success rate | 1.00 (20/20) | ≥ 0.90 | `noise_success_rate` |
| latency success rate | **0.45 (9/20), missed** | ≥ 0.90 | `latency_success_rate` |
| all-four success rate | **0.60 (12/20), missed** | ≥ 0.90 | `all_success_rate` |
| all-four lost rate (fall or fault) | 0.05 (1/20) | ≤ 0.05 | `all_fall_rate` |
| nominal ATE, median | 16.7 mm | ≤ 50 mm | `nominal_ate_median_m` |
| all-four ATE, p95 over runs not lost | **131 mm, missed** | ≤ 100 mm | `all_ate_p95_m` |
| all-four cross-track RMS, median | 0.138 m | ≤ 0.20 m | `all_xtrack_rms_median_m` |
| all-four speed tracking RMS, median | 0.069 m/s | ≤ 0.10 m/s | `all_v_track_rms_median_mps` |
| fraction of 4 ms ticks over 4 ms, median over 120 runs | **3.29 %, missed** | ≤ 1 % | `ctrl_deadline_miss_median` |

Per condition (`results.json` → `conditions`; 95 % intervals; ATE over runs not lost):

| Condition | Success | Wilson | Clopper-Pearson | Lost | ATE median [bootstrap 95 %] | Unaligned p95 | Final error median |
|---|---|---|---|---|---|---|---|
| nominal | 20/20 | [0.839, 1] | [0.832, 1] | 0 | 16.7 [15.0, 17.3] mm | 20.1 mm | 0.120 m |
| mass ×[0.9, 1.1] | 20/20 | [0.839, 1] | [0.832, 1] | 0 | 16.1 [14.2, 19.1] mm | 22.2 mm | 0.121 m |
| μ ∈ [0.4, 1.2] | 20/20 | [0.839, 1] | [0.832, 1] | 0 | 15.4 [8.7, 18.5] mm | 74.2 mm | 0.142 m |
| noise ×[1, 3] | 20/20 | [0.839, 1] | [0.832, 1] | 0 | 17.2 [15.4, 20.3] mm | 27.0 mm | 0.119 m |
| latency {0, 4, 8, 12} ms | 9/20 | [0.258, 0.658] | [0.231, 0.685] | 0 | 43.9 [27.0, 115.8] mm | 268 mm | 0.302 m |
| all four | 12/20 | [0.387, 0.781] | [0.361, 0.809] | 1 | 35.7 [15.0, 60.2] mm | 321 mm | 0.277 m |

Paired against nominal (McNemar, `mcnemar_vs_nominal`): mass, friction and noise have no discordant pair (p = 1); latency
has 11 (p = 0.00098); all four has 8 (p = 0.0078). In the all-four condition the failures sort by the drawn delay: 0 of 2 runs
at 0 ms, 0 of 4 at 4 ms, 2 of 7 at 8 ms, 6 of 7 at 12 ms (`all_failures_by_latency`).

![success](figures/success.png)

*Success per condition with both intervals. The three passing perturbations cannot be told apart from nominal at n = 20; the
two conditions with latency fail.*

![accuracy](figures/accuracy.png)

*Accuracy per run. Friction spreads the unaligned error (p95 74 mm against nominal 20 mm) without spreading the ATE: the
alignment absorbs it. Latency moves both; the red runs (goal misses) of the latency condition form two clusters, about 44 mm ATE
at 8 ms and about 120 mm at 12 ms.*

![timing](figures/timing.png)

*Left: tick-time histogram of all 408 278 ticks. Three populations: 0 ms (the settle phase, joint PD only), 2.5 to 3 ms
(estimator + controller) and 6 to 7 ms (ticks on which the navigator also ran). Right: deadline misses per run do not follow
machine load (Spearman ρ = 0.08 over load 0.4 to 3.7 on 32 cores; `load_vs_miss_spearman`, `load_min_max`).*

### Advanced: fragility, the cause of the failures, and the failure census

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| delay at which half the runs are lost (sweep, interpolated; separated data) | 14.0 ms (between 12 and 16) | 12 to 20 ms | `sweep_fall_x50_ms` |
| soft swing: runs lost at 16 and 20 ms, of 16 | **16, missed** | ≤ 1 | `soft_swing_falls_at_16_20ms` |
| soft swing walks at 0 ms | 1.00 (8/8) | ≥ 0.75 | `soft_swing_nominal_success` |
| stance contact-point speed, 12 ms over 0 ms | 1.60 | ≥ 1.5 | `slip_ratio_12ms_over_0` |
| † split delay at 16 ms: one leg class loses ≥ 6 of 8, the other ≤ 2 | 1 (swing 8 of 8, stance 0 of 8) | 1 | `split_delay_decisive` |
| † goal misses in which the estimate is ahead of the robot (threshold set after these runs existed: a post-hoc description, not counted in the 34 of 40) | 1.00 (32 of 32) | ≥ 0.8 | `goal_miss_short_frac` |
| † handover loses ≥ 6 of 8 and swing loop ≤ 2 of 8 at 16 ms | **0 (handover 0 of 8, swing loop 8 of 8), missed** | 1 | `handover_decisive` |
| ‡ end along-track error against $-\int \bar s_x\,dt$ of the anchored feet, slope over 32 runs (0 to 12 ms) | 0.90 | 0.7 to 1.3 | `slip_pred_slope` |
| ‡ the same, $R^2$ | 0.993 | ≥ 0.8 | `slip_pred_r2` |
| ‡ intervention: true foot velocity into the InEKF at 12 ms, failed runs of 8 (stock 8 of 8) | 0 | ≤ 1 | `oracle_feet_failures_12ms` |
| ‡ sim-to-sim, sim-to-real row 1: delay on the sensor path at 8, 12, 16 ms, failed and lost within 2 of 8 of the torque path | 1 | 1 | `sensor_delay_transfer` |
| re-runs of the same seed and parameters (sweep 0 ms against nominal; signed-slip runs against the sweep), final error and ATE | 0 | 0 | `determinism_max_diff_m` |
| every video under 6 MB | 1 (largest 1.56 MB) | 1 | `media_under_6MB` |

Latency sweep (`sweep_table`; 8 seeds per level, nothing else perturbed):

| Delay | 0 | 4 | 8 | 12 | 16 | 20 | 24 ms |
|---|---|---|---|---|---|---|---|
| failed (any cause) | 0 | 0 | 6 | 8 | 8 | 8 | 8 |
| lost (fall or fault) | 0 | 0 | 0 | 0 | 8 | 8 | 8 |
| mean stance slip speed | 0.043 | 0.053 | 0.060 | 0.069 | 0.159 | 0.295 | 0.657 m/s |
| median ATE of runs not lost | 17.1 | 5.9 | 42.4 | 120 | | | mm |

Failures of any cause reach one half between 4 and 8 ms (interpolated 6.7 ms, `sweep_fail_x50_ms`); losing the robot, between
12 and 16 ms (14.0 ms). Below 16 ms the sweep's runs fail by arriving in the wrong place, not by falling.
The one harness run lost below 16 ms had low friction as well (Failure analysis, "The one lost run below 16 ms").

![fragility](figures/fragility.png)

*Fraction of 8 runs lost (squares) and failed for any reason (circles) against the delay. Amber band: the swing-loop delay
margins 12.2 to 17.2 ms. Violet diamonds: the soft swing, whose margin band (violet, from 24.5 ms) predicted it would survive
to beyond 24 ms; it was lost at every delay from 8 ms.*

![mechanism](figures/mechanism.png)

*Left: slip speed of loaded feet rises with delay, and the soft swing slips 5.3 times more than the stock swing at 8 ms. Centre: 16 ms of delay
on part of the torque only. Delaying the swing legs loses all 8 runs; delaying the stance legs, or only the first 16 ms of each
swing (the handover), loses none; delaying the swing loop after the handover loses all 8. Right: the swing foot on seed 1000;
the bar is the median apex, the text the share of scheduled stance with the foot off the ground.*

Videos (each a kinematic replay of the logged run; grey dots true path, blue the estimate, amber the plan):

[![nominal](media/nominal_run.png)](media/nominal_run.mp4)
[video: nominal run, seed 1000](media/nominal_run.mp4): arrives 0.120 m from the goal, ATE 17 mm.

[![goal miss](media/latency_12ms_goal_miss.png)](media/latency_12ms_goal_miss.mp4)
[video: 12 ms latency, seed 1006, goal miss](media/latency_12ms_goal_miss.mp4): the blue estimate reaches the goal and the robot
stops 0.543 m short of it.

[![fall](media/latency_16ms_fall.png)](media/latency_16ms_fall.mp4)
[video: 16 ms latency, seed 1000, fall](media/latency_16ms_fall.mp4).

[![soft swing fall](media/soft_swing_8ms_fall.png)](media/soft_swing_8ms_fall.mp4)
[video: soft swing at 8 ms, seed 1000, fall](media/soft_swing_8ms_fall.mp4): the intervention that was meant to fix the falls.

## Failure analysis

In the harness, sweep, soft-swing and split experiments, 113 runs failed: 32 goal misses, 28 falls and 53 QP faults
(`failed_runs`, `failed_by_cause`). Every one is listed in `results.json` with its parameters, cause, final error, ATE, peak
tilt and end time. The third session's oracle-feet and sensor-path runs add 24 failures (16 goal misses, 4 falls, 4 faults;
`failed_runs_new_by_cause`); its 32 signed-slip runs repeat sweep runs exactly and are not counted twice. The fourth session's 8
sensor-path runs at 4 ms all arrived; its 6 trace runs re-run one harness failure and are reported on their own ("The one lost
run below 16 ms").

### Latency: the estimate arrives, the robot does not

All 18 harness failures in which the robot was not lost, and the 14 of the sweep at 8 and 12 ms, are goal misses: the navigator stopped because
its estimate was within 0.15 m of the goal, and the true base was more than 0.30 m away. In all 32 the estimate was ahead of
the robot along the route, by a median 0.35 m (`goal_miss_short_frac`, `goal_miss_ahead_m_median`). The robot believed it had
walked further than it had.

The picture: the filter treats a foot in stance as a nail in the floor and measures the body against it. If the nail creeps
backwards while the body walks forwards, the body seems to have gone further than it did.

#### Where the over-count comes from

With the foot at $p_f = p + R\,r(q)$ (base position $p$, attitude $R$, foot position $r(q)$ in the body from the encoders),
differentiating gives

$$
\dot p_f = \dot p + \omega \times R r + R J \dot q
\quad\Rightarrow\quad
\dot p = \dot p_f - \omega \times R r - R J\dot q .
$$

The InEKF of module 11 does this through its foot states. At touchdown of foot $i$ at time $t_i$ it sets
$\hat d_i = \hat p + \hat R f_i$, and after that moves $\hat d_i$ only by its rolling-foot model. Let $s_i$ be the world
velocity of the true contact point, which is zero for a foot that rolls without slipping, so the true foot point is
$d_i(t) = d_i(t_i) + \int_{t_i}^{t} s_i\,dt'$. The kinematic measurement $z_i = \hat R f_i + \hat p - \hat d_i$ pulls $\hat p$
towards $\hat d_i - \hat R f_i$. With $\hat R \approx R$ and exact kinematics, $R f_i = d_i - p$, so the filter settles at

$$
\hat p - p = \hat d_i - d_i = -\int_{t_i}^{t} s_i\,dt' \qquad (\text{one anchored foot, error zero at } t_i).
$$

With a set $A(t)$ of anchored feet weighted equally, the least-squares fixed point is the mean, so the position error
$e = \hat p - p$ grows at $\dot e = -\bar s$, with $\bar s = \frac{1}{|A|}\sum_{i \in A} s_i$. When a foot lifts off, the error it
caused stays in $\hat p$, and the next touchdown anchors a new foot at the wrong $\hat p$, so nothing pulls the error back.
From the known start ($e = 0$ at $t_0$):

$$
\hat p_x(T) - p_x(T) = -\int_{t_0}^{T} \bar s_x(t)\,dt .
$$

Units: (m/s) · s = m. A stance foot that slides backwards ($\bar s_x < 0$) makes the estimate run ahead. The assumptions: equal
weights (the filter weights each foot by its kinematic covariance, which depends on the leg Jacobian), the IMU adds little
position information over a stance, the heading error is small on this mostly straight route, and $s_i$ is measured at the
contact point of the filter's own rolling model (12.5 mm radius), so a foot that rolls as the model says has $s_i = 0$.

#### Testing it: the signed slip of the anchored feet

The first build measured only the unsigned contact-point speed of loaded feet. It rises from 0.043 m/s at 0 ms to 0.069 m/s at
12 ms (`slip_ratio_12ms_over_0` = 1.60), but a magnitude cannot say which way the estimate errs: at 0 ms the slip is 0.043 m/s
and the along-track error is −0.4 %, the estimate slightly behind. So I re-ran the sweep's 0, 4, 8 and 12 ms levels (seeds
1000 to 1007) with `AnchoredSlipMeter`, which reads which feet the filter holds as contacts at each tick (`flt.active`) and
integrates the signed x-velocity of their contact points. The meter does not change the run: final error and ATE equal the
cached sweep runs to 0 (`signed_vs_sweep_max_diff_m`). Results (`signed_table`, 8 runs per level; along-track error in % of
the true path):

| Torque delay | 0 ms | 4 ms | 8 ms | 12 ms |
|---|---|---|---|---|
| mean x-velocity of the anchored contact points | +0.0014 m/s | −0.0039 m/s | −0.0196 m/s | −0.0425 m/s |
| predicted along-track error, $-\int \bar s_x\,dt$ | −0.35 % | +0.98 % | +4.94 % | +11.12 % |
| measured along-track error, same runs | −0.41 % | +0.83 % | +4.04 % | +10.02 % |
| measured, harness latency condition (other seeds, `latency_levels_along_track_err_pct`) | −0.41 % | +0.87 % | +4.00 % | +10.01 % |
| failed runs of 8 | 0 | 0 | 6 | 8 |

At 0 ms the anchored feet creep forward on average (+1.4 mm/s) and the estimate ends 17 mm behind; the 0.043 m/s of unsigned
slip is almost all motion that cancels over a stride. With delay the mean turns backwards. Per run, the measured end error
against the predicted one has slope 0.90, intercept −5.8 mm, $R^2$ = 0.993 and residual RMS 13 mm over the 32 runs
(`slip_pred_slope`, `slip_pred_intercept_m`, `slip_pred_r2`, `slip_pred_resid_rms_m`). The prediction over-counts by about
10 %; equal foot weights and the IMU's share are the two assumptions I would check first, and I have not.

Worked example at 12 ms: the anchored feet slide back at a mean 0.0425 m/s. The integral over a run is 0.416 m on average
(the quotient, 9.8 s, is the time with at least one foot anchored, out of 11.7 s of trotting, the mean `time_s` of these runs). The true path is 3.74 m
(the robot stops short), so the prediction is 11.1 %; measured, 0.375 m or 10.0 %. The navigator stops when the estimate is
within 0.15 m of the goal, so a 0.375 m over-count plus a stop up to 0.15 m before the goal puts the robot up to 0.53 m short.
The measured final errors at 12 ms are 0.50 to 0.54 m (the `signed` runs in `runs_advanced.json`).

#### The intervention: the same slip, a filter that knows about it

A correlation, however tight, can share a cause with the outcome. So I changed only the estimator: at 12 ms on the torque,
`TappedBridge(oracle_feet=True)` replaces the filter's rolling-foot input by the true velocity of each foot-sphere centre, so an
anchored foot in the filter moves exactly as the real one does. The physics, the controller and the navigator are untouched.
The prediction, written before the runs: at most 1 of 8 runs fails (stock: 8 of 8).

Measured (`oracle_table`): 0 of 8 failed (McNemar against the stock runs on the same seeds: $n_{01}$ = 8, $n_{10}$ = 0,
p = 0.0078, `mcnemar_oracle_vs_stock_12ms`). The final error median is 0.132 m (nominal 0.120 m), the along-track error
−0.2 %, the ATE 18 mm (nominal 16.7 mm). The feet slid as much as before: the anchored contact points moved back at a mean
0.041 m/s (stock 0.0425) and the unsigned slip speed was 0.079 m/s (stock 0.069). The slip integral predicted 0.37 m of
over-count for a filter that assumes fixed feet; the oracle filter ended a median 8 mm behind the truth.

This is what I expected, and what surprised me is how complete it is: the trot at 12 ms is good enough to reach the goal when the
robot knows where it is. On these 8 seeds, 12 ms of delay cost the mission nothing through the gait and everything through the
estimate. So the mechanism of the goal misses is the stationary-foot assumption of leg odometry, violated by stance feet
that slide backwards under delay. What the intervention does not explain is why delay makes the stance feet slide backwards;
that is a property of the gait under delay that I have not isolated (the next measurement: the tangential stance force against
the friction cone, per foot, at 0 and 12 ms).

![anchored slip](figures/anchored_slip.png)

*Left: end-of-run x error of the estimate against the error predicted from the signed slip of the feet the filter anchors (32
runs, sweep seeds 1000 to 1007), and the 8 oracle-feet runs at 12 ms (violet diamonds), whose feet slid as far but whose
estimate did not follow. Right: failed runs of 8 for the intervention and for the delay moved to the sensor path (see
"Sim-to-real assessment").*

![failures](figures/failures.png)

*The 18 goal misses of the harness. Red: the true path; blue dashed: what the robot believed. The estimates end inside or at
the edge of the green circle, and the true paths end short of it.*

### The ATE p95 miss: the alignment hides part of the same error

`all_ate_p95_m` = 131 mm against ≤ 100 mm. Three runs of the all-four condition exceed 100 mm (242 and 111 mm at 12 ms, 119 mm
at 8 ms), all goal misses, so this is the same slip over-count. The alignment trap is visible in the per-level medians of the latency condition
(`latency_levels_ate_vs_raw`): at 12 ms the aligned ATE is 118 mm and the unaligned error 260 mm; at 4 ms the aligned ATE is
5.1 mm, lower than nominal's 16 mm, while the unaligned error is 34 mm, twice nominal's. A rigid alignment rotates and shifts
the estimate onto the truth, and it can absorb much of a straight-line scale error that way. An ATE alone would have called the
4 ms runs the most accurate of the harness.

### Deadline misses: the navigator runs inside the control tick

`ctrl_deadline_miss_median` = 3.29 % against ≤ 1 %. The tick-time records of the 136 advanced runs split the ticks: on the ticks
where the 10 Hz navigator also ran, the median miss fraction is 100 % (median tick 6.8 ms); on all other drive ticks it is
0.034 % (p99 3.4 ms; `deadline_miss_nav_ticks_median`, `deadline_miss_other_ticks_median`, `tick_p50_nav_ms_median`,
`tick_p99_other_ms_median`). The 120 harness runs, where the 3.29 % comes from, recorded only a histogram of tick times, not
which tick was which, so on them I can only check consistency. The navigator runs on the first drive tick (tick 375, after the
1.5 s settle) and on every 25th after it, so a run of $n$ ticks has $\lceil (n - 375)/25 \rceil$ navigator ticks. The median
harness run lasts 13.55 s, 12.05 s of them after the settle (`harness_run_s_median`, `harness_drive_s_median`), and the median
share of navigator ticks is 3.56 % (`harness_nav_tick_share_median`). If every late tick were a navigator tick, the late
fraction of navigator ticks would be the miss fraction divided by that share; its median over the 120 runs is 0.93
(`harness_nav_ticks_late_implied_median`), so about 93 % of navigator ticks were late, against 100 % in the 136 advanced runs.
In 13 of the 120 runs the quotient exceeds 1 (maximum 2.8, `harness_nav_ticks_late_implied_min_max`): those runs had more late
ticks than navigator ticks, so there the assumption fails and other ticks were late too. Load does not explain the misses
over all runs (ρ = 0.08). The cause is architectural: module 15 calls the DWA inside the 4 ms loop, and the simulation waits for it. On a robot
the tick would be late, or the torque would be held for an extra period, which this module shows to be the expensive
direction. The fix is the one module 15's README already names: the navigator in its own thread, handing the controller a
command.

### The fall onset: the right number for the wrong reason

The prediction from the delay margin of the swing loop was a loss onset between 12.2 and 17.2 ms. The sweep put it between 12
and 16 ms (x50 = 14.0 ms). Had I stopped there, the chapter would have claimed a validated mechanism. Three experiments then
tested it.

1. The soft swing refuted it. Halving the swing loop's $\omega_n$ at the same damping ratio doubles its delay margin to 24.5 to
   34.4 ms. The prediction was ≤ 1 of 16 runs lost at 16 and 20 ms. Measured: 16 of 16 lost, and also 8 of 8 at 8 ms and at 12 ms,
   where the stock controller lost none (`soft_table`; McNemar soft against stock at 8 ms, $n_{10}$ = 8, p = 0.0078). The soft
   controller walks perfectly at 0 ms (8/8, `soft_swing_nominal_success`). Lower swing bandwidth made the robot more fragile to
   delay, the opposite of the margin argument.
2. The split delay confirmed the channel. At 16 ms, delaying only the joints of legs in swing loses 8 of 8; delaying only stance legs
   loses 0 of 8, and those 8 arrive with a median final error of 0.20 m (`split_table`). The swing channel is where the delay
   hurts.
3. The handover test refuted my second hypothesis. I suspected the first 16 ms of each swing, in which the
   lifted leg is still fed the stance torque computed before lift-off and keeps pushing on the ground. Delaying only that part
   loses 0 of 8 (median final error 0.12 m, as nominal). Delaying the swing PD loop after the handover loses 8 of 8, all at
   simulated t = 4.3 to 5.1 s, 2.8 to 3.6 s after the trot started (`handover_decisive` = 0).

So the delayed swing feedback loop is the fatal path, but its isolated linear model does not describe why. The 3-joint model
with the physical joint damping puts the stock onset at 24 ms, not 12 to 16 ms, and ranks the soft gains as more tolerant
(60 ms), the opposite of what happened (`leg3_onset_ms`). The swing probe (seed 1000, `swing_probe`) shows what the foot does:

| Gains, delay | Outcome in 4 s | Median swing apex | Scheduled stance with the foot in the air |
|---|---|---|---|
| stock, 0 ms | walking | 82.7 mm | 0.0 % |
| stock, 8 ms | walking | 92.4 mm | 0.02 % |
| stock, 12 ms | walking | 98.9 mm | 1.0 % |
| stock, 16 ms swing loop only | fault at t = 4.3 s | 122.3 mm | 1.8 % |
| soft, 0 ms | walking | 88.2 mm | 6.6 % |
| soft, 8 ms | walking (lost later in full missions) | 108.5 mm | 19.8 % |

With delay the swing foot overshoots its 70 mm Bezier apex more and more (83 to 122 mm for the stock gains): the loop is less
damped, as the margin argument says, but it is still landing on time (1.8 % of stance in the air). With the soft gains the foot
is late: at 0 ms it is still in the air for 6.6 % of the time the schedule calls stance, and at 8 ms for 19.8 %. In that time the
force QP distributes the body's weight over a foot that is not on the ground. The schedule-driven controller (module 09 takes
contact from the clock, not from sensing) has no way to notice. My reading, which these six runs support but do not prove:
the soft swing fails by tracking lag against a fixed touchdown time, a failure that a delay margin cannot see because it is a
property of a finite-time trajectory, not of a stability boundary. For the stock gains, what turns the overshoot into a fall I
have not isolated; the next measurement would be the foot's touchdown velocity and the stance-force transient after it.

What the episode teaches: an LTI margin computed per loop gave the right onset for the stock gains and the wrong sign for a
design change. Only the intervention showed it.

### A fault is a fall

Module 08's QP has no feasible start when the commanded wrench cannot be met inside the friction pyramid and torque limits,
and module 15 then ends the mission with no torque. On hardware that is a collapse. The 53 faults came at a logged peak tilt
of 12 to 49° (median 35°; `fault_tilt_deg_min_max`, `fault_tilt_deg_median`); the 28 falls, at 30 to 50°. The low end
(12°) is the soft swing at 12 ms: the robot was already lost, and the QP noticed before the tilt threshold did. Counting only
`fell` would have reported 1 of 8 lost at 20 ms in the sweep where all 8 were lost.

### The one lost run below 16 ms: low friction and delay together

Of the 19 harness failures, 18 are goal misses. The nineteenth is run 6 of the all-four condition (seed 1006: mass factor
0.921, μ = 0.440, noise ×2.94, 12 ms). Its QP faulted at t = 4.30 s with a peak tilt of 34.5°, 3.33 m from the goal
(`runs_intermediate.json`, `runs.all[6]`); it is the 1 of 20 in `all_fall_rate`. The module's summaries in
`modules/README.md` and the roadmap said every failure below 16 ms was a goal miss; this run contradicts that, and until the
fourth session nothing had traced it.

The picture: the controller plans its stance forces inside a friction pyramid that assumes a grippier floor than this one.
Walking gently, the planned forces stay inside the real cone and nothing happens. Delay makes the corrections larger and later,
and on a floor that gives way earlier than the controller thinks, a foot that should push slides.

The numbers behind that picture. Module 08's QP keeps each foot force inside the inscribed pyramid
$|f_x| \le \mu_p f_z$, $|f_y| \le \mu_p f_z$ with $\mu_p = 0.8/\sqrt 2 = 0.566$ (`m08_balance/balance.py`, `MU`). The floor
of this run supports $\lVert f_t \rVert \le \mu f_z$ with $\mu$ = 0.440. The largest tangential force the pyramid admits is
along one axis $\mu_p f_z$ and along a diagonal

$$
\lVert f_t \rVert_{\max} = \sqrt{(\mu_p f_z)^2 + (\mu_p f_z)^2} = \sqrt 2\,\mu_p f_z = 0.8\, f_z ,
$$

so the QP may ask for 0.566 / 0.440 = 1.29 times the force the floor can give along an axis and 0.8 / 0.440 = 1.82 times along
a diagonal. With this robot's mass, $0.921 \times 15.2064$ kg $= 14.01$ kg, and two feet in stance in a trot, each carries
$f_z \approx 14.01 \times 9.81 / 2 = 68.7$ N. The floor gives at most $0.440 \times 68.7 = 30.2$ N sideways or fore-aft; the
pyramid admits 38.9 N along an axis and 55.0 N along a diagonal. A planned force between 30.2 and 38.9 N fore-aft is feasible
for the QP and makes the foot slide.

To separate the four factors I re-ran the run with one of them put back to nominal at a time, and once with only μ and the delay
kept (`trace_1006` in `results.json` and `runs_advanced.json`: 6 runs of 4.3 to 14.4 s simulated, `t_end`, and 2.9 to 11.8 s of wall time, 47 s in total, `wall_s`). The first re-run reproduced the harness run bit for bit
(final error and ATE differ by 0).

| Variant of seed 1006 | Mass | μ | Noise | Delay | Outcome | t end | Peak tilt | Mean stance slip |
|---|---|---|---|---|---|---|---|---|
| as drawn | 0.921 | 0.440 | ×2.94 | 12 ms | QP fault | 4.30 s | 34.5° | 0.327 m/s |
| μ back to 0.8 | 0.921 | 0.8 | ×2.94 | 12 ms | arrives, 0.119 m from the goal | 14.35 s | 9.3° | 0.095 m/s |
| delay back to 0 | 0.921 | 0.440 | ×2.94 | 0 | arrives, 0.180 m from the goal | 13.75 s | 7.9° | 0.088 m/s |
| noise back to ×1 | 0.921 | 0.440 | ×1 | 12 ms | fall | 10.15 s | 40.3° | 0.289 m/s |
| mass back to 1 | 1 | 0.440 | ×2.94 | 12 ms | hits the box | 8.15 s | 28.0° | 0.270 m/s |
| only μ and delay | 1 | 0.440 | ×1 | 12 ms | hits the box | 8.95 s | 12.3° | 0.190 m/s |

Putting back either the friction or the delay saves the run; putting back the mass or the noise does not. In the last three
rows the robot drifted up to 0.51 to 0.56 m off the route (`xtrack_max_m`) and came within 14, 8 and 5 mm of the box before it
fell or touched it. The harness already held the two single-factor halves of the last row: run 6 of the friction condition
(μ 0.440 alone, 0 ms) arrived 0.215 m from the goal, and run 6 of the latency condition (12 ms alone) was a goal miss at
0.543 m. So on this seed neither low friction nor 12 ms of delay loses the robot alone, and together they do. The stance slip
of the failed variants, 0.19 to 0.33 m/s, is 2.8 to 4.7 times the sweep's 0.069 m/s at 12 ms on μ 0.8 (`sweep_table`), and
close to the 0.159 m/s at 16 ms where the sweep starts losing robots.

What surprised me: putting the mass or the noise back did not just leave the outcome unchanged, it changed the way the run
failed (fall, collision). At this point in parameter space the run sits on an edge, and small changes pick the failure, not
whether there is one. One seed cannot give a friction threshold. Of the seven all-four runs drawn at 12 ms, this is the only
one with μ below 0.5 and the only one lost; seed 1000 at μ 0.529, also below the pyramid's 0.566, stopped 0.90 m from the goal
(a goal miss). That the QP's pyramid is the link between the two factors is my inference: I did not log the planned
$\lVert f_t\rVert / f_z$, which is the measurement that would test it (a stance foot asked for more than 0.440 should appear
just before the slip rises). A μ sweep at 12 ms with everything else nominal, 8 seeds per level, would turn this one run into
an onset.

### Tips, pitfalls and what to watch

| Pitfall | What it did, or would have done, here | Check or fix |
|---|---|---|
| the perturbation reaches the software, or misses the physics | setting only the floor left every contact at μ = 0.8, so every "μ = 0.4" run would have walked on 0.8 and the friction condition would have passed for the wrong reason | read the contact friction after `perturb` (0.4 exactly) and confirm the controller's mass comes from `m_nom` |
| conditions run on different seeds | the paired ATEs of noise and nominal correlate at 0.90; unpaired, the comparison needs about three times the runs | the same seeds in every condition, then McNemar on successes and paired differences on metrics |
| Wald interval at n = 20 | 20/20 gives [1, 1] | Wilson, and Clopper-Pearson when the bound will be relied on; say "20/20, failure rate below 14 % (95 %)", not "100 %" |
| ATE quoted alone | the alignment absorbed a 0.9 % along-track over-count at 4 ms and made those runs look the most accurate | report the unaligned error next to the ATE |
| ATE compared across log rates | the same run logged every 40 ms instead of 50 ms gave 17.33 against 17.25 mm (`video_nominal_run` against the cached run) | fix the log rate before comparing ATEs across code versions |
| counting only falls | "fell" alone missed 53 of the 81 lost runs | classify every failure with a cause tree in a fixed order (`cause`) before counting |
| a logistic fragility fit under separation | with 8 runs per level and a sharp onset the MLE does not exist; Newton's method returns a huge slope and a plausible x50 without complaint | `separated` before `logistic_fit` |
| one median for all ticks | a median miss fraction of 3.3 % looked like machine load | split timing by tick type: 100 % of navigator ticks, 0.03 % of the rest |
| a matching number taken as a mechanism | the swing-loop delay margin matched the 12 to 16 ms loss onset; the soft-swing intervention refuted it | predict what an intervention will do before running it, and keep the prediction when it fails |
| a combined-condition failure blamed on its most visible factor | the all-four fault at 12 ms looked like delay; with μ back to 0.8 the same seed arrives, with mass or noise back it still fails | re-run the failed draw with one factor put back at a time before naming a cause |
| an unsigned meter used for a signed claim | the slip speed rose 1.60 times from 0 to 12 ms, but at 0 ms the mean slip of 0.043 m/s came with a −0.4 % along-track error, so the magnitude could not say which way the estimate would err | measure the signed velocity of the feet the estimator anchors, in the direction of the claimed error (`AnchoredSlipMeter`) |

Two habits that are not pitfalls:

- A healthy fragility plot has failures of any kind starting before falls (the estimate degrades before the gait does), with a
  gap between them. Here the gap is 4 to 8 ms against 12 to 16 ms. If falls come first, look at the controller; if the gap is
  small, the estimator is not the weak link.
- The debug order that worked when a randomised condition failed: split the condition into its factors (here the all-four
  failures sorted by the drawn delay), sweep the factor that explains it with everything else nominal, then apply it to one
  part of the system at a time, and finally intervene on the part you think is responsible.

### Sim-to-real assessment

Nothing below was measured on hardware. Each row names the simulation's assumption, what this module's result depends on it,
and what I would measure first on a real Go2. The first row is the one I could test without hardware, as a sim-to-sim
experiment (next subsection); the others are still assumptions.

| Assumption here | What on hardware breaks it | What depends on it | Measure first |
|---|---|---|---|
| latency is a constant whole-tick delay of the full torque, the sensors are fresh | sensor-to-torque latency has parts (IMU and encoder sampling, bus, driver queue, motor current loop) and jitters | the sweep's onsets (failures from 4 to 8 ms, losses from 12 to 16 ms). Tested sim-to-sim at 4, 8, 12 and 16 ms: with the delay on the sensors instead, failures start between 4 and 8 ms and losses between 12 and 16 ms, the same brackets as on the torque path; at 8 ms the sensor path fails 8 of 8 against 6 of 8, and the over-count is larger | round-trip latency: command a torque step, timestamp the encoder response; its distribution, not its mean |
| torque actuators are ideal sources clipped at ±23.7 / ±45.4 N m | motor torque-speed limits, current-loop bandwidth, gear friction beyond the MJCF's 0.2 N m frictionloss | the swing loop, which this module shows is the fragile channel, is the fastest torque demand on the robot | swing-foot tracking at 0 ms on the real leg, in the air: the apex overshoot and touchdown lag of the swing probe |
| MuJoCo soft contact (13 mm penetration at stance), one μ for the whole floor | real feet roll and deform; ground friction and compliance vary per step | the slip that drives the goal misses; the +10 % over-count at 12 ms is a property of this contact model | leg-odometry drift per metre on the real floor against an external reference, with the same controller |
| mass error sits at the trunk's centre of mass | a payload shifts the CoM and adds a pitch moment; leg masses differ unit to unit | the 7 mm sag and the 20/20 mass result | standing height and pitch with a known payload at the front and at the back |
| the controller's friction pyramid μ = 0.566 | floors below 0.57 exist (μ ≥ 0.4 was drawn here) | the friction condition passed 20/20 on flat ground at walking speed, but μ 0.440 with 12 ms of delay lost the robot (seed 1006, the trace above); turns and stops ask more | the friction cone usage $\lVert f_t\rVert/f_z$ logged in the QP during turns |
| contact from noisy foot forces through a hysteresis; the controller takes contact from the schedule | the real contact signal has its own delay and false positives; the soft-swing failure is a schedule-contact mismatch | the estimator's stance detection and the soft-swing mechanism | contact signal against an external touchdown reference (force plate or video) |
| the navigator, estimator and controller share one thread and the simulator waits | real time does not wait; a 6.8 ms tick in a 4 ms loop is a missed deadline | timing results (3.3 % misses, all on navigator ticks) | per-tick timestamps on the target computer with the navigator in its own thread |
| ground truth from the simulator, bit-identical repeats | hardware runs are never repeatable; ground truth needs motion capture or a survey instrument | the paired comparisons gain less when runs cannot be paired; a 5 % failure bound needs 59 clean runs | the variance of the same mission repeated, before planning how many runs a claim needs |
| one 4 m mission past one box, flat floor | real deployments are longer, with terrain | everything here is a lower bound on what can go wrong | the same harness on module 15's perceptive course and on longer routes |

The direction of the main finding should transfer: delay hurts this stack first through the estimate (slip, over-count, goal
misses) and only later through stability, and the swing loop is the first place where stability goes. The thresholds will not
transfer.

#### One row tested sim-to-sim: the delay on the sensor path

On a real Go2 the delay is not all in the torque. The IMU and encoders are sampled, sent over a bus and queued before the
controller sees them, so part of the delay sits on the sensor path. The claim tested here is that the sweep's onsets do not
depend on where the delay sits.

For one linear loop the answer is no, for stability. With plant $P(s)$, controller $C(s)$ and a delay $\tau$, a delay on the
torque gives $u(t) = (C * e)(t - \tau)$ and a delay on the measurement gives $e = r - y(t - \tau)$. Going once round the loop,

$$
L_\text{torque}(s) = C(s)\,P(s)\,e^{-s\tau}, \qquad L_\text{sensor}(s) = C(s)\,e^{-s\tau}\,P(s),
$$

which are equal for single-input single-output transfer functions, so the delay margin $\varphi_m/\omega_c$ of the Theory section
is the same on both paths. The closed-loop responses to the reference $r$ differ:

$$
T_\text{torque} = \frac{C P e^{-s\tau}}{1 + C P e^{-s\tau}}, \qquad T_\text{sensor} = \frac{C P}{1 + C P e^{-s\tau}} ,
$$

so with the delay on the sensors the references (gait clock, swing Bezier, navigator command) reach the motors fresh, and with
it on the torque they arrive late. The estimator also changes: with every sensor stream delayed by the same $\tau$, the InEKF
sees a consistent, old robot and returns the state of $\tau$ ago; with the delay on the torque it is current. My prediction,
written into `ACCEPT` before the runs: failures and losses within 2 of 8 of the torque path at 8, 12 and 16 ms.

The test: `NoisyProprioception(L)` holds everything `read()` returns (IMU sample, encoder angles and rates, contact flags) for
$L$ ticks; the torque is fresh. Seeds 1000 to 1007, nothing else perturbed (`sensor_table`):

| Delay | 4 ms (fourth session) | 8 ms | 12 ms | 16 ms |
|---|---|---|---|---|
| failed of 8, sensor path / torque path | 0 / 0 | 8 / 6 | 8 / 8 | 8 / 8 |
| lost of 8, sensor path / torque path | 0 / 0 | 0 / 0 | 0 / 0 | 8 / 8 (4 falls, 4 QP faults) |
| final error median, sensor path | 0.176 m | 0.350 m | 0.611 m | 2.42 m |
| along-track over-count, sensor path / torque path (same seeds) | 1.05 % / 0.83 % | 5.5 % / 4.0 % | 13.0 % / 10.0 % | |

The prediction held (`sensor_delay_transfer` = 1), but it is a weak test. Where both paths saturate (8 of 8 failed at 12 and
16 ms, 8 of 8 lost at 16 ms) it could only have failed if the sensor path did better, and its three levels did not bracket the
failure onset on the sensor path, which already failed 8 of 8 at 8 ms. What it does pin down is the loss onset: 0 of 8 lost at
12 ms and 8 of 8 at 16 ms on both paths. After a verifier pointed out the missing bracket, I ran the sensor path at 4 ms in a
fourth session, outside the ‡ row: 0 of 8 failed, final error median 0.176 m (torque path at 4 ms: 0 of 8, 0.166 m). So the
failure onset lies between 4 and 8 ms on both paths. At 4 ms resolution I cannot say whether the sensor path's onset is lower;
8 of 8 against 6 of 8 at 8 ms points that way, and a 6 ms level would need the physics loop changed (the delay lives on the 4 ms
grid). Two things differ. At 8 ms the sensor path fails all 8 runs where the torque path fails 6, and at 8 and 12 ms the
over-count is about 1.3 times larger. I did not trace why. The anchored-slip meter is not a clean tool here: it pairs the
filter's contact set, which is now $\tau$ old, with the current foot velocity, and at 12 ms its prediction covers 0.33 of the
0.48 m median over-count. A meter that delays the foot velocity by the same $\tau$ is the next thing to write. For hardware the
consequence is that a latency budget has to be met on the round trip, sensor sample to motor current, and that a delay in the
sensor stream hurts the odometry at least as much as one in the command stream.

### Where this sits in the whole robot

The chain from estimation to mapping to planning to control is only as good as the link that fails first under perturbations
the designer did not model. This harness found that link with numbers: not mass, friction or sensor noise in these ranges, but
delay, and through the estimate before the gait (the oracle-feet intervention turned 8 of 8 goal misses at 12 ms into 0 of 8
without touching the gait). That ordering matters downstream: a map built at the estimated pose (module 15's
perceptive layer, module 13's SLAM) inherits a 4 % scale error at 8 ms of delay, long before the robot falls, and the planner
then plans in a slightly wrong world. Exteroceptive localisation (scan matching, module 13) would correct exactly the
unobservable along-track error that produced the goal misses; a contact-aware controller that senses touchdown instead of
trusting the clock would remove the schedule mismatch that sank the soft swing. The open questions this leaves: the last step
from swing overshoot to fall for the stock gains, the same harness on module 16's learned DAgger policy (does a learned
controller trade the swing-loop fragility for another?), and the run counts a real-robot claim needs when runs can no longer be
paired.

## References

- E. B. Wilson, "Probable inference, the law of succession, and statistical inference", Journal of the American Statistical
  Association 22(158), 1927, pp. 209 to 212: the score interval (`wilson`).
- C. J. Clopper, E. S. Pearson, "The use of confidence or fiducial limits illustrated in the case of the binomial",
  Biometrika 26(4), 1934, pp. 404 to 413: the exact interval (`clopper_pearson`).
- L. D. Brown, T. T. Cai, A. DasGupta, "Interval estimation for a binomial proportion", Statistical Science 16(2), 2001,
  pp. 101 to 133: the oscillating coverage of these intervals and the failure of Wald near 0 and 1, reproduced in `coverage.png`.
- A. Agresti, B. A. Coull, "Approximate is better than 'exact' for interval estimation of binomial proportions", The American
  Statistician 52(2), 1998, pp. 119 to 126: why Wilson is the better estimate and Clopper-Pearson the conservative bound.
- J. A. Hanley, A. Lippman-Hand, "If nothing goes wrong, is everything all right? Interpreting zero numerators", JAMA 249(13),
  1983, pp. 1743 to 1745: the rule of three.
- Q. McNemar, "Note on the sampling error of the difference between correlated proportions or percentages", Psychometrika
  12(2), 1947, pp. 153 to 157: the paired test (`mcnemar`, exact form).
- B. Efron, "Bootstrap methods: another look at the jackknife", Annals of Statistics 7(1), 1979, pp. 1 to 26: the bootstrap
  (`bootstrap_ci`, percentile form).
- A. Albert, J. A. Anderson, "On the existence of maximum likelihood estimates in logistic regression models", Biometrika
  71(1), 1984, pp. 1 to 10: separation and the non-existence of the MLE (`separated`).
- K. J. Åström, R. M. Murray, *Feedback Systems*, Princeton University Press, 2008, Section 9.3 (stability margins): gain
  crossover and phase margin, from which the delay margin $\varphi_m/\omega_c$ is derived above.
- J. Sturm, N. Engelhard, F. Endres, W. Burgard, D. Cremers, "A benchmark for the evaluation of RGB-D SLAM systems", IEEE/RSJ
  IROS, 2012: the ATE definition (through module 11's `ate`).
- S. Umeyama, "Least-squares estimation of transformation parameters between two point patterns", IEEE Transactions on Pattern
  Analysis and Machine Intelligence 13(4), 1991, pp. 376 to 380: the alignment inside the ATE.
- R. Hartley, M. Ghaffari, R. M. Eustice, J. W. Grizzle, "Contact-aided invariant extended Kalman filtering for robot state
  estimation", International Journal of Robotics Research 39(4), 2020: the filter under test (through modules 11 and 15), and
  its assumption of a stationary stance foot that slip violates.
- J. Tobin, R. Fong, A. Ray, J. Schneider, W. Zaremba, P. Abbeel, "Domain randomization for transferring deep neural networks
  from simulation to the real world", IEEE/RSJ IROS, 2017 (arXiv:1703.06907): randomising the simulator rather than modelling it.
- X. B. Peng, M. Andrychowicz, W. Zaremba, P. Abbeel, "Sim-to-real transfer of robotic control with dynamics randomization",
  IEEE ICRA, 2018 (arXiv:1710.06537): randomising mass, friction and latency for a controller, the factors used here.
- J. Hwangbo, J. Lee, A. Dosovitskiy, D. Bellicoso, V. Tsounis, V. Koltun, M. Hutter, "Learning agile and dynamic motor skills
  for legged robots", Science Robotics 4(26), 2019: actuator dynamics as the gap between ideal torque sources and hardware
  (sim-to-real table).
- E. Todorov, T. Erez, Y. Tassa, "MuJoCo: A physics engine for model-based control", IEEE/RSJ IROS, 2012: the simulator, its
  soft contact and contact-parameter mixing.
- Modules [06](../m06_sensors/README.md), [08](../m08_balance/README.md), [09](../m09_locomotion/README.md),
  [11](../m11_estimation/README.md), [15](../m15_navigation/README.md), and `MODULE_SPEC.md` (soft-contact foot height).
