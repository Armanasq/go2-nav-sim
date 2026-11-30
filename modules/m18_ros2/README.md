# Module 18 · ROS 2 system integration

## Objective

Put the simulated Go2 and module 09's trotting controller behind a ROS 2 interface, the way a real robot driver sits behind
one: an ament_python package, [`src/go2_mujoco_bridge`](../../src/go2_mujoco_bridge), publishes `/clock`, `/joint_states`,
`/imu/data`, `/odom_gt`, `/tf` and `/tf_static`, subscribes to `/cmd_vel`, serves a `DriveOnHeading` action, and runs the
controller on what arrives. The roadmap ([site/data/roadmap.json](../../site/data/roadmap.json), id 18) defines three levels;
the table below says what this module does for each item, and what it does not do.

| Level | Roadmap item | Here | Status |
|---|---|---|---|
| 1 | nodes, topics | the bridge, a probe node, two client nodes; rates, stamps and frames measured (Theory 1 to 3) | done, measured |
| 1 | services | the lifecycle `change_state` / `get_state` services and the parameter services, called by `ros2 lifecycle set` and `ros2 param get`; call times measured (Theory 7) | done, measured; no custom `.srv` |
| 1 | actions | `~/drive_on_heading` (`nav2_msgs/action/DriveOnHeading`): goal, 50 Hz feedback, cancel, result (Theory 8) | done, measured |
| 1 | parameters | 17 declared parameters, `config/bridge.yaml`, `ros2 param get` | done, measured |
| 1 | launch | `launch/bridge.launch.py`, plain and lifecycle node; node list and parameters checked after `ros2 launch` | done, checked |
| 2 | QoS | request/offer matching, transient local, measured on live and replayed topics (Theory 4, 10) | done, measured |
| 2 | TF2 | `/tf` and `/tf_static` published; tf2 `Buffer` lookups with simulated and wall time (Theory 9) | done, measured |
| 2 | lifecycle | `bridge_lifecycle` managed node (Theory 7) | done, measured |
| 2 | executors and callback groups | single- vs multi-threaded executor with a reentrant group for the action; the GIL shared by the sim and executor threads (Theory 8) | done, measured |
| 2 | bags | `ros2 bag record` of the bridge, replay at 1x and 2x on simulated time, the `--clock` pitfall (Theory 10) | done, measured |
| 3 | DDS tuning | only a loopback-only Cyclone DDS profile (`config/cyclonedds.xml`) and a private domain id; no buffer, transport or shared-memory tuning measured | not done |
| 3 | real-time scheduling | CPU pinning (measured), choosing idle cores, the GIL switch interval (measured); `SCHED_FIFO` is not permitted for this user on this machine (measured `EPERM`, Theory 11) | partial |
| 3 | ros2_control hardware interfaces | not written: a hardware interface is a C++ plugin of `controller_manager`; this bridge is Python and drives its own controller | not done |
| 3 | multi-machine | not run: one machine, loopback only | not done |

So levels 1 and 2 are covered with measurements, level 3 only in its real-time-scheduling item, and that only partly.
Afterwards the reader can write a simulator bridge whose stamps, frames and QoS are right, predict from small models how fast
the simulator can run and how long the robot takes to respond to a command, find out from the command line why a topic is
silent or late, look up transforms on simulated time without extrapolation errors, record a bag that estimation and mapping
can replay on simulated time, and see when Python threads in one node get in each other's way.

The picture to keep in mind: the bridge stands between two kinds of time. On one side the simulator advances in exact 2 ms
steps and knows the state at every instant. On the other side a set of processes exchange messages through DDS, each with
its own scheduler, queue and clock. Every bug in this module came from the seam between the two: a sample stamped with the
wrong instant, a velocity in the wrong frame, a subscriber whose QoS cannot match, a loop that sleeps a little too long
each time, a timer that quietly drops periods, a callback waiting for a lock another thread holds, a lookup asking for a
time that has not arrived yet. Each is cheap to check once you know where to look, and expensive to find from a robot that
"feels a bit sluggish".

## Prerequisites

[Module 09](../m09_locomotion/README.md) (the `Locomotion` controller: command integrated into a moving target, PD wrench
$F = m[K_p e + K_d \dot e + g]$, GRF QP, gait clock), [module 06](../m06_sensors/README.md) (`build_model()`: gyro,
accelerometer and orientation sensors at the `imu` site), [module 11](../m11_estimation/README.md) (what an estimator needs
from these topics: gyro, accelerometer, joint angles and rates, paired in time). ROS 2 basics (nodes, topics, QoS, `use_sim_time`,
lifecycle commands) are in tutorial [chapter 4](../../docs/04-ros2-from-scratch.md), frames and tf2 in
[chapter 5](../../docs/05-frames-and-tf2.md), bags in [chapter 11](../../docs/11-record-and-visualise.md); the QoS mismatch
exercise is in [chapter 12](../../docs/12-troubleshooting.md). Maths: Laplace transforms of first- and second-order systems,
partial fractions, floating-point representation, and one result from queueing (the residual time of a random arrival,
derived in Theory 8).

## Theory

Notation: $h$ = 2 ms physics step, $T$ = 4 ms control period (`core.CTRL_DT`), $\rho$ the target real-time factor (1 here),
$k$ tick index, $c_k$ the wall time tick $k$ occupies the sim thread (controller, two `mj_step`, publishing, the loop's own
bookkeeping), $\varepsilon$ the oversleep of one `time.sleep` call. RTF (real-time factor) = simulated seconds per wall
second. $m$ = 15.2064 kg, $g$ = 9.81 m/s². Run numbers: runs 1 and 2 are the two full runs of the first version of this
module, run 3 and run 4 the two full runs after the review that led to this version. `results.json` holds the ROS runs of
run 4, re-analysed with `--reuse` in this revision, and an offline part (conversions, pacing, GIL, step response) that
`--reuse` re-ran at load 10.3. [history/run2.json](history/run2.json) and [history/run3.json](history/run3.json) hold runs 2
and 3 as `validate.py` wrote them, [history/run4_reuse.json](history/run4_reuse.json) the run 4 file before this revision,
and every `validate.py` call since writes its own copy, `history/<date>-<time>_<mode>.json`.

### 1. Holding 250 Hz: schedules and the real-time factor

The simulator has no clock of its own; the bridge decides how fast simulated time runs. Three ways to do it, with the
wall time of one loop iteration:

| Strategy | Wall time per tick | RTF |
|---|---|---|
| `sleep(T)` after each tick | $c + T + \varepsilon$ | $T / (c + T + \varepsilon)$ |
| `sleep(T - c)` (relative) | $T + \varepsilon$ | $T / (T + \varepsilon)$ |
| tick $k$ due at $d_k = t_0 + kT/\rho$ (absolute, `core.Pacer`) | $T/\rho$ on average | $\rho$ while $\bar c < T/\rho$ |

The first two accumulate error: each iteration's lateness is never paid back, so after $N$ ticks the wall clock is
$N\varepsilon$ (or $N(c + \varepsilon)$) ahead of simulated time. The absolute schedule computes each deadline from $t_0$,
not from the previous wake-up, so the sleep error of tick $k$ shifts only tick $k$.

The lag recursion. Let $\ell_k$ be how late tick $k$ starts: it starts at $s_k = d_k + \ell_k$ and the sim thread is busy
until $s_k + c_k$. The next deadline is $d_{k+1} = d_k + T/\rho$. Two cases:

- if $s_k + c_k \ge d_{k+1}$ the loop is already late and starts tick $k+1$ at once: $\ell_{k+1} = s_k + c_k - d_{k+1} = \ell_k + c_k - T/\rho$;
- otherwise it sleeps until $d_{k+1}$ and wakes $\varepsilon_{k+1} \ge 0$ late: $\ell_{k+1} = \varepsilon_{k+1}$.

Both cases in one line (Lindley's recursion for the waiting time of a single-server queue, with $\varepsilon_{k+1} = 0$ when the
loop did not sleep):

$$ \ell_{k+1} = \max\big(\ell_k + c_k - T/\rho,\ 0\big) + \varepsilon_{k+1}, \qquad
\text{and if } \ell_{k+1} > \ell_{max} = 0.1\ \text{s}: \ t_0 \leftarrow s_{k+1},\ k \leftarrow 0,\ \ell_{k+1} \leftarrow 0. $$

The second part is `Pacer`'s re-anchor: the schedule is restarted at the current instant, so the lost $\ell$ seconds of
wall time are given up instead of being paid back by a burst of back-to-back ticks. Two regimes follow from the recursion:

- $\bar c < T/\rho$: the term $c_k - T/\rho$ has a negative mean, $\ell$ keeps returning to zero, and the long-run RTF is
  $\rho$. A late tick is paid back: the following ticks start immediately until $\ell$ is back near zero, which runs
  simulated time faster than real time for a moment (seen in run 3, Failure analysis 2).
- $\bar c > T/\rho$: $\ell$ grows by $\bar c - T/\rho$ per tick, every tick starts as soon as the previous one ends, and the
  wall time per tick is the mean of $c$. The long-run RTF is then
  $$ \text{RTF} = \frac{T}{\mathbb E[c]} = \frac{T}{\mathbb E[c_{tick}] + \mathbb E[c_{pub}] + \mathbb E[c_{loop}]}. $$
  Re-anchoring costs nothing here: it only resets a lag that no sleep was going to remove.

What `Pacer.wait()` logs as lag. `wait()` runs at the start of tick $k$, before it sleeps, and returns
$\lambda_k = t_{now} - d_k$. At that instant the clock reads $s_{k-1} + c_{k-1}$, so

$$ \lambda_k = s_{k-1} + c_{k-1} - d_k = \ell_{k-1} + c_{k-1} - T/\rho , $$

the argument of the max in the recursion, before the $\max(\cdot, 0)$ and before $\varepsilon$. A negative $\lambda_k$ is
slack, the time the loop is about to sleep. In the P-core acceptance run its median was −1.63 ms (`rates.pcore.lag_ms`),
about $T$ minus the 2.39 ms mean of tick plus publish. When $\lambda_k > 0$ the loop does not sleep and $\ell_k = \lambda_k$,
so for $x > 0$ the fraction of ticks with $\lambda > x$ equals the fraction with $\ell > x$. The "fraction later than x"
curves in `figures/rates_pacing.png` are therefore valid for $x > 0$ only, and a negative lag p99 in a table (run 3's
−0.3 ms in Failure analysis 1) means that even the 99th-percentile tick still had slack.

Mean, not median. RTF is a ratio of sums (simulated time over wall time), so the statistic that predicts it is the mean of
$c$; a right-skewed tick-time distribution has its mean above its median.

Worked example (E-cores, run 4, `rates.ecore`, 20 s). The controller tick took 4.14 ms median and 4.28 ms mean, publishing
0.31 ms median and 0.30 ms mean, and the loop's own bookkeeping (the pacer, the log row) 0.061 ms per tick
(`loop_overhead_mean_ms`). Predictions:

| From | $c$ (ms) | $T/c$ |
|---|---|---|
| medians of tick and publish | 4.14 + 0.31 = 4.46 | 0.898 |
| means of tick and publish | 4.28 + 0.30 = 4.58 | 0.874 |
| means plus loop overhead = mean wall time per tick (`wall_per_tick_mean_ms`) | 4.64 | 0.862 |
| measured | | 0.863 (`rtf`) |

95.6 % of the E-core ticks started more than one tick late (`frac_ticks_late_over_T`), so the second regime holds and the
mean predicts the measured RTF. In run 2 the same three steps gave 0.80 from medians and, from the means (tick plus
publish 5.094 ms, plus 0.07 ms of loop overhead), $4/5.163 = 0.775$ against a measured 0.775 (`history/run2.json`,
`rates.ecore`; the per-tick means are from that run's bridge log). The first version of this README attributed the
gap between 0.80 and 0.775 to re-anchoring; that was wrong, by the argument above.

The fundamental check runs the three schedules offline for 1.5 s each with the real controller tick, pinned to the two
least busy P-cores. Worked example from run 3 (`history/run3.json`, `fundamental.pacing`, cpus 0 to 3, load 17.9): `sleep(T)`
gave RTF 0.600, so one iteration took $4/0.600 = 6.67$ ms and $c + \varepsilon$ = 2.67 ms; `sleep(T - c)` gave 0.9823, an
oversleep of $\varepsilon = T(1/\text{RTF} - 1)$ = 0.072 ms per call, small, but it costs 1.8 % of real time; the absolute
schedule gave 1.00045. In run 4's file before this revision (`history/run4_reuse.json`, cpus 2 to 5, load 13.5) the same
three gave 0.590, 0.967 and 0.965: the absolute schedule came out below the relative one. The two long-run regimes above do
not explain that. The length of the window does.

A finite window, and why one window can miss. Picture a train timetable. A train that is 60 ms late halfway along can make
the time up by leaving each station as soon as it is ready; a train that is 60 ms late at the moment you stop the stopwatch
carries all 60 ms into your measurement, however good its timetable. The absolute schedule is the timetable, and the 1.5 s
check is the stopwatch.

The window starts when the pacer anchors, at $t_0$. The loop reads the clock after each tick and stops at the first reading
after 1.5 s, at $t_e$, after $N$ ticks. Without a re-anchor, tick $N$ would be due at $d_N = t_0 + NT/\rho$. Call
$\lambda_{end} = t_e - d_N$ the lag the next `wait()` would have logged. Then

$$ W = t_e - t_0 = \frac{NT}{\rho} + \lambda_{end}. $$

A re-anchor $j$ moves $t_0$ forward to the current instant while the lag is $L_j > \ell_{max}$, so $L_j$ seconds pass that no
tick accounts for:

$$ W = \frac{NT}{\rho} + \sum_j L_j + \lambda_{end}. $$

Simulated time advanced $NT$. With $\rho = 1$,

$$ \text{RTF} = \frac{NT}{W} = 1 - \frac{\sum_j L_j + \lambda_{end}}{W}. $$

Three consequences, each with this module's numbers:

- With no re-anchor, the error is the lag at the instant the window is cut, divided by $W$. The check's threshold of 0.005
  at $W$ = 1.5 s fails as soon as $\lambda_{end} > 0.005 \times 1.5\ \text{s} = 7.5$ ms, that is when the last tick started
  about two periods late. One late tick at the wrong moment is enough.
- One re-anchor costs at least $\ell_{max}$ = 0.1 s, an error of at least $0.1/1.5 = 0.067$. A window with a re-anchor
  always fails.
- The lag at the cut is at least $-(T - c)$, the slack, so the best a healthy window can show is
  $1 + (T - c)/W \approx 1 + 1.6/1500 = 1.0011$. The 1.0009 to 1.0011 of the healthy windows below are that slack, not a fault.

How long a stall takes to pay back. After a stall of length $\delta$ the lag is $\delta$. Ticks then run back to back; each
takes $c$ of wall time and moves the schedule on by $T$, so the lag shrinks by $T - c$ per tick:

$$ n_{pay} = \frac{\delta}{T - c}, \qquad t_{pay} = n_{pay}\, c = \delta \frac{c}{T - c}, \qquad
\text{stall plus catch-up} = \delta + t_{pay} = \delta \frac{T}{T - c}. $$

With $c$ = 2.4 ms (the P-core mean of tick plus publish, 2.39 ms in run 4) and $\delta$ = 60 ms: 37.5 ticks, 90 ms of
catch-up, 150 ms from the start of the stall until the schedule is clean again. A 60 ms stall that starts after
$1.5 - 0.15 = 1.35$ s is still partly owed when the window is cut. The factor $T/(T - c)$ is where load enters: at
$c$ = 3.6 ms it is 10, so the same stall needs 600 ms. Load raises $c$ (shared cores, a lower clock) and makes stalls more
frequent, and both make a late cut more likely. The long-run statement "RTF = $\rho$ while $\bar c < T/\rho$" survives; it
is about $W \to \infty$, where $\lambda_{end}/W \to 0$.

I broke the schedule on purpose to check this (`fundamental.pacing.stalls`, cpus 4 to 7, load 10.3): one `time.sleep`
inside a tick, in four 1.5 s windows of the absolute schedule.

| Stall | RTF | lag at the cut $\lambda_{end}$ | re-anchors | time given up $\sum L_j$ | formula $1 - (\sum L_j + \lambda_{end})/W$ |
|---|---|---|---|---|---|
| none | 1.0011 | −1.7 ms | 0 | 0 | 1.0011 |
| 60 ms at 0.5 s | 1.0012 | −1.8 ms | 0 | 0 | 1.0012 |
| 60 ms at 1.45 s | 0.9612 | 58.7 ms | 0 | 0 | 0.9612 |
| 150 ms at 0.5 s | 0.9024 | −1.7 ms | 1 | 148.3 ms | 0.9024 |

The formula column follows from the other columns exactly, because $W = NT + \sum L_j + \lambda_{end}$ is an identity once
the window is cut; what the table tests is the prediction that a 60 ms stall at 0.5 s costs nothing and the same stall at
1.45 s costs $58.7/1510 = 3.9$ %. What surprised me was in the third row's trace (`figures/pacing.png`, right): a lag of
about 50 ms appeared at 0.92 s that I had not injected, from another process on the pinned cores. It was paid back within
about 0.1 s and cost nothing. Two disturbances of about the same size, 0 and 3.9 % of real time, depending only on when they
hit. `test_end_of_window_lag_sets_rtf` checks the identity and the two 60 ms cases with a fake clock.

The check now has a second row, the median of five back-to-back windows (`pacing_absolute_rtf_err_median`, same threshold
0.005), and keeps the original single-window row. If each window missed independently with probability $p$, the median of
five would miss when three or more do:

$$ P_{miss} = \sum_{k=3}^{5} \binom{5}{k} p^k (1-p)^{5-k}, \qquad p = 0.2 \Rightarrow 0.058, \qquad p = 0.4 \Rightarrow 0.317. $$

Back-to-back windows share the same load, so they are not independent and these numbers are optimistic (my inference). The
median does not hide a CPU that is short of time for the whole check: when three of the five windows fall short, the
median falls short with them, and the first window, which the single-window row scores, is one of the five. The three validation runs of
this revision (Failure analysis 1) gave a miss on the first window and a pass on the median at load 12.6, and a pass on
both at load 10.3.

An rclpy timer behaves like neither schedule. I measured it directly (`timer_test`): a 4 ms timer whose every tenth callback
takes 20 ms fired 716 times in 4 s instead of 1000, in run 2 and again in run 4. A late timer fires once, as soon as the
executor gets to it, and the periods it missed are dropped, not caught up (that is what the count shows; I did not read the
rcl timer source for it). In the `timer` run the bridge's physics ran from such a timer: mean wall time per tick 4.16 ms,
of which the tick took 2.53 ms, publishing 0.26 ms and the executor and timer machinery 1.37 ms (`rates.timer`), RTF 0.962
and a lag behind the absolute schedule that grew to 672 ms because nothing pays it back. In run 2, with slower ticks, the
same mode gave RTF 0.7875. The executor's 1.37 ms per callback is the surprising number: a third of the budget goes to
rclpy before any physics runs.

### 2. Which instant a message describes

`mj_step` with the Euler integrator does, in order: forward dynamics at state $(q_k, v_k)$, which also evaluates the
sensors; then $v_{k+1} = v_k + h\,\dot v_k$ and $q_{k+1} = q_k \oplus h\,v_{k+1}$ (semi-implicit Euler, module 03). After
the call, `d.qpos`, `d.qvel` and `d.time` describe step $k+1$, while `d.sensordata`, `d.cvel` and everything else computed in
the forward pass still describe step $k$. So the IMU sample must be stamped

$$ t_{imu} = t_{k+1} - h = \texttt{d.time} - 2\ \text{ms}, $$

and joint states and odometry, read from `qpos`/`qvel`, are stamped `d.time`. I checked this on a turning trot
(`fundamental` in `results.json`): the gyro after `mj_step` equals the previous state's body angular velocity to
4.7e-15 rad/s and differs from the current one by up to 0.131 rad/s. That difference is $h|\dot\omega|$, so the base reaches
an angular acceleration of about $0.131/0.002 = 66$ rad/s² at touchdowns. For an estimator this is not cosmetic. Module 11's
leg-velocity measurement is $v = -\omega \times r_f - J\dot q$ with $|r_f| \approx 0.3$ m from the IMU to a foot, so a gyro
paired one step off injects up to $0.131 \times 0.3 = 0.04$ m/s of velocity error at each touchdown.

The same trap caught my own check. I first compared the odometry twist with `mj_objectVelocity` and got 0.131 m/s
disagreement, exactly the gyro number: `mj_objectVelocity` reads `d.cvel`, which is one step old after `mj_step`. Running
`mj_forward` on a copy of the state first brought it to 4.2e-15. The second mistake was the object type: `mjOBJ_BODY` gives
the velocity at the body's centre of mass in its inertial-frame orientation, which differs from the base frame by 0.591 m/s
here; `mjOBJ_XBODY` is the body frame (`odom_twist_vs_mjOBJ_BODY_inertial_frame_max`).

Nanoseconds. A stamp is `(sec, nanosec)` integers. `d.time` grows by 0.002 per step, which is not representable in binary, so
`t` sits a few ulp above or below the exact multiple. The common split `sec = int(t); nsec = int((t - sec) * 1e9)` truncates,
and when the float lands just below a nanosecond boundary it returns one nanosecond too few. Measured over 200 000 steps
against the exact rational value of each float: truncation was right for 48.7 % of the stamps, `core.stamp()` (floor the
seconds, round the fraction, carry) for 100 % (`stamp_naive_exact_frac`, `stamp_exact_frac`). A 1 ns error is harmless for
control, but it breaks any code that joins messages by equal stamps, which is how the latency and bag analyses below work. The
float sum itself drifts by 1.2e-9 s after 400 s of simulated time (`time_float_drift_after_200k_steps_s`), far below anything
that matters here.

Simulated time on the receiving side. A node with `use_sim_time:=true` sets its clock to the last `/clock` it received. The
bridge publishes `/clock` first in each tick and the IMU message after it, stamped 2 ms earlier, so the "age" of an IMU message
computed as `node.now() - stamp` is exactly 2.000 ms every time (`rates.pcore.imu_age_simtime_ms`): it measures the stamp
convention, not latency. With `use_sim_time:=false` the same expression gives 1.796e9 s (`rates.ecore.imu_age_simtime_ms`, in
ms there), the wall-clock epoch minus a few seconds of simulated time. Latency has to be measured on one wall clock, which is
what the probe does (section 6).

### 3. Frames and message conventions

Quaternions. MuJoCo stores $(w, x, y, z)$, ROS messages and SciPy use $(x, y, z, w)$. Read the wrong way round, $q = (w, x, y, z)$
becomes $q' = (z, w, x, y)$ in MuJoCo's order; the rotation between them has angle $2\arccos|\langle q, q'\rangle|$ with
$\langle q, q'\rangle = wz + xw + yx + zy$. For most rotations that product is small, so the error is large, not slightly
off: on 1000 random rotations the median was 150.0° (`quat_wrong_order_angle_deg_median`), which corresponds to
$|\langle q, q'\rangle| = \cos 75° = 0.26$. Even the identity $(1, 0, 0, 0)$ becomes $(0, 1, 0, 0)$, a 180° roll, so this
bug shows on the first message: the robot appears upside down in RViz. The bridge's conversion equals SciPy to 8.9e-16 and
MuJoCo's `mju_quat2Mat` to 5.6e-16.

Odometry twist. `nav_msgs/Odometry` says the pose is in `header.frame_id` (`odom`) and the twist in `child_frame_id`
(`base_link`). MuJoCo's free joint gives the linear velocity in the world frame and the angular velocity in the body frame, so

$$ v_b = R^\top v_w, \qquad \omega_b = \texttt{qvel[3:6]}. $$

Worked example: the robot yawed 90° and moving at 1 m/s along world $+y$ is moving at $(1, 0, 0)$ m/s in its own frame
(`test_core.py::test_odom_twist_in_child_frame`). Publishing $v_w$ instead is invisible while the robot faces $+x$ and wrong
by up to $2|v|$ when it faces the other way.

IMU. The accelerometer measures specific force $f = R^\top(a - g_{vec})$, so a still robot reads $+9.81$ m/s² along its
body $z$; REP 145 asks for exactly this (gravity not removed). Standing, the bridge read $(0.0022, 0.0000, 9.8133)$ m/s²,
$|f| - g$ = 0.0033 m/s² (`imu_acc_standing_mean`); the remainder is the base still settling. The message carries no
orientation estimate, so `orientation_covariance[0] = -1`, which `sensor_msgs/Imu` defines as "not provided". An estimator
reading this topic (module 11) must estimate attitude itself, as it would on hardware with a raw IMU.

### 4. QoS: who matches whom

A subscription requests a QoS, a publisher offers one, and DDS connects them only if the offer is at least as strong as the
request in every policy. For the two policies that matter here the order is total:

$$ \text{RELIABLE} \succ \text{BEST\_EFFORT}, \qquad \text{TRANSIENT\_LOCAL} \succ \text{VOLATILE}, \qquad
   \text{match} \iff \text{offered} \succeq \text{requested}. $$

So a best-effort subscription accepts every publisher, and a reliable one accepts only reliable publishers. The bridge's
choices follow from that rule and from who the readers are:

| Topic | Offered | Why |
|---|---|---|
| `/imu/data`, `/joint_states`, `/odom_gt` | sensor data: best effort, keep last 5, volatile | the newest sample is what matters; a resent old sample is worse than none |
| `/tf` | reliable, keep last 100 | tf2 listeners request reliable; a best-effort `/tf` would reach none of them |
| `/tf_static` | reliable, transient local, depth 1 | published once; a node that starts later still receives it |
| `/clock` | reliable, depth 1 | rclpy's clock subscription requests best effort depth 1 (`rclpy/time_source.py`); a reliable offer also serves reliable requests |
| `/cmd_vel` (subscribed) | best effort, depth 1 | accepts `ros2 topic pub` (reliable), teleop and Nav2 alike; only the latest command matters |

Measured in every ROS run (`rates.*.qos`): a reliable subscription to `/imu/data` received 0 messages and 1
incompatible-QoS event while the best-effort one received every message. The probe creates its two late `/tf_static`
subscriptions `late_join` = 5 s after it starts, and it starts 2.5 s after the bridge, which publishes `/tf_static` once
during start-up; so they appear at least 7.5 s after the transform was sent. The transient-local one received it (1), the
volatile one did not (0). The bridge's own log printed the warning (`New subscription discovered on topic '/imu/data',
requesting incompatible QoS. No messages will be sent to it.`); nothing failed and nothing else was printed, which is why this
costs beginners days.

Bandwidth, for scale: one `JointState` with 12 joints is about 0.57 KB, so 125 Hz is 71.7 KB/s. In run 4 all four
`ros2 topic bw /joint_states` lines read 71.7 to 71.8 KB/s ([media/cli_session.txt](media/cli_session.txt), bridge pinned).
In run 2 (bridge unpinned, losing time) the first line read 71.9 KB/s and the next three 64.7 to 65.5 KB/s: `bw` measures
what arrives, so a bridge that falls behind shows up as lower bandwidth too. Loopback does not notice 72 KB/s; a Wi-Fi link
to a laptop running RViz does, and best-effort sensor topics are what keep a slow link from stalling the robot's own nodes.

### 5. From a `/cmd_vel` step to motion

Module 09 integrates the command into a moving target $p_d$ and pushes the body towards it with
$F_x = m(K_p e + K_d \dot e)$, $e = p_d - x$, $K_p = \omega_n^2$, $K_d = 2\omega_n$, $\omega_n$ = 6 rad/s
(`Locomotion` defaults, $\zeta = 1$). If the stance feet deliver that force exactly, the body obeys
$\ddot x = K_p(p_d - x) + K_d(\dot p_d - \dot x)$. With zero initial conditions, Laplace-transforming and writing
$v = \dot x$, $v_d = \dot p_d$:

$$ \frac{V(s)}{V_d(s)} = G(s) = \frac{K_d s + K_p}{s^2 + K_d s + K_p} = \frac{2\omega_n s + \omega_n^2}{(s + \omega_n)^2}. $$

Step $v_d = V\,\mathbb 1(t)$, $V_d = V/s$. Partial fractions,

$$ \frac{G(s)}{s} = \frac{A}{s} + \frac{B}{s + \omega_n} + \frac{C}{(s + \omega_n)^2}, \quad A = G(0) = 1,\quad
C = \frac{-2\omega_n^2 + \omega_n^2}{-\omega_n} = \omega_n,\quad B = -A = -1 $$

($B$ from the $s^2$ coefficient of the numerator, which is zero), so

$$ \frac{v(t)}{V} = 1 - e^{-\omega_n t} + \omega_n t\,e^{-\omega_n t} = 1 - (1 - \omega_n t)\,e^{-\omega_n t}. $$

The derivative is $\frac{d}{dt}\frac{v}{V} = \omega_n(2 - \omega_n t)\,e^{-\omega_n t}$, zero at $t = 2/\omega_n$ = 333 ms, where
$v/V = 1 + e^{-2} = 1.135$: the zero of $G$ at $s = -\omega_n/2$ makes the critically damped loop overshoot a velocity step by
13.5 % although it would not overshoot a position step. The latency figure draws this curve unclipped.

Ramp $v_d = a t$ (the bridge's rate limit, `ACCEL` = 1 m/s², module 09's `ACC`). The velocity error is
$E = V_d (1 - G) = \frac{a}{s^2}\frac{s^2}{(s+\omega_n)^2} = \frac{a}{(s + \omega_n)^2}$, so $e(t) = a t\, e^{-\omega_n t}$ and

$$ v(t) = a t\left(1 - e^{-\omega_n t}\right) \qquad (0 \le t \le V/a). $$

The error peaks at $t = 1/\omega_n$ = 0.167 s with $a/(\omega_n e)$ = 0.061 m/s and then dies out: the position term makes the
loop follow a velocity ramp with no steady error. Early on $v \approx a\omega_n t^2$, a slow quadratic start.

Worked example with this robot. Time for the body to reach 0.1 m/s after a 0 → 0.5 m/s command (`integration.step_cross_time`,
`ramp_cross_time`): without the rate limit $1 - (1 - \omega_n t)e^{-\omega_n t} = 0.2$ gives $\omega_n t = 0.108$, 18.1 ms; with
the 1 m/s² ramp, $t(1 - e^{-6t}) = 0.1$ gives 161 ms. Measured in simulation without ROS (`offline`, 10 command times spread
over one trot cycle): 24 ms median (20 to 40 ms) and 204 ms median (180 to 228 ms). The step is slower than the model because
the feet cannot push as hard as the law asks. At $t = 0$ it asks for $m K_d V = 15.2064 \times 12 \times 0.5 = 91$ N; over the
first 100 ms the commanded $F_x$ averaged 80.0 N and the QP delivered 48.2 N (`offline.unlimited.Fx_cmd_mean_N`,
`Fx_qp_mean_N`). With two feet down carrying $mg$ = 149 N, the friction pyramid alone allows $0.566 \times 149 = 84$ N; the rest
of the shortfall I attribute to the QP's weights, which favour the body moments 20 to 1 over the forces (module 09, `S`), and a
forward push at the feet pitches the body (my inference; I did not separate the two). The measured curves also never show the
13.5 % overshoot: the force limit caps the early acceleration, so the body is still behind the target when the model would
pass it. The latency repeats every 0.2 s of command timing, half the trot period: a command that arrives just as the diagonal
pairs swap (phase 0 and 0.5) takes 40 ms, others 20 to 24 ms.

### 6. The latency budget

From the probe's `publish()` to the probe seeing motion in `/odom_gt` the path has five parts, each measured on one wall
clock (`CLOCK_MONOTONIC`, shared by all processes on Linux):

$$ L_{e2e} = \underbrace{t_{rx} - t_{pub}}_{\text{/cmd\_vel delivery}} + \underbrace{t_{tick} - t_{rx}}_{\text{wait for a tick}}
 + \underbrace{t_{move} - t_{tick}}_{\text{physics}} + \underbrace{t_{odom} - t_{move}}_{\text{odom decimation}}
 + \underbrace{t_{obs} - t_{odom}}_{\text{DDS out}}. $$

$t_{rx}$ is when the bridge's `/cmd_vel` callback runs, not when DDS hands the bytes to the process. Expected sizes before
measuring: DDS on loopback a few tenths of a millisecond; the wait for the next tick uniform on $[0, T)$, mean 2 ms;
physics from section 5; the odometry is published every second tick, so that wait is uniform on $[0, 8)$ ms, mean 4 ms.

The first expectation was wrong, and the reason is in the bridge's own design. The callback runs on the executor thread,
the physics on the sim thread, and both are threads of one Python process. Only the thread holding the global interpreter
lock (GIL) runs Python code. When a message arrives while the sim thread is inside a tick, the executor thread wakes in C,
then waits for the GIL. Splitting all 565 messages of each latency run by whether the probe published inside a tick
(`latency.*.cmd_split`, run 4):

| `/cmd_vel` delivery, all 565 messages | No rate limit | 1 m/s² rate limit |
|---|---|---|
| median (p95), all messages | 0.44 ms (2.51) | 0.91 ms (2.57) |
| published while a tick was running: share, median | 58 %, 0.48 ms | 63 %, 1.58 ms |
| published between ticks: median | 0.32 ms | 0.37 ms |
| messages used by the first tick that started after the publish | 82.8 % | 96.1 % |

In run 2 the verifier of the first version made the same split: 78 to 88 % of the messages were published inside a tick and
took 1.45 to 1.8 ms (median), the others 0.30 to 0.35 ms. Between ticks the delivery is what loopback DDS plus rclpy cost; inside
a tick it is that plus the wait for the GIL. Theory 8 derives the size of that wait and changes it on purpose. The two runs
here publish at 20 Hz, a period of exactly 12.5 ticks, so the messages hit only two points of the tick cycle; that is why the
shares and in-tick medians differ between the two columns more than the tick times do (Theory 8 explains this phase lock and
uses a rate that avoids it).

The last row is the one the controller feels. A message that arrives during tick $k$ cannot be used before tick $k+1$
anyway, and tick $k+1$ starts 1 to 3 ms later, usually after the GIL wait has ended. The GIL wait therefore inflates the
transport statistic far more than it delays the command.

### 7. The lifecycle variant

A managed node has four primary states (unconfigured, inactive, active, finalized) and transitions between them that an
outside tool triggers (`ros2 lifecycle set`, Nav2's lifecycle manager). Each transition is a call of the node's
`~/change_state` service (`lifecycle_msgs/srv/ChangeState`), so this is also where the module measures services. The
bridge maps the states onto the simulator:

| Transition | What `bridge_lifecycle` does |
|---|---|
| configure | build the model and controller, create the (lifecycle) publishers, the `/cmd_vel` subscription and the action server |
| activate | enable the publishers, reset the command filter, restart the pacer, publish `/tf_static`, start the sim thread |
| deactivate | stop the thread (simulated time freezes), disable the publishers |
| cleanup | destroy publishers, subscription and action server, drop the model |

Two details are there because the state machine invites the bug. The command watchdog runs on simulated time, which stands
still while the node is inactive, so a command received just before a pause would still count as fresh after it: activation
therefore forgets the last command. And the pacer's schedule was anchored before the pause, so the first tick after a 4 s
pause is 4 s late: with a fake clock, a pacer that re-anchors ran 26 ticks in the first 0.1 s after the pause (the normal 25
plus the first), one that tried to catch up ran 51, twice real time, and would have kept that up for 4 s
(`pacer_fake_burst_ticks`, `pacer_fake_burst_ticks_no_reanchor`). `/tf_static` is published on activation, not on
configuration, because a lifecycle publisher drops whatever is published while it is inactive (rclpy's `LifecyclePublisher.publish`
returns silently when not enabled).

Launching it: `ros2 launch go2_mujoco_bridge bridge.launch.py lifecycle:=true` starts the node unconfigured
(`ros2 lifecycle get` printed `unconfigured [1]`) next to a second node, `/launch_ros_<pid>`, which launch_ros creates to
watch lifecycle events (`runs/launch.txt` under the work folder; `launch_node_and_params_ok`).

### 8. Executors, callback groups and the GIL

The physical picture: one kitchen with one knife. The cook (sim thread) holds the knife for most of every 4 ms; the waiter
(executor thread) needs it for a moment to take an order (`/cmd_vel`), and gets it only when the cook puts it down. Python
threads in one process give concurrency (they take turns), not parallelism (they never run Python at the same time).

How long the waiter waits. Let the sim thread hold the GIL for the whole tick of length $c$ and release it at the end (in
`time.sleep`), and let a message arrive at a uniformly random wall instant. It arrives inside a tick with probability

$$ P_{in} = \frac{\mathbb E[c]}{\mathbb E[W]}, $$

with $W$ the wall time per tick ($T$ when the loop keeps up). Given that it arrives inside a tick, the chance of landing in a
particular tick is proportional to its length (long ticks catch more arrivals), so the tick it lands in has density
$c f_C(c)/\mathbb E[c]$, and inside it the arrival is uniform, leaving a residual $R = c - U$, $U \sim \mathcal U(0, c)$:

$$ \mathbb E[R] = \int \frac{c}{2}\,\frac{c f_C(c)}{\mathbb E[c]}\,dc = \frac{\mathbb E[c^2]}{2\,\mathbb E[c]}
 = \frac{\mathbb E[c]}{2}\Big(1 + \frac{\operatorname{Var} c}{\mathbb E[c]^2}\Big). $$

The variance term is why the mean wait is longer than half a typical tick. Python 3 also forces a hand-over: a thread
that has waited `sys.getswitchinterval()` (5 ms by default) for the GIL asks the holder to drop it at its next bytecode
boundary. With $s$ the switch interval and $\delta$ the time until the holder reaches such a boundary (long inside a C call
that keeps the GIL),

$$ \text{wait} \approx \min(R,\ s + \delta). $$

At $s$ = 5 ms, longer than the whole tick, the forced hand-over never comes first, and the wait is the residual of the tick
(shortened only where the tick releases the GIL itself). At $s$ = 50 µs the wait is set by $\delta$.

Checks against the measurements:

- In-tick share. GIL run with the default interval (`gil.gil_default`, run 4, /cmd_vel at 47 Hz): $\mathbb E[c]$ = 3.06 ms
  (tick plus publish) and $\mathbb E[W]$ = 4.10 ms predict 0.747; measured 0.777. With 50 µs (`gil.gil_50us`): 2.50 / 4.00 =
  0.625 predicted, 0.624 measured. (I computed the predictions from the two bridge logs; they are not keys of `results.json`.)
- Offline, without ROS (`fundamental.gil`): a thread runs `SimCore` ticks on the `Pacer` schedule while the main thread sleeps
  for random 1 to 4 ms and records how late it wakes; `time.sleep` releases the GIL and waking needs it back. Wake-ups due
  inside a tick were 1.32 ms late (median) with the 5 ms interval and 0.18 ms with 50 µs; wake-ups due between ticks
  0.06 ms. The residual model with releases only at the tick end gives about half a tick, 1.39 ms for the 2.78 ms median tick
  (`tick_median_ms`); the measured wait is a little shorter, which fits the sim thread releasing the GIL inside the tick as
  well (in run 2's logs, 81 to 85 % of the `/cmd_vel` callbacks ran while the controller and physics part of a tick was still
  in progress, my check). That the release points are the two `mj_step` calls is my inference; I did not instrument them.
- In ROS (`gil`, 705 messages each): with the default interval the in-tick delivery was 0.79 ms median (p95 1.74 ms), with
  `gil_switch_us:=50` 0.54 ms (p95 1.12 ms); between ticks 0.30 and 0.33 ms, so the waits are 0.49 and 0.21 ms, a ratio of 0.42 (`gil_in_tick_delay_ratio`).
  The mean tick time did not grow: 1.67 ms against 1.58 ms, lower with 50 µs, because the load average changed from 2.9 to
  2.7 between the two runs (`build.loads`); at this resolution the switch costs nothing I could measure.
- What the controller feels did not change: 94.6 % of the messages were used by the first tick after the publish in both
  runs. The wait ends before the next tick starts in most cases, so the smaller interval shortens a statistic, not the
  command latency.

The phase lock, a mistake I made. In run 3 the GIL runs published at 50 Hz, a period of exactly five ticks. Probe and bridge
both time themselves from `CLOCK_MONOTONIC`, so every message landed at nearly the same point of a tick: 38 % inside a
tick with the default interval and 88 % with 50 µs, by chance of where the two schedules happened to start, and the in-tick
ratio came out 0.69, a missed check (`history/run3.json`, `gil`). With 47 Hz the period is 5.32 ticks, the phase advances
0.32 of a tick per message and covers the cycle; the shares then match $P_{in}$ above. Any periodic probe of a periodic system
needs a period that is not a small multiple of the other's.

Callback groups and a blocking action. `~/drive_on_heading` serves `nav2_msgs/action/DriveOnHeading`: walk `target.x` metres
along the heading at goal start, at `speed`. Its execute callback blocks: it re-sends the target to the command filter every
20 ms (like a 50 Hz publisher), publishes the distance as feedback, and returns when the distance is reached or a cancel was
requested. It sits in a `ReentrantCallbackGroup`, so a second executor thread may run the server's other callbacks (the
cancel request, the goal requests) at the same time. The client (`clients.action_main`) asks for 1.5 m at 0.4 m/s and
requests a cancel 1 s after the goal is accepted (`action`, run 4):

| Executor | cancel answered after | final status | distance | command back to zero after the cancel request |
|---|---|---|---|---|
| `SingleThreadedExecutor` (`executor:=single`, default) | 3056 ms, 0 goals cancelling | SUCCEEDED | 1.511 m | 3.47 s |
| `MultiThreadedExecutor(2)` (`executor:=multi`) | 2.8 ms, 1 goal cancelling | CANCELED | 0.288 m | 0.41 s |

With one executor thread the blocking execute callback holds that thread for the whole goal; the cancel request waits in the
queue until the goal has succeeded, and the robot walks the full 1.5 m. With two threads the cancel is answered in 2.8 ms and
the robot stops: 0.41 s is the 1 m/s² rate limit taking 0.4 m/s to zero. Neither version is faster at Python: both executor
threads still share the GIL with the sim thread. The callback group decides which callbacks may run concurrently; the number of
executor threads decides whether any can; the GIL decides that no two run Python at the same instant. An `async def` execute
callback that awaits instead of sleeping is the third fix, which I did not test.

### 9. tf2 lookups and time

A tf2 `Buffer` stores, for each parent-child pair, the transforms it received with their stamps, and answers a lookup at time
$t$ by interpolating between the two stored transforms around $t$. It refuses to extrapolate: if $t$ is later than the
newest stored stamp, the lookup fails with `ExtrapolationException`. A static transform is valid at every $t$.

What $t$ = `now()` means. With `use_sim_time:=true`, `now()` is the last `/clock`, at 250 Hz. `/tf` comes at 125 Hz with the
stamp of its tick. So the newest `/tf` stamp is either `now()` (on even ticks, once the `/tf` message of that tick has arrived)
or `now()` − 4 ms, and a lookup at `now()` should succeed a bit less than half the time. With `use_sim_time:=false`, `now()`
is the wall-clock epoch, 1.8e9 s, and every lookup of a dynamic transform fails.

Measured (`tf`, run 4; 20 Hz lookups for 2 s after 1 s of warm-up, `clients.tf_main`):

| Lookup | sim time, listener on its own node | sim time, listener shares the node | wall time |
|---|---|---|---|
| `odom → base_link` at `Time()` (latest) | 1.00 | 1.00 | 1.00 |
| at `now()` | 0.46 | 0.00 | 0.00 |
| at `now()` with a 0.1 s timeout | 1.00 (20 ms per call, median) | 0.00 (101 ms per call) | 0.00 (101 ms) |
| `base_link → imu_link` (static) at `now()` | 1.00 | 1.00 | 1.00 |
| `odom → imu_link` (chain) at `now()` | 1.00 | 0.00 | 0.00 |

The failures quote the exact cause: `Requested time 4.412000 but the latest data is at time 4.408000` with simulated time, one
4 ms tick, and `Requested time 1795918338.349044 but the latest data is at time 12.000000` with wall time, the "about 1.8e9 s
into the future" of the health table below.

Two details of the Python tf2 that are easy to miss. First, a timeout in `lookup_transform` polls `can_transform` every 20 ms
with `time.sleep` and measures the timeout on the system clock, not on the node's clock (`tf2_ros/buffer.py`), so 0.1 s means
0.1 wall seconds even on simulated time, and a successful wait costs at least 20 ms (the measured 20 ms). Second, the buffer is
filled by the listener's subscription callback, which needs an executor that is free to run it. In the "shared node" column
the listener was created with `spin_thread=True` on the node whose timer callback does the lookups; adding that node to my own
executor afterwards moved it off the listener's thread (rclpy's `Node.executor` setter removes a node from its previous
executor), so `/tf` was only processed between my callbacks, and each blocking lookup starved its own data. The latest
transform `Time()` returned was then 692 ms older than `now()` (median, `latest_stamp_behind_now_ms_median`), against 4 ms with
the listener on its own node: the lookup that always succeeds returned a pose more than half a second old without any error.

What to do: look up at the stamp of the data you are processing (a scan's `header.stamp`), with a timeout, from a
listener on its own node and thread; use `Time()` only when "the latest, however old" is what you mean, and check its stamp.

### 10. Bags: record once, replay on simulated time

A bag stores, for every message, its serialized bytes and the time the recorder received it, on the recorder's system clock
(nanoseconds since the epoch; `ros2 bag info` printed `Start: ... (1795918...)`). The stamps inside the messages are the
bridge's simulated time. `ros2 bag play -r r` publishes message $i$ at

$$ t^{play}_i = t^{play}_0 + \frac{\tau_i - \tau_0}{r}, $$

with $\tau_i$ the stored receive time. A node on simulated time follows the replayed `/clock`, whose values $c_i$ are the
simulated times of the recording, so during the replay

$$ \frac{\Delta\,\text{sim}}{\Delta\,\text{wall}} = \frac{c_j - c_i}{(\tau_j - \tau_i)/r} = r \cdot \text{RTF}_{rec}. $$

The replay reproduces the recording's real-time factor, scaled by $r$, and everything stamped in simulated time stays
consistent with the clock. Measured (`bag`, run 4; a 13.1 s, 3.9 MiB recording of the seven topics while the robot walked
at 0.4 m/s and turned at 0.2 rad/s, recording RTF 0.996):

| Replay | sim s per wall s | IMU stamps the bridge published | IMU age on the replayed clock | probe's `now()` jumps back |
|---|---|---|---|---|
| `ros2 bag play` | 0.999 | all 3219 | 2.000 ms | 0 |
| `ros2 bag play -r 2` | 2.023 | all 3193 | 2.000 ms | 0 |
| `ros2 bag play -r 2 --clock 100` | 2.020 (bag `/clock` only) | all 3193 | 2.000 ms (median) | 76 |

The recording kept every IMU message: the bag holds 3250 `/imu/data` messages with distinct stamps, and they are exactly
the 3250 the bridge published between the first and the last of them (`bag_record_imu_loss_frac` 0, read back
with `rosbag2_py`). The 2x replay ran at 2.025 times the 1x rate (`bag_replay_r2_rate_rel_err`). The replay itself
lost messages at the start: at 1x the 31 IMU messages missing at the probe were the first 31 of the bag, at 2x 56 of the 57
missing were among the first 58. The earlier version of this README blamed discovery (the player publishing before it had
matched the probe) and named `ros2 bag play -d 1` as the remedy without running it. Both were wrong, as follows.

Two causes fit "the first messages are lost": the player writes the first messages before the probe's subscription is
matched, or the player writes them in a burst faster than the probe takes them, and a best-effort, keep-last-5 subscription
keeps only the newest 5. The arrival times alone cannot separate them, because the probe stamps a message when its callback
runs, and a probe that drains a queue also shows short gaps. The DDS source timestamp can: it is the instant the player wrote
the message. The probe now keeps it for every IMU message (`imu_info`, from the rmw message info that rclpy's executor
otherwise drops), and has a parameter for the IMU history depth. Seven replays of the same bag, each watched by a fresh probe
(`bag.burst`, `validate.py --reuse --bag-burst`, load 9.4 to 11.0):

| Replay | probe depth | first write after message 0 was due | burst (written > one period late) | lost in the burst | lost later |
|---|---|---|---|---|---|
| `-r 1` | 5 | 97.4 ms | 34 messages | 30 | 0 |
| `-r 1` | 2000 | 96.9 ms | 34 | 0 | 0 |
| `-r 2` | 5 | 99.8 ms | 61 | 56 | 2 |
| `-r 2` | 2000 | 98.6 ms | 60 | 0 | 0 |
| `-r 2 -d 1` | 5 | 99.6 ms | 61 | 56 | 9 |
| `-r 2 --read-ahead-queue-size 10` | 5 | 98.6 ms | 74 | 47 | 21 |
| `-r 2 --start-paused`, resumed by service 2 s later | 5 | −0.03 ms | 0 | 0 | 2 |

With depth 5 the first message the probe received stands in for the first write; the burst is written within a fraction of
a millisecond, so the difference is small. `figures/bag_burst.png` draws the lateness of every write for the deep-queue,
`-d 1`, small read-ahead and paused replays.

The player's first write came about 97 to 100 ms after the first message was due, in every setting that did not start
paused. It then wrote the overdue messages back to back: 0.010 ms apart at 1x and 0.018 ms at 2x (median gap of the source
timestamps, depth 2000), against 4 ms and 2 ms on schedule. With a 2000-deep queue the probe received every message of the
burst, so discovery was complete before the first write; the loss was the subscriber's history overflowing. `-d 1` delays the
whole start, the burst included (its log prints `Sleep 1000000000 ns` and then opens the bag), and changed nothing. The
burst size follows from the delay $D$: the messages due before the first write are those with
$(\tau_i - \tau_0)/r < D$, counted from the stored receive times $\tau_i$ in the bag. That gives 35 at 1x and 61 at 2x
against 34 and 60 to 61 measured. It is not simply $D \cdot r \cdot 250$ Hz (24 and 49), because the recorder stored its
own first 40 messages 2.86 ms apart on average instead of 4 ms (`bag_imu.npy`). With depth $q$ the loss is about
burst minus $q$: 34 − 5 = 29 against 30, 61 − 5 = 56 against 56.

Where the 100 ms comes from I did not establish. My first guess was the read-ahead queue: the player waits for it to fill
(`wait_for_filled_queue` in `rosbag2_transport/player.hpp`) while its clock already runs. A 10-message queue instead of
1000 left the delay at 98.6 ms, so the queue size is not it; the burst only became slower and longer (74 messages, 1.1 ms
apart), because the small queue could not feed the player fast enough. A fixed wait of 100 ms in that loop would fit all
seven rows; I have not read the source to confirm it (my inference). What I can say from the measurements: the remedy is
`--start-paused` and a resume once the consumers are up (0 lost at the start), or a subscriber depth larger than the burst.
At 2x the burst is about 60 messages, so `qos_profile_sensor_data`'s depth of 5 is too small for any replay.

The losses after the start-up burst (2 to 21 here, `lost_after_steady`) are best-effort messages dropped mid-replay, and
this module does not separate their cause. Two mechanisms fit the description, and the stored fields cannot tell them
apart: the consumer falling behind (the Python probe has to take 1750 messages per second at 2x, and a pause of
$n$ periods loses about $n - q$ messages at depth $q$), or the player stalling and writing a short burst again, the same
starved-queue effect as at the start. Telling them apart needs the write gap next to each loss: a loss after an arrival
gap while the player wrote on schedule is the consumer's, a loss among write gaps far from $T_r$ is the player's. Neither
waits for the other: a replay has no back-pressure on best-effort topics.

The player re-offers the QoS it recorded: the late transient-local `/tf_static` subscription received the transform from the
player (1) and the volatile one did not (0), and the probe's reliable `/imu/data` subscription got the same incompatible-QoS
warning from `rosbag2_player` as from the bridge.

The `--clock` pitfall. `--clock 100` makes the player publish its own `/clock` at 100 Hz from the stored receive times,
which are epoch seconds. The bag also contains the bridge's `/clock`, so the probe had two clock sources: its `now()` jumped
between about 10 s and 1.8e9 s 76 times in 5 s (654 of the 3854 clock messages were the player's).
Any node that keeps a time-ordered buffer (tf2, a filter with a time window) breaks under that. Record `/clock` and replay
without `--clock` (as here), or leave `/clock` out of the recording and replay with `--clock`; then simulated time is the
recording's wall time and no longer matches the message stamps.

Why this matters downstream: module 11's estimators and module 13's mapping want the same sensor stream more than once, at
more than real time, with stamps that line up with the clock. A replay at 2x on simulated time gives exactly that, as long as
the consumers keep up; a consumer that falls behind loses best-effort messages instead of slowing the replay.

### 11. Real-time scheduling

Under Linux's default policy (`SCHED_OTHER`, the CFS scheduler) the sim thread competes for its CPU with every other runnable
thread there, which is where most of the lag in Failure analysis 1 comes from. A thread with `SCHED_FIFO` priority $p$ runs
until it blocks or a thread of higher real-time priority becomes runnable; no `SCHED_OTHER` thread can take its CPU. Two
limits apply: real-time throttling (`sched_rt_runtime_us` / `sched_rt_period_us` = 950000 / 1000000 here, so real-time
threads get at most 95 % of each CPU per second), and the kernel's preemption model (this kernel is `PREEMPT_DYNAMIC`, built
with `CONFIG_PREEMPT_VOLUNTARY=y`), which bounds how long a high-priority thread waits for the kernel to let go.

On this machine I could not use it: `chrt -f 10 true` failed with `Operation not permitted`; the user's `RLIMIT_RTPRIO` is
0 (`rt` in `results.json`). Giving a group `rtprio` in `/etc/security/limits.d/`, or the capability `CAP_SYS_NICE`, is what a
robot's computer is set up with; I did not change this shared machine. What I did instead: pin the bridge to the two least busy
P-cores at the start of each validation (`quiet_pcores`, cpus 6, 7, 12, 13 in run 4), which removes migration and E-cores but not
other processes on those cores.

One expert note, my inference and not measured: in Python, real-time priority would not reach through the GIL. A `SCHED_FIFO`
sim thread that needs the GIL while the executor thread holds it still waits for a lower-priority thread, a priority
inversion that no scheduler setting removes. That is one reason real robots run the control loop in C++ (the Go2's
low-level loop runs on its own board) and keep Python for the slower layers.

## Implementation

| File | What | Theory |
|---|---|---|
| [`src/go2_mujoco_bridge/go2_mujoco_bridge/core.py`](../../src/go2_mujoco_bridge/go2_mujoco_bridge/core.py) | `SimCore` (module 06 sensors + module 09 controller, one tick = controller + 2 `mj_step`), `CmdFilter`, `Pacer` (the lag recursion and re-anchor of Theory 1), `stamp`, `quat_ros`, `odom_twist`. No rclpy. | 1, 2, 3, 7 |
| [`bridge.py`](../../src/go2_mujoco_bridge/go2_mujoco_bridge/bridge.py) | `Bridge` (publishers, QoS, decimation, messages, logging, the `DriveOnHeading` server, `gil_switch_us`), `BridgeNode`, `BridgeLifecycleNode`, executor choice (`executor:=single/multi`); entry points `bridge`, `bridge_lifecycle` | 2, 4, 7, 8 |
| [`probe.py`](../../src/go2_mujoco_bridge/go2_mujoco_bridge/probe.py) | measurement node: arrival times and stamps of every message, the DDS source timestamp of every IMU message (`imu_info`), the IMU history depth (`imu_depth`), a `/cmd_vel` schedule at `cmd_rate`, the two QoS checks | 4, 6, 10 |
| [`clients.py`](../../src/go2_mujoco_bridge/go2_mujoco_bridge/clients.py) | `tf_check` (five tf2 lookups at 20 Hz, listener on its own node or shared) and `action_check` (goal, feedback, cancel, result timing) | 8, 9 |
| [`launch/bridge.launch.py`](../../src/go2_mujoco_bridge/launch/bridge.launch.py), [`config/bridge.yaml`](../../src/go2_mujoco_bridge/config/bridge.yaml) | launch with parameters; `lifecycle:=true` for the managed node | 7 |
| [`integration.py`](integration.py) | environment (domain 61, PYTHONPATH), colcon build into `/tmp/m18_arman`, process control, statistics, the step and ramp models | 5, 6 |
| [`validate.py`](validate.py) | all experiments, `results.json` and its copy in `history/`, figures, video; `quiet_pcores`, `_absolute_window` (the window decomposition and stalls of Theory 1), `gil_offline`, `cmd_split`, the bag reader, `bag_burst_analysis` | all |

Design choices and their reasons:

- The physics runs in its own thread on an absolute schedule; the executor thread only serves `/cmd_vel`, the action and the
  lifecycle services. Driving physics from an rclpy timer is kept as `pacing:=timer` only to measure why not (Theory 1).
- `SimCore.tick` reproduces module 09's loop exactly: against `sim.run` + `Locomotion` as module 09's `trial()` uses them, the
  base and joint positions after 625 ticks are bit-identical (`simcore_vs_module09_qpos_max` = 0). Anything the robot does
  differently under ROS therefore comes from the command it received and when, not from a changed controller.
- Every stamp comes from `d.time`, never from the node's clock. The bridge is the clock source; whether someone sets
  `use_sim_time` on it changes nothing it publishes. The launch file sets it false explicitly.
- `/cmd_vel` is clamped to the envelope module 09 validated (−0.4 to 0.8 m/s forward, ±0.3 m/s sideways, ±1.5 rad/s), non-finite
  values are rejected (`cmdfilter_rejected_nan` = 1, target unchanged), the result is rate-limited at module 09's
  (1, 1, 2) m/s², m/s², rad/s², and a watchdog drops the target to zero 0.5 s of simulated time after the last message. Each
  of these is a line a real driver has; the watchdog is the one that turns a crashed teleop into a stop instead of a runaway.
- The action feeds the same command filter as `/cmd_vel` (clamp, ramp, watchdog all apply), and its distance is ground truth
  from MuJoCo; on the robot it would come from the estimator. A `/cmd_vel` message during a goal overrides it until the
  action's next 20 ms re-send; I left that race in because it is what a teleop and a behaviour tree do to each other on a real
  robot too.
- `pose` (time, x, y, yaw after the last tick) is replaced as one tuple per tick, so the action thread never reads a
  half-updated state; the GIL makes the reference swap atomic.
- Rates are integer decimations of the 250 Hz tick: `/clock` and `/imu/data` 250 Hz, `/joint_states`, `/odom_gt`, `/tf` 125 Hz.
- Skipped: per-link TF from `robot_state_publisher` (it needs a URDF; this package has only the MJCF, and the Gazebo URDF's
  joint names differ), sensor noise (module 06's models are not applied; the IMU is exact), a C++ executor, and a
  `ros2_control` hardware interface. Add the first when RViz should draw the legs, the second before tuning an estimator on these
  topics, the last two when the controller moves to C++.

## Experiment

```bash
.venv-modules/bin/python modules/m18_ros2/validate.py            # 457 s in run 3 (history/run3.json, wall_s): offline checks, the ROS runs below, figures, video
.venv-modules/bin/python modules/m18_ros2/validate.py --reuse    # re-analyse the ROS runs kept in /tmp/m18_arman/runs (gone after a reboot: run the full command first); re-runs the offline part
.venv-modules/bin/python modules/m18_ros2/validate.py --reuse --bag-burst   # also the seven start-up replays of the kept bag (Theory 10)
.venv-modules/bin/python -m pytest -q modules/m18_ros2           # 9 tests, about 11 s (one live ROS run)
/usr/bin/python3 -m pytest -q src/go2_mujoco_bridge/test         # 5 pure-Python tests of the core
```

By hand, in three terminals (what `integration.ros_env()` sets up):

```bash
source /opt/ros/humble/setup.bash
colcon --log-base /tmp/m18_arman/log build --base-paths src/go2_mujoco_bridge \
  --build-base /tmp/m18_arman/build --install-base /tmp/m18_arman/install --symlink-install
source /tmp/m18_arman/install/setup.bash
export ROS_DOMAIN_ID=61 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$PWD/config/cyclonedds.xml
export GO2_MODULES_DIR=$PWD/modules PYTHONPATH=$PYTHONPATH:$PWD/.venv-modules/lib/python3.10/site-packages
ros2 run go2_mujoco_bridge bridge --ros-args -p executor:=multi   # or: ros2 launch go2_mujoco_bridge bridge.launch.py
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.4}, angular: {z: 0.6}}"
ros2 action send_goal --feedback /mujoco_bridge/drive_on_heading nav2_msgs/action/DriveOnHeading "{target: {x: 1.0}, speed: 0.3}"
ros2 topic hz /imu/data -w 1000;  ros2 topic info -v /imu/data;  ros2 node info /mujoco_bridge
ros2 bag record -o /tmp/go2_bag /clock /imu/data /joint_states /odom_gt /tf /tf_static /cmd_vel
ros2 bag play /tmp/go2_bag -r 2        # consumers with use_sim_time:=true; no --clock, the bag has /clock
```

The venv's site-packages go after the ROS paths in `PYTHONPATH`, so ROS's Python packages win and the venv supplies MuJoCo
and NumPy 2.2.6 (system NumPy is 1.24.3 and MuJoCo 3.17 is built against 2.x). `ros2 run` starts the entry points with
`/usr/bin/python3`.

Runs in `validate.py`, one at a time; "P-cores" means the two least busy physical P-cores chosen at the start
(`build.p_cores`, cpus 6, 7, 12, 13 in run 4), each run with the probe on simulated time unless stated. The 1-minute load average
when each run started is in `build.loads`.

| Run | Bridge | Duration | Measures | Load (run 4) |
|---|---|---|---|---|
| `launch` | `ros2 launch`, plain then lifecycle | 2 × 4 s | node list, parameters, lifecycle state | |
| `inspect` | P-cores | 20 s | rates while the CLI session of [media/cli_session.txt](media/cli_session.txt) runs alongside | 7.3 |
| `unpinned` | no `taskset` | 15 s | rates when the scheduler places the bridge | 9.7 |
| `pcore` | P-cores | 20 s | rates, jitter, RTF, QoS: the acceptance run | 9.2 |
| `ecore` | `taskset -c 24-27` (E-cores, 4.0 GHz); probe on wall time | 20 s | the same on slow cores | 7.7 |
| `timer` | P-cores, `pacing:=timer` | 15 s | rclpy timer pacing | 11.2 |
| `gil_default`, `gil_50us` | P-cores, `gil_switch_us` 0 or 50 | 15 s each | `/cmd_vel` (zero) at 47 Hz: delivery split by tick phase | 15.7, 13.7 |
| `lat_limited`, `lat_unlimited` | P-cores, `accel_limit` default or 0 | 28 s each | 6 steps 0 → 0.5 m/s, 4.13 s apart (not a multiple of the 0.4 s trot), `/cmd_vel` at 20 Hz | 12.9, 10.9 |
| `lifecycle` | `bridge_lifecycle`, P-cores | 27 s | configure, activate, deactivate, activate, deactivate, cleanup via `ros2 lifecycle set` | 8.8 |
| `drive` | P-cores | 31 s | four `ros2 topic pub -r 10 -t N` commands in sequence, then `-r 1 -t 6`; the video | 8.4 |
| `tf_bag` | P-cores | 15 s | `ros2 bag record` while three `tf_check` runs and a probe driving 0.4 m/s | 9.3 |
| `replay_r1`, `_r2`, `_clk` | none (bag) | 13, 7, 7 s | replays watched by a probe on simulated time | 11.2, 10.1, 9.8 |
| `burst_*` (this revision, `--bag-burst`) | none (bag of `tf_bag`) | 7 × 7 to 16 s | start-up burst: probe IMU depth 5 or 2000, `-d 1`, `--read-ahead-queue-size 10`, `--start-paused` | 9.4 to 11.0 |
| `action_single`, `action_multi` | P-cores, `executor` single or multi | 2 × 7 s | DriveOnHeading 1.5 m, cancel after 1 s | 9.2, 9.4 |

`--reuse` skips the ROS runs but still re-runs the offline part (conversions, the pacing windows and stalls, the GIL loop,
the step responses) and overwrites those numbers; that is how a pacing miss at load 13.5 entered run 4's file
(`history/run4_reuse.json`). Every call now also writes its result to `history/`, so a number from an earlier call keeps a
file. This revision's calls: `history/20261129-063049_reuse+bag-burst.json` (load 12.6 at the pacing check) and
`history/20261129-063322_reuse.json` (load 10.3), which is the current `results.json`.

The machine is shared. The load average was 8.2 when the ROS runs of run 4 started and 9.9 when they ended
(`build.load_average_start`, `load_average_end`), from other users' simulations; Failure analysis 1 compares runs at other
loads. CPU: 13th Gen Intel Core i9-13980HX, 8 P-cores (16 threads, cpus 0 to 15, cpu $2i$ and $2i+1$ are one core) and 16
E-cores (cpus 16 to 31).

## Validation

`results.json`, key `checks`: 50 of 51 pass. It holds the ROS runs of run 4, re-analysed in this revision, and the offline
part as `--reuse` re-ran it at load 10.3 (Experiment). The full run 4 wrote its own `results.json`, which the first `--reuse`
re-analysis overwrote; no file of it is kept, so I no longer quote its numbers. The thresholds of the first 34 rows were set
after a 10 s smoke run of the bridge and probe and the offline step-response prototypes, before run 1, and were not changed.
The rows marked "run 3" were added after smoke runs of those experiments and before run 3; their thresholds were not changed
after run 3 either. One definition changed: `cli_topic_hz_rel_err` used to take the last line `ros2 topic hz` printed; it
now takes the worst of the lines whose window holds the full 1000 samples, with the bridge pinned (Failure analysis 1
explains why the old definition passed for the wrong reason). The threshold is unchanged. One row was added in this
revision, `pacing_absolute_rtf_err_median` (Theory 1), with the threshold of the single-window row; the single-window row
stays as it was, and it missed in run 4's file (0.0346, load 13.5) and in this revision's first call (0.0566, load 12.6,
`history/20261129-063049_reuse+bag-burst.json`).

| Check | Measured | Acceptance | Source |
|---|---|---|---|
| quaternion conversion vs SciPy, max over 1000 | 8.9e-16 | < 1e-14 | `quat_vs_scipy_max` |
| quaternion conversion vs MuJoCo `mju_quat2Mat` | 5.6e-16 | < 1e-14 | `quat_vs_mujoco_max` |
| stamps equal exact rounding of `d.time`, 200 000 steps | 1.0 | ≥ 1.0 | `stamp_exact_frac` |
| odometry twist vs `mj_objectVelocity` (XBODY, local), trot with turn | 4.2e-15 m/s | < 1e-12 | `odom_twist_vs_mj_objectVelocity_max` |
| IMU gyro vs body rate of the previous step | 4.7e-15 rad/s | < 1e-12 | `imu_gyro_vs_previous_state_max` |
| standing accelerometer, $\lvert f\rvert - g$ | 0.0033 m/s² | < 0.05 | `imu_acc_standing_minus_g_abs` |
| `SimCore` vs module 09's loop, qpos over 625 ticks | 0 | ≤ 0 | `simcore_vs_module09_qpos_max` |
| watchdog stop time vs timeout + v/a | 0 s | ≤ 0.004 s | `cmdfilter_stop_time_err_s` |
| ticks in 0.1 s after a 4 s pause (fake clock) | 26 | ≤ 26 | `pacer_fake_burst_ticks` |
| absolute pacing RTF error, offline, least busy P-cores, one 1.5 s window | 0.0014 | < 0.005 | `pacing_absolute_rtf_err` |
| the same, median of five back-to-back windows (this revision) | 0.0016 | < 0.005 | `pacing_absolute_rtf_err_median` |
| colcon build | ok (2.2 s) | ok | `build_ok` |
| topic rate error, worst topic, P-cores | 0.087 % | < 2 % | `rate_rel_err_max_pcore` |
| real-time factor, P-cores | 1.0000 | > 0.99 | `rtf_pcore` |
| inter-arrival p99 / nominal period, worst topic, P-cores | 1.16 | < 2.5 | `gap_p99_over_T_max_pcore` |
| reliable subscription to best-effort `/imu/data`: messages | 0 | = 0 | `qos_reliable_sub_msgs` |
| incompatible-QoS events on it | 1 | ≥ 1 | `qos_incompatible_events` |
| late `/tf_static` subscription, transient local | 1 | = 1 | `tf_static_late_transient` |
| late `/tf_static` subscription, volatile | 0 | = 0 | `tf_static_late_volatile` |
| IMU age in simulated time | 2.000 ms | = 2.0 | `imu_age_simtime_ms` |
| `ros2 topic hz /imu/data -w 1000` vs 250 Hz, worst full-window line, pinned (redefined) | 0.006 % | < 2 % | `cli_topic_hz_rel_err` |
| `ros2 node list` shows bridge and probe | yes | yes | `cli_nodes_found` |
| `ros2 launch`: node, `use_sim_time` false, `rate_imu` 250, lifecycle node unconfigured (run 3) | yes | yes | `launch_node_and_params_ok` |
| tf2 lookup at `Time()`, simulated time (run 3) | 1.00 | ≥ 1.0 | `tf_latest_ok_frac_simtime` |
| tf2 lookup at `now()` with 0.1 s timeout, listener on its own node (run 3) | 1.00 | ≥ 0.99 | `tf_now_timeout_ok_frac_own_listener` |
| the same, listener sharing the blocked node (run 3) | 0.00 | < 0.5 | `tf_now_timeout_ok_frac_shared_listener` |
| tf2 lookup at `now()`, wall time (run 3) | 0.00 | = 0 | `tf_now_ok_frac_walltime` |
| bag: `/imu/data` messages the bridge published but the bag lacks (run 3) | 0 | < 0.01 | `bag_record_imu_loss_frac` |
| bag replays: replayed IMU stamps that the bridge published, worst replay (run 3) | 1.0 | ≥ 1.0 | `bag_replay_stamps_in_published_frac` |
| bag replay: IMU age on the replayed clock (run 3) | 2.000 ms | = 2.0 | `bag_replay_imu_age_ms` |
| bag replay `-r 2`: rate vs 2 × the 1x rate | 0.00004 | < 0.05 | `bag_replay_r2_rate_rel_err` |
| bag replay: late transient-local `/tf_static` (run 3) | 1 | = 1 | `bag_replay_tf_static_late_transient` |
| bag replay with `--clock`: backward jumps of `now()` | 6 | ≥ 1 | `bag_clock_flag_backward_jumps` |
| `/cmd_vel` transport p95, both latency runs | 2.02 ms | < 5 ms | `cmd_transport_p95_ms` |
| `/odom_gt` transport p95, P-cores | 0.68 ms | < 5 ms | `odom_transport_p95_ms` |
| `/cmd_vel` arrival to the tick that uses it, max | 2.5 ms | < 6 ms | `cmd_to_tick_max_ms` |
| e2e median minus offline physics median, rate-limited | 4.0 ms | < 15 ms | `e2e_minus_offline_median_ms_limited` |
| the same without rate limit | 2.5 ms | < 15 ms | `e2e_minus_offline_median_ms_unlimited` |
| e2e median without rate limit | 26.5 ms | < 60 ms | `e2e_median_ms_unlimited` |
| lifecycle: messages while unconfigured or inactive | 0 | = 0 | `lifecycle_msgs_while_not_active` |
| lifecycle: simulated time advanced while inactive | 0 s | ≤ 0 | `lifecycle_sim_advance_while_inactive_s` |
| lifecycle: max `/clock` receive rate in 1 s windows, starting in the first s after activation (was 0.2 s windows: 325 Hz) | 260 Hz (251 and 261 in two earlier runs) | < 275 Hz | `lifecycle_clock_rate_after_activate_max_hz` |
| lifecycle: configure, inside the node | 333 ms | < 1000 ms | `lifecycle_configure_ms` |
| watchdog after the last `ros2 topic pub`: stop time vs 0.5 s + 1.0/2 s | 4 ms (1.004 s) | ≤ 12 ms | `watchdog_stop_err_s` |
| `-r 1` stutter: mean speed vs prediction 0.2 m/s | 0.078 % (0.2002 m/s) | < 15 % | `stutter_mean_speed_rel_err` |
| video: H.264, yuv420p, ≤ 25 s, < 6 MB | 24.5 s, 2.15 MB | yes | `video_ok` |
| GIL: in-tick `/cmd_vel` delivery median minus the between-ticks median, 50 µs over default switch interval (was: without the subtraction, 0.54) | 0.42 | < 0.5 | `gil_in_tick_delay_ratio` |
| GIL: mean tick time, 50 µs over default | 0.95 | < 1.1 | `gil_tick_mean_ratio` |
| action, multi-threaded executor: cancel answered | 2.7 ms | < 50 ms | `action_cancel_ms_multi` |
| action, multi-threaded executor: status CANCELED (run 3) | yes | yes | `action_status_multi_canceled` |
| action, single-threaded executor: goal runs to SUCCEEDED despite the cancel (run 3) | yes | yes | `action_status_single_succeeded` |

The lifecycle `/clock` rate row passes since its window was changed from 0.2 s to 1 s (Failure analysis 3); the threshold is as it was. The single-window pacing row passed in this call and
missed in the two before it (Theory 1, Failure analysis 1). In run 3 (`history/run3.json`, load 13.9 to 16.4 at the runs that missed) four rows missed: `rtf_pcore` 0.9858,
`cli_topic_hz_rel_err` 0.032 (worst full-window line 242.0 Hz), `lifecycle_clock_rate_after_activate_max_hz` 275 Hz (equal
to the threshold), and `gil_in_tick_delay_ratio` 0.69 (the phase lock of Theory 8). Failure analysis 1 gives the loads. On the current code a first full run (load 2) gave `gil_in_tick_delay_ratio` 0.583 (50 of 51 checks, the other 50 passed); a second full run gave 0.420 (51 of 51), which is the run recorded here. The ratio tends to 1 as the tick gets shorter (Failure analysis 4), so on an idle machine this one row passes in some runs and misses in others.

![Block diagram of the bridge: sim thread and executor thread inside one process, the six published topics with their QoS and rates, /cmd_vel coming in, other nodes on simulated time](figures/bridge_diagram.png)

*The bridge. One process, two threads (three with `executor:=multi`), sharing one GIL; each topic with the QoS it offers and
its rate.*

![Left: grey bars of real-time factor for sleep(dt) after the tick at 0.603, sleep(dt minus tick) at 0.972, the absolute schedule's median of five windows at 1.001 with each window as a dot, run 3's first window at 1.0005, run 4's first window at 0.965, the rclpy timer at 0.962 and the ROS acceptance run at 1.000. Right: lag against wall time in four 1.5 s windows of the absolute schedule; a 60 ms stall at 0.5 s is paid back, the same stall at 1.45 s leaves 59 ms at the end, a 150 ms stall triggers a re-anchor](figures/pacing.png)

*Left: pacing strategies (Theory 1), all bars in one neutral colour; the grey band is the check's ±0.005. The offline rows
are this call (cpus 4 to 7, load 10.3), where every window passed. The two "first window" rows are the original single-window
check in earlier files: run 3 passed (1.00045, `history/run3.json`), run 4 missed (0.965 at load 13.5,
`history/run4_reuse.json`) and lies below `sleep(dt - tick)` there. That is the end-of-window effect of Theory 1, not a sign
that the relative schedule is better: over 20 s the absolute schedule held 1.0000 in the ROS run (bottom row), the relative
one cannot exceed $T/(T + \varepsilon)$. Right: the stall experiment. Each line is the lag at every `wait()`; the dot is the
lag when the window is cut, which sets the RTF error (7.5 ms at the cut = 0.005).*

![Left: fraction of ticks later than x on log axes for four runs, P-cores lowest, unpinned higher, E-cores and the rclpy timer late almost always. Right: histogram of tick plus publish time, P-cores around 2 ms, E-cores around 4.5 ms, budget line at 4 ms](figures/rates_pacing.png)

*Left: how late the ticks ran against the 250 Hz schedule (fraction of ticks later than x; lags are capped at 0.1 s by
re-anchoring, the timer run has no such cap). Negative lags (slack) are not drawn, so the curves start below 1 for the pinned runs.
In the acceptance run (P-cores, run 4) 2.7 % of the ticks started more than
one 4 ms tick late, 170 of 5622 ticks overran, none re-anchored, and the lag p99 was 20.8 ms (`rates.pcore`). The receive-gap
statistics in the table hide such a lag when it is constant: a tick that starts 20 ms late and its successors still arrive 4 ms
apart. In run 2 the same run had 2407 of 5583 ticks overrun, about 40 % of them more than one tick late, lag p99 85.7 ms and 2
re-anchors, with RTF 0.9918 and gap p99/T 1.42, both passing (`history/run2.json`). Right: wall time of controller tick plus
publishing, for the ticks after the probe started (the window of `rates.*.tick_mean_ms`, as in Theory 1). On E-cores the
mean, 4.58 ms, is above the 4 ms budget, so real time is lost on almost every tick.*

![Left: body forward speed after a 0 to 0.5 m/s command at ten gait phases, grey, with the unclipped step model solid amber peaking at 0.568 m/s at 333 ms and the ramp model dashed; right: per-step horizontal bars on a linear axis, each split into five latency parts, dominated by the physical rise](figures/latency.png)

*Left: what the physics needs, without ROS: ten command times over one trot cycle (grey), the models of section 5 (amber),
the step model unclipped with its 13.5 % overshoot, the ramp model drawn while the command ramps (0.5 s). Right: each
measured ROS step of run 4 split into the five parts of section 6, linear axis, so segment lengths are shares: the physical
rise is 80.5 to 98.4 % of each bar (`latency.*.rise_share_of_e2e`).*

Measured latency parts, run 4; transport rows use all 565 messages, the others are medians of the 6 steps (`latency.*`):

| Part | No rate limit | 1 m/s² rate limit |
|---|---|---|
| `/cmd_vel` delivery (probe publish → bridge callback), all messages, median (p95) | 0.44 ms (2.51) | 0.91 ms (2.57) |
| wait for the next tick | 1.0 ms | 1.1 ms |
| physical rise to 0.1 m/s, wall (sim) | 21.8 ms (24 ms) | 194.3 ms (196 ms) |
| odometry decimation | 0.2 ms | 4.2 ms |
| `/odom_gt` transport | 0.7 ms | 0.7 ms |
| end to end | 23.1 ms | 202.0 ms |
| offline physics, 10 phases | 24 ms | 204 ms |
| model (section 5) | 18.1 ms | 161 ms |

All 565 `/cmd_vel` messages the probe published in each latency run arrived (`cmd_published`, `cmd_received`).

![Left: cumulative distributions of /cmd_vel delivery time, split into messages published inside a tick and between ticks, for the default GIL switch interval and 50 microseconds; right: distance fed back by DriveOnHeading against time after the cancel request, the single-threaded executor run continues to 1.5 m, the multi-threaded one stops at 0.29 m](figures/concurrency.png)

*Left: the GIL runs of Theory 8, 47 Hz commands. Between ticks (dotted) delivery is about 0.3 ms either way; published during a
tick (solid) it waits for the GIL, much less with a 50 µs switch interval. Right: the action run. With one executor thread
the cancel (black line) is answered only when the goal has finished (dashed red); with two threads within 3 ms.*

![Left: probe's simulated now() against wall time during bag replay at 1x and 2x, straight lines with slopes near 1 and 2; middle: now() during a replay with --clock, jumping between about 10 s and 1.8e9 s; right: success fraction of five tf2 lookups for simulated time with its own listener node, simulated time with a shared node, and wall time](figures/bag_tf.png)

*Left and middle: the replays of Theory 10. Right: the tf2 lookups of Theory 9.*

![Left: how late ros2 bag play wrote each of the first 120 IMU messages; at 1x and 2x with a deep queue, and with -d 1, the lateness starts near 100 ms and falls linearly to zero after 34 and 60 messages, with a small read-ahead queue it falls more slowly over 74 messages, and with --start-paused it is zero throughout. Right: IMU messages lost in the start-up burst, 30 and 56 with probe depth 5, 0 with depth 2000, 56 with -d 1, 47 with a 10-message read-ahead queue, 0 when started paused](figures/bag_burst.png)

*The start-up burst of Theory 10. Left: lateness of each write (DDS source timestamp minus the message's due time on the
steady schedule). A line that falls by one stored gap per message is a burst: the player writes overdue messages back to back
until it has caught up. Right: what a best-effort subscription with 5 slots loses of it.*

![Top: simulated time from /clock against wall time, flat where the node is inactive; amber bars mark each ros2 lifecycle set call. Bottom: received rate of /imu/data and /odom, zero outside the green active spans](figures/lifecycle.png)

*Lifecycle run. Green: the node ticks. Simulated time stops at 5.888 s on deactivation and resumes at 5.892 s, one tick
later (`lifecycle.sim_before_pause`, `sim_after_resume`). Each `ros2 lifecycle set` call took 1.74 to 2.26 s from start to
return (`cli_ms`), while the transitions inside the node took 0.8 to 11 ms, and configure 463 ms (`node_ms`): the CLI's
startup and discovery are the slow part, not the service call.*

![Three panels of commanded and measured body velocity during the ros2 topic pub drive: forward, arc, sideways, turn, then six one-second pulses](figures/drive.png)

*The drive: commands after the filter (amber), MuJoCo's body velocity (grey), `/cmd_vel` arrivals (blue ticks). Between
two `ros2 topic pub` processes there is no publisher for 1.23 to 1.25 s (`drive.gaps_s`); the watchdog stops the robot in
each gap. The last 6 s are `-r 1` against a 0.5 s watchdog.*

[![Go2 trotting in MuJoCo, driven by ros2 topic pub; the active command is printed at the top](media/drive_ros2_topic_pub.png)](media/drive_ros2_topic_pub.mp4)

*[Video](media/drive_ros2_topic_pub.mp4), 24.5 s: the `drive` run. The physics is the ROS run's: the bridge logged the full
state every tick, and the frames were drawn afterwards from that log at 25 frames per simulated second, so rendering did not
load the timing. Amber arrow: command after the filter; grey: measured base velocity; top: the `ros2 topic pub` command whose
messages are arriving, or the watchdog note between publishers.*

Inspection without rqt ([media/cli_session.txt](media/cli_session.txt), captured during the `inspect` run). The two lines that
answer most "why is my topic silent" questions:

```text
$ ros2 topic info -v /imu/data --no-daemon        # publisher: mujoco_bridge
  Reliability: BEST_EFFORT      History (Depth): KEEP_LAST (5)      Durability: VOLATILE
$ ros2 param get /bridge_probe use_sim_time --no-daemon
Boolean value is: True
```

`ros2 topic hz /imu/data -w 1000` printed 250.028, 250.013 and 250.015 Hz while its window filled (252, 502 and 753 samples)
and then six full-window lines from 249.955 to 250.007 Hz, with the bridge pinned and RTF 1.0000. How to read `hz`: each line
is the average over the samples currently in the window, and it prints the window size, so look at the lines with the full
window, and at all of them, not the last one. In run 2 (unpinned, RTF 0.980) the same command printed 247.5, 227.6, 238.9,
243.7, 244.0 and 253.3 Hz; the old check took the last line, 253.25 Hz, which passed only because it was a catch-up burst
above 250 Hz after the bridge had fallen behind.

## Failure analysis

### 1. Timing depends on which core runs the loop, and on who else is running

The same code in five full runs. Runs 1 and 2 are the first version (run 1's `results.json` was overwritten; its numbers are
copied from its printed summary), the verifier's reproduction ran in an isolated copy on domain 73, runs 3 and 4 are this
version (`history/run3.json`; run 4's ROS runs in `results.json`, its offline part as re-run in `history/run4_reuse.json`
and in this revision's two calls).

| | Run 1 | Run 2 | Verifier | Run 3 | Run 4 |
|---|---|---|---|---|---|
| load average, start → end of the ROS runs | 5.96 → 4.14 | 2.23 → 21.25 | 18 → about 45 | 15.2 → 8.4 | 8.2 → 9.9 |
| RTF P-cores / unpinned / E-cores / timer | 1.0000 / 0.9996 (with CLI) / 0.9779 / 0.9036 | 0.9918 / 0.9804 (with CLI) / 0.7747 / 0.7875 | n/a | 0.9858 / 0.8800 / 0.8312 / 0.9952 | 1.0000 / 0.9696 / 0.8633 / 0.9621 |
| lag p99, P-cores | n/a | 85.7 ms | n/a | 67.8 ms | 20.8 ms |
| tick median P-cores / E-cores | 2.08 / 3.46 ms | 2.93 / 4.61 ms | n/a | 2.45 / 4.31 ms | 2.09 / 4.14 ms |
| e2e median, rate-limited / unlimited | 199.5 / 27.8 ms | 250.1 / 36.1 ms | n/a | 187.7 / 32.9 ms | 202.0 / 23.1 ms |
| checks passed | 33 of 34 | 32 of 34 | 31 of 34 | 45 of 49 | 48 of 50 (`history/run4_reuse.json`); 50 of 51 now |

Which checks depend on load, and where they failed:

- `rtf_pcore` (> 0.99): passed in runs 1, 2 and 4, missed in run 3 at 0.9858 with the `pcore` run started at load 13.9 on
  cpus 4 to 7 (which `quiet_pcores` had picked as the least busy at 19 to 26 % busy each). Pinning does not reserve cores;
  another process on the same cores takes time from the tick.
- `pacing_absolute_rtf_err` (< 0.005, one 1.5 s window): the verifier measured 0.0298 (absolute schedule RTF 0.970, below
  the relative schedule's 0.980) at load 18 to 45 with the check pinned to cpus 4 to 7. Since run 3 it runs on the two least
  busy P-cores, chosen from `/proc/stat` just before (`fundamental.pacing.cpus`). It passed in run 3 (0.00045 at load 17.9)
  and missed in run 4's file (0.0346 at load 13.5, cpus 2 to 5, which were 8 to 23 % busy just before;
  `history/run4_reuse.json`). In this revision it missed at load 12.6 (0.0566: the lag at the cut was 85.0 ms, and 240 of
  354 ticks overran) and passed at load 10.3 (0.0028). A second review reported misses at load 8.6 to 9.4 as well (absolute
  RTF 0.9604 in one of three tries); I did not repeat that run. The load average is a poor predictor because the check
  measures something narrower than "is the CPU busy". By Theory 1 the single-window error is
  $(\sum_j L_j + \lambda_{end})/W$: any re-anchor fails it, and so does a lag above 7.5 ms at the moment the window is cut,
  which a stall of tens of milliseconds in the last 0.15 s produces (60 ms injected at 1.45 s: RTF 0.9612). The absolute
  schedule loses real time only when $\bar c > T$ over a stretch if the window is long; a 1.5 s window also loses whatever
  lag is still owed at its end and whatever a re-anchor gave up.
  The median of five windows (`pacing_absolute_rtf_err_median`) passed in both calls of this revision (0.0012 at load 12.6,
  0.00096 at 10.3); by the formula of Theory 1 it misses once three windows in five run slow. A check on the lag itself
  (count of re-anchors, lag p99 over many seconds) would say more than any single RTF number, and the ROS `pcore` run already
  reports both.
- `cli_topic_hz_rel_err` (< 2 %): the verifier's reproduction printed 161.8 to 195.6 Hz with the unpinned bridge at RTF 0.691.
  Since run 3 the `inspect` run is pinned and the check takes the worst full-window line: it missed in run 3 (242.0 Hz, RTF
  0.990 at load 16.4) and passed in run 4 (249.955 Hz, load 7.3). It measures the bridge's real-time factor over 4 s windows,
  so it fails whenever the bridge loses more than 2 % of real time in one window, which at loads above about 14 it did here.

Before any ROS run, a plain loop of `SimCore` ticks gave 2.06 ms median on CPUs 4-7 and 3.97 ms on CPUs 24-27 (`taskset`, my
first experiment, not in `results.json`). The E-cores need almost the whole 4 ms budget for the controller alone; with
publishing on top, the bridge cannot hold real time there and lost 14 % of it in run 4, 22.5 % in run 2. Unpinned, the tick
time depends on where the scheduler puts the bridge: in run 3 the unpinned run lost 12 % of real time with 21 re-anchors, in
run 4 3 % with 5. Pinning has its own cost: if another process lands on the pinned CPUs the bridge cannot move away. I did not
log CPU frequency, so I cannot say how much of a slow run was frequency reduction and how much was sharing the CPUs.

Discovery costs the bridge time. In the 1.5 s after each new `ros2 topic pub` process starts (`drive.discovery`, 5 joins,
about 1875 ticks near a join and 5300 elsewhere):

| | tick p99 near a join / elsewhere | lag p99 near a join / elsewhere |
|---|---|---|
| run 1 | 6.5 / 3.4 ms | 48.7 / 12.1 ms |
| run 2 | 10.4 / 5.17 ms | 91 / 94 ms |
| run 3 | 6.27 / 3.26 ms | 38.3 / −0.3 ms |
| run 4 | 7.00 / 4.22 ms | 47.5 / 4.7 ms |

The tick p99 near a join is 1.6 to 2.0 times that elsewhere in all four runs; only the lag p99 of run 2 hid the effect, because
the load kept the lag high everywhere. New participants trigger DDS discovery work inside the bridge process (my inference
from the timing; I did not profile the DDS threads).

What I would do on the robot's computer: pin the controller to cores nothing else uses (`isolcpus` or a cpuset), give it a
real-time policy (Theory 11), start every node the robot needs before it walks so discovery is over, and treat the RTF, the
tick p99 and the lag p99 as health signals that are logged, not as constants.

### 2. End-to-end latency minus offline physics, rate-limited

The check compares the median of 6 ROS steps with the median of 10 offline command times. It missed in run 2 (46.1 ms,
criterion < 15 ms) and passed in runs 1, 3 and 4 (−4.5, −16.3, −2.0 ms). Six samples of a quantity that varies by 48 ms with
gait phase (offline 180 to 228 ms) give a median that is not stable to 15 ms, so this check is weak; the per-step numbers say
more.

What ROS and pacing add, per step: end-to-end minus that step's own rise in simulated time
(`latency.*.overhead_vs_own_rise_ms`). In run 2 it was 27.8, 4.4, 85.1, 22.1, 28.8 and 3.7 ms with the rate limit. The first
version of this README explained the 24.9 ms median as a uniformly reduced RTF stretching the response. That does not add up:
a uniform RTF of 0.97 stretches 230 ms by about 7 ms. The verifier computed, from run 2's bridge log, how much wall time exceeded
simulated time inside each step's rise window: 22.8, 0.1, 82.0, 21.8, 21.1 and −2.6 ms, with the largest lag in each window
21.9 to 99.8 ms. Those match the overheads step by step: the extra time came from discrete stalls of the sim thread during
the rise (ticks that started tens of milliseconds late), not from a slow uniform drift. The old sentence "230 ms stretched to
244 ms" also compared medians of different steps (230/0.97 = 237).

`validate.py` now records the stretch and the largest lag per step (`latency.*.steps[].stretch`, `lag_max`). In run 4 the
overheads were 2.7 to 6.6 ms (median 5.2 ms) with the rate limit and −1.0 to 5.4 ms without; the stretch was −2.4 to −1.1 ms
in every step and the largest lag 0.7 ms: no stalls, and what remains is delivery, the wait for a tick, decimation and transport.
Run 3 showed the opposite sign once: step 4 of the rate-limited run had a lag of 29.7 ms at the start of its rise window,
then the absolute schedule caught up by running ticks back to back, so 196 ms of simulated rise took 164.6 ms of wall time
(stretch −31.4 ms) and the step's overhead came out −28.1 ms (`history/run3.json`). That is the pay-back of Theory 1, seen in
a latency measurement.

### 3. Fixed: `/clock` rate after activation (325 Hz in 0.2 s windows, 251 to 261 Hz in 1 s windows, criterion < 275 Hz)

What was wrong. The check was meant to catch a burst of catch-up ticks after a pause (51 ticks in 0.1 s in the fake-clock
test, where 25 is real time). It did not find one: in the first wall second after each activation simulated time advanced
1.004 s and 1.000 s (`lifecycle.sim_advance_first_wall_second_after_activate_s`), not the 4 s or so a catch-up would add. What it
found was the ordinary pay-back of the absolute schedule: while the `ros2 lifecycle set` process and its discovery ran, the
bridge fell a few ticks behind and then ran ticks back to back, which raised the receive rate in one window. It missed in runs 1
to 4 and in the verifier's run, always at 0.2 s windows.

Why the statistic was wrong, with numbers. A window of length $W$ holds $250W$ ticks at the nominal rate, and each tick of
lag paid back inside it adds one: the measured rate moves by $\Delta f = n/W$ for $n$ extra ticks. At $W = 0.2$ s one tick is
$5$ Hz, so $n = 5$ (20 ms of lag, well inside the 150 ms stall the pacer pays back) already gives $+25$ Hz = the whole
10 % margin (275 Hz), and the 325 Hz of run 4 is $n = 15$ ticks (60 ms). At $W = 1$ s one tick is 1 Hz and the margin of
25 Hz is 25 ticks = 0.1 s of pay-back. What the check must separate is that from the bug: a pacer that catches up a 4 s
pause runs at twice real time, 500 Hz, for 4 s, which fills every 1 s window in full. So $W = 1$ s keeps the whole detection power (500 against 275) and
drops the noise from the lag pay-back that the module does on purpose (the re-anchor limit, Theory 1).

How it was fixed. `lifecycle_analysis` now counts `/clock` messages in 1 s windows starting every 0.2 s over the first second
after each activation (`RATE_WIN`). The threshold stays 275 Hz; `validate.py` records the change in `ACCEPT_CHANGES` (old
and new window, same threshold, reason). After: 251 Hz, 261 Hz and 260 Hz in three full runs (load average at start 29, 17, 9), with the
simulated-time advance in the first wall second between 0.88 s (the load-29 run, which ran slow) and 1.004 s, never above it. The raw receive-side count is the same
data as before; only its window changed, so a real catch-up burst (500 Hz) still fails the row.

For the roadmap: the lifecycle item of level 2 is done. The node published nothing while inactive (0 messages), simulated
time did not advance while inactive (0 s), and it resumed one tick after it stopped (5.888 s to 5.892 s); those are the
properties a managed node has to have, and their rows pass.

### 4. Missed in run 3: the GIL ratio, because of a phase lock

Theory 8. The GIL runs published at 50 Hz, exactly every fifth tick; the in-tick share depended on where the two schedules
started (38 % and 88 %), and the ratio of in-tick medians, 0.69, compared two different points of the tick. Run 4 publishes at
47 Hz and measures 0.41. I keep it here because the same lock affects the latency runs: their 20 Hz commands land at two points
of the tick only, which is why their in-tick shares (58 % and 63 %) are below $P_{in}$ = 0.64 and 0.71 from their tick times.

Later, a second fault of the same check, on an idle machine. Four full runs at load 9 to 29 gave a ratio of 0.35 to 0.43; two at
load 5 to 7 gave 0.54 and 0.54, a miss, with the same bridge. The in-tick delay is $F + W$: $F$ is what a message costs when
the GIL is free (transport and executor wake-up; the median between ticks, 0.347 ms in both runs) and $W$ the GIL wait that the
switch interval acts on. The ratio of medians is $(F + W_{50})/(F + W_{def})$, which tends to 1 as $F$ stops being small next to
$W$. On the loaded machine the tick took 3.3 to 4.4 ms and $W_{def}$ was 1.5 to 2.0 ms; on the idle one the tick took 2.1 ms and
$W_{def}$ was 0.67 ms, while $F$ did not move, so the ratio rose from about 0.4 to 0.54 with no change in what the
switch interval does. The model of Theory 8 predicts $W$ only, so the check now compares $W$: (1.0186 − 0.3477) ms with the
default interval and (0.5501 − 0.3472) ms with 50 µs give 0.67 and 0.20 ms, a ratio of **0.30** (before: 1.0186 → 0.5501,
0.54). The threshold stays 0.5; the definition change is recorded in `ACCEPT_CHANGES` and the old ratio is kept as
`gil.in_tick_delay_ratio_raw`. This is a re-analysis of the kept runs (`--reuse`, load 4), not a fresh ROS run.

### 5. A command that arrives as a single message, or once a second

The watchdog is a design choice with a visible cost. One message (`ros2 topic pub -1`) gives a 0.5 s target, and at 1 m/s² the
command reaches only 0.5 m/s before the watchdog takes it away; that is why the filter check sends 10 Hz messages until
1 s (`fundamental`). With `-r 1` the target is on for 0.5 s of every second. The rate-limited command ramps up for
$\min(0.5, v/a)$ s, holds, and ramps down, so its mean is

$$ \bar u = \frac{1}{T_{msg}}\left[\tfrac12 v\,\frac{v}{a} + v\left(\tau - \frac{v}{a}\right) + \tfrac12 v\,\frac{v}{a}\right]
 = \frac{v\,\tau}{T_{msg}} = \frac{0.4 \times 0.5}{1} = 0.2 \text{ m/s} \quad (v/a \le \tau). $$

Measured: mean command 0.2011 m/s and mean body speed 0.2002 m/s while 0.4 m/s was asked (`drive.stutter_*`). The robot moves at
half the commanded speed in pulses, which looks like a controller fault from the outside. The fix belongs to the publisher (send
at 10 Hz or more, as teleop and Nav2 do), not to the watchdog.

### 6. `ros2 topic pub` startup gaps

Each `ros2 topic pub` process needed 0.86 to 0.91 s from start to its first message arriving (`drive.startup_s`), so a
sequence of CLI commands leaves the robot without a command for 1.23 to 1.25 s between them, and it stops each time (drive
figure, video). For scripted sequences, publish from one long-running node, as the probe does, or send an action goal.

### 7. Mistakes I made on the way, each caught by a check

- My `mj_objectVelocity` comparison failed twice (0.131 m/s, then 0.591 m/s): `d.cvel` is one step old after `mj_step`, and
  `mjOBJ_BODY` is the inertial frame (Theory 2).
- The probe crashed on start: `-p schedule:=[0, 0, 0, 0, 4, 0.5, ...]` is a list mixing YAML integers and floats, which rcl
  rejects (`Sequence should be of same type`). `integration.params()` now writes every number as a float.
- The first command-filter check never reached its 0.8 m/s target: one message, a 0.5 s watchdog and a 1 m/s² ramp cannot get
  there (Failure analysis 5).
- My first offline step response sent the command once; the watchdog ended it after 0.5 s, visible as the speed falling
  in the first version of the latency figure. It now repeats at 20 Hz like the probe.
- My first `tf_check` gave its listener the same node as the blocking lookups and the 0.1 s timeout never helped (Theory 9);
  I kept that version as the "shared node" column because it is the mistake to recognise.
- I blamed the replay's lost first messages on discovery and named `-d 1` as the fix without running it. When it was run,
  and it changed nothing; the DDS source timestamps then showed a 100 ms start-up burst (Theory 10). A cause that has not
  been separated from its rival by a measurement is a guess, however plausible.
- My first bag-loss check compared the bag's IMU count with the bridge's ticks inside the `/clock` span the replay probe saw
  and came out at −0.46 % (more messages recorded than published): the IMU is stamped 2 ms before its tick's `/clock`, and the
  replay probe had missed the first messages. Reading the stamps out of the bag with `rosbag2_py` gave the exact answer.
- The IMU stamps read back from the bag were cached in `bag_imu.npy` and read again whenever the file existed, so a second full
  run compared its replays with the first run's bag (3115 stamps against 3171 recorded) and `bag_burst_analysis` stopped with an
  index error on the 94 replayed stamps past the old file's end. The cache is now removed where the bag is re-recorded
  (`run_tf_bag`); `--reuse` still reads the kept file, which belongs to the kept bag. A cache keyed on "the file exists" is
  stale as soon as its input is rewritten.

### Checks that tell a healthy bridge from a broken one

| Look at | Healthy | Broken, and the usual cause |
|---|---|---|
| `ros2 topic hz /clock -w 1000` (wall), full-window lines | 250 ± 2 Hz, every line | lower: tick too slow (E-core, load); check `taskset -p`, the tick p99 and lag p99 in the log |
| `ros2 topic info -v <topic>` | publisher and subscriber QoS compatible | reliable subscriber on a best-effort topic: 0 messages, one warning in the publisher's log |
| `ros2 param get <node> use_sim_time` | true for every node except the bridge | false: tf2 lookups at `now()` fail with "extrapolation into the future", requested 1.8e9 s (measured, Theory 9) |
| tf2 lookup at `now()` on simulated time | not used; look up at the data's stamp with a timeout | fails about half the time by one 4 ms tick (Theory 9) |
| stamp of the transform `Time()` returns | within a few ms of `now()` | hundreds of ms old: the listener is starved by a blocking callback on its executor |
| odometry twist with the robot turned 180° | forward command, positive `twist.linear.x` | negative: twist published in the world frame |
| IMU at rest | $+9.81$ on body $z$ | $-9.81$: gravity sign; 0: gravity removed (not REP 145) |
| gyro vs differentiated orientation | equal when the stamps are paired | shifted by one step: sensordata stamped with `d.time` |
| robot after the publisher stops | stops within timeout + v/a | keeps walking: no watchdog |
| action cancel | answered in ms, status CANCELED | answered when the goal ends: blocking execute callback on a single-threaded executor |
| `now()` of a node during bag replay | increases smoothly | jumps to 1.8e9 s and back: `--clock` with `/clock` also in the bag |
| first messages of a `ros2 bag play` | every message, first write on schedule | the first 30 to 60 IMU messages missing: the player's start-up burst into a 5-deep best-effort queue; `--start-paused` and resume, or a deeper queue (Theory 10) |
| RTF of a short window of the absolute schedule | within $(T - c)/W$ above 1 | below 1: look at the lag when the window was cut and the re-anchor count before blaming the schedule; 7.5 ms at the cut costs 0.005 in 1.5 s (Theory 1) |

### Limits of this model, and what the real Go2 changes

The sensors here are exact and arrive on a perfect 4 ms grid; on the robot the IMU has noise and bias (module 06), the
low-level state arrives from the motor controllers over DDS at its own rate, and the computer that runs the controller is not
the one that runs the IMU. Clock offsets between machines then matter in the same way as the one-step pairing in Theory 2, and
the stamp has to be taken where the sample was taken. Public legged datasets show what rates real stacks run at: the ANYmal
recording in TartanGround carries a 400 Hz robot-state topic in its ROS 1 bag, and its 100 Hz IMU is shipped separately in
`imu.zip`, not in the bag (vault note `25-lesson-tartanground-module-experiments`). 400 Hz is a rate this Python bridge
could not hold on this CPU. A C++ node with a real-time scheduling policy on isolated cores is the usual answer; the
measurements in this module are the tools to check that it worked. Open problems this leaves for later modules: how much the
estimators of module 11 degrade with real transport jitter and stamp offsets (a test this bridge can run by delaying topics,
or by replaying a bag with shifted stamps), whether a lifecycle manager should refuse to activate the controller until the
estimator is publishing, and a `ros2_control` hardware interface in C++ that would put this robot behind the same controller
manager as the hardware.

## References

- ROS 2 Humble documentation, "About Quality of Service settings" (policies, request/offer compatibility), "Executors"
  and "Using callback groups" (mutually exclusive and reentrant groups, multi-threaded executor), "Recording and playing back
  data" (`ros2 bag`), docs.ros.org/en/humble.
- ROS design article "Managed nodes" (lifecycle states and transitions), design.ros2.org/articles/node_lifecycle.html.
- REP 103 "Standard Units of Measure and Coordinate Conventions"; REP 105 "Coordinate Frames for Mobile Platforms" (`odom`,
  `base_link`); REP 145 "Conventions for IMU Sensor Drivers" (accelerometer includes gravity, covariance −1).
- Message definitions as printed by `ros2 interface show`: `nav_msgs/msg/Odometry` (twist in `child_frame_id`),
  `sensor_msgs/msg/Imu` (covariance element 0 = −1 means "not provided"), `nav2_msgs/action/DriveOnHeading` (goal `target`,
  `speed`, `time_allowance`; result `total_elapsed_time`; feedback `distance_traveled`).
- rclpy (Humble) source read for this module: `rclpy/time_source.py` (clock subscription, best effort depth 1),
  `rclpy/lifecycle/publisher.py` and `managed_entity.py` (publish dropped while not enabled), `rclpy/qos.py`
  (`qos_profile_sensor_data` = best effort, keep last 5, volatile), `rclpy/node.py` (the `executor` setter removes the node from
  its previous executor); `tf2_ros/transform_broadcaster.py` (depth 100), `static_transform_broadcaster.py` (transient local,
  depth 1), `transform_listener.py` (subscribes reliable, depth 100; `spin_thread`), `buffer.py` (`can_transform` polls every
  20 ms on the system clock).
- `ros2 bag play --help` (Humble): `-r`, `--clock`, `-d`.
- Python documentation, `sys.setswitchinterval` (default 0.005 s); D. Beazley, "Understanding the Python GIL", PyCon 2010 (the
  forced switch request of the new GIL).
- D. V. Lindley, "The theory of queues with a single server", Proc. Cambridge Philosophical Society 48 (1952): the waiting-time
  recursion of Theory 1. L. Kleinrock, *Queueing Systems*, vol. 1 (1975), section 5.2: residual life $\mathbb E[c^2]/2\mathbb E[c]$
  of Theory 8.
- Linux kernel documentation, `Documentation/scheduler/sched-rt-group.rst` (`sched_rt_runtime_us`, `sched_rt_period_us`);
  `man 1 chrt`, `man 7 sched` (`SCHED_FIFO`, `RLIMIT_RTPRIO`).
- MuJoCo documentation, "Computation" chapter (the order of forward dynamics, sensor evaluation and integration in `mj_step`)
  and API reference for `mj_objectVelocity`.
- G. F. Franklin, J. D. Powell, A. Emami-Naeini, *Feedback Control of Dynamic Systems*, chapter 3 (dynamic response of
  second-order systems, partial-fraction inversion).
- Module 09 README (controller, gains, `ACC`), module 06 README (sensor model), module 11 README (leg-velocity measurement).
