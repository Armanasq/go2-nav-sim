# Stage 4: basic locomotion

At the end of this stage you can make the Go2 take one step, trot in place, walk a set distance forwards, backwards, sideways
and diagonally, turn on the spot, follow a curve, change its stride and foot lift, stop it, drive it from the keyboard, and
know that it stops by itself when the keyboard goes away. Motions are `/cmd_vel` schedules sent to CHAMP, open loop unless the task says otherwise: 4.07, 4.11 and 4.12 add a calibrated feed-forward, 4.03, 4.08, 4.09 and 4.14 close a loop on
`/odom_gt` or the gyro, and 4.15 runs a patched CHAMP (`champ_4_15/`). Body
motion is scored on `/odom_gt` in the start frame of the run (x forward, y left); foot motion on the true link poses from
Gazebo (`/gazebo/link_states`).

Run everything:

```bash
cd go2-nav-sim
source env.sh
cd tasks/s04_basic-locomotion
python3 -m pytest -q tests      # 10 passed, no simulator
python3 run.py all              # about 25 min (4.12 calibrates, 4.15 builds and restarts the stack); one video, so it takes the render lock
```

`run.py <id>` runs one task and writes `results/<id>.json`. It first restarts the simulator with
`launch/sim_gait.launch.py`: `sim.launch.py` plus one argument, `gait:=<gait.yaml>`, and this stage's
`worlds/flat.world` (a floor with no obstacles, a side camera on marker A, and the `gazebo_ros_state` plugin that publishes
the link poses). `run.py <id> --keep` uses the running stack instead. The thresholds in `acceptance.json` were written before
the first run and have not been changed. The turns, the curve and the speed sweep vary by a few degrees or centimetres from
run to run, so 4.09-4.11 and 4.14 run three times and the worst run is scored (4.12 scores five walks after its calibration); 4.16 runs three times per setting and
compares the means (the `changes` entries in `acceptance.json`). Numbers below are from one `run.py all` unless stated; the fixed tasks give the sessions they were run in.

| Task | Capability | Status | Key number | Where |
|---|---|---|---|---|
| 4.01 | one footstep | verified | rf and lh lift 2.2 cm or more, lf and rh stay below 1.2 mm | `run.py` |
| 4.02 | one gait cycle | verified | period 0.500 s, phases 0 / 0.50 / 0.50 / 0.01; duty factor 0.56 to 0.57 at swing height 0.08 m (0.60 at the default 0.04 m) | `run.py`, `params/gait_swing008.yaml` |
| 4.03 | walk in place | verified | 20 steps per foot, 0.008 m drift in 10 s with feedback (0.38 m open loop) | `run.py`, `fix_4_03.py`, video |
| 4.04 | walk 0.5 m | verified | 0.431 m (86 %), 16 mm off the line | `run.py` |
| 4.05 | walk 1 m | verified | 0.926 m (93 %), 13 mm off the line | `run.py` |
| 4.06 | walk backward | verified | 0.603 m for 0.5 m (121 %) | `run.py` |
| 4.07 | walk sideways | verified | 0.503 m left, 14 mm off the line with a forward feed-forward (116 to 130 mm without) | `run.py`, `fix_4_07.py` |
| 4.08 | walk diagonally | verified | 0.50 m, 21 to 31 mm off the 45° line with feedback (79 mm open loop) | `run.py`, `fix_4_08.py` |
| 4.09 | turn 45° | verified | error at most 2.1° in 15 runs with a gyro stop (-4.8° to -6.7° open loop) | `run.py`, `fix_4_09.py` |
| 4.10 | turn 90° | verified | error -5.0° to -6.7° in 3 runs (limit 9°) | `run.py` |
| 4.11 | turn 180° | verified | error -4.5° to -6.2°, trunk moved 0.036 m at most with a feed-forward (0.174 m open loop) | `run.py`, `fix_4_11.py` |
| 4.12 | walk a curve | verified | 4.5 to 8.7 cm from the arc (worst of 5 walks, 4 sessions) after an in-session calibration; 10.4 to 14.3 cm with the nominal command | `run.py`, `fix_4_12.py` |
| 4.13 | accelerate and decelerate | verified | 10-90 % in 0.36 s up, 0.39 s down | `run.py` |
| 4.14 | different speeds | verified | worst error 4.6 to 9.0 % over the six speeds with feed-forward and PI (-74 to -85 % at 0.05 m/s open loop) | `run.py`, `fix_4_14.py` |
| 4.15 | walk-trot transition | verified | at 0.05 / 0.30 m/s: period 1.0 / 0.5 s, lh phase 0.75 / 0.51, duty 0.82 / 0.64 with a speed-scheduled gait | `run.py`, `champ_4_15/` |
| 4.16 | change step length | verified | stride 9.3 → 12.2 cm (mean of 3), period 0.50 → 0.60 s | `params/gait_stance035.yaml` |
| 4.17 | change foot clearance | verified | peak 2.1 → 6.2 cm | `params/gait_swing008.yaml`, chapter 7 |
| 4.18 | stop during locomotion | verified | 0.37 s, 0.04 m | p02 `measure_stop.py` |
| 4.19 | keyboard control | verified | 1.03 m on `i`, 97° on `j`, still after release | p02 `key_drive.py`, `safety_node.py` |
| 4.20 | disconnect the publisher | verified | 1.25 s, 0.28 m with the node; still walking 6 s later without it | p02 `safety_node.py` |

**What CHAMP does with a `/cmd_vel`.** All tasks rest on these facts from the CHAMP source
(`src/third_party/unitree-go2-ros2/champ/champ/include/champ/leg_controller/`), measured below:

- The command is clipped to 0.3 m/s forward, 0.25 m/s sideways and 0.5 rad/s yaw (`gait.yaml`).
- The gait clock runs on simulated time. One stride lasts $T = t_\text{stance} + t_\text{swing}$, with
  $t_\text{stance}$ = `stance_duration` = 0.25 s and $t_\text{swing}$ fixed at 0.25 s in `phase_generator.h`.
- Each leg's clock is offset by a fixed fraction of $T$: lf 0, rf 0.5, lh 0.5, rh 0. The diagonal pairs (lf, rh) and
  (rf, lh) swing together: a trot.
- The foot moves $s = t_\text{stance}\, v$ relative to the trunk during one stance (`raibertHeuristic` returns
  $t_\text{stance} v/2$, `transformLeg` doubles it). Nothing measures the trunk speed, so slip is never corrected.
- A zero command resets the gait clock and the robot stands. Any non-zero command, however small, makes it step.

**Foot clearance** is the height of the foot centre above its median height during the first standing second. The foot
centre is the `<leg>_lower_leg_link` pose from Gazebo plus 0.213 m along the calf (`gait.foot_from_calf`; the foot link is
merged into the calf when Gazebo loads the URDF). A foot is in swing from the moment its clearance exceeds 4 mm until it is
below 2 mm again (`gait.swings`).

### 4.01 One footstep

**Objective.** Make one diagonal pair of feet take one step, and only that pair.

**Prerequisites.** [Chapter 7](../../docs/07-make-it-walk.md) (CHAMP on `/cmd_vel`, `/odom_gt`).

**Theory.** For the first $0.125$ s after a command, `has_swung_` in `phase_generator.h` holds all four feet. Then rf and lh
run the second half of their swing (phase 0.5 to 1) until $t = 0.25$ s, while lf and rh are still in their first stance.
A command of 0.25 s therefore gives one rf + lh step of about 0.125 s.

**Implementation.** `run.py` `t401`: stand 1 s, `vx = 0.1` m/s for 0.25 s at 20 Hz, zeros for 2 s.

**Execution.** `python3 run.py 4.01`

**Demonstration.**

![Clearance of the four feet: rf and lh rise to 2.2 to 2.6 cm between 1.15 and 1.25 s, lf and rh stay flat](figures/4-01_footstep.png)

**Measurement.** Swinging feet: rf, lh, once each, 0.10 s in the air, peaks 2.57 and 2.22 cm. lf and rh: highest
clearance 1.1 mm. Trunk displacement 9.0 mm.

**Acceptance.** Stepping pair is rf + lh, one lift-off each, peak ≥ 1 cm, the other pair below 5 mm, trunk < 5 cm:
verified.

**Failure analysis.** The measured swing (0.10 s) is a little shorter than the 0.125 s scheduled because the foot is
counted as lifted only above 4 mm. Although the first step is only the second half of a swing, it rises as high as a
steady-state step (2.2 and 2.6 cm against the 2.1 cm mean of 4.16).

**Next task.** 4.02 lets the gait run for whole strides.

### 4.02 One gait cycle

**Objective.** Measure one stride: period, duty factor and the phase of each foot.

**Prerequisites.** 4.01.

**Theory.** Period $T = 0.25 + 0.25 = 0.5$ s. Phase of foot $i$: $\varphi_i = ((t_i - t_\text{lf}) / T) \bmod 1$ from
lift-off times. Duty factor $\beta = 1 - t_\text{air}/T$; a foot airborne for the whole scheduled swing gives $\beta = 0.5$.

**Implementation.** `t402` calls `fix_4_02.task`: restart the stack with `params/gait_swing008.yaml` (swing height 0.08 m), `vx = 0.2` m/s
for 4 s, `gait.gait_stats` over the last 2 s on swings detected at three standard deviations of the standing height noise
(median-5 filter, touchdown at half that), then restore the default stack.

**Execution.** `python3 run.py 4.02`

**Demonstration.**

![Clearance traces and swing bars from 2.0 to 3.5 s at swing height 0.08 m: rf and lh in the air together, then lf and rh](figures/4-02_gait_cycle.png)

**Measurement.** Four `run.py 4.02` invocations (`results/4.02_run1..3.json` and the last, `results/4.02.json`): period 0.500 s; phases rf 0.49 to 0.50, lh 0.49 to 0.51, rh 0.00 to 0.01 (lf is 0 by definition); duty
factor 0.56 to 0.57; 6 lift-offs per foot; median swing 0.22 s of the 0.25 s schedule; lift-off threshold 1.3 mm. With the default swing
height (0.04 m) the same measurement gives 0.60 to 0.62 in four runs (`results/4.02_runs_default.json`), and the old fixed 4 mm rule gave 0.64.

**Acceptance.** Period 0.47-0.53 s, phases within 0.05 of 0, 0.5, 0.5, 0 and duty factor 0.42-0.58: verified. The duty factor has a resolution
of 0.02 and the limit is 0.58, so the margin is one sample; it did not cross in 7 runs at 0.08 m.

**Failure analysis.** The first version failed on the duty factor (0.64 against 0.42-0.58); period and phases were already inside.
Two causes stacked.

1. The measurement. A foot counted as airborne above a fixed 4 mm, while a standing foot reads within ±1 mm (standard deviation 0.45 mm), so
   4 mm hid the slow start and end of the swing. A threshold of three standard deviations (1.25 to 1.5 mm) gives 0.60 on the default gait.
2. The gait. At the default swing height the foot is airborne for only 0.20 s of the 0.25 s swing (median of 24 swings). Swing height 0.07 m
   gives 0.56 to 0.58 and 0.08 m gives 0.56.

Tracking is not the cause: the lower-leg joint reference and feedback differ by 0.007 rad rms (scratch probe, not saved). I tried to read Gazebo's
contact list with `gz topic -e /gazebo/flat/physics/contacts`; it delivered one message and then nothing, and `/foot_contacts` has no publisher,
so the duty factor is inferred from height. The threshold in `acceptance.json` did not change.

#### What changed and why

*Picture.* A trotting dog is not on the floor half the time and in the air the other half. The foot leaves the ground gently and lands gently, so how long it is
"in the air" depends on how small a rise you call a lift. The duty factor you measure describes your threshold as much as the gait. Pick the threshold from the
noise, and make the trajectory lift decisively.

*Derivation.* A stride has period $T$ and a foot is airborne for $t_\text{air}$:
$$\beta = 1 - \frac{t_\text{air}}{T}.$$
CHAMP schedules $T = t_\text{stance} + t_\text{swing} = 0.5$ s. The swing height follows a Bezier curve of degree $n = 11$ in the swing phase
$s \in [0, 1]$, $z(s) = \sum_i \binom{n}{i} s^i (1-s)^{n-i} P_i$, with $P_0 = P_1 = P_{10} = P_{11} = 0$. Near the start only the first non-zero point survives,
$z(s) \approx 55\,P_2\, s^2$, and the same holds at the end with $(1-s)^2$. A foot is above a height $h$ only after $s_h = \sqrt{h/(55\,P_2)}$. The control points scale with
`swing_height`, so $s_h \propto \sqrt{h / H_\text{swing}}$ and $t_\text{air} = t_\text{swing}(1 - 2 s_h)$. Doubling $H_\text{swing}$ shortens the dead part at both
ends by $1/\sqrt 2$. The threshold acts the same way: $h = 1.4$ mm instead of 4 mm shortens it by $\sqrt{4/1.4} = 1.7$. Units: $z$ in metres, $s$ dimensionless.

*Worked example.* Default gait, $H = 0.04$ m: median airborne time 0.20 s at $h = 1.4$ mm, so $\beta = 1 - 0.20/0.50 = 0.60$; at $h = 4$ mm it is 0.18 s and
$\beta = 0.64$. With $H = 0.08$ m: median 0.22 s, $\beta = 0.56$.

*What I saw.* Moving the threshold alone: 4 mm gave 0.64, 2 mm 0.62, 1.5 mm 0.61, and below 1.2 mm the detector broke into 0.01 s "swings" and a period of 0.24-0.32 s
because the height noise crossed it. A median-5 filter and $3\sigma$ made it stable at 0.60, still above 0.58. Swing 0.07 m gave 0.58, 0.56, 0.58; 0.08 m gave 0.56 in three
runs on one stack and 0.57, 0.56, 0.56 through the full `run.py 4.02`. Peak clearance went from 2.4 cm to 6-7 cm.

*Pitfalls.* A fixed height threshold is a hidden parameter of every gait statistic: set it from the standing noise of the same recording and keep hysteresis. Do not go below about
$2.5\sigma$ without filtering; a detector near the noise produces phantom swings and halves the period, and the failure looks like a gait problem. Clearance is relative to the standing
median of that foot, so a robot that crouches while walking shifts every threshold. The duty factor at 100 Hz has a resolution of 0.02.

*Expert notes.* A real Go2 has force or current estimates for contact, which give $t_\text{air}$ without a height threshold. Leg odometry (stage 7) assumes a stance foot is stationary;
a foot within 1 mm of the floor that still moves 0.15-0.3 m/s for about 0.1 s after touchdown (seen in the first run's data, since overwritten) violates that.

**Next task.** 4.03 runs the same gait with no forward command.

### 4.03 Walk in place

**Objective.** Step on the spot for 10 s without moving away.

**Prerequisites.** 4.02.

**Theory.** `vx = 0.001` m/s is non-zero, so CHAMP steps; the stroke is $s = 0.25 \times 0.001 = 0.25$ mm. In 10 s at
$T = 0.5$ s each foot should lift 20 times and the trunk should not move. The open-loop gait does not stay still (below), so the command is
$v_x = c - k_p x$, $\omega_z = -k_\psi \psi$ on the start-frame pose from `/odom_gt`, with $c = 0.0409$ m/s, $k_p = k_\psi = 0.5$ 1/s.

**Implementation.** `t403` calls `fix_4_03.drive_in_place`: the command is recomputed every 0.05 s of simulated time, clipped to ±0.1 m/s and never closer to 0 than 0.001 m/s
(exactly 0 stops CHAMP stepping); the constants are in `params/4.03_walk_in_place.yaml`. It is recorded from the side camera in `worlds/flat.world` with
`projects/common/record_cam.py --topic /side/cam/image_raw`. Its subscription is best effort: here it received 172 images in
14.9 s of simulated time, with gaps up to 0.65 s that the recorder fills by repeating the last image. If a loaded machine
delivers only a few, p02 `record_reliable.py` runs the same recorder with a reliable subscription. `fix_4_03_probe.py` and `fix_4_03_ablate.py` are
the command sweep and the ablations below.

**Execution.** `python3 run.py 4.03` (takes `/tmp/go2_render.lock` for the video).

**Demonstration.**

<video controls muted playsinline src="media/4-03_walk_in_place.mp4"></video>

![Swing bars, 20 per foot, and the trunk x staying within a centimetre of 0 while y stays near 0](figures/4-03_walk_in_place.png)

**Measurement.** 20 lift-offs per foot on all four feet. Trunk drift 0.008 m after 10 s (x -5 mm, y -4 mm), x within -15 mm to +7 mm during the run;
heading change 1.0°. Over 7 runs of this method (2 after a cold restart) the drift is 0.008 to 0.013 m and the heading change -0.8° to +1.0°
(`results/4.03_fix_run1..10.json`). The same gait with a constant command drifted 0.378 m, about -0.04 m/s, with heading change -0.8°.

**Acceptance.** At least 15 lift-offs per foot: passed (20). Drift ≤ 0.10 m: passed (0.008 m). Heading ≤ 5°: passed (1.0°).

**Failure analysis.** The open-loop version stepped correctly but drifted 0.378 m backwards. The creep is constant and independent of the command: an open-loop sweep of 10 s each gave

| vx command | x at end | fitted speed | speed - command |
|---|---|---|---|
| 0.001 | -0.392 m | -0.0399 m/s | -0.0409 |
| 0.020 | -0.208 m | -0.0212 | -0.0412 |
| 0.040 | -0.016 m | -0.0022 | -0.0422 |
| 0.060 | +0.217 m | +0.0206 | -0.0394 |

so $v = v_x^\text{cmd} - 0.041$ m/s (`results/4.03_probe_*.npz`). The 0.25 mm stroke is not the source, and the earlier guess of a swing path that is asymmetric front to back does not
fit: in `trajectory_planner.h` the x control points scale with `step_length / 0.4`, so they are almost zero at this stroke. Which contact effect makes the creep is not proved (my inference: the 0.01 m
`stance_depth` push and the 0.04 m swing lift load and unload the legs and push the trunk back at touchdown).

#### What changed and why

*Intuition.* The robot stands on a treadmill that runs backwards at 4 cm/s and is asked to step on the spot. It has to step forward at exactly the treadmill speed and watch where it is to
remove what it got wrong.

*Derivation.* Model the trunk position in the start frame as the integral of the command plus a creep $b$ (m/s): $\dot x = v_x - b$. With $v_x \approx 0$, $x(t) = -b\,t$, so in $T = 10$ s the drift
is $0.041 \times 10 = 0.41$ m (measured 0.378 to 0.392 m). Feed-forward alone, $v_x = \hat b$, gives $\dot x = \hat b - b =: e_b$ and $x(t) = e_b t$, small but unbounded. Add proportional feedback
$v_x = \hat b - k_p x$:
$$\dot x = -k_p x + e_b \;\Rightarrow\; x(t) = \frac{e_b}{k_p}\left(1 - e^{-k_p t}\right), \qquad x_\infty = \frac{e_b}{k_p}.$$
Without feed-forward ($\hat b = 0$) it settles at $-b/k_p$. Choose $1/k_p$ longer than the stride period $T_s = 0.5$ s, because CHAMP changes its stroke once per stride and the trunk speed fluctuates inside a
stride: $k_p = 0.5$ 1/s gives 2 s. The heading uses the same law. The heading term was added because with x only the end heading ranged from -2.3° to +3.3° in three runs.

*Worked example.* $b = 0.0409$ m/s. Open loop: $0.0409 \times 10 = 0.41$ m. Feedback only: $-0.0409 / 0.5 = -0.082$ m; measured -0.077 m (mean for $t > 8$ s, one run). Feed-forward only ($k_p = 0$): +0.007 m at the end,
which needs the offset to stay as calibrated. Both: a residual $e_b = 0.002$ m/s gives $0.002 / 0.5 = 4$ mm; measured x within -15 mm to +7 mm. The stroke at 0.041 m/s is about 10 mm, so the feet still step on the spot.

*What I saw.* The sweep over the command showed slope 1 and a fixed offset, which turned the problem into a calibration. The x-only version passed 3 of 3 but left the heading at -2.3° to +3.3°; the 7 runs of the final
version end between -0.8° and +1.0°. In run 8 the heading reached 4.4° during the run and came back to -0.08°.

*Pitfalls.* A command of exactly 0 makes CHAMP stop stepping (`step_length == 0` returns early in `trajectory_planner.h`), so keep $|v_x| \ge 0.001$ m/s. The creep belongs to this gait, floor and simulator:
re-measure it if stance duration, stance depth, swing height or friction change. Check the sign of the feedback: a wrong sign doubles the drift and gives no error message. Read the plot as well as the number,
because acceptance checks the end heading and the heading can pass 4° in between. Feeding back ground truth is valid in simulation only; later stages replace `/odom_gt` with estimated odometry, whose drift then sets the floor of this loop.

*Expert notes.* The model ignores the speed ripple inside a stride and any dependence of $b$ on load or pitch; the four offsets agree within 0.003 m/s from 0.001 to 0.06 m/s, so it is adequate here. On hardware the offset shows up as foot slip
and leg asymmetry and changes with the floor, so $b$ is estimated online (an integral term, or foot-kinematics estimation in stage 7). A P law leaves the steady error $e_b / k_p$; an integral term removes it but can oscillate if its gain is large
against the 0.5 s stride delay.

**Next task.** 4.04 adds a forward command and meets the same creep (about -0.04 m/s), so its distance error has the same source.

### 4.04 Walk 0.5 m

**Objective.** Walk 0.5 m forward on a timed command and measure distance and lateral deviation.

**Prerequisites.** 4.02.

**Theory.** Open loop: duration $t = d / v = 0.5 / 0.2 = 2.5$ s. Along-track $a = \mathbf p \cdot \mathbf u$ and
cross-track $c = |\mathbf p \times \mathbf u|$ for the commanded direction $\mathbf u$.

**Implementation.** `translation('4.04')`: `vx = 0.2` m/s for 2.5 s, then 2 s of zeros (the coast is counted).

**Execution.** `python3 run.py 4.04`

**Demonstration.**

![Ground-truth paths of 4.04 to 4.08 in the start frame with the commanded lines dotted](figures/4-04_translations.png)

**Measurement.** 0.431 m (86 % of 0.5 m); largest cross-track 16 mm; heading change 0.7°.

**Acceptance.** Distance 70-130 %, cross-track ≤ 10 % of the distance, heading ≤ 5°: verified.

**Failure analysis.** The 14 % shortfall is the start-up hold (0.125 s with no motion) plus a steady speed below the
command: 0.185 m/s for 0.2 m/s in the open-loop sweeps of 4.14 (mean of three, `results/4.14_before.json`).

**Next task.** 4.05 doubles the distance.

### 4.05 Walk 1 m

**Objective.** As 4.04, over 1 m.

**Prerequisites.** 4.04.

**Theory.** As 4.04, $t = 5$ s.

**Implementation.** `translation('4.05')`.

**Execution.** `python3 run.py 4.05`

**Demonstration.** Same figure as 4.04, the purple line.

**Measurement.** 0.926 m (93 %); cross-track 13 mm; heading 0.3°.

**Acceptance.** As 4.04: verified.

**Failure analysis.** The ratio improves from 86 % to 93 % because the fixed start-up loss is a smaller share of a longer walk.

**Next task.** 4.06 reverses the command.

### 4.06 Walk backward

**Objective.** Walk 0.5 m backwards.

**Prerequisites.** 4.04.

**Theory.** As 4.04 with $\mathbf u = (-1, 0)$.

**Implementation.** `translation('4.06')`: `vx = -0.2` m/s for 2.5 s.

**Execution.** `python3 run.py 4.06`

**Demonstration.** Same figure as 4.04, the orange line.

**Measurement.** 0.603 m (121 %); cross-track 18 mm; heading -0.9°.

**Acceptance.** As 4.04: verified.

**Failure analysis.** Backwards overshoots and forwards falls short by similar amounts: the backward drift of 4.03 adds to a
backward command and subtracts from a forward one. Chapter 7 measured 130 % backwards over a longer window.

**Next task.** 4.07 walks sideways.

### 4.07 Walk sideways

**Objective.** Walk 0.5 m to the left.

**Prerequisites.** 4.04.

**Theory.** As 4.04 with $\mathbf u = (0, 1)$; `vy` is clipped at 0.25 m/s, 0.2 m/s is inside. The sideways gait leaks a backward speed of about 0.05 m/s (below), so a forward feed-forward $v_x^\text{ff} = -x_\text{end}^{(0)} / (g\,T)$
is added, with $x_\text{end}^{(0)}$ the x error of an uncompensated walk, $T = 2.5$ s and $g = 0.863$ the forward gain 4.04 measured (`results/4.04.json`).

**Implementation.** `translation('4.07')` calls `fix_4_07.task`: one walk with `vx = 0` reads the x error and gives a first `vx_ff`; a second walk with it gives the residual, which is subtracted once more; then three scored walks with
`vy = 0.2` m/s and the final `vx_ff` for 2.5 s. Nothing is hand-tuned, and the value moves between sessions.

**Execution.** `python3 run.py 4.07`

**Demonstration.**

![Paths of the uncompensated walk and three compensated walks in the start frame: the uncompensated one ends 0.126 m behind the line, the others stay inside the 5 cm band](figures/4-07_fix.png)

The summary figure of 4.04 to 4.08 (`figures/4-04_translations.png`) has the green line.

**Measurement.** Three sessions, each on a fresh stack. Uncompensated (`vx = 0`): 0.509 m left (first run); cross-track 0.116 to 0.130 m (ratio 0.23 to 0.26), x end -0.113 to -0.126 m, heading 1.2° to 2.0°.
Compensated, worst of 3 runs: `vx_ff` 0.055 m/s, cross-track 0.023 m (0.045); `vx_ff` 0.053, 0.013 m (0.027); `vx_ff` 0.049 (`run.py 4.07`), 0.014 m (0.028). Distance ratio 1.006 to 1.021, heading at most 3.5° (session 1, `results/4.07_session1.json`),
2.7° in the scored run (`results/4.07.json`).

**Acceptance.** Distance 70-130 %, cross-track ≤ 0.1 of the distance (0.05 m), heading ≤ 5°: verified, in all 9 compensated runs of the three sessions.

**Failure analysis.** The left distance was right (0.509 m) but the body drifted backwards: x end -0.113, -0.126 and -0.121 m in three uncompensated runs. The sign matches 4.03 and 4.06: the sideways gait leaks a constant backward speed of about 0.05 m/s,
so a command with only `vy` is not a straight line on this machine. The leak repeats to about 10 %, so it can be calibrated.

#### What changed and why

*Picture.* Walking sideways on a belt that slowly pulls you backwards: to stay on the line you also lean forward, a little, all the time.

*Derivation.* Model the start-frame end position under a constant command $(v_x, v_y)$ for $T$ seconds plus the coast as linear in the command:
$$x_\text{end} = (c + g\,v_x)\,T,\qquad y_\text{end} = g_y\,v_y\,T,$$
with $c$ the creep velocity [m/s] and $g$ the forward gain of the gait (4.04: $g = 0.863$). Choose $v_x$ so that $x_\text{end}=0$:
$$v_x^\text{ff} = -\frac{c}{g} = -\frac{x_\text{end}^{(0)}}{g\,T}.$$
The estimate of $c$ is noisy, so one correction on the residual $x^{(1)}_\text{end}$ is applied, $v_x^\text{ff} \leftarrow v_x^\text{ff} - x^{(1)}_\text{end}/(g\,T)$, a Newton step for a map that is linear in $v_x$. The cross-track is $\max_t |x(t)|$, so a zero end error is not enough;
it works because the drift is close to linear in time (figure).

*Worked example (run.py 4.07).* Uncompensated: $x_\text{end}=-0.126$ m, so $c=-0.0505$ m/s. First guess $v_x^\text{ff}=0.0505/0.863=0.0586$ m/s, which left $x_\text{end}=+0.021$ m; the correction gives $0.0586 - 0.021/(0.863\cdot 2.5) = 0.0487$ m/s.
With 0.0487: $x_\text{end}$ = -0.007, +0.003, -0.002 m and the worst cross-track is 0.014 m instead of 0.128 m.

*What I saw.* In session 1 the first guess 0.058 gave $x_\text{end}=+0.008$ m and the correction gave 0.055 m/s; its verification runs ended +0.020, +0.015, +0.005 m (worst cross-track 0.023 m, 4.5 % of 0.5 m). The residual spread of about 0.01 m is run-to-run gait noise.
Heading is not controlled by this fix and varied from -0.2° to 3.5° across runs. Distance stayed at 1.006 to 1.021 because a forward command does not change the lateral speed.

*Pitfalls.* The 0.049 to 0.055 m/s belongs to this robot, gait file and floor; recalibrate after any change of `gait.yaml` or stance duration (4.16 and 4.17 change it). Use the start-frame sign convention (x forward, y left): a backward leak is a negative $x_\text{end}$ and the correction is positive.
Do not calibrate on the best of several runs; verify on fresh runs. The leak depends on speed, so do not reuse $v_x^\text{ff}$ for the diagonal (4.08 closes the loop instead). The fix cancels the mean, not the noise; heading and the 0.01 m scatter need the closed loop of stage 8.
At another $T$ the model needs a separate $c(T)$.

**Next task.** 4.08 combines both axes.

### 4.08 Walk diagonally

**Objective.** Walk 0.5 m at 45°.

**Prerequisites.** 4.04, 4.07.

**Theory.** $v_x = v_y = 0.2/\sqrt2 = 0.1414$ m/s for 2.5 s along the line $u = (1,1)/\sqrt2$. Open loop this bends away from the line (below), so the command is closed on the
ground-truth pose, as derived under "What changed and why".

**Implementation.** `translation('4.08')` calls `fix_4_08.drive_cl`: the walk is closed on `/odom_gt` at 20 Hz, over the same 2.5 s window and the same line, with $k_p = 1.5$ and $k_a = 1.0$ 1/s.
`python3 fix_4_08.py KP KA N` runs the same loop with other gains.

**Execution.** `python3 run.py 4.08`

**Demonstration.** Same figure as 4.04, the red line (it is redrawn from the saved paths each time 4.04 to 4.08 run).

**Measurement.** Three scored runs: 0.498, 0.501, 0.508 m along the diagonal (ratio 1.00, 1.00, 1.02); largest cross-track 21, 24, 31 mm (ratio 0.042, 0.048, 0.062); heading change 1.2°, 0.2°, 1.2°.
Eight further runs of the controller (`results/4.08_fix.json`): cross-track 21 to 26 mm, heading -1.5° to +3.2°. The same walk open loop gave 0.452 m, 79 mm cross-track and ended at x 0.269 m, y 0.370 m
(three runs: 79, 76, 74 mm; `results/4.08_ol_*`).

**Acceptance.** Cross-track ≤ 0.1 of the distance (50 mm): verified in all 3 scored and all 8 extra runs (worst 0.062). Distance 70-130 % and heading ≤ 5°: passed.

**Failure analysis.** The open-loop path bent towards +y. The sideways command makes CHAMP slip backwards (4.07 ends 0.113 m behind its start) and the forward command loses speed at low speed (4.14, open loop),
so the x part of the diagonal falls short by 0.085 m while the y part is 0.016 m short. Open loop cannot see this; the three runs agree within 5 mm, so it is a bias and not noise. A constant gain per axis would fix one speed only.

#### What changed and why

*Derivation.* Let $u = (1,1)/\sqrt2$ be the line direction, $n = (-1,1)/\sqrt2$ its left normal, $p$ the pose in the start frame and $s$ the time since the walk began. The errors are
$$e = p\cdot n,\qquad a = p\cdot u,\qquad a^\ast(s) = v\,s,\quad v = 0.2\ \text{m/s}.$$
The commanded velocity in the start frame is
$$\dot p^\ast = \big(v + k_a(a^\ast - a)\big)u - k_p\,e\,n,$$
each term limited to 0.12 m/s, and rotated into the body frame by the measured heading $\psi$: $(v_x, v_y)^T = R(-\psi)\,\dot p^\ast$. The cross-track error obeys $\dot e = -k_p e + d$ with $d$ the
unmodelled drift (about 0.03 m/s along $-x$, so $d\cdot n \approx 0.02$ m/s); its steady value is $d/k_p = 0.02/1.5 = 13$ mm. The observed 21 to 31 mm are larger because the gait adds about 0.3 s of delay;
the loop $k_p\tau = 0.45$ stays well below 1, so it does not oscillate.

*Worked example.* Open loop, 2.5 s at 0.1414 m/s should give $(0.354, 0.354)$ m and gave $(0.269, 0.370)$ m: $a = 0.452$ m, $e = 0.071$ m to the left. With feedback the mean command was
$v_x = 0.174$, $v_y = 0.143$ m/s: the controller asked for 0.032 m/s more forward speed, which is what the sideways slip and the low-speed loss take away, and it ended at $a = 0.50$ m, $e \le 0.03$ m.

*What I saw.* 11 feedback runs all inside the limit (21 to 31 mm); the open-loop bias reproduced in 3 of 3 runs. The gains are the first values tried, not tuned further.

*Pitfalls.* Measure the error against the start frame of the walk and rotate the command by the current heading, otherwise a 3° heading drift leaks into the cross-track. Do not integrate the error: the gait lag makes an
integrator overshoot. Limit the feedback or a pose glitch becomes a velocity step the gait cannot follow. This uses the simulator's ground truth; on the real robot the odometry error enters the cross-track.

**Next task.** 4.09 turns on the spot.

### 4.09 Turn 45°

**Objective.** Turn 45° to the left on the spot.

**Prerequisites.** 4.02.

**Theory.** Open loop, $t = \theta / \omega = (\pi/4)/0.5 = 1.571$ s; heading error $e = \psi_\text{end} - \theta$. CHAMP answers a step command late and at its own rate, so the turn is closed on the IMU: stand 1 s to estimate the gyro bias, turn at 0.5 rad/s while
integrating $\hat\psi = \int(\omega_z - \hat b)\,d\tau$, and remove the command when $\hat\psi \ge \theta - \ell$ with the lead $\ell = 3.5°$ (below).

**Implementation.** `TASKS['4.09']` calls `fix_4_09.turn_4_09`: `wz = 0.5` rad/s until the integrated gyro heading reaches 41.5°, three times; the worst run is scored on ground truth, not on the gyro. The loop has a timeout of 2.5 times the nominal time.
`python3 fix_4_09.py [--lead DEG] [--n N]` is the calibration run. The open-loop version is `run.turn` (still used by 4.10; the open-loop runs of 4.09 are kept in `results/4.09_openloop*.npz`).

**Execution.** `python3 run.py 4.09`

**Demonstration.**

![Heading against time for three open-loop runs and three gyro-feedback runs of the 45 degree turn, with the target dotted and a band of 5 degrees](figures/4-09_turn_feedback.png)

The heading curves of 4.09 to 4.11 are in `figures/4-09_turns.png`.

**Measurement.** Open loop (three runs): 38.8°, 38.3°, 40.2°, errors -6.2°, -6.7°, -4.8°, trunk moved 64 to 70 mm. With the gyro stop, five scored sets of three runs: the worst error of each set was +1.87°, +0.97°, -2.08°, +0.42°, -0.46°, so |e| ≤ 2.08° over 15 runs; trunk drift 0.063 to 0.083 m (the last set, `results/4.09.json`: +0.19°, -0.46°, +0.39°, drift 0.073 to 0.076 m).
In 8 runs the heading started to move 0.28 to 0.29 s after the command and turned at 27 to 36 deg/s between 0.5 s and 1.0 s after the start. Calibration of the lead: 0° gave +1.5° to +2.8° (4 runs, all overshoot), 2.0° gave +0.1° to +2.9° (6 runs), 3.5° gave -1.35° to +1.60° (8 runs).

**Acceptance.** $|e| \le 5°$: verified (worst 2.08° in 15 runs). Drift ≤ 0.15 m: passed (largest 0.083 m). The thresholds did not change.

**Failure analysis.** The open-loop turn failed (-6.7° worst of three, two of three over the limit) because CHAMP starts turning 0.29 s late (8.3° at 0.5 rad/s) and then turns at a rate between 27 and 36 deg/s. The rest of the commanded angle is mostly recovered
by a rate above 0.5 rad/s and about 2.5° of coast after the command stops; the net loss is 5° to 7° and its spread comes from the rate. Over five runs each turn loses about 6° whatever its length (45°: -4.8° to -6.7°; 90°: -5.0° to -7.7°; 180°: -4.9° to -9.7°),
so no open-loop time constant fixes it: a constant offset leaves the spread of about 2°. The heading has to be measured. The remaining risk is that the lead (3.5°) is a calibration of this gait and turn rate.

#### What changed and why

*Picture.* Asking for "0.5 rad/s for 1.571 s" is like asking a driver to hold the wheel for a set time: the car answers late and with its own speed. Looking at the compass and stopping at the right angle is more reliable than counting seconds.

*Derivation.* Model the response as a dead time $t_d$, an effective rate $\omega_e$ and a coast $c$ after the command stops, with the command on for $T$:
$$\psi_\text{end} = \omega_e\,(T - t_d) + c,\qquad e = (\omega_e-\omega_c)\,T - \omega_e t_d + c .$$
The dead time contributes a constant ($-0.29\ \text{s}\times 0.5\ \text{rad/s} = -8.3°$), the rate error varies from run to run, the coast is positive. The gyro measures $\dot\psi + b$; estimate $b$ as the mean of the standing phase. Remove the command at the first time $\hat\psi \ge \theta - \ell$, with the lead
$\ell = c + \omega_e\,\Delta t$ equal to the angle gained after the command is removed, $\Delta t = 0.05$ s being the command tick. The end heading is then $\theta$ independent of $t_d$ and $\omega_e$; what remains is the variation of $c$ and of the check overshoot. $\ell$ = mean coast 2.5° (14 calibration runs,
final ground-truth heading minus gyro heading at the stop) plus 0.05 s × about 30 deg/s = 1.5°, rounded down to 3.5°.

*Worked example.* Target 45° = 0.785 rad. Open loop: first motion at 0.29 s and about 31 deg/s over the moving time give $\approx 31\times(1.571-0.29) = 40°$ plus the coast, so 38° to 40°; measured 38.3° to 40.2°. Feedback: the command stopped at 1.70 to 1.75 s (set 4) when $\hat\psi \ge 41.5°$ and the robot coasted to about 45°.
The turn takes 1.7 s instead of 1.57 s because it is made at the real rate.

*What I saw.* With lead 0 every run overshot, because the stop acts only after the gyro check and the robot coasts. Ground truth and gyro agreed to about 1° at the stop. The gyro bias measured while standing was -0.007 to +0.010 rad/s; uncorrected, 0.005 rad/s over the 2 s of the turn adds 0.6°.
The remaining error of about 1° is not a controller limit: it is the leg phase when the command ends, which changes the coast by 1.5° to 4.8°.

*Pitfalls.* Scoring on the signal you control with hides a gyro scale error: score on ground truth. Estimate the bias while standing, not turning. Integrate on the IMU stamps, not the loop time. Always give the loop a timeout so a stuck robot does not turn forever. The lead is a calibration of this gait at this rate;
re-measure it if the gait changes. Gyro integration drifts, so this suits short turns; for long manoeuvres use an estimator (stage 7).

**Next task.** 4.10.

### 4.10 Turn 90°

**Objective.** Turn 90° on the spot.

**Prerequisites.** 4.09.

**Theory.** $t = 3.142$ s.

**Implementation.** `turn('4.10')`.

**Execution.** `python3 run.py 4.10`

**Demonstration.** Same figure as 4.09.

**Measurement.** Three runs: 85.0°, 83.3°, 84.9°, so errors of -5.0°, -6.7°, -5.1° (mean -5.6°); drift 0.109 to 0.125 m.

**Acceptance.** $|e| \le 9°$, drift ≤ 0.15 m: verified (worst -6.7°, 0.125 m).

**Failure analysis.** Same start-up loss as 4.09. The pass is narrow: over five runs the error reached -7.7°, so the margin to
the 9° limit is about 1.3°, and the drift margin is 25 mm. Expect an occasional run to fail.

**Next task.** 4.11.

### 4.11 Turn 180°

**Objective.** Turn round on the spot.

**Prerequisites.** 4.10.

**Theory.** $t = 6.283$ s at 0.5 rad/s. While the gait turns, the trunk is not the centre of rotation: with the rotation centre $\mathbf c$ and the trunk centre $\mathbf p$ in the body frame, $\mathbf r = \mathbf p - \mathbf c$ fixed,
the trunk moves at $\mathbf v_b = \omega\,\hat z \times \mathbf r = \omega\,(-r_y, r_x)$ in the body frame. In the world this vector turns with the robot, so the trunk walks round a circle of radius $|\mathbf r| = |\mathbf v_b|/\omega$ and ends a half turn later $2|\mathbf r|$ from the start.
The command adds $\mathbf u = -\mathbf v_b / g$, where $g$ is the gait's speed gain.

**Implementation.** `turn('4.11')`: `wz = 0.5` rad/s for 6.283 s with the body-frame feed-forward $(v_x, v_y) = (0.0393, 0.0036)$ m/s from `params/4.11_turn_ff.json`, three times; the worst run is scored.
`python3 fix_4_11.py calib` rewrites the constants: it turns 180° three times and each time adds the negative of the measured body velocity to the command.

**Execution.** `python3 run.py 4.11`

**Demonstration.**

![Trunk path and heading of the three open-loop runs (red, a half circle of 17 cm) and the three runs with the feed-forward (blue, a blob of 3 cm)](figures/4-11_fix.png)

The heading curves of 4.09 to 4.11 are in `figures/4-09_turns.png`.

**Measurement.** Before the fix, three runs: 171.1°, 174.4°, 170.3° (errors -8.9°, -5.6°, -9.7°, mean -8.1°), trunk drift 0.163, 0.174, 0.170 m (`results/4.11_openloop.json`). Averaged over the turning part (from 2 s to the end of the command) the trunk moved in the body frame at
(-0.0405, -0.0124), (-0.0407, -0.0106), (-0.0396, -0.0089) m/s while turning at 0.47 to 0.49 rad/s. Calibration, body velocity (-0.0417, -0.0057) → (+0.0023, +0.0023) → (+0.0002, -0.0002) m/s and drift 0.167 → 0.040 → 0.026 m.
With the final command, `run.py 4.11`: errors -4.5°, -6.2°, -5.9° (final heading 173.8° to 175.5°), drift 0.029, 0.036, 0.029 m. Ten further runs in two fresh sessions (`results/4.11_fix.json`, `4.11_fix_session1.json`): errors -1.8° to -7.3°, drift 0.019 to 0.033 m.

**Acceptance.** $|e| \le 18°$ and drift ≤ 0.15 m: verified (worst -6.2° and 0.036 m; worst of the 13 runs -7.3° and 0.036 m).

**Failure analysis.** The drift was not noise and did not grow with a mistake in the turn rate: the trunk walked half of a circle of radius about 8 cm because the gait turns about a point beside the trunk. The heading error was never the problem (inside 18° in all three runs).
The fix does not change it: the mean error is -5.5° over the three scored runs and -4.7° over the ten earlier ones against -8.1° before, a difference within the run-to-run spread, so I do not claim an improvement. The loss of about 5° at start-up is the cause explained in 4.09.

#### What changed and why

*Picture.* Hold a pencil by its tip and turn your hand: the pencil spins but its middle also swings round the tip. The gait spins the robot about a point that is not the trunk centre, so the trunk centre travels on a small circle.

*Derivation.* To keep $\mathbf p$ still the commanded body-frame velocity must be $\mathbf u$ with $g\,\mathbf u + \mathbf v_b = 0$. The gain $g$ is not known at 0.04 m/s (4.14 measured 0.925 at 0.2 m/s), so iterate $\mathbf u_{k+1} = \mathbf u_k - \mathbf v_{b,k}$, with $\mathbf v_{b,k}$ the residual measured with $\mathbf u_k$ applied;
the error shrinks by $|1-g|$ per pass. Units: m/s divided by rad/s gives m.

*Worked example.* $\mathbf v_b = (-0.0417, -0.0057)$ m/s at $\omega = 0.481$ rad/s gives $r_y = -v_{b,x}/\omega = 0.087$ m and $r_x = v_{b,y}/\omega = -0.012$ m: the rotation centre is about 8.7 cm to the right of the trunk and 1 cm behind it ($|\mathbf r| = 0.088$ m).
A half turn moves the trunk $2 \times 0.088 = 0.175$ m; measured 0.163 to 0.174 m. Applying $\mathbf u = (0.0417, 0.0057)$ changed $\mathbf v_b$ by $(+0.0440, +0.0080)$, so $g = 1.05$ at this speed and the residual was $(+0.0023, +0.0023)$ m/s; the second update gave $(0.0393, 0.0036)$ and a residual of 0.0002 m/s,
under 2 mm over the 7.5 s of motion.

*What I saw.* Fitting a circle to the old position tracks of 4.09 to 4.11 gave a different centre for each turn length, because the constant velocity is in the body frame and the world path is a spiral. Averaging the world displacement rotated into the body frame gave a constant, (-0.040, -0.010) m/s, in all five old runs, which pointed to the cause.
With the fix the track collapses from a 17 cm half circle to a 2 to 4 cm blob. A second stack restart gave the same pass with the same constants.

*Pitfalls.* Measure the drift in the body frame, not the start frame, or the circle hides the constant. The constants belong to this gait, speed and turn rate: they scale with $\omega$, and a change in `gait.yaml` (4.16, 4.17) moves the rotation centre, so re-run `calib`. The correction is open loop: slip or a different floor leaves a residual.
Sign: body $y$ is left and $v_{b,x} = -\omega r_y$, so a negative $v_{b,x}$ (trunk drifting backwards) means $r_y>0$, the trunk is left of the rotation centre. The same drift exists in 4.09 and 4.10 (on 4.10: (-0.0398, -0.0097) m/s) but their heading errors have a different cause, so they were not changed.
A turn on the spot that does not move the base is what planners assume at a waypoint; a 17 cm walk-off would show up in later stages as localisation error or a collision margin.

**Next task.** 4.12 combines walking and turning.

### 4.12 Walk a curve

**Objective.** Walk a quarter circle.

**Prerequisites.** 4.04, 4.10.

**Theory.** $v = 0.2$ m/s and $\omega = 0.3$ rad/s give a circle of radius $r = v/\omega = 0.667$ m; a quarter circle takes $T = \pi/(2\omega) = 5.236$ s and ends at $(r, r)$ with heading 90°.
The deviation of a point is its distance from the circle through the start, $e = \lVert p - c\rVert - r$ with $c = (0, r)$.

**Implementation.** `t412` calls `fix_4_12`. Calibration first: two rounds of five quarter circles; each round measures the achieved speed $v_a$ and yaw rate $\omega_a$ from the start and end pose and rescales
the command by $V/v_a$ and $W/\omega_a$. Then five scored walks at the corrected command (about 0.225 m/s, 0.30 rad/s; the last values are in `params/4.12_curve_gain.yaml`). The two uncorrected walks of round 0 are the in-session "before".
The target (r = 0.667 m, 5.236 s) and the thresholds are the same.

**Execution.** `python3 run.py 4.12`

**Demonstration.**

![Commanded arc and five walked paths with the corrected command, bunched just inside the arc and ending near (0.667, 0.667)](figures/4-12_curve.png)

**Measurement.** First round (command 0.2 m/s, 0.3 rad/s): advance 0.167 to 0.168 m/s, turn 0.295 to 0.298 rad/s (four sessions). Second round (command about 0.238, 0.30): 0.211 to 0.213 m/s. Final command vx 0.2245 to 0.2255 m/s,
wz 0.297 to 0.304 rad/s. Four fresh sessions with five scored walks each: largest deviation from the arc 4.5, 5.3, 5.8, 8.7 cm per session. Over the 20 walks the deviation averaged 4.2 cm (standard deviation 1.4 cm),
the end heading error averaged +2.0° (standard deviation 1.9°, largest 5.4°), achieved speed 0.197 m/s (standard deviation 0.002) and yaw rate 0.298 rad/s (standard deviation 0.006).
The uncorrected command in the same sessions gave 10.4 to 14.3 cm (`uncorrected_max_deviation_m` in `results/4.12_v4session*.json`); the earlier runs in this README gave 10.8 to 12.7 cm and 6.2 to 8.9 cm.

**Acceptance.** Deviation ≤ 0.10 m: verified (8.7 cm, worst of 20 walks). End heading ≤ 10°: passed (5.4°).

**Failure analysis.** The failure was the command, not the test. The walk advances at 0.167 to 0.168 m/s (chord measure, four sessions) instead of 0.2, so the circle has radius 0.56 m instead of 0.667 m and the end lies 9.7 cm
inside the arc. The earlier explanation blamed 0.185 m/s from 4.14 (4.8 cm) and left "the rest" open. 4.14 measures a straight walk after the start-up, while the curve includes the start-up of the trot and the walk is slower while it
turns. What is left after calibration is run-to-run scatter, mainly in the yaw rate (standard deviation 0.006 rad/s, 2 %): the deviation correlates with |end heading error| at 0.74. A 2 % yaw-rate error is 1.8° over the quarter circle and
moves the path about 2 cm. An open-loop command cannot remove that; task 8.07 does.

#### What changed and why

*Intuition.* The robot is told to go at 0.2 m/s and turn at 0.3 rad/s and does a little less. The circle comes out smaller because the radius is the ratio of the two. Measure what the robot did on this curve, scale the command, measure again.

*Derivation.* With constant $v$ and $\omega$ the planar kinematics integrate to $x = \tfrac{v}{\omega}\sin\omega t$, $y = \tfrac{v}{\omega}(1-\cos\omega t)$, $\psi = \omega t$. If the walk has $v_a = g_v v$ and $\omega_a = g_\omega\omega$ it draws $r_a = g_v v/(g_\omega\omega)$ and ends at $(r_a, r_a)$:
$$e_\text{end} = \sqrt{r_a^2 + (r_a - r)^2} - r \approx r_a - r .$$
One per cent of speed or of yaw rate is 0.7 cm. The achieved rates come from the two end poses: $\omega_a = \Delta\psi/T$; a chord $c = 2R\sin(\Delta\psi/2)$ gives $R = c / (2\sin(\Delta\psi/2))$ and $v_a = R\,\omega_a$.
The chord is used, not the summed path length, because the trot sways: the sum counted the sway as distance (0.198 against 0.193 m/s on the same run, `results/4.12_x3.npz`). The gain rises with speed (4.14), so one rescaling is not enough.
Write $v_a = h(v_c)$ and iterate $v_{k+1} = v_k V / h(v_k)$. Near the fixed point the map has slope $1 - v^* h'(v^*)/V$. Two rounds gave $h(0.2) = 0.168$ and $h(0.2375) = 0.2115$, so $h' \approx 1.16$ and the slope is $1 - 0.225\cdot 1.16/0.2 = -0.31$:
the iteration converges, alternating in sign, and each round shrinks the error to a third. After two rounds the command is 0.2245 and the achieved speed 0.197, 1.5 % low (about 1 cm).

*Worked example.* Nominal command: $v_a = 0.168$ m/s, $\omega_a = 0.298$ rad/s, so $r_a = 0.564$ m and $e_\text{end} = \sqrt{0.564^2 + 0.103^2} - 0.667 = -0.097$ m, 9.7 cm inside, as in the old runs (10.8 to 15.7 cm with the sway on top).
Corrected command 0.2245 m/s, 0.304 rad/s gives $v_a = 0.197$, $\omega_a = 0.298$, $r_a = 0.661$ m, so the end error from the radius is about -0.6 cm. The 4.2 cm mean maximum is the sway and the start-up of the trot, which a constant-command arc cannot remove.

*What I saw.* Correcting both gains from two runs per round failed in one of three sessions: it measured 0.292 rad/s from two runs, raised wz to 0.314 and the walks over-turned (end heading error +9° to +11°, 10.4 cm). A correction estimated from fewer runs than its own size is noise.
Correcting only vx left the yaw error at +3° to +5° because the yaw rate rises by about 0.004 rad/s when the speed goes from 0.2 to 0.225 m/s, and one session in eight failed (10.7 cm). The final method corrects both from five runs per round and measures the yaw rate at the corrected speed: 4 of 4 sessions pass.
Two of six attempts to start the stack in the last series timed out waiting for Gazebo; I discarded the stale result file and re-ran.

*Pitfalls.* Measure the gain on the same motion you score: the 0.185 m/s of the straight walk is 10 % above the 0.168 m/s over this curve. Do not use summed path length as distance. A gain from one or two runs can be worse than none: compare the correction with the run-to-run
standard deviation first. The channels are coupled (vx changes the yaw rate), so calibrate at the final operating point. The calibration belongs to the session and moves by several per cent with the gait or floor. A healthy plot has the five paths bunched just inside the dotted arc, all ending near (0.667, 0.667); a broken one has paths fanning in heading.

*Expert notes.* The calibration is feed-forward and open-loop: it fixes the mean, not the scatter. On hardware the gains depend on floor friction, battery and payload, and the command-to-speed map has a dead zone at low speed (4.14: 81 % loss at 0.05 m/s), so a lookup table over speed and
curvature is the next step; the robust version closes the loop on odometry (tasks 7.x, 8.07). The gains here use ground-truth pose; on the real robot the chord measure works with leg or lidar odometry, with their own drift.

**Next task.** 4.13 steps the speed.

### 4.13 Accelerate and decelerate

**Objective.** Measure how fast the trunk speed follows a step in the command.

**Prerequisites.** 4.04.

**Theory.** Speed over a sliding window of one stride (0.5 s), so the trot's bounce averages out. The window alone turns an
ideal step into a ramp with a 10-90 % time of $0.8 \times 0.5 = 0.4$ s (`tests/test_gait.py`).

**Implementation.** `t413`: `vx` 0 → 0.3 m/s for 5 s → 0.

**Execution.** `python3 run.py 4.13`

**Demonstration.**

![Commanded step and the windowed ground-truth speed, which overshoots to 0.33 m/s and settles near 0.30 m/s](figures/4-13_accel.png)

**Measurement.** Rise 0.36 s, fall 0.39 s; steady speed 0.298 m/s (99 %); 10 % reached 0.08 s after the command.

**Acceptance.** Rise ≤ 1.5 s, fall ≤ 1.0 s, steady speed 90-110 %: verified.

**Failure analysis.** Both times are at the resolution of the window: the gait reaches speed within one stride and stops within
one. The overshoot to 0.33 m/s is the first strides; `leg_controller.h` clips the command and does not ramp it.

**Next task.** 4.14 repeats the measurement at six speeds.

### 4.14 Different speeds

**Objective.** Make the robot walk at 0.05 to 0.30 m/s and measure the speed tracking error.

**Prerequisites.** 4.13.

**Theory.** Error $= (v - v_\text{cmd})/v_\text{cmd}$. The speed $v$ comes from the last 4 s of each 6 s step: the ground-truth
displacement $\Delta\mathbf p$ projected on the mean heading $\bar\psi$ of those 4 s, $v = \Delta\mathbf p \cdot
(\cos\bar\psi, \sin\bar\psi) / \Delta t$. It keeps its sign, so a backward creep counts as negative progress. The gait is not a unit-gain actuator, so the command is
$u = \mathrm{clip}(u_\text{ff}(v_\text{ref}) + K_p e + I,\ 0,\ 0.3)$ with $e = v_\text{ref} - \hat v$, $\dot I = K_i e$, $|I| \le 0.1$ m/s, $K_p = 0.3$, $K_i = 0.6$ 1/s, where $u_\text{ff}$ inverts the measured open-loop map.

**Implementation.** `t414` calls `fix_4_14`: `vx` 0.05, 0.10, … 0.30 m/s, 6 s each, three sweeps; `gait.heading_speed`. $u_\text{ff}$ is the linear interpolation of the command over the mean open-loop speeds of the six steps (`params/4.14_ff.json`,
from `results/4.14_before.json`): 0.0854, 0.1277, 0.1698, 0.2132, 0.2573, 0.2971 m/s for the six references. $\hat v$ is the signed displacement over the last 1.0 s of `/odom_gt` along the mean heading of that window, the estimator that scores the task. $I$ is cleared at each new reference.
The worst error is scored. After a change of `stance_duration`, `odom_scaler` or the gait parameters rebuild the table from fresh open-loop sweeps.

**Execution.** `python3 run.py 4.14`

**Demonstration.**

![Measured speed of three sweeps against command with the feed-forward and PI loop, on the diagonal at every step; the open-loop speeds before are marked far below it at 0.05 and 0.1](figures/4-14_speeds.png)

**Measurement.** Four invocations of `run.py 4.14` (12 sweeps, two on fresh stacks, `results/4.14_final1..4.json`):

| Command [m/s] | 0.05 | 0.10 | 0.15 | 0.20 | 0.25 | 0.30 |
|---|---|---|---|---|---|---|
| Error, mean of 12 sweeps | +4.0 % | +1.1 % | -0.0 % | +1.0 % | +1.2 % | +0.5 % |
| Error, range | +0.9 to +6.8 % | -1.2 to +2.8 % | -2.1 to +2.1 % | -1.3 to +3.3 % | +0.2 to +2.7 % | -1.2 to +1.9 % |

Worst error per invocation 6.82, 4.59, 6.54, 5.98 %. A fifth invocation after the code was wired into `run.py` (`results/4.14.json`, a fresh stack) gave 9.05 % at 0.05 m/s in its first sweep (+9.0, +3.8, +2.6 % over the three) and at most 4.1 % at the other speeds. Mean heading of the 4 s windows -3.0° to +3.4°. Open loop (`results/4.14_before.json`, three sweeps): speed 0.009, 0.067, 0.127, 0.185, 0.241, 0.304 m/s, errors -81, -33, -15, -7, -4, +1 % (mean), worst 84.9 %,
-85 to -74 % at 0.05 m/s. Two earlier single open-loop sweeps gave -97, -43, -24, -12, -2, +2 % and -92, -39, -22, -7, -4, +2 %, and the heading of those drifted to -38° and -29° by the 0.30 m/s step, which is why the speed is measured along each window's own heading
(start-frame x would count only cos 38° = 79 % of the motion).

**Acceptance.** Error within 20 % at every speed: verified, 5 of 5 invocations, worst 9.05 % of 15 sweeps (open loop 84.9 %).

**Failure analysis.** The open-loop gait delivers 0.009 m/s for 0.05 m/s because the trunk creeps backwards at about 0.04 to 0.05 m/s whatever is commanded, the same creep as 4.03 and 4.07. Above 0.1 m/s the speed follows $v \approx 1.18\,u - 0.052$; below it the map is flatter.
Chapter 7 measured the same shape (63 % at 0.1 m/s). At 0.05 m/s the commanded stroke is 12.5 mm and the creep takes all of it. Single open-loop sweeps also differed by up to 23 points at 0.05 m/s (-74 % to -97 %). The loss is 0.040 m/s at 0.05 m/s, 0.033 at 0.10, 0.015 at 0.20 and about zero at 0.30 m/s.
At 0.30 m/s the command saturates at `max_linear_velocity_x` = 0.3 m/s (mean command 0.300 m/s for 0.299 m/s measured), so 0.30 m/s is the top of what can be tracked.

#### What changed and why

*Intuition.* The command is a request, not a speed. The legs have a fixed small backward push (creep) that the command first has to cancel; at 0.05 m/s that is the whole command. So I measure once what the robot does for each command, ask for the command that gives the speed I want,
and add a slow correction on the measured speed because the map drifts between sessions.

*Derivation.* Model the stack as a static map plus lag, $v(t) = f(u(t - \tau))$ with $f$ monotone. For $u \ge 0.1$ m/s
$$f(u) \approx K u - b,\qquad K = \frac{0.3036 - 0.0667}{0.30 - 0.10} = 1.18,\quad b = 1.18\cdot 0.10 - 0.0667 = 0.052\ \text{m/s}.$$
The feed-forward is the piecewise-linear inverse,
$$u_\text{ff}(v_\text{ref}) = u_i + (u_{i+1} - u_i)\,\frac{v_\text{ref} - \bar v_i}{\bar v_{i+1} - \bar v_i},\qquad \bar v_i \le v_\text{ref} \le \bar v_{i+1}.$$
The steady state of $u = u_\text{ff} + K_p e + I$, $\dot I = K_i e$ needs $e = 0$, so the loop reaches $v_\text{ref}$ whatever the constant error of the map, while $|I| \le 0.1$ m/s covers it. The estimate $\hat v$ needs a window $W$ of at least one stride (0.5 s), or it reads the speed ripple inside a stride as signal; $W = 1.0$ s costs 0.5 s of average delay,
so $K_i \lesssim 1/(K(\tau + W/2)) \approx 0.8$ 1/s with $\tau + W/2 \approx 1$ s. $K_i = 0.6$ 1/s sits just below it.

*Worked example (0.05 m/s).* Open loop: command 0.05 → 0.0095 m/s (-81 %). Feed-forward: $u_\text{ff}(0.05) = 0.05 + 0.05\,(0.05 - 0.0095)/(0.0667 - 0.0095) = 0.0854$ m/s. With this command alone the speed was 0.0456 to 0.0511 m/s over two sessions (worst -8.8 %, `results/4.14_ffonly*.json`).
With the loop on, the last-4 s speed in the 12 sweeps was 0.0504 to 0.0534 m/s (+0.9 to +6.8 %) at a mean command of 0.087 m/s.

*What I saw.* One exploratory sweep (window 0.6 s) gave 2 % worst case; five repeats in the same stack gave up to 7.7 % at 0.05 m/s, always the worst step. Windows of 0.6 s and 1.0 s both leave a positive bias at 0.05 m/s (+3 to +5 % mean), so it is not the stride ripple; at an error of 2 to 3 mm/s the integrator
($\dot I = 0.6 \cdot 0.002 \approx 1$ mm/s per s) has not converged in 4 s. Feed-forward only flipped the bias to -3 to -4 %, the size of the open-loop spread between sessions. In one 0.05 m/s step the speed overshot to 0.061 m/s at 1 s and sat at 0.051 to 0.059 m/s from 2 s on. The PI loop is not clearly better than feed-forward
alone in these runs (4.6 to 6.8 % against 5.5 to 8.8 %); it stays because the open-loop map moves between sessions.

*Pitfalls.* Measure the speed along the heading, not in the start frame. Rebuild `params/4.14_ff.json` after any change of gait parameters. Do not command above `max_linear_velocity_x`; the clip hides a request you cannot fulfil and the integrator would wind up (limited to 0.1 m/s).
The loop reads `/odom_gt`; on the real robot $\hat v$ comes from leg-inertial odometry, with its own creep and noise, and the table would need a better reference (motion capture or lidar odometry). Check the result per step: the worst error is always the slowest step. The table is for the upstream gait: with the speed-scheduled gait of 4.15 the map differs.
Later stages that publish `/cmd_vel` assume the commanded speed; at 0.05 to 0.15 m/s that was wrong by 15 to 85 % and is now within 9 %.

**Next task.** 4.15 looks at the gait at the slowest and fastest step.

### 4.15 Walk-trot transition

**Objective.** Make the gait change from a walk to a trot as speed rises, and check that it does.

**Prerequisites.** 4.02.

**Theory.** A walk keeps each foot on the ground for more than half the stride (duty factor above 0.5) and lifts the feet in
a lateral sequence: phases near 0, 0.5, 0.75, 0.25 (lf, rf, lh, rh). A trot has diagonal pairs at 0 and 0.5 and a duty
factor near 0.5. The contact duty factor of CHAMP's trot is already 0.64 (4.02), so the lh phase is the clearer signal; the
test passes if the lh phase moves by more than 0.15 or the duty factor by more than 0.1. Upstream CHAMP has one trot timetable, so the task needs a second one (below).

**Implementation.** `t415` calls `fix_4_15.t415`: three sweeps of 0.05 to 0.30 m/s, 6 s per step, with the speed-scheduled gait of `champ_4_15/` (patched copies of `phase_generator.h` and `leg_controller.h`,
built into `/tmp/fix_73` by `champ_4_15/build.sh`; the repository workspace is not rebuilt). `fix_4_15.py` puts that prefix first on `AMENT_PREFIX_PATH` for the launch and restarts the stack on the upstream build afterwards.
`gait.gait_stats` runs on the 0.05 and 0.30 m/s steps of each sweep, and the check is true only if the gait changes in all three. This task no longer reuses the 4.14 run.

**Execution.** `python3 run.py 4.15` (builds the patched controller on first use, about 80 s, and restarts the stack on it, then on the upstream build when done).

**Demonstration.**

![Swing bars at 0.05 and 0.3 m/s with the scheduled gait: a lateral walk at 0.05, the diagonal trot at 0.3](figures/4-15_gait_types.png)

**Measurement.** Three sweeps with the scheduled gait. 0.05 m/s: period 1.00 s, duty factor 0.81 to 0.82, lh phase 0.73 to 0.75, rf 0.50, rh 0.24. 0.30 m/s: period 0.50 s, duty 0.64, lh phase 0.51.
Upstream CHAMP at both speeds: period 0.500 s, duty 0.64, lh phase 0.506 and 0.500. Lowest base height in any run 0.201 m (upstream 0.205 m), no fall. Two cold starts of `run.py 4.15` gave 6 sweeps, all of which change gait.
Speeds, last 4 s of each step, commands 0.05 to 0.30 m/s: 0.048, 0.112, 0.174, 0.178, 0.236, 0.299 m/s (sweep 1; the other two within 0.01 m/s) against 0.013, 0.064, 0.126, 0.184, 0.240, 0.308 for upstream CHAMP.

**Acceptance.** Pattern changes with speed (lh phase differs by more than 0.15 or duty by more than 0.1) in every one of 3 runs: verified (lh 0.22 to 0.25, duty 0.17 to 0.18). The threshold did not change. The task passes
only with `champ_4_15/` in the tree: it is a controller change, not a parameter.

**Failure analysis.** CHAMP had one gait. The leg clock offsets 0, 0.5, 0.5, 0 are constants in `phase_generator.h`, the swing time is a constant 0.25 s, and `gait.yaml` has no gait-type key, so speed changed only the stroke.
Side effect: with the schedule the open-loop speed is 0.04 / 0.11 / 0.18 / 0.18 m/s at commands 0.05 / 0.10 / 0.15 / 0.20, against 0.01 / 0.07 / 0.13 / 0.18 without it, so the speed is not monotonic across the switch.
The 4.14 speed loop was built and scored on the upstream gait and must be told the gait if both are combined.

#### What changed and why

*Intuition.* A gait is a timetable: when does each foot lift and for how long. CHAMP has one timetable, a trot, so speed only changes how far each foot reaches. A walk is the same machine on a slower timetable in which one foot at a time
is in the air. Slow walking wants this because three feet always carry the body; fast walking cannot afford the time. I added a second timetable and a rule that picks between them from the commanded speed.

*Derivation.* Let $\phi\in[0,1)$ be the stride phase of the left-front foot, $d$ the duty factor, $t_\text{sw}=0.25$ s the swing time (upstream constant, kept) and $o_i$ the phase offset of foot $i$. Foot $i$ has phase $p_i=(\phi-o_i)\bmod 1$; it is in stance if $p_i<d$ and in swing otherwise.
Since the swing lasts $(1-d)T=t_\text{sw}$,
$$T=\frac{t_\text{sw}}{1-d},\qquad t_\text{st}=dT=\frac{d\,t_\text{sw}}{1-d}.$$
Trot: $d=\tfrac12\Rightarrow T=0.5$ s, $t_\text{st}=0.25$ s, offsets $(0,\tfrac12,\tfrac12,0)$ for (lf, rf, lh, rh). Walk: at most one foot may be in the air, so the four swing windows of length $1-d$ must not overlap, $4(1-d)\le 1\Rightarrow d\ge\tfrac34$.
Take $d=\tfrac34$: $T=1.0$ s, $t_\text{st}=0.75$ s, and the lateral sequence lf, rh, rf, lh gives offsets $(0,\tfrac12,\tfrac34,\tfrac14)$. The foot moves relative to the body during stance at the body speed, so the stroke is $v\,t_\text{st}$ and
CHAMP's Raibert half-stroke is $\tfrac12 t_\text{st}v$; `leg_controller.h` now takes $t_\text{st}$ from the phase generator, otherwise the walk would take trot-sized steps and move at a third of the commanded speed.

*Switching without a jump.* A variable $w\in[0,1]$ (0 trot, 1 walk) moves at 1/(2 s); $d=d_\text{trot}+(0.75-d_\text{trot})w$, $o_\text{lh}=\tfrac12+\tfrac14w$, $o_\text{rh}=\tfrac14w$. The stride phase is integrated, $\dot\phi=1/T(w)$, so every $p_i$ is continuous and no foot target jumps.
The choice has hysteresis: walk below 0.13 m/s, trot above 0.17 m/s, otherwise keep the last gait. The band is centred on half of `max_linear_velocity_x` = 0.3 m/s; it is a design choice, not a derived number (the animal walk-trot speed at Froude number 0.3 with hip height 0.225 m is
0.81 m/s, above this robot's limit).

*Why a sway is needed.* With one foot up, the support polygon is the triangle of the other three. The feet are placed symmetrically about the body centre, so the line joining the two diagonal feet of the triangle passes through the centre of mass projection: static stability margin zero.
Without a sway the walk was broken: at 0.05 m/s the lf foot lifted 1.1 cm for 0.28 s about 0.7 s after each real swing, the median lift period was 0.73 s instead of 1.0 s and the duty factor 0.78 instead of 0.81. The body is moved to the interior side of the diagonal before each lift (swings rh, rf, lh, lf need the body left, left, right, right):
$$y_\text{body}(\phi)=A\sin(2\pi\phi)\,w,\qquad A=0.04\text{ m},$$
and every foot target is moved by $-y_\text{body}$ in the body frame. The peak lateral acceleration is $A\omega^2=0.04\,(2\pi/1\text{ s})^2=1.6$ m/s². I tried $A=0$ and $A=0.04$ m only.

*Worked example.* Command 0.05 m/s, walk: $t_\text{st}=0.75$ s, half-stroke $\tfrac12\cdot0.75\cdot0.05=1.9$ cm, stroke 3.75 cm per 1.0 s stride, so 0.0375 m/s at the foot level; measured 0.038 to 0.048 m/s. At 0.30 m/s, trot: stroke $0.25\cdot0.30=0.075$ m per 0.5 s stride;
measured 0.296 to 0.300 m/s. The duty from the clearance trace is larger than the command (0.64 for 0.5, 0.81 for 0.75) because `gait.swings` counts a swing only between a lift above 4 mm and a return below 2 mm.

*What I saw.* With the sway, all 7 sweeps gave a clean walk on the first attempt; without it they did not. At 0.05 m/s the stride is 1.0 s with rf 0.50, lh 0.74-0.75, rh 0.24, the lateral sequence. From 0.20 m/s the trot of 4.02 returns. Through the change (0.15 to 0.20 m/s command, 2 s blend) the base height stayed above 0.2 m in all 3 runs.

*Pitfalls.* The Raibert step must use the stance time in use, not the YAML value. Duty from the clearance trace is not the commanded duty; compare the same estimator in both gaits. Phases from lf lift-off need at least 2 lf lifts in the window (a 1 s stride gives 4 in 4 s).
A walk without a sway looks like a gait to the planner and like a fall to the foot sensor: check the lift list, not only the median.

*Expert notes.* CHAMP has no balance loop, so the sway is open-loop and sized by one trial; on hardware it should come from the centre-of-mass estimate and the actual support triangle. The gait follows the commanded speed, not the measured one, so a slipping robot keeps its gait.
The 2 s blend is a safety margin chosen once; a faster change needs a check on foot-ground contact at the moment of switching.

**Next task.** 4.16 changes the one timing parameter upstream CHAMP has.

### 4.16 Change step length

**Objective.** Make the stride longer through the gait parameters.

**Prerequisites.** 4.02, chapter 7 Task 5 (gait parameters are read once, at start-up).

**Theory.** Stride period $T = t_\text{stance} + 0.25$ s and stride length $L = v\,T$. `stance_duration` 0.25 → 0.35 s gives
$T$ 0.5 → 0.6 s and, at the same speed, $L$ +20 %.

**Implementation.** `params/gait.yaml` is the upstream file; `params/gait_stance035.yaml` differs in that one line. `t416`
walks at 0.2 m/s for 6 s, three times on each, restarting the simulator with `gait:=`, and measures $L$ as the distance
between successive touchdowns of the same foot.

**Execution.** `python3 run.py 4.16`, or by hand:

```bash
ros2 launch tasks/s04_basic-locomotion/launch/sim_gait.launch.py gait:=$PWD/tasks/s04_basic-locomotion/params/gait_stance035.yaml
ros2 param get /quadruped_controller_node gait.stance_duration     # Double value is: 0.35
```

**Demonstration.**

![Foot clearance over 2 s for both settings, first run of each: four swings per foot at 0.25 s, a little over three at 0.35 s](figures/4-16_step_length.png)

**Measurement.**

| `stance_duration` | Period | Stride, mean (range) of 3 | Speed, mean (range) of 3 | Peak clearance |
|---|---|---|---|---|
| 0.25 s | 0.500 s | 9.33 cm (9.28-9.36) | 0.186 m/s (0.186-0.186) | 2.1 cm |
| 0.35 s | 0.600 s | 12.25 cm (12.20-12.31) | 0.207 m/s (0.205-0.208) | 2.1 cm |

**Acceptance.** Every period within 0.03 s of the prediction, mean stride +10 % or more: verified (+31.2 %).

**Failure analysis.** The stride grew by 31 %, not 20 %, because the mean speed also rose, by 11 %: $L = v\,T$ then predicts
1.2 × 1.11 = +33 %. A re-run on a copy of this folder gave 9.3 → 12.2 cm (+30 %) with +10 % speed, so the extra growth
repeats. My inference: a longer stroke loses less to the drift of 4.03. Both mean strides equal $v\,T$ within 1.5 mm. With the
longer stance the front feet lift only about 1.2 to 1.7 cm against about 3 cm at the back (figure).

**Next task.** 4.17 changes the other gait parameter, the foot lift.

### 4.17 Change foot clearance

**Objective.** Raise the foot higher in swing through the gait parameters.

**Prerequisites.** 4.16. Chapter 7 Task 5 did the same change and measured it in `base_link` from TF.

**Theory.** The swing path peaks at `swing_height` above the stance level and the stance foot is pressed `stance_depth`
= 0.01 m below it, so the foot can rise at most `swing_height` + 0.01 m above the floor.

**Implementation.** `params/gait_swing008.yaml`: `swing_height` 0.04 → 0.08. `t417` as 4.16, scoring the mean peak clearance
of all swings in the world frame.

**Execution.** `python3 run.py 4.17`

**Demonstration.**

![lf clearance over 2 s: peaks of 1.5 to 2.6 cm at 0.04 m and about 6 cm at 0.08 m](figures/4-17_clearance.png)

**Measurement.** Mean peak clearance 2.12 cm at 0.04 m, 6.23 cm at 0.08 m: +4.11 cm for +4 cm asked. Speed 0.186 and
0.189 m/s.

**Acceptance.** Increase ≥ 3 cm and the new peak ≤ 9.5 cm: verified.

**Failure analysis.** The foot rises about 2 cm less than `swing_height` at both settings, the same gap chapter 7 found in
`base_link` (3.1 and 7.2 cm of travel). Use this gap when you choose a swing height for a step in stage 5.

**Next task.** 4.18 stops the robot mid-walk.

### 4.18 Stop during locomotion

**Objective.** Stop from 0.3 m/s and measure time and distance.

**Prerequisites.** 4.13; [project 2](../../projects/p02_teleop-and-safety/README.md) step 6.

**Theory.** The robot counts as standing once its speed over 0.5 s stays below 0.02 m/s (`measure_stop.stop_time`).

**Implementation.** Reuses p02 `measure_stop.py --topic /cmd_vel --zero`: 0.3 m/s for 4 s, one zero twist, watch 6 s.

**Execution.** `python3 run.py 4.18`

**Demonstration.**

![Speed after the last command: the zero twist stops the robot in 0.37 s, silence without the node never does, the safety node stops it in 1.25 s](figures/4-18_stops.png)

**Measurement.** `standstill 0.37 s after the last command, 0.04 m walked in that time` (p02 measured 0.38 s, 0.04 m).

**Acceptance.** ≤ 1.0 s and ≤ 0.10 m: verified.

**Failure analysis.** A zero resets the gait clock and the feet go straight to stance; the 0.04 m is the trunk rolling over its
feet.

**Next task.** 4.19 puts a person on the keys.

### 4.19 Keyboard control

**Objective.** Drive forward and turn from the keyboard through the p02 safety node.

**Prerequisites.** 4.18; project 2 steps 4-5.

**Theory.** `teleop_twist_keyboard` starts at 0.5 m/s and 1.0 rad/s; the safety node clips to 0.3 m/s and 0.5 rad/s and ramps
at 0.5 m/s² and 1.0 rad/s². Three seconds of `i` gives about 0.9 m, three of `j` about 86°, plus the coast of the dead-man
timeout after each release.

**Implementation.** `t419` starts p02 `safety_node.py`, then p02 `key_drive.py "i 3, - 3, j 3, - 3"`, which types the keys
into `teleop_twist_keyboard` on a pseudo-terminal, and records `/odom_gt`.

**Execution.** `python3 run.py 4.19`. By hand: `python3 projects/p02_teleop-and-safety/safety_node.py`, then
`ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=teleop/cmd_vel`.

**Demonstration.**

![Ground-truth path: a straight line on i, 0.75 m while the key is held and 0.28 m more in the dead-man coast after release, then a turn on the spot on j](figures/4-19_keyboard.png)

**Measurement.** `run.py 4.19 --keep`: 1.03 m forward on `i`, of which 0.75 m while the key is held and 0.28 m in the
dead-man coast after release; 96.9° on `j`; in the last second 1.8 mm and 0.03° of motion. Inside `run.py all`: 1.05 m and
97.8°.

**Acceptance.** ≥ 0.5 m, ≥ 45°, still after release: verified.

**Failure analysis.** Both exceed the 3 s estimate by the safety node's ramps. Up-ramp loss plus the coast after release
predict 0.3 × 3 − 0.3²/1 + 0.3 × 0.6 + 0.3²/1 = 1.08 m and 0.5 × 3 − 0.5²/2 + 0.5 × 0.6 + 0.5²/2 = 1.80 rad (103°),
against 1.03 m and 97° measured. Press `k` to stop on the spot.

**Next task.** 4.20 removes the keyboard altogether.

### 4.20 Disconnect the publisher

**Objective.** Show that the robot stops by itself when its command source goes silent.

**Prerequisites.** 4.19; project 2 (dead-man timeout).

**Theory.** Dead-man timeout $T = 0.6$ s then a ramp at $a = 0.5$ m/s²: $t \approx T + v/a$ plus CHAMP's own stop
(4.18), $d \approx vT + v^2/2a + 0.04$ m. With $v = 0.3$ m/s: 1.57 s and 0.31 m.

**Implementation.** `t420` runs p02 `measure_stop.py` twice with no zero at the end: straight to `/cmd_vel`, then through
`safety_node.py` on `/teleop/cmd_vel`.

**Execution.** `python3 run.py 4.20`

**Demonstration.** Same figure as 4.18.

**Measurement.** Without the node: `NOT stopped 6.0 s after the last command; walked 1.87 m since, speed at end 0.301 m/s`.
With the node: `standstill 1.25 s after the last command, 0.28 m walked in that time`.

**Acceptance.** With the node ≤ 2.0 s and ≤ 0.40 m, and without it not stopped: verified.

**Failure analysis.** The time is 0.3 s shorter than the 1.57 s predicted, as in p02: CHAMP drops below 0.02 m/s before the
ramp reaches zero (4.14 open loop: 0.05 m/s commanded gives about 0.01 m/s). Every later stage that publishes `/cmd_vel` should sit behind this node or end with
a zero.

**Next task.** Stage 8 closes the loop on `/odom` and removes most of the open-loop errors measured here.
