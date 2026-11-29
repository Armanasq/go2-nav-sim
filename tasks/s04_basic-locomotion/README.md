# Stage 4: basic locomotion

At the end of this stage you can make the Go2 take one step, trot in place, walk a set distance forwards, backwards, sideways
and diagonally, turn on the spot, follow a curve, change its stride and foot lift, stop it, drive it from the keyboard, and
know that it stops by itself when the keyboard goes away. Every motion is an open-loop `/cmd_vel` schedule sent to CHAMP. Body
motion is scored on `/odom_gt` in the start frame of the run (x forward, y left); foot motion on the true link poses from
Gazebo (`/gazebo/link_states`).

Run everything:

```bash
cd go2-nav-sim
source env.sh
cd tasks/s04_basic-locomotion
python3 -m pytest -q tests      # 7 passed, no simulator
python3 run.py all              # about 11 min; one video, so it takes the render lock
```

`run.py <id>` runs one task and writes `results/<id>.json`. It first restarts the simulator with
`launch/sim_gait.launch.py`: `sim.launch.py` plus one argument, `gait:=<gait.yaml>`, and this stage's
`worlds/flat.world` (a floor with no obstacles, a side camera on marker A, and the `gazebo_ros_state` plugin that publishes
the link poses). `run.py <id> --keep` uses the running stack instead. The thresholds in `acceptance.json` were written before
the first run and have not been changed. The turns, the curve and the speed sweep vary by a few degrees or centimetres from
run to run, so 4.09-4.12 and 4.14 run three times and the worst run is scored; 4.16 runs three times per setting and
compares the means (the `changes` entries in `acceptance.json`). Numbers below are from one `run.py all` unless stated.

| Task | Capability | Status | Key number | Where |
|---|---|---|---|---|
| 4.01 | one footstep | verified | rf and lh lift 2.2 cm or more, lf and rh stay below 1.2 mm | `run.py` |
| 4.02 | one gait cycle | failed | period 0.500 s, phases 0 / 0.50 / 0.50 / 0.01; duty factor 0.64 against 0.42-0.58 | `run.py` |
| 4.03 | walk in place | failed | 20 steps per foot, but 0.38 m backward drift in 10 s | `run.py`, video |
| 4.04 | walk 0.5 m | verified | 0.431 m (86 %), 16 mm off the line | `run.py` |
| 4.05 | walk 1 m | verified | 0.926 m (93 %), 13 mm off the line | `run.py` |
| 4.06 | walk backward | verified | 0.603 m for 0.5 m (121 %) | `run.py` |
| 4.07 | walk sideways | failed | 0.509 m left, 0.116 m backward creep | `run.py` |
| 4.08 | walk diagonally | failed | 0.452 m, 79 mm off the 45° line | `run.py` |
| 4.09 | turn 45° | failed | error -4.8° to -6.7° in 3 runs (limit 5°) | `run.py` |
| 4.10 | turn 90° | verified | error -5.0° to -6.7° in 3 runs (limit 9°) | `run.py` |
| 4.11 | turn 180° | failed | error -5.6° to -9.7°, but the trunk moved up to 0.174 m (limit 0.15 m) | `run.py` |
| 4.12 | walk a curve | failed | 10.8 to 12.7 cm from the arc in 3 runs (limit 10 cm); 6.2 to 8.9 cm in 3 earlier runs | `run.py` |
| 4.13 | accelerate and decelerate | verified | 10-90 % in 0.36 s up, 0.39 s down | `run.py` |
| 4.14 | different speeds | failed | -74 to -85 % at 0.05 m/s, -0.2 to +2.7 % at 0.30 m/s (3 sweeps) | `run.py` |
| 4.15 | walk-trot transition | failed | one gait only: the same trot at 0.05 and 0.30 m/s | `phase_generator.h` |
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
lift-off times. Duty factor $\beta = 1 - t_\text{air}/T$; the scheduled swing gives $\beta = 0.5$.

**Implementation.** `t402`: `vx = 0.2` m/s for 4 s; `gait.gait_stats` over the last 2 s.

**Execution.** `python3 run.py 4.02`

**Demonstration.**

![Clearance traces and swing bars from 2.0 to 3.5 s: rf and lh in the air together, then lf and rh](figures/4-02_gait_cycle.png)

**Measurement.** Period 0.500 s; phases rf 0.500, lh 0.504, rh 0.013 (lf is 0 by definition); duty factor 0.64, 6 lift-offs
per foot.

**Acceptance.** Period 0.47-0.53 s and phases within 0.05 of 0, 0.5, 0.5, 0: passed. Duty factor 0.42-0.58: failed (0.64).

**Failure analysis.** The coordination is the trot CHAMP schedules. The duty factor fails because the threshold assumed the
foot leaves the floor for the whole 0.25 s swing: it is above 4 mm for about 0.18 s. The swing path starts and ends on
the floor with zero vertical speed, so the first and last part of the swing stay within a few millimetres of it (the figure
shows the slow rise). The threshold stays as written; the measured contact duty factor of this gait is 0.64.

**Next task.** 4.03 runs the same gait with no forward command.

### 4.03 Walk in place

**Objective.** Step on the spot for 10 s without moving away.

**Prerequisites.** 4.02.

**Theory.** `vx = 0.001` m/s is non-zero, so CHAMP steps; the stroke is $s = 0.25 \times 0.001 = 0.25$ mm. In 10 s at
$T = 0.5$ s each foot should lift 20 times and the trunk should not move.

**Implementation.** `t403`: `vx = 0.001` m/s for 10 s, recorded from the side camera in `worlds/flat.world` with
`projects/common/record_cam.py --topic /side/cam/image_raw`. Its subscription is best effort: here it received 172 images in
14.9 s of simulated time, with gaps up to 0.65 s that the recorder fills by repeating the last image. If a loaded machine
delivers only a few, p02 `record_reliable.py` runs the same recorder with a reliable subscription.

**Execution.** `python3 run.py 4.03` (takes `/tmp/go2_render.lock` for the video).

**Demonstration.**

<video controls muted playsinline src="media/4-03_walk_in_place.mp4"></video>

![Swing bars, 20 per foot, and the trunk x falling steadily to -38 cm while y stays near 0](figures/4-03_walk_in_place.png)

**Measurement.** 20 lift-offs per foot. Trunk drift 0.378 m, all backwards (x -0.378 m, y -0.5 mm), at about 3.8 cm/s;
heading change -0.8°.

**Acceptance.** At least 15 lift-offs per foot: passed. Drift ≤ 0.10 m: failed (0.378 m). Heading ≤ 5°: passed.

**Failure analysis.** The robot steps correctly but walks backwards at about 0.04 m/s, close to the -0.043 m/s backward
creep chapter 7 measured during sideways walking. With a stroke of 0.25 mm the drift does not come from the command. My
inference: the swing path in `trajectory_planner.h` is not symmetric front to back, so each touchdown pushes the trunk back
a little, and nothing closes the loop on the trunk speed. A feedback loop on `/odom` (stage 8) is the fix.

**Next task.** 4.04 adds a forward command.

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
command: 0.185 m/s for 0.2 m/s in 4.14 (mean of three sweeps).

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

**Theory.** As 4.04 with $\mathbf u = (0, 1)$; `vy` is clipped at 0.25 m/s, 0.2 m/s is inside.

**Implementation.** `translation('4.07')`: `vy = 0.2` m/s for 2.5 s.

**Execution.** `python3 run.py 4.07`

**Demonstration.** Same figure as 4.04, the green line.

**Measurement.** 0.509 m left (102 %); cross-track 0.116 m, backwards; heading 1.7°.

**Acceptance.** Distance and heading passed; cross-track ≤ 0.05 m: failed (0.116 m).

**Failure analysis.** The same backward drift as 4.03: 0.113 m in x over 2.5 s of command and the coast. The left distance is right. A forward
correction of about +0.04 m/s would cancel it on this machine; a closed loop on the heading and position (stage 8) does it
without a magic number.

**Next task.** 4.08 combines both axes.

### 4.08 Walk diagonally

**Objective.** Walk 0.5 m at 45°.

**Prerequisites.** 4.04, 4.07.

**Theory.** $v_x = v_y = 0.2/\sqrt2 = 0.1414$ m/s for 2.5 s.

**Implementation.** `translation('4.08')`.

**Execution.** `python3 run.py 4.08`

**Demonstration.** Same figure as 4.04, the red line.

**Measurement.** 0.452 m along the diagonal (90 %); cross-track 79 mm; it ends at x 0.269 m, y 0.370 m; heading 2.7°.

**Acceptance.** Cross-track ≤ 0.05 m: failed (0.079 m). Distance and heading passed.

**Failure analysis.** The path bends towards +y: forward progress is lost to the backward drift and to the low-speed
loss of 4.14 (at 0.15 m/s CHAMP reaches about 85 % of the command), the sideways part is not.

**Next task.** 4.09 turns on the spot.

### 4.09 Turn 45°

**Objective.** Turn 45° to the left on the spot.

**Prerequisites.** 4.02.

**Theory.** $t = \theta / \omega = (\pi/4)/0.5 = 1.571$ s. Heading error $e = \psi_\text{end} - \theta$.

**Implementation.** `turn('4.09')`: `wz = 0.5` rad/s for 1.571 s, three times; the worst run is scored.

**Execution.** `python3 run.py 4.09`

**Demonstration.**

![Heading against time for three runs each of the 45, 90 and 180 degree turns, with the targets dotted; every run stops 5 to 10 degrees short](figures/4-09_turns.png)

**Measurement.** Three runs: 38.8°, 38.3°, 40.2°, so errors of -6.2°, -6.7°, -4.8° (mean -5.9°); trunk moved 64 to 70 mm.

**Acceptance.** $|e| \le 5°$: failed (-6.7°, and two of the three runs are over the limit). Drift ≤ 0.15 m: passed.

**Failure analysis.** The error does not shrink as the turn gets longer. Five runs of each turn (the three above and two
earlier single runs, the committed `results/` and a re-run on a copy of this folder) give:

| Turn | Heading error, 5 runs | Mean |
|---|---|---|
| 45° | -4.8° to -6.7° | -6.1° |
| 90° | -5.0° to -7.7° | -6.0° |
| 180° | -4.9° to -9.7° | -7.1° |

So each turn loses about 6° whatever its length, and one run differs from the next by up to 5°. The heading falls behind
during the first step and the gap stays roughly constant afterwards (figure). My inference: the loss is the start-up hold and
the first half-swing of 4.01. About 6° is 13 % of 45°, more than the 5° allowed, and 3 % of 180°.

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

**Theory.** $t = 6.283$ s.

**Implementation.** `turn('4.11')`.

**Execution.** `python3 run.py 4.11`

**Demonstration.** Same figure as 4.09.

**Measurement.** Three runs: 171.1°, 174.4°, 170.3°, so errors of -8.9°, -5.6°, -9.7° (mean -8.1°); drift 0.163 to 0.174 m.

**Acceptance.** $|e| \le 18°$: passed (worst -9.7°). Drift ≤ 0.15 m: failed (0.174 m, and all three runs are over).

**Failure analysis.** The heading error is about the same as for 45° (table in 4.09), which is why the 18° tolerance passes
easily: the loss is at the start, not proportional to the turn. The drift grows with turn time (mean of three runs 66, 119,
169 mm for 45°, 90°, 180°). My inference: the trunk walks backwards while it turns, as in 4.03, and that backward direction
rotates with the robot.

**Next task.** 4.12 combines walking and turning.

### 4.12 Walk a curve

**Objective.** Walk a quarter circle of radius 0.667 m.

**Prerequisites.** 4.04, 4.10.

**Theory.** Constant $v$ and $\omega$ give a circle of radius $r = v/\omega = 0.2/0.3 = 0.667$ m centred on $(0, r)$.
Deviation of a point: $\big|\sqrt{x^2 + (y-r)^2} - r\big|$. A quarter takes $(\pi/2)/0.3 = 5.236$ s.

**Implementation.** `t412`: `vx = 0.2`, `wz = 0.3` for 5.236 s, three times; `gait.arc_deviation`; the worst run is scored.

**Execution.** `python3 run.py 4.12`

**Demonstration.**

![Commanded arc and three walked paths, which run inside the arc and end about 11 cm inside it](figures/4-12_curve.png)

**Measurement.** Stored result (`run.py 4.12 --keep` after `run.py all`): largest deviation 12.7, 10.9, 10.8 cm, RMS 6.2
to 7.6 cm, end heading error -0.3° to +2.5°. The three runs inside `run.py all` gave 6.2, 8.9, 6.5 cm, RMS 3.5 to 5.0 cm, end
heading -1.3° to -0.4°. Two earlier single runs gave 12.7 and 14.7 cm.

**Acceptance.** End heading passed; deviation ≤ 10 cm: failed (12.7 cm). Runs in one invocation agree within 2 cm, but
between invocations the deviation moved by about 4 cm, so this task passes in some sessions and fails in others: 5 of the
8 runs above are over the limit. Treat it as failed.

**Failure analysis.** The path runs inside the arc. The forward speed at 0.2 m/s is 0.185 m/s (4.14), which shrinks the
radius $v/\omega$ to 0.62 m and puts the end of the quarter circle about 5 cm inside the commanded one. The rest of the
deviation, and why it changes between sessions, this test does not explain.

**Next task.** 4.13 looks at how fast the speed responds.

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

**Objective.** Measure the speed tracking error from 0.05 to 0.30 m/s.

**Prerequisites.** 4.13.

**Theory.** Error $= (v - v_\text{cmd})/v_\text{cmd}$. The speed $v$ comes from the last 4 s of each 6 s step: the ground-truth
displacement $\Delta\mathbf p$ projected on the mean heading $\bar\psi$ of those 4 s, $v = \Delta\mathbf p \cdot
(\cos\bar\psi, \sin\bar\psi) / \Delta t$. It keeps its sign, so a backward creep counts as negative progress. The stroke
$s = 0.25\,v_\text{cmd}$ is 12.5 mm at 0.05 m/s.

**Implementation.** `t414`: `vx` 0.05, 0.10, … 0.30 m/s, 6 s each, three sweeps; `gait.heading_speed`. The worst error is scored.

**Execution.** `python3 run.py 4.14`

**Demonstration.**

![Measured speed of three sweeps against command: far below the diagonal at 0.05 and 0.1, on it at 0.3](figures/4-14_speeds.png)

**Measurement.**

| Command [m/s] | 0.05 | 0.10 | 0.15 | 0.20 | 0.25 | 0.30 |
|---|---|---|---|---|---|---|
| Speed, mean of 3 [m/s] | 0.009 | 0.067 | 0.127 | 0.185 | 0.241 | 0.304 |
| Error, mean | -81 % | -33 % | -15 % | -7 % | -4 % | +1 % |
| Error, range | -85 to -74 % | -36 to -30 % | -16 to -14 % | -8 to -6 % | -4 to -3 % | -0.2 to +2.7 % |

Two earlier single sweeps, scored the same way, gave -97, -43, -24, -12, -2, +2 % and -92, -39, -22, -7, -4, +2 %. In the
three sweeps above the mean heading of each window stayed between -0.5° and +5.4°; in the two earlier sweeps it drifted to
-38° and -29° by the 0.30 m/s step. Start-frame x would then count only cos 38° = 79 % of the motion, which is why the speed
is measured along each window's own heading.

**Acceptance.** Error within 20 % at every speed: failed (-85 % at 0.05 m/s; 0.10 m/s fails too).

**Failure analysis.** The loss is largest at low speed: 0.040 m/s at 0.05 m/s (mean), 0.033 at 0.10, 0.015 at 0.20 and about
zero at 0.30 m/s. At 0.05 m/s the trunk still creeps forward, 0.008 to 0.013 m/s, losing about as much as the 0.038 m/s
backward drift of 4.03. Over the five sweeps the error at 0.05 m/s spans -74 % to -97 % and at 0.20 m/s -6 % to -12 %, so
the trend from slow to fast repeats but each single number moves by up to 20 points. Chapter 7 measured the same trend (63 %
at 0.1 m/s). Below about 0.15 m/s, open-loop commands are not usable on this stack.

**Next task.** 4.15 reuses this run to look at the gait.

### 4.15 Walk-trot transition

**Objective.** Check whether the gait changes from a walk to a trot as speed rises.

**Prerequisites.** 4.02, 4.14.

**Theory.** A walk keeps each foot on the ground for more than half the stride (duty factor above 0.5) and lifts the feet in
a lateral sequence: phases near 0, 0.5, 0.75, 0.25 (lf, rf, lh, rh). A trot has diagonal pairs at 0 and 0.5 and a duty
factor near 0.5. The contact duty factor of CHAMP's trot is already 0.64 (4.02), so the lh phase is the clearer signal; the
test passes if the lh phase moves by more than 0.15 or the duty factor by more than 0.1.

**Implementation.** `t415`: `gait.gait_stats` on the 0.05 and 0.30 m/s steps of the first 4.14 sweep.

**Execution.** `python3 run.py 4.15`

**Demonstration.**

![Swing bars at 0.05 and 0.3 m/s: the same diagonal pairs at both speeds](figures/4-15_gait_types.png)

**Measurement.** 0.05 m/s: period 0.500 s, duty 0.64, lh phase 0.506. 0.30 m/s: period 0.500 s, duty 0.64, lh phase 0.500.

**Acceptance.** Pattern changes with speed: failed.

**Failure analysis.** CHAMP has one gait. The leg clock offsets 0, 0.5, 0.5, 0 are constants in `phase_generator.h`, the swing
time is a constant 0.25 s, and `gait.yaml` has no gait-type key. Speed changes the stroke only. A walk needs a different
phase generator; that is outside this stack.

**Next task.** 4.16 changes the one timing parameter CHAMP has.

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
ramp reaches zero (4.14: 0.05 m/s commanded gives about 0.01 m/s). Every later stage that publishes `/cmd_vel` should sit behind this node or end with
a zero.

**Next task.** Stage 8 closes the loop on `/odom` and removes most of the open-loop errors measured here.
