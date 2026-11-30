# Stage 12: motion primitives and trajectory design

Twelve small tasks that build the vocabulary every later skill is written in: save a posture, move between postures, make the
move smooth, make it slower, move one foot on a line, a circle and a figure-eight, mirror it to the other side, move four legs
on one clock, join two movements, pause one, and refuse one that the robot cannot do. The specification is
[`curriculum/skills-spec.md`](../../curriculum/skills-spec.md) section A; the method, the API and the held-out protocol are in
[`skills/README.md`](../../skills/README.md). Nothing here re-implements kinematics or control: leg FK and the closed-form IK
are module 04, the controller is module 07 stance computed torque (wn = 20 rad/s, zeta = 1), the CoM margin and the
ground-reaction-force QP are module 08, the base pose from the feet is module 11. The tasks only choose curves and clocks and
measure what the robot did.

Status of each task. `verified` means a held-out run (seeds 1000 to 1009) passed every check of `acceptance.json`; `spec` means
the entry, the task file and the sections below are written and the task passes its three tuning seeds, but its held-out run
has not been made.

| Task | Capability | Method | Checks | Status |
|---|---|---|---|---|
| [MP01](#mp01-save-and-restore-a-joint-configuration) | save and restore a joint configuration | keyframes | 11 | verified |
| [MP02](#mp02-transition-between-two-postures) | transition between two postures | joint interpolation | 14 | verified |
| [MP03](#mp03-generate-a-smooth-movement) | generate a smooth movement | cubic and quintic | 11 | verified |
| [MP04](#mp04-change-movement-duration) | change movement duration | time scaling | 11 | verified |
| [MP05](#mp05-move-a-foot-along-a-straight-line) | move a foot along a straight line | IK | 15 | verified |
| [MP06](#mp06-move-a-foot-along-a-circle) | move a foot along a circle | parametric trajectory | 14 | verified |
| [MP07](#mp07-draw-a-figure-eight-with-one-foot) | draw a figure-eight with one foot | Cartesian trajectory | 13 | verified |
| [MP08](#mp08-mirror-a-movement-to-the-opposite-leg) | mirror a movement to the opposite leg | coordinate transformation | 13 | verified |
| [MP09](#mp09-execute-synchronised-leg-movements) | execute synchronised leg movements | multi-joint trajectory | 12 | verified |
| [MP10](#mp10-blend-two-movements-smoothly) | blend two movements smoothly | trajectory blending | 12 | verified |
| [MP11](#mp11-pause-and-resume-a-movement) | pause and resume a movement | trajectory execution | 11 | verified |
| [MP12](#mp12-reject-an-infeasible-movement) | reject an infeasible movement | constraint checking | 6 | verified |

## Conventions

- Joint order FL, FR, RL, RR, each hip (abduction, axis x), thigh (axis y), calf (axis y); radians. The nominal stand
  `sim.Q_STAND` is (0, 0.9, -1.8) for every leg.
- Foot positions are in the base frame, x forward, y left, z up, metres. At `Q_STAND` the feet are FL (0.1922, 0.142, -0.2664),
  FR (0.1922, -0.142, -0.2664), RL (-0.1946, 0.142, -0.2664), RR (-0.1946, -0.142, -0.2664) m (module 04 forward kinematics, my
  own run of `Leg.fk`). The front and rear feet are 0.3868 m apart in x at `Q_STAND` (the wheelbase used below). The thigh and calf are 0.213 m each, so a leg
  reaches 0.426 m from the hip.
- Time: the reference is sampled at `ml.DT` = 2 ms. A `Traj` holds `q`, `qd`, `qdd`, the planned `stance` of each foot and,
  for Cartesian plans, the base-frame foot targets `feet` and a flag where IK found no solution.
- A gesture (MP05 to MP08, MP11) is the sequence `com_shift`, gesture, `return_to_stand`. The gesture lifts the foot 0.05 m,
  follows the curve, lowers it. The lifted leg is planned as swing, the other three as stance. The body is first shifted so
  that the CoM sits 40 mm inside the triangle of the three feet that stay (skills/README.md section 4), because a plan that lifts
  FL from a perturbed stand is rejected with a CoM margin of -3.7 mm (skills/README.md section 4, seed 0).

## Method, files and how a task is judged

Every task follows the order of `skills/README.md`: write the entry in `acceptance.json` first (checks, tuning seeds 0 to 2,
held-out seeds 1000 to 1009, perturbation conditions, and the `basis` that says where each threshold comes from), then the task
file, then tune on seeds 0 to 2 as often as needed, then run the held-out seeds once. The first held-out run freezes the entry,
the task file and the two helper files below in `acceptance.lock.json`; after that a change is refused until
`acceptance.json` "changes" names the task, the frozen hash and the reason. The seeds draw a different robot each time: joint
offsets with a standard deviation of 0.03 rad, a friction scale from 0.5 to 1.0 and a payload from 0 to 1.5 kg
(`motionlab.perturbed_start`). A check passes only if the worst of the ten seeds passes it.

| File | Content |
|---|---|
| `acceptance.json` | thresholds, seeds, conditions and basis of the twelve tasks |
| `acceptance.lock.json` | frozen hashes of the held-out runs |
| `run.py` | `python run.py <id>\|all --split tuning \| heldout [--video]`; dispatches to `task_<id>.py`, writes `results/<id>.json` or `results/<id>-tuning.json` |
| `task_MP01.py` to `task_MP12.py` | `run(args)` of each task |
| `mp_common.py` | seed loop, worst-seed aggregation, the foot gesture, foot-trace geometry, the recorder that draws the planned curve and the foot trail, the value/threshold panel |
| `MP06_video.py`, `MP07_video.py`, `mp09_video.py`, `mp10_video.py`, `mp11_video.py` | replay one seed of the held-out run under the render lock to record the demonstration video when the recorder of the held-out run could not (no results are written) |
| `mp_gesture.py` | gesture runner and exact polyline distances for MP05 to MP08 and MP11 |
| `tests/` | `test_stage.py` (files, seeds, results against the entry, lock and change log) and `test_plans.py` (plan-level numbers on the nominal posture, no execution) |
| scenes | none: the stage runs on the flat floor of `sim.load()` and needs no world of its own |

Both helper files are pinned: each task file states the first 12 hex digits of their sha256 and refuses to run if the file
differs, so the freeze of a task covers the helpers it uses.

```bash
cd go2-nav-sim
.venv-modules/bin/python tasks/s12_motion-primitives/run.py MP05 --split tuning
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock \
  .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP05 --split heldout --video
.venv-modules/bin/python -m pytest -q tasks/s12_motion-primitives
```

`DISPLAY` is the display that `ls /tmp/.X11-unix` lists and that `xdpyinfo` can open; with a missing display the video recorder switches itself off and the numbers still come out.

Tuning wall time for the three seeds, measured on this machine: MP05 34 s, MP06 35 s, MP07 57 s, MP08 69 s, MP09 29 s,
MP10 43 s, MP11 72 s, MP12 81 s. The held-out run takes about 3.3 times as long. The `--video` run records the first seed
(under 20 s, H.264).

---

## MP01 Save and restore a joint configuration

Status: **verified** on held-out seeds 1000 to 1009 (`results/MP01.json`, frozen hash in `acceptance.lock.json`).

### Objective
Capture the joint posture the robot is in, write it to a named keyframe file, read the file back later, and return the robot
to that posture from a different one, with the feet where they were. The file is the trust boundary: a file with a missing
angle and a frame name that is not in the file must both be refused, not executed.

### Prerequisites
EX01 (crouch and rise, [`../../skills/stage_template/README.md`](../../skills/stage_template/README.md)); module 07 (joint
control); module 04 for the posture after a body shift.

### Theory
Intuition: a posture is twelve numbers. Saving it is writing them down; restoring it is a joint-space move whose end is those
twelve numbers. Two things can go wrong, and the checks exist for them: the file can lose precision or content, and the move
can ask the feet to slide.

*File precision.* `save_keyframes` rounds each angle to 6 decimals, so each stored angle differs from the captured one by at
most $5\times10^{-7}$ rad. At the leg the foot moves by at most $\lVert J\rVert\,\delta q$ with column norms of about 0.3 m
(thigh and calf are 0.213 m each), so the file changes a foot position by under $5\times10^{-7}$ m, three orders below the
millimetre the controller can hold.

*Restore.* From the measured posture $q_s$ to the saved $q_k$ in time $T$ with the quintic (MP03):
$q(t) = q_s + s(t/T)\,(q_k - q_s)$ with $s=10\tau^3-15\tau^4+6\tau^5$. Rest at both ends, so the file's posture is reached with
zero velocity. The feet stay planted only if the two postures are two views of the same planted feet. Here they are: the
posture was captured after `body_shift` (feet planted), the saved stand before it, and a joint-space move between two such
postures keeps the stance-foot residual of the feasibility check below its 5 mm limit. A joint move to an arbitrary posture
does not (MP12: a joint move that raises the front thighs by 0.3 rad and lowers the rear thighs by 0.3 rad drags the feet by
79 mm on tuning seed 0).

### Implementation
`task_MP01.py`: per seed, `ml.capture` the stand `A`; `ml.body_shift` the body down 0.06 m in 1.2 s and capture `B`;
`ml.save_keyframes` to a temporary file; `ml.load_keyframes`; a copy of the file with 11 angles must raise `ValueError`;
`ml.keyframes(B, [('sit', 1.0)], frames)` with an unknown name must raise `KeyError`; then `ml.keyframes` from the measured
posture to `'stand'` in 1.2 s with a 0.5 s hold, run as a skill with the module 07 controller.

### Execution
```bash
.venv-modules/bin/python tasks/s12_motion-primitives/run.py MP01 --split tuning
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP01 --split heldout --video
```

### Demonstration
![MP01 held-out](figures/MP01_save_restore.png)

Left: base height of the ten held-out robots while the body is lowered 0.06 m and then restored from the file; the traces start at
0.265 to 0.280 m because each seed draws its own joint offsets, and each returns to its own starting height. Middle: every check
of every seed as value over limit; the two `min` checks (success rate, contact consistency) sit at 1, the rest are at 0.5 or below. Right:
the joint error after the 0.5 s hold, per joint: the rear thighs and calves are the largest (6 to 8.6 mrad), the front thighs are near 3.5 mrad and the hips and
front calves are mostly below 2 mrad.

### Measurement
Worst seed of ten held-out seeds: round-trip error 4.98e-7 rad, restored joint error 8.59 mrad, height error 0.63 mm, restore stance residual
0.70 mm, foot slip 2.71 mm, joint RMS 6.33 mrad, contact consistency 1.000, both refusals raised, no fall. For comparison (reported, not
judged), a joint move from the same measured posture to the nominal `Q_STAND` instead of the saved posture has a stance residual of 7.8 to 21.4 mm
over the ten seeds, above the 5 mm limit: the saved posture is the one that has the feet planted where they are.

### Acceptance
`acceptance.json` MP01: success 1.0, no fall, round trip at most 1e-6 rad, restored joint error at most 0.02 rad, height at most
5 mm, restore stance residual at most 5 mm, foot slip at most 8 mm, joint RMS at most 0.02 rad, contact consistency at least
0.99, both refusals true. The 0.02 rad is the friction band of module 07 at wn = 20 rad/s measured on EX01 (0.020 rad on its
worst held-out seed). All 11 checks pass on seeds 1000 to 1009 with the thresholds frozen before the run.

### Failure analysis
What to expect if it fails: a restored error above 0.02 rad after the 0.5 s hold means the controller is still inside its
friction band, so lengthen the hold before suspecting the file. A stance residual above 5 mm means the saved posture was not
captured with planted feet (for example a posture captured mid-swing). A `ValueError` that is not raised means `load_keyframes`
stopped validating shapes. Restoring to the nominal `Q_STAND` instead of the saved frame is a pitfall in its own right: from a perturbed start it asks the
feet to slide by 8 to 21 mm (held-out seeds), so the feasibility check refuses it.

### Next task
MP02 uses the same pair of postures as its start and end. PB03 and PB04 (stage 13) save crouch and sit as frames.

---

## MP02 Transition between two postures

Status: **verified** on held-out seeds 1000 to 1009 (`results/MP02.json`, frozen hash in `acceptance.lock.json`).

### Objective
Move from the standing posture A to a lowered, shifted posture B in 1.5 s, hold 0.3 s, and return in 1.5 s, reaching each
posture with zero velocity and acceleration, with the feet planted and without a fall.

### Prerequisites
MP01 (the two postures are captured frames); `skills/README.md` section 3.1.

### Theory
A rest-to-rest move with the quintic $s_5(\tau)=10\tau^3-15\tau^4+6\tau^5$, $\tau=t/T$, is
$$
q(t)=q_A+s_5(\tau)\,\Delta q,\qquad \dot q=\frac{s_5'(\tau)}{T}\Delta q,\qquad \ddot q=\frac{s_5''(\tau)}{T^2}\Delta q,
$$
by the chain rule. At $\tau=0$ and $\tau=1$ we have $s_5=0,1$ and $s_5'=s_5''=0$, so the plan reaches $q_B$ with zero velocity and
acceleration; the only error is float round-off. The velocity is largest where $s_5''=60\tau-180\tau^2+120\tau^3=0$, that is $\tau=1/2$,
where $s_5'=30\tau^2(1-\tau)^2=30/16=1.875$. Hence
$$
\max_t|\dot q_j|=\frac{1.875}{T}|\Delta q_j|,\qquad \max_t|\ddot q_j|=\frac{5.7735}{T^2}|\Delta q_j| ,
$$
and the shortest admissible duration for a joint speed limit $\dot q_{\max}$ is $T_{\min}=1.875\max_j|\Delta q_j|/\dot q_{\max}$.

Worked example, seed 1000 (my run): the largest joint change from A to B is $\max|\Delta q|=0.3219$ rad (joint 7, a thigh); the other
thigh and calf joints move 0.31 to 0.32 rad, the hips 0.006 to 0.012 rad. For $T=1.5$ s the formula gives
$1.875\times0.3219/1.5=0.4024$ rad/s, and the sampled plan peak is 0.4024 rad/s (relative error 0 to the printed digits, check
`speed_formula_error`). Peak acceleration is $5.7735\times0.3219/1.5^2=0.826$ rad/s$^2$, equal to the sampled value. The motor speed
limit is tens of rad/s, so the speed bound is far from binding; the move takes 1.5 s because the controller friction band and the
contact forces, not the motor speed, are what the 1.5 s is chosen against (peak torque 0.198 of the limit).

Planted feet. A straight line in joint space is a curve in foot space. For the four legs the foot path deviates from its chord, in the
base frame, by 2.6 to 2.8 mm (`foot_chord_deviation_m`, informational, from the plan, ten seeds). Because the body also moves, what
matters for slip is the world-frame foot position, which the stance check of module 11 bounds: at most 0.41 mm in the plan.

### Implementation
`task_MP02.py` defines posture B from the measured stand. `ml.body_shift(m, q, [((0.03, 0, -0.06), 1.0)])` solves module 04 inverse
kinematics so that the four feet keep their world positions while the body moves by (0.03, 0, -0.06) m; its last frame is $q_B$.
`ml.keyframes(q_A, [(q_B, 1.5), (q_B, 0.3), (q_A, 1.5)])` chains two rest-to-rest quintics and a hold into one `Traj` of 3.3 s sampled
at 2 ms. A `Skill` returns this plan and `ml.run_skill` checks feasibility (module 11 stance slip, module 08 CoM margin, module 07
GRF QP and torque), then tracks it with the module 07 computed-torque controller.

### Execution
```bash
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP02 --split tuning
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP02 --split heldout --video
```

### Demonstration
Figure `figures/MP02_posture_transition.png` (held-out, ten robots): left, FL thigh reference (amber, dashed) and measured angle;
middle, every check as value / threshold per seed (all below 1 except success rate and contact consistency, which pass at 1); right,
tracking error. Video `media/MP02_posture_transition.mp4` (seed 1000, H.264, 3.8 s, 220 kB) and still
`media/MP02_posture_transition.png` (the robot in posture B, feet on the orange discs, contact arrows on all four feet).

What I saw in the right panel: the error goes to -4 to -7.5 mrad within 0.3 s of the start, stays there during the move, flips to
+4 to +6.5 mrad within about 0.3 s once the direction reverses at 1.8 s, and stays there until the end. The sign follows the
direction of motion; I did not isolate the cause, but Coulomb friction is the natural candidate and is what module 07 documents.

### Measurement
Held-out worst seed of ten: plan end error 0, end rates 0, speed formula error 0, plan stance residual 0.41 mm, reach error 11.3 mrad,
return error 12.4 mrad, joint RMS 6.5 mrad, foot slip 0.46 mm, peak torque 0.198, tilt 2.41 deg, completion 3.304 s, contact
consistency 1.000. Reach error is taken at the last 50 ms of the hold, return error at the last sample.

### Acceptance
All 14 checks of the MP02 entry pass on seeds 1000 to 1009 with thresholds frozen before the run. Completion 3.6 s is the 3.3 s plan
plus 0.3 s to settle within 0.03 rad.

### Failure analysis
- Arrival error of 11 to 12 mrad is the module 07 friction band, not a plan error (the plan arrives at 1e-9). Lower gains enlarge it;
  EX01 measured 20 mrad worst and ended in `timeout` with $\omega_n=10$ rad/s.
- Handing the controller the joint angles of B without `body_shift` (for example a hand-picked crouch) is rejected by the stance check,
  because the feet would slide: the posture must be solved with the feet planted.
- The error that matters is that at the hold, so keep a hold of at least 0.3 s; a plan that ends on the arrival sample would be judged
  on the friction transient.
- The quintic reaches zero velocity and acceleration only for a rest-to-rest segment with $T$ the same for all joints; scaling joints
  separately would bend the foot path and break the stance bound.

### Next task
MP03 replaces the quintic by a cubic to show what the third boundary condition buys. MP04 stretches this same move in time.

---

## MP03 Generate a smooth movement

Status: **verified** on held-out seeds 1000 to 1009 (`results/MP03.json`, frozen hash in `acceptance.lock.json`).

### Objective
Generate the same A to B move with the cubic and with the quintic time scaling, show in the reference and in the measured
torque what the difference is, and verify the quintic's closed-form peaks.

### Prerequisites
MP02; `skills/README.md` section 3.1.

### Theory
Intuition: a movement that starts with a step in acceleration asks the motor for a step in torque at one instant. The cubic $s_3=3\tau^2-2\tau^3$ has rest at both ends but $s_3''=6-12\tau$ jumps from 0 to 6 at $\tau=0$ and from -6 to 0 at $\tau=1$. The quintic $s_5=10\tau^3-15\tau^4+6\tau^5$ has zero acceleration at both ends (coefficients derived in `skills/README.md`).

Time scaling $q(t)=q_0+s(\tau)\,\Delta q$ with $\tau=t/T$. For rest-to-rest with zero acceleration at both ends the six conditions
$s(0)=0,s'(0)=0,s''(0)=0,s(1)=1,s'(1)=0,s''(1)=0$ fix a quintic $s=a_3\tau^3+a_4\tau^4+a_5\tau^5$ (the first three coefficients vanish
by the $\tau=0$ conditions). The other three give
$$a_3+a_4+a_5=1,\quad 3a_3+4a_4+5a_5=0,\quad 6a_3+12a_4+20a_5=0,$$
whose solution is $(10,-15,6)$. The cubic keeps only the four first conditions, $s_3=3\tau^2-2\tau^3$, so $s_3''(0)=6\neq0$.
Peaks of the quintic: $s'=30\tau^2(1-\tau)^2$ is largest at $\tau=\tfrac12$, $s'(\tfrac12)=\tfrac{30}{16}=1.875$;
$s''=60\tau(1-\tau)(1-2\tau)$ has extrema where $d/d\tau=0$, at $\tau=\tfrac12\pm\tfrac1{2\sqrt3}$, value $\tfrac{10}{\sqrt3}=5.774$.
Scaled to the joint: $\dot q_{max}=1.875\Delta q/T$, $\ddot q_{max}=5.774\Delta q/T^2$.

Worked with this robot: the move has $\Delta q=0.31$ rad at the FL knee and $T=1$ s. Cubic step in acceleration: $6\cdot0.31/1=1.86$
rad/s$^2$ (the plot shows 1.85). Quintic: peak speed $1.875\cdot0.31=0.58$ rad/s, peak acceleration $5.774\cdot0.31=1.79$ rad/s$^2$ (the blue curve
peaks at 1.78 within the plot's reading error). Jerk: cubic one-sample step $1.86/0.002=930$ rad/s$^3$; quintic at most $60\cdot0.31=18.6$ rad/s$^3$; ratio $T/(10\Delta t)=50$,
which the measurement returns as 50.30 (the 0.6 percent above 50 is presumably the sampled quintic, whose largest 2 ms difference of acceleration is not exactly the continuous peak; my inference, not checked).
Torque: a 1.85 rad/s$^2$ step with a measured 0.35 N m step gives an effective knee inertia of $0.35/1.85\approx0.19$ kg m$^2$ (my inference; it includes the whole
swinging load seen at the knee and the reflected rotor, and is not computed from the model). A 0.3 s move multiplies accelerations by $(1/0.3)^2=11$, so the step would be about 3.9 N m
against a calf limit of 45.4 N m.

Optimality (Flash and Hogan, 1985): with $s=s_5+\eta$ and $\eta,\eta',\eta''$ zero at both ends, $J(s)-J(s_5)=\int(\eta''')^2\,d\tau\ge0$
because the cross term integrates by parts three times to $-\int s_5^{(6)}\eta=0$. The test perturbation $\eta=\tau^3(1-\tau)^3(c_0+c_1\tau+c_2\tau^2)$
has a double-or-higher zero (order 3) at both ends, so it keeps all six conditions.

### Implementation
`task_MP03.py`: `move(q0, q1, kind)` is hold 0.3 s, `ml.interpolate(q0, q1, 1.0, kind)`, hold 0.3 s, so the cubic's acceleration
step sits at a visible instant. `B` is `ml.body_shift` of the start posture by (0.03, 0, -0.06) m, the MP02 move, so the largest
joint excursion is $\Delta q=0.31$ rad (FL knee). Per seed: the reference quantities are evaluated in closed form against the
sampled trajectory (`qdd[0]`, peak jerk as the largest difference of `qdd` over $\Delta t$, peak of `qd`, `qdd` inside the
move); `jerk_cost(c)` integrates $(s''')^2$ of the quintic plus $\tau^3(1-\tau)^3(c_0+c_1\tau+c_2\tau^2)$ exactly with
`numpy.polynomial`, 40 random $c$ per seed with $c\sim N(0,30^2)$; then both moves are run with `ml.run_skill` (cubic, return, quintic) and the
joint RMS error, torque fraction and foot slip are read from the run metrics. `mp_common.pin` ties the task to the helper file.

### Execution
```bash
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP03 --split heldout --video
```
Tuning is the same command with `--split tuning` (about 51 s); the held-out run took 107 s.

### Demonstration
![MP03 held-out](figures/MP03_cubic_vs_quintic.png)

[![seed 1000](media/MP03_cubic_vs_quintic.png)](media/MP03_cubic_vs_quintic.mp4) [video](media/MP03_cubic_vs_quintic.mp4)

Left: FL knee reference acceleration, held-out seed 1000. The cubic jumps to +1.85 rad/s$^2$ at 0.3 s and to -1.85 rad/s$^2$ back
to 0 at 1.3 s; the quintic leaves and arrives at 0. Middle: every check of every seed as value over limit. Right: the measured FL knee
torque. In this run the cubic's torque drops by about 0.35 N m at 0.3 s (6.83 to 6.48) and rises by about 0.34 N m at 1.3 s
(7.58 to 7.92, then falls back); the quintic trace has no step at either instant.

### Measurement
Worst seed of the ten held-out seeds: quintic end acceleration 0, cubic step error 0, jerk peak ratio 50.3, peak speed error 0,
peak acceleration error 8.2e-6, smallest jerk-cost gap 1.32 (never negative; the closest random perturbation still costs more),
joint RMS 6.1 mrad, peak torque 0.180 of the limit, foot slip 0.44 mm.

### Acceptance
All 11 checks pass on held-out seeds 1000 to 1009 with the thresholds frozen before the run. Closed-form checks are tight (1e-9
to 1e-3) because they test algebra; the execution checks (0.02 rad, 0.6, 8 mm) are the EX01 limits for the same move. The jerk
ratio limit 20 is the analytic 50 with a factor 2.5 for sampling and for the joint that moves least.

### Failure analysis
Nothing failed. Limits of what this task shows:
- The torque step is small here (0.35 N m of a 45.4 N m limit) because 0.31 rad in 1 s is gentle. The cubic is acceptable for slow moves and wrong for fast ones;
  the step grows as $1/T^2$.
- The measured RMS jerk differs by only 1.5 times between cubic and quintic, not 50. Peak jerk of the reference is a property of the plan; a PD loop with a finite bandwidth
  and a short window average it away. Do not read "50" as the ratio the motors feel.
- The minimum-jerk property is tested on three-parameter perturbations, which is a sample, not a proof; the proof is the integration by parts above.
- Pitfall: the holds before and after the move put the cubic's acceleration step inside the sampled reference as a 2 ms difference; a plan that starts at the step has no earlier sample to difference against.
- Pitfall: `peak_jerk` over the move only (`mid`) hides the step at the junction; the task takes the difference over the whole held sequence.

### Next task
MP04 scales the quintic move in time; MP10 joins two quintics so that the velocity and acceleration at the joint stay
continuous.

---

## MP04 Change movement duration

Status: **verified** on held-out seeds 1000 to 1009 (`results/MP04.json`, frozen hash in `acceptance.lock.json`).

### Objective
Take the MP02 move and execute it at 0.5, 1 and 2 times its duration (0.6, 1.2, 2.4 s) without re-authoring it, and predict
what that does to the speed, the acceleration and the torque.

### Prerequisites
MP02, MP03; module 05 (rigid-body dynamics) for the torque.

### Theory
Intuition: the path and the clock are separate. `traj.scaled(k)` keeps the path and stretches the clock by $k$.

With $q(t)=\tilde q(t/k)$ the chain rule gives $\dot q=\tfrac1k\tilde q'$ and $\ddot q=\tfrac1{k^2}\tilde q''$. In
$\tau=M(q)\ddot q+C(q,\dot q)\dot q+g(q)$ the inertial term is linear in $\ddot q$ and the Coriolis term quadratic in $\dot q$, so
both scale by $1/k^2$ and gravity does not:

$$
\tau_k = g + \frac{D}{k^2},\qquad D = M\tilde q''+C(\tilde q,\tilde q')\tilde q' .
$$

The worst torque over samples $n$ and joints $j$ is $f(x)=\max_{n,j}|g_{nj}+xD_{nj}|$ with $x=1/k^2$. Each $|g+xD|$ is convex in $x$,
a maximum of convex functions is convex, and $f(0)=\max|g|=\tau_g$. For convex $f$ the slope $(f(x)-f(0))/x$ does not decrease, so

$$
\frac{\tau(0.5)-\tau_g}{\tau(1)-\tau_g}=\frac{f(4)-f(0)}{f(1)-f(0)}\ \ge\ 4 .
$$

Equality needs the same sample and joint to give the maximum at both durations and $g$, $D$ to have the same sign there; there is no
upper bound (if $f(1)\to f(0)$ the ratio diverges). The resampling error of `scaled` is linear interpolation, $\tfrac18\tilde q''h^2$
with $h=k\,\Delta t$: with $\tilde q''\le3$ rad/s$^2$ and $h=4$ ms at k = 2 that is $6\times10^{-6}$ rad.

Worked with this robot (held-out seed 1000, friction 0.76, payload 0.91 kg): the FL knee moves $\Delta q\approx0.31$ rad in $T_0=1.2$ s.
The quintic gives peak speed $1.875\Delta q/(kT_0)=0.48$ rad/s at k = 1 (plot 0.49) and peak acceleration
$5.774\Delta q/(kT_0)^2=1.24$ rad/s$^2$ (plot 1.3); at k = 0.5 the same formulas give 0.97 rad/s and 4.97 rad/s$^2$ (plot 0.99 and 5.1).
Torque as a fraction of the limit: 0.1937 at k = 0.5, 0.1754 at k = 1, 0.1716 at k = 2, static 0.1708, so the ratio is
$(0.1937-0.1708)/(0.1754-0.1708)=5.03\ge4$. Gravity dominates: halving the time from 1.2 s to 0.6 s adds only
0.018 of the limit, about 0.8 N m of a 45.4 N m calf limit (my inference from the fraction; the limit of the worst joint is not read here). Completion times are 0.602, 1.204 and 2.404 s on every seed (the reference
length plus 2 ms), so the k = 2 minus k = 0.5 difference is 1.802 s against the predicted $1.5T_0=1.8$ s.

### Implementation
`task_MP04.py`: per seed, `A` is the measured posture after the 0.5 s settle, `B = ml.body_shift(m, A, [((0.03, 0, -0.06), 1.0)]).q[-1]`
(the MP02 move), `base = ml.interpolate(A, B, 1.2)`, `plans[k] = base.scaled(k)` for k = 0.5, 1, 2. Plan-side numbers: path error
is the largest joint difference between `plans[k](k t)` and `base(t)` on every 25th sample; speed and acceleration errors compare
$\max|\dot q|\,k/\max|\dot q_1|-1$ and $\max|\ddot q|\,k^2/\max|\ddot q_1|-1$; the torque of each plan is `ml.check(...)['worst']['torque']`
(module 07 inverse dynamics, feet held), and the static torque $\tau_g$ is the same check on `base.scaled(6)`. Robot-side numbers:
each plan runs as a `Skill` with `ml.run_skill` (joint computed-torque, module 07), with a return move to `A` between runs; completion
times, joint RMS, torque fraction and slip come from the run metrics. `mp_common.pin` ties the task to the helper file.

### Execution
```bash
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP04 --split heldout --video
```
(`DISPLAY` is whatever `ls /tmp/.X11-unix` lists and `xdpyinfo` can open.) Tuning is the same command with `--split tuning`. The held-out
run took about 5 min (30 execution runs, three per seed).

### Demonstration
![MP04 held-out](figures/MP04_time_scaling.png)

[![seed 1000, k = 1](media/MP04_time_scaling.png)](media/MP04_time_scaling.mp4) [video](media/MP04_time_scaling.mp4)

Left: FL knee speed of the three plans, held-out seed 1000. The peaks are $-0.99$ rad/s at k = 0.5, $-0.49$ at k = 1 and $-0.25$ at
k = 2: each halves when the time doubles. Right: FL knee acceleration; the peaks are about 5.1, 1.3 and 0.3 rad/s$^2$, a factor 4
per doubling. Middle: every check of every seed as value over limit; only the success rate sits at 1 (it is a minimum, so 1 is the
required value), all the others are at 0.3 or below. The video shows the k = 1 move of seed 1000 (0.03 m forward and 0.06 m down of the
body, feet planted).

### Measurement
Worst seed of the ten held-out seeds: path error 2.7e-6 rad, speed scaling error 0, acceleration scaling error 3.0e-5, torque monotone
in k and the ratio at least 4 on all ten (smallest 4.47 on seed 1001, largest 5.03 on seed 1000), completion difference error 2 ms,
joint RMS 6.3 mrad (largest at k = 2: 5.3 to 6.3 mrad across k, slightly rising with k), peak torque 0.186 of the limit, foot slip 0.58 mm.

### Acceptance
All 11 checks pass on held-out seeds 1000 to 1009 with the thresholds frozen before the run. The algebraic checks (path, speed,
acceleration) are tight (1e-3 to 1e-4) because they test the chain rule up to resampling error; the torque checks follow the
convexity argument (monotone, ratio at least 4 with 1 % slack); the execution checks (0.02 rad, 0.6, 8 mm) are the EX01 limits.

### Failure analysis
Nothing failed. Limits of what this task shows:
- The ratio has no upper bound. The tuning run gave 18.64 on seed 2, where the k = 1 maximum is almost all gravity and the
  denominator $f(1)-f(0)$ is 0.0007 of the limit. A band such as 1.5 to 4.5 would have failed on a correct implementation.
- The torque falls only slightly with k here (0.19 to 0.17 of the limit) because the move is 0.31 rad and gravity carries the stance.
  A larger move or a swing leg would show the $1/k^2$ term more.
- Below the contact-limited minimum duration $\sqrt{5.774\Delta c/g}$ (0.21 s for a 0.06 m drop, EX01) no k works; the GRF check
  (MP12) rejects it first. k = 0.5 here is 0.6 s, well above.
- The measured joint RMS rises slightly with k (the long, slow move spends more time in the PD loop's low-speed friction region; my inference, not tested).
  Only the two extremes were compared; all are far below the 0.02 rad limit.

### Next task
PB03 (crouch and rise) can set its duration with `scaled`; MP12 shows where the scaling stops being allowed.

---

## MP05 Move a foot along a straight line

Status: **verified** on held-out seeds 1000 to 1009 (`results/MP05.json`, frozen hash in `acceptance.lock.json`).

### Objective
After the body has been shifted over the other three feet, lift the FL foot 0.05 m, move it 0.08 m forward on a straight line
in 1.5 s, return it to the start and lower it. The foot must stay within 10 mm of the line and stop within 10 mm of its end.
A target outside the leg's reach must be refused before anything moves.

### Prerequisites
MP02, MP03 (quintic clock); module 04 (closed-form IK, workspace); `skills/README.md` section 4 (`com_shift`, `foot_paths`).

### Theory
Intuition: say where the foot should be, one 2 ms sample at a time; inverse kinematics turns each position into joint angles; the joint motion is whatever that produces.

**A line in Cartesian space.** With the foot start $\mathbf p_0$ and end $\mathbf p_1$, $\mathbf L=\mathbf p_1-\mathbf p_0$, the plan is
$$\mathbf p(t)=\mathbf p_0+s(\tau)\,\mathbf L,\qquad \tau=t/T,\quad s(\tau)=10\tau^3-15\tau^4+6\tau^5 .$$
The path is the straight segment for any $s$ monotone in $[0,1]$, so the shape (a line) and the timing (the quintic of MP03) are
separate. The peak speed is $\max|\dot{\mathbf p}|=\|\mathbf L\|\,s'(\tfrac12)/T=1.875\|\mathbf L\|/T$. For this robot $L=0.08$ m,
$T=1.5$ s: $1.875\cdot0.08/1.5=0.100$ m/s, which the plan returns with relative error $4.7\times10^{-6}$ (the 2 ms finite
difference of the sampled plan).

**Closed-form IK (module 04).** With the hip at $\mathbf h$ and lateral offset $d$, put $(x,y,z)=\mathbf p-\mathbf h$. The squared distance in the
leg plane is $r^2=y^2+z^2-d^2$ ($r^2<0$ means no solution). Then
$$q_1=\operatorname{atan2}(z,y)-\operatorname{atan2}(s_z,d),\ s_z=-r,\qquad
\cos q_3=\frac{x^2+s_z^2-\ell_1^2-\ell_2^2}{2\ell_1\ell_2},$$
and $q_2$ from the angle of the sagittal vector $(x,s_z)$ and the knee triangle. $|\cos q_3|>1$ again means unreachable. Go2 has
$d=0.0955$ m, $\ell_1=0.213$ m, $\ell_2=0.2130$ m, so the leg's reach is $\ell_1+\ell_2=0.426$ m. There are at most four solutions
(foot below or above the hip, knee branch); `foot_paths` keeps the one nearest the previous sample, which is what makes the joint path continuous.

**Why each sample's FK equals the target.** The solution is algebraic, so $\|\mathrm{FK}(q)-\mathbf p\|$ is rounding error (3e-16 m measured). Since the
plan lies on the line only through its sampled points, the distance of the plan to the line is also rounding error (1.4e-16 m).

**Joint velocity.** $\dot q=J^{-1}\dot{\mathbf p}$ with $J=\partial \mathbf p/\partial q$ (module 04, `jacobian`). Near the start pose of seed 1000
(before `com_shift`) the three column norms are 0.240, 0.221 and 0.213 m, and $\det J=-0.0089$ m$^3$, far from singular (a stretched leg
gives $\det J\to0$). The straight line in $x$ moves almost only the thigh: thigh 1.112 to 0.735 rad (0.377 rad), calf -2.060 to -2.018 rad (0.046 rad),
hip abduction unchanged (0.0444 rad both ends), with $\max|\dot q|$ = 0.477 rad/s (thigh), 0.086 rad/s (calf), 8e-7 rad/s (hip). A check by hand:
$0.100\ \mathrm{m/s}/0.22\ \mathrm{m}=0.45$ rad/s for the thigh, against 0.477 from the plan.

**Branch continuity.** If the solver jumped to the other branch the joint step between two samples would be many times
$\max|\dot q|\,\Delta t$. The task divides the largest step by that product: 1.00002, against a limit 1.5.

**Foot error from joint error.** $\delta\mathbf p=J\,\delta q$. With every joint off by 8.7 mrad in the worst direction the foot error is at most
$\sum_i\|J_{\cdot i}\|\,|\delta q_i|=0.674\cdot0.0087=5.9$ mm. The measured foot RMS is 6.19 mm; the two are of the same size, which is
what the 10 mm threshold (3 joints at the friction band plus contact) assumed. I did not decompose the foot error joint by joint.

**Reach rejection.** The refused target is $p_1$ plus 0.40 m in $x$; on seed 1000 its distance to the FL hip is about 0.52 m, above the 0.426 m
reach. `ik_closed_form` returns no solution, the sample is flagged in `Traj.unreachable`, and the feasibility check (module `feasibility.check`)
fails on `reachable` before any torque is applied. The task needs all three of flag, `infeasible` status and reason, because the flag alone
only says IK failed.

### Implementation
`task_MP05.py` reuses the stage helpers. `mc.gesture_plan` builds the plan from the measured posture: the FL foot rises 0.05 m in 0.8 s
(`ml.line`), follows `ml.line(p0, p0 + [0.08, 0, 0])` in 1.5 s, returns to the start and lowers in 0.8 s, then 0.3 s of hold. Every
Cartesian segment is turned into joint angles by `ml.foot_paths`, which calls module 04's `ik_closed_form` at every 2 ms sample and keeps the
solution nearest the previous one. The skill sequence is `com_shift`, the gesture, `return_to_stand`.

Per seed the task first judges the plan alone: `mg.plan_residual` (forward kinematics of every planned joint triple against the planned
foot), `mg.poly_dist` (distance of every planned foot sample to the segment $p_0p_1$), the peak foot speed from finite differences, and
`mg.joint_jump_ratio`. Then it makes a plan whose end lies 0.40 m beyond the line's end and runs it with `run_skill`: nothing may move, the
status must be `infeasible` and the reason must contain `reachable`. Only then it runs the three skills on the robot and compares the
measured foot trace (module 04 forward kinematics of the logged joints, in the base frame of the plan) with the line.

### Execution
```bash
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP05 --split heldout --video
```
Use the display that `ls /tmp/.X11-unix` shows as yours. Tuning is the same command with `--split tuning` (about 40 s without queueing);
the held-out run, ten seeds, takes a few minutes.

### Demonstration
![MP05 held-out](figures/MP05_foot_line.png)

[![seed 1000](media/MP05_foot_line.png)](media/MP05_foot_line.mp4) [video](media/MP05_foot_line.mp4)

Left: the measured FL foot (base frame, x forward, z up) for the ten held-out seeds, with the planned line drawn for one seed. The
curves are shifted from one another because each seed starts from its own joint offsets and the base frame after `com_shift` differs by a few
millimetres; the proper per-seed comparison is the right panel, which measures each seed against its own line. Middle: each
check of each seed as value over limit, with every point below 1. Right: distance between the measured foot and the line against plan time:
4.9 to 6.3 mm at the start of the segment (0.8 s), a dip to 0.5 to 2.3 mm near 1.4 s, then a plateau of 3.6 to 4.0 mm until the end.
The video shows the amber planned line and the blue trail of the foot.

### Measurement
Worst seed of the ten held-out seeds: plan IK residual 3.4e-16 m, plan distance to the line 1.4e-16 m, peak-speed error 4.7e-6
(relative), joint jump ratio 1.00002, unreachable target refused on all ten; measured line deviation 6.26 mm, endpoint error 4.75 mm,
foot RMS 6.19 mm, joint RMS 8.7 mrad, slip 3.87 mm, peak torque 0.292 of the limit, contact consistency 0.9978, CoM margin 34.1 mm
(smallest). Per-seed spread is small: line deviation 4.88 to 6.26 mm, endpoint error 4.67 to 4.75 mm.

### Acceptance
All 15 checks pass on held-out seeds 1000 to 1009 with the thresholds frozen before the run. The plan checks (1e-6 m, 0.01, 1.5) test
the kinematics and sit about ten orders of magnitude from double precision for the two geometric ones; the execution checks are the
10 mm foot bound (a three-joint worst case of 7.5 mm plus 2.5 mm of contact), 8 mm slip and torque 0.6 of the EX01 controller, 20 mm CoM
margin from the Skill's check, and 0.99 contact consistency (the 2 sample delay at the two lift/touch transitions is 0.01 of 2 s of samples).

### Failure analysis
Nothing failed. What I observed and what it does not show:
- The line is tracked to a constant offset, not a wobble: the distance to the line is 4.9 to 6.3 mm already at the segment start (0.8 s), falls to
  0.5 to 2.3 mm near 1.4 s and then holds 3.6 to 4.0 mm. The endpoint error is 4.67 to 4.75 mm on all ten seeds, and friction scale (0.50 to 0.81) and payload
  (0.02 to 1.4 kg) barely change it. My inference: a deterministic steady-state droop of the PD loop in this posture, not a contact effect; I did not test that by
  changing gains.
- Slip is 2.4 to 3.9 mm across seeds, the largest on seeds 1000 (friction 0.76, payload 0.91) and 1005 (friction 0.54, payload 1.4), and always under the 8 mm limit; it does not
  follow friction alone.
- Contact consistency is the tightest margin (0.9978 at worst; 0.99 required). The 2-sample delay between the plan's lift and the measured contact is by construction a
  fixed cost, so a longer measurement window raises it and a faster segment would lower it.
- The tuning and held-out numbers are within 6 percent except slip (3.10 to 3.87 mm, +25 percent): the held-out set has more low-friction, high-payload draws (seed 1000 and 1005).
- Pitfall: the line is straight in the base frame of the plan. After `com_shift` the base has moved, so the plan is made after the shift and the measurement uses that
  plan's own line (`ex['box']`); comparing with a line planned before the shift adds the shift (centimetres) to the deviation.
- Pitfall: a Cartesian line says nothing about joint-space smoothness. If the path passes near a singularity (stretched or fully folded leg), $\det J\to0$ and $\dot q$ blows up
  even at a gentle foot speed; MP12's reach check and `plan_joint_jump_ratio` here are what catch this. On seed 1000 this line keeps $|\det J|$ between 0.00885 and 0.00905 m$^3$ along the segment.
- Pitfall: a Cartesian straight line only holds if the IK branch stays the same; picking the branch nearest the previous sample is a local choice, not a global one.
- Pitfall: the left panel of the figure overlays ten seeds in one frame; their different starts are not errors.

### Next task
MP06 bends the line into a circle. PB06 (stretch the front legs) and PB09 (wave) use the same `foot_paths` call.

---

## MP06 Move a foot along a circle

Status: **verified** on held-out seeds 1000 to 1009 (`results/MP06.json`, frozen hash in `acceptance.lock.json`).

### Objective
Draw one turn of a circle of radius 0.03 m with the FL foot in the sagittal plane in 2.0 s, starting and ending at the same
point, 0.05 m above the floor at the start (lowest point 0.02 m).

### Prerequisites
MP05.

### Theory
Intuition: the foot goes around a circle, and a circle is a curve that always accelerates, even at constant speed, because the direction keeps changing. That centripetal acceleration is what the joints must provide.

*Circle through a quintic.* With orthonormal $u,v$ and $\theta=2\pi s(\tau)$, $\tau=t/T$, $s(\tau)=10\tau^3-15\tau^4+6\tau^5$:
$$p=c+r(\cos\theta\,u+\sin\theta\,v),\qquad \dot p=r\dot\theta\,\hat t,\qquad
\ddot p=r\ddot\theta\,\hat t-r\dot\theta^2\,\hat n,$$
with $\hat t=-\sin\theta\,u+\cos\theta\,v$ and $\hat n=\cos\theta\,u+\sin\theta\,v$ (so $\hat n$ points from the centre to the foot; the
centripetal term is $-r\dot\theta^2\hat n$). Since $\hat t\perp\hat n$,
$$\lVert\ddot p\rVert=r\sqrt{\ddot\theta^2+\dot\theta^4}=\frac{2\pi r}{T^2}\sqrt{s''^2+(2\pi s'^2)^2},\quad
s'=30\tau^2(1-\tau)^2,\; s''=60\tau(1-\tau)(1-2\tau).$$
Why a time scaling gives a smooth plan: $s,s',s''$ are 0 at both ends, so position, velocity and acceleration of the foot are continuous at
the start and end of the turn; with the IK Jacobian $J$ the joints follow $\dot q=J^{-1}\dot p$ and are as smooth as the curve.

Worked with this robot: $r=0.03$ m, $T=2$ s. The circumference is $2\pi r=0.188$ m, so the mean speed is 0.094 m/s and the peak speed
$1.875\cdot0.188/2=0.177$ m/s at $\tau=\tfrac12$. At $\tau=\tfrac12$, $s''=0$ and $s'^2=3.516$: $\lVert\ddot p\rVert=\frac{0.188}{4}\cdot2\pi\cdot3.516=1.04$ m/s$^2$ (all centripetal). At
the other candidate, $\tau=0.211$ where $s''$ peaks (5.77), $s'=0.833$ and $\lVert\ddot p\rVert=0.047\sqrt{5.77^2+(2\pi\cdot0.694)^2}=0.34$ m/s$^2$,
so the plan's peak is the middle value 1.04, and the task's finite-difference peak matches it to 1.7e-5.
The foot error scale: a joint error $\delta q$ moves the foot by $J\,\delta q$ with column norms about 0.3 m. The measured joint RMS 8.2 mrad times 0.3 m gives
2.5 mm per joint, and three joints add to at most about 7.5 mm, so the observed 5.6 mm RMS is within that bound; the 6 mm top-of-circle shortfall in the figure is the same size.

Pitfall (geometric): "radius error 6 mm" can come from a wrong radius, an off-centre circle or a squashed one; the figure's left panel
separates them. Here the blue loop is an ellipse-like curve: the horizontal extent is 59.5 mm (close to 60 mm), the vertical 48.3 mm. Pitfall (frame): the circle's centre must be defined
from the executed start point; the plan frame and the executed frame differ by the com_shift. Pitfall (constant speed): running the circle at constant
$\dot\theta$ gives a velocity jump at both ends; with $s$ quintic there is none, but the plan then has a peak speed of 1.875 times the mean.

### Implementation
`task_MP06.py`: `make = ml.circle(p0, 0.03, u=(1,0,0), v=(0,0,1))`, the sagittal-plane circle through the lifted start point $p_0$,
centre $c=p_0-r\,u$; `mc.gesture_plan` turns it into joint trajectories with `ml.foot_paths` (module 04 IK, the other three feet
planted) and wraps the curve between a lift of 0.05 m and a lowering. Plan numbers, computed from the plan alone: the distance of every
sample from $c$ (should be $r$), the peak of the second difference of the planned foot positions divided by $\Delta t^2$ against
`closed_form_peak_accel()`, and the joint jump ratio (largest joint step over $\max|\dot q|\Delta t$, which is 1 for a smooth plan and
large when IK flips branch). Robot numbers: `mg.gesture_run` plays com_shift, gesture, return_to_stand with `run_skill` and returns
the measured foot trace (module 04 FK of the logged joints); radial error is $\max|\lVert p-c\rVert-r|$, plane error $\max|y-y_0|$,
closure $\lVert p_{end}-p_{start}\rVert$. The centre $c$ is taken from the executed start point, because com_shift has moved the base
by tens of mm relative to the plan's frame (the plan's first point and the executed start differ by 45 mm in the base frame in seed 1000).

### Execution
```bash
.venv-modules/bin/python tasks/s12_motion-primitives/run.py MP06 --split tuning
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP06 --split heldout --video
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/MP06_video.py   # video alone
```
Tuning takes 39 s; use the display that `ls /tmp/.X11-unix` lists (a missing display makes the recorder switch itself off with a warning, and the numbers still come out).

### Demonstration
![MP06 held-out](figures/MP06_foot_circle.png)

[![seed 1000](media/MP06_foot_circle.png)](media/MP06_foot_circle.mp4) [video](media/MP06_foot_circle.mp4)

Left: the measured FL foot (blue, ten held-out seeds) against the planned circle (orange), both relative to the circle's centre. The blue
loop is 6 mm short of the circle at the top and 2 mm outside it on the right, where it starts and ends; the ten traces lie almost on top of
each other, so the difference from the plan is a property of the controller and the leg, not of the friction or payload draw. Middle: all 14
checks, value over threshold; the two minimum-type checks that sit at 1.0 (success rate, contact consistency) are the ones with no margin to spare by construction, and the radial error is the largest ratio of the maximum-type checks at 0.64. Right: radial error against the fraction of the turn: +2 mm at the start, -6 mm near 0.36
(top), -5.7 mm near 0.64, and -1 mm at the end.

Diagnostic on held-out seed 1000, not part of the acceptance:
- The measured foot starts 6.0 mm below the commanded lifted point (z error -6.0 mm at $\tau=0$, -5.5 mm at $\tau=1$) and the
  steady offset persists around the turn; the mean error over the turn is (-0.1, -0.5, -2.6) mm.
- Along the turn the vertical extent of the measured foot is 48.3 mm, the planned one is 60.0 mm; the horizontal extent is 59.5 mm.
  The top of the circle falls short by about 6 mm (the figure's right panel: radial error -6 mm at 0.36 of the turn, which is
  $\theta=\pi/2$ because $s(0.36)\approx0.25$).
- Delaying the ideal circle by a lag $\ell$ lowers the RMS error from 6.0 mm ($\ell=0$) to a minimum of 5.1 mm at $\ell=0.03$ s, and the
  maximum error rises beyond 0.02 s. So a pure time lag of the PD loop is a minor part; most of the 5.6 mm is a quasi-static
  position offset (sag under gravity plus the joint offsets of the perturbed start, sd 0.03 rad) and a shortened vertical amplitude (my inference: the
  PD loop's finite stiffness under the load of the leg; not tested by changing gains).

### Measurement
Worst seed of the ten held-out seeds: plan radius error 3.1e-16 m, peak acceleration error 1.7e-5, joint jump ratio 1.00003, radial
error 6.39 mm, plane error 2.18 mm, closure error 4.06 mm, foot RMS 5.64 mm, joint RMS 8.2 mrad, slip 3.87 mm, peak torque 0.293 of
the limit, contact consistency 0.9985, CoM margin 35.0 mm. Per seed, the radial error spans 5.43 to 6.39 mm and the foot RMS 4.98 to
5.64 mm over friction scales 0.50 to 0.81 and payloads 0.02 to 1.4 kg.

### Acceptance
All 14 checks pass on held-out seeds 1000 to 1009 with the thresholds frozen before the run. The plan checks (1e-6 m, 2 %, 1.5) test geometry
and algebra, and pass with about ten orders, three orders and 1.00003 of margin, respectively. The execution limits (10 mm foot, 0.02 rad, 8 mm, 0.6, 20 mm) are the
EX01 limits for the same controller; the largest ratios to limit are the radial error (0.64), the foot RMS (0.56) and the closure (0.41).

### Failure analysis
Nothing failed. What the passing numbers do not say:
- Radial and foot errors have the same size (6.4 and 5.6 mm) and 64 % and 56 % of their limits. The 10 mm is derived from EX01's joint friction band, not from a
  requirement of drawing.
- The measured loop is not a circle but a rounded shape with a flat top and bottom (48 mm tall for 60 mm); the radial check is
  not sensitive to which part of the circle is wrong. The single fitted lag explains only 15 % of the RMS (6.0 to 5.1 mm at 0.03 s), so I would not
  expect time scaling alone (a slower turn) to remove the error; a smaller offset needs a stiffer or model-based joint loop. I did not
  run a slower turn or change gains.
- Contact consistency of 0.9985 in seeds 1000 and 1005 is one sample of disagreement at a transition; the limit allows two per transition.
- Closure (4 mm) is not zero because the measured foot starts at $-6$ mm and ends at $-5.5$ mm in z, and the x error changes from +1.5 to -1.4 mm: the return of the same circle at a different offset.

### Next task
MP07 crosses its own path; MP08 reflects the circle onto FR.

---

## MP07 Draw a figure-eight with one foot

Status: **verified** on held-out seeds 1000 to 1009 (`results/MP07.json`, frozen hash in `acceptance.lock.json`).

### Objective
Draw a figure-eight (Lemniscate of Gerono) with the FL foot in 3.0 s: half-width 0.04 m, half-height 0.02 m, crossing at the
start point, 0.055 m above the floor at the crossing.

### Prerequisites
MP06.

### Theory
Intuition: the figure-eight is the circle's machinery with a curve that passes through one point three times. The risk is at the
crossing, where the IK must not switch branch and where the foot must be there at the right time.

*Curve.* $x=a\sin\theta$, $z=\tfrac b2\sin2\theta=b\sin\theta\cos\theta$, $\theta=2\pi s(\tau)$, $a=0.04$ m, $b=0.04$ m. Eliminating $\theta$:
$$\left(\frac{z}{b}\right)^2=\left(\frac{x}{a}\right)^2\left(1-\left(\frac{x}{a}\right)^2\right),$$
the lemniscate of Gerono. At $\theta=0,\pi,2\pi$ both $x$ and $z$ vanish ($\sin2\pi=-2.4\times10^{-16}$), so the foot is at the start
point at $s=0,\tfrac12,1$ and the plan sample at $t=T/2$ is the crossing: the crossing error of the plan, $2\times10^{-16}$ m, checks the
clock and the IK together. The slope there is
$$\frac{dz}{dx}=\frac{b\cos2\theta}{a\cos\theta},$$
which is $+b/a=+1$ at $\theta=0$ and $-1$ at $\theta=\pi$: the two passes cross at 90 degrees. The speed at the crossing is
$\sqrt{a^2+b^2}\,\dot\theta$ with $\dot\theta=2\pi\cdot1.875/3$ at the speed peak of the quintic: $0.0566\times3.93=0.22$ m/s. The curve length
is 0.244 m (numerical integral), a mean foot speed of 0.081 m/s.

*Hausdorff distance.* The measured trace is a sampled polyline, the curve is a function. The symmetric Hausdorff distance is
$$d_H=\max\Big\{\max_i d(P_i,\mathcal C),\ \max_s d(C(s),\mathcal P)\Big\},$$
both measured to the polyline, point to segment. Measured to the vertices only, the distance from a curve point to the sampled plan can be
half the sample spacing; the plan's samples are up to 0.44 mm apart at the speed peak. Worked: a chord of length $h$ on a curve of
curvature $\kappa$ deviates from the arc by the sagitta $\kappa h^2/8$. With $\kappa$ up to 120 /m and $h=0.44$ mm this is
$120\times(4.4\times10^{-4})^2/8=2.9\times10^{-6}$ m at the largest pair; the plan's actual value, 5.9e-7 m, is the maximum over its samples,
where the largest curvature and the largest spacing do not coincide.

*Why the foot shrinks.* The measured trace is FK of the logged joints, so its error is $J\,\delta q$ (module 04 Jacobian, column norms about
0.2 to 0.3 m for the thigh and the calf). Computed torque makes the joint error obey $\ddot e+2\zeta\omega_n\dot e+\omega_n^2e=\ddot q_{des}-\ddot q$, and the residual on the right is
whatever the model does not contain. The simulation has dry joint friction (frictionloss) of 0.2 N m per joint that the controller does not
know (it does know the viscous damping, 2 N m s/rad). A constant disturbance torque $\tau_f$ gives a steady error
$$e=\frac{\tau_f}{I\,\omega_n^2}.$$
Worked with the diagonal of the mass matrix of FL at the start posture of seed 1000 (my computation: 0.0333, 0.0307, 0.0163 kg m^2 for
hip, thigh and knee): $e=0.2/(I\cdot400)$ = 0.015, 0.016 and 0.031 rad. Friction acts against the motion, so it reverses with the
velocity and the foot is held short of the extremes: the measured joint errors on the curve are RMS 0.0096, 0.0138, 0.0209 rad and
maximum 0.016, 0.018, 0.026 rad. The knee moves 0.24 rad in the reference and 0.19 rad in the measurement; $J\delta q$ with $\delta q$ in the
0.02 rad band and a column norm of 0.2 to 0.3 m is 4 to 6 mm, which is the size of the Hausdorff distance, 6.4 mm. The match
is in size, not in detail (my inference: the friction value and the inertia are approximate, and the torque has other terms).

### Implementation
`task_MP07.py`. The curve is `ml.figure_eight(p0, 0.04, 0.04)`: half-width $a=0.04$ m and $b=0.04$ m, so the height reaches $b/2=0.02$ m.
`mc.gesture_plan` lifts the FL foot $h=0.055$ m in 0.8 s (a line), follows the curve in $T=3.0$ s with `ml.foot_paths` (module 04 closed-form
IK; the three stance legs keep their joint angles), and lowers to the start in 0.8 s, then holds 0.3 s. The skill sequence is
`com_shift` (module 08: the body moves until the CoM sits 40 mm inside the triangle of the other three feet), the gesture with
`joint_ct` (module 07 computed torque, $\omega_n=20$ rad/s, $\zeta=1$), and `return_to_stand`. Per seed the task first judges the plan
without physics (`mg.plan_trace`: module 04 FK of the planned joint angles, `mg.hausdorff_poly` against 20000 curve vertices, the
sample at $t_0+T/2$ against the crossing point, `mg.joint_jump_ratio`), then runs the sequence and judges the measured foot trace
(module 04 FK of the logged joint angles) the same way. Both Hausdorff distances are point-to-segment polyline distances.

### Execution
```bash
.venv-modules/bin/python tasks/s12_motion-primitives/run.py MP07 --split tuning
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP07 --split heldout --video
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/MP07_video.py
```
Tuning takes about 57 s for three seeds, the held-out run 148 s. Use the display that `ls /tmp/.X11-unix` lists.

### Demonstration
![MP07 held-out](figures/MP07_figure_eight.png)

[![seed 1000](media/MP07_figure_eight.png)](media/MP07_figure_eight.mp4) [video](media/MP07_figure_eight.mp4)

Left: the planned figure-eight (orange) and the measured foot of every held-out seed (blue), in the base frame, relative to the
crossing. Middle: every check of every seed as value over limit. Right: distance from the measured foot to the curve along the
curve. In this run the measured figure is a smaller, rounder version of the plan: it reaches about +15 and -15 mm in $z$ where
the plan reaches +20 and -20 mm, and about -39 and +37 mm in $x$ where the plan reaches $\pm 40$ mm. The two passes still cross, near
the start point.

### Measurement
Worst seed of the ten held-out seeds: plan Hausdorff 5.9e-7 m, plan crossing $2.0\times10^{-16}$ m, joint jump ratio 1.00003; measured
Hausdorff 6.42 mm, crossing 4.52 mm, foot RMS 5.93 mm, joint RMS 8.07 mrad, slip 3.87 mm, torque 0.295 of the limit, contact
consistency 0.9988, CoM margin 34.6 mm, tilt up to 3.1 deg. For seed 1000 the measured foot spans 76 mm in $x$, 4 mm in $y$ and
30 mm in $z$ where the plan spans 80, 0 and 40 mm. Shifting the measured trace by 40 ms (20 samples) against the plan lowers its RMS
distance from 6.1 to 5.2 mm, so the lag is a small part of the error and the amplitude is most of it.

### Acceptance
All 13 checks pass on held-out seeds 1000 to 1009 with the thresholds written before the run. The three plan checks test algebra
(1e-6 and 1e-9 m, a jump ratio of 1.5 on a ratio of 1.00003); the measured checks use the 10 mm foot error of the circle (MP06), which is
the EX01 joint error of 0.02 rad times a Jacobian column of 0.3 m with 2.5 mm to spare for the soft contact. The worst held-out foot
check is the Hausdorff distance at 64 percent of its limit.

### Failure analysis
The plan Hausdorff distance has the least margin: 5.9e-7 m against 1e-6 m, a factor 1.7. A plan sampled coarser than 2 ms or a curve
with a sharper turn would fail it for discretisation reasons, not because the plan is wrong. The distance has to stay a polyline distance
and the threshold is not the place to absorb that. On the robot the failure to expect is amplitude: a larger lemniscate or a shorter $T$ raises the
joint accelerations the friction has to be overcome for, and $e=\tau_f/(I\omega_n^2)$ grows with the joint friction torque, so the foot
loses height first. Raising $\omega_n$ to 30 rad/s would cut the friction error by a factor of 2.25 on paper;
I did not test it, because the task passes at the module's design value and the acceptance run is the one that counts.

Pitfalls. (1) A crossing error measured as a distance to the curve is always about zero, because the foot is on the curve at the
crossing; measured at the time $t_0+T/2$ it tests the clock. (2) Selecting the IK branch by closeness to the previous sample can flip at
the crossing; the jump ratio of 1.00003 shows that it did not. (3) Comparing sample points to curve vertices reports half the sample
spacing as error. (4) The video recorder needs a live display; check `/tmp/.X11-unix` before starting a render.

### Next task
PB15 (heart gesture) uses `ml.heart`, the same call with another curve.

---

## MP08 Mirror a movement to the opposite leg

Status: **verified** on held-out seeds 1000 to 1009 (`results/MP08.json`, frozen hash in `acceptance.lock.json`).

### Objective
Draw a circle of radius 0.03 m in the frontal $(y,z)$ plane with FL, then the same movement with FR through the mirror
transformation, and show that the two measured traces are mirror images within 10 mm.

### Prerequisites
MP06; module 04 (leg symmetry).

### Theory
Intuition: the left and right legs of the Go2 are reflections of each other in the plane $y=0$. If a left foot draws a circle, the
right foot draws the reflected circle with the reflected joint angles, and nothing needs to be solved again.

*The reflection.* The reflection through the sagittal plane is $S=\mathrm{diag}(1,-1,1)$, with $S^2=I$ and $\det S=-1$. A foot
position maps as $p\mapsto Sp$. A rotation by $\varphi$ about a unit axis $n$ is $R(n,\varphi)=\exp(\varphi[n]_\times)$. For any matrix
$S$ and vector $a$, $S[a]_\times S^\top=\det(S)\,[Sa]_\times$, and $\det S=-1$, so

$$
S\,R(n,\varphi)\,S^\top=\exp\!\big(\varphi\,S[n]_\times S^\top\big)=\exp\!\big(-\varphi\,[Sn]_\times\big)=R(Sn,-\varphi).
$$

An axis of rotation is a pseudovector: the reflection flips the sense of the turn. For the Go2 joints: the hip axis is $x$ and
$Sx=x$, so $S R(x,\varphi) S^\top=R(x,-\varphi)$, the hip angle changes sign. The thigh and calf axes are $y$ and $Sy=-y$, so
$S R(y,\varphi) S^\top=R(-y,-\varphi)=R(y,\varphi)$, the angle is unchanged.

*Forward kinematics of the mirrored leg.* Write the left foot position in the base frame as a chain
$p^{L}(q)=a^{L}+R(x,q_1)\big[b^{L}+R(y,q_2)\big(c^{L}+R(y,q_3)\,e\big)\big]$, where $a,b,c,e$ are the fixed offsets (hip position,
thigh offset, thigh-to-knee, knee-to-foot). Insert $S^\top S=I$ before each factor and use the identity above:

$$
S\,p^{L}(q_1,q_2,q_3)=Sa^{L}+R(x,-q_1)\big[Sb^{L}+R(y,q_2)\big(Sc^{L}+R(y,q_3)\,Se\big)\big]=p^{R}(-q_1,q_2,q_3),
$$

because the right leg's offsets are the reflected left offsets, $Sa^{L}=a^{R}$ and so on (the robot is left-right symmetric, which
module 04 states and the sample check below tests). Hence, with FL$\leftrightarrow$FR and RL$\leftrightarrow$RR exchanged,

$$
q^{R}=(-q_{\text{hip}},\ q_{\text{thigh}},\ q_{\text{calf}})^{L},\qquad p^{R}=S\,p^{L}.
$$

`ml.mirror` applies the left side of this to a whole trajectory (joint angles, velocities, accelerations, stance masks, foot
targets) and `ml.mirror_curve` applies the right side to a base-frame curve.

*Reflecting a parametric curve.* A circle is $c+r(\cos\theta\,u+\sin\theta\,v)$. Its mirror is the circle with centre $Sc$, in-plane axes
$Su$ and $Sv$, same radius. The start $p_0=c+ru$ maps to $Sp_0$ and the centre maps to $Sc=Sp_0-rSu$, not to $c$. This is why
`make_fr` builds the circle from $Sp_0$ and reflects it.

*IK branch.* The two-link leg has an elbow-up and an elbow-down solution. `foot_paths` keeps the solution nearest the previous sample;
starting from the mirrored posture, the nearest branch is the mirrored branch, so the choice is made consistently on both sides.

*The asymmetry measure.* Let $D_L(f)$ and $D_R(f)$ be the measured displacements of the foot from its start at the fraction $f$ of the
curve, resampled on a common grid. The asymmetry is $\max_f\lVert S D_L(f)-D_R(f)\rVert$. If each trace is within $\varepsilon$ of
its own ideal, the triangle inequality bounds the asymmetry by $2\varepsilon$ (and the ideals are exact mirrors), which is where
the 10 mm limit comes from for $\varepsilon\approx5$ mm.

*Worked example, nominal stand.* The FL foot starts at $(0.1922,\,0.1420,\,-0.2664)$ m, lifts 0.05 m to $p_0=(0.1922,\,0.1420,\,-0.2164)$ m and
draws a circle of $r=0.03$ m in the plane spanned by $u=(0,1,0)$ and $v=(0,0,1)$, centre $(0.1922,\,0.1120,\,-0.2164)$ m. At the
quarter-turn point $c+rv=(0.1922,\,0.1120,\,-0.1864)$ m (plan sample at $t=1.518$ s) the FL joints are
$(-0.1659,\,1.1599,\,-2.3147)$ rad. The mirror predicts the FR foot at $(0.1922,\,-0.1120,\,-0.1864)$ m with joints
$(+0.1659,\,1.1599,\,-2.3147)$ rad; the plan built from the reflected curve gives the same foot position and joints, and over the whole
plan the largest joint difference is $4.4\times10^{-16}$ rad, the foot target difference is 0. The swing-leg stance flag goes false
for FL in one plan and for FR in the other: 0 mismatches after `ml.mirror` swaps the columns.

### Implementation
`task_MP08.py`: `make_fl(p0)` is `ml.circle(p0, 0.03, u=(0,1,0), v=(0,0,1))` and `make_fr(p0)` is
`ml.mirror_curve(ml.circle(p0*[1,-1,1], 0.03, u=(0,1,0), v=(0,0,1)))`, with `p0` the lifted start of the swing foot. `plan_numbers(m)`
builds both plans from the nominal stand (`sim.Q_STAND`) and compares `ml.mirror(plan_FL)` with `plan_FR`: largest joint difference,
largest foot-target difference over the legs that have a target (the two target masks must agree), and the number of stance-mask
entries that differ. `seed_fn` then runs the gesture skill sequence (`com_shift`, gesture, `return_to_stand`, from `mp_gesture.gesture_run`)
for FL and then FR on the perturbed robot, takes each side's radial error against its own circle's centre ($p_0-ru$ for FL,
$p_0-rSu$ for FR), resamples each foot's measured displacement on 200 points of the curve fraction, and forms the asymmetry. The plan
numbers are computed on the nominal stand and not on the perturbed one: the random joint offsets are independent between legs, so
on a perturbed start the reflection of the FL plan is not the FR plan.

### Execution
```bash
.venv-modules/bin/python tasks/s12_motion-primitives/run.py MP08 --split tuning
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP08 --split heldout --video
```
Use the display listed by `ls /tmp/.X11-unix`; with a display that is gone the run completes and judges, but the recorder is disabled
and no video is written. Tuning took about 63 s of CPU time on this machine (the wall time of my run was longer because it waited for the shared render lock).

### Demonstration
![MP08 held-out](figures/MP08_mirror_circle.png)

[![seed 1000](media/MP08_mirror_circle.png)](media/MP08_mirror_circle.mp4) [video](media/MP08_mirror_circle.mp4)

Left: the planned circle (amber) and the measured foot traces of all ten held-out seeds, displacement from the start, FR reflected
through $y\to-y$. The two sides lie on top of each other; both are slightly smaller than the plan. Middle: every check of every seed
as value over limit (the `max` checks are below the line; success rate and contact consistency are `min` checks and sit at it, at 1.0 and 0.9985 to 1.0 against thresholds 1.0 and 0.99). Right: $\lVert SD_L-D_R\rVert$ against the fraction of the turn, at most 2.5 mm. The video (13.3 s, seed 1000) shows the FL
gesture and then the FR gesture, with the swing foot and its target circle.

What I saw in my own runs:
- The radial error barely moves between seeds (4.65 to 4.87 mm over friction 0.50 to 0.81 and payload 0.02 to 1.4 kg) while the
  asymmetry moves by a factor of ten (0.24 to 2.47 mm). So most of the 5 mm is a shape error that both legs share, which the
  reflection cancels; the asymmetry measures only the part that differs between the sides.
- Reading the held-out figure (left panel), the measured trace is about 57 mm wide and 53 mm tall against the 60 mm circle, and its
  lower arc sits higher than the plan. That is a smaller, sagging circle, not noise. Cause not isolated (my inference: the tracking lag
  and the weight of the leg on the knee torque).
- Plan check by hand, nominal stand: at the quarter-turn sample (t = 1.518 s) FL foot
  (0.1922, 0.1121, -0.1864) m with joints (-0.1659, 1.1599, -2.3147) rad; FR foot (0.1922, -0.1121, -0.1864) m with joints
  (+0.1659, 1.1599, -2.3147) rad.
- Breaking it on purpose: mirroring the plan without the hip sign flip gives a plan error of 0.589 rad (twice the peak hip angle
  0.2946); also negating the thigh and calf gives 2.329 rad. The honest transformation gives 4.4e-16 rad.
- Geometric check of the pitfall: the FR trace measured against the FL circle's centre is 164 to 224 mm away from the radius (the two
  centres are 0.224 m apart), not a small number, so that mistake cannot hide.

### Measurement
Worst seed of ten held-out seeds: plan joint difference 4.4e-16 rad, foot-target difference 0, stance mismatches 0, radial error 4.87 mm,
foot RMS 5.46 mm, trace asymmetry 2.47 mm, joint RMS 9.36 mrad, slip 3.87 mm, peak torque 0.315 of the limit, contact consistency
0.9985, CoM margin 34.4 mm.

### Acceptance
All 13 checks pass on held-out seeds 1000 to 1009, with thresholds written before the run and frozen with the task hash
2e589ad56443b3e8. The three plan checks are algebra and are held to 1e-6 rad, 1e-9 m and 0 mismatches; the measured checks
use the MP06 limits per side (10 mm) and the asymmetry limit of 10 mm, which is twice the 5 mm each trace may be off.
Slip, torque and the CoM margin are the limits of the other gesture tasks.

### Failure analysis
Nothing failed. What to watch for:
- Radial error of the mirrored side against the wrong centre. The FR circle's centre is $Sc$; measured against $c$ the error is
  164 to 224 mm (geometry: the centres are 0.224 m apart), so the mistake cannot hide, but it fails the task for a measurement reason
  while the plan comparison and the asymmetry stay correct.
- Hip sign. Without the flip the mirrored plan is 0.589 rad off the real FR plan (twice the peak hip angle 0.2946 rad).
- Comparing on a perturbed robot. The joint offsets are random per leg, so the reflected plan only matches on the nominal stand;
  compare plans nominally and measure the robot against its own ideal.
- A small shared error (4.9 mm here) is invisible in the asymmetry. The asymmetry shows a left-right difference, not accuracy; keep the
  radial and RMS checks.
- Limits of the model: the reflection is exact only for a symmetric robot. A real Go2 has different calibration offsets per leg and
  motors with different friction, so the asymmetry would not be zero even with exact commands; the 2.5 mm seen here comes from
  the random initial offsets, the friction scale and the payload, all of which are symmetric in distribution but not in value.

### Next task
PB14 (move both front legs symmetrically) and PB09 (wave) use `mirror` to get the other side for free.

---

## MP09 Execute synchronised leg movements

Status: **verified** on held-out seeds 1000 to 1009 (`results/MP09.json`, frozen hash in `acceptance.lock.json`).

### Objective
Move all four feet at once, on one clock, so that the body pitches 10 degrees nose down with the feet planted (1.5 s), hold
0.3 s, and return in 1.5 s. The four legs must reach half their excursion at the same time.

### Prerequisites
MP05; module 11 (base pose from the feet); `skills/README.md` section 3.4.

### Theory
**One clock.** A joint-space or Cartesian move is $x_i(t)=a_i+s(t/T)\,(b_i-a_i)$. If all four feet use the same $s$, the progress
$\pi_i(t)=(x_i-a_i)\cdot(b_i-a_i)/\lVert b_i-a_i\rVert^2$ equals $s(t/T)$ for every $i$, whatever the length $\lVert b_i-a_i\rVert$. Feet with different
excursions then still start, pass the half point and stop together. For the quintic $s(\tau)=10\tau^3-15\tau^4+6\tau^5$, $s(\tfrac12)=\tfrac12$,
so $t_{1/2}=T/2=0.75$ s for $T=1.5$ s.

**Target.** Planted feet are fixed in the world. Rotating the body by $\theta$ nose down about its origin moves each foot in the base frame to
$f_i'=R_y(\theta)^\top f_i$, with $R_y=\begin{pmatrix}\cos\theta&0&\sin\theta\\0&1&0\\-\sin\theta&0&\cos\theta\end{pmatrix}$ (positive $\theta$ lowers the nose). For FL of the nominal stand, $f=(0.1922,0.142,-0.2664)$ m becomes $(0.2355,0.142,-0.2290)$ m: a chord of $\lVert f'-f\rVert=57.3$ mm. On held-out seed 1000 the four chords are 55.4, 56.0, 59.2, 56.9 mm (FL, FR, RL, RR); the rear feet,
farther from the origin, travel farthest.

**Chord instead of arc.** The foot's true path is an arc of radius $r_i=\lVert f_i\rVert$ ($0.352$ to $0.364$ m on seed 1000). The straight line deviates from it by at most the sagitta
$r(1-\cos\tfrac\theta2)\approx r\theta^2/8$, 1.36 mm at $\theta=0.1745$, and the base refit of the feasibility check reported 0.77 mm at worst. Choosing a line costs
under 1.4 mm of slip, and the rotation needs no per-point IK of its own.

**Skew.** Define $\mathrm{skew}=\max_i t_{1/2,i}-\min_i t_{1/2,i}$ with $\pi_i(t_{1/2,i})=\tfrac12$. The plan gives 0 (4e-15 s of round-off). On the robot each joint loop
delays the reference by about $\tau_\ell\approx 2\zeta/\omega_n=0.1$ s, so $t_{1/2,i}=T/2+\tau_{\ell,i}$ and the skew is $\max\tau_{\ell,i}-\min\tau_{\ell,i}$:
the spread of the lag, not the lag. Measured: lags of 35.5, 32.9, 53.6, 52.6 ms
(my inference: the feed-forward of $\ddot q_\text{ref}$ is why they are below 0.1 s), spread 20.7 ms.

**Pitch from the base quaternion.** $R_y(\theta)$ has $R_{02}=\sin\theta$, $R_{22}=\cos\theta$, so $\theta=\operatorname{atan2}(R_{02},R_{22})$, with no small-angle assumption. A vertical foot error $\delta$ at wheelbase $b=0.387$ m
tilts the body by $\delta/b$: 3 mm is 0.44 degrees, which is what the 0.45 degree shortfall means.

**Pitfalls.**
1. Moving the legs one after another instead of on one clock tilts the body through intermediate postures and loads the first feet to move: the planted feet slip.
2. Start the progress measure from the measured start posture, not the nominal stand; the perturbed start moves $f_i$ by centimetres.
3. Measure skew with each foot's own measured excursion (start to hold value), otherwise friction and the 3 mm foot error shift the half point.
4. Pitch relative to the start pitch of that seed; the absolute pitch carries up to 2 degrees of start tilt.
5. Run the video with a display that exists; a missing display disables the recorder without an error.

### Implementation
`task_MP09.py`: `plan(m, q)` takes the measured start posture, computes each foot's base-frame position $f_i$ with module 04 FK,
builds the down-move with `ml.foot_paths(m, q, {leg: ml.line(f_i, R_y(\theta)^\top f_i)}, 1.5, stance=(True,)*4)` (the four feet share
one quintic clock and the IK of module 04 is solved for all of them), holds the last posture for 0.3 s and builds the return with the same call. The
pitch is read from the base quaternion as $\theta=\operatorname{atan2}(R_{02},R_{22})$ at every step by a small recorder (`Tap`) that
also forwards to the video recorder. `half_times` finds, for each foot, the time its progress along the excursion first reaches 0.5, with
linear interpolation between samples. `mp_common.pin` ties the task to the helper file.

### Execution
```bash
.venv-modules/bin/python tasks/s12_motion-primitives/run.py MP09 --split tuning
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP09 --split heldout --video
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/mp09_video.py   # video only
```
Use the display that `ls /tmp/.X11-unix` lists (after the last reboot only `X0`). With a display that does not exist the recorder switches itself off
and the run writes the figure but no video. Tuning takes about 30 s of simulation.

### Demonstration
![MP09 held-out](figures/MP09_synchronised_legs.png)

[![seed 1000](media/MP09_synchronised_legs.png)](media/MP09_synchronised_legs.mp4) [video](media/MP09_synchronised_legs.mp4)

Left: body pitch change on all ten held-out seeds, which lie on one curve; it rises to about 9.6 degrees at the hold and returns. Middle: every check of every
seed as value over limit (1 = limit); the largest ratio is the measured skew at 0.77. Right: share of excursion covered by each foot,
seed 1000; the four curves are indistinguishable by eye at this scale and cross 0.5 at 0.79 to 0.80 s.

### Measurement
Worst seed of the ten held-out seeds: plan skew 4e-15 s, plan stance residual 0.77 mm, measured skew 23.0 ms, pitch error 0.45 degrees, overshoot 0,
foot RMS 3.9 mm, joint RMS 11.3 mrad, slip 1.90 mm, peak torque fraction 0.182, contact consistency 1.000, no falls. The skew is 77 % of its
limit; everything else uses at most 57 %.

### Acceptance
`acceptance.json` MP09, 12 checks, all passed on seeds 1000 to 1009 with the thresholds unchanged from before the first held-out run. Status verified.

### Failure analysis
No check failed. Where it could: the measured skew is the least safe margin (23.0 of 30 ms). It is a difference between joints of the lag
of a loop with $\omega_n=20$ rad/s, whose nominal lag for a ramp is $2\zeta/\omega_n=0.1$ s: the lag is common to all joints, so only its 20 ms spread
counts. The rear legs lag the front by about 20 ms in my run; I did not isolate why (my inference: the rear knees carry a larger share of the load
and the payload sits behind the front hips). Pitch is measured as the change from each seed's start pitch, because
the perturbed start already tilts up to about 2 degrees. The 0.4 degree pitch shortfall is a vertical foot error of about 3 mm over the 0.387 m wheelbase.

### Next task
PB05 (bow forward) pitches the body the same way with a different centre of rotation; PB03 (crouch) is the same call with a
vertical displacement.

---

## MP10 Blend two movements smoothly

Status: **verified** on held-out seeds 1000 to 1009 (`results/MP10.json`, frozen hash in `acceptance.lock.json`).

### Objective
Join "body down 0.06 m" (1.2 s) and "body sideways 0.04 m" (1.2 s, from the lowered posture) with a 0.5 s overlap so that the
robot does not stop between them, and show that it finishes about 0.5 s earlier than stop and go.

### Prerequisites
MP03 (quintic weight), MP04; `skills/README.md` section 3.3.

### Theory
Intuition: while the first movement slows down, the second speeds up; a weighted average of the two, with a weight that moves
smoothly from 0 to 1, hands over without a jerk.

With $\tau\in[0,1]$ over the overlap of length $T_o$ and weight $w=s_5(\tau)$,

$$
q=(1-w)q_a+w\,q_b,\qquad \dot q=(1-w)\dot q_a+w\dot q_b+\dot w\,(q_b-q_a),
$$

with $\dot w=s_5'/T_o$ and $\ddot w=s_5''/T_o^2$. At both ends of the overlap $w=\dot w=\ddot w=0$ (start) or $w=1$, $\dot w=\ddot w=0$ (end), so
$\dot q$ and $\ddot q$ equal those of $a$ at the start and of $b$ at the end, whatever $q_b-q_a$ is: the blend is $C^2$. With a linear weight,
$\dot w=1/T_o$ at the ends and the velocity steps by $(q_b-q_a)/T_o$. Measured in per-sample steps, a $C^2$ plan has
$\max|\Delta\dot q|\approx\max|\ddot q|\,\Delta t$, which is the bound the check uses (ratio at most 1.5).

*Not stopping.* The middle of the overlap is 0.25 s before the end of $a$, at $\tau=0.79$ of $a$, where $s_5'=30\tau^2(1-\tau)^2=0.82$
(a peak of 1.875) and 0.25 s after the start of $b$, the same value. The joint speed norm there is therefore of the order of 0.4 of the
peak norm.

*Time.* Blended: $1.2+1.2-0.5=1.9$ s of reference. Stop and go: $2.4$ s plus the settling time of each skill, so the saving is at least $0.5$ s.

Take $a(t)$ on $[0,T_a]$, $b(t)$ on $[0,T_b]$, overlap $T_o$, $b$ started at $T_a-T_o$. In the overlap $q=(1-w)a+wb$ with $w=s_5(\tau)$, $\tau=(t-(T_a-T_o))/T_o$.
Differentiating twice,
$$
\ddot q=(1-w)\ddot a+w\ddot b+2\dot w(\dot b-\dot a)+\ddot w\,(b-a).
$$
All $w$-terms carry $\dot w$ or $\ddot w$, which vanish at both ends of the overlap for $s_5$ ($s_5'=30\tau^2(1-\tau)^2$, $s_5''=60\tau(1-\tau)(1-2\tau)$), so
position, velocity and acceleration of the blend match $a$ at the start and $b$ at the end.

**Worked example with this robot's numbers (seed 1000).**
$a$ lowers the body 0.06 m in 1.2 s, $b$ moves it 0.04 m sideways in 1.2 s, both with the feet planted. The blend lasts $1.2+1.2-0.5=1.9$ s.
- Largest $|\ddot q|$ of the blend: 3.109 rad/s$^2$, so the bound is $3.109\times0.002=0.00622$ rad/s per sample. The measured largest per-sample step of the
  quintic blend is 0.006218: ratio 1.00004.
- Largest $|b_0-a(T_a-T_o)|$ over the 12 joints at the start of the overlap: 0.115 rad. The linear weight therefore steps the velocity by $0.115/0.5=0.230$ rad/s
  (measured 0.2247 rad/s at 0.700 s, joint index 8, which is the calf of the third leg in the model's joint order); $0.2247/0.00622=36.1$, the "linear blend jump ratio". The quintic blend has no step at all.
- Speed norm of the 12 joints: peak 1.189 rad/s (during $a$); at the middle of the overlap 0.500 rad/s, so the ratio is 0.421. Alone, $a$ at 0.25 s from its end
  has 0.496 rad/s ($\tau_a=0.79$, $s_5'=0.82$ against the peak 1.875, i.e. 0.44, which the measured 0.417 of $a$'s own peak reproduces to a few percent) and $b$ at 0.25 s
  after its start has 0.310; the blend is 0.500, i.e. the sum is not the "weighted average of speeds" but the weighted average of velocities plus the $\dot w(b-a)$ term.
- Time: 1.904 s against 2.408 s, a saving of 0.504 s. The plan saves exactly the 0.5 s overlap (2.4 s against 1.9 s); the measured completions are 4 ms longer each, 1.904 s and 2.408 s, and their difference is the same 0.504 s on all ten seeds (my inference: the settling time is the same for the blend and for each separate skill; not isolated by an experiment).

### Implementation
`task_MP10.py`: `plans` builds `a` and `b` from the measured posture with `ml.body_shift` ($b$ starts at $a$'s last sample, so both are with the feet planted);
`ml.blend(a, b, 0.5)` and, as the positive control, `ml.blend(a, b, 0.5, kind='linear')`. Plan numbers come from the 2 ms samples: `jump` is the largest absolute
difference of consecutive `qd` rows, divided by `max|qdd| DT` of the quintic blend; the junction speed ratio is the 12-joint speed norm at the sample nearest the middle of the overlap
over the peak norm. On the robot: the blend as one skill, `return_to_stand`, then $a$ and $b$ as two skills (each `run_skill` settles before the next), then `return_to_stand`. The time saved
is the sum of the two stop-and-go completion times minus the blend's completion time.

### Execution
```bash
.venv-modules/bin/python tasks/s12_motion-primitives/run.py MP10 --split tuning
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP10 --split heldout
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/mp10_video.py
```
Tuning takes about 45 s; the held-out run took 147 s. The last command re-runs seed 1000 only, to record the video.

### Demonstration
![MP10 held-out](figures/MP10_blend.png)

[![seed 1000](media/MP10_blend.png)](media/MP10_blend.mp4) [video](media/MP10_blend.mp4)

Left: planned FL knee velocity on held-out seed 1000. The linear weight (red) jumps from -0.47 to -0.69 rad/s at 0.7 s and from 0.26 to 0.18 rad/s at 1.2 s; the quintic
weight (blue) has no step at either end of the shaded overlap. Middle: every check of every seed as value over limit. Right: measured base y; the blended run reaches the
final 39 mm sideways displacement at about 1.9 s, stop and go at about 2.4 s, and the blended curve does not flatten between the two movements.

### Measurement
Worst of the ten held-out seeds: endpoint error 0, velocity jump ratio 1.00004, linear control 36.07, junction speed ratio 0.4126, plan stance slip 6.6 um,
time saved 0.504 s, joint RMS 12.6 mrad, foot slip 4.9 mm, torque 0.271 of the limit, contact consistency 1.000.

### Acceptance
All 12 checks pass on held-out seeds 1000 to 1009 with the thresholds frozen before the run. The 1e-9 endpoint limit tests algebra. The 1.5 limit is the
bound with 50 percent room for the change of acceleration inside a sample; the measured 1.00004 shows how tight it is for a $C^2$ signal. The control limit 10 is
set far below the measured 36 so that it rejects only a plan that has no step. Joint RMS 0.02 rad, slip 8 mm and torque 0.6 are the EX01 limits for the same kind of move.

### Failure analysis
Nothing failed. Limits of what this task shows:
- It shows the plan is $C^2$ and the robot finishes sooner; it does not show the robot moves more smoothly than stop and go. I did not measure measured-acceleration smoothness
  (no check compares the two runs' tracking error).
- A blend only joins movements that are close: here $|b_0-a|$ at the start of the overlap is 0.115 rad. For two movements that are far apart in joint space the blend path in between
  is the straight line from $a$ to $b$, which is not feasible for feet that must stay planted; check with `ml.check` before running (the stance slip check passes here, 6.6 um).
- The time saved equals the overlap: a longer overlap saves more but moves the junction away from rest, and with $T_o\to\min(T_a,T_b)$ the blended path no longer visits $a$'s end posture.
- Pitfall: the blended weight blends joint angles, not feet; the feet stay planted only because $a$ and $b$ are both exact for them and the feet's constraint is nearly linear over 0.115 rad.
- Pitfall: a linear weight looks fine in a position plot; the 0.23 rad/s velocity step only shows in the velocity trace (red curve), which is why the control compares per-sample steps.

### Next task
PB16 (short dance) composes gestures with `blend`; PB17 stops a composed movement part way.

---

## MP11 Pause and resume a movement

Status: **verified** on held-out seeds 1000 to 1009 (`results/MP11.json`, frozen hash in `acceptance.lock.json`).

### Objective
Pause the MP06 circle gesture 0.6 s into its curve and resume it 1.0 s later, so that the robot stops smoothly, holds the posture
and continues the same curve, completing 1.0 s later than without the pause.

### Prerequisites
MP06, MP10; `skills/README.md` section 3.2.

### Theory
Intuition: do not stop the robot; slow the clock. A `Player` runs the plan on its own clock $\sigma$ that advances at a rate
$r(t)\in[0,1]$, $\dot\sigma=r$. The reference follows by the chain rule:

$$
q_{\text{ref}}=q(\sigma),\qquad \dot q_{\text{ref}}=r\,q'(\sigma),\qquad \ddot q_{\text{ref}}=r^2q''(\sigma)+\dot r\,q'(\sigma).
$$

$r$ moves between 1 and 0 along a quintic of $T_r=0.25$ s, so $r$, $\dot r$ are continuous and $\dot q_{\text{ref}}$ has no step; with a hard stop
(a 1 ms ramp) $\dot q_{\text{ref}}$ drops by the whole $q'(\sigma)$ in one sample.

*Time lost.* In a ramp from 1 to 0 the rate is $r=1-s_5(\tau)$ and $\int_0^{T_r}(1-r)\,dt=T_r\int_0^1s_5\,d\tau=T_r/2$, since
$s_5(\tau)+s_5(1-\tau)=1$. The ramp down loses $0.125$ s of trajectory time, the plateau (rate 0) loses all of its time, the ramp up loses
0.125 s again. If resume comes at least $T_r$ after the pause,

$$
\Delta=0.125+(t_{\text{res}}-t_{\text{pause}}-0.25)+0.125=t_{\text{res}}-t_{\text{pause}} .
$$

The total time is the plan duration plus the pause interval, whatever the ramp. Here $\Delta=1.0$ s.

Worked with this robot's numbers: the gesture plan lasts $0.8+2.0+0.8+0.3=3.9$ s, so the paused run ends at $3.9+1.0=4.9$ s; the
measured completion is 4.902 s on all ten held-out seeds. At the pause the largest joint speed of the plan is 0.73 rad/s and the plan's
largest acceleration is 6.2 rad/s². Per 2 ms sample that bounds the velocity step at $6.2\times0.002=0.0124$ rad/s. A hard stop removes
the whole 0.73 rad/s in one sample, which is $0.73/0.0124\approx59$ times the bound; the runs gave 58.1 (tuning) and 58.65 (held-out).
With the ramp, $\dot r$ peaks at $1.875/0.25=7.5$ s$^{-1}$, so the added acceleration term is at most $7.5\times0.73=5.5$ rad/s², below
the plan's 6.2 rad/s²; the measured ratio of 1.00006 says the ramp adds nothing above the plan's own step.

### Implementation
`task_MP11.py` has two parts that share one plan.

1. `player_run(traj, ramp)` drives an `ml.Player` on the 2 ms grid, sends `pause` at skill time 1.4 s and `resume` at 2.4 s as `run_skill`
   does, and records the clock $\sigma$ and the reference joint velocity $\dot q_{\text{ref}}$ at every sample. It runs with the 0.25 s
   ramp and with a 1 ms ramp (the hard stop, a positive control that the check can fail).
2. The robot runs the MP06 circle gesture (FL foot, radius 0.03 m, 2.0 s curve; sequence `com_shift`, gesture, `return_to_stand`) twice:
   once without a pause (`base`) and once with `ml.at((1.4, 'pause'), (2.4, 'resume'))` as the monitor. Both runs start from the same
   perturbed state of the seed (joint offsets of 0.03 rad sd, friction scale 0.5 to 1.0, payload 0 to 1.5 kg).

The plan comes from `mp_common.gesture_plan`, which calls module 04 IK through `ml.foot_paths` for the circle, so the pause changes only
the clock and no other part of the pipeline: the same module 07 computed-torque controller (`joint_ct`) and module 08 stance balance track
the reference.

### Execution
```bash
.venv-modules/bin/python tasks/s12_motion-primitives/run.py MP11 --split tuning
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP11 --split heldout --video
```
Use the display that exists in `ls /tmp/.X11-unix`; on the machine of these runs only `:0` opened (`:1` gave "Failed to open display").
The recorder then falls back to "disabled" without failing the run, which leaves no video; `tasks/s12_motion-primitives/mp11_video.py`
records the video for the first held-out seed afterwards.

### Demonstration
`figures/MP11_pause_resume.png`: left, the planned clock $\sigma(t)$ and the clock the robot followed (logged `tau_ref`), flat for 1.0 s
between the two commands; middle, every check as value over threshold for each seed; right, the largest reference joint speed around the
pause for the 0.25 s ramp and for the hard stop. Video `media/MP11_pause_resume.mp4`: held-out seed 1000, the foot stops mid-circle,
holds for 1.0 s and continues the same circle.

### Measurement
All numbers are held-out (seeds 1000 to 1009, worst seed); tuning values are in the table above.

- Reference velocity step per 2 ms sample with the ramp: 1.00006 times the plan's own bound $\max|\ddot q|\,\Delta t$.
- Same step with the 1 ms ramp: 58.65 times that bound.
- Clock advance during the plateau (0.4 s after the command to the resume): 0 s.
- Trajectory time lost, planned against measured: 4 ms; completion delay of the robot run
  against the unpaused run, minus 1.0 s: 2 ms.
- Largest joint excursion during the plateau: 6.84 mrad. Joint RMS 8.13 mrad. Foot RMS 5.56 mm. Tilt 2.75 degrees. No falls.

### Acceptance
`acceptance.json` MP11, 11 checks, thresholds fixed before the held-out run: success rate 1.0 and no falls; ramp jump ratio at most 1.5;
hard-stop ratio at least 10; plateau clock advance at most 1 ms; lost time within 10 ms in the player and the completion delay within
100 ms on the robot; plateau drift at most 10 mrad; joint RMS at most 0.02 rad; tilt at most 4 degrees; foot RMS at most 10 mm. All pass
on the ten held-out seeds.

### Failure analysis
Nothing failed on the held-out seeds. What can still go wrong, with the numbers from the runs:

- The plateau drift of 6.84 mrad is 68 % of its 10 mrad limit, with the reference standing still. It is the joint friction band again
  (EX01 measured that band). Friction scales from 0.50 to 0.81 gave 6.37 to 6.84 mrad, so the drift does not follow the seed's friction;
  I did not isolate the cause further.
- A pause commanded while the foot is in the air leaves the robot on three legs for the whole pause. The CoM margin held at 33 to 48 mm
  here for 1.0 s; a pause of many seconds, or a larger payload offset, needs the cancel-and-recover path of PB17.
- A pause shorter than $T_r=0.25$ s never reaches $r=0$: the identity $\Delta=t_{\text{res}}-t_{\text{pause}}$ then fails, because the
  ramp up starts before the ramp down has finished. The check uses 1.0 s on purpose.
- A pause command that arrives between two grid samples is applied at the next one; the lost-time error of 4 ms is of that order (I did not separate the two causes).
- The pause is relative to the plan's clock, not the skill's: a gesture starts with `com_shift`, which shifts every command time by its 0.8 s, so the
  task sends the commands at 1.4 s and 2.4 s of skill time for a pause 0.6 s into the curve.
- A pause where $q'(\sigma)=0$ (the start or end of a quintic segment) has nothing to ramp, so the test would not exercise the ramp; the pause is
  placed on the curve, where $q'\neq0$.
- Judging the plateau from the first sample after the command measures the ramp, not the hold; the check starts 0.4 s after the command, past the 0.25 s ramp and the settling.

### Next task
PB17 (return safely from an interrupted gesture) uses `at(..., 'cancel')` and `return_to_stand`; the Player is the clock of every
gesture of stage 13.

---

## MP12 Reject an infeasible movement

Status: **verified** on held-out seeds 1000 to 1009 (`results/MP12.json`, frozen hash in `acceptance.lock.json`).

### Objective
Show that every check of `ml.check` fires for a plan built to break it, that `run_skill` then returns `infeasible` before any
simulation step (the robot and the clock unchanged), and that five plans that are feasible by construction are not rejected.

### Prerequisites
MP02, MP05, MP09; modules 05, 07, 08; `skills/README.md` sections 3.1 and 3.4.

### Theory
Intuition: the check is the answer to "can the robot do this?", asked before it tries. It cannot be better than its list.

*Why a check list can be tested like this.* A check is a predicate $\phi_k(\text{plan})\le \ell_k$ evaluated on the planned samples
alone. Because the plan is a function of $q_0$ and the plan parameters only, `run_skill` can evaluate every $\phi_k$ before the first call to
`mj_step`; if one fails it returns without touching the state, so "moved" is exactly 0.0, not small. The test is therefore an equality, which
is why its threshold is `max 0.0`.

*Speed.* The quintic $q(t)=q_0+\Delta q\,s(\tau)$, $s=10\tau^3-15\tau^4+6\tau^5$, $\tau=t/T$, has $\dot q=\Delta q\,s'(\tau)/T$ and
$s'(\tau)=30\tau^2(1-\tau)^2$, maximal at $\tau=\tfrac12$ where $s'=30/16=1.875$. So

$$
\max_t\frac{|\dot q_j|}{\dot q_{j,\max}}=1.875\,\frac{|\Delta q_j|}{\dot q_{j,\max}\,T},\qquad \text{check}=\max_j .
$$

Worked example on this robot: the FL thigh +0.6 rad and calf -0.8 rad move; the plan takes $T$ below half of the shortest speed-limited time
$T_\text{lim}=1.875\max_j(|\Delta q_j|/\dot q_{j,\max})$ (the largest joint ratio is the calf), so the check reads about 2 (2.08 on seed 0, limit 1).
Two traps: use the $T$ you asked for, not `traj.duration` (for $T=37.4$ ms the last sample is at 38 ms, 1.6 % later), and choose $T$ as a
whole number of $2\Delta t=4$ ms so that $\tau=\tfrac12$ falls on a sample; otherwise the sampled maximum is below the closed form.
I measured an error of 0.0136 with `traj.duration` in the formula, 0.0028 with $T=37.4$ ms (the peak not on a sample) and 2e-16 with $T=36$ ms.

*The fastest crouch.* The feet push but do not pull, so the vertical force on the body is $\ge0$ and $\ddot c_z\ge -g$. A quintic descent of
depth $\Delta c$ has $\ddot c_z=-\Delta c\,s''(\tau)/T^2$ with $s''=60\tau(1-\tau)(1-2\tau)$, whose extremum is $\max|s''|=10/\sqrt3=5.774$ (at $\tau=\tfrac12\pm\tfrac{1}{2\sqrt3}$). Requiring $5.774\,\Delta c/T^2\le g$ gives

$$
T_{\min}=\sqrt{\frac{5.774\,\Delta c}{g}} .
$$

Worked example: $\Delta c=0.0926$ m (the CoM drop that a 0.10 m `body_shift` produces, measured by the check on seed 0) gives
$T_{\min}=\sqrt{5.774\cdot0.0926/9.81}=0.2335$ s. The bisection on the check's `grf` residual (limit 0.02 of $mg$) gives 0.2305 s: 1.3 %. The
0.10 m crouch in 0.20 s of the `grf` plan is under it (residual 0.317), and the crouch of the feasible set in 1.2 s is five times over it.
The curve in the figure is steep: the residual goes from 0.025 at 0.2315 s to 0.0005 at 0.2375 s, so the bound is sharp and the 5 % tolerance is mostly
bisection and the 0.02 residual criterion, not model error.

### Implementation
`task_MP12.py`: `infeasible_plans(m, q)` builds ten plans from the measured start posture, each aimed at one check of `ml.check`;
`feasible_plans(m, d)` checks five plans that are feasible by construction (a 0.10 m crouch in 1.2 s, the 10 degree pitch of MP09, an FL
step gesture and an FL circle after `com_shift('FL')`, the FR mirror circle after `com_shift('FR')`). Each infeasible plan goes through
`ml.run_skill`; the result must have status `infeasible`, the intended check must be in its `reason`, and `d.qpos` and `d.time` must be
unchanged (maximum absolute difference 0.0). The speed check is compared with the closed form on the `joint_speed` plan, and the duration
of the 0.10 m crouch is bisected on the `grf` residual (12 steps between 0.10 and 0.50 s) and compared with the closed form below.
`mp_common.pin` ties the task to the helper file.

### Execution
```bash
.venv-modules/bin/python tasks/s12_motion-primitives/run.py MP12 --split tuning
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s12_motion-primitives/run.py MP12 --split heldout
```
`--video` is ignored: a rejected plan does not move the robot, so there is nothing to record. No simulation step runs for a rejected
plan; the only simulation the task performs is the five feasible plans' `com_shift` and `return_to_stand` between checks.

### Demonstration
![MP12 held-out](figures/MP12_reject_infeasible.png)

Left: for held-out seed 1000, the checks that failed for each plan (rows) against the ten checks (columns); the box marks the intended
check. Every box is filled. Off-diagonal cells are real: the joint-limit plan also fails `stance_slip`, `self_collision` and `body_ground`
(a calf at -3.2 rad drags the foot and folds the leg into the body); the speed plan also fails `stance_slip`, `grf` and `torque`; the
`reachable` plan also fails `com_margin` and `grf` (the IK clamps, so the foot ends elsewhere than the target); the torque plan also fails `grf`. Middle: each
check of each seed as value over limit. Right: the residual of the GRF QP against crouch duration for seed 1000, with the closed form
as a vertical line.

### Measurement
Worst seed of the ten held-out seeds: 10 of 10 plans rejected on every seed, the intended check among the failures 10 of 10, 0 of 5
feasible plans rejected, 0 m of `qpos` and 0 s of clock change before any rejection, speed formula error 2.2e-16, crouch bound error
1.84 % (seed 1004; 0.15 % at the best, seed 1005).

### Acceptance
`acceptance.json` MP12 (6 checks): 10 rejected, intended-check hit rate 1.0, 0 false rejections, 0 m moved, speed formula within 1e-3, GRF
bound within 5 %. Held-out result: verified.

### Failure analysis
- `stance_slip` and `body_ground` were the hard plans. A joint move raising all thighs by 0.4 rad and lowering all calves by 0.8 rad was flagged on 8 of 11
  start postures (0.6 and 1.0 rad: 9 of 11; +0.25 and -0.5 rad was not flagged on tuning seeds 1 and 2), and a deeper `body_shift` (0.25, 0.27, 0.29 m)
  on 9 of 11 (on the rest `reachable` fired without `body_ground`): the slip of a joint-space move depends on the start posture. The
  pitch-like move (front thighs +0.3, rear thighs -0.3 rad) and the deep joint-space crouch were flagged on 11 of 11 start postures (seeds 0 to 2
  and eight others, 2000 to 2007, in neither acceptance set); they are the plans in the task.
- The `torque` plan also trips `grf`, because the GRF QP includes the torque rows: a crouch of 0.12 s peaked at 0.87 of the torque limit and `grf` already
  failed (residual 2.4). The torque check on its own needs a faster plan (0.09 s) than the grf one, and the test accepts the extra failure.
- A check that fires for the wrong reason would still pass "rejected"; that is why the intended check must be among the failures. A rejection
  alone is weak evidence (the off-diagonal cells in the figure show how often several checks fire at once).
- Moved-before-reject uses an equality on floats; it passes because rejection returns before any `mj_step`, not because the tolerance is generous.

### Next task
Every skill of stages 13 to 15 runs through `run_skill` and so through this check. FR12 (detect an obstructed recovery) and PB17 need
the same "refuse, do not move" behaviour for plans that become infeasible at run time.

---

