# 14. Design a skill

| | |
|---|---|
| Goal | Take one new movement, a side sway, from an idea to a skill that another program calls through `/execute_skill`: author it, check it before it moves, preview it, run it with feedback, evaluate it on held-out starts, save it to `skills/library/`, and call it over ROS 2. |
| Time | 2 h: 1 h for the theory and the authoring, 1 h of runs (about 80 s per held-out run, 30 s for the three ROS goals). |
| Before you start | [`skills/README.md`](../skills/README.md) sections 1 to 3 (the skill contract, time scaling, where the body is during a plan); module 08's support polygon ([deep dive](../modules/m08_balance/README.md)); [chapter 7](07-make-it-walk.md). |
| You will learn | how to size a movement from the support polygon before writing code; what `motionlab.check` predicts and how close the physics comes; how a held-out protocol catches a badly chosen check; what changes when a skill runs behind an action server. |

The motion laboratory ([`skills/`](../skills/README.md)) already holds every tool this chapter uses. Its worked example is a
crouch (EX01); this chapter runs the same method on a movement that loads the feet unevenly, and it carries the result one step
further, onto ROS 2. Everything below was run for this chapter; the code is in [`skills/tutorials/`](../skills/tutorials):
`task_SW01.py` (the skill and its measurements), `acceptance.json` (its checks), `call_side_sway.py` (the ROS client).

```
author  ->  check  ->  preview  ->  execute with feedback  ->  evaluate on held-out starts  ->  save  ->  call over ROS 2
```

## The movement and the picture to hold on to

The robot keeps its four feet where they are and moves its body 6 cm to the left, then 12 cm to the right, then back. A table
stands as long as the point under its centre of mass is inside the rectangle of its legs; shifting the body sideways moves that
point toward the left or right edge. How far the body may go is therefore a question about the support rectangle, and it can be
answered with a ruler before anything is simulated. The same question decides a weight shift before a leg lift, a lean into a
step and the posture of the heart gesture in [chapter 15](15-heart-gesture.md).

## Step 1: size the movement from the support polygon

**Margin as a function of the shift.** With all four feet down the support polygon is the convex hull of the four contact
points. For a sideways shift the binding edge is the left (or right) side of the rectangle, a line through two feet with inward
unit normal $n$. The margin of the CoM ground projection $c$ is

$$
\mathrm{margin} = \min_{\text{edges}}\; n^\top (c - a),
$$

with $a$ any point on the edge (module 08 `margin`). Move the body by $s\,u$ with the feet planted ($u$ a horizontal unit vector, $s$
in metres). The trunk moves by $s\,u$; each leg's segments move by less, because the foot stays put. The CoM therefore moves by
$\kappa s u$ with $0 < \kappa < 1$, the mass-weighted share of the shift. Along the left normal $n^\top u = -1$, so

$$
\mathrm{margin}(s) = \mathrm{margin}_0 - \kappa\, s
\qquad\Rightarrow\qquad
s_{\max} = \frac{\mathrm{margin}_0 - \mathrm{margin}_{\min}}{\kappa}.
$$

Units: metres on both sides, $\kappa$ dimensionless. Assumptions: the same edge binds for the whole shift, $\kappa$ is constant
over a few centimetres, the trunk does not roll, and the motion is slow enough that the CoM, not the zero-moment point, is
what must stay inside.

**Worked example (tuning seed 0).** I asked `motionlab.check` for the plan at six amplitudes and read its `com_margin`
(the command is in the first block of Step 2):

| sway $A$ (m) | 0.04 | 0.06 | 0.08 | 0.10 | 0.12 | 0.14 |
|---|---|---|---|---|---|---|
| CoM margin (m) | 0.098 | 0.079 | 0.061 | 0.042 | 0.024 | 0.006 |
| check | pass | pass | pass | pass | pass | `com_margin` |

The slope is $(0.098 - 0.024)/0.08 = 0.925$ m per m, so $\kappa = 0.925$; extrapolating to $s = 0$ gives
$\mathrm{margin}_0 = 0.135$ m, the value EX01 reports for the standing robot ([`skills/README.md`](../skills/README.md)
section 4). The lab's limit is $\mathrm{margin}_{\min} = 0.02$ m, so

$$
s_{\max} = \frac{0.135 - 0.020}{0.925} = 0.124\ \text{m}.
$$

The check accepted 0.12 m and rejected 0.14 m. $\kappa$ matches the crouch chapter's 0.924 for a diagonal shift: the legs are
8.29 kg of the 15.6 kg, but most of each leg's mass is in the hip and thigh, which move with the body.

**The dynamic part.** A quintic move of $\Delta$ metres in $T$ seconds has a peak acceleration $5.774\,\Delta/T^2$
([`skills/README.md`](../skills/README.md) section 3.1). The crossing move is $\Delta = 0.12$ m in $T = 1.6$ s:
$5.774 \times 0.12 / 1.6^2 = 0.27$ m/s². Summing moments about the CoM, the zero-moment point (where the resultant floor force
acts) sits $h\,\ddot c_y / g$ away from the CoM projection, toward the side the body accelerates away from. With $h = 0.27$ m,
$0.27 \times 0.27 / 9.81 = 7.4$ mm. The lateral force the feet must supply is $m\ddot c_y = 15.6 \times 0.27 = 4.2$ N against a
friction limit of $\mu_{\text{pyr}} N = (0.8 \times 0.5/\sqrt2) \times 153 = 43$ N at the lowest friction scale (foot friction 0.8, inscribed pyramid,
[`skills/README.md`](../skills/README.md) section 7). Neither limit binds; the static margin does.

**Decision.** $A = 0.06$ m, which leaves 0.079 m of margin: 40 mm more than the 7 mm the acceleration takes and the 20 mm the lab
requires, kept for the payload and joint-offset perturbations of the held-out starts.

## Step 2: author it

Author the feet, not the joints: a body displacement with the feet planted keeps the stance consistent by construction
([`skills/README.md`](../skills/README.md) section 6, the first bullet, is the failure that taught this). The skill is data:

```python
SPEC = dict(name='side_sway', kind='body', interp='quintic',
            moves=[[[0, 0.06, 0], 1.0], [[0, 0.06, 0], 0.3], [[0, -0.06, 0], 1.6], [[0, -0.06, 0], 0.3], [[0, 0, 0], 1.0]],
            controller=dict(type='joint_ct', wn=20.0, zeta=1.0), precondition='standing',
            safety=dict(max_tilt_deg=25.0, min_base_height=0.10), timeout=1.0, tol=0.03)
```

The crossing move gets 1.6 s for 0.12 m, so its peak speed, $1.875 \times 0.12/1.6 = 0.14$ m/s, equals that of the 1.0 s moves of
0.06 m ($1.875 \times 0.06 / 1.0 = 0.11$ m/s) within a third. `ml.build(SPEC)` turns the dict into a `Skill`; the amplitude sweep
above is

```python
m, d, _ = ml.perturbed_start(0)
for A in (0.04, 0.06, 0.08, 0.10, 0.12, 0.14):
    r = ml.check(m, d, ml.build(spec(A)).plan(m, d)); print(A, r['ok'], r['worst']['com_margin'])
```

## Step 3: check before it moves

`ml.check` sweeps the plan kinematically, fits the base pose to the stance feet at every sample (Umeyama, section 3.4 of the
README) and evaluates joint limits, speed, reach, stance slip, touchdown, self and floor contact, the CoM margin, the GRF QP
(module 08) and the torque from inverse dynamics (module 07). On held-out seed 1110 the nominal plan reported:

| check | worst value | limit |
|---|---|---|
| joint limit margin | 0.78 rad | > 0 |
| joint speed | 0.018 of the limit | 1 |
| stance slip | 5e-8 m | 5 mm |
| CoM margin | 0.083 m | 0.02 m |
| GRF residual | 0.0009 of $mg$ | 0.02 |
| torque | 0.21 of the limit | 0.9 |

and the 0.14 m version failed `com_margin` at 0.0086 m, at $t = 1.0$ s, the end of the first move: the check names the time as
well as the constraint, which is what you need to fix a plan.

## Step 4: preview

`ml.preview(m, report, 'x.mp4')` renders the checked sweep with no physics. It is the cheapest way to see a sign error (a sway
to the right when you meant left) or a foot that leaves the floor in the plan.

<video controls muted playsinline src="../skills/tutorials/media/SW01_preview.mp4"></video>

*Kinematic preview of the plan for held-out seed 1110 (`task_SW01.py`, `--video`), 4.2 s. No physics: the base pose is the
Umeyama fit to the planted feet.*

## Step 5: execute with feedback

`ml.run_skill(m, d, skill, rec, monitor=...)` checks the precondition (four feet loaded, tilt under 5 deg, base still), plans
from the measured posture, checks, then runs module 07's stance computed torque every 2 ms. The monitor can pause, resume or
cancel. With `ml.at((1.2, 'pause'), (2.0, 'resume'))` on seed 1110 the skill succeeded in 5.006 s: the 4.2 s plan, the 0.8 s pause
and 0.006 s to settle. The pause ramps the playback rate $r$ to zero along a quintic over 0.25 s, because the reference velocity is
$\dot q_\text{ref} = r\,q'(\sigma)$ and a step in $r$ would be a velocity step in the reference (README section 3.2).

<video controls muted playsinline src="../skills/tutorials/media/SW01_side_sway.mp4"></video>

*Held-out seed 1110 in MuJoCo, contact forces drawn, 4.7 s. The force arrows grow on the side the body moves toward.*

## Step 6: evaluate on held-out starts

The checks, seeds and perturbations were written in [`skills/tutorials/acceptance.json`](../skills/tutorials/acceptance.json)
before the first held-out run, and that run froze them together with `task_SW01.py` (`acceptance.lock.json`). Each seed draws a
friction scale in [0.5, 1.0], a payload in [0, 1.5] kg on the base and joint offsets of sd 0.03 rad, then settles for 0.5 s.

```bash
.venv-modules/bin/python skills/tutorials/run.py SW01 --split tuning              # 3 seeds, about 37 s
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock \
  .venv-modules/bin/python skills/tutorials/run.py SW01 --split heldout --video   # 10 seeds, 79 s idle, 204 s at load 34; figure, videos, library
```

**The first held-out run failed.** Tuning passed with a worst tilt of 2.56 deg. On held-out seeds 1100 to 1109 every other check
passed, and `max_tilt_deg` was 3.375 against 3.0 on seed 1102. I re-ran the seeds and printed the tilt at the start and its
maximum:

| seed | 1100 | 1101 | 1102 | 1103 | 1104 |
|---|---|---|---|---|---|
| tilt at the start (deg) | 1.62 | 1.74 | 2.53 | 1.72 | 0.68 |
| largest tilt (deg) | 2.28 | 2.67 | 3.37 | 2.21 | 1.48 |
| added by the sway (deg) | 0.66 | 0.93 | 0.84 | 0.49 | 0.80 |

Seed 1102 starts 2.53 deg tilted, from its joint offsets alone; the sway adds less than 1 deg on every seed. A limit on the
absolute tilt scores the start, not the skill. I copied EX01's 3 deg without asking what it measured: EX01's crouch is
symmetric and adds almost no tilt, so the start dominated there too, and its worst seed happened to start lower.

**What I changed, and why the seeds changed with it.** The check became `max_tilt_change_deg` at most 1.5 deg (tilt minus the start
tilt) plus `max_tilt_deg` at most 5 deg, the standing precondition. I chose the new check after seeing held-out data, so seeds
1100 to 1109 can no longer test it without bias: the re-run uses ten fresh seeds, 1110 to 1119. The `changes` entry in
`acceptance.json` names the old hash, the change and the reason; the runner stored it in the lock, and the failed run is kept as
`results/SW01-heldout-run1-failed.json`. The protocol allows one re-freeze per entry, so a second change needs a second entry.

**Result** (`skills/tutorials/results/SW01.json`, hash 8389eba5e68a5a8a, status verified), worst of ten seeds:

| check | measured | acceptance |
|---|---|---|
| success | 10 / 10 | all |
| falls | 0 | 0 |
| joint RMS tracking error | 0.0073 rad | ≤ 0.02 |
| foot RMS tracking error | 3.4 mm | ≤ 10 mm |
| sway reached (half peak to peak) | 0.0645 m | ≥ 0.054 m |
| tilt added by the sway | 0.88 deg | ≤ 1.5 deg |
| largest tilt | 2.78 deg | ≤ 5 deg |
| contact consistency (module 06 detector vs plan) | 1.000 | ≥ 0.99 |
| completion | 4.204 s | ≤ 4.8 s |
| peak torque / limit | 0.254 | ≤ 0.6 |
| largest foot slip | 4.0 mm | ≤ 8 mm |
| 0.14 m sway rejected before motion | yes (`com_margin` 0.0086 m) | yes |
| pause at 1.2 s, resume at 2.0 s | success, 5.006 s | success within 5.6 s |

![SW01 on the ten held-out seeds](../skills/tutorials/figures/SW01_side_sway.png)

*Left: base displacement to the left of the start heading, ten held-out seeds. Right: each seed's value divided by its threshold.*

What I read from the numbers:

- **The body went 4.5 mm further than planned on every seed** (0.0645 to 0.0649 m for 0.060 m). The plan moves the base relative
  to the feet; the trunk also rolls toward the loaded side by the 0.5 to 0.9 deg measured above, and a roll of 0.9 deg at a base
  height of 0.29 m moves the base origin by $0.29 \times 0.0157 = 4.6$ mm (my inference from the two measurements; I did not log
  the leg compression). The check's threshold of 0.9 $A$ was written for an undershoot and is far from binding.
- **The predicted torque is a lower bound again**: 0.21 from the check, 0.23 to 0.25 measured. The check has no feedback torque and
  no joint friction.
- **Measured jerk is 1.7 times the reference** (5.2 to 5.4 rad/s³ against 3.1 to 3.2), as in EX01: feedback adds
  high-frequency content, so compare jerk with the reference's, never with zero.
- **Slip is rolling, not sliding**: 3.7 to 4.0 mm on all seeds, independent of the friction scale (0.58 to 0.99). A slide would
  grow as friction falls.

**What "10 of 10" proves.** If each start fails independently with probability $p$, all ten pass with probability $(1-p)^{10}$.
Ten passes reject, at the 5 % level, any $p$ with $(1-p)^{10} < 0.05$, that is $p > 1 - 0.05^{1/10} = 0.26$. Ten seeds show that
the skill does not fail on a quarter of starts; they do not show it never fails. For a 1 % failure rate at the same confidence
you need $\ln 0.05 / \ln 0.99 = 299$ passing starts. This is why the acceptance also checks margins (every seed's value against its
threshold, right panel of the figure) rather than only success.

## Step 7: save

A held-out run with status `verified` that returns `skill_spec` is written by the runner to
[`skills/library/side_sway.json`](../skills/library/side_sway.json): the spec plus its evidence (task id, command, acceptance hash,
measured values, date). `motionlab.save_skill` refuses anything else, so a skill that only passed its tuning seeds cannot reach
the library. `ml.build(ml.load_skill('side_sway'))` rebuilds it anywhere.

## Step 8: call it over ROS 2

The bridge of [module 18](../modules/m18_ros2/README.md) ("Skills over ROS 2") serves `/execute_skill` for every file in
`skills/library/`. One owner drives the motors at a time: a goal stops locomotion first (phase `stopping`), runs the skill
(`running`), and hands back.

```bash
source env.sh
SP=$(ls -d $PWD/.venv-modules/lib/python3*/site-packages)
ROS_DOMAIN_ID=61 PYTHONPATH=$PYTHONPATH:$SP /usr/bin/python3 skills/tutorials/call_side_sway.py
```

The script starts its own bridge, sends three goals and writes `skills/tutorials/results/call_side_sway.json`. I ran it twice;
the second run shared the machine with a browser-based site check, which shows what wall time depends on:

| goal | result | skill time (s), run 1 / run 2 | wall time (s), run 1 / run 2 | planning, wall (s) | feedback messages |
|---|---|---|---|---|---|
| plain, timeout 15 s | `success` | 4.204 / 4.204 | 8.74 / 9.60 | 2.25 / 2.49 | 52 / 52 |
| cancel 1.0 s (wall) after sending | `cancelled` | 0.81 / 0.90 | 2.30 / 4.84 | 2.28 / 4.81 | 9 / 10 |
| timeout 2 s | `timeout` | 2.21 / 2.30 | 5.70 / 10.08 | 2.45 / 4.59 | 33 / 33 |

The plain goal's metrics returned over ROS match the offline run: completion 4.204 s, peak torque 0.21, foot slip 3.8 mm. The
file keeps the second run.

What surprised me:

- **The cancel never reached the motion.** The bridge plans and checks in a worker thread while locomotion stops; that took
  0.71 to 0.90 s of simulated time per goal and 2.3 to 4.8 s of wall time. My cancel at 1.0 s arrived during planning both times,
  so the skill was cancelled in phase `stopping` with nothing executed (peak torque 0, slip 0). To test a cancel during motion,
  cancel after the first feedback whose phase is `running`, as `test_skills_ros.py` does.
- **The timeout includes the stop and the plan.** With 2 s, 0.7 to 0.8 s went to planning, the skill ran for about 1.2 s of its own
  4.2 s and the bridge then reported phase `holding` (the abort hold) at 2.004 s of skill time before locomotion took over again.
  The `timeout` field is a budget for the whole goal, not for the motion.
- **Wall time is two to two and a half times the simulated time** (8.74 and 9.60 s for 4.2 s of skill): the computed-torque
  controller costs more than one 2 ms physics step per step (module 18 README, "Skill execution runs slower than real time"), and
  planning time doubled when the machine was busy. Any client timeout in wall time must allow for it.

## Pitfalls and checks

- **Size from the polygon first.** Two lines of arithmetic ($\kappa$, $\mathrm{margin}_0$) predicted the check's limit (0.124 m; accepted 0.12, rejected 0.14).
  If the check disagrees with that estimate by more than a centimetre, suspect the plan (a wrong sign, a foot not planted)
  before suspecting the formula.
- **A check that scores the start is not a check of the skill.** Measure what the skill changes (tilt added, height reached)
  and keep a loose absolute limit for safety.
- **Never tune on held-out seeds, and treat seeds you have looked at as tuning seeds.** A logged change is allowed; re-using the
  seeds that motivated it is not.
- **Plan from the measured posture.** `body_shift` starts from `d.qpos[7:19]`. Starting from `sim.Q_STAND` puts the planted feet
  where they are not (20 mm `stance_slip` in the README's lift example).
- **ROS timeouts are wall time on the client and simulated time in the bridge.** The `timeout` field is simulated seconds; a
  client waiting on the result future waits in wall time, here twice as long.
- **Healthy run, quick look**: contact consistency 1.000, slip a few millimetres and flat across friction, peak torque near the
  check's prediction plus 10 to 20 %, tilt added under 1 deg for a four-foot posture skill.

## Expert notes: where the method stops

- The margin is quasi-static. For a sinusoidal sway of 0.06 m at 1 Hz the peak acceleration is $(2\pi)^2 \times 0.06 = 2.4$ m/s² and the ZMP offset 65 mm and the CoM margin is the wrong test; the
  check's `grf` row (a full wrench balance) would then bind first, as it did for the fast crouch in the README.
- `joint_ct` holds the planned stance but does not regulate the CoM. A push during the sway is not rejected; module 08's
  `balance_hold` or module 09's stand gait is the controller for that, and it plugs in as the skill's `controller` factory.
- On hardware the start tilt is not a perturbation you add: it is the state you find. The tilt-change check above is the form
  that transfers; the attitude comes from module 11's estimate instead of the simulator.

## Exercise

Make the sway twice as fast (`traj.scaled(0.5)`), predict the ZMP offset and the inertial torque from the formulas above before
running, then run `check` and the tuning split. The quintic's peak acceleration grows by 4, so expect a 30 mm ZMP offset.
