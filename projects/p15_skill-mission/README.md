# Project 15. A skill mission: walk, greet, climb, fall, get up, come home

| | |
|---|---|
| Goal | Run one mission that uses everything stages 12 to 15 built: navigate to a target, stop and stabilise, greet, return to standing, navigate toward a step, assess it, climb it, come back down, resume navigation and return to the start. One supervisor gives the motors to one controller at a time and logs every handover. Run it on five held-out starts, then again with a 450 N blow that knocks the robot over on the way to the step. |
| Time | 2 h: 30 min reading, about 10 min of runs (five missions in parallel take 4 min of wall time per batch on a quiet machine), the rest reading the logs and the video. |
| Before you start | [Chapter 14](../../docs/14-design-a-skill.md) (skills, the library, `/execute_skill`); [chapter 16](../../docs/16-recover-after-a-fall.md) (recovery and how navigation calls it); stage 14 [FR17](../../tasks/s14_fall-recovery/README.md#fr17-resume-an-interrupted-navigation-mission); stage 15 [TI04](../../tasks/s15_terrain-interaction/README.md#ti04-climb-a-single-step) and [TI14](../../tasks/s15_terrain-interaction/README.md#ti14-detect-and-climb-an-unknown-step). |
| You will learn | how to compose skills, locomotion, terrain controllers and recovery without two of them ever commanding the motors at once; how a traversability decision trades false accepts against false refusals; why the state estimate must be thrown away and rebuilt after a fall; which parts of the mission still read the simulator's ground truth. |

Every terminal starts with:

```bash
cd go2-nav-sim
```

## The mission and the picture to hold on to

Think of a relay race with one baton. The baton is the right to write `d.ctrl`, the twelve motor torques. Four runners can hold
it: `locomotion` (module 09's trot and stand gaits, steered by module 15's Navigator), `skill` (a `motionlab` skill from
`skills/library/`), `terrain` (stage 5's crawl over an edge) and `recovery` (stage 14's FR11 runner). A runner hands the baton
over only when the robot is at rest, and only the supervisor (`Mission.take`) decides who runs next. `Mission.step(tau, who)`
asserts that `who` holds the baton; a violation ends the mission and counts against the acceptance.

```
settle -> walk to (1, 1) -> greet (play bow) -> return to stand -> walk to (2.2, -1.0) -> turn to face +x -> assess the step
       -> line up -> crawl up -> back down -> back off -> walk home
          any walk: FallMonitor fires -> recovery (FR11) -> stand gate (FR15) -> re-localise (FR16) -> walk again (at most 2)
          climb refused or fell: re-localise (or recover), back off, approach again from "walk to (2.2, -1.0)" (at most 2 climbs)
```

The world is module 15's room with the landmark box at (2.0, 0.3) m, plus a step whose edge is at $x = 3.3$ m, 0.70 m deep and
1.2 m wide. Each start draws, from its seed: friction scale in [0.7, 1.0], payload in [0, 1.0] kg, step height in [0.05, 0.09] m,
start position $x \in [-0.4, 0.2]$, $y \in [-0.5, 0.5]$ m and heading in [-0.6, 0.6] rad. Code:
[`mission.py`](mission.py); checks: [`acceptance.json`](acceptance.json), written after the two tuning starts and before any
held-out start.

| step | owner | what runs | reused from |
|---|---|---|---|
| settle | locomotion | joint PD stand for 2 s, gyro averaged, InEKF started at the known start pose | module 15 |
| walk | locomotion | trot, Navigator on the module 14 costmap, InEKF estimate; FR06 `FallMonitor` on the IMU every tick | modules 09, 14, 15; FR06 |
| greet | skill | `stretch_front_legs` (PB06's play bow) from the library | stage 13 |
| return to standing | skill | `motionlab.return_to_stand()` | `skills/` |
| face the step | locomotion | turn in place until the heading error stays under 1.5 deg for 0.5 s | module 09 |
| assess | (none) | TI14's depth-ray fan (2000 rays, range noise 3 mm + 0.2 %), stage 11 `detect_step` and `classify` | TI14, stage 11 |
| line up | locomotion | trot straight until the measured edge is 0.49 m ahead | TI04's verified start range |
| climb, descend | terrain | stage 5 `cross_edge` up, then down walking backwards; a crawl step refused as out of reach is tried with CoM margin 0.03 m, then 0.02 m (stage 5: 0.04 m) | TI04, stage 5 task 5.09 |
| back off | locomotion | 2 s of trot backwards, then stand | module 09 |
| recover | recovery | FR11 runner, FR15 gate, FR16 scan match, new InEKF | FR11, FR15, FR16, FR17 |
| re-localise | recovery | the same stand gate, still second, scan match and new InEKF for a robot that is standing after a refused climb | FR15, FR16 |

## Theory

### 1. Ownership: why handovers happen at rest

Each controller assumes a state it can start from. The trot assumes four feet loaded and a body near the stand height; a skill's
precondition (`motionlab.standing`) demands four feet above 12 N, tilt under 5 deg and a still base; the crawl assumes the edge
0.45 to 0.53 m ahead. A handover at speed would start the next controller outside its assumptions, so every phase ends with
module 09's stand gait until FR15's gate holds (standing, base above 0.27 m, for 0.3 s) or, for a skill, with the skill's own
termination test. The exception is a fall: the FallMonitor takes the motors from locomotion mid-stride, because the trot's
assumptions are already false.

### 2. The traversability decision

The sensor measures the step height $\hat h = h + e$ with $e \sim \mathcal N(0, \sigma_h^2)$. Stage 5 climbed steps up to
$L = 0.11$ m (task 5.08). The rule (stage 11 `classify`) accepts when

$$
\hat h + k\,\sigma_h \le L .
$$

A false accept is a step taller than $L$ that passes. Its probability is largest at $h = L$:

$$
P(\text{accept} \mid h = L) = P(L + e + k\sigma_h \le L) = P\!\left(\frac{e}{\sigma_h} \le -k\right) = \Phi(-k),
$$

with $\Phi$ the standard normal distribution function. With $k = 2$ that is $\Phi(-2) = 0.023$, and it falls quickly above $L$:
at $h = L + \sigma_h$ it is $\Phi(-3) = 0.0013$. The price is a band of false refusals: a step of true height $h$ is refused with
probability $\Phi\big((h + k\sigma_h - L)/\sigma_h\big)$, which is one half at $h = L - k\sigma_h$. With TI14's $\sigma_h =
3.4$ mm, every step under $0.11 - 2 \times 0.0034 = 0.1032$ m is accepted at least half the time, and every step above 0.11 m is
refused at least 97.7 % of the time. The held-out heights (0.051 to 0.087 m) sit well inside the accepted range, so the held-out
runs test the climb, not the decision; the experiment in [Breaking it on purpose](#breaking-it-on-purpose) tests the decision.

### 3. Why the estimate is rebuilt after a fall

The InEKF's process model is leg odometry: a foot in stance does not move. During a fall and a recovery no foot is in stance in
that sense, so every update would be wrong; the supervisor freezes the filter (`sense=False` while the FR11 runner owns the
motors). The robot meanwhile slides and rolls. In the first shove run (seed 2000) the frozen estimate stayed at (2.226, 1.322) m
while the robot came to rest at (2.738, 0.776) m, 0.75 m away (`results/shove.json`, the `log` rows from 17 s to 30 s). The
re-localisation therefore starts from a prior inflated to 1 m and 10 deg (FR16), matches a lidar scan to the landmark box, and
starts a new InEKF at the match. Gravity and gyro bias come from the averages over a still second after FR15's gate.

### 4. The time budget

A mission is six locomotion phases of 2.4 to 13 s (two walks, a turn, the line-up, the back-off and the walk home), a 4.5 s greeting, a 1.5 s return to stand, about 60 s of crawling up and 52 to 56 s of
crawling down: 158 to 170 s of simulated time on the tuning and held-out starts. The 240 s limit in `acceptance.json` is the
tuning maximum (160 s) plus 50 %, set before the held-out runs. A fall adds 10.6 to 11.7 s before the step is reached (section
[5](#5-a-refused-climb-is-not-final)). A refused first climb adds its own crawl, the back-off and a second approach: the one such
mission in `results/shove_history_after-retry-before-margin.json` (seed 2004) took 219.4 s.

### 5. A refused climb is not final

Stage 5's crawl is open loop. It plans each foothold from the terrain model, refuses a step when the leg cannot reach the
planned body pose (`too_far`; the robot is standing when it does), and stops with `fell` when the trunk tilts 20 deg. Starting from the distance TI04
verified does not make it reliable. `results/crawl_sensitivity.json` lists single runs of one start. On seed 2003 without the
blow, wanting the edge 0.47 m ahead after the line-up made the crawl fall (body contact, left rear calf, 64.4 s), while 0.49 and
0.51 m climbed. On seed 2004 the starts without and with the blow stood 0.4885 m and 0.4845 m from the edge with the same heading
to 0.02 deg; the first climbed and the second was refused at 73.9 s with the RR foot 0.26 m behind the RL foot. No start
condition the supervisor can measure separates these, so the mission does not try to prevent the refusal by a better line-up.
It changes what a refusal means. A refused climb leaves the robot standing; the supervisor re-localises (the crawl moved the feet
while the filter ran on leg odometry), backs off, walks to the sensing distance, faces the step, assesses it again and lines up,
once more at most (`MAX_CLIMBS`). A fall during the climb takes the same path after FR11's recovery. If a refused attempt has
probability $q$ and the second attempt is independent of it, both are refused with probability $q^2$; the independence is
the assumption, and the repeated approach (a different stand position, a different foot configuration) is what buys it. The
descent cannot be repeated this way: refused halfway, the robot stands across the edge, rear feet down and front feet up, and
no walk leads from there to a new start.

A refusal for reach has a second remedy inside the crawl. The planned body pose puts the CoM `margin` = 0.04 m inside the triangle of
the three feet that stay down; a smaller margin shifts the body less far over them, and the leg that was out of reach is in reach
again, at the price of 0.01 or 0.02 m of stability margin. The supervisor tries the same step with 0.03 m, then 0.02 m
(`MARGINS`), and logs each use in `margin_relaxed`. Without it, seed 2003's descent was refused at its last step and seed 2004's
first climb at a rear step. With it, both steps were placed at 0.03 m (below). The two values are untuned: 0.03 m placed both
refused steps, and I did not map how much margin the crawl can lose before it falls. (In the shove batch run after FR05's second change, seed 2003's descent was not refused and used no margin retry; Results history.)

## Run it

```bash
.venv-modules/bin/python projects/p15_skill-mission/mission.py tuning     # seeds 0 and 1
.venv-modules/bin/python projects/p15_skill-mission/mission.py heldout    # seeds 2000 to 2004
.venv-modules/bin/python projects/p15_skill-mission/mission.py shove      # the same five, with a 450 N, 0.12 s blow at 17 s
.venv-modules/bin/python projects/p15_skill-mission/mission.py one 2003   # one start, the full record as JSON
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock \
  .venv-modules/bin/python projects/p15_skill-mission/mission.py video 2000 shove
```

Each batch runs its starts in parallel, one process per start. One mission took 229 to 232 s of wall time in the shove batch run
alone, and 281 to 345 s in the tuning and held-out batches, which ran together with a third batch (`wall_s` in the result files).
The held-out and tuning batches, run again after the changes below, reproduced every simulated number of the earlier runs, since
neither takes a path the changes touch. The held-out batch prints one line per start, for example:

```
2000 success [('navigate to target', 'arrived'), ('greet', 'success'), ('return to standing', 'success'), ('navigate to the step', 'arrived'), ('face the step', 'arrived'), ('assess', 'traversable'), ('line up', 'arrived'), ('climb', 'done'), ('descend', 'done'), ('back off and stabilise', 'arrived'), ('return to start', 'arrived')] home 0.085 m, 166 s sim, ...
```

## Results

### Held-out starts (`results/heldout.json`, status verified)

Run again on 2026-12-01 after task FR05 changed (twice) and after the changes under Results history; every simulated value below is the same as in the earlier runs.

| seed | friction | payload (kg) | step (m) | measured (m) | edge, InEKF map (m) | climb up (s) | down (s) | mission (s) | home error (m) | energy (kJ) |
|---|---|---|---|---|---|---|---|---|---|---|
| 2000 | 0.87 | 0.66 | 0.051 | 0.0508 | 3.327 | 60.6 | 54.0 | 165.8 | 0.085 | 10.3 |
| 2001 | 0.83 | 0.20 | 0.069 | 0.0688 | 3.356 | 60.6 | 54.0 | 165.6 | 0.084 | 10.0 |
| 2002 | 0.97 | 0.96 | 0.076 | 0.0756 | 3.338 | 60.6 | 54.0 | 166.3 | 0.076 | 10.6 |
| 2003 | 0.79 | 0.88 | 0.076 | 0.0757 | 3.317 | 65.0 | 56.2 | 170.1 | 0.178 | 9.7 |
| 2004 | 0.89 | 0.29 | 0.087 | 0.0868 | 3.312 | 60.6 | 51.8 | 162.4 | 0.115 | 9.9 |

| check | measured (worst of five) | acceptance |
|---|---|---|
| missions completed | 5 / 5 | all |
| climbs completed | 5 / 5 | all |
| greetings completed | 5 / 5 | all |
| home error | 0.178 m | ≤ 0.35 m |
| mission time | 170.1 s | ≤ 240 s |
| ownership violations | 0 (11 handovers per mission) | 0 |

### With a fall (`results/shove.json`, status verified)

The blow is FR17's: 450 N sideways for 0.12 s, 17 s into the mission, on the walk to the step.

| seed | fell at (s) | recovery, fall to walking again (s) | re-localisation error (mm) | mission (s) | home error (m) | handovers | margin 0.03 m used |
|---|---|---|---|---|---|---|---|
| 2000 | 17.11 | 13.2 | 2.0 | 171.3 | 0.247 | 13 | no |
| 2001 | 17.11 | 12.3 | 31.5 | 172.9 | 0.112 | 13 | no |
| 2002 | 17.11 | 11.9 | 36.4 | 172.5 | 0.229 | 13 | no |
| 2003 | 17.11 | 11.7 | 7.5 | 171.3 | 0.268 | 13 | no |
| 2004 | 17.12 | 13.1 | 64.7 | 173.7 | 0.080 | 13 | climb, RR step at 76.1 s |

| check | measured | acceptance |
|---|---|---|
| missions completed | 5 / 5 | ≥ 0.8 |
| fell and recovered | 5 / 5 | ≥ 0.8 |
| home error | 0.268 m | ≤ 0.5 m |
| ownership violations | 0 | 0 |

No start needed a second climb attempt in this batch. The repeated approach ran once, in the batch before the margin retry existed
(`results/shove_history_after-retry-before-margin.json`): seed 2004's first climb was refused at 73.9 s, the robot re-localised
(12.9 mm), backed off, approached again and climbed; the mission took 219.4 s and ended 0.198 m from the start.

<video controls muted playsinline src="media/p15_mission.mp4"></video>

*Held-out seed 2000 with the shove: walk, play bow, the blow at 17 s and the recovery beside the landmark box, the walk to the
step, the crawl up and back down, the walk home. 171 s of simulated time at 10 times real time, 17 s.*

What I read from the numbers:

- **The assessment measured the step to half a millimetre** (0.0508 for 0.051 m, 0.0868 for 0.087 m), far inside
  TI14's $\sigma_h = 3.4$ mm. The decision threshold uses TI14's value, so it is conservative at this distance.
- **The step edge in the map is off by up to 56 mm** (3.356 m for 3.300 m, seed 2001): that is the InEKF's drift after 30 s of
  walking, not the sensor. The crawl does not use that number. It uses `x_edge_crawl`, computed from the simulator's base
  position, which was within 0.6 mm of the edge on every start (see the limits below).
- **The home error is the Navigator's tolerance plus drift.** The Navigator stops when the estimate is within 0.15 m of the goal;
  the estimate itself was 0.08 to 0.23 m off by the end (`est_error_end_m`). The worst held-out start (2003, 0.178 m) has the
  longest crawl (121 s) and the largest end-of-mission estimate error (0.226 m).
- **A fall cost 11.7 to 13.2 s.** From the blow to walking again; the robot reached the step 10.6 to 11.7 s later than without the
  shove (`navigate to the step` in `shove.json` against `heldout.json`). Every mission still finished, between 171.3 and 173.7 s.
  The recovery is 0.9 to 3.0 s slower per start than before FR05 waited for 1.0 s of quiet (8.7 to 11.1 s in
  `shove_history_before-fr05-quiet-1s.json`); [chapter 16](../../docs/16-recover-after-a-fall.md) shows the same wait in the recovery
  comparison, where an observation before a get-up takes about 1 s longer. The re-localisation error is 2 to
  65 mm against 0.75 m for the frozen estimate. The largest, 64.7 mm on seed 2004, is larger than anything before the FR05 change
  (4.2 to 39.7 mm); I did not trace why.
- **Peak torque was 1.00 of the limit on every mission.** The supervisor records only the peak over the whole mission, not the
  phase it happened in; FR11's rolls saturate (chapter 16) but so do the held-out runs without a fall. Logging the peak per owner
  is the next thing I would add.

## Breaking it on purpose

The held-out steps never test the decision, so I ran seed 2000 with two heights it would not draw:

```bash
.venv-modules/bin/python projects/p15_skill-mission/mission.py one 2000 0.12
.venv-modules/bin/python projects/p15_skill-mission/mission.py one 2000 0.10
```

| step | measured | decision | what happened | mission |
|---|---|---|---|---|
| 0.12 m | 0.1198 m | not traversable ($0.1198 + 0.0068 > 0.11$) | no climb; the robot walked home, 0.109 m from the start, at 45.6 s | failed, `climbed` false |
| 0.10 m | 0.0998 m | traversable ($0.0998 + 0.0068 = 0.1066 \le 0.11$) | climbed and descended (first run: the descent was refused, `too_far: FL foot at [-0.0011 0.1693 -0.3296] m in the body frame`); with the margin retry the last descent step was placed at 0.03 m | success, 167.0 s, home 0.083 m (see below) |

The 0.12 m step was refused as the theory predicts. The 0.10 m step shows what the decision does not look at: stage 5's limit
of 0.11 m (task 5.08) is the largest step the robot climbed **up**, and the rule never asks whether the robot can come back
**down**. The first time I ran this (before the margin retry below), the descent was refused: the front-left foot at
`[-0.0011 0.1693 -0.3296]` m in the body frame was out of the leg's reach.

That first run also reported **success**: `run()` checked that the climb was done and that the last walk arrived, but not the
descent. The supervisor backed off, the trot carried the robot off the 0.10 m edge without a plan, and it walked home (home
error 0.155 m). Nothing fell, which is luck, not design. I changed `run()` so that a refused descent ends the mission where it
stands (the robot standing on the step) and reports it; with the change the same start ended at 141.2 s with `success` false and
the robot on the platform.

With the margin retry the same start, run again for this page, climbs and descends: `success` true, the last step of the
descent (front-left foot, x = 3.24 m) placed with a margin of 0.03 m at 143.4 s, mission 167.0 s, home error 0.083 m. The
refusal was a reach limit of the crawl's 0.04 m margin as much as a property of the step, and I did not look for the height at
which 0.02 m is also refused. The rule accepts steps up to 0.1032 m (section 2); 0.10 m is near that edge.

Two lessons carry over to any composite mission. A traversability decision has to cover every way the robot will leave the
terrain, not only the way it enters. And a mission's success test has to name every step that must succeed; "the last step
arrived" is not enough when an earlier step can fail without stopping the sequence.

## Results history

| run | shove batch | what failed | file |
|---|---|---|---|
| 2026-11-30, before FR05 waited for 1.0 s of quiet | 5 / 5, verified, home error 0.294 m | nothing | `results/shove_history_before-fr05-quiet-1s.json` |
| after the FR05 change, `mission.py` unchanged | 3 / 5 | seed 2004: first climb refused (RR foot too far, 73.9 s), mission walked home; seed 2003: descent refused (FL foot too far, 146.1 s), robot left on the step, home error 3.34 m | `results/shove_history_after-fr05-before-change.json` (the two failures only) |
| climb loop with re-localisation and a second approach | 4 / 5 (status failed: the home error check takes the worst start, 3.34 m) | seed 2004 climbed on its second attempt (219.4 s); seed 2003's descent was refused again | `results/shove_history_after-retry-before-margin.json` |
| plus the margin retry, only for refusals before any phase of the step was logged | 4 / 5 (failed) | seed 2003's refusal was not retried, so it came after at least one phase of its step; seed 2004 climbed at the first attempt through the margin retry | `results/shove_history_after-margin-guarded.json` |
| plus the margin retry, unguarded | 5 / 5, verified, home error 0.276 m | nothing | `results/shove_history_before-fr05-plane-gate.json` |
| after FR05 read the standing tilt from the foot plane, opened its estimate for a rattling body and stopped asking a belly-down label for the quiet time (this page) | 5 / 5, verified, home error 0.268 m | nothing | `results/shove.json` |

Held-out (no blow) and tuning results are the same as before the first FR05 change, to the last printed digit
(`results/heldout_history_before-fr05-quiet-1s.json`, `results/tuning_history_before-fr05-quiet-1s.json`). After the second FR05 change
(table above, last row) the held-out batch was run once more and again reproduced every simulated value
(`results/heldout_history_before-fr05-plane-gate.json` against `results/heldout.json`); the shove batch, run once, changed on two starts: seed 2001's
recovery took 12.3 s instead of 13.2 s (re-localisation 31.5 mm instead of 30.1 mm, home error 0.112 m instead of 0.109 m) and seed 2003's 11.7 s instead of 12.7 s
(7.5 mm instead of 6.3 mm, home error 0.268 m instead of 0.276 m), and seed 2003's descent was no longer refused, so the margin retry was not used on that start.
The other three starts are identical. The cause is on the recovery's second look at the robot: a belly-down label is now committed as soon as the
rest gate opens instead of 1.0 s later. The margin values 0.03 and 0.02 m were not retuned.
The change was developed on the two starts that failed after the FR05 change (seeds 2003 and 2004 with the blow, held-out
seeds seen before the fix) and on the two tuning starts with the blow (seeds 0 and 1, which climbed without any retry before
and after); the held-out split is therefore not blind for those two starts. `acceptance.json` keeps the thresholds,
seeds and conditions unchanged and logs both changes under `changes`.

## Skills over ROS 2

The mission runs in one Python process, with the supervisor calling each controller directly. The same ownership rule is what
the bridge enforces over ROS 2 ([module 18](../../modules/m18_ros2/README.md#skills-over-ros-2)): an `/execute_skill` goal stops
locomotion first, runs the skill from `skills/library/` (the greeting here is one of them), publishes `/skill_state` and
`/safety_state`, and hands the motors back; `/cmd_vel` is refused while a skill owns them. Chapter 14 calls the side sway this
way and measures success, cancellation and timeout. Moving this mission behind ROS would turn each `Mission.take` into a goal on
that action, with the walks on Nav2 instead of the module 15 Navigator.

## Limits

- **The crawl reads ground truth.** Stage 5's `cross_edge` plans on ray casts of the known terrain and reads the base pose from the
  simulator, and the edge position it is given comes from the simulator's base position plus the measured edge distance. The
  measured height and distance come from the depth sensor; the pose does not.
- **FR15's stand gait runs on the simulator state** during the re-initialisation after a fall (FR15's own limitation).
- **The greeting is a four-foot play bow.** The heart gesture of chapter 15 needs the L-shaped rear support and 12 s; it is not
  in the library, so it is not in the mission.
- **The decision covers the climb only.** At 0.10 m the descent was refused before the margin retry and passed with it; I did not
  test heights between 0.10 and 0.1032 m, or margins below 0.02 m.
- **A refused descent is not retried.** Across the edge, with the rear feet down and the front feet up, there is no approach to
  repeat; the mission stops there and reports it (seed 2003 in the second row of the results history). A refused climb is retried
  once, a fall during it twice at most (`MAX_RECOVERIES`).
- **The held-out split is not blind for seeds 2003 and 2004 with the blow**, and the margin values 0.03 and 0.02 m were chosen on
  the refusals those two starts produced (Results history).
- **Five held-out starts** show that the mission does not fail on a third of starts (at 5 %, $(1-p)^5 < 0.05$ for $p > 0.45$); they
  do not bound rare failures. The shove tests one disturbance at one time.

## Pitfalls and checks

- **Assert ownership in the step function, not in the phases.** Every physics step goes through `Mission.step`, so a phase that
  forgets to `take` the motors fails at its first step instead of fighting another controller for a second.
- **End every phase at rest.** The next controller's precondition is your contract; a skill started from a trotting robot fails
  its `standing` precondition and says so.
- **Freeze the estimator when its model is false.** Feeding leg odometry through a roll corrupts the filter; rebuilding it costs one
  scan match.
- **Cap recoveries.** Two per mission here; after that, or a recovery that ends in a safe stop, the mission ends with
  `fell, not recovered`, which is where an operator takes over.
- **Retry only from a state you can start from.** A refused climb leaves the robot standing, so approach, assess and line up are
  repeated; a refused descent leaves it across an edge, so nothing is.
- **Healthy run, quick look**: 11 handovers without a fall and 13 with one; assessment within a millimetre of the true height; the
  line-up move between 0.4 and 0.6 m; mission time 158 to 174 s (219 s with a second climb); `margin_relaxed` empty or one entry.

## Exercise

Move the shove to the walk home (change `SHOVE['t0']` to 160 s). Predict, before running, whether the re-localisation still
works: the landmark box is at (2.0, 0.3) m and the scan matcher needs it in view. Then run `shove` and compare the home errors.
