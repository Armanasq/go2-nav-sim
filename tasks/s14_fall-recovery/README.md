# Stage 14: fall detection and self-recovery

A walking robot falls. What matters for the rest of the system is what happens in the next ten seconds: the robot has to notice
that it fell, stop sending torques that belong to a gait, work out how it is lying, get up, start walking again, and tell the
navigation stack where it is now. This stage builds that chain on the Go2 in MuJoCo, one measurable step at a time:

```
tilt (FR01) -> contact loss (FR02) -> crouch or fall? (FR03) -> fall complete (FR04) -> which posture (FR05)
   -> take the torques from the gait (FR06) -> stand up from prone / left / right / back (FR07-FR10)
   -> any start, any slope, any push, or stop safely (FR11-FR14) -> walk again (FR15)
   -> where am I now (FR16) -> finish the mission (FR17)
```

Push recovery (module 08) and self-righting after a completed fall are different control problems. In push recovery the feet are
on the floor and the controller moves the support polygon under the centre of mass. After a completed fall the feet are in the
air or irrelevant, the body is on the floor, and the controller has to change which part of the body carries the weight.

Method and code: the motion laboratory (`skills/README.md`, package `skills/motionlab`). Specification of the tasks:
`curriculum/skills-spec.md` section C. The ten headings of each task are those of `curriculum/spec.md`.

## Status

Written before any held-out run. A threshold in `acceptance.json` comes from a physical limit, a module number or the spec, and
its `basis` says which. Held-out seeds are run once, after the tuning seeds pass, and freeze the entry together with
`task_<id>.py` (`acceptance.lock.json`). No task has been run on held-out seeds yet.

| Task | Verification | Seeds (tune / held-out) | Code | Status |
|---|---|---|---|---|
| FR01 | detection accuracy | 3 / 10 | none | spec |
| FR02 | contact-state accuracy | 3 / 10 | `task_FR02.py` | tuning-pass (3 seeds) |
| FR03 | false-positive rate | 3 / 10 | detector `fr03_detect.py`, trials not written | spec |
| FR04 | detection latency | 3 / 10 | `task_FR04.py` | tuning-pass (3 seeds) |
| FR05 | classification accuracy | 3 / 10 | `task_FR05.py` | tuning-pass (3 seeds) |
| FR06 | command arbitration | 4 / 10 | `task_FR06.py`, `FR06_arbiter.py` | tuning-fail (4 seeds) |
| FR07 | stable standing | 3 / 10 | none | spec |
| FR08 | recovery completion | 3 / 10 | `task_FR08.py` | tuning-pass (3 seeds) |
| FR09 | recovery completion | 3 / 10 | none | spec |
| FR10 | self-righting | 3 / 10 | none | spec |
| FR11 | success rate | 5 / 50 | none | spec |
| FR12 | safe failure | 3 / 10 | none | spec |
| FR13 | stability on a slope | 3 / 10 | none | spec |
| FR14 | repeatability | 5 / 5 starts x 10 repeats | none | spec |
| FR15 | walking capability | 3 / 10 | `task_FR15.py` | tuning-pass (3 seeds) |
| FR16 | estimator consistency | 3 / 10 | none | spec |
| FR17 | mission completion | 3 / 10 | none | spec |

`spec` means the entry, the README section and the declared measured keys exist and nothing has been run. A task with code
and a tuning result is still not `verified`: only a held-out run that passes gives that status.

## Scenes (`scenes.py`)

Everything here is a starting condition or a ground-truth label. No detector or controller lives in this file.

| Function | What it gives |
|---|---|
| `scene(seed)` | module 15 model with the IMU at site `imu`; friction scale (0.5 to 1.0) and base payload (0 to 1.5 kg) drawn from `default_rng(seed)` in the order of `motionlab.perturbed_start` |
| `fallen(seed, posture)` | the robot lying prone, left, right or inverted, joints limp around `Q_LIE` plus N(0, 0.05 rad), random heading, settled for up to 3 s; redrawn up to 8 times until it rests in the requested posture |
| `random_fallen(seed)` | uniformly random orientation, joint angles uniform inside 0.9 of the range, dropped and settled (FR11) |
| `tilt_floor(m, d, pitch, roll)` | the floor plane rotated about the origin (FR13) |
| `place_blocker(m, d, x, y)` | the box `obst0` (0.8 x 0.2 x 0.30 m) moved next to the robot (FR12) |
| `NAV` | the module 15 box mission: world, start (0, 0, 0), goal (4, 0) (FR16, FR17) |
| `true_posture(d)`, `true_tilt_deg(d)` | labels for scoring only: upright cone 45 deg about world up is standing or prone (height 0.20 m and tilt 5 deg separate them), the cone about down is inverted, between them the sign of the world height of the body y axis picks the side |

![the stage 14 scenes](figures/scenes.png)

`figures/scenes.png` shows four resting postures, an inverted robot on a 10 deg slope and a side-lying robot with the box 0.35 m
away (`scene_figure.py`).

## Shared theory

### The accelerometer as a gravity sensor

Intuition: at rest, an accelerometer does not measure gravity pulling down. It measures the floor pushing up, as a vector in the
body frame. That vector tells you which way up is, and so how the body is lying.

The specific force is $f = R^\top (a - g)$, with $R$ the rotation from body to world, $a$ the world acceleration of the sensor and
$g = (0, 0, -g_0)^\top$. At rest $a = 0$, so

$$
f = g_0\, R^\top e_z = g_0\, u, \qquad u = R^\top e_z, \qquad \theta = \arccos u_z = \arccos R_{33},
$$

with $u$ the world "up" axis written in body axes and $\theta$ the tilt of the body z axis from vertical. Units: $f$ in m/s^2, $u$
dimensionless. A bias $b$ on the accelerometer changes $u$ by $b/g_0$ and so the tilt by at most

$$
\delta\theta \approx \frac{|b_\perp|}{g_0}, \qquad \frac{0.1\ \mathrm{m/s^2}}{9.81\ \mathrm{m/s^2}} = 0.0102\ \mathrm{rad} = 0.58^\circ
$$

for the per-axis bias sd of 0.1 m/s^2 in module 15 (`B0_SD`). When the body accelerates, $f$ is no longer $g_0 u$ and the same
formula gives an error $|a_\perp|/g_0$: a trot with 0.3 g of lateral acceleration misreads the tilt by 17 deg. The fix is to use the gyro
$\omega$ for the fast part and the accelerometer for the slow part, and to trust the accelerometer only when $|\,|f| - g_0\,|$ is small:

$$
\dot u = -\omega \times u + \frac{1}{\tau_c}\,\Big(\frac{f}{|f|} - u\Big)\ \text{ if } \big||f|-g_0\big| < \epsilon,\qquad \dot u = -\omega\times u \text{ otherwise}.
$$

A gyro bias $b_g$ drives $u$ away at $b_g$ rad/s and the correction pulls it back, so the steady error is $b_g \tau_c$: for the 5 mrad/s
bias of module 15 and $\tau_c = 1$ s that is 5 mrad = 0.29 deg. Two numbers to remember: 0.6 deg from the accelerometer bias, 0.3 deg from the gyro
bias; anything larger in a detector comes from acceleration or from the gate.

### How long a fall takes

A limp collapse from the 0.288 m stand to the 0.077 m lying height cannot take less than the free fall of the base through the
difference $h = 0.211$ m:

$$
t_{\min} = \sqrt{\frac{2h}{g_0}} = \sqrt{\frac{2 \times 0.211}{9.81}} = 0.207\ \mathrm{s}.
$$

A detector that raises the alarm within 0.20 s of the start of a collapse acts before the body arrives; one that needs 0.5 s
only reports it. FR03 and FR06 use this number.

### The robot, in numbers

From the MuJoCo model (module 15 build, queried for this stage): mass 15.61 kg (trunk 7.33 kg, four legs 2.07 kg each: hip 0.678,
thigh 1.152, calf 0.241), weight $W = 153.1$ N, trunk a box 0.376 x 0.094 x 0.114 m, thigh and calf 0.213 m, torque limits 23.7
N m (hip, thigh) and 45.43 N m (calf), joint speed limits 30.1 and 20.06 rad/s. Standing base height 0.288 m, lying (legs folded,
`Q_LIE`) 0.077 m. The legs are 0.53 of the mass, which is why moving them moves the centre of mass.

### Statics of getting up

Each foot carries $W/4 = 38.3$ N when four feet are down. In the sagittal plane of one leg the torque at a joint is the force times
the horizontal distance from the joint to the foot (all quantities in the leg plane, $\ell = 0.213$ m, thigh angle $q_2$, calf
angle $q_3$, foot below the hip when the sum of the two projected lengths cancels):

$$
x_\text{knee} = \ell \sin q_2, \qquad x_\text{foot} = \ell\,(\sin q_2 + \sin(q_2 + q_3)), \qquad \tau_\text{knee} = F\,(x_\text{knee} - x_\text{foot}),\quad \tau_\text{thigh} = F\,(0 - x_\text{foot}).
$$

At the standing posture $(q_2, q_3) = (0.9, -1.8)$: $x_\text{foot} = 0.213(\sin 0.9 + \sin(-0.9)) = 0$, so the thigh torque is 0 and
the knee torque is $38.3 \times 0.213 \sin 0.9 = 38.3 \times 0.167 = 6.4$ N m, 0.14 of the 45.43 N m limit. At the folded
posture $(1.35, -2.65)$ the knee is 0.205 m ahead of the foot, $38.3 \times 0.205 = 7.9$ N m, 0.17 of the limit. Standing up quasi-statically uses under a
fifth of the motor capability; what limits a recovery is geometry (reach, collisions with the floor) and the dynamics of the
rolling part, not the weight of the stand-up itself. Heights check: $0.213\,(\cos 0.9 + \cos 0.9) = 0.265$ m plus the 0.022 m
foot sphere is 0.287 m, the 0.288 m of module 09.

### Rolling over the body edge

Lying on its side, the robot rolls onto its belly when the centre of mass passes vertically over the floor edge about which it
pivots. The edge is a distance $d$ from the centre of mass: half the trunk height, 0.057 m, from the left or right side; half
the width, 0.047 m, from the back. Moving the legs moves the centre of mass by $\Delta c = (m_\text{legs}/M)\,\Delta y_\text{legs}$, so

$$
\Delta y_\text{legs} \ge \frac{d}{m_\text{legs}/M} = \frac{0.057}{0.53} = 0.108\ \mathrm{m}\ \text{(side to belly)},\qquad \frac{0.047}{0.53} = 0.089\ \mathrm{m}\ \text{(back to side)},
$$

the mass-weighted displacement of the legs toward the belly side. The torque about the edge at the tipping point is $W d = 153.1 \times 0.057 = 8.7$ N m, shared
over eight leg joints that can carry 23.7 N m each. The roll needs a small displacement and a small torque; it fails when the legs
cannot reach the place that makes the displacement (a joint limit or the floor in the way) or when the floor does not let go of a
leg. That is why FR08 to FR10 are measured on joint speed, joint limits and the stand at the end, and FR12 on a blocked roll.

## Files

| File | Role |
|---|---|
| `acceptance.json` | per task: checks, tuning and held-out seeds, conditions, basis; the `changes` log |
| `acceptance.lock.json` | written by held-out runs only |
| `run.py` | `python run.py <id>\|all [--split tuning\|heldout] [--video]` dispatches to `task_<id>.py` (`motionlab.stage_main`) |
| `task_FRxx.py` | `run(args)` returning `measured`, `per_seed`, `outputs`; a spec-only task declares `MEASURED` and raises `NotImplementedError` |
| `scenes.py`, `scene_figure.py` | MuJoCo scenes and their figure |
| `fr03_detect.py`, `FR06_arbiter.py` | helpers of FR03 and FR06 (not covered by the frozen hash, which covers `task_<id>.py`) |
| `tests/test_stage.py` | 17 tasks present, ten headings, checks name measured keys, seeds disjoint, results re-judge, lock and changes agree |
| `results/`, `figures/`, `media/` | `<id>.json` (held-out), `<id>-tuning.json`, PNG figures under 400 KB, H.264 videos under 20 s and 4 MB |

```bash
cd go2-nav-sim
.venv-modules/bin/python -m pytest -q tasks/s14_fall-recovery/tests           # no simulation, a few seconds
DISPLAY=:1 MUJOCO_GL=glfw flock /tmp/go2_render.lock \
  .venv-modules/bin/python tasks/s14_fall-recovery/run.py FR05 --split tuning        # as often as needed
DISPLAY=:1 MUJOCO_GL=glfw flock /tmp/go2_render.lock \
  .venv-modules/bin/python tasks/s14_fall-recovery/run.py FR05 --split heldout --video   # acceptance, freezes the entry
```

---

## FR01 Detect excessive body tilt

Status: **spec**. No code and no run.

### Objective
From the IMU alone, estimate the tilt of the body and raise an alarm when it exceeds 30 deg. Hypothesis: the gated complementary
filter of the shared theory keeps the tilt error under 3 deg RMS through a tip-over and raises the alarm within 0.08 s of the true
crossing, with no alarm in trot, stand or crouch. Refuted by one missed tip, one false alarm, or a crossing latency above 0.08 s on
any held-out seed.

### Prerequisites
Module 06 (IMU noise model), module 11 section on attitude, module 15 `Proprioception`; FR02 for the force path that FR01 does not use.

### Theory
Gravity direction, the filter and the two error terms (0.58 deg accelerometer, 0.29 deg gyro) are in the shared theory. Why 30 deg:
a trot of module 09 stays under 12 deg of tilt, the posture classes of FR05 change at 45 deg, and a tip passes 30 deg at about 2 rad/s,
so 30 deg leaves about 0.2 s before the body is past the class boundary. The latency budget is 0.08 s, 9 deg of rotation at 2 rad/s.
Worked check: the static error budget is $3\sqrt{0.58^2 + 0.29^2} = 1.9$ deg at three sigma, so the 3 deg RMS threshold leaves
about 1 deg for the acceleration during the tip. Samples within 3 deg of 30 deg are not scored, because a 1.9 deg error moves the label there.

### Implementation
`task_FR01.py`: `MEASURED` lists the keys. Planned: per seed five scenarios on `scenes.scene(seed)` (slow tip by a ramped torque on the base
about a horizontal axis, fast tip by a 0.2 s pulse as in FR02, trot of module 09 for 3 s, stand 3 s, crouch of EX01); sensors from
module 15 `Proprioception`; the estimator is the filter above with $\tau_c = 1$ s and gate 0.1 g.

### Execution
```bash
.venv-modules/bin/python tasks/s14_fall-recovery/run.py FR01 --split tuning     # raises NotImplementedError until built
```

### Demonstration
Not produced. Planned: estimated and true tilt against time for the fast tip, with the 30 deg line and the alarm instant.

### Measurement
Not run.

### Acceptance
`acceptance.json` FR01: sample accuracy at least 0.98, RMS error at most 3 deg, crossing latency at most 0.08 s, no missed tip, no
false alarm, trot tilt at most 12 deg (scenario check).

### Failure analysis
Not run. Likely failure to look for first: a trot step makes $|f|$ differ from $g_0$ by more than the gate, the filter coasts on the
gyro and the bias grows; plot $|f|/g_0$ against time next to the tilt error.

### Next task
FR03 uses the tilt estimate as one of its rules; FR06 uses it to take the torques from the gait.

## FR02 Detect loss of normal foot contact

Status: **tuning-pass (3 seeds)**. Code `task_FR02.py`; held-out not run.

### Objective
Say, per foot and per 2 ms sample, whether the foot is on the floor, and raise an alarm when a foot that the controller expects to be on the
floor is not. Hypothesis: the module 06 detector (moving average and hysteresis) with a gait schedule detects every real loss of contact
within 0.10 s and never alarms through a trot, where feet leave the floor by design. Refuted by a missed event, a false alarm,
or an alarm in the trot of a monitor that has the schedule.

### Prerequisites
Module 06 (`detect_contact`), module 09 (gait schedule), stage 3 (standing).

### Theory
The foot normal force is measured with noise of sd 3 N (module 06). A moving average over $W = 15$ samples (30 ms) lowers the noise sd to
$3/\sqrt{15} = 0.77$ N and delays the signal by $(W-1)/2 = 7$ samples = 14 ms. A hysteresis (on at 3.5 N, off at 1.0 N) keeps a
force near the threshold from chattering: the gap of 2.5 N is 3.2 sigma of the filtered noise. A required foot is one that the schedule
says is in stance, from 60 ms after touchdown to 30 ms before lift-off; if it reads off for 10 samples (20 ms) the alarm is raised.
Worked estimate of the accuracy: a foot makes two transitions per 0.45 s trot cycle and each is misread for about 14 ms plus the rise time,
so about 6 % of samples are late; the measured trot accuracy must then be above 0.92, the threshold. Without the schedule, a monitor that
requires all four feet always must alarm at every swing: the control experiment `schedule_free_alarms_min`.

### Implementation
`task_FR02.py`: `simulate(kind, seed)` for `trot` (module 09 trot, 3 s), `tip` (torque pulse about a horizontal world axis, 45 N m roll, 75 N m
pitch, 0.2 s) and `drop` (base lifted 0.05 to 0.15 m and released); `score()` compares with `truth_contact` (MuJoCo contact geometry);
`alarm_signal()`; baseline `plain_threshold` (6 N, no filter).

### Execution
```bash
DISPLAY=:1 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s14_fall-recovery/run.py FR02 --split tuning
```
Tuning: 3 seeds x 3 scenarios, about 20 s.

### Demonstration
![FR02 tuning](figures/FR02_loss_of_contact_tuning.png)

### Measurement
Tuning seeds 0, 1, 2 (`results/FR02-tuning.json`, tuning-pass). Worst-run accuracy 0.9718, mean 0.9846; the plain 6 N threshold of module 06 gets a mean of 0.9598 on the same samples. Six loss events (three tips, three drops), none missed, no false alarm; latency 0.022 to 0.046 s (mean 0.035 s). The tip drives the tilt to 180 deg (the robot ends on its back), the trot keeps the base above 0.2834 m, and the monitor without the gait schedule alarmed 15 times in the 3 s trot on its quietest seed. In the figure the trot has about nine cycles in 3 s, a period near 0.33 s, shorter than the 0.45 s used in the estimate, and the accuracy loss is 2.8 %, not 6 %: the force rises within a few samples at touchdown, so the late-by-14 ms estimate was pessimistic.

### Acceptance
`acceptance.json` FR02: accuracy min 0.92 and mean 0.96, no missed event, no false alarm, latency in [-0.10, 0.10] s, tip reaches 30 deg, trot keeps the
base above 0.20 m, the schedule-free monitor alarms in the trot.

### Failure analysis
Pitfall in the figure code: a dictionary literal evaluates every value, so a title table that reads `r['axis']` fails for the trot run, which has no axis; use `r.get`. Open: the held-out conditions include friction 0.5, where a
tipping robot slides and the feet unload more slowly; look at the latency of the lowest-friction seeds first. The tuning seeds have three loss events per scenario type, so a missed event on a held-out seed would be the first sign that the 20 ms confirmation is too long for a soft touchdown.

### Next task
FR03 combines contact loss with tilt and joint tracking; FR04 uses the foot load at rest.

## FR03 Distinguish crouching from falling

Status: **spec**. The detector (`fr03_detect.py`) and the trial helpers in `task_FR03.py` are written; the stage entry `run(args)` is not.

### Objective
Stay silent through controlled crouches (including a fast one, a play bow, lying down and a bump the robot survives) and alarm on falls (limp
collapse, shoves), using the IMU, the encoders and the foot-contact flags. Hypothesis: a crouch keeps the joints on their commanded path and
the feet down, while a fall breaks one of the two; a rule set on tilt, tilt prediction, joint tracking error and feet-up time separates them with
no false alarm in 50 crouch trials and an alarm within 0.20 s on every fall. Refuted by one false alarm in 50, or one missed fall.

### Prerequisites
FR01, FR02, motionlab skills (EX01 crouch), module 15 `Proprioception`.

### Theory
A crouch is a commanded motion: the encoders follow the reference $q_\text{ref}$, the feet stay loaded, the tilt stays small. A fall is the loss
of one of these. The detector fires when any rule holds: $\theta > 45$ deg; $\theta + t_p\,|\omega_h| > 60$ deg with $t_p = 0.2$ s (the tilt $0.2$ s
ahead, from the roll and pitch rate $\omega_h$); $\max_j |q_j - q_{\text{ref},j}| > 0.3$ rad (a leg is not carrying the load); at most one foot down for 60 ms.
Worked numbers: the play bow pitches the body about 10 deg and the prediction gives $10 + 0.2 \times 0.3 \cdot 57.3 = 13$ deg for its 0.3 rad/s pitch
rate, 47 deg below the 60 deg rule; a limp collapse leaves the joint tracking error above 0.3 rad within 50 ms because the PD torque disappears, which is
inside the free-fall time of 0.207 s. The alarm must come before the body hits the floor, hence the latency threshold 0.20 s.

### Implementation
`fr03_detect.py` `Detector(acc0).update(gyro, acc, contact, dt, q, q_ref)`; `task_FR03.py` `Watch` (sensors, detector and truth log), `run_crouch`,
`run_fall`. Missing: the aggregation into `MEASURED` (listed in the file) and the figure.

### Execution
```bash
.venv-modules/bin/python tasks/s14_fall-recovery/run.py FR03 --split tuning     # NotImplementedError until run() is written
```

### Demonstration
Not produced. Planned: the four rule signals for a bow and a limp collapse on one time axis.

### Measurement
Not run.

### Acceptance
`acceptance.json` FR03: 5 crouch trials per seed (50 on the held-out seeds), 0 false alarms, every fall detected, alarm latency at most 0.20 s, crouch tilt at most 15 deg (scenario check).

### Failure analysis
Not run. Risk to test: the lying-down crouch reaches `Q_LIE` slowly with a commanded tracking error; if the reference is not passed to the
detector it reads as a fall.

### Next task
FR04 declares the fall complete; FR06 takes the gait's torques as soon as FR03 fires.

## FR04 Detect a completed fall

Status: **tuning-pass (3 seeds)**. Code `task_FR04.py`; held-out not run.

### Objective
Say that the body has come to rest in a posture that is not standing, soon after it actually stopped. Hypothesis: a body at rest with
the feet carrying under 0.6 of its weight is on the floor; the detector needs 0.20 s of quiet gyro and constant specific force, so the latency lies between 0.2 and 0.4 s.
Refuted by a missed fall, an alarm on anything that ends standing, or a latency above 0.40 s.

### Prerequisites
FR02 (foot load), FR05 (what the posture is), module 15 sensors.

### Theory
Quiet means three things at once: $|\omega| < 0.05$ rad/s (gyro bias sd 5 mrad/s and noise 1.6 mrad/s at 250 Hz give 3 sigma under 0.02 rad/s),
$\big||f| - g_0\big| < 0.3$ m/s^2 (3 sigma of the accelerometer bias 0.1), and $|f_k - f_{k-1}| < 0.3$ m/s^2 (the specific force vector is constant).
Held for $T_d = 0.20$ s, the detector declares rest; with the load $L = \sum F_z / (M g_0) < 0.6$ it declares a fall. The latency is $T_d$ plus the
time between the true rest (speed under 0.02 m/s, angular speed under 0.2 rad/s) and the first quiet sample, so at least 0.2 s.
Worked example: standing, $L = 1.0$; lying belly-down the feet are folded and carry about 0, $L \approx 0$; a robot standing on three feet has $L \approx 1$ and is not
a fall; 0.6 lies between the two with margin on both sides.

### Implementation
`task_FR04.py`: `FallDetector` (`update(t, gyro, acc, load)`), five kinds per seed (`fall`: motors off and a horizontal push of 0.15 s, `stumble`: the same push, 100 to 200 N, with the stance controller still holding, `stand`, `crouch` (EX01 skill), `trot` in place), `finish()` labels with the final true posture and the true rest time.

### Execution
```bash
DISPLAY=:1 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s14_fall-recovery/run.py FR04 --split tuning
```
Tuning: 3 seeds x 5 kinds, 70 s.

### Demonstration
![FR04 tuning](figures/FR04_detect_completed_fall_tuning.png)

### Measurement
Tuning seeds 0, 1, 2 (`results/FR04-tuning.json`, tuning-pass). 15 trials, 4 ended not standing (three pushed falls and the stumble of seed 1), all four detected, no false alarm, none premature. Latency 0.224 to 0.344 s, median 0.244 s, above the 0.20 s dwell as expected.

### Acceptance
`acceptance.json` FR04: 5 trials and at least 1 fall per seed, detection rate 1.0, no false alarm, no premature detection, latency at most 0.40 s.

### Failure analysis
Pitfall found in tuning: in my first run of these seeds the stumble of seed 1 ended inverted and was never detected (detection rate 0.75). It was not the detector. The stand controller kept commanding the standing posture on an inverted robot, so the base never came to rest (angular speed 0.1 to 0.3 rad/s and $|f|$ between 4 and 16 m/s^2 up to 14 s), and the true-rest condition that the latency is measured from never held. The scenario now cuts the torques when the true tilt passes 60 deg (`CUT_DEG`), which is what the FR06 reflex does; with that, the stumble of seed 1 is detected at 0.26 s. If a held-out seed again shows a fall with no true rest, plot the base speed first. Open: the 0.60 load threshold was chosen by reasoning, not swept; a robot lying on its folded legs could carry a fraction of its weight on the feet, and this test has no such case.

### Next task
FR05 labels the posture; FR06 re-arms the gait only after the robot stands.

## FR05 Classify prone, side and inverted postures

Status: **tuning-pass (3 seeds)**. Code `task_FR05.py`; held-out not run.

### Objective
Label the resting posture of a fallen Go2 as standing, prone, left, right or inverted from the accelerometer, the gyro and the encoders only. Hypothesis: the
accelerometer direction at rest picks the class by 45 deg cones of the body z axis and the sign of $u_y$ on the sides, and the foot height from the encoders separates
standing from prone, which look identical to the accelerometer. Refuted by one fall called standing, one confusion among fallen classes, or an accuracy below 0.98.

### Prerequisites
FR01, FR04, module 11 `Legs` (foot positions from encoders), module 15 noise model.

### Theory
At rest $f = g_0 u$ (shared theory). The class is
$$
\text{upright cone: } u_z > \cos 45^\circ \Rightarrow \text{standing or prone};\quad u_z < -\cos 45^\circ \Rightarrow \text{inverted};\quad \text{else } u_y > 0 \Rightarrow \text{right},\ u_y < 0 \Rightarrow \text{left},
$$
(the body $y$ axis points to the robot's left, so with $u_y > 0$ the left side is up and the robot lies on its right). Standing and prone both give $u_z \approx 1$: the foot
positions in the IMU frame give the height of the IMU above the lowest foot, 0.288 m standing and 0.077 m prone, with the boundary at 0.20 m.
Worked margin: the three fallen postures rest 39 to 45 deg from the nearest cone boundary and the accelerometer bias moves the direction by 0.6 deg, so a
fallen class cannot be misread; the label is given only after 0.30 s of stillness (gyro under 0.10 rad/s, |f| within 0.5 m/s^2 of $g_0$, direction spread under 1 deg).

### Implementation
`task_FR05.py`: `classify(f, F, r_imu)` (pure), `PostureClassifier.update(gyro, acc, q)`, trials `at_rest_trial` (10 seeds x 5 classes) and `tumble_trial` (3 drops per seed from 0.30 m,
random orientation and joints), `measure()`, `figure()`, `record_video()`.

### Execution
```bash
DISPLAY=:1 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s14_fall-recovery/run.py FR05 --split tuning
```

### Demonstration
![FR05 tuning](figures/FR05_posture_classification_tuning.png)

### Measurement
Tuning seeds 0, 1, 2 (`results/FR05-tuning.json`, tuning-pass). Accuracy 1.0 over 15 at-rest trials (3 seeds x 5 classes), no confusion, minimum gravity margin 38.99 deg, label latency 0.30 s (the still window), tumble set (9 drops from 0.30 m with random orientation and joints) accuracy 1.0, no premature label, every drop came to rest. The accelerometer-only control confirmed that standing and prone cannot be told apart without the encoders.

### Acceptance
`acceptance.json` FR05: accuracy 0.98, no fall confusion, no fall called standing, class recall 0.9, gravity margin 20 deg, latency 0.45 s, tumble accuracy 0.95,
no premature label, at most one unrested drop.

### Failure analysis
The at-rest trials classify perfectly on the tuning seeds, the tumble set does not: see the measurement. A drop that comes to rest on an edge is the first suspect (the label
is only valid when the body rests); a drop that lands on a posture the cone rule puts on the other side of the boundary than the intended one is the second.

### Next task
FR06 uses the label to decide whether to hand control to a recovery; FR11 chooses the recovery by it.

## FR06 Interrupt locomotion following a fall

Status: **tuning-fail (4 seeds)**. Code `task_FR06.py`, `FR06_arbiter.py`; held-out not run.

### Objective
When the robot falls while a navigator keeps sending velocity commands, take the torques away from the gait within 0.10 s of the body passing 45 deg, refuse every
navigator command while the robot is down, never interrupt a walk that does not end in a fall, and give the gait back only after the robot has stood for 1 s. Hypothesis:
one arbiter with three sources in fixed priority (fall reflex, recovery, locomotion) does all four. Refuted by a gait torque while latched, a navigator command accepted
while latched, an interruption of a clean walk or of a shove the robot survives, or a release before 1.0 s of standing.

### Prerequisites
FR01 and FR03 (the fall flag), FR04, module 09 (gait), module 15 (navigator velocity command).

### Theory
The monitor keeps the gravity direction $g$ in the body frame with the gated complementary filter (shared theory, $\tau_c = 0.4$ s, gate 3 m/s^2), the tilt
$\theta = \arccos g_z$ and the tilt rate from the gyro, $\dot\theta = -\dot g_z / \sin\theta$ with $\dot g_z = -(\omega \times g)_z$. The flag is set when
$\theta \ge 45^\circ$, or when $\theta + t_\ell \max(\dot\theta, 0) \ge 75^\circ$ with $t_\ell = 0.10$ s and $\theta \ge 20^\circ$, held for 20 ms. The look-ahead rule fires before 45 deg only when the tilt rate exceeds $(75 - 45)/0.10 = 300$ deg/s = 5.2 rad/s; a slower tip is caught by the 45 deg rule, so the latency
is the filter delay plus the 20 ms hold, and a small negative value means the estimate ran ahead of the true tilt through noise. Re-arming: the filter keeps its fallen estimate after the robot stands, so it needs to converge: with the correction
$\dot g = (g_\text{acc} - g)/\tau_c$ from 90 deg to the 5 deg standing predicate takes $\tau_c \ln(90/5) = 0.4 \times 2.89 = 1.2$ s, plus the 1.0 s of standing: a release at about 2.2 s.
Worked bound on the fall itself: the body cannot reach the floor in less than 0.207 s (shared theory), so 0.10 s of reaction time leaves half of it for the reflex.

### Implementation
`FR06_arbiter.py`: `FallMonitor`, `Arbiter` (states walk and latched; the reflex is a damped joint hold with $k_p = 10$, $k_d = 1$; `recovery` attaches a controller
for FR07 to FR10), `trial`. `task_FR06.py`: per seed a fall under shove (arbiter on and off), a shove the robot survives, a clean walk (straight, turn, sidestep), and `rearm_trial`
(the pose is reset to the stand as a stand-in for a recovery, the navigator keeps commanding 0.3 m/s). A shove (60 to 120 N for 0.3 s) whose true tilt passes 45 deg counts as a fall; only trials that stay below 45 deg count as walks the robot survived.

### Execution
```bash
DISPLAY=:1 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s14_fall-recovery/run.py FR06 --split tuning
```

### Demonstration
![FR06 tuning](figures/FR06_interrupt_tuning.png)

### Measurement
Tuning seeds 0, 1, 2, 3 (`results/FR06-tuning.json`, tuning-fail). Interrupted: every fall (rate 1.0), at latencies of -0.056 to -0.012 s from the true 45 deg crossing, so the reflex fired before the body reached 45 deg. No false interruption, every navigator command of a surviving walk accepted (rate 1.0), nothing accepted or torqued while latched, peak reflex torque 0.558 of the limit. Two shoves from the 60 to 120 N draw (seeds 2 and 3) toppled the robot to 82 and 63 deg; they are counted as falls. Release after the stand-in recovery took 2.33 to 3.28 s on three seeds (the 3.0 s bound is exceeded on seed 2); seed 3 was never released and fell a second time (ended prone). Seed 2 (ended inverted) did not come to rest within the 2.7 s log, so `max_settle_s` reads 9.9.

### Acceptance
`acceptance.json` FR06: every fall interrupted within 0.10 s, no false interruption, walking commands accepted at least 0.99, nothing accepted or torqued while latched, rest within 2.0 s,
reflex torque under 0.9 of the limit, release between 1.0 s and 3.0 s, no early accept, the walk continues 2 s after the release.

### Failure analysis
Three checks fail on the tuning seeds. (1) `max_settle_s`: the inverted fall of seed 2 keeps moving until the log ends 2.7 s after the push; the 2.0 s bound from the takeover is not met by a tumble that ends on the back, so either the reflex does not damp that motion or the log is too short to see it; extend the log to 4 s and plot the base speed. (2) `rearm_max_delay_s`: seed 3 never released. The tilt filter is initialised from its fallen estimate after the pose reset, and release needs the estimate under 5 deg for 1 s: look at the estimate of seed 3 after the reset. (3) `rearm_walk_ok` follows from (2). Counting a shove that tips past 45 deg as a fall was a scoring fix: before it, the two toppled shoves were reported as false interruptions and the accept rate read 0.66. Open: the negative latency means the 45 deg rule is not what fires; on seeds 0 and 3 the reason is `gait fault`, so on those seeds the gait's own fault detector acts first, and the monitor's contribution is unmeasured.

### Next task
FR07 to FR10 attach to the arbiter as the `recovery` source; FR15 re-arms the gait.

## FR07 Recover from a belly-down posture

Status: **spec**. No code; FR15 already contains the get-up phase (2 s joint PD from the lying posture to `Q_STAND`, then the module 09 stand), which FR07 will separate and measure alone.

### Objective
From lying prone (`scenes.fallen(seed, "prone")`, base 0.077 m high, legs folded) reach the standing predicate (four feet above 12 N, tilt under 5 deg, speed under 0.05 m/s, base at least 0.27 m)
and stay standing for 3 s. Hypothesis: a quintic joint move from `Q_LIE` to `Q_STAND` under joint PD with the static torques of module 07 (`joint_pdg`) stands up on every perturbed start,
because the torque needed is under 0.2 of the limit (shared theory). Refuted by a failure to stand on any held-out seed, a re-fall, or a peak torque above 0.8.

### Prerequisites
FR05 (the label prone), module 04 (IK limits), module 07 (`joint_pdg`), module 08 (stand), EX01 (skill contract).

### Theory
Statics in the shared theory: 6.4 N m at the standing knee, 7.9 N m at the folded knee, 0.14 to 0.17 of the 45.43 N m limit. The motion is a rest-to-rest quintic with
$\Delta q = Q_\text{STAND} - Q_\text{LIE}$ and, for the knee, $|\Delta q_3| = |-1.8 + 2.65| = 0.85$ rad, so over $T = 2$ s the peak speed is $1.875 \times 0.85 / 2 = 0.80$ rad/s and the peak acceleration
$5.774 \times 0.85 / 4 = 1.23$ rad/s^2 (time scaling, `skills/README.md` section 3.1): far below the 20.06 rad/s limit. The thigh moves 0.45 rad. What the statics do not show: while the body is on the floor the
feet are not yet carrying weight, so the early part of the motion lifts the trunk (7.33 kg) with the legs' joints alone, and friction at the belly holds the body still; the plan must keep the
feet inside the friction cone when they take the load. Worked check: weight on one foot 38.3 N against a friction limit of $0.354 \times 38.3 = 13.6$ N for the lowest-friction seed (pyramid), so the foot
may carry a horizontal force of up to 13.6 N before it slips.

### Implementation
`task_FR07.py` (to be written): `Skill` with `plan` = `ml.interpolate` from the measured joints to `Q_STAND` over 2 s, controller `joint_pdg`, success = standing predicate for 1 s, then 3 s hold
with `balance_hold`; `MEASURED` is declared in the file.

### Execution
```bash
.venv-modules/bin/python tasks/s14_fall-recovery/run.py FR07 --split tuning     # NotImplementedError until built
```

### Demonstration
Not produced. Planned: base height and the four foot forces against time, with the instant the predicate first holds.

### Measurement
Not run.

### Acceptance
`acceptance.json` FR07: success rate 1.0, standing predicate at the end, hold tilt under 5 deg, recovery at most 6 s, peak torque at most 0.8, no re-fall.

### Failure analysis
Not run. Likely: a foot slides outward as it takes the load (watch the foot slip); a rear leg collides with the floor on the way up (the check of `motionlab.feasibility` reports body-floor contact).

### Next task
FR15 starts walking from the stand FR07 reaches; FR11 selects FR07 for the prone label.

## FR08 Recover from the left side

Status: **tuning-pass (3 seeds)**. Code `task_FR08.py`; held-out not run.

### Objective
From lying on the left side, limp, stand up. Hypothesis: moving the legs toward the belly side by 0.108 m (mass-weighted) rolls the body over its edge (shared theory), and the rest
is FR07; the roll is open loop and ends when the accelerometer says belly down. Refuted by a failed roll, a joint speed above 0.8 of the limit, or a drift above 0.8 m.

### Prerequisites
FR05 (label left), FR07, module 07, `motionlab.keyframes`.

### Theory
Roll criterion and torque: shared theory ($d = 0.057$ m, $W d = 8.7$ N m, leg displacement 0.108 m). The skill is four phases. ROLL: two keyframes, rest to rest (quintic, 0.7 s each),
joint PD at 100 N m/rad: the legs on the floor side reach back along the spine and push, the upper legs swing over. WAIT: hold the last keyframe until the accelerometer reads belly down
($a_z/|a| > 0.9$) and the gyro is below 1 rad/s, so the next phase starts from a sensed state and not from a clock. LIE: quintic to `Q_LIE` in 0.8 s. STAND: quintic to `Q_STAND` in 1.5 s with
`joint_pdg`. Worked timing: $2 \times 0.7 + 1.5\ (\text{wait max}) + 0.8 + 1.5 + 1.0\ (\text{hold}) = 6.2$ s upper bound of the plan; timeout 8 s.

### Implementation
`task_FR08.py`: `LOWER`, `UPPER` (the two keyframes of joint angles, found by a search over leg configurations that rest on the side), `make_skill`, `one(seed)`, `run(args)`.
The skill reads only the IMU and the clock; truth is used for the done test and the measured values.

### Execution
```bash
DISPLAY=:1 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s14_fall-recovery/run.py FR08 --split tuning
```

### Demonstration
Not produced yet (`--video` writes `media/FR08_*.mp4`, not yet written by the task).

### Measurement
Tuning seeds 0, 1, 2 (`results/FR08-tuning.json`, tuning-pass). All three stood: recovery 4.494 s, base 0.2751 m, tilt 0.17 deg, smallest foot force 37.97 N, speed 0.0007 m/s, joint speed at most 0.238 of the limit, base drift 0.567 m. The WAIT phase began at 1.400 s on all three seeds, so the roll finished with the keyframes and the IMU confirmed belly down at once; LIE ran 1.402 to 2.204 s, STAND from 2.204 s. The peak torque reached 1.0 of the limit on every seed.

### Acceptance
`acceptance.json` FR08: success rate 1.0, standing at the end, recovery at most 8 s, joint speed under 0.8 of the limit, drift at most 0.8 m.

### Failure analysis
No check fails on the tuning seeds. Two observations. The roll saturates the motors although the statics need 8.7 N m about the edge: the PD at 100 N m/rad turns a 0.23 rad error into 23 N m, the hip limit, so the saturation is the controller's step response, not the weight; `peak_torque_frac` is therefore not a check (the actuators clip at 1.0, so a threshold of 1.0 would pass anything). The stand ends at 0.2751 m, 5 mm above the 0.27 m threshold: the joint-offset draw lowers the stand by up to 13 mm from 0.288 m, so a held-out seed with a large offset is the first place this check could fail. The skill has not been run with the blocker of FR12.

### Next task
FR09 mirrors it; FR10 ends with it; FR12 detects when the roll does not happen.

## FR09 Recover from the right side

Status: **spec**. No code.

### Objective
Stand up from lying on the right side with the FR08 skill mirrored. Hypothesis: reflecting the skill about the sagittal plane (negate the hip angles, keep thigh and calf; legs FL to FR and
RL to RR swap roles) gives a skill with the same success and a recovery time within 1.0 s of the left one on the same seeds. Refuted by a failure or a time difference above 1.0 s.

### Prerequisites
FR08; `motionlab.mirror` (module 04: the hip axes are along x, so reflecting $y \to -y$ reverses rotations about x and leaves rotations about y unchanged).

### Theory
The model is symmetric about the sagittal plane except for the seed's payload position (on the base, centred), the joint offsets (independent draws for each side) and the
friction scale (same for all geoms). Mirroring a trajectory is $q \mapsto S q$ with $S$ swapping left and right legs and negating the hip angles. A controller built from joint PD
and static torques commutes with $S$ when the gains are equal, so the mirrored run of a symmetric start is the mirror of the left run: any residual time difference comes from the
asymmetric offsets. Worked estimate: joint offsets of sd 0.05 rad move a foot by $0.213 \times 0.05 \times 2 = 21$ mm, which changes the roll's timing by tens of ms, so 1.0 s is a large margin.

### Implementation
`task_FR09.py` (to be written): `scenes.fallen(seed, "right")`, the FR08 skill passed through `ml.mirror`, same `run`; the mirror difference of means is computed against FR08's measured times on the same seeds.

### Execution
```bash
.venv-modules/bin/python tasks/s14_fall-recovery/run.py FR09 --split tuning     # NotImplementedError until built
```

### Demonstration
Not produced. Planned: left and right base height traces on one axis.

### Measurement
Not run.

### Acceptance
`acceptance.json` FR09: the FR08 checks plus `mirror_time_diff_s` at most 1.0 s.

### Failure analysis
Not run. The test that the mirror is right comes first: apply it to a left-side start reflected in the world and compare the base trajectories.

### Next task
FR10 uses FR08 and FR09 after its first half turn; FR11 selects FR08 or FR09 by the label.

## FR10 Recover from a back-down posture

Status: **spec**. No code.

### Objective
From lying on the back with the legs up (`scenes.fallen(seed, "inverted")`), turn over, and stand. Hypothesis: a half turn about the long axis, by swinging the legs to one side so that the
centre of mass moves 0.047 m (mass-weighted leg displacement 0.089 m), leaves the robot on its side, and FR08 or FR09 finishes the recovery. Refuted by a seed that does not stand, a joint at its limit, or a time above 15 s.

### Prerequisites
FR05 (label inverted), FR08, FR09.

### Theory
Same criterion as FR08 with the half width: $d = 0.047$ m, $W d = 153.1 \times 0.047 = 7.2$ N m about the back edge, leg displacement 0.089 m. The legs point up and move through the hip abduction range
(about $\pm 1.05$ rad), so a leg reaches $0.426 \sin 1.05 = 0.37$ m sideways of its hip and $0.37 + 0.0465 = 0.42$ m from the body axis; the 0.089 m needed is about a quarter of that reach.
Dynamic help: the legs are 8.28 kg; swinging them reaches a lateral speed $v$ and kinetic energy $\tfrac12 m_\text{legs} v^2$, which has to exceed the potential energy to lift the
centre of mass over the edge, $W\,(\sqrt{0.047^2 + 0.057^2} - 0.057) = 153.1 \times 0.017 = 2.6$ J (the centre of mass rises by the difference between the diagonal and the half height as the body tilts about the edge,
here for the roll to the side). A swing of $v = 0.8$ m/s gives $0.5 \times 8.28 \times 0.64 = 2.6$ J: a slow quasi-static roll is also possible when the displacement above is reached, so the choice between the two is a plan decision that
the first tuning run decides.

### Implementation
`task_FR10.py` (to be written): keyframes for the half turn found with the same search as FR08, then `sequence` into the FR08 or FR09 skill selected by the IMU label at rest; `MEASURED` is declared in the file.

### Execution
```bash
.venv-modules/bin/python tasks/s14_fall-recovery/run.py FR10 --split tuning     # NotImplementedError until built
```

### Demonstration
Not produced. Planned: tilt against time for the whole sequence, the three phases marked.

### Measurement
Not run.

### Acceptance
`acceptance.json` FR10: success rate 1.0, standing at the end, recovery at most 15 s, joint speed under 0.9 of the limit, no joint at its range limit, every start inverted.

### Failure analysis
Not run. Likely: the legs fold against the trunk and the hip abduction limit is reached before the displacement is; the `n_joint_limit_violations` check is there to show it.

### Next task
FR11 includes this case; FR12 detects a half turn that does not happen.

## FR11 Recover from randomised joint configurations

Status: **spec**. No code; `scenes.random_fallen` is written.

### Objective
Starting from a uniformly random orientation and joint angles uniform inside 0.9 of the joint ranges, classify the resting posture (FR05), pick the recovery (FR07 to FR10) and stand,
or stop safely (FR12). Hypothesis: the four resting classes cover every orientation, so at least 90 % of random starts end standing; the rest end in a safe stop. Refuted if 44 or fewer of the 50
held-out starts stand, or if any failure ends unsafe.

### Prerequisites
FR05, FR07 to FR10, FR12.

### Theory
A rigid body dropped with a random orientation (a unit quaternion drawn from a normal in four dimensions, normalised: uniform on the rotation group) comes to rest on a face of its support; the
four classes of `true_posture` are the 45 deg cones about up, down and the two sides, and they cover the sphere. What can break the premise: joint configurations in which a leg is wedged
under the trunk, or the body rests on an edge, tilted 30 to 60 deg, which no class describes (the settle test of `drop` reports `rested`). The success rate of $n = 50$ trials has a binomial standard error $\sqrt{p(1-p)/n} = 0.042$ at $p = 0.9$. The threshold passes at 45 successes. A recovery whose true rate is 0.80 passes with probability
$P(X \ge 45) = 0.048$; one whose true rate is 0.95 fails with probability $P(X < 45) = 0.038$. These two numbers say what the test can tell apart: it separates 0.8 from 0.95, not 0.9 from 0.95.

### Implementation
`task_FR11.py` (to be written): `scenes.random_fallen(seed)`, classification by the FR05 classifier, the skill chosen from `{prone: FR07, left: FR08, right: FR09, inverted: FR10}`, the FR12 monitor around the roll.

### Execution
```bash
.venv-modules/bin/python tasks/s14_fall-recovery/run.py FR11 --split tuning     # 5 seeds; held-out 50 seeds
```

### Demonstration
Not produced. Planned: a 5 x 10 contact sheet of the first frame of each start, border colour by outcome.

### Measurement
Not run.

### Acceptance
`acceptance.json` FR11: success rate at least 0.90, classification correct at least 0.98, no unsafe stop, recovery at most 20 s, at most 2 starts that do not come to rest.

### Failure analysis
Not run. First plot to make: success against the tilt at which the start came to rest, to see whether the failures cluster at the cone boundaries.

### Next task
FR17 relies on the same selection after a fall in the middle of a mission.

## FR12 Detect an obstructed recovery

Status: **spec**. No code; `scenes.fallen(..., blocker=True)` and `place_blocker` are written.

### Objective
When the roll of FR08 does not happen because something is in the way, stop within 6 s with the status `obstructed`, the motors in a damped hold, no joint at a limit and no torque above 0.9 of the
limit. Hypothesis: the tilt change in the first 3 s of the roll is a sufficient sign of a blocked roll (an unobstructed roll turns the body by 90 deg in 1.4 s, a blocked one by under 20 deg in 3 s). Refuted by a blocked
roll that is not reported in 6 s, an unobstructed roll that aborts, or a torque above 0.9 of the limit while stalled.

### Prerequisites
FR08, FR05 (IMU tilt), module 07 (joint limits and torque model).

### Theory
A position-controlled joint against a wall produces a torque $\tau = k_p\,(q_\text{ref} - q)$ that grows with the error until the motor saturates; with $k_p = 100$ N m/rad and a 0.23 rad
error the hip would command 23 N m, the limit. The monitor therefore watches the outcome, not the torque. A free roll turns the body by 90 deg in 1.4 s (the two keyframes of FR08; observed in my FR08 tuning run, where the WAIT phase began at 1.400 s on all three seeds), so a roll
that has produced under 20 deg of tilt change 3.0 s after it started is stalled, with more than twice the free time. The controller then lowers the gains to a damped hold ($k_p$ to 10 N m/rad: 2.3 N m for the same error) and tries once
more for 3 s; after that it stops. Two attempts of 3 s are the 6 s of the threshold.

### Implementation
`task_FR12.py` (to be written): `scenes.fallen(seed, "left", blocker=True)` with `place_blocker` 0.35 m on the belly side and mass 1000 kg, and the same start without the box; a monitor
wrapped around the FR08 skill; `reports_failure` reads the status and reason returned by `run_skill`.

### Execution
```bash
.venv-modules/bin/python tasks/s14_fall-recovery/run.py FR12 --split tuning     # NotImplementedError until built
```

### Demonstration
Not produced. Planned: tilt against time for a blocked and a free roll, the stall instant marked.

### Measurement
Not run.

### Acceptance
`acceptance.json` FR12: detection rate 1.0, no false abort, latency at most 6 s, torque at most 0.9, no joint limit, joints still within 0.1 rad/s after the abort, failure reported, at most one retry.

### Failure analysis
Not run. A free roll can look stalled while the legs reach back along the spine (the tilt barely moves for the first 0.5 s); the stall test is made at 3.0 s for that reason.

### Next task
FR11 stops here when a recovery fails; FR14 pushes during the roll and checks the same abort path.

## FR13 Recover on a mildly inclined surface

Status: **spec**. No code; `scenes.tilt_floor` is written.

### Objective
Recover on a floor tilted by 10 deg, with the uphill direction random relative to the heading, and end standing with the body z axis within 5 deg of the slope normal. Hypothesis: the FR07 to FR10 skills work
unchanged because the friction cone holds on 10 deg (below), provided the final posture is judged against the slope normal. Refuted by a seed that does not stand, a base slide above 0.5 m, or a re-fall.

### Prerequisites
FR07 to FR10, module 08 (friction pyramid), TI01 (stage 15, walking on an incline, for the standing posture on a slope).

### Theory
A foot on a slope of angle $\alpha$ carries a normal force $N = F \cos\alpha$ and a tangential force $F \sin\alpha$ for a vertical load $F$; it holds if $\tan\alpha \le \mu$. The contact friction of a pair is
the larger of the two geoms (floor 1.0, foot 0.8), 0.5 at the lowest scale of the seeds: $\alpha \le \arctan 0.5 = 26.6^\circ$. The solver uses the inscribed pyramid $\mu/\sqrt2 = 0.354$: $19.5^\circ$. At
$10^\circ$, $\tan\alpha = 0.176$, half of the pyramid bound. The robot tips about its downhill feet when the centre of mass leaves the support polygon: $\tan\alpha_\text{tip} = 0.14/0.288 = 0.49$, 26 deg, for the half width 0.14
m of the stance. Worked comparison: on 10 deg the standing posture of EX01 rotated by $\alpha$ has a CoM margin that falls from 0.14 m to $0.14 - 0.288 \tan 10^\circ = 0.09$ m: the posture is still inside the polygon by 90 mm.
Floor normal: `tilt_floor` returns $n = R_x(\text{roll}) R_y(-\text{pitch}) e_z$, and "standing" on a slope is measured as the angle between $R e_z$ and $n$.

### Implementation
`task_FR13.py` (to be written): `scenes.scene(seed)`, `tilt_floor(m, d, 10 cos a, 10 sin a)` with $a$ from the seed, the robot dropped in the posture by `drop` after the tilt, the FR11 recovery selection, measurements relative to $n$.

### Execution
```bash
.venv-modules/bin/python tasks/s14_fall-recovery/run.py FR13 --split tuning     # NotImplementedError until built
```

### Demonstration
Not produced. Planned: four frames of an inverted recovery on the slope (the scene is in `figures/scenes.png`).

### Measurement
Not run.

### Acceptance
`acceptance.json` FR13: success 1.0, height at least 0.27 m, tilt to the slope at most 5 deg, feet above 12 N, speed under 0.05 m/s, slide at most 0.5 m, slope within 0.5 deg of 10 deg, no re-fall.

### Failure analysis
Not run. Look first at the lowest-friction seeds with the uphill direction along the body y axis: the lateral component of the foot force is largest there.

### Next task
Stage 15 (terrain and physical interaction) starts from a robot that can stand on a slope.

## FR14 Recover after an external disturbance

Status: **spec**. No code.

### Objective
Push the robot during a recovery and measure whether the recovery is repeatable: five fixed starts, each repeated 10 times with a push of 60 N for 0.2 s (12 N s) at a random time in the first 4 s and a random direction.
Hypothesis: the recovery completes on at least 9 of 10 repeats of every start, with a recovery time sd under 1.0 s, because the skills are closed on the IMU (the wait for belly down) and not on a clock.
Refuted by a start with fewer than 9 successes, a time sd above 1.0 s, a push whose impulse is under 10 N s, or one unsafe end.

### Prerequisites
FR07 to FR10, FR12 (the abort path).

### Theory
An impulse $J = 12$ N s on a free body of 15.61 kg gives $\Delta v = J/M = 0.77$ m/s; on a lying robot the floor friction takes it away: with $\mu = 0.5$ the sliding deceleration is $\mu g_0 = 4.9$ m/s^2 and
the slide distance $\Delta v^2 / (2 \mu g_0) = 0.06$ m. A push during the roll changes the roll phase; a push during the stand changes the support. Repeatability as a statistic: $n = 10$ repeats, success counted as
a Bernoulli trial per repeat, and the sample sd of the times, $s = \sqrt{\sum (t_i - \bar t)^2/(n-1)}$. For a recovery of mean time 6 s, 1.0 s is 17 %.

### Implementation
`task_FR14.py` (to be written): a push applied through `d.xfrc_applied` on the base; the push stream is `default_rng([seed, repeat])`, independent of the start; the sensor noise differs per repeat.

### Execution
```bash
.venv-modules/bin/python tasks/s14_fall-recovery/run.py FR14 --split tuning     # NotImplementedError until built
```

### Demonstration
Not produced. Planned: recovery time against push time for the 50 repeats.

### Measurement
Not run.

### Acceptance
`acceptance.json` FR14: per-start success at least 0.9, time sd at most 1.0 s, impulse at least 10 N s, no unsafe end, torque at most 0.95, 5 starts.

### Failure analysis
Not run. A push that arrives while a foot is mid-swing is the bad case; sort the failures by the phase of the skill at the push time.

### Next task
FR15 repeats the idea for the walk that follows.

## FR15 Reinitialise locomotion after recovery

Status: **tuning-pass (3 seeds)**. Code `task_FR15.py`; held-out not run.

### Objective
After the robot is back on its feet, start the module 09 gait again so that it walks to specification. Hypothesis: the failure of a naive restart (the trot clock keeps its old phase, the command steps to
0.4 m/s at once, the controller holds the target pose of the old run) comes from stale state; a gate, a NEW controller with the target pose and yaw taken from the measured pose, a restarted trot clock and a rate-limited command
walk within module 09's tolerances. Refuted by a fall in the walking test, a hand-over outside the gate, or a tracking error above the module 09 thresholds.

### Prerequisites
FR07 (the get-up), module 08 (stand), module 09 (`Locomotion`).

### Theory
The controller state that goes stale: the target position and yaw (module 09 tracks a target pose; after a fall it is metres away), the gait phase (a trot on the absolute clock starts mid-swing for two feet), the command filter
and the integrators. Rate limit: with $\dot v \le 1$ m/s^2 and $\dot\omega \le 2$ rad/s^2 (module 09 `validate.py`), a step to 0.4 m/s takes 0.4 s and to 0.6 rad/s 0.3 s. The gate says "standing" before the hand-over: four feet above 12 N,
tilt under 5 deg, speed under 0.05 m/s and a base height of at least 0.26 m for 0.3 s. Tolerances are module 09's: trot speed error 0.05 m/s, yaw-rate error 0.1 rad/s, torque saturation under 0.05.
Worked numbers for the walking test: forward 4 s at 0.4 m/s is 1.6 m; a yaw drift of 10 deg over it is a lateral offset of $1.6 \sin 10^\circ = 0.28$ m, hence the 0.25 m limit on lateral drift is about 9 deg.

### Implementation
`task_FR15.py`: `trial(seed, entry, naive=False)`: get-up (2 s, joint PD kp = 60, kd = 2 on a minimum-jerk path), balance (module 09 `stand` gait), `Gate`, new `Locomotion`, `WALK` test
(forward 4 s, arc 3 s, sideways 3 s, stop 2 s, measured over the last 1.5 s of each); `--naive` skips the balance phase and the reset (the control experiment).

### Execution
```bash
DISPLAY=:1 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s14_fall-recovery/run.py FR15 --split tuning
```

### Demonstration
![FR15 tuning](figures/FR15_recovery_to_walk_tuning.png)

### Measurement
Tuning seeds 0, 1, 2 (`results/FR15-tuning.json`, tuning-pass). No fall; the gate stayed closed while the robot was down. Hand-over at 2.604 s: tilt 0.51 deg, height 0.2833 m, speed 0.009 m/s. Forward speed error 0.0003 m/s, cross speed 0.0009 m/s, arc yaw-rate error 0.0061 rad/s, arc speed error 0.0046 m/s, sideways speed error 0.0263 m/s (0.53 of its 0.05 limit, the largest ratio of the speed errors), yaw drift 0.09 deg, lateral drift 3 mm, maximum tilt 12.6 deg (0.84 of the 15 deg limit, during the 0.6 rad/s arc), stop speed 0.019 m/s, torque saturation 0, contact agreement 0.92, at least 30 steps per foot.

### Acceptance
`acceptance.json` FR15: no fall, gate refuses while down, hand-over tilt under 5 deg and height at least 0.26 m, engagement within 6 s, speed errors under 0.05 m/s, yaw rate error under 0.1 rad/s, drifts, tilt under 15 deg, saturation under 0.05, contact agreement 0.85, 5 steps per foot.

### Failure analysis
No check fails on the tuning seeds. The thinnest margins are the tilt in the arc (12.6 of 15 deg) and the sideways speed (0.026 of 0.05 m/s). The control run without the gate and the reset (`--naive`) has not been run, so the claim that a naive restart fails is a prediction, not a result: run it on the tuning seeds before the held-out run, and if the naive walk is also within tolerance, the reset has nothing to show.

### Next task
FR16 and FR17 start the navigation stack from the hand-over this task defines.

## FR16 Reassess localisation after recovery

Status: **spec**. No code.

### Objective
After a fall and a recovery, make the estimate consistent again. The runs are in MuJoCo with the module 11 InEKF (leg odometry) through the module 15 `Bridge` on the module 15 box world; the ROS 2 bridge is not used. Hypothesis: a fall
breaks the filter in two ways, the contact model (leg odometry assumes feet on the floor) and the covariance (it did not grow with the real error), and a reassessment (orientation re-initialised from gravity,
position and yaw covariance inflated by the dead-reckoning growth over the fall, position and yaw fixed by scan-to-map matching against the known map) restores consistency within 5 s. Refuted if the filter that is left running is already
consistent (mean NEES under 20), or if the reassessed filter has mean NEES above 6, ATE above 0.15 m or yaw error above 5 deg.

### Prerequisites
FR04, FR15, module 11 (`InEKF`, `ate`, `nees`), module 13 (scan-to-map matching), module 15 (`Bridge`, lidar, world).

### Theory
Consistency: the error $e = \hat x - x$ of a filter with covariance $P$ should satisfy $\mathbb E[e^\top P^{-1} e] = n$ for $n$ degrees of freedom: $\chi^2_3$ for position, mean 3, 95 % bound 7.81. A fall adds error the filter does not
know about: the feet slip or leave the floor, so the leg-odometry velocity is wrong for $T_f$ seconds, and the position error grows as $\sigma_v T_f$ with an unknown $\sigma_v$. A fall of 3 s with a velocity error of 0.3 m/s gives a 0.9 m error against
a covariance that grew as a random walk, $\sigma_{v,\text{nominal}}\sqrt{T_f} = 0.05\sqrt3 = 0.09$ m per axis, so $\text{NEES} = |e|^2/\sigma^2 = (0.9/0.09)^2 = 100$. This is the number the naive filter is predicted to show (threshold: 20).
The fix has two parts. Inflate: $P_{pp} \leftarrow P_{pp} + (v_\text{max} T_f)^2 I$, with $v_\text{max} = 1$ m/s. Fix: match a lidar scan to the known occupancy grid by ICP or correlative search with the inflated covariance as the prior; the posterior
covariance is the scan-match covariance. Yaw is not observable from the IMU and leg odometry, only from the map, so the yaw fix is the part with the 5 deg bound.

### Implementation
`task_FR16.py` (to be written): `navigation.run_mission` with `on_nav` hooks; a shove at a random time in the walk; recovery by the FR11 selector; `reassess(estimate, scan, map)`; the naive run is the same seed without `reassess`.

### Execution
```bash
.venv-modules/bin/python tasks/s14_fall-recovery/run.py FR16 --split tuning     # NotImplementedError until built
```

### Demonstration
Not produced. Planned: NEES against time for the naive and the reassessed filter on one seed, the 7.81 bound drawn.

### Measurement
Not run.

### Acceptance
`acceptance.json` FR16: ATE under 0.15 m, yaw error under 5 deg, mean NEES under 6, at most 5 % of samples over 7.81, the naive filter's mean NEES at least 20, a pose fix in every seed within 5 s.

### Failure analysis
Not run. Open: the lidar of module 15 sees the box world only, so a pose fix needs the box in view; a recovery that ends facing away from the box has no landmark and the yaw stays unobservable (the failure that sets how this task is
judged: `relocalised_all`).

### Next task
FR17.

## FR17 Resume an interrupted navigation mission

Status: **spec**. No code.

### Objective
The module 15 mission (start (0, 0), goal (4, 0), box at (2.0, 0.3)) with a shove that topples the robot 8 s in; the robot recovers, reassesses and reaches the goal. MuJoCo with module 11 state estimation and the module 15 `Navigator`; no
ROS bridge. Hypothesis: the chain FR04, FR06, FR05, recovery, FR15, FR16 returns the robot to the mission with a path under 1.5 times the undisturbed one and the true base within 0.30 m of the goal; without FR16 the robot ends at least 0.5 m
away. Refuted by one seed that does not finish, one collision with the box, or a control run that finishes anyway.

### Prerequisites
FR04, FR06, FR11, FR15, FR16, module 14 (planning), module 15.

### Theory
The mission state that survives a fall is the goal and the map; the pose does not. After FR16 the Navigator re-plans (module 15, A* with inflation 0.75 m and a pure-pursuit follower) from the estimated pose. The end tolerance 0.15 m of the Navigator applies to the
estimate, so the true error is at most $0.15 + \text{ATE}_\text{post} = 0.30$ m. Time budget: 0.5 s detection, up to 15 s recovery (FR10 bound), 6 s hand-over (FR15), 5 s reassessment (FR16): 26.5 s, rounded up to 30 s. Path ratio: the detour back to the planned
path is at most the lateral displacement of the fall (about 0.5 m) twice, over the 4.2 m of the planned path: 1.24, bound 1.5.

### Implementation
`task_FR17.py` (to be written): `navigation.run_mission` with a shove hook; the supervisor is a small state machine (`walk`, `down`, `recover`, `reinit`, `reassess`, `resume`) built from FR06's `Arbiter`.

### Execution
```bash
.venv-modules/bin/python tasks/s14_fall-recovery/run.py FR17 --split tuning     # NotImplementedError until built
```

### Demonstration
Not produced. Planned: top-down plan, estimate and truth with the fall marked; one video under 20 s.

### Measurement
Not run.

### Acceptance
`acceptance.json` FR17: completion 1.0, goal error at most 0.30 m, no collision, resume delay at most 30 s, path ratio at most 1.5, the shove topples every seed, the control run (no FR16) at least 0.5 m from the goal.

### Failure analysis
Not run. The first risk is a fall that leaves the robot beside the box, where the inflated costmap has no free cell around the estimated pose.

### Next task
Stage 15 and the ROS 2 stage reuse the supervisor.
