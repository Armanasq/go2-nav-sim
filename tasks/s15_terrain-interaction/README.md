# Stage 15. Terrain and physical interaction

Fourteen tasks in which the Go2 changes its footing or touches something: inclines, a lateral slope, one foot on a platform,
a step up and down, a bar, a gap, stepping stones, uneven ground, a foot that slips, a pushed cube, a spring-loaded button, a
hinged panel and a step it has to find first. Each task has a falsifiable check, written before it was run, in
[`acceptance.json`](acceptance.json). Nothing here is `verified` yet: the held-out seeds (1000 to 1009) have not been run,
so every status is `spec`. The tuning seeds (0, 1, 2) have been run, and each Measurement section says what they gave.

The method (author, check, preview, execute, evaluate, save), the API and the held-out protocol are in
[`skills/README.md`](../../skills/README.md); the template is [`skills/stage_template/`](../../skills/stage_template/README.md).
The ten headings are those of [`curriculum/spec.md`](../../curriculum/spec.md); the task list is section D of
[`curriculum/skills-spec.md`](../../curriculum/skills-spec.md).

```bash
cd go2-nav-sim
PY=.venv-modules/bin/python
$PY tasks/s15_terrain-interaction/run.py TI03 --split tuning        # as often as needed; also: all
MUJOCO_GL=glfw DISPLAY=:1 flock /tmp/go2_render.lock $PY tasks/s15_terrain-interaction/run.py TI03 --split heldout --video
$PY -m pytest -q tasks/s15_terrain-interaction/tests                  # no simulation, a few seconds
```

## What is reused and what is new

| Task | Reuses | Scene |
|---|---|---|
| TI01 incline | stage 5 tasks 5.02 (uphill) and 5.03 (downhill): `run.walk`, `run.GAIT_502`, `fix_5_03.reanchored` | `lib.ramp_scene` |
| TI02 lateral slope | 5.04: `run.walk`, `run.SIDE_T`, `lib.side_scene` | stage 5 |
| TI03 foot on a platform | new; motion lab `com_shift`, `foot_paths`, `check`, `return_to_stand` | `scenes/TI03_platform.xml` |
| TI04 step up | 5.08: `run.step_trial`, `lib_step.cross_edge` | `lib_step.step_scene` |
| TI05 step down | 5.09: the same trial scored on the descent | `lib_step.step_scene` |
| TI06 small obstacle | 5.10: `run.course_trial('obstacle')`, `lib_step.crawl_to` | `scenes/obstacle_*.xml` |
| TI07 narrow gap | 5.11: `run.course_trial('gap')` | stage 5 |
| TI08 stepping stones | new scene; stage 5 engine `lib_step.crawl_to` and `lib_step.foothold` | `scenes/TI08_stones.xml` |
| TI09 uneven ground | 5.12: `run._rough_trial`, `fix_5_12.walk`, `lib.rough_scene` | stage 5 |
| TI10 foot slip | new; module 09 gaits, module 04 Jacobian | `scenes/TI10_ice*.xml`, `TI10_dry.xml` |
| TI11 push a cube | new; motion lab `foot_paths`, `com_shift`, `joint_ct` | `scenes/TI11_object*.xml` |
| TI12 press a button | new; motion lab, mj_ray perception | `scenes/TI12_button.xml` |
| TI13 hinged panel | new; module 09 trot through `motionlab.locomotion` | `scenes/TI13_door.xml` |
| TI14 unknown step | stage 11 `terrain.detect_step`, `terrain.classify`, `mujoco_path.trial`; stage 5 5.08 limit | rays in a stage 5 step scene |

A reuse task draws only the scene parameter (slope angle, step height, bar height, gap width, rough-patch seed) from
`np.random.default_rng(seed)`, in a range that stays inside what the reused task verified, and calls the reused function. Where
a check has the same name as in the reused entry its limit here is not looser (`tests/test_stage.py::test_reuse_not_looser`).
The seeds are not stage 5's, so a pass is a new draw, not a replay.

## Shared ideas

Four facts about the Go2 model and the simulator are used by most tasks below. The numbers are from `modules/assets/unitree_go2`
and from my own runs in this stage.

**Geometry.** Mass 15.206 kg (weight 149.2 N), thigh and calf 0.213 m (reach 0.426 m), foot sphere radius 0.022 m, feet at
$x = +0.192$ and $-0.195$ m, $y = \pm 0.142$ m, so the support rectangle is 0.387 m long and 0.284 m wide. With the standard
stand pose the centre of mass is 0.267 m above the floor (MuJoCo `subtree_com` on `Q_STAND`, base height 0.288 m) and the foot
centre is 0.266 m below the trunk origin.

**Friction.** A foot on a plane carrying normal force $N$ and tangential force $T$ does not slip while $T \le \mu N$. Module 08
replaces the cone by the pyramid inscribed in it, $|T_x|, |T_y| \le \mu N / \sqrt{2}$, so the usable coefficient is
$\mu/\sqrt2$. The foot has $\mu = 0.8$: the cone allows 38.7 deg of slope and the pyramid 29.5 deg.

**Support margin.** A leg can be lifted only if the centre-of-mass projection lies inside the triangle of the other three feet
by a margin. `motionlab.com_offset(m, q_stand, 'FL', 0.04)` returns the body shift that gives 40 mm: $(-35.8, -26.7)$ mm (my
run), the move the weight shift of TI03, TI11 and TI12 makes before the foot leaves the floor.

**Soft foot contact.** The foot sphere has `solimp = 0.015 1 0.022`: the contact impedance rises from 0.015 to 1 over 22 mm of
penetration, so a foot sinks about 13 mm under a quarter of the weight (stage 5.05) and the force is far from linear in
penetration. Two consequences in this stage: a foot commanded 14 mm below a platform presses with little force (TI03, 1.36 N
at the worst tuning seed), and a foot pushing something must be stiff because a position-controlled foot stops short of its
target by $F/K$, with $K = \Lambda\,\omega_n^2$ the foot stiffness of module 07's computed torque ($\Lambda$ the foot's
effective mass, measured in TI11 as 0.8 to 1.0 kg).

**Objects that move.** Modules 05 to 09 build their dynamics from the whole model and assume the robot is its only moving body,
so the cube (TI11), the button pad (TI12) and the panel (TI13) are mocap bodies. A monitor integrates their motion (Coulomb
friction, spring, hinge) from the contact force and writes the pose every step, one step (2 ms) late. The contact solver sees
such a body as immovable, so a force read at one step can be several times what the object feels; TI11 and TI13 therefore score
the 20 ms moving mean of the force.

---

## TI01 Walk on an inclined surface

Status: **spec** (tuning seeds pass; held-out not run)

### Objective
Walk up and then down a plane inclined by 10 to 18 deg to $x = 0.9$ m, with the body pitch following the plane, no contact other
than the feet, and no slip above 10 mm.

### Prerequisites
Stage 5 tasks 5.02 and 5.03 (the crawl and the re-anchored downhill crawl), module 08 (support polygon), module 11 (attitude).

### Theory
Resolve the weight on the plane. The normal and tangential parts are
$$N = mg\cos\theta, \qquad T = mg\sin\theta .$$
All four feet hold the robot if $T \le \mu N$, that is
$$\tan\theta \le \mu \;(\text{cone}), \qquad \tan\theta \le \mu/\sqrt2 \;(\text{pyramid}).$$
With $\mu = 0.8$ the limits are $\arctan 0.8 = 38.7$ deg and $\arctan 0.566 = 29.5$ deg. For $\theta = 18$ deg: $N = 149.2
\cos 18^\circ = 141.9$ N, $T = 46.1$ N, about 35.5 N and 11.5 N per foot, and $\tan 18^\circ = 0.325$ is 41 % of $\mu$ and
57 % of the pyramid.

Why the body pitches. If the trunk stayed level the front and rear feet would stand on surfaces $0.387\tan 18^\circ = 0.126$ m
apart in height, so each end's leg would change length by 63 mm about the standing foot-to-hip distance of 0.266 m, which is
a third of the way to the 0.426 m reach limit and well away from the walking posture. The body pitch reference is therefore
the plane through the four foot targets,
$$\phi_\text{ref} = \arctan\frac{\Delta z_\text{front-rear}}{0.387},$$
which equals $\theta$ once all four feet are on the incline and ramps in as the feet go onto it one by one. That ramp is why
the stage 5 limit is an RMS pitch error of 1.5 deg and a peak of 5 deg, not a tight tracking error.

Expert note: the pitch loop is a reference to the module 08 posture controller; the slope is known here (`ramp_scene`). With an
unknown slope the plane must be fitted online, which is stage 6 and 7 territory.

### Implementation
`task_TI01.py`: per seed `a = round(rng.uniform(10, 18), 1)` deg; `run.walk(ramp_scene(a), 0.9, **GAIT_502)` uphill, then the
same slope walked downward with `fix_5_03.reanchored`. A seed succeeds if both walks complete. Seeds draw angles off the
5, 10, 15, 20 deg grid that stage 5 verified (30 deg uphill and 25 deg downhill).

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI01 --split tuning
```
Each seed is two crawls of about 50 to 65 s of simulated time.

### Demonstration
Not recorded yet (`media/TI01_incline.mp4` after the held-out run, under the render lock).

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI01-tuning.json`, tuning-pass, 374 s wall): worst seed per check, rms_pitch_error_deg 0.2954, max_pitch_error_deg 0.9476, max_roll_error_deg 0.6941, max_stance_slip_m 0.007656, n_other_contacts_max 0, max_torque_fraction 0.4947, success_rate 1.

### Acceptance
`acceptance.json` TI01: success rate 1.0 over 10 seeds; RMS pitch error at most 1.5 deg, peak pitch and roll error at most
5 deg; stance slip at most 10 mm; no contact other than the feet; torque at most 0.8 of the limit.

### Failure analysis
Not run on held-out seeds. The 18 deg ceiling leaves $\tan\theta = 0.325$ against 0.566, so friction is not the limit; the
tuning seeds show the slip check has the least margin (7.7 mm of 10 mm, angles 12.1 to 15.1 deg), so I expect any failure there.

### Next task
TI02 puts the same slope across the walking direction, where the roll loop replaces the pitch loop.

---

## TI02 Walk across a lateral slope

Status: **spec** (tuning seeds pass; held-out not run)

### Objective
Crawl 0.6 m across a slope of 8 to 15 deg with roll and pitch within 3 deg of level, a downhill drift of at most 0.1 m per
metre walked, and no slip above 10 mm.

### Prerequisites
5.04, TI01, module 08.

### Theory
Two ways to fail. Sliding downhill needs $\tan\theta > \mu$ (or $\mu/\sqrt2$ in the pyramid), as in TI01; at 15 deg the
lateral component of weight is $\sin 15^\circ = 0.26\,mg$ against $\mu\cos 15^\circ = 0.77\,mg$ available. Tipping over
the downhill feet needs the weight line to leave the support rectangle. With track $w = 0.284$ m and centre-of-mass height
$h = 0.267$ m, the line leaves the downhill foot line when
$$\tan\theta_\text{tip} = \frac{w/2}{h} = \frac{0.142}{0.267} \;\Rightarrow\; \theta_\text{tip} = 28.0^\circ ,$$
and in the sagittal direction $\arctan(0.192/0.267) = 35.7^\circ$. A 15 deg slope uses 54 % of the lateral tipping angle.

Roll stabilisation keeps the trunk level, so the downhill legs are longer than the uphill legs by
$$\Delta\ell = w\tan\theta = 0.284 \times \tan 15^\circ = 76\ \text{mm},$$
split between the two sides by the hip abduction. The check is that this holds: 3 deg of roll error is 0.052 rad, which is
15 mm of leg-length difference across the track. Drift per metre is the heading error accumulated by the gravity component
along the slope; 0.1 per metre is 5.7 deg, and 5.04 measured 0.058 at 15 deg (`results/5.04.json`).

### Implementation
`task_TI02.py`: slope drawn per seed in 8 to 15 deg, `run.walk` on `lib.side_scene` with the 5.04 timing (1.2, 0.2, 0.4, 0.2 s) to
$x = 0.6$ m. Stage 5 completed 20 deg.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI02 --split tuning
```

### Demonstration
Not recorded yet.

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI02-tuning.json`, tuning-pass, 165 s wall): worst seed per check, max_roll_error_deg 0.9866, max_pitch_error_deg 0.3914, drift_per_m 0.04445, max_stance_slip_m 0.006522, n_other_contacts_max 0, max_torque_fraction 0.4451, success_rate 1.

### Acceptance
Success rate 1.0; roll and pitch error at most 3 deg (tighter than 5.04's 5 deg); drift per metre at most 0.1; slip at most
10 mm; no other contact; torque at most 0.8 of the limit.

### Failure analysis
The expected failure is drift, not tipping: tipping is at 28 deg and the draw stops at 15 deg. If a seed fails on roll, the
cause to check first is the hip abduction range at the downhill rear leg, since $\Delta\ell$ is largest there.

### Next task
TI03 leaves the crawl and uses the motion lab's own Cartesian foot control.

---

## TI03 Place one foot on a platform

Status: **spec** (tuning seeds pass; held-out not run)

### Objective
From a perturbed stand, shift the weight over three feet, lift the front-left foot, put it on a 0.05 m platform within 15 mm
of the target and at least 22 mm from the platform edge, press for 0.8 s, and return, with the other three feet staying put.

### Prerequisites
Module 04 (IK, Jacobian), module 08 (CoM margin, GRF QP), `skills/README.md` sections 3 and 4, EX01.

### Theory
Cartesian foot control is joint control through the leg Jacobian. A foot path $p(t)$ in the base frame becomes
$$q(t) = \mathrm{IK}(p(t)), \qquad \dot q = J(q)^{-1}\dot p ,$$
and module 04's closed-form IK gives $q$ exactly for a point inside the reachable shell $|l_1 - l_2| \le \|p - p_\text{hip}\|
\le l_1 + l_2 = 0.426$ m. `motionlab.foot_paths` runs the IK along a `line` with the legs on one clock.

Before the foot leaves the floor the other three must carry the weight. The projection of the centre of mass must be inside
the triangle of the three feet by a margin $\epsilon$; $\epsilon = 40$ mm is the 5.x convention. The shift is along the line from
the CoM to the triangle centroid, and for the front-left foot lifted from the stand pose it is $(-35.8, -26.7)$ mm (my run
of `com_offset`). Without the shift the check fails: the margin at $t = 2.4$ s was $-4.4$ mm in the pre-flight of tuning
seed 0.

The platform is 0.05 m high. The foot centre target is
$$z_\text{target} = h + r - \delta = 0.05 + 0.022 - 0.014 = 0.058\ \text{m},$$
that is 14 mm below the surface so that the soft contact carries a load; the path rises 0.04 m above the top, advances 0.07 m,
descends and holds. A 0.30 m platform is out of reach, and the pre-flight said so in tuning, before anything moved: the checks `joint_speed`
(value 20.1), `reachable`, `grf` (1.97) and `torque` (233.7) all failed.

Contact force. A sphere of radius 22 mm sinks about 13 mm under 37 N (5.05), and the impedance rises with depth (see Shared
ideas), so the force at the worst tuning seed was only 1.36 N at 14 mm. The threshold is 1 N.

### Implementation
`task_TI03.py`: `platform_scene` (box, top 0.05 m, near edge 0.03 m beyond the nominal FL foot), `place_plan` (`foot_paths` over
four `line` segments, durations 0.7, 0.9, 0.8 s, hold 0.8 s, retrace), `make_skill` (`joint_ct`), `rejections` (the pre-flight
`ti.preflight`: the plan without the weight shift and the 0.30 m platform must both be refused), `Probe` (FL-platform force and
any other robot-platform contact). The chain is `com_shift('FL')`, `place_FL`, `return_to_stand`.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI03 --split tuning
```

### Demonstration
Not recorded yet (`media/TI03_platform.mp4` planned, front-left foot in view).

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI03-tuning.json`, tuning-pass, 45 s wall): worst seed per check, placement_error_m 0.003616, max_foot_slip_m 0.0003215, max_tilt_deg 2.664, peak_torque_frac 0.3, n_other_platform_contacts 0, landing_edge_distance_m 0.03418, press_force_min_N 1.361, success_rate 1, n_falls 0, no_shift_rejected true, too_high_rejected true.

### Acceptance
Success rate 1.0, no falls, placement error at most 15 mm, landing at least 22 mm from the edge, press at least 1 N,
no other platform contact, slip at most 8 mm, tilt at most 4 deg, torque at most 0.6, and the two pre-flight rejections.

### Failure analysis
The measured weak point is the press force: 1.36 N against 1 N at the worst tuning seed, because the soft contact gives
little force for 14 mm of depth. A held-out seed with a lower friction scale or a heavier payload could fall below 1 N
without the foot having failed to touch. If so the cause is the contact model, and the fix is to go deeper (the reach
check allows it), not to lower the threshold.

### Next task
TI04 climbs with all four feet, so placement becomes a sequence.

---

## TI04 Climb a single step

Status: **spec** (tuning seeds pass; held-out not run)

### Objective
Cross a step of 0.05 to 0.10 m whose edge is 0.45 to 0.53 m ahead, with no contact other than the feet, at least 5 mm of swing
clearance at the edge, and every foot at least 22 mm from the edge on landing.

### Prerequisites
5.05 (reachable workspace), 5.08, TI03.

### Theory
Contact sequencing. A crawl lifts one foot at a time, so every lift is TI03's problem: shift, lift, place. The order for a step
is front-left, front-right, shift the weight forward, rear-left, rear-right (`lib_step.cross_edge`). Two geometric rules decide
whether a foot may go where the plan wants.

A foothold is valid when a disc of radius $E = r + \delta = 22 + 18 = 40$ mm around it is flat, where $r$ is the foot radius
and $\delta = 18$ mm the placement error the crawl can absorb (5.05). The planner stops each pair of feet $D_\text{stop} =
80$ mm before the edge and allows a step of at most $L_\text{far} = 0.24$ m.

Reach. A foot on a step of height $h$ at horizontal distance $a$ ahead of its hip must satisfy $\|p - p_\text{hip}\| \le 0.426$ m.
Stage 5 climbed 50, 70, 90 and 110 mm 5 of 5 times and found 130 mm unreachable (the rear-right foot was 1.4 to 2.0 mm short of
the reach), so the draw stops at 0.10 m, 10 mm under the verified maximum.

### Implementation
`task_TI04.py`: draw $h \in [0.05, 0.10]$ m (1 mm resolution) and $x_\text{edge} \in [0.45, 0.53]$ m, call `run.step_trial(h, x_e,
down=False)`, read the group `5.08`.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI04 --split tuning
```

### Demonstration
Not recorded yet.

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI04-tuning.json`, tuning-pass, 209 s wall): worst seed per check, max_roll_error_deg 0.4962, max_pitch_error_deg 0.456, max_torque_fraction 0.5122, max_stance_slip_m 0.0009814, n_other_contacts_max 0, min_edge_clearance_m 0.03737, min_landing_edge_distance_m 0.0756, success_rate 1.

### Acceptance
Success at least 0.9 (one failure in ten allowed; 5.08 asked 0.8 over five), roll and pitch at most 5 deg, torque at most 0.8,
slip at most 10 mm, no other contact, edge clearance at least 5 mm, landing distance at least 22 mm.

### Failure analysis
A failure at the top of the range would be reach, not balance: 0.10 m leaves 10 mm to the verified 0.11 m and the reach error
at 0.13 m was 1.4 to 2.0 mm at the rear-right foot.

### Next task
TI05 goes down the same step.

---

## TI05 Descend a single step

Status: **spec** (tuning seeds pass; held-out not run)

### Objective
After climbing the step of TI04, descend it backward with the same clearance and edge-distance limits.

### Prerequisites
TI04, 5.09, module 08.

### Theory
Why backward. Walking forward off a step, the front feet land on the low side a distance $a$ past the edge with the edge
$\Delta = h$ above them and behind them, exactly where the calf goes. The shin inequality of 5.05,
$$a > a_\text{calf}(\Delta) = \frac{\Delta - z_c + \rho}{\tan\alpha}, \quad \alpha = 38.97^\circ,\ z_c = 9.2\ \text{mm},\ \rho = 22\ \text{mm},$$
gives 78 mm for a 50 mm edge, 115 mm for 80 mm and 152 mm for 110 mm, farther than a long step down can place the foot. Going backward puts the
rear feet down first, where the calf points away from the edge. Controlled weight transfer is the other half: the load moves
to the lowered feet only after they have touched, which the crawl does by lowering to the foothold and only then shifting.

### Implementation
`task_TI05.py`: the same draw as TI04 and `run.step_trial(h, x_e, down=True)`, scored on the group `5.09` (`descent_success`).
5.09 descended 5 of 5 at every height to 110 mm with slip at most 1.1 mm and swing clearance at least 21.2 mm.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI05 --split tuning
```
Each seed climbs first, so it takes about twice as long as TI04.

### Demonstration
Not recorded yet.

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI05-tuning.json`, tuning-pass, 471 s wall): worst seed per check, max_roll_error_deg 0.5715, max_pitch_error_deg 0.365, max_torque_fraction 0.4813, max_stance_slip_m 0.001212, n_other_contacts_max 0, min_edge_clearance_m 0.02017, min_landing_edge_distance_m 0.04596, success_rate 1.

### Acceptance
As TI04, scored on the descent group.

### Failure analysis
Not run on held-out seeds. A forward descent of 0.10 m would need the foot on the low side more than
$(100 - 9.2 + 22)/0.809 = 139$ mm past the edge, which is why the backward crawl is used; the 5.09 swing clearance of
21.2 mm at 110 mm is the margin to watch.

### Next task
TI06 puts the obstacle in the middle of the path instead of at the end of it.

---

## TI06 Cross a small obstacle

Status: **spec** (tuning seeds pass; held-out not run)

### Objective
Step over a bar 0.03 to 0.06 m high and 50 mm deep at $x = 0.45$ m without touching it with anything but a foot.

### Prerequisites
5.10, TI04.

### Theory
Swing clearance. The swing foot must rise above the bar and the shin must clear it. The shin is a line from the foot centre
rising at $\alpha = 38.97^\circ$ towards the rear (see TI05). A bar of height $\Delta$ a horizontal distance $a$ behind the
landed foot is cleared if $a > (\Delta - z_c + \rho)/\tan\alpha$. For the drawn range:
$$a_\text{calf}(30\ \text{mm}) = 53\ \text{mm}, \qquad a_\text{calf}(60\ \text{mm}) = \frac{60 - 9.2 + 22}{0.809} = 90\ \text{mm}.$$
Stage 5 crossed 50 mm, hit the bar with the calf at 80 mm and refused 110 mm, as this rule predicts, so the draw stops at 60 mm.

### Implementation
`task_TI06.py`: `run.course_trial('obstacle', v)` with $v$ drawn in 0.03 to 0.06 m.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI06 --split tuning
```
About three minutes for three seeds.

### Demonstration
![TI06 tuning seeds](figures/TI06_tuning.png)

One dot per tuning seed, value over threshold (1 = the limit; green inside). Edge clearance and landing distance are minima, so above 1 is passing.

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI06-tuning.json`, tuning-pass, 188 s wall): worst seed per check, max_roll_error_deg 0.7956, max_pitch_error_deg 0.3579, max_torque_fraction 0.4314, max_stance_slip_m 0.0005548, n_other_contacts_max 0, min_edge_clearance_m 0.005796, min_landing_edge_distance_m 0.03691, success_rate 1.

The tuning seeds drew bars of 49, 45 and 38 mm, none above the 50 mm that 5.10 verified, so the 50 to 60 mm part of the draw
is untested; the worst seed (49 mm) reproduces 5.10 (roll 0.7956 against 0.7958 deg). 5.10 hit the bar with the calf at 80 mm, and
the shin rule puts the limit between 60 and 80 mm, so the held-out seeds above 50 mm are the real test.

### Acceptance
Success rate 1.0, roll and pitch at most 5 deg, torque at most 0.8, slip at most 10 mm, no other contact, edge clearance at
least 5 mm, landing at least 22 mm.

### Failure analysis
The rule predicts 60 mm is inside the stage 5 envelope, but no run has tried it. The clearance margin (5.8 mm in tuning
against the 5 mm limit, at the 49 mm bar) is the smallest, and it falls as the bar rises.

### Next task
TI07 replaces the bar by a hole.

---

## TI07 Cross a narrow gap

Status: **spec** (tuning seeds pass; held-out not run)

### Objective
Cross a gap 0.06 to 0.14 m wide at $x = 0.45$ m without a foot in it.

### Prerequisites
5.11, TI06.

### Theory
Foothold reachability. A foot cannot be planned within $E = 40$ mm of an edge, so a gap of width $g$ needs a step of at least
$g + 2E$ from a valid point on one side to a valid point on the other, and the planner's longest step is $L_\text{far} = 0.24$ m:
$$g_\text{max} = L_\text{far} - 2E = 0.24 - 0.08 = 0.16\ \text{m}.$$
For the widest draw, $g = 0.14$ m: the step is $0.14 + 0.08 = 0.22$ m, 20 mm under $L_\text{far}$. Stage 5 crossed 100 mm and 140 mm
and refused 180 mm, which the rule also gives. 

### Implementation
`task_TI07.py`: `run.course_trial('gap', v)`, $v \in [0.06, 0.14]$ m.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI07 --split tuning
```

### Demonstration
Not recorded yet.

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI07-tuning.json`, tuning-pass, 245 s wall): worst seed per check, max_roll_error_deg 0.6757, max_pitch_error_deg 0.3619, max_torque_fraction 0.411, max_stance_slip_m 0.0003829, n_other_contacts_max 0, min_edge_clearance_m 0.01077, min_landing_edge_distance_m 0.03931, success_rate 1.

### Acceptance
As TI06, with the gap in place of the bar.

### Failure analysis
Not run on held-out seeds. A failure at 0.14 m would mean a foot planned at $L_\text{far}$ with no reach left; the margin is
20 mm of step length.

### Next task
TI08 asks for a sequence of such crossings with the footholds chosen on purpose.

---

## TI08 Walk across stepping stones

Status: **spec** (tuning seeds pass; held-out not run)

### Objective
Cross a pit on two columns of five 0.14 m square stones, each moved by a seed-drawn offset, with every foot fully on a stone.

### Prerequisites
5.05 and 5.12 (foothold search), TI07.

### Theory
Explicit footholds. The stone top is 0.14 m wide, the foothold disc has radius $E = 0.04$ m, so the foot centre must lie within
$0.07 - 0.04 = 0.03$ m of the stone centre in each axis. The stones are 0.20 m apart (gap 0.06 m), with jitter up to 15 mm in $x$
and 10 mm in $y$. With the feet at the stone centres, the step between two consecutive stones is at most
$$0.20 + 2 \times 0.015 = 0.23\ \text{m},$$
10 mm under $L_\text{far} = 0.24$ m; the planner may also use the $\pm 0.03$ m of the foothold zone to shorten it. The pit is 1 m deep, so a foot in it is $\ge 0.9$ m below the stone top; the check `min_foot_z` of $-0.02$ m only
separates "on a stone" from "fell".

### Implementation
`task_TI08.py`: `layout(seed)` jitters the stones, `stones_scene` writes `scenes/TI08_stones.xml`, `trial` runs `lib_step.prepare`,
`lib_step.crawl_to` with `lib_step.foothold`, and reads the foot positions at touchdown to compute the stone margin.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI08 --split tuning
```

### Demonstration
Not recorded yet.

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI08-tuning.json`, tuning-pass, 470 s wall): worst seed per check, max_roll_error_deg 0.763, max_pitch_error_deg 0.7551, max_torque_fraction 0.5552, max_stance_slip_m 0.0007709, n_other_contacts_max 0, max_placement_error_m 0.006642, stone_margin_min_m 0.03728, min_foot_z_m 0.007353, success_rate 1.

### Acceptance
Success rate 1.0, stone margin at least 22 mm (the foot sphere fully on the stone), no foot more than 20 mm below the top,
placement error at most 20 mm, roll and pitch at most 5 deg, torque at most 0.8, slip at most 10 mm, no other contact.

### Failure analysis
Not run on held-out seeds. The 10 mm of step-length margin and the 30 mm foothold zone are the two tight numbers.

### Next task
TI09 removes the regular layout.

---

## TI09 Traverse uneven ground

Status: **spec** (tuning seeds pass; held-out not run)

### Objective
Cross a patch of 0.1 m boxes whose heights are uniform in $[0.2h, h]$ for $h = 20$ and 40 mm, geometry known.

### Prerequisites
5.12, TI08.

### Theory
Adaptive foot placement picks, for each foot, the nearest point on the map whose surrounding disc is flat to within a
tolerance. A foot landing on a box edge can drop up to $h$; at $h = 40$ mm that equals the swing clearance, so a trial in
five may fail. The body attitude error follows the height difference across the foot span: 40 mm over the 0.28 m span is
$\arctan(0.04/0.28) = 8.1^\circ$, the basis of the 8 deg limit. Stage 5 completed 5 of 5 at 20 and 40 mm and 3 of 5 at 60 mm.

### Implementation
`task_TI09.py`: two heights per seed, `run._rough_trial(h, seed)`.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI09 --split tuning
```

### Demonstration
Not recorded yet.

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI09-tuning.json`, tuning-pass, 845 s wall): worst seed per check, completion_rate_20mm 1, completion_rate_40mm 1, max_roll_error_deg_completed 2.061, max_pitch_error_deg_completed 2.54.

### Acceptance
Completion 1.0 at 20 mm and at least 0.8 at 40 mm over ten box seeds; roll and pitch of completed runs at most 8 deg.

### Failure analysis
Not run on held-out seeds. 60 mm is deliberately not an acceptance height.

### Next task
TI10 gives the ground a property the map does not show: low friction.

---

## TI10 Recover from foot slip

Status: **spec** (tuning seeds pass; held-out not run)

### Objective
Trot at 0.20 m/s across a lane whose right half has friction 0.10 to 0.20, flag the slip within 0.2 s of its start from the
robot's own sensors, stop in a stand, and not flag on the dry lane.

### Prerequisites
Module 04 (Jacobian), module 06 (contact detection), module 09 (gaits, friction pyramid), TI01.

### Theory
Contact estimation from kinematics. A foot that is in stance and not slipping has zero world velocity. With the base velocity
$v_b$ and body rates $\omega$ in the base frame, the foot's base-frame velocity is
$$u_i = J_i(q_i)\,\dot q_i + \omega \times p_i = -v_b ,$$
the same for every non-slipping foot. A foot that slips by $s_i$ adds it: $u_i = -v_b + s_i$. For two stance feet
$$u_i - u_j = s_i - s_j ,$$
so a flag at $\|u_i - u_j\| > 0.10$ m/s (held 20 ms) implies one of them slips faster than 0.05 m/s. No base velocity estimate
is needed, only encoders and the gyro. Stage 5 stance slip is 3 to 9 mm per 0.2 s stance, 0.015 to 0.045 m/s, so 0.10 m/s is more
than twice the no-slip level. Feet count only after 12 N for 50 ms (module 06's threshold), so swing and touchdown are
excluded.

Friction estimate. At the flag the friction coefficient is $\hat\mu = \min_i |f_{t,i}|/f_{n,i}$ over the stance feet, and the
stand controller's pyramid uses $\hat\mu/\sqrt2$ (`abort`).

Budgets. Latency 0.20 s is one stance (trot period 0.4 s, duty 0.5). Stopping on $\mu = 0.1$ alone takes $v^2/(2\mu g) =
0.04/(2 \times 0.1 \times 9.81) = 20$ mm; with the 0.25 s reaction at 0.2 m/s (50 mm) the stop distance limit of 0.30 m is
loose, and what it covers is the trot-to-stand transition.

### Implementation
`task_TI10.py`: `lane_scene(mu)` (right half of $x \in [0.30, 1.60]$ m at the seed's $\mu \in [0.10, 0.20]$, left half at the foot's
0.8 times the seed's friction scale), `Detector` (the rule above, plus the truth onset: the first time a loaded foot's
contact point moves faster than 0.05 m/s for 20 ms), `trial` (module 09 trot through `motionlab.locomotion`, `abort` =
stand with the measured friction), and the dry lane as the control for false alarms.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI10 --split tuning
```
40 s of wall time for three seeds.

### Demonstration
![TI10 tuning seeds](figures/TI10_tuning.png)

One dot per tuning seed, value over threshold (1 = the limit). Detection rate, false alarms and falls are exact checks and are not drawn.

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI10-tuning.json`, tuning-pass, 56 s wall): worst seed per check, detection_latency_s 0.012, max_tilt_deg 4.635, stop_distance_m 0.008847, final_speed_m_s 0.002111, yaw_deviation_deg 0.4265, detection_rate 1, n_false_alarms 0, n_falls 0.

What I changed after the first tuning run, before any held-out run: the truth onset used the same 0.10 m/s as the flag, so
seed 1 counted as "detected too early" (the flag fired at 0.958 s and no foot had yet exceeded 0.10 m/s on its own) and the run
reported detection rate 0.667 and one false alarm. A pair difference above 0.10 needs one foot above 0.05, so the truth threshold
is 0.05 m/s; no limit of the acceptance entry changed.

### Acceptance
Detection rate 1.0, latency at most 0.2 s, no false alarms (dry lane, or a flag before the onset), no falls, tilt at most 20 deg,
stop distance at most 0.3 m, final speed at most 0.05 m/s, yaw deviation at most 30 deg.

### Failure analysis
Not run on held-out seeds. The yaw limit of 30 deg is a budget, not a derived bound (my inference): a friction difference of
0.5 between the sides gives at most 5.3 N m of yaw moment if both sides saturate. In the tuning runs yaw stayed under 0.5 deg.

### Next task
Stage 14 (fall recovery) handles the case in which the slip was not caught.

---

## TI11 Push a lightweight object with a foot

Status: **spec** (tuning seeds pass; held-out not run)

### Objective
Push a 0.10 m cube of 0.2 to 1.0 kg 0.10 m forward with the front-left foot, without tilting the trunk more than 4 deg.

### Prerequisites
TI03, module 07 (computed torque), module 08.

### Theory
A cube on the floor with Coulomb friction $\mu_o$ resists with $F_f = \mu_o m g$, at most $0.6 \times 1.0 \times 9.81 = 5.9$ N here.
The foot is a position-controlled spring: with computed torque the closed loop in task space is
$$\Lambda(\ddot x - \ddot x_d) + \Lambda\,2\zeta\omega_n(\dot x - \dot x_d) + \Lambda\,\omega_n^2 (x - x_d) = F_\text{ext},$$
so at rest the foot sits short of its target by
$$e = \frac{F_f}{\Lambda\,\omega_n^2}.$$
Worked with my first sweep (stiff cube contact, foot-cube friction 1.0). At $\omega_n = 12$ rad/s the push error on tuning seed 1 was 24.2 mm with $F_f = 0.37 \times 0.77 \times
9.81 = 2.8$ N, so $\Lambda\omega_n^2 = 116$ N/m and $\Lambda = 0.8$ kg; at $\omega_n = 20$ it was 7.2 mm, $K = 390$ N/m,
$\Lambda = 1.0$ kg. The ratio of the errors, 24.2/7.2 = 3.4, against $(20/12)^2 = 2.8$. At $\omega_n = 30$ the three
seeds gave 1.7, 2.4 and 1.2 mm. For the worst case of the draw ($F_f = 5.9$ N) and $\omega_n = 20$:
$e = 5.9/(0.9 \times 400) = 16$ mm, about the 15 mm limit, so the margin is in the seeds, not guaranteed.

Impact. The foot meets the cube at the end of 10 mm of free travel after a quintic that starts and ends at rest; peak foot speed is
$1.875 \times 0.11/1.6 = 0.129$ m/s, the cube's speed limit of 0.20 m/s is 1.5 times that. The force needed beyond friction is
$m\ddot x \approx 0.5 \times 0.2 = 0.1$ N, so a force near the 12 N limit means a hammering foot or a numerical artefact.

### Implementation
`task_TI11.py`: `object_scene` (cube as a mocap body, face friction 0.15 against the foot), `Cube` monitor (planar Coulomb
integration, pose written to the mocap every step), `push_plan` (`foot_paths` over lift 0.8 s, approach 1.0 s, push 1.6 s,
hold 0.3 s, retrace), `rejections` (pre-flight of the plan without the weight shift, and of the same plan 25 times faster).
The chain is `com_shift('FL')`, `push_object_FL`, `return_to_stand`.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI11 --split tuning
```

### Demonstration
Not recorded yet (`media/TI11_push_object.mp4` planned).

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI11-tuning.json`, tuning-pass, 78 s wall): worst seed per check, push_error_m 0.0107, object_lateral_m 0.002518, peak_object_force_N 4.57, object_speed_max_m_s 0.1739, max_foot_slip_m 0.000165, max_tilt_deg 2.891, peak_torque_frac 0.2981, success_rate 1, n_falls 0, no_shift_rejected true, too_fast_rejected true.

Three things I changed after the first tuning run, before any held-out run, each from a measurement:
1. The first run (wn = 12 rad/s, soft cube contact) failed on push error, 31 mm against 15 mm: the foot stops short by
   $F/(\Lambda\omega_n^2)$, and the foot's own contact is soft until it has sunk about 20 mm. I gave the cube a stiff contact
   (`solimp 0.9 0.95 0.002`) and raised wn to 20 rad/s, as EX01.
2. Lateral displacement was 22 mm against 20 mm: the foot-cube friction (1.0) put 0.2 of the normal force sideways. With 0.15
   the lateral displacement is 2.5 mm.
3. The "too fast" plan at 0.08 scale was not rejected (torque 0.53 of the limit); at 0.04 scale it is (torque 1.96), so the
   rejection check uses 0.04.
The peak force is the 20 ms mean of the contact force; the unfiltered peak at one step was 13 to 14 N.

### Acceptance
Success rate 1.0, no falls, push error at most 15 mm, lateral at most 20 mm, peak force at most 12 N, cube speed at most
0.20 m/s, slip at most 8 mm, tilt at most 4 deg, torque at most 0.6, and both pre-flight rejections.

### Failure analysis
The push error is bounded by compliance, so the held-out seeds with the heaviest, roughest cube are the ones to watch:
10.7 mm at tuning seed 1 against 15 mm.

### Next task
TI12 replaces the pushed mass by a spring.

---

## TI12 Press a simulated button

Status: **spec** (tuning seeds pass; held-out not run)

### Objective
Find a spring-loaded 40 mm pad on a wall from rays alone, press it 8 mm or more for 0.3 s with the front-left foot, and show that
a plan stopping 30 mm short does not press it.

### Prerequisites
TI03, module 06, TI11.

### Theory
Perception. A grid of rays from a point on the trunk (`mj_ray`, noise $2\ \text{mm} + 0.1\,\%$ of the range) returns points on
the wall and on the pad; points more than 20 mm in front of the median wall depth belong to the pad. Their centroid is the
estimate. The pad (40 mm wide) and the foot (radius 22 mm) leave a geometric tolerance of 20 + 22 = 42 mm; the localisation
limit is 15 mm. The range noise at 0.45 m is 2.5 mm and averages out over the points, so the error is the grid discretisation,
which my tuning runs put at 6 to 9 mm in total (8.9, 6.7 and 6.1 mm; the cause is my inference).

Spring. The pad has $k = 1500$ N/m, hard stop at 12 mm, pressed at $x \ge 8$ mm, i.e. $F = kx = 12$ N. The pad's equation is
$$m_p\ddot x + c\dot x + kx = F_\text{foot}, \qquad 0 \le x \le 12\ \text{mm},$$
integrated by the monitor with $m_p = 0.05$ kg and $c = 15$ N s/m. At the hard stop the spring carries 18 N; tipping the robot
about the near support edge, with the CoM 40 mm inside and the force line 0.10 m above the floor, needs
$15.2 \times 9.81 \times 0.04/0.10 = 60$ N, so 30 N is half of that.

The foot must push 12 N or more. With the stand controller ($\omega_n = 20$) and the foot's soft contact the first tuning run
reached 3.4 N and 2 mm of pad travel, because a 16 mm penetration through $\Lambda\omega_n^2 \approx 360$ N/m is under 6 N and
the foot contact impedance is low; the pad is now a stiff contact and the controller $\omega_n = 40$ ($K \approx 1400$ N/m).

### Implementation
`task_TI12.py`: `button_scene` (wall, mocap pad with stiff contact), `perceive`, `press_plan` (lift, move over the pad,
hover 30 mm, press to 4 mm past the hard stop, hold 0.6 s, retrace), `Probe` (pad integration, force, wall contacts), `one`
(pre-flight, then the chain `com_shift`, `press_button_FL`, `return_to_stand`). The control run uses a depth of $-30$ mm.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI12 --split tuning
```

### Demonstration
Not recorded yet (`media/TI12_press_button.mp4` planned).

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI12-tuning.json`, tuning-pass, 106 s wall): worst seed per check, button_error_m 0.008863, peak_press_force_N 27.61, n_wall_contacts 0, max_foot_slip_m 0.0005061, max_tilt_deg 2.72, peak_torque_frac 0.3516, pressed_s 1.036, press_depth_m 0.01004, success_rate 1, n_false_presses 0, n_falls 0.

### Acceptance
Success rate 1.0, no falls, no false press, localisation error at most 15 mm, depth at least 8 mm for at least 0.3 s, peak
force at most 30 N, no wall contact by any robot part, slip at most 8 mm, tilt at most 5 deg, torque at most 0.6.

### Failure analysis
The measured margin on force is 27.6 N against 30 N (tuning, worst seed). It comes from the controller stiffness times the 4 mm
overshoot past the hard stop; if it fails, shorten the overshoot, which leaves the 8 mm trigger (12 N) untouched.

### Next task
TI13 pushes something that moves under the trunk, not a foot.

---

## TI13 Open a lightweight hinged obstacle

Status: **spec** (tuning seeds pass; held-out not run)

### Objective
Trot at 0.20 m/s into a panel hinged at the side of the path, push it open with the trunk, and walk through with the panel
at least 75 deg open when the base passes $x = 0.75$ m.

### Prerequisites
Module 09, TI11.

### Theory
The panel is 0.45 m wide, hinged 0.25 m off the centre line at $x = 0.45$ m. With the hinge at $y_h = 0.25$ m its free end is at
$$y_e(\theta) = y_h - W\cos\theta .$$
The robot occupies $|y| \le 0.16$ m (thigh at $y = 0.142$ plus its radius). To pass without touching the panel the free
end must be outside that:
$$y_e \ge 0.16 \;\Rightarrow\; \cos\theta \le \frac{0.25 - 0.16}{0.45} = 0.2 \;\Rightarrow\; \theta \ge 78.5^\circ .$$
A point on the trunk centre line ($y = 0$) can push the panel only to $\cos\theta = 0.25/0.45$, 56 deg; after that the legs, at
$y = \pm 0.142$, carry on, so the final angle is set by the geometry, not by the control. 75 deg is that bound less 3 deg for a
panel resting against the trunk.

Torque. The panel's inertia about the hinge is $I = m(W^2/3 + t^2/12) = 0.5 \times 0.0675 = 0.034$ kg m$^2$; hinge friction
loss 0.2 to 0.6 N m acts at a lever of at most 0.45 m, so 1.3 N quasi-static. Force on the robot beyond that is impact:
$0.5\ \text{kg} \times 0.2\ \text{m/s}$ gives an impulse of order 0.1 N s.

Contact solver. The panel is a mocap body (Shared ideas), so the solver sees it as immovable and its damper pushes back with
$(2/\tau)\,m_\text{eff}\,v$, with $\tau$ the contact time constant: 75 N for $\tau = 0.08$ s, 15 kg and 0.2 m/s. A time
constant of 0.3 s brings that to 20 N.

### Implementation
`task_TI13.py`: `door_scene` (mocap panel, `solref 0.3 1`), `Probe` (hinge integration with Coulomb friction, damping 0.2 N m s/rad,
$0 \le \theta \le 1.75$ rad; the angle when the base passes $x = 0.75$ m; the force on the panel), `one_seed` (module 09 trot
through `motionlab.locomotion`, done when the base is 0.9 m ahead).

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI13 --split tuning
```

### Demonstration
Not recorded yet.

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI13-tuning.json`, tuning-pass, 21 s wall): worst seed per check, peak_door_force_N 26.23, max_tilt_deg 4.199, door_angle_at_pass_deg 78.7, mean_speed_m_s 0.1924, success_rate 1, n_falls 0.

What I changed after the first tuning run, before any held-out run: the scene first had the panel on a real hinge joint, which
module 05's dynamics cannot take (the tree asserts a robot-only model), so the panel became a mocap body. With
`solref 0.02` the force on the panel was a single 2 ms spike of 339 N (seed 0) and the panel was flung open to 96 deg; with
0.08 s the raw peak was 92 N; the 20 ms mean peaked at 33 N with 0.2 s and 26 N with 0.3 s, which is what the task now uses.
The force check is on the 20 ms mean.

### Acceptance
Success rate 1.0, no falls, panel at least 75 deg open at the pass, peak force at most 30 N, mean speed at least 0.10 m/s,
tilt at most 15 deg.

### Failure analysis
The measured margin on the angle is small, 78.7 deg at the worst tuning seed (79.5, 79.3, 78.7) against 75. It is set by the
geometry above (78.5 deg clears the legs) more than by the control, so a heavy panel with high hinge friction is the one
to watch.

### Next task
TI14 returns to the step, with the step height unknown.

---

## TI14 Detect and climb an unknown step

Status: **spec** (tuning seeds fail on sample size, see Acceptance; held-out not run)

### Objective
Measure the height and edge of a step (0.04 to 0.15 m, edge 0.47 to 0.53 m) from a point cloud, decide whether it is
traversable, climb it if so, and never climb one it should have refused.

### Prerequisites
Stage 11 11.01, 11.02 and 11.05, TI04.

### Theory
Decision under measurement error. The step height is estimated with standard deviation $\sigma_h = 3.4$ mm (frozen in 11.02).
A height is classified traversable if
$$\hat h + k\sigma_h \le h_\text{max}, \qquad k = 2,\ h_\text{max} = 0.11\ \text{m},$$
so the decision limit is $0.11 - 0.0068 = 0.1032$ m. $h_\text{max}$ is the largest height 5.08 verified. With heights uniform in
$[0.04, 0.15]$, the fraction below 0.1032 is $0.0632/0.11 = 57\,\%$, 5.7 of ten expected, hence `n_attempted >= 3`. Only heights
between 0.1032 and 0.11 m (6 % of the draw) are decided conservatively, so the agreement with the plain rule $h \le 0.11$ m is at least
0.8 with margin.

Sensing. The point cloud comes from 2000 rays cast from 0.6 m behind the start in the true scene (range noise $3\ \text{mm} +
0.2\,\%$), not from a Gazebo depth camera, so this task is stage 11's decision with stage 5's climb in one simulator.

### Implementation
`task_TI14.py`: `depth_points` (rays), stage 11 `terrain.detect_step` and `terrain.classify` loaded without copying,
`mujoco_path.trial` for the climb on the perceived height and edge, the limit read from `results/5.08.json`.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI14 --split tuning
```

### Demonstration
Not recorded yet. The Gazebo version of the same task is stage 11 task 11.05.

### Measurement
Held-out seeds 1000 to 1009: not run. Tuning seeds 0, 1, 2 (`results/TI14-tuning.json`, tuning-fail, 274 s wall): worst seed per check, detection_rate 1, height_error_max_m 0.0004097, edge_error_max_m 0.0005037, n_attempted 2, n_unsafe 0, climb_success_rate 1, agree_rate 0.6667, limit_m 0.11.

Status note: this entry fails on the tuning seeds, by sample size and not by the perception. `n_attempted >= 3` needs all three
tuning seeds to be traversable, and seed 0 drew 110 mm, inside the 6 % band 0.1032 to 0.110 m that the margin $2\sigma_h$
refuses although the plain rule accepts it, which also gives agreement 2/3 against 0.8. Over ten held-out seeds the expected
numbers are 5.7 attempts and 0.94 agreement. Detection (height error 0.41 mm, edge error 0.50 mm), safety (no unsafe attempt)
and climbing (2 of 2) all passed. I did not move either threshold.

### Acceptance
Detection rate 1.0, height error at most 5 mm, edge error at most 20 mm, no unsafe attempt (classified traversable and failed),
at least 3 attempts, climb success at least 0.9, decision agreement at least 0.8.

### Failure analysis
Not run on held-out seeds. The edge limit of 20 mm depends on the planner stopping 80 mm before the edge with a 40 mm foothold
margin; 11.05 tested belief errors of 50 and 70 mm.

### Next task
Stage 10 (autonomous navigation) calls this decision when a route crosses a step.
