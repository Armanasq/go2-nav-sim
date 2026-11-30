# Stage 15. Terrain and physical interaction

Fourteen tasks in which the Go2 changes its footing or touches something: inclines, a lateral slope, one foot on a platform,
a step up and down, a bar, a gap, stepping stones, uneven ground, a foot that slips, a pushed cube, a spring-loaded button, a
hinged panel and a step it has to find first. Each task has a falsifiable check, written before it was run, in
[`acceptance.json`](acceptance.json). The held-out seeds (1000 to 1009; 1010 to 1019 for TI03, TI11 and TI12, whose first run failed and which were changed under a logged entry in `acceptance.json`) were run on the frozen thresholds: 14 tasks are `verified` and 0 `failed`; every Measurement section gives the worst seed against each threshold, and the tuning seeds (0, 1, 2) are the runs the parameters were set on.

The method (author, check, preview, execute, evaluate, save), the API and the held-out protocol are in
[`skills/README.md`](../../skills/README.md); the template is [`skills/stage_template/`](../../skills/stage_template/README.md).
The ten headings are those of [`curriculum/spec.md`](../../curriculum/spec.md); the task list is section D of
[`curriculum/skills-spec.md`](../../curriculum/skills-spec.md).

```bash
cd go2-nav-sim
PY=.venv-modules/bin/python
$PY tasks/s15_terrain-interaction/run.py TI03 --split tuning        # as often as needed; also: all
MUJOCO_GL=glfw DISPLAY=:0 flock /tmp/go2_render.lock $PY tasks/s15_terrain-interaction/run.py TI03 --split heldout --video   # DISPLAY: the one `ls /tmp/.X11-unix` lists
$PY -m pytest -q tasks/s15_terrain-interaction/tests                  # no simulation, a few seconds
```

## Status

Thresholds in `acceptance.json` come from a physical limit, a module number or the spec, and each entry's `basis` says which. Held-out seeds are run once, after the tuning seeds pass, and freeze the entry together with `task_<id>.py` (`acceptance.lock.json`); a change after a freeze needs a `changes` entry in `acceptance.json` and a new held-out run. `verified` and `failed` are held-out results. The status of each task is read from `results/<id>.json`, and the website shows the same value.

| Task | Verification | Seeds (tune / held-out) | Code | Status |
|---|---|---|---|---|
| TI01 | pitch tracking on an incline | 3 / 10 | `task_TI01.py` | verified |
| TI02 | roll and drift on a lateral slope | 3 / 10 | `task_TI02.py` | verified |
| TI03 | foot placement on a platform | 3 / 10 | `task_TI03.py` | verified |
| TI04 | step-up completion | 3 / 10 | `task_TI04.py` | verified |
| TI05 | step-down completion | 3 / 10 | `task_TI05.py` | verified |
| TI06 | obstacle crossing | 3 / 10 | `task_TI06.py` | verified |
| TI07 | gap crossing | 3 / 10 | `task_TI07.py` | verified |
| TI08 | stone placement margin | 3 / 10 | `task_TI08.py` | verified |
| TI09 | uneven-ground completion | 3 / 10 | `task_TI09.py` | verified |
| TI10 | slip detection and stop | 3 / 10 | `task_TI10.py` | verified |
| TI11 | push distance of a cube | 3 / 10 | `task_TI11.py` | verified |
| TI12 | press depth of a button | 3 / 10 | `task_TI12.py` | verified |
| TI13 | door angle at passing | 3 / 10 | `task_TI13.py` | verified |
| TI14 | step height and edge estimate | 3 / 10 | `task_TI14.py` | verified |

verified: TI01, TI02, TI03, TI04, TI05, TI06, TI07, TI08, TI09, TI10, TI11, TI12, TI13, TI14; failed: none.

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
penetration. Two consequences in this stage: a foot commanded below a platform presses with little force (TI03: 0.9 to 2.0 N at 14 mm and 2.0 to 3.1 N at 20 mm
of commanded depth in my runs, about 0.19 N per millimetre), and a foot pushing something must be stiff because a position-controlled foot stops short of its
target by $F/K$, with $K = \Lambda\,\omega_n^2$ the foot stiffness of module 07's computed torque ($\Lambda$ the foot's
effective mass, measured in TI11 as 0.7 to 1.0 kg).

**Objects that move.** Modules 05 to 09 build their dynamics from the whole model and assume the robot is its only moving body,
so the cube (TI11), the button pad (TI12) and the panel (TI13) are mocap bodies. A monitor integrates their motion (Coulomb
friction, spring, hinge) from the contact force and writes the pose every step, one step (2 ms) late. The contact solver sees
such a body as immovable, so a force read at one step can be several times what the object feels; TI11 and TI13 therefore score
the 20 ms moving mean of the force.

---

## TI01 Walk on an inclined surface

Status: **verified**. Held-out seeds 1000 to 1009, run to completion once, thresholds as in `acceptance.json` (hash `c48b296395329fc2`, `results/TI01.json`); tuning seeds 0 to 2 `tuning-pass`. Code `task_TI01.py`.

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
`task_TI01.py` draws `a = round(rng.uniform(10, 18), 1)` deg from the seed, walks `run.walk(ramp_scene(a), 0.9, **GAIT_502)` uphill, then `run.walk(ramp_scene(a, down=True), 0.9, ...)` downhill inside `fix_5_03.reanchored()`. A seed succeeds if both walks reach $x = 0.9$ m. It takes the per-check maximum over the two directions and the worst seed over the split. The controller is the stage 5 crawl: one foot swings at a time, the other three hold a support triangle, and the body reference pitches with the plane through the four foot targets. The downhill walk re-reads the stance before each leg and shifts the body more slowly than the uphill one (65.3 s against 52.5 s for the same 0.9 m).

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI01 --split tuning     # seeds 0, 1, 2
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI01 --split heldout    # seeds 1000 to 1009, freezes the hash
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI01_video.py   # MUJOCO_GL=glfw, DISPLAY set
```
Each seed is two crawls of 52.5 s and 65.3 s of simulated time. Ten seeds took 3095 s on a machine at load average 40, about 374 s for three seeds at load 9.5, so the wall time is load-dominated.

### Demonstration
`media/TI01_incline.mp4`: seed 1000 (14.2 deg), uphill then downhill at 6x speed, 19.7 s. `media/TI01_incline.png`: the robot at the end of the uphill walk. `figures/TI01_heldout.png`: each seed's value divided by its threshold for the five continuous checks; every dot is below 1, the slip dots are highest at 0.61 to 0.76.

### Measurement
Held-out seeds 1000 to 1009, worst seed per check: RMS pitch error 0.291 deg (limit 1.5), peak pitch error 0.938 deg (5), peak roll error 0.691 deg (5), stance slip 7.60 mm (10), contacts other than feet 0 (0), torque 0.492 of the limit (0.8), success rate 1 (1). Tuning seeds 0 to 2 gave 0.295, 0.948, 0.694, 7.66 mm, 0, 0.495, 1 (`results/TI01-tuning.json`).

### Acceptance
`acceptance.json` TI01, thresholds unchanged between the tuning and the held-out run: success rate 1.0 over 10 seeds; RMS pitch error at most 1.5 deg; peak pitch and roll error at most 5 deg; slip at most 10 mm; no contact other than the feet; torque at most 0.8 of the limit. All pass.

### Failure analysis
Two limits can stop a slope walk. Friction: all four feet hold if $\tan\theta \le \mu$ (cone) or $\mu/\sqrt2$ (pyramid), with $\mu = 0.8$ that is 38.7 and 29.5 deg. Worked example, seed 1001 ($\theta = 14.9$ deg, $m g = 149.2$ N): $N = 149.2\cos 14.9^\circ = 144.2$ N, $T = 149.2 \sin 14.9^\circ = 38.4$ N, about 36 N and 9.6 N per foot, $\tan\theta = 0.266$, 33 % of $\mu$ and 47 % of the pyramid limit. Friction was not the limit in any run: the largest slip was 7.6 mm of a 10 mm allowance, and I read it as creep during the weight shift, not a slide (my inference), since it grows with $\theta$ from 6.0 to 7.6 mm over 10.0 to 14.9 deg instead of jumping.

Geometry: with the trunk level the two ends would stand $0.387\tan 14.9^\circ = 0.103$ m apart in height, so each leg would be 51 mm shorter or longer than at the standing posture (0.266 m), which is why the pitch reference follows the plane. The peak pitch exceeds the plane angle by about 0.5 deg on every seed, a stable offset that does not grow with $\theta$ (its cause I did not trace).

Pitfalls. The uphill and downhill scenes are different MuJoCo models; a video recorder built for one cannot render the other (my first video showed the downhill robot as scattered parts), so `TI01_video.py` uses one recorder per scene and joins the files. The slip check is the least-margin check (0.61 to 0.76 of its limit), so a gait change should be re-checked against slip first. I did not run the task above 15.1 deg; a seed set that draws 17 to 18 deg would raise the slip (extrapolating 0.34 mm per deg gives about 8.6 mm downhill at 18 deg, my inference).

### Next task
TI02 puts the same slope across the walking direction, where the roll loop replaces the pitch loop.

---

## TI02 Walk across a lateral slope

Status: **verified**. Held-out seeds 1000 to 1009, run to completion once, thresholds as in `acceptance.json` (hash `6bfd3c63aad8b940`, `results/TI02.json`); tuning seeds 0 to 2 `tuning-pass`. Code `task_TI02.py`.

### Objective
Crawl across a slope of 8 to 15 deg until the body reference passes $x = 0.6$ m (the base has then travelled 0.76 m, measured) with roll and pitch within 3 deg of level, a downhill drift of at most 0.1 m per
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
`task_TI02.py` draws a slope per seed, $\theta \sim U(8^\circ, 15^\circ)$ rounded to 0.1 deg from `numpy.random.default_rng(seed)`,
builds `lib.side_scene(theta)` (a box tilted about the x axis, rising towards +y, through the origin) and calls stage 5's
`run.walk` with the 5.04 timing `SIDE_T = (1.2, 0.2, 0.4, 0.2)` s (shift, unload, swing, load). The controller is stage 3's
`Posture` through stage 5's `TerrainPosture`: for each leg in the crawl order the body reference moves over the support
triangle (minimum-jerk, 1.2 s), the swing foot is unloaded (0.2 s), swings 0.10 m forward at the same $y$ (0.4 s, 0.04 m
clearance) and is loaded again (0.2 s). Inverse kinematics runs every 2 ms and the vertical and lateral foot forces come from
stage 3's force distribution over the loaded feet. The trunk reference is level in roll (`follow_roll=False`) and follows the
terrain in pitch, which is 0 on this slope.

What the task adds to 5.04 is the draw, the stricter bound (3 deg instead of 5 deg) and the diagnostics. The walk runs until
the body reference passes $x = 0.6$ m and then re-centres the body over the feet (0.8 s) and holds 0.5 s, so the body ends
0.76 m from its start (measured, held-out 0.7608 to 0.7614 m): the last full gait cycle carries the reference past the goal.
`completed` in 5.04 means the gait finished and the base covered at least 90 % of the reference distance, 0.72 m.

Derivation of the numbers the checks rest on. Let $\theta$ be the slope, $m$ the mass, $w = 0.284$ m the track and $h = 0.267$ m
the centre-of-mass height.

1. Sliding. With the whole weight carried by the feet, the component of $mg$ along the slope is $mg\sin\theta$ and the normal
   force is $mg\cos\theta$. A foot holds if the tangential force stays inside the friction cone, so the whole stance holds if
$$\frac{mg\sin\theta}{mg\cos\theta} = \tan\theta \le \mu .$$
   At $\theta = 15^\circ$, $\tan\theta = 0.268$; the basis in `acceptance.json` uses $\mu_\text{foot}\cos\theta = 0.77$, so
   $\mu \approx 0.8$ and the margin is a factor 3.
2. Tipping over the downhill foot line, for a trunk parallel to the slope. Rotating the weight vector into slope coordinates,
   its lateral component at height $h$ above the contact plane moves the weight line by $h\tan\theta$ across the support. The
   line reaches the downhill foot line when
$$h\tan\theta_\text{tip} = \frac{w}{2} \;\Rightarrow\; \theta_\text{tip} = \arctan\frac{0.142}{0.267} = 28.0^\circ .$$
3. Level trunk. The reference keeps the trunk level, so both hip axes stay at the same height and the feet sit on a tilted
   plane. The downhill legs extend by the height difference of the contact points,
$$\Delta\ell = w\tan\theta .$$
   A roll error $\varphi$ of the trunk, measured against the level reference, is an equivalent leg-length error across the
   track of $w\sin\varphi \approx w\varphi$. For 3 deg: $0.284 \times 0.0524 = 14.9$ mm; for 1 deg: 5.0 mm.
4. Drift. `drift_per_m` is $|y_\text{end} - y_\text{start}| / (x_\text{end} - x_\text{start})$ of the base. A limit of 0.1 is a mean
   heading of $\arctan 0.1 = 5.7^\circ$ downhill.

Worked example at 15 deg with this robot's numbers: $\Delta\ell = 0.284\tan 15^\circ = 76.1$ mm predicted. I measured it in
the run (diagnostic in `results/TI02_extra.json`): the median over the walk of the mean height of the two uphill feet minus
the mean height of the two downhill feet was 74.6 mm, and the measured left-right foot distance was 0.277 m, so
$0.277\tan 15^\circ = 74.2$ mm. The 2 mm gap to the 76.1 mm above is the 7 mm difference between 0.284 m and the foot track
the controller actually keeps. On the ten held-out walks the same two numbers agree to 0.5 mm or better (for example seed
1001, 12.3 deg: 61.6 mm measured, 61.3 mm from $w\tan\theta$).

Expert notes. The tipping formula in step 2 applies to a trunk that follows the slope. With a level trunk the weight line
stays in the middle of the plan-view foot rectangle regardless of the slope, so the plan-view stability margin is the flat
one (my inference from the geometry, not tested separately). What the slope costs a level trunk is lateral friction demand
$\tan\theta$ and leg-length range at the abduction joints, not support margin. Real hardware adds foot compliance and
terrain roughness in the lateral direction, which this smooth plane does not have.

### Execution
```bash
export MUJOCO_GL=glfw DISPLAY=:0           # the display that ls /tmp/.X11-unix listed with a running Xorg; see the pitfalls
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI02 --split tuning
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI02 --split heldout
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI02_video.py   # video of tuning seed 0
.venv-modules/bin/python tasks/s15_terrain-interaction/TI02_extra.py                              # 15 and 20 deg diagnostic
```
One walk takes 49.3 s of simulated time (24 foot steps). Wall time under the shared machine load (load average 30 to 44):
tuning 3 seeds about 165 s, held-out 10 seeds 1436 s.

### Demonstration
- `media/TI02_lateral_slope.mp4`: tuning seed 0, 12.5 deg, 960x540, H.264, 12.8 s, 673 kB, 4x time-lapse (the 4 s of rest and
  stand-up are skipped), camera in front of the robot looking back along its path so the roll of the trunk against the tilted
  floor is visible. Still: `media/TI02_lateral_slope.png`.
- `figures/TI02_heldout.png`: per seed, each check divided by its threshold (all ten dots inside 1).
- `figures/TI02_heldout_attitude.png`: roll and pitch error and base position against time for the first seed of the split
  (the plot title says "seed 0": it is the first seed of the split, here 1000, 11.6 deg). `figures/TI02_tuning_attitude.png` is
  seed 0 itself, 12.5 deg.

What a healthy plot looks like: roll and pitch error are a thin band within about 0.5 deg of zero, with a spike at each
weight transfer and one larger at the final re-centring move (-0.95 deg at about 48.5 s); the forward position climbs in
steps of about 65 mm, two per gait cycle, with plateaus while the body shifts; the lateral position swings 0.1 m uphill during each shift
and comes back.

### Measurement
Held-out seeds 1000 to 1009, worst seed per check (`results/TI02.json`): max_roll_error_deg 0.9821 (seed 1001, 12.3 deg),
max_pitch_error_deg 0.3855, drift_per_m 0.04348, max_stance_slip_m 0.006395, n_other_contacts_max 0, max_torque_fraction
0.4441, success_rate 1.0. Per seed the roll error rises with the angle, from 0.88 deg at 8.0 deg to 0.98 deg at 12.3 deg, the
slip from 4.0 mm to 6.4 mm, the drift from 0.025 to 0.043 per metre. The minimum three-leg margin (distance of the
weight line to the support-triangle edge while one leg swings) was 34.0 to 35.4 mm on every seed, against the 40 mm the gait
asks for.

Diagnostic outside the acceptance draw (`results/TI02_extra.json`, one walk each, no seed involved):

| Slope | Completed | Max roll error | Max slip | Drift per m | Foot-height spread |
|---|---|---|---|---|---|
| 15 deg | yes | 1.044 deg | 8.3 mm | 0.0584 | 74.6 mm |
| 20 deg | yes | 3.237 deg | 17.0 mm | 0.0960 | 97.4 mm |

At 15 deg the walk passes every check with the least margin in slip (83 % of 10 mm). At 20 deg the walk still finishes but
would fail the roll check (3.24 deg against 3.0) and the slip check (17 mm against 10 mm). The measured foot track also shrank, from 0.277 m at 15 deg to 0.266 m at 20 deg. The roll error grew 3.1 times for
a 1.36 times larger $\tan\theta$, so the loop is not linear in the slope; I did not find the cause (the candidates are the
abduction joint approaching its range at the downhill rear leg, as the failure analysis suggests, and the foot sinking into
the soft contact). Drift per metre is the end-minus-start base displacement: in the plot the base sits within -10 to +100 mm
of its start for the whole walk, and the -34 mm end value (seed 0) appears in the last 0.8 s re-centring move, so the metric
measures where the final stance lies relative to the start, plus foot creep (my inference; I did not separate the two).

### Acceptance
Success rate 1.0; roll and pitch error at most 3 deg; drift per metre at most 0.1; slip at most 10 mm; no contact other than
the feet; torque at most 0.8 of the limit. Frozen before the first held-out run. Result: verified (held-out worst values in
the table above, all within 0.60 of their thresholds: roll 0.33, pitch 0.13, drift 0.43, slip 0.64, torque 0.56).

### Failure analysis
No held-out seed failed. Where it would fail: the slip check has the least margin on this draw (0.64 of the threshold) and the
20 deg diagnostic shows roll (3.24 deg) and slip (17 mm) crossing their limits, so the validity of the task is bounded at about
15 deg by the thresholds, not by tipping (28 deg) or sliding ($\tan 20^\circ = 0.36$ against $\mu \approx 0.8$). A failure on
roll should first be checked at the downhill rear leg's hip abduction range, since $\Delta\ell$ is largest there (I did not
instrument the joint, so this stays a hypothesis). The ten held-out slopes stop at 12.3 deg: the 15 deg end of the range is
covered only by the diagnostic, not by a held-out seed.

#### Pitfalls
- The crawl moves the base 0.1 m uphill during each shift to put the weight line over the support triangle. Reading the
  lateral position mid-walk gives a drift of the wrong size and sign; read it at the end of a stance.
- Roll and pitch error here are against the reference, not against gravity: the trunk reference is level in roll, so a slope
  does not show as a roll error unless the stabilisation fails.
- Foot creep (4 to 6 mm per walk) is soft-contact sinkage and settling under load, not sliding: $\tan\theta \approx 0.2$ against
  $\mu \approx 0.8$ gives no sliding.
- The first video attempt wrote nothing: I set `DISPLAY=:1`, there was no X server on that display (`ls /tmp/.X11-unix` showed
  X0, X1024, X1025 and a running Xorg on :0), the recorder disabled itself with a warning and the run continued, so the helper
  returned no mp4. With `DISPLAY=:0` it recorded. Check the warning line, and check that `media/` has the file.
- Under a load average of 30 to 44 the walks are slow but the simulation is deterministic: the tuning numbers repeat to four
  digits between runs.

### Next task
TI03 leaves the crawl and uses the motion lab's own Cartesian foot control.

---

## TI03 Place one foot on a platform

Status: **verified**. Held-out seeds 1020 to 1029, run to completion once, thresholds as in `acceptance.json` (hash `1332318f0b0b6ed8`, `results/TI03.json`); tuning seeds 0 to 2 `tuning-pass`. Code `task_TI03.py`.

### Objective
From a perturbed stand, shift the weight over three feet, lift the front-left foot, put it on a 0.05 m platform within 15 mm
of the target and at least 22 mm from the platform edge, press for 0.8 s, and return, with the other three feet staying put.

### Prerequisites
Module 04 (IK, Jacobian), module 08 (CoM margin, GRF QP), `skills/README.md` sections 3 and 4, EX01.

### Theory
**Intuition.** Putting a foot on a platform is three questions. Can the other three feet carry the body while one leaves the floor? Can the leg reach the
spot? And in which frame is the spot defined? The first two are geometry and balance, the third decided the first held-out run of this task.

**From a foot position to joint angles.** The leg is three revolute joints, so a foot position $p$ in the base frame maps to joint angles by module 04's
closed form and back by the Jacobian,
$$q = \mathrm{IK}(p), \qquad \dot p = J(q)\,\dot q, \qquad \dot q = J^{-1}\dot p ,$$
valid inside the reachable shell $|l_1 - l_2| \le \lVert p - p_\text{hip}\rVert \le l_1 + l_2 = 0.426$ m. `motionlab.foot_paths` runs the IK along a `line` with
all legs on one clock. At the stand posture $q = (0, 0.9, -1.8)$ rad the front-left foot is at $p = (0.192, 0.142, -0.266)$ m in the base frame (hip at
$(0.193, 0.047, 0)$) and the Jacobian is
$$J = \begin{pmatrix} 0 & -0.266 & -0.134 \\ 0.266 & 0 & 0 \\ 0.096 & 0.001 & -0.166 \end{pmatrix}\ \text{m/rad}$$
(my run of `Leg.jacobian`). The $x$ row says a joint offset of 0.03 rad (the task's `joint_offset_sd_rad`) moves the foot by $0.03\,\lVert J_x \rVert = 8.9$ mm per
standard deviation from the leg alone; the body pitch from the payload and the other legs' offsets adds to it. That spread is what the next part is about.

**Before the foot leaves the floor.** The other three must carry the load: the ground projection of the centre of mass must lie inside the triangle of the three
feet by a margin $\epsilon = 40$ mm. `com_shift('FL')` moves the body $(-35.8, -26.7)$ mm with all four feet planted to get there. Without it the margin check
fails in the pre-flight ($-4.4$ mm at $t = 2.4$ s on tuning seed 0).

**The target height.** The platform top is at $h = 0.05$ m and the foot sphere has radius $r = 0.022$ m, so touching the top puts the sphere centre at
$h + r = 0.072$ m. The target is $\delta = 20$ mm lower, $z_\text{t} = h + r - \delta = 0.052$ m, because the soft contact (Shared ideas) carries a load only when
the controller pushes into it. The foot centre rests at $z_0 = 9.2$ mm, not 22 mm, because the stance foot sinks 13 mm. Worked path for the nominal start
(my run of `place_plan` on the unperturbed stand): the target is $\Delta z = 0.052 - 0.0092 = 0.0428$ m above the foot, the path rises $\Delta z + 0.04 = 0.0828$ m, advances
0.0729 m and descends. The IK gives $(q_\text{thigh}, q_\text{calf})$ = (0.904, -1.804) at the floor, (1.137, -2.264) at the top, (0.721, -2.194) after the
advance and (0.681, -1.988) pressed. The calf limit is $-2.723$ rad, so the lift uses 0.46 rad of the 0.92 rad between the stand value and the limit, and
$\lVert p - p_\text{hip}\rVert$ goes 0.282, 0.206, 0.218, 0.253 m against the 0.426 m shell. A 0.30 m platform needs $\Delta z > 0.28$ m: the pre-flight refused it
(`joint_speed`, `reachable`, `grf` and `torque` all failed) before anything moved.

**Which frame holds the target?** The platform is in the world, its edge at $x_\text{e}$, and the foot must land at $x_\text{e} + 0.04$ m. A plan that advances the foot by a
fixed $\Delta$ from where it stands lands at $x_{f0} + \Delta$, and the landing distance is
$$d = x_\text{land} - x_\text{e} = (x_\text{nom} + e) + \Delta - x_\text{e} = 0.04 + e ,$$
with $e$ the error of the start posture. In the first held-out run $e$ had mean $-12.4$ mm and standard deviation 7.3 mm over ten seeds, so $d$ falls below
the 22 mm foot radius when $e < -18$ mm, about one draw in four. Referencing the target to the edge gives
$\Delta = x_\text{e} + 0.04 - x_{f0}$ and $d = 0.04$ m minus the tracking error, whatever $e$ is. That is what `place_plan` does now, and the landing distance
is 35.7 to 39.5 mm on ten held-out seeds.

![landing distance before and after the world-referenced target](figures/TI03_worldtarget.png)
Grey: the target `foot0 + 0.07 m`; green: the target referenced to the edge, on seeds 1000 and 1006 (the two that failed first) and on seeds 2000 to 2009, which
are in neither list of `acceptance.json`. Landing distance 12.0 to 36.6 mm against 36.9 to 39.8 mm.

**Soft contact.** The force a pressed foot reads is set by the commanded depth and the foot's stiffness, not by the weight. At 14 mm of commanded depth the
minimum force over the hold was 0.89 to 2.06 N on the seeds I ran, and at 20 mm 2.0 to 3.1 N: about 0.19 N per millimetre, against the 37 N of a quarter of the weight
(stage 5.05). Among the seeds I tried at both depths the lightest payload (seed 1013, 0.12 kg) gave the lowest force; on the final held-out seeds the lowest was 2.30 N at 0.58 kg, so the payload does not set it alone.

### Implementation
`task_TI03.py`: `platform_scene` (box, top 0.05 m, near edge at x = 0.2234 m, 0.03 m beyond the nominal front-left foot), `place_plan` (`foot_paths` over four `line`
segments of 0.7, 0.9 and 0.8 s, hold 0.8 s, retrace; the advance is computed in the plan from the measured foot position so that the foot lands 0.04 m past the platform edge in the
world), `make_skill` (`joint_ct`, module 07), `rejections` (`ti.preflight` runs `motionlab.check` on the robot-only model: the plan without the weight shift and the 0.30 m
platform must be refused), `Probe` (front-left to platform contact force from `mj_contactForce`, and any other robot to platform contact). The chain is `com_shift('FL')`,
`place_FL`, `return_to_stand`. The press target is 20 mm below the platform top. The placement error is the distance of the foot centre from the planned point during the hold.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI03 --split tuning
MUJOCO_GL=glfw DISPLAY=:0 flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI03 --split heldout --video
```
Ten held-out seeds took 151 s with the video. `DISPLAY` is the display that `ls /tmp/.X11-unix` lists: when it names one that no longer exists, the recorder in `run.py --video`
disables itself with a warning and the numbers are unaffected, but there is no video. The figure of the landing distance comes from a diagnostic run (`results/TI03_worldtarget.json`) of the fixed-advance plan against the world-referenced one; the fixed-advance plan is no longer in `task_TI03.py`.

### Demonstration
`media/TI03_place_foot.mp4` (960x540 H.264, 8.9 s, 0.40 MB, held-out seed 1020) and `media/TI03_place_foot.png`, the last frame, with the robot back at the stand; orange discs
mark the contacts and the platform is the tan box. `figures/TI03_heldout.png` shows each seed's value divided by its threshold, one dot per seed; the dots above the line are the
minimum checks (landing distance, press force) that pass with margin.

![held-out values over thresholds](figures/TI03_heldout.png)

### Measurement
Held-out seeds 1020 to 1029, worst seed per check against the threshold: success rate 1 (min 1.0), falls 0 (0), placement error 4.48 mm (15), landing distance 35.7 mm (min 22),
press force 2.30 N (min 1), other platform contacts 0 (0), slip 0.35 mm (8), tilt 2.65 deg (4), torque fraction 0.306 (0.6), both pre-flight refusals true (`results/TI03.json`, hash
`1332318f0b0b6ed8`). Tuning seeds 0, 1, 2 (`results/TI03-tuning.json`): landing distance 37.1 mm, press force 2.47 N, placement 3.27 mm, tilt 2.66 deg, torque 0.300.

Two earlier held-out runs are kept: seeds 1000 to 1009 (`results/TI03-heldout-run1-failed.json`) failed the landing distance at 14.5 mm on seed 1000 (16.6 mm on 1006) against 22 mm, with
nine of eleven checks passing; seeds 1010 to 1019 (`results/TI03-heldout-run2-failed.json`) passed the landing distance (34.9 to 39.3 mm) and failed the press force at 0.89 N on
seed 1013 (payload 0.12 kg) against 1 N. Each change is logged in `acceptance.json`; no threshold moved.

### Acceptance
Eleven checks, thresholds in `acceptance.json` (written before the first held-out run and unchanged since): success 1.0, no falls, placement error at most 15 mm, landing distance at
least 22 mm, press force at least 1 N, no other platform contact, slip at most 8 mm, tilt at most 4 deg, torque fraction at most 0.6, and the two pre-flight refusals. All pass on seeds
1020 to 1029. The held-out seeds, the advance rule and the press depth were changed under logged entries after the first two held-out runs failed; each run used seeds that had not been
used to find the cause.

### Failure analysis
**Run 1 (seeds 1000 to 1009).** The foot landed 14.5 and 16.6 mm from the edge on seeds 1000 and 1006, against 22 mm (the foot radius, so the sphere was not fully on the platform). The start
posture was 12.4 mm behind nominal on average (standard deviation 7.3 mm, n = 10; the twelve seeds of the diagnostic gave $-12.8$ and 8.3), and the plan advanced the foot by a fixed 0.07 m.
The tuning seeds (-5.8, -0.3, +4.4 mm) happened to be the lucky end, which is why the tuning pass did not show it. With a mean of $-12$ mm and a standard deviation of 8 mm the 18 mm budget is
exceeded about one time in four ($z = (-18 + 12.4)/7.3 \approx -0.8$, 22 per cent): two of ten held-out seeds and one of ten fresh seeds fell below it.

**Run 2 (seeds 1010 to 1019).** With the world-referenced advance the landing distance was 34.9 to 39.3 mm, and the press force on seed 1013 was 0.89 N against 1 N. That seed has the lightest
payload (0.12 kg). At 14 mm of commanded depth the force had 0.9 to 2.1 N across all draws, so the margin to the 1 N threshold was thin everywhere; the 20 mm target gives 2.0 to 3.1 N
on the seeds I tried (1013, 1017, tuning seeds, 2000 to 2003) and 2.30 to 3.04 N on the held-out seeds. The threshold stays at 1 N: it is above sensor noise and the force is not what the task is about.

**What the passing run does not show.** One platform height (0.05 m) and one edge position were tested; the start error enters only through the foot's x position, so a platform that the weight shift
moves the foot sideways towards was not drawn. The press force is a commanded-depth quantity: with a stiffer controller the same 20 mm would read higher, and with a softer one lower.

**Pitfalls.**
1. A tuning pass of 3 seeds does not bound a tail. The start-error spread and the 18 mm budget left a 22 per cent tail; the three tuning seeds all fell in the good part, and two of the ten held-out seeds
   fell outside it.
2. A placement error measured against `foot0 + DX` verifies the tracker, not the task. It was 3.8 mm worst case while the foot sat 14.5 mm from the edge. Measure the quantity the task is about (distance
   to the platform) and make the plan aim at it.
3. A recorder that disables itself on a missing display lets the run finish. Check the log for the "Recorder disabled" warning before expecting a video, and for the video file's length: a run that stops early
   leaves a clip of a second or two.
4. The first held-out run is the held-out run: after it, changing the method means a logged re-freeze and a new set of seeds, and the old numbers stay on file. Seeds used to diagnose a failure are
   not used again to accept the fix.

### Next task
TI04 climbs with all four feet, so placement becomes a sequence.

---

## TI04 Climb a single step

Status: **verified**. Held-out seeds 1000 to 1009, run to completion once, thresholds as in `acceptance.json` (hash `d172dd06c3df1818`, `results/TI04.json`); tuning seeds 0 to 2 `tuning-pass`. Code `task_TI04.py`.

### Objective
Cross a step of 0.05 to 0.10 m whose edge is 0.45 to 0.53 m ahead, with no contact other than the feet, at least 5 mm of swing
clearance at the edge, and every foot at least 22 mm from the edge on landing.

### Prerequisites
5.05 (reachable workspace), 5.08, TI03.

### Theory
**Contact sequencing.** Before a swing the three remaining feet at $p_j$ with normal loads $w_j \ge 0$ must carry the weight, so the ground-projected centre of mass $c$ has to lie inside their triangle, with a margin $m$ from every edge:
$$c_{xy} = \sum_{j \ne i} \lambda_j\, p_{j,xy},\quad \lambda_j \ge \frac{m}{\ell_j},\quad \sum_j \lambda_j = 1,$$
where $\ell_j$ is the triangle's altitude at foot $j$. The trunk is moved by $\Delta c$ before every lift (`shift`), which is the module 08 balance condition applied four times in a row.

**Foothold validity.** A foot of radius $r = 22$ mm placed with an error up to $\delta = 18$ mm needs a flat disc of radius $E = r + \delta = 40$ mm. With the pair of feet stopped $D_\text{stop} = 80$ mm before the edge and placed $a = 80$ mm past it, every foot is $D_\text{stop} \ge E$ from the edge before the climb and $a \ge E$ after it.

**Reach.** A leg is two links of 0.213 m, so a foot must satisfy $\lVert p - p_\text{hip} \rVert \le 0.426$ m. At the standing posture (thigh 0.9 rad, calf $-1.8$ rad) the hip is $0.213(\cos 0.9 + \cos 0.9) = 0.265$ m above the foot. Worked example, seed 1001 ($h = 81$ mm): a foot on the step with the trunk not yet raised has a vertical hip-foot gap of $0.265 - 0.081 = 0.184$ m, so its horizontal reach is at most $\sqrt{0.426^2 - 0.184^2} = 0.384$ m. The leg therefore has about 0.38 m of forward reach on the step, against a planned stride of $D_\text{stop} + a = 0.16$ m. The binding case is the other way round, the rear leg after the transfer, when the trunk has risen with the front feet and the rear foot is still on the lower level: its hip-foot gap grows by $h$ and the leg is stretched. Stage 5 found 130 mm out of reach there (rear-right foot 1.4 to 2.0 mm short of 0.426 m) and 110 mm reachable, which is why the draw stops at 0.10 m (my inference: the limit is a reach limit, not a balance limit).

**Swing clearance.** The swing path must rise above the edge by a margin. The check `min_edge_clearance_m` is the smallest margin of the swinging foot over the edge (5 mm required); the planned path gave 37 mm.

### Implementation
`task_TI04.py` draws, per seed, a step height $h \in [0.05, 0.10]$ m and an edge position $x_\text{edge} \in [0.45, 0.53]$ m, both rounded to 1 mm, from `numpy.random.default_rng(seed)`. It calls stage 5's `run.step_trial(h, x_edge, down=False)`, which builds the scene (`lib_step.step_scene`), stands the robot on the flat facing the platform, runs the foothold crawl `lib_step.cross_edge` and returns the group `5.08`. The task adds nothing to the controller; it only decides the scene and reads the measurements. A seed is a success when the crawl ends with the trunk on top of the step and the 5.08 checks hold.

The sequence is a crawl, so one foot is in the air at a time and the three that stay down carry the weight. Each leg's move is TI03's problem, repeated four times: shift the trunk so the support triangle contains the centre of mass (module 08), unload the leg, swing it along a path that clears the edge, load it again. The order is front-left, front-right, a weight transfer forward, rear-left, rear-right.

### Execution
```bash
MUJOCO_GL=glfw DISPLAY=:0 .venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI04 --split tuning
MUJOCO_GL=glfw DISPLAY=:0 .venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI04 --split heldout
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI04_video.py
```
The held-out run takes about 35 minutes under load (3.5 min per seed on this machine on the day; 70 s per seed in the tuning run when the machine was quieter). Only the video needs a display; on this machine the X server is `:0`.

### Demonstration
![TI04 held-out seeds](figures/TI04_heldout.png)

One dot per held-out seed, value over threshold (1 = the limit; green is inside). Roll, pitch and slip sit at about 0.1 of their limits, torque near 0.6, edge clearance at 7.5 and landing distance at 3.4 times their minimum.

Video: `media/TI04_step_up.mp4`, seed 1001 (81 mm step, edge at 0.451 m), 5x speed. The front feet go up one after the other while the rear feet stay on the floor; the trunk then follows, with pitch and roll within 0.5 deg of the plan.

### Measurement
Held-out seeds 1000 to 1009 (`results/TI04.json`, verified): worst seed per check, max_roll_error_deg 0.4933, max_pitch_error_deg 0.4546, max_torque_fraction 0.5085, max_stance_slip_m 0.0009836, n_other_contacts_max 0, min_edge_clearance_m 0.03744, min_landing_edge_distance_m 0.07561, success_rate 1 (10 of 10). Tuning seeds 0, 1, 2 (`results/TI04-tuning.json`): 0.4962, 0.4560, 0.5122, 0.0009814, 0, 0.03737, 0.07560, 1.

### Acceptance
Success at least 0.9 (one failure in ten allowed; 5.08 asked 0.8 over five), roll and pitch error at most 5 deg, torque at most 0.8 of the limit, stance slip at most 10 mm, no contact other than the feet, edge clearance at least 5 mm, landing distance at least 22 mm. All eight hold on the held-out seeds.

### Failure analysis
What I observed: clearance (37.4 to 37.6 mm) and landing distance (75.6 to 75.8 mm) are nearly the same on every seed, tuning and held-out, whatever $h$ and $x_\text{edge}$ were. The planner places each pair of feet at a fixed $a = 80$ mm past the edge, and the measured landing distance is 4.4 mm less than planned (open-loop drift and the foot's centre-to-contact offset); it is the geometry of the sequence, not the luck of the draw. Torque is the only check that moves with the draw: 0.41 at 50 to 54 mm, 0.51 at 81 mm, so it grows with $h$ (my inference from ten points: about 0.003 per mm), and extrapolated to 0.10 m it would be about 0.57, under the 0.8 limit.

What would break it: reach, not balance. At 0.10 m the draw stays 10 mm under the stage 5 height that was climbed (110 mm) and 30 mm under the one that failed (130 mm), so the failure to expect at the top of the range is an IK rejection of the rear-right swing, which `run_safely` reports as `rejected: ...` and counts as a failed seed. The held-out draw did not reach above 81 mm, so that band is not tested here.

Pitfalls. (1) The scene's floor is a plane at $z = 0$ and the platform a box; the foot sphere's centre is 22 mm above the surface it touches (my reading of `foot_z + centre_offset` in `lib_step.place`), so a foot on the step has its centre at $z = h + 0.022$, not $h$. (2) A foot placed 18 mm further than planned is still on the step; one placed 40 mm short is on the edge and slips. (3) Stage 5's `down=False` is deliberate: the descent is TI05, with its own thresholds. (4) The video needs the real display; with `DISPLAY` pointing at a socket that does not exist the recorder is disabled silently and the script finishes without a file.

### Next task
TI05 goes down the same step.

---

## TI05 Descend a single step

Status: **verified**. Held-out seeds 1000 to 1009, run to completion once, thresholds as in `acceptance.json` (hash `aa8966e5aed4464c`, `results/TI05.json`); tuning seeds 0 to 2 `tuning-pass`. Code `task_TI05.py`.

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
`task_TI05.py` draws the step of each seed (height 50 to 100 mm, edge 0.45 to 0.53 m) and calls `run.step_trial(h, x_e, down=True)` of stage 5: the robot spawns on the flat facing the platform, `lib_step.cross_edge` climbs it (the TI04 climb), and the same function, with `lib_step.DESCENT = dict(sgn=-1, d_stop=0.05, a=0.06, lean=1.0)`, walks it backward down the same edge. The verdict is the `5.09` group: `descent_success` = the descent finished, all four feet end on the floor before the edge (centre 9.2 mm +- 5 mm above it, the whole sphere before $x_e$) and no trunk, hip, thigh or calf geom touched the terrain in any 2 ms sample. Nothing is re-implemented: the foothold search, the crawl (`GAIT`: shift 1.2 s, unload 0.2 s, swing 0.6 s, load 0.2 s, stability margin 40 mm, swing clearance 40 mm), the module 07 stance controller and the module 08 balance come from stage 5.

Two derivations explain the two choices that matter on the way down.

*Direction.* A calf of the Go2 leans back at $\alpha = 38.97^\circ$ from the vertical (the knee is behind the foot), so a foot placed a distance $a$ beyond the edge of a step of height $\Delta$ has its shin line passing the edge at a height

$$z_\text{shin}(a) = z_c + a\tan\alpha - \rho,$$

where $z_c = 9.2$ mm is the foot-sphere centre height on the floor and $\rho = 22$ mm is the calf radius (12 mm) plus a 10 mm margin. The calf clears the corner when $z_\text{shin}(a) > \Delta$, i.e.

$$a > a_\text{calf}(\Delta) = \frac{\Delta - z_c + \rho}{\tan\alpha}.$$

Worked example with this robot's numbers, using the highest held-out step (seed 1001, $\Delta = 81$ mm): $a_\text{calf} = (81 - 9.2 + 22)/\tan 38.97^\circ = 93.8/0.8089 = 116$ mm. The descent step puts the foot only $a = 60$ mm past the edge (`DESCENT`: longer would cost reach with the trunk lowered), so walking forward off this step the shin would land on the corner. Walking backward the rear feet go down first, the shin points away from the edge, and the inequality does not apply to them. For the range of the task: 78 mm at 50 mm, 116 mm at 81 mm, 139 mm at 100 mm.

*Weight transfer.* With three feet down the vertical loads are fixed by statics. For feet at $\mathbf p_i$ and the CoM ground point $\mathbf c$ inside their triangle, the load fractions are the barycentric coordinates of $\mathbf c$,

$$F_{n,i} = m g\,\lambda_i,\qquad \sum_i \lambda_i = 1,\quad \sum_i \lambda_i \mathbf p_i = \mathbf c,$$

so the foot about to lift carries $\lambda \to 0$ only when $\mathbf c$ crosses the edge of the other three feet's triangle, and the crawl moves $\mathbf c$ 40 mm inside it first (`margin`). The total weight of this robot is $m g = 15.2 \times 9.81 = 149$ N. A trunk shift of $\Delta x$ in time $T$ needs a horizontal ground force $m a$ with peak $a \approx 5.77\,\Delta x / T^2$ for a quintic; the stance feet must supply it without sliding, $|F_t| \le \mu F_n$ with $\mu = 0.8$. With $\Delta x = 50$ mm that is $0.20$ m/s$^2$ for $T = 1.2$ s and $0.80$ m/s$^2$ for $T = 0.6$ s (my inference: it explains why the slower shift is the lever, since the demand falls four-fold while $F_n$ of the feet being unloaded is unchanged). Lowering to the foothold first and shifting only after all feet touch is what "controlled weight transfer" means in the code: a foot is loaded only after it has touched down, never during its swing.

### Execution
```bash
export MUJOCO_GL=glfw DISPLAY=:0     # video only
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI05 --split tuning
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI05 --split heldout
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI05_video.py
```
Each seed climbs first, so a seed takes about 150 s of wall time alone (tuning, 3 seeds: 471 s) and about 270 s at a machine load average of about 45 (held-out, 10 seeds: 2689 s).

### Demonstration
Figure `figures/TI05_heldout.png`: one dot per held-out seed for every check, value divided by its threshold (1 is the threshold, green is inside). The dots of one check sit within a few percent of each other, which is what a deterministic crawl on a 1 mm-resolution step gives.
Video `media/TI05_step_down.mp4` (H.264, 960 x 540, 15.2 s, 1.35 MB): seed 1001 (81 mm step, edge 0.451 m, the tallest of the ten) climbed and then descended backward, at 8 times real speed. In the frame at 12 s of my render the rear pair is on the floor behind the edge, the front pair still on the platform. Watch the order: the rear feet land behind the edge first, the trunk then shifts rearward over the lowered feet, and only then do the front feet lift and come down.

### Measurement
Held-out seeds 1000 to 1009 (`results/TI05.json`, verified): success 10/10; worst seed per check: roll error 0.5721 deg, pitch error 0.3646 deg, torque fraction 0.4776 (of the actuator limit), stance slip 1.198 mm, other contacts 0, swing clearance to the edge 20.21 mm, landing distance from the edge 45.96 mm. Tuning seeds 0, 1, 2: 3/3 with 0.5715 deg, 0.3650 deg, 0.4813, 1.212 mm, 0, 20.17 mm, 45.96 mm. In my runs the torque fraction grows with the step height (0.396 at 50 to 59 mm, 0.478 at 81 mm) while slip, attitude and clearance do not move with it.

### Acceptance
`success_rate` at least 0.9 and, over all seeds, roll and pitch error at most 5 deg, torque fraction at most 0.8, stance slip at most 10 mm, no contact other than the feet, swing clearance at least 5 mm, landing at least 22 mm (one foot radius) from the edge. All eight pass on the held-out seeds: **verified**. The margins are 8.7x (roll), 13.7x (pitch), 1.7x (torque), 8.3x (slip), 4.0x (clearance), 2.1x (landing).

### Failure analysis
No failure on the held-out seeds, so the analysis is of what would fail and what I measured about it (stage 5, 5.09 and its ablations, not rerun here):
- Slip is the check closest to breaking in the descent, not clearance: with the shift at 0.6 s every descent slid 17.0 to 18.8 mm (above the 10 mm budget) at every height, because a stance foot's normal force fell to 2.0 N with $|F_t|/F_n = 0.798$, right at the friction limit $\mu = 0.8$. The 1.2 s shift gives 1.1 to 1.2 mm.
- Walking forward off a 50 mm step the FL calf hit the edge (the direction derivation above).
- The swing clearance is lowest on the way down (20 to 21 mm against 37.5 mm up) because the trailing foot starts 50 mm from the edge and comes down diagonally; the 5 mm threshold leaves 4x.
- A pitfall for anyone extending the task: held-out heights stopped at 81 mm. A failure at 100 mm would be reach (stage 5 verified 110 mm), not balance.

### Next task
TI06 puts the obstacle in the middle of the path instead of at the end of it.

---

## TI06 Cross a small obstacle

Status: **verified**. Held-out seeds 1000 to 1009, run to completion once, thresholds as in `acceptance.json` (hash `a31851e0a7c1fc08`, `results/TI06.json`); tuning seeds 0 to 2 `tuning-pass`. Code `task_TI06.py`.

### Objective
Step over a bar 0.03 to 0.06 m high and 50 mm deep at $x = 0.45$ m without touching it with anything but a foot. The held-out draws were 30 to 48 mm and the crawl crossed all of them; in my probe it failed at 55 mm and above (Failure analysis).

### Prerequisites
5.10, TI04.

### Theory
**Picture.** A dog stepping over a log lifts the paw, but what catches it is the lower leg, because the knee bends the same way as the Go2's: the calf trails behind the paw, rising to the rear. A foot that lands too close behind the bar drags the calf across the bar's top corner, however high the foot went.

**Derivation of the landing distance.** Put the origin under the landed foot centre, $x$ forward, $z$ up. The foot centre sits at height $z_c$ above the floor (9.2 mm for a standing foot: the 22 mm sphere sinks 12.8 mm into the soft contact). The foot-to-knee line leaves the foot towards the rear and upward at $\alpha$, the angle the standing posture has (module 04 FK of `Q_STAND`, 38.97 deg). Points on it are
$$x(s) = -s\cos\alpha, \qquad z(s) = z_c + s\sin\alpha, \qquad 0 \le s \le 0.213\ \text{m}.$$
The bar's top far corner is at $(-a, \Delta)$, $a$ behind the foot, $\Delta$ above the floor. The line passes over the corner at $s = a/\cos\alpha$, at height $z_c + a\tan\alpha$. The calf must stay $\rho$ above the corner (the code, `StepTerrain.valid`, uses a vertical gap, `CALF_R` = 22 mm):
$$z_c + a\tan\alpha - \Delta > \rho \quad\Longleftrightarrow\quad a > a_\text{calf}(\Delta) = \frac{\Delta - z_c + \rho}{\tan\alpha}.$$
Units: mm over a dimensionless slope gives mm. A vertical gap of 22 mm is a perpendicular distance of $22\cos\alpha = 17.1$ mm from the line (my arithmetic), 5 mm outside the 12 mm calf cylinder (go2.xml, 11 to 12 mm).

**Step length.** The leg must start at least $E = 40$ mm before the near face and the bar is $w = 50$ mm deep, so the shortest step that clears is
$$L_\text{min}(\Delta) = E + w + a_\text{calf}(\Delta),$$
to be compared with the planner's longest step $L_\text{far} = 240$ mm.

**Worked example, the highest held-out bar (seed 1001, 48 mm).**
$$a_\text{calf} = \frac{48 - 9.2 + 22}{0.809} = 75.2\ \text{mm}, \qquad L_\text{min} = 40 + 50 + 75.2 = 165\ \text{mm} < 240\ \text{mm}.$$
The two ends of the drawn range give $a_\text{calf}(30) = 53$ mm and $a_\text{calf}(60) = 90$ mm, so $L_\text{min}$ runs from 143 to 180 mm. On paper every drawn bar fits with 60 mm to spare. The probe says otherwise above 50 mm, and that is the main lesson of this task: a rule evaluated in the standing posture is a necessary condition, not a guarantee.

**Swing clearance as measured.** The check `min_edge_clearance_m` is the distance from the foot sphere surface to the bar's vertical faces, minimised over every 2 ms sample of every swing within 0.10 m of a face (`lib_step.swing_clearance`, point to vertical segment minus the 22 mm radius). The swing top is $h + 22 + 40$ mm (the 40 mm is `GAIT['clearance']`), but the minimum does not occur at the top. It occurs near the start of the rise of a rear foot, which stands 37 mm from the near face, 15 mm sphere-to-face. I replayed the commanded swing path in numpy (the formula in `lib.swing_path`): 15.0 mm at the start of the swing for a 48 or 50 mm bar. The measured minima are 5.8 to 9.0 mm, so the real foot gets 6 to 9 mm closer to the face than the command. I did not isolate whether that is tracking lag of the first 35 % of the rise or the foot's soft contact; the number to watch is a 6 mm margin against a 5 mm limit.

### Implementation
`task_TI06.py` draws one bar height per seed, $h = \mathrm{round}(U(0.03, 0.06), 3)$ m from `np.random.default_rng(seed)`, and calls stage 5's `run.course_trial('obstacle', h)`. That function builds the scene (a 50 mm deep bar, $x = 0.45$ to $0.50$ m, across the 1.2 m wide floor), spawns the Go2, and runs `lib_step.crawl_to` (module 09's crawl: shift the trunk to a margin of 40 mm inside the support triangle, unload one foot, swing it, load it) until the rear feet stand 0.10 m past the bar, then `level`. Each foot's target comes from `lib_step.foothold`, which tests the target with `StepTerrain.valid`: at least $E = 40$ mm from an edge, and the shin corridor free of terrain. The task file only aggregates: worst case over seeds for the checks that are maxima, minimum for the two that are minima, and the success rate.

The seed draws the bar and nothing else. `course_trial` does not call `perturbed_start`, so friction, payload and joint offsets are the nominal ones. Seeds 1005, 1007 and 1009 all drew 32 mm and give identical numbers to five digits (roll 0.74932 deg, torque 0.36623). The ten held-out seeds are therefore eight distinct runs. I only saw this when I lined the result rows up; I would not claim ten independent trials for this task.

### Execution
```bash
export MUJOCO_GL=glfw DISPLAY=:1
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI06 --split tuning     # 3 seeds, 188 s on a quiet machine
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI06 --split heldout    # 10 seeds, 2070 s with the load average at 15
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI06_video.py   # video and foot figure
.venv-modules/bin/python tasks/s15_terrain-interaction/TI06_probe.py                  # 55 to 70 mm, outside the acceptance
```
One trial is a minute of simulated crawl (5.10: 63.6 s for 0.79 m) and about one to five minutes of wall time depending on the machine load.

### Demonstration
Held-out per-seed figure: `figures/TI06_heldout.png`. Each column is a check, each dot a seed, value over threshold, so 1 is the limit; green is inside. The two clearance columns are minima, so passing is above 1. The clearance column shows two clusters (about 1.25 to 1.3 at bars of 35 to 41 mm, about 1.7 to 1.8 at 30 to 32 and 46 to 48 mm): I think the 5 mm foothold grid, not the bar height, decides where the rear foot starts relative to the face (my inference).

Feet over the bar: `figures/TI06_feet.png` (seed 1001, 48 mm, 67 KB): the four foot-centre heights against $x$ with the bar drawn in. Every swing on the flat peaks at about 0.062 m (22 mm radius plus the 40 mm clearance), and the swings across the bar peak at 0.110 m ($48 + 22 + 40$ mm). The legs step in pairs of positions: RL and RR land at the same $x$ each time (0.411, then 0.576 m, which is 76 mm past the far face), FL and FR likewise (0.410, then 0.572 m, 72 mm past it; `results/TI06_trace.json`), one foot at a time. The FL foot landed 3 mm inside the $a_\text{calf}$ = 75.2 mm of the worked example and the calf did not touch: the 22 mm gap in the rule is a margin, not the contact boundary.

Video: `media/TI06_obstacle.mp4` (seed 1001, 48 mm, 5x speed, side view, H.264 960x540, 12.7 s, 1.04 MB). In the frame at 8 s I see the front feet already beyond the bar and the rear feet still in front of it, with the trunk level.

### Measurement
See the table above. The summary: ten of ten completed, roll 0.78 deg and pitch 0.35 deg at worst against 5 deg, torque 0.41 of the limit, slip 0.51 mm, no contact other than the feet, edge clearance 6.2 mm (the smallest margin, 1.2 mm over its limit) and landing 36.9 mm from a face.

### Acceptance
Success rate 1.0, roll and pitch error at most 5 deg, torque fraction at most 0.8, stance slip at most 10 mm, zero non-foot contacts, edge clearance at least 5 mm, landing at least 22 mm from a face. The thresholds were frozen in `acceptance.json` before the first held-out run and are unchanged. Result: **verified**.

### Failure analysis
Nothing failed inside the drawn seeds, but three things the held-out numbers do not show.

1. The draw never reached 50 mm. Above 50 mm the crawl fails: at 55 mm RL_calf touched the bar (in the same run the front feet crossed cleanly, landing 82 and 83 mm past the far face against an $a_\text{calf}$ of 84 mm); 60, 65 and 70 mm failed on FL_calf. Stage 5's own table already had 80 mm falling on the FL calf, with the diagnosis that the foothold test samples the calf in the standing posture (calf angle 38.97 deg) while a foot reaching 0.2 m ahead has the knee at 20 deg. The probe moves the limit from "between 60 and 80 mm" (the inference of stage 5's table) to "between 50 and 55 mm".
2. A lever I tried: raising the shin margin by 10 mm (`CALF_R` from 22 to 32 mm) and by 20 mm made all four runs (55 and 60 mm, each with both margins) end with an empty motion log, so `course_trial` itself raised an IndexError before any step was recorded; I read this as the planner finding no valid foothold for the first leg (my inference, I did not print the exception from `crawl_to`). So the margin cannot simply be raised in the planner, because the first step from rest already has no valid point. A real fix is a calf check by FK along the planned swing, which belongs to stage 5's `lib_step`, not to this task.
3. Clearance is non-monotonic in height (5.8 mm at 49 mm, 8.5 mm at 45 mm, 6.2 mm at 41 mm, 9.0 mm at 30 mm), since the planner's 5 mm foothold grid moves the rear foot's start. A different draw could land at 5.0 mm; `lib_step.swing_clearance` itself records that a 5.000 mm grid value passed one run and failed another.

#### Pitfalls
- Seeds do not add randomness here: equal bar heights give identical runs. Count distinct runs, not seeds.
- A geometric rule checked in one posture (standing) fails when the robot is in another (reaching). Evaluate it in the configuration the robot will be in.
- A margin that can only be tightened until the planner refuses is a sign the check is in the wrong place.
- The swing top is not where the clearance is smallest; look at the start of the rise of the foot nearest the face.
- Do not read "edge clearance" as height over the bar. The foot passes 40 mm above the bar's top and is 6 mm from its face at the same time.

### Next task
TI07 replaces the bar by a hole.

---

## TI07 Cross a narrow gap

Status: **verified**. Held-out seeds 1000 to 1009, run to completion once, thresholds as in `acceptance.json` (hash `7659035a5adc553c`, `results/TI07.json`); tuning seeds 0 to 2 `tuning-pass`. Code `task_TI07.py`.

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

A foothold is valid only if the disc of radius $E$ around it is flat and out of the hole. With the hole occupying
$[x_g, x_g + g]$ the valid centres are $x \le x_g - E$ on the near side and $x \ge x_g + g + E$ on the far side. A leg whose
foot stands at the nearest valid point $x_0 = x_g - E$ must therefore reach
$$\Delta x \;\ge\; (x_g + g + E) - (x_g - E) = g + 2E,$$
and the planner never asks for more than $L_\text{far} = 0.24$ m (the inverse kinematics of module 04 rejects it beyond that), so
$$g_\text{max} = L_\text{far} - 2E = 0.24 - 2(0.040) = 0.160\ \text{m}.$$
This is a reachability condition, not a stability one: the step either exists or `foothold` raises `Rejected('no_foothold')`, and
nothing is attempted over the hole. The slack that remains for a given width is $s = L_\text{far} - (g + 2E)$.

Worked example with this robot's numbers. Gap edge at $x_g = 0.450$ m, widest held-out draw $g = 0.109$ m (seed 1001). Valid near
side $x \le 0.410$ m, valid far side $x \ge 0.450 + 0.109 + 0.040 = 0.599$ m, so the shortest step is $0.109 + 0.080 = 0.189$ m
and the slack is $0.240 - 0.189 = 51$ mm. The planner puts the first foot at a 5 mm grid point of the far side; the measured
landing distance from the nearest edge was 39.4 mm for that seed, which is the 40 mm band less 0.6 mm of placement error. At
$g = 0.140$ m the step is 0.220 m and the slack 20 mm; at 0.155 m the slack is 5 mm; at 0.160 m it is 0.

The stance stretches with the step, so the joints load more as $g$ grows. Over the stage 5 and probe runs the worst torque
fraction is 0.37, 0.40, 0.48 and 0.51 at 60, 100, 140 and 155 mm. Nothing like the 0.8 limit is approached because the
trunk is supported by three feet while one leg reaches (my inference).

### Implementation
`task_TI07.py` draws one gap width $g \in [0.06, 0.14]$ m per seed, `np.random.default_rng(seed).uniform(0.06, 0.14)`, rounded to
1 mm, and calls stage 5's `run.course_trial('gap', g)`. That builds `lib_step.gap_scene(g)`: two boxes with their tops at $z = 0$,
the first ending at $x = 0.45$ m, the second starting at $0.45 + g$, and the floor 1 m below. The Go2 stands up (4 s, not
recorded), then `lib_step.crawl_to` walks the crawl until the rear feet are 0.10 m past the far edge, and `level` re-centres the
trunk. Every step goes through `lib_step.foothold`, which only accepts a foot centre whose disc of radius $E = 40$ mm is flat to
2 mm and contains no point of the hole (`StepTerrain.valid`; the hole is below `Z_GAP` = −0.2 m). The task file adds nothing to
that planner: the work of TI07 is to show that the stage 5 rule holds for gaps it was not run at. The verdict is the
`course_trial` test: no exception, all four feet standing on the far level, and no contact except the four feet.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI07 --split tuning
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI07 --split heldout
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI07_video.py   # MUJOCO_GL=glfw, DISPLAY set
.venv-modules/bin/python tasks/s15_terrain-interaction/TI07_probe.py                              # 140, 155, 160, 180 mm
```

### Demonstration
Figure `figures/TI07_heldout.png` (per seed, value over threshold, 1 is the limit; torque near 0.5, the two clearances near
1.7 to 2.3, everything else under 0.15) and `figures/TI07_tuning.png`. Video `media/TI07_gap.mp4` (H.264, 960 x 540, 12.7 s,
0.8 MB): held-out seed 1001, the 109 mm gap, side view, 5x speed. The front feet step over the hole one at a time, the rear feet
follow, and the trunk levels on the far side.

### Measurement
Held-out seeds 1000 to 1009, widths 60 to 109 mm: worst seed per check, success rate 1.0, roll error 0.710 deg, pitch error
0.362 deg, torque fraction 0.403, stance slip 0.396 mm, other contacts 0, swing clearance from the edge 8.74 mm, landing
distance from an edge 36.8 mm. Tuning seeds 0, 1, 2 (81, 101, 111 mm) gave 0.676 deg, 0.362 deg, 0.411, 0.383 mm, 0, 10.77 mm
and 39.3 mm. The swing clearance is the distance from the foot sphere surface to the gap wall during the swing
(`lib_step.swing_clearance`); it does not scale with $g$: 8.7 to 11.5 mm in every run (my inference: the foot clears the near edge
on the way up and the far edge on the way down, and the swing path starts descending at 65 % of the swing time while the
horizontal motion runs on to 80 %, stage 5 5.11).

### Acceptance
Success rate 1.0; roll and pitch error at most 5 deg; torque fraction at most 0.8; stance slip at most 10 mm; no contact except
the feet; edge clearance at least 5 mm; landing at least 22 mm from an edge. All eight pass on the held-out seeds:
**verified**.

### Failure analysis
Nothing failed inside the rule. What the held-out seeds did not test is the top of the range: their widest gap is 109 mm and
the draw goes to 140 mm; the 140 mm (and 155 mm) trials were run once as a probe, outside acceptance, and completed with 20 mm
and 5 mm of slack. The same probe refused 160 mm, exactly the rule's limit, with `no_foothold` and the robot still standing on
the near side, which is the safe failure: the planner never moved a foot toward a hole it could not clear. (my inference) The
limit lands at 155 to 160 mm rather than at a clean 160 because the stance foot is already at 0.411 m, not 0.410 m, and
candidate footholds are on a 5 mm grid, so a 160 mm gap needs a 0.240 m step to a grid point that does not exist inside the
0.651 m reach. The smallest margin of the acceptance set is the swing clearance, 8.7 mm against 5 mm; it does not shrink with
the width but with the swing path shape, and it is the first margin to go if the gap edge is estimated with error.
Pitfalls: (1) widening the foothold band $E$ would widen the validity region at the cost of $g_\text{max}$, one for one at $2E$;
(2) `Z_GAP` must stay at −0.2 m, because a hole treated as low ground would be a valid flat foothold if it had a floor within
2 mm; (3) the width is on the drawn grid of 1 mm, the planner grid is 5 mm, so two widths 1 mm apart can sit on either side of
a refusal near the limit.

### Next task
TI08 asks for a sequence of such crossings with the footholds chosen on purpose.

---

## TI08 Walk across stepping stones

Status: **verified**. Held-out seeds 1000 to 1009, run to completion once, thresholds as in `acceptance.json` (hash `cf343ef653e26ca9`, `results/TI08.json`); tuning seeds 0 to 2 `tuning-pass`. Code `task_TI08.py`.

### Objective
Cross a pit on two columns of five 0.14 m square stones, each moved by a seed-drawn offset, with every foot fully on a stone.

### Prerequisites
5.05 and 5.12 (foothold search), TI07.

### Theory
**Foothold zone.** A stone top is $w = 0.14$ m wide and the disc has radius $E = 0.04$ m. The disc is entirely on the stone when the centre lies
within
$$\frac{w}{2} - E = 0.07 - 0.04 = 0.03\ \text{m}$$
of the stone centre in each axis. The foot sphere has radius $R = 0.022$ m, so a foot centre inside the zone leaves $E - R = 18$ mm for placement
error before the sphere touches an edge. That is where the 40 mm in `lib_step.EDGE` comes from (its comment: 22 mm foot radius plus 18 mm).

**Reach.** Let two consecutive stones in one column have centres $c_0$ and $c_1$, and let the foot stand at $x_0 = c_0 + \delta$ with
$|\delta| \le 0.03$ m. Walking forward, the nearest valid point beyond a target in the gap is the start of the next zone, $c_1 - 0.03$. The longest
step the planner can be forced into is therefore
$$\Delta x_\text{max} = (c_1 - 0.03) - (c_0 - 0.03) = c_1 - c_0 \le 0.20 + 2 \times 0.015 = 0.23\ \text{m},$$
where 0.20 m is the nominal pitch and each centre moves by at most 15 mm. Against $L_\text{far} = 0.24$ m that is 10 mm of slack, and the IK
refuses a step the leg cannot reach. The y-direction has more room: the foot stays on the hip line $y = \pm 0.142$ m and the stone centre moves by
at most 10 mm, so 20 mm of the 30 mm zone is left for the lateral error.

**Worked example (held-out seed 1004, left column).** Stone 0 is centred at $x = 0.385$ m, stone 2 at $x = 0.604$ m, so the pitch is 0.219 m.
Their zones are $[0.355, 0.415]$ and $[0.574, 0.634]$ m. A foot on stone 0's centre has a target $x_t = 0.385 + 0.12 = 0.505$ m, which is in the
gap (0.455 to 0.534 m). The farthest valid point at or before the target is 0.415 m, 90 mm short, more than `SHORT`, so the planner searches beyond
the target and returns 0.574 m: a step of $0.574 - 0.385 = 0.189$ m, 51 mm under $L_\text{far}$. The nominal 0.12 m stride of stage 5 becomes a
0.19 m step whenever the target falls in a gap (this example; I did not count how many steps per run do).

**Margin.** The measured landing margin is the distance from the foot centre to the nearest stone edge. A planned point is at least $E = 40$ mm
from the edge, and the placement error subtracts from it:
$$m \ge E - e_\text{place} = 0.040 - 0.0065 = 0.0335\ \text{m}.$$
The held-out minimum is 35.6 mm, the placement error maximum 6.5 mm: 40 mm minus the error gives 33.5 mm and the measurement is 2 mm better, because
the error is not always directed at the nearest edge.

### Implementation
`task_TI08.py` builds its own scene and reuses the stage 5 crawl. `layout(seed)` returns the supporting tops as boxes
`(x0, x1, y0, y1)`: the start platform (front edge at $x = 0.24$ m), two columns of five 0.14 m square stones, and the end platform (near edge at
$x = 1.36$ m). The stone centres are at $x = 0.40, 0.60, \dots, 1.20$ m and $y = \pm 0.142$ m (the hip-line $y$ of the feet, 0.0465 + 0.0955 m),
each moved by a uniform draw of at most 15 mm in $x$ and 10 mm in $y$. `stones_scene` writes the boxes into `scenes/TI08_stones_s<seed>.xml` over a
floor at $z = -1$ m. `trial` spawns, runs `lib_step.prepare`, then `lib_step.crawl_to` with the end-platform caps, then `lib_step.level`, and
reads each foot's position at the end of its load phase (`lib_step.step_records`) to compute the distance from the foot centre to the nearest
edge of the top it stands on.

The planner is the stage 5 `lib_step.foothold`. For a leg at $x_0$ whose target is $x_t$ (the stance centre plus the standing offset plus
$L = 0.12$ m) it takes the farthest valid point in $[x_0 + 5\ \text{mm},\, x_t]$. If that point is more than `SHORT` = 40 mm short of $x_t$ it
takes the nearest valid point beyond $x_t$, up to $x_0 + L_\text{far}$ with $L_\text{far} = 0.24$ m. A point is valid when the terrain under it and
under 16 points on a circle of radius $E = 0.040$ m is flat to 2 mm and above $-0.2$ m, and when the calf corridor behind the foot is clear.
Nothing in the planner knows about stones; the stones are "explicit footholds" only because a disc of radius $E$ fits on a stone top solely
around its centre.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI08 --split tuning
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI08 --split heldout     # once; writes the lock entry
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI08_video.py 1004   # video and foot-track figure
```
with `MUJOCO_GL=glfw` and `DISPLAY` set to a live display. On this machine `ls /tmp/.X11-unix` listed X0, X1024 and X1025 (no X1), and `:0`
rendered. The held-out run takes about 37 minutes; the single-seed video run about 10 minutes.

### Demonstration
Video `media/TI08_stones.mp4` (H.264, 16.5 s, 1.1 MB, 6x): held-out seed 1004, the seed with the smallest margin (35.6 mm), crossing both
columns from the start platform to the end platform, side-on camera. Still `media/TI08_stones.png`. Figure `figures/TI08_feet.png`: top view of the
four foot tracks over that seed's stones, with each stone's 30 mm foothold zone dotted. Figure `figures/TI08_heldout.png`: the ten seeds'
values divided by their thresholds. I opened the video's frame at 8 s and the three images before writing this.

### Measurement
Held-out seeds 1000 to 1009 (`results/TI08.json`, status verified, 946 s wall, hash `cf343ef653e26ca9`), worst seed per check: success_rate 1,
stone_margin_min_m 0.03564, min_foot_z_m 0.007322, max_placement_error_m 0.006539, max_roll_error_deg 0.9404, max_pitch_error_deg 0.7568,
max_torque_fraction 0.5965, max_stance_slip_m 0.002628, n_other_contacts_max 0. Tuning seeds 0, 1, 2 (`results/TI08-tuning.json`, 309 s):
margin 0.03728, placement 0.006642, roll 0.763, pitch 0.7551, torque 0.5552, slip 0.0007709, no other contact, success 1.
`min_foot_z_m` is the lowest logged foot point over the whole run; it stays above the stone top (positive), so no foot ever dipped toward the pit.

### Acceptance
Success rate 1.0, stone margin at least 30 mm (the planner guarantees 33.5 mm; the first held-out run used 22 mm, the foot radius, and the threshold was then raised under a logged change), no foot more than 20 mm below the top, placement error at
most 20 mm, roll and pitch at most 5 deg, torque at most 0.8, slip at most 10 mm, no other contact. All nine pass on the held-out seeds
with the thresholds in `acceptance.json`. The margin threshold was raised from 22 to 30 mm after the first held-out run and the same ten seeds were run again with nothing else changed; the worst margin was 35.64 mm both times.

### Failure analysis
No held-out failure. What would fail it, from the numbers: (a) a layout with $c_1 - c_0 > 0.24$ m, which needs a jitter above 20 mm in $x$
(the held-out maximum is 0.2245 m; the rule allows 0.23 m); (b) a placement error above 18 mm, which puts the foot sphere on an edge, since
the 40 mm planning radius minus the 22 mm sphere radius is the whole budget (measured 6.5 mm, a third of it); (c) a stone narrower than
$2E = 80$ mm, where no valid foothold exists at all and `foothold` raises `no_foothold`. The tightest measured check relative to its threshold is
the torque fraction (0.5965 of 0.8, 75 %), then the margin (35.6 mm against 30 mm); slip, roll and pitch use at most 26 %, 19 % and 15 %.
The shared hip-line $y$ means the lateral zone is never the binding constraint; the forward step is.

#### Pitfalls
- The stone "margin" in the result is the foot-centre distance to the edge, not the sphere clearance: subtract 22 mm for that. 35.6 mm means the
  sphere edge was 13.6 mm inside the stone edge.
- The planner shortens a step by at most `SHORT` = 40 mm and otherwise crosses: a target that falls in a 0.06 m gap is crossed, so the step is
  about the stone pitch (0.18 to 0.22 m here), not the 0.12 m of the open-floor crawl. Watch the step length, not the commanded stride.
- A sanity check before a run: print `max(c1 - c0)` of the layout. If it is above 0.23 m the task cannot be crossed by this planner whatever the
  controller does.
- `figures/TI08_heldout.png` leaves out `min_foot_z_m`: its threshold (-0.02) is negative, so value over threshold would change sign for a value above the threshold. Read it in the table.

### Next task
TI09 removes the regular layout.

---

## TI09 Traverse uneven ground

Status: **verified**. Held-out seeds 1000 to 1009, run to completion once, thresholds as in `acceptance.json` (hash `bfc2d1c7ab8f2d89`, `results/TI09.json`); tuning seeds 0 to 2 `tuning-pass`. Code `task_TI09.py`.

### Objective
Cross a patch of 0.1 m boxes whose heights are uniform in $[0.2h, h]$ for $h = 20$ and 40 mm, geometry known.

### Prerequisites
5.12, TI08.

### Theory
Intuition: the foot is a ball 44 mm across and the boxes are 100 mm wide. If the ball lands on a box top, the leg length you commanded is the leg length you get. If it lands on an edge, it rolls off toward the lower box, the leg ends up shorter than planned, and the trunk tilts. The foot should be put where the ground under it is one height.

Existence of a flat footprint. A disc of radius $\rho$ lies inside one square cell of side $c$ exactly when its centre is at least $\rho$ from every cell edge. Along $x$ this is

$$
\big((x - x_0) \bmod c\big) \in [\rho,\; c - \rho].
$$

The centres that straddle an edge form bands of width $2\rho$ around each cell boundary, so the share of centres that are already flat is $\big(1 - 2\rho/c\big)^2$. With $\rho = 28$ mm and $c = 100$ mm that is $0.44^2 = 19\%$. A search window of width $W$ along an axis always contains a flat coordinate if $W \ge 2\rho$, because the only invalid stretch has length $2\rho$. Here $W_x = 100$ mm and $W_y = 80$ mm are both above 56 mm, so a flat candidate exists for every nominal target on this map. The farthest a flat candidate can be is a cell corner, a distance $\rho\sqrt{2} = 39.6$ mm. In the seed-1007 run the largest shift was 29.2 mm. The same condition gives the limit of the method: if $c < 2\rho = 56$ mm no cell holds a foot, and the function falls back to the flattest candidate. I derived this limit and did not run a map with smaller cells.

Why a straddling foot tilts the trunk. Suppose the foot centre is a horizontal distance $d < r$ from the edge of the higher box (top height $H_{hi}$). The sphere rests on the edge with its centre at $H_{hi} + \sqrt{r^2 - d^2}$, below the $H_{hi} + r$ that a flat landing would give, and any horizontal force pushes it toward the lower box. The foot can drop by up to $H_{hi} - H_{lo} \le 0.8 h$ before it finds a flat top. If one side of the trunk loses that height across the left-right foot spacing $s$, the roll is

$$
\phi \approx \arctan\frac{\Delta z}{s}, \qquad s = 2(0.0465 + 0.0955) = 0.284\ \text{m}.
$$

Here 0.0465 m is the hip y offset and 0.0955 m the hip-to-foot y offset of the Go2 model; the logged lane at the start of the crawl is $\pm 0.142$ to $\pm 0.146$ m. For $\Delta z = 40$ mm, $\arctan(0.040/0.284) = 8.0^\circ$ (the acceptance basis uses 0.28 m and gets 8.1 deg). A drop of 32 mm, the largest the box heights allow, gives 6.4 deg, and 60 mm gives 12 deg, which is why 60 mm is not an acceptance height.

Reference attitude. `body_target` fits a least-squares plane $z = a + bx + cy$ through the four foot targets, sets the trunk height $H_0$ above the plane, sets the pitch reference to $-\arctan b$ and the roll reference to level. For feet at $(\pm a_x, \pm a_y)$ the slope along $x$ is

$$
b = \frac{\sum x_i z_i}{\sum x_i^2} = \frac{(z_{FL} + z_{FR}) - (z_{RL} + z_{RR})}{4 a_x},
$$

so with $a_x = 0.19$ m a front-rear mean height difference of 32 mm gives $b = 0.084$, a pitch reference of 4.8 deg. The checks measure the error against that reference, so the pitch figure is tracking error of the trunk and not the tilt of the terrain. The roll reference is level, so the roll error is the actual roll of the trunk.

Completion. A trial completes when the crawl ends with outcome `done` and the base covers at least 90 % of the reference distance (`PROGRESS_MIN` in `run.py`). Ten trials give a rate in steps of 0.1, so the 0.8 threshold at 40 mm allows two failures and 1.0 at 20 mm allows none.

#### Worked example (this robot, seed 1007, h = 40 mm)
The patch for seed 1007 has heights from 9.4 to 39.9 mm (`results/TI09_trace.json`, `heights`). The front-left foot stands at $(0.319, 0.142)$ m before the patch, so the nominal next foothold is $(0.439, 0.142)$ m. Box edges are at $x = 0.45$ m and $y = 0.15$ m, so the nominal point is 11 mm from one and 8 mm from the other; a footprint of $\rho = 28$ mm would span $0.411$ to $0.467$ m in $x$ and $0.114$ to $0.170$ m in $y$, across both edges, over four boxes of different heights. The flat zone of the cell is $x \in [0.378, 0.422]$, $y \in [0.078, 0.122]$ m, and the nearest point of it is $(0.422, 0.122)$ m, a shift of $\sqrt{17^2 + 20^2} = 26$ mm. The logged landing is $(0.428, 0.118)$ m, a step of 0.109 m in $x$ against $L = 0.12$ m and 24 mm in $y$; the 6 mm in $x$ beyond the plan is the difference between the planned and the logged foot position, which I did not trace further.

Over the whole run I instrumented `flat_foothold` (scratch script, seed 1007, 40 mm): 48 footholds, of which 28 were on or next to the patch. All 28 found a flat footprint (largest height range 0.86 mm against the 1 mm tolerance); 8 of the 28 needed no shift; the median shift of the 28 was 20 mm and the largest 29 mm, below the 39.6 mm corner bound. Over all 48 footholds, including the ones on the floor, the median was 9 mm and the largest 30 mm (`results/TI09_trace.json`, `shift_m`).

### Implementation
`task_TI09.py` runs `run._rough_trial(h, seed)` of stage 5 for $h = 20$ and 40 mm on each seed of the split. A trial builds `lib.rough_scene(seed, h)`: 7 x 7 boxes of 0.1 m, $x$ from 0.35 to 1.05 m, $y$ within $\pm 0.35$ m, heights uniform in $[0.2h, h]$ (the tuning seeds give boxes from 4.0 mm to 39.9 mm over all trials). The robot stands on the floor before the patch and crawls (module 09 style: shift the CoM into the triangle of the three stance feet, unload, swing, load; step length $L = 0.12$ m, swing top 40 mm above the highest terrain on the line, phase times 0.6, 0.2, 0.6, 0.2 s) until the body reference passes $x = 1.3$ m, so the rear feet leave the patch.

The adaptive part is `fix_5_12.flat_foothold`. For a swing foot the nominal target is the previous foothold plus $(L, 0)$. The function searches $x \in [-50, 50]$ mm and $y \in [-40, 40]$ mm around it in 5 mm steps and returns the candidate nearest to the nominal one whose footprint lies at one terrain height (range at most 1 mm, nine ray-cast heights: the centre and two rings of eight points at 0.5 and 1.0 times the footprint radius). The footprint radius is the foot radius plus a margin, $\rho = r + \delta = 22 + 6 = 28$ mm. The margin is the placement error of the stance measured in 5.01. If no candidate is flat it takes the flattest. Heights come from ray casts into the MuJoCo scene, so the map is exact.

### Execution
```bash
export MUJOCO_GL=glfw DISPLAY=:0      # use the display listed by: ls /tmp/.X11-unix
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI09 --split tuning     # 274 s wall
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI09 --split heldout    # 404 s wall, run once
.venv-modules/bin/python tasks/s15_terrain-interaction/TI09_ablation.py               # nominal footholds, tuning seeds
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI09_video.py 1007 8
```

### Demonstration
Held-out seed 1007, boxes up to 40 mm, 8x speed (78 s of simulated crawl, 9.8 s video, 1.4 MB, H.264 960 x 540; the run reproduces the held-out row of seed 1007 at 40 mm, roll 3.90 deg, pitch 2.50 deg):

<video controls muted playsinline src="media/TI09_uneven.mp4"></video>

![Footholds of the four feet over the box heights in mm, seed 1007, h = 40 mm](figures/TI09_footholds.png)

The markers are the logged foot positions at the end of each swing. They lie in the box columns and move off the lane at the patch edges, then return to the lane on the floor.

![Completion rate and maximum roll and pitch errors per box height on the held-out seeds, completed green, 8 deg limit dashed](figures/TI09_heldout.png)

### Measurement
Held-out seeds 1000 to 1009 (`results/TI09.json`): 10/10 trials completed at 20 mm and 10/10 at 40 mm. Maximum roll error of a completed trial 5.896 deg (seed 1008, 20 mm), maximum pitch error 4.054 deg (the same trial). Per height, the median over seeds of the maximum roll error is 3.01 deg (20 mm) and 2.80 deg (40 mm); of the maximum pitch error, 2.10 deg and 1.95 deg. Tuning seeds 0 to 2 (`results/TI09-tuning.json`): 6/6 completed, roll at most 2.061 deg, pitch at most 2.540 deg.

Ablation (`results/TI09_ablation.json`, tuning seeds, foothold left at the nominal point, everything else the same): 6/6 still complete, but the maximum roll error is 4.18 deg at 20 mm and 9.89 deg at 40 mm (seed 1), and the maximum pitch error 3.17 deg and 5.92 deg. With the foothold adaptation the same six trials give roll at most 2.06 deg and pitch at most 2.54 deg, so the roll error falls by a factor of 2.1 at 20 mm and 4.8 at 40 mm in the worst case. The 9.89 deg run would fail the 8 deg check.

### Acceptance
Completion 1.0 at 20 mm and at least 0.8 at 40 mm over ten held-out box seeds; roll and pitch error of the completed runs at most 8 deg. Verified: all four checks pass with the thresholds as frozen.

### Failure analysis
No trial failed on the held-out seeds, so there is no fall to analyse. What I looked at instead is the largest error. The 5.896 deg roll of seed 1008 at 20 mm (a lower patch than the 40 mm one of the same seed, which gave 3.01 deg) is a short event: the peak is at $t = 64.4$ s during the swing of the front-left foot, x = 1.157 m, with three feet down. Over that run the median absolute roll error is 0.34 deg and 1.6 % of samples are above 3 deg. That fits the three-leg phase being the weak point of a crawl: with one foot in the air the trunk is held by a triangle, and the only margin is the CoM margin (0.04 m) chosen by the shift. I did not vary the margin to confirm this, and I did not find out why this seed and not another.

The three tuning seeds under-estimated the tail: the worst roll error was 2.06 deg on three seeds and 5.90 deg on ten. Three seeds are enough to see that the method works and not enough to read off a margin to 8 deg. The held-out margin is 2.1 deg in roll and 3.9 deg in pitch.

Tips and pitfalls.

- Plan with the same radius you test with. The footprint uses $r + \delta$, not $r$; with $\delta = 0$ the search accepts positions 6 mm closer to an edge than the stance error allows.
- Sample the footprint, not the centre. A centre-only height check passes every foot that straddles an edge.
- Heights come from rays into the model, so they are exact here. With a real elevation map of 10 to 20 mm cells and a few millimetres of noise, the flat tolerance of 1 mm would reject every candidate, and `FLAT_TOL`, $\delta$ and the box height noise have to be set together (TI14 starts that problem).
- The search window must exceed $2\rho$ on both axes. At 80 mm in $y$ the margin over 56 mm is small, and a smaller $W_y$ would silently turn the method into "flattest candidate".
- The lane is fixed at the start of the crawl, so feet return to $\pm 0.145$ m after the patch; the figure shows it, and a changed lane would show as drift of the trunk.
- A pool of forked workers shares nothing mutable, but a patch such as the ablation's replacement of `flat_foothold` must be applied inside the worker. Results do not depend on the pool size: I reproduced the sequential numbers exactly.
- Do not read the pitch error as terrain slope. The pitch reference follows the foot plane, so on this ground the error stays below 4.1 deg although the plane tilts up to about 5 deg.

What it enables and what is open. Footholds chosen from a map feed the stages that follow (TI14 detects a step and plans over it from perception). Open: a map with noise, cells smaller than the foot, heights above 40 mm (stage 5 had 3 of 5 at 60 mm and I did not rerun it), and the three-leg roll excursions.

### Next task
TI10 gives the ground a property the map does not show: low friction.

---

## TI10 Recover from foot slip

Status: **verified**. Held-out seeds 1000 to 1009, run to completion once, thresholds as in `acceptance.json` (hash `70b82005811b28b1`, `results/TI10.json`); tuning seeds 0 to 2 `tuning-pass`. Code `task_TI10.py`.

### Objective
Trot at 0.20 m/s across a lane whose right half has friction 0.10 to 0.20, flag the slip within 0.2 s of its start from the
robot's own sensors, stop in a stand, and not flag on the dry lane.

### Prerequisites
Module 04 (Jacobian), module 06 (contact detection), module 09 (gaits, friction pyramid), TI01.

### Theory
A foot in stance that does not slip has zero world velocity. Write the base velocity $v_b$ and body rate $\omega$ in the base
frame, the foot position $p_i = \mathrm{fk}(q_i)$ and $J_i = \partial p_i/\partial q_i$ (module 04). The foot velocity in the base
frame is
$$u_i = J_i(q_i)\,\dot q_i + \omega \times p_i .$$
A foot that is fixed in the world has $u_i = -v_b$. A foot that slides on the ground with velocity $s_i$ has $u_i = -v_b + s_i$. For
two stance feet the unknown $v_b$ cancels:
$$u_i - u_j = s_i - s_j .$$
So the flag $\|u_i-u_j\| > v_{slip} = 0.10$ m/s needs $\|s_i\|+\|s_j\| > 0.10$, hence one foot slides faster than 0.05 m/s. The
truth onset uses that 0.05 m/s: a flag at 0.10 on the difference is not late if no foot has yet reached 0.10 on its own.
A foot counts as stance after 12 N of normal force held for 50 ms (module 06's threshold), so swing and touchdown transients are
excluded, and the difference must exceed $v_{slip}$ for 20 ms.

Worked numbers. Stage 5 measured stance slip of 3 to 9 mm per 0.2 s stance, that is 0.015 to 0.045 m/s per foot, so two feet
slipping against each other at the worst rate differ by at most 0.09 m/s; the threshold 0.10 m/s sits above that. In my dry runs the signal peaked at 0.064 m/s (seed 1000, figure below) and never reached 0.10. On ice the pair difference
reached 0.123 m/s.

Friction estimate. At the flag $\hat\mu = \max(0.05, \min_{i\in \mathrm{stance}} \|f_{t,i}\|/f_{n,i})$ and the stand controller uses a
pyramid $|f_t| \le (\hat\mu/\sqrt2)\, f_n$ per axis. This is a lower bound on the ice friction, not an estimate of it: a foot that has
just begun to slip has not yet developed its full tangential force.

Budgets. Latency 0.20 s is one stance (period 0.4 s, duty 0.5): a foot is observable only while it is in stance, so one stance is
the longest wait that still counts as the first chance. Braking on $\mu = 0.1$ alone needs $v^2/(2\mu g) = 0.04/(2\cdot 0.1 \cdot 9.81)
= 0.020$ m; the 0.25 s reaction at 0.20 m/s is 0.05 m; the 0.30 m limit leaves room for the trot-to-stand transition.

### Implementation
`task_TI10.py`. `lane_scene(mu)` writes a lane 3 m wide in y: the left half and the approach at the foot's friction (0.8 times
the seed's friction scale, as in every stage-15 task), the right half from $x = 0.30$ to $1.60$ m at $\mu_{ice}$, drawn per seed from
0.10 to 0.20; `scenes/TI10_dry.xml` is the same lane without the ice and is the false-alarm control. The robot trots at 0.20 m/s with
module 09's trot (`motionlab.locomotion`) for 4 s. `Detector` is the `monitor` passed to `run_skill`: it uses encoders, gyro and the
foot contact forces only (no base velocity, no ground truth), and returns `cancel` on a flag. `abort` is module 09's `stand` gait
with its friction pyramid set from the friction measured at the flag. The truth onset (used only to score the detector) is read
from `mj_objectVelocity` of the loaded foot geoms.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI10 --split tuning    # seeds 0, 1, 2
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI10 --split heldout   # seeds 1000 to 1009
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI10_video.py   # video and signal figure
```
Each seed runs two 4 s trials (ice lane and dry control): 45 s for the three tuning seeds and 134 s for the ten held-out seeds.

### Demonstration
Video `media/TI10_slip.mp4` (seed 1000, mu_ice 0.152, 0.5x slow motion): the trot reaches the ice, the
skill is cancelled at the flag and the robot stands.
![detector signal](figures/TI10_signal.png)
Left: the largest stance-foot velocity difference on the ice lane, with the true onset and the flag (6 ms apart). Right: the same
seed on the dry lane, where the signal peaks at every touchdown below the 0.10 m/s line. The held-out summary is
`figures/TI10_heldout.png` (one dot per seed, value over threshold; exact checks are not drawn).

### Measurement
Held-out seeds 1000 to 1009, mu_ice 0.100 to 0.161: all ten flagged, latency (flag minus truth onset) 0.000 to 0.014 s, truth onset
at 0.946 to 0.954 s, flag at 0.946 to 0.960 s. Zero flags on the ten dry controls and none before the onset. Worst tilt 4.91 deg,
worst stop distance 0.0337 m, worst final speed 0.0074 m/s, worst yaw deviation 0.49 deg, no falls. The stop distance is the peak forward
excursion of the base after the flag: 0.030 to 0.034 m on the ten seeds. The base speed at the flag was 0.211 to 0.213 m/s, and the robot then slid
back 8 to 25 mm (the lower the ice friction, the further), so the final displacement is 0.008 to 0.025 m.

### Acceptance
Detection rate 1.0, latency at most 0.2 s, no false alarm (dry lane, or a flag before the onset), no falls, tilt at most 20 deg, stop
distance at most 0.3 m, final speed at most 0.05 m/s, yaw deviation at most 30 deg. All pass on the held-out seeds, each by a
factor of at least 4 (tilt 20/4.91, stop 0.3/0.0337, speed 0.05/0.0074).

### Failure analysis
Passed, so the interesting question is what was not tested by it. (1) Latency is small because the first ice stance is violent: at
$\mu \le 0.2$ the foot exceeds 0.05 m/s as soon as it loads (truth and flag are 0 to 14 ms apart, about the 20 ms hold); the 0.2 s budget would matter for slower, creeping slip, which the lane does not produce. (2) $\hat\mu$ is a lower
bound: 0.05 to 0.07 against a true 0.10 to 0.16, and on four seeds it sat on its 0.05 floor. The resulting pyramid is
conservative, which is why the robot, after stopping, slid back 8 to 25 mm instead of holding. (3) Yaw: the 30 deg budget was a
guess (my inference); the measured worst case is 0.49 deg because the detector cancels the trot within one stance, before a
friction imbalance between the sides can integrate into a heading error. (4) Only one slip geometry (right half, onset at
the same x for every seed) was tested, so the onset time is nearly identical across seeds (0.946 to 0.954 s); a foot that slips
during swing-to-stance on a random patch was not tested.

Pitfalls. Scoring the onset at the flag's own 0.10 m/s is wrong: the flag fires when the pair difference passes 0.10, which needs
only one foot above 0.05, so a truth at 0.10 makes a correct flag look early (it did on tuning seed 1, 0.958 s flag, no foot yet at 0.10). Stop distance is the peak forward excursion, not the final displacement, because the final value hides the overshoot: 8 mm
final against 32 mm peak on seed 1000.

### Next task
Stage 14 (fall recovery) handles the case in which the slip was not caught.

---

## TI11 Push a lightweight object with a foot

Status: **verified**. Held-out seeds 1010 to 1019, run to completion once, thresholds as in `acceptance.json` (hash `b308a21bbe0f4a8f`, `results/TI11.json`); tuning seeds 0 to 2 `tuning-pass`. Code `task_TI11.py`.

### Objective
Push a 0.10 m cube of 0.2 to 1.0 kg 0.10 m forward with the front-left foot, without tilting the trunk more than 4 deg.

### Prerequisites
TI03, module 07 (computed torque), module 08.

### Theory
**Intuition.** The foot is a spring. The controller pulls it toward its target with some stiffness, and whatever pushes back, here the sliding
friction of the cube on the floor, makes the foot stop short of the target by force divided by stiffness. A stiffer loop stops closer, but it also
hits harder, and TI12 shows that a loop that is too stiff goes unstable.

**Derivation.** With computed torque (module 07) the foot obeys, in task space,
$$\Lambda(\ddot x-\ddot x_d)+2\zeta\omega_n\Lambda(\dot x-\dot x_d)+\Lambda\omega_n^2(x-x_d)=F_\text{ext},$$
where $\Lambda$ is the effective mass the joint torques move at the foot and $\omega_n$ the loop's natural frequency. A cube of mass $m$ sliding at
speed $v$ on a floor with Coulomb friction $\mu_o$ pushes back with $F_\text{ext}=-\mu_o m g$ plus $m\dot v$, and $m\dot v$ is negligible here
($0.5\times0.2=0.1$ N). At rest $\dot x=\ddot x=0$, so the foot stops short of its target by
$$e=\frac{\mu_o m g}{\Lambda\omega_n^2}.$$
The cube, once the foot stops, slides $v^2/(2\mu_o g)$, about 1 mm at 0.1 m/s, so its final position follows the foot's.

**Worked example, this robot.** The worst draw is $\mu_o m g=0.6\times1.0\times9.81=5.9$ N. At $\omega_n=20$ rad/s I measured the foot 21.5 mm short, so
$\Lambda\omega_n^2=5.9/0.0215=274$ N/m and $\Lambda=0.69$ kg. At $\omega_n=30$ the same formula gives $e=5.9/(0.69\times900)=9.5$ mm, and I measured 8.6 to
8.8 mm on the three tuning seeds. My first sweep, with a lighter cube, gave $\Lambda=0.8$ kg ($\omega_n=12$: 24.2 mm for $F_f=2.8$ N) and 1.0 kg
($\omega_n=20$: 7.2 mm), so $\Lambda$ is 0.7 to 1.0 kg depending on the leg's posture and the predictions are good to about 30 %. The error scales as
$1/\omega_n^2$, so the stiffer controller, not a different path, was the lever. The price is a harder foot at contact: the 20 ms mean force the foot read
was 4.3 N at the worst tuning seed and 8.7 N at the worst corner, both well under the 12 N limit.

**Impact speed.** A quintic of length $D$ in time $T$ that starts and ends at rest has peak speed $\tfrac{15}{8}D/T$. The foot covers
$D=0.11$ m (10 mm of free travel and the 0.10 m push), so $T=1.6$ s gives 0.129 m/s and $T=2.4$ s gives 0.086 m/s. A cube does not leave at the
foot's speed. In the first held-out run a 0.2015 kg cube (seed 1006) left at 0.2105 m/s, 1.6 times the foot's peak, and the same seed with the 2.4 s push
leaves at 0.147 m/s (my run); the lightest cube of the second held-out run (0.219 kg, seed 1011) leaves at 0.157 m/s, 1.8 times, and the 0.7 to 0.9 kg cubes at
0.104 to 0.112 m/s, 1.2 to 1.3 times. A light cube is released by the foot's contact spring in one jump: I read this as stick-slip, a static limit of
$\mu_o m g\approx0.7$ N crossed at once by a contact spring of about 800 N/m, after which the cube slides under $\mu_o g=3.3$ m/s$^2$ (my inference; I
did not isolate it). The test I did run was to integrate the cube with the 20 ms mean of the contact force instead of the one-step force, expecting the
immovable-mocap-body spike to be the cause. It made the speed worse (0.49 m/s on seed 1006), so the spike is not the explanation. The force beyond friction is
$m\ddot x\approx0.1$ N, so a force near the 12 N limit would mean a hammering foot or a numerical artefact.

### Implementation
`task_TI11.py`: `object_scene` (a 0.10 m cube as a mocap body, face friction 0.15 against the foot, stiff contact), `Cube` (planar Coulomb integration of
the contact force on the cube, written to the mocap pose every step), `push_plan` (`foot_paths`: lift to the cube's centre height 0.05 m in 0.8 s, approach
to 10 mm from the rear face in 1.0 s, quintic push of 0.10 m in 2.4 s, hold 0.3 s, retrace), `three_stance` (the precondition of the push and of
`return_to_stand`), `rejections` (pre-flight of the plan without the weight shift, and of the same plan 25 times faster). Controller: module 07 computed
torque with wn = 30 rad/s, zeta = 1. Chain: `com_shift('FL')`, `push_object_FL`, `return_to_stand`. The cube cannot be a free joint because modules 05 to 09
build their dynamics from the whole model and assume the robot is the only free body.

`three_stance` asks for the three stance feet at 12 N or more, tilt at most 5 deg and the base still. The default `standing` precondition also asks the
lifted foot for 12 N, but `com_shift('FL')` exists to unload it, so whether the push started depended on which side of 12 N that foot ended. On
the first held-out set it ended at 9.8 N on seed 1005 and the push was refused (`precondition_failed: foot unloaded (min Fz 9.8 N)`).

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI11 --split tuning     # seeds 0, 1, 2
MUJOCO_GL=glfw DISPLAY=:0 flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI11 --split heldout --video
```
Ten held-out seeds took 168 s with the video. `DISPLAY` is the display that `ls /tmp/.X11-unix` lists.

### Demonstration
`media/TI11_push_object.mp4` (960x540 H.264, 10.4 s, 0.59 MB, held-out seed 1010) and its last frame `media/TI11_push_object.png`: the cube ends
0.10 m ahead of the front-left foot and the other three feet carry the body. `figures/TI11_heldout.png` shows each seed's value divided by its threshold
for the seven continuous checks; every dot is below 1, the highest are the tilt (0.86) and the cube speed (0.79).

![held-out values over thresholds](figures/TI11_heldout.png)

### Measurement
Held-out seeds 1010 to 1019, worst seed per check against the threshold: success rate 1 (min 1.0), falls 0 (0), push error 3.63 mm (15), cube lateral
displacement 3.34 mm (20), peak 20 ms mean force 3.91 N (12), cube speed 0.157 m/s (0.20), slip 0.19 mm (8), tilt 3.44 deg (4), torque fraction 0.322 (0.6), both
pre-flight rejections true (`results/TI11.json`, hash `b308a21bbe0f4a8f`). Cube masses 0.22 to 0.91 kg. Tuning seeds 0, 1, 2 (`results/TI11-tuning.json`): push error
4.20 mm, speed 0.122 m/s, force 4.27 N, tilt 2.89 deg, torque 0.298.

The first held-out run (seeds 1000 to 1009, wn = 30, push time 1.6 s, default precondition, `results/TI11-heldout-run1-failed.json`) failed three checks:
success rate 0.9, push error 0.1 m (seed 1005 never pushed, the other nine were 0.5 to 4.7 mm) and cube speed 0.2105 m/s (seed 1006, 0.2015 kg). The causes are
in Failure analysis; the plan was changed under a logged entry in `acceptance.json` and run again on seeds 1010 to 1019, because 1000 to 1009 had been
used to find the causes.

### Acceptance
Success rate 1.0, no falls, push error at most 15 mm, lateral at most 20 mm, peak force at most 12 N (20 ms mean), cube speed at most 0.20 m/s, slip at most
8 mm, tilt at most 4 deg, torque at most 0.6, and both pre-flight rejections. No threshold was changed; the change entry replaces the held-out seeds,
the push time and the precondition. All checks pass on seeds 1010 to 1019.

### Failure analysis
**What failed and why (first held-out run).** Two separate causes. Seed 1005: the default precondition refused the push because the weight shift left FL at
9.8 N (cause 1). Seed 1006: a 0.2 kg cube left the foot at 0.2105 m/s, faster than the foot's peak of 0.129 m/s (cause 2). With `three_stance` seed 1005 ran all
three skills (push error 2.4 mm, speed 0.157 m/s on the 1.6 s push), and the 2.4 s push brought seed 1006 to 0.147 m/s (my runs). The thresholds are physical and I
kept them: a cube pushed at 0.086 m/s should not travel at 0.2.

**What the passing run does not show.** The cube speed has the least margin, 0.157 of 0.20 m/s for the light cubes, and the heaviest cubes leave at 1.2 times
the foot speed while the light ones leave at 1.8 times. The stick-slip explanation is my inference. A hysteresis band on the static friction of the cube model
would test it, and I did not run that. No held-out seed drew a cube lighter than 0.219 kg, so the low end of the 0.2 to 1.0 kg draw is exercised only by the diagnostic on seed 1006.

**Pitfalls.**
- For any task that follows a weight shift, check the precondition against the state the previous skill leaves, not the state before it. The shift is there to
  unload a foot.
- A position-controlled foot driving a light object makes it leave faster than the foot moves. Filtering the force made it worse, so do not call the speed a
  measurement artefact without a test.
- Slowing the push is a change in time only. It stayed inside the 20 s video limit (10.4 s) and changed no threshold.
- A stiffness that is enough for the worst draw (wn = 20 stopped 21 mm short in the 1.0 kg, mu 0.6 corner, wn = 30 stopped 9 mm short) will not show in the
  three tuning seeds, none of which reached that corner. Test the corner, not the seeds.

### Next task
TI12 replaces the pushed mass by a spring.

---

## TI12 Press a simulated button

Status: **verified**. Held-out seeds 1020 to 1029, run to completion once, thresholds as in `acceptance.json` (hash `8abdbad40a906f35`, `results/TI12.json`); tuning seeds 0 to 2 `tuning-pass`. Code `task_TI12.py`.

### Objective
Find a spring-loaded 40 mm pad on a wall from rays alone, press it 8 mm or more for 0.3 s with the front-left foot, and show that
a plan stopping 30 mm short does not press it.

### Prerequisites
TI03, module 06, TI11.

### Theory
**Intuition.** To press a button the foot has to find it, get there, and push with a force it can control. Finding it is a perception problem with a millimetre budget.
Pushing is a spring problem: the controller makes the foot a spring that pulls towards a point beyond the button, and the button's own spring pushes back, so the
foot comes to rest where the two forces balance. Getting there is a reach problem, because the weight shift has already moved the body.

**Perception.** A grid of 100 by 40 rays from a point on the trunk (`mj_ray`) returns the wall and the pad; the pad is the set of points more than 20 mm in front of the median wall
depth, and their centroid is the estimate. Range noise is $2\ \text{mm} + 0.1\,\%$ of the range, 2.5 mm at 0.45 m, and it averages out over about 60 pad points, so the error is
the grid spacing (5 mm): 5.4 to 10.4 mm on the ten held-out seeds. The tolerance is the pad half width plus the foot radius, $20 + 22 = 42$ mm; the 15 mm limit is a third of it.

**The force law.** The foot is the end of a stance-consistent computed-torque loop (module 07) with joint gains $\omega_n^2$ and $2\omega_n$. At the foot this is a
Cartesian spring of stiffness $K \approx \Lambda\omega_n^2$ pulling towards the planned point, $\Lambda$ the operational-space mass along $x$. With the planned point a depth
$d$ past the resting face and the pad displaced by $x$ against its spring $k = 1500$ N/m, the static balance is
$$kx = K(d - x) \;\Rightarrow\; x = \frac{K}{k + K}\,d,\qquad F = kx.$$
Worked example with this robot's numbers. In my runs at $\omega_n = 30$ and $d = 16$ mm the pad reached about 8.2 mm, so $K = kx/(d-x) = 1500\cdot 8.2/7.8 \approx 1580$ N/m, that is
$\Lambda \approx 1.75$ kg (my fit). At $\omega_n = 40$ and $d = 16$ mm it reached 10.5 mm, $K \approx 2860$ N/m, $\Lambda \approx 1.79$ kg, so $K \propto \omega_n^2$ holds. For
$x = 10$ mm at $\omega_n = 30$: $d = x(k + K)/K = 10\cdot 3080/1580 = 19.5$ mm and $F = kx = 15$ N, so the 8 mm (12 N) criterion has 2 mm of margin. The peak force is higher than $kx$
because the foot arrives with speed: slowing the last 50 mm from 1.0 to 1.6 s lowered the peak from up to 31.9 N to at most 26.8 N on my development draws.

**Why not stiffer.** A larger $\omega_n$ would let the target stay closer to the pad, but at $\omega_n = 40$ the loop is unstable on some draws (Failure analysis).

**Reach after the weight shift.** `com_shift('FL')` moves the body back by about 36 mm, so a target fixed in the world moves 36 mm forward in the base frame. The leg stretches towards the
calf's joint limit of $-0.838$ rad (the knee is then nearly straight, short of the 0.426 m shell). For the far pad of seed 1010 (face at $x = 0.468$ m, $y = 0.166$ m, $z = 0.106$ m) the
IK of the last waypoint converges inside the limits up to 15 mm of depth and then fails: the residual is 0.7 mm at 17.5 mm, 4.8 mm at 19.5 mm and 9.8 mm at 22 mm (my run of `Leg.ik`). The plan
therefore bisects for the largest depth the IK reaches, subtracts 0.5 mm, and presses with that; on this draw the pad went 9.4 mm in, past the 8 mm criterion. The pre-flight cannot see this,
because it checks the plan from the posture before the shift.

### Implementation
`task_TI12.py`: `button_scene` (wall, the pad as a mocap body with a stiff contact), `perceive` (rays), `press_plan` (lift, move over the pad, hover 30 mm, press to 19.5 mm past the
resting face in 1.6 s, hold 0.6 s, retrace; the last waypoint is clipped to the depth the leg can reach after the weight shift), `Probe` (integrates the pad, records the pad displacement, the
FL force on the pad and any robot contact with the wall), `one` (pre-flight with the motion-lab check, then the chain `com_shift('FL')`, `press_button_FL` with `joint_ct(wn=30)`,
`return_to_stand`). The control run uses a last waypoint 30 mm short of the face. The pad is a mocap body because modules 05 to 09 assume the robot is the only moving body; the monitor
integrates $m_p\ddot x + c\dot x + kx = F$ with $0 \le x \le 12$ mm and writes the mocap pose.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI12 --split tuning
MUJOCO_GL=glfw DISPLAY=:0 flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI12 --split heldout --video
MUJOCO_GL=glfw DISPLAY=:0 flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI12_video.py   # profile view and the still at 8 mm
.venv-modules/bin/python tasks/s15_terrain-interaction/TI12_validate.py                           # seeds 2000 to 2009, not part of the protocol
```
Ten held-out seeds took 316 s with the video. `DISPLAY` is the display that `ls /tmp/.X11-unix` lists. `TI12_run1_spec.py.txt` is the task file of the first held-out run.

### Demonstration
`media/TI12_press_button.mp4` (960x540 H.264, 10.7 s, 0.61 MB, seed 1000 from `TI12_video.py`, camera on the robot's left so the foot meets the pad in profile): the pad goes 9.8 mm in, is held
for 1.2 s and the peak force is 23.2 N. `media/TI12_pressed.png` is the first frame with the pad 8 mm in and `media/TI12_press_button.png` the last frame. `figures/TI12_heldout.png` shows each
seed's value divided by its threshold (dots above 1 are the minimum checks, depth and time pressed, which pass), `figures/TI12_tuning.png` and `figures/TI12_validation.png` the same for the
tuning and validation seeds, and `figures/TI12_heldout_run1.png` the first held-out run with its three failures.

![held-out values over thresholds](figures/TI12_heldout.png)

### Measurement
Held-out seeds 1020 to 1029, worst seed per check against the threshold: success rate 1 (min 1.0), falls 0 (0), false presses 0 (0), localisation error 10.4 mm (15), press depth 8.97 mm
(min 8), time pressed 1.058 s (min 0.3), peak force 22.44 N (30), wall contacts 0 (0), slip 0.52 mm (8), tilt 2.65 deg (5), torque fraction 0.307 (0.6) (`results/TI12.json`, hash
`8abdbad40a906f35`). The control run, which stops 30 mm short, read not pressed on all ten. Tuning seeds 0, 1, 2 (`results/TI12-tuning.json`): error 8.86 mm, depth 8.89 mm, pressed 1.036 s,
peak force 22.8 N, tilt 2.73 deg, torque 0.303. Validation seeds 2000 to 2009 (`results/TI12-validation.json`, before the reach clip, which is inactive on draws the leg reaches): all checks
pass, error 13.1 mm, depth 8.56 mm, peak force 23.97 N.

Two earlier held-out sets are on file. Seeds 1000 to 1009 (`results/TI12-heldout-run1-failed.json`, wn = 40 rad/s, last waypoint 4 mm beyond the hard stop): success rate 0.7, three falls, depth 0, slip 95 mm,
torque 1.0; seven seeds pressed 9.8 to 11.0 mm. Seeds 1010 to 1019 stopped at seed 1010 with a planning error and wrote no result (the reach limit above). The change that followed is
logged in `acceptance.json` with its reason; no threshold moved.

### Acceptance
Success rate 1.0, no falls, no false press, localisation error at most 15 mm, depth at least 8 mm for at least 0.3 s, peak force at most 30 N, no wall contact by any robot part other than the
foot, slip at most 8 mm, tilt at most 5 deg, torque at most 0.6. All pass on seeds 1020 to 1029. The held-out seeds, the gain, the last waypoint and the press time were changed under one logged entry
after the first run; the seeds drawn for the first re-run were replaced because the run stopped on seed 1010.

### Failure analysis
**Run 1: a gain that went unstable.** Seed 1001 (payload 0.02 kg, friction scale 0.81) replayed with a logger: the press skill starts with 0.18 rad/s of residual joint speed and, with
$\omega_n = 40$, within 14 ms the joint speed norm grows to 6 rad/s, the torques saturate at 45 N m and the feet lose and regain contact on alternate steps; at 0.1 s the trunk is at 0.256 m and falling. The same
seed with $\omega_n = 20$ and 30 completes. Seeds 1001, 1005 and 1007 failed this way (3 of 10); development draws 4 and 9 collapse at 40 and none of 32 at 30 (0 of 8 at 35). Why it is
intermittent (marginal stability of a high-gain loop on soft foot contact, with the spread of joint offsets and payload) is my inference; I did not model it.

**Re-run: a target the leg cannot reach.** The first draw of the re-run, seed 1010, put the pad face at 0.468 m and the pad high and to the side; after the weight shift the 19.5 mm waypoint is outside the calf's
limit and `foot_paths` raised `FL curve starts 2.4 mm from the foot`. The pre-flight passed because it looks at the posture before the shift. The plan now clips the depth; the task needs the pad to
move 8 mm; the spring model gives $x = 0.51\,d$, so 15.6 mm is the least depth that does it, and on this draw the clipped plan moved the pad 9.4 mm (my run).

**What the passing run does not show.** The depth margin is thin: 8.97 mm against 8 mm on the worst held-out seed and 8.56 mm on one validation seed. Raising $d$ to 21 mm would give about 0.4 mm more and about
1 N more peak force; I did not change it, since nothing failed. The pad positions are 0.44 to 0.47 m ahead, so a pad further out than that is beyond the clip's reach and would fail.

**Pitfalls, each one met in my runs.**
1. A stiff controller is not automatically a better presser. $\omega_n = 20$ gave 3.4 N and 2 mm of travel (first tuning run, before the pad contact was stiffened); $\omega_n = 40$ gave 10 mm and 27.6 N on the three tuning
   seeds and collapsed within 14 ms of the start on 3 of 10 held-out seeds. Three tuning seeds cannot show a 25 per cent failure rate. Sweep many draws of the nuisance parameters before trusting a gain.
2. The failing step is the lift, not the press: the loop was already unstable before the foot touched the pad, so the cure is a gain with margin, not a gentler press.
3. Peak force is a dynamic quantity. The static law $F = kx$ gives 15 N; the measured peak was 19 to 27 N and depends on approach speed. Slow the contact, do not lower the target to chase the peak (at $d = 16$ mm,
   $\omega_n = 30$ two draws stopped at 7.8 mm, under the 8 mm criterion).
4. A pre-flight on the starting posture does not see the posture after a weight shift. Run the check from the state the skill will start in, or clip the plan to what the leg reaches.
5. Perception margin: the largest localisation error was 13.1 mm (validation) against 15 mm, from 5 mm ray spacing. A finer grid (2 mm) is the lever if a draw ever exceeds it; I did not need it.

### Next task
TI13 pushes something that moves under the trunk, not a foot.

---

## TI13 Open a lightweight hinged obstacle

Status: **verified**. Held-out seeds 1000 to 1009, run to completion once, thresholds as in `acceptance.json` (hash `e6b142b00a3cea2d`, `results/TI13.json`); tuning seeds 0 to 2 `tuning-pass`. Code `task_TI13.py`.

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
`task_TI13.py`: `door_scene` (mocap panel, `solref 0.3 1`), `Probe` (hinge integration with Coulomb friction, damping 0.2 N m s/rad, $0 \le \theta \le 1.75$ rad; the angle when the base passes $x = 0.75$ m; the force on the panel), `Line` (wraps the module 09 controller and sets its lateral command), `one_seed` (trot through `motionlab.locomotion`, done when the base is 0.9 m ahead).

The line is the plan. With the hinge at $y_h = \pm 0.25$ m, the base is steered to $y_\text{ref}(x) = -\text{side}\cdot 0.06\ \text{m}\cdot \mathrm{clip}\big((0.55 - x)/(0.55 - 0.30),\,0,\,1\big)$, that is 0.06 m towards the panel's free end until the base reaches $x = 0.30$ m, back to the centre line by $x = 0.55$ m. The lateral command is $v_y = \mathrm{clip}\big(1.5\,(y_\text{ref} - y),\ \pm 0.12\big)$ m/s, added to the module 09 command $(0.20, v_y, 0)$.

Why that line. A force $F$ on the panel at distance $\ell$ from the hinge needs $F\ell \ge \tau_f$, the hinge friction loss, so the quasi-static force is $F = \tau_f/\ell$. Pushing at $y = -0.06$ m (hinge at $+0.25$ m) gives $\ell = 0.31$ m and $F = 0.6/0.31 = 1.9$ N at the worst friction, against 2.4 N on the centre line. What matters more is the leg on the free-end side: the panel's free end is at $y = -0.20$ m when closed, and the thigh on that side is at $y_0 - 0.142 \pm 0.02$, so with $y_0 = -0.06$ it spans $-0.22$ to $-0.18$ m and is mostly past the edge. The hip on the other side needs the panel at $\cos\theta \le (0.25 - (y_0 + 0.16))/0.45$ to be clear, which is why the line goes back to the centre while the trunk is still in contact and the panel is pushed to 78 deg by the trunk and hip together, slowly, at the lateral speed of the ramp.

Worked example, seed 1000 (hinge on +y, 0.393 kg, friction loss 0.560 N m): $I = m(W^2/3 + t^2/12) = 0.393\times 0.0675 = 0.0265$ kg m$^2$ about the hinge, and the pushing force at the trunk lever $\ell = 0.31$ m needs at least $0.560/0.31 = 1.8$ N. The panel was read at 78.29 deg at $x = 0.75$ m, which puts its free end at $y_e = 0.25 - 0.45\cos 78.29^\circ = 0.159$ m, at the 0.16 m leg line: the panel was resting against the hip. The 75 deg threshold corresponds to $y_e = 0.134$ m. The peak force in this seed was 10.8 N (20 ms mean).

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI13 --split tuning
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI13 --split heldout
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI13_video.py   # MUJOCO_GL=glfw, DISPLAY set to a live display
```

### Demonstration
`media/TI13_door.mp4` (960 x 540, H.264, 5.2 s, 0.6 MB, held-out seed 1000, contact forces drawn) and its last frame `media/TI13_door.png`: the robot trots into the panel, pushes it open with the trunk, and walks past with the panel standing open against its side. `figures/TI13_heldout.png`: per-seed value over threshold for the four measured checks.

### Measurement
Held-out seeds 1000 to 1009 (`results/TI13.json`, verified): worst seed per check: door_angle_at_pass_deg 78.00 (min 75), peak_door_force_N 16.25 (max 30), mean_speed_m_s 0.1925 (min 0.10), max_tilt_deg 5.81 (max 15), success_rate 1, n_falls 0. Tuning seeds 0, 1, 2 (`results/TI13-tuning.json`): 78.28 deg, 20.31 N, 0.1924 m/s, 5.63 deg.

The angle varies by 1.2 deg over ten seeds because the panel ends against the robot, so the angle comes from the robot's width and the line, not from the panel's mass or friction (0.39 to 0.72 kg, 0.20 to 0.56 N m over the held-out seeds). The force varies from 9.9 to 16.2 N.

### Acceptance
Success rate 1.0, no falls, panel at least 75 deg open at the pass, peak force at most 30 N, mean speed at least 0.10 m/s, tilt at most 15 deg. All hold on the held-out seeds.

### Failure analysis
The straight line along y = 0 passed the three tuning seeds (26.2 N) and read 35.3 N on one of 18 other seeds (104). The contact log put the spike on the trunk tap after the panel was kicked ahead of the robot, followed by 20 to 38 N hip and thigh episodes while the panel was between 68 and 79 deg. A softer contact (`solref` 0.5, 0.8) and a slower walk (0.15 m/s) did not help (up to 50 N); a constant lateral offset moved the failure to the angle check (73.8 deg at 0.04 m). Offsetting the line while the trunk pushes and centring it before the pass passed 21 of 21 seeds (maximum 20.3 N, minimum 78.2 deg).

Pitfalls:

- The panel is a mocap body, so the contact solver sees it at rest even while it swings at 0.7 m/s at its tip. Its damper then pushes back with about $(2/\tau)\,m_\text{eff}\,v$, 20 N for $\tau = 0.3$ s, 15 kg and 0.2 m/s, which is the same order as the limit. Do not read the force as the load on a free panel.
- Three tuning seeds are not enough for a force bound that depends on trot phase at contact: the first passing version failed one seed in 18 in a wider sweep.
- Check the display before concluding the recorder is broken: after a reboot the live X display number changed from :1 to :0.

### Next task
TI14 returns to the step, with the step height unknown.

---

## TI14 Detect and climb an unknown step

Status: **verified**. Held-out seeds 1000 to 1009, run to completion once, thresholds as in `acceptance.json` (hash `2f5ad93e55cb677b`, `results/TI14.json`); tuning seeds 0 to 2 `tuning-fail`. Code `task_TI14.py`.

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
`task_TI14.py` has three parts and writes no controller of its own.

1. `depth_points(S5, h, x_e, rng)`: a pinhole-like depth sensor made from `mujoco.mj_ray`. The base stands 0.6 m behind the origin
   of the step scene; the camera is 0.30 m ahead of the base and 0.32 m above the floor. It casts 50 x 40 = 2000 rays over
   azimuth $\pm 35^\circ$ and elevation $-30^\circ$ to $-4^\circ$, only against geometry group 0 (the terrain; the robot is in
   other groups), and adds range noise $\sigma_r = 3\ \text{mm} + 0.002\,r$.
2. Stage 11 `terrain.detect_step` finds the floor plane, the top plane and the riser line in that cloud; `terrain.classify`
   applies $\hat h + k\sigma_h \le h_{max}$.
3. A traversable step is climbed by stage 11 `mujoco_path.trial`, which plans the stage 5 crawl on the perceived height and edge
   while the physics runs on the true step.

The derivation of what the sensor can resolve. A ray with depression angle $\theta$ from a camera at height $z_c$ lands on a
horizontal plane at height $z$ at range $r = (z_c - z)/\sin\theta$. A range error $\delta r$ moves the point's height by
$\delta z = -\delta r\,\sin\theta$, so a floor or top point has height noise

$$
\sigma_z = \sigma_r \sin\theta, \qquad \sigma_r = 3\ \text{mm} + 0.002\,r .
$$

Here $\theta$ is small on the far part of the top (a point on a 0.10 m step 1.1 m ahead of the camera has $\sin\theta =
(0.32 - 0.10)/1.1 \approx 0.2$ and $\sigma_r \approx 5$ mm, so $\sigma_z \approx 1$ mm). The plane fit averages $N$ such points,
so the plane height has standard deviation about $\sigma_z/\sqrt{N}$, and the step height is the difference between the top and
floor planes, both fitted. `detect_step` reports this as `sigma_h`: 0.13 to 0.18 mm in my probe, and the measured height errors
over the ten held-out seeds are 0.21 to 0.37 mm, consistent with it. Averaging hundreds of points is why a 3 mm range sensor gives
a sub-millimetre step height. It does not average away a bias: a 1 degree error in the camera pitch would shift a point at range
1 m by 17 mm in height, and the plane fit cannot see it (the floor plane absorbs it only partly). The synthetic sensor has no such
bias, so the numbers above are the noise floor, not the field accuracy.

The decision rule. Let the estimate be $\hat h = h + \epsilon$ with $\epsilon \sim \mathcal N(0, \sigma_h^2)$, and accept if
$\hat h + k\sigma_h \le h_{max}$. The probability of accepting a step that is actually taller than $h_{max}$ is largest for a step
exactly at $h_{max}$:

$$
P(\text{accept} \mid h = h_{max}) = P(\epsilon \le -k\sigma_h) = \Phi(-k) = 0.023 \quad (k = 2).
$$

With $h_{max} = 0.11$ m (the largest height task 5.08 climbed, `results/5.08.json`; 0.13 m failed) and $\sigma_h = 3.4$ mm (the
value frozen in 11.02, much larger than the 0.15 mm this synthetic sensor reaches, because it was measured on a Gazebo depth
camera), the decision limit is $0.11 - 2(0.0034) = 0.1032$ m.

Worked example with this task's numbers. Heights are drawn uniformly on $[0.04, 0.15]$ m, so a fraction
$(0.1032 - 0.04)/0.11 = 0.575$ is accepted, expected 5.7 of 10; the fraction between 0.1032 and 0.110 m, refused though the plain
rule accepts it, is $0.0068/0.11 = 6.2\,\%$, expected 0.6 disagreement in ten. Seed 1001 is that case: the step is 107 mm, the
cloud gives 106.6 mm, $106.6 + 6.8 = 113.4 > 110$ mm, refused. The binomial chance of 9 or more accepted in ten is 3.3 %
at $p = 0.575$, so my held-out draw was lucky for `n_attempted`, and by the same arithmetic the tuning draw (one of three in the band)
was unlucky for it. The probability of at least 3 accepted in ten is 98 %.

The edge. `detect_step` returns the edge as a signed distance `offset` along the unit normal with angle `yaw`; the edge $x$ in the
start frame is $x_{sense} + \text{offset}/\cos(\text{yaw})$ with $x_{sense} = -0.6$ m. The crawl stops $D_{stop} = 80$ mm before the
edge and has a 40 mm foothold margin, so an edge error of 20 mm uses half of that margin; 11.05 tested edge belief errors of 50
and 70 mm.

### Execution
```bash
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI14 --split tuning
.venv-modules/bin/python tasks/s15_terrain-interaction/run.py TI14 --split heldout     # 648 s wall for ten seeds
```

Per seed: draw $h$ and the edge from `default_rng(seed)`, cast the rays, detect, classify, and if traversable run the crawl in the
true scene with the plan made from the perceived $\hat h$ and edge. A refused step is never attempted. Wall time is dominated by
the nine crawls, about 70 s each.

### Demonstration
`figures/TI14_cloud_s1001.png`: side view of the cloud of the refused 107 mm step (192 of the 2000 points lie within 5 cm of the
mid-line) with the fitted step (106.6 mm at 0.471 m, true 107 mm at 0.471 m) and the two limits. The points on the riser show that
the camera sees the face, which is how the edge is located. `figures/TI14_heldout.png`: height error against true height for all ten
seeds. `media/TI14_climb_s1000.mp4`: seed 1000, 97 mm step at 0.506 m, perceived 96.8 mm, climbed at 5x, 13 s (script `TI14_video.py`). The first render attempt on DISPLAY :1 produced no file because that display had disappeared (only :0 was left in /tmp/.X11-unix); on :0 it rendered.

### Measurement
Held-out seeds 1000 to 1009, run once (`results/TI14.json`): detection_rate 1, height_error_max 0.373 mm, edge_error_max 0.93 mm,
n_attempted 9, n_unsafe 0, climb_success_rate 1 (9 of 9), agree_rate 0.9. Tuning seeds 0 to 2 (`results/TI14-tuning.json`):
n_attempted 2 and agree_rate 0.667 fail on the sample (seed 0 drew 110 mm, in the refused band), the other five checks pass. Probe
outside the acceptance run (`results/TI14_probe.json`): 0.12 to 0.15 m refused four times of four; the 0.103 m step accepted and
climbed.

### Acceptance
Seven checks, thresholds fixed before the first held-out run: detection_rate 1.0, height error at most 5 mm, edge error at most
20 mm, n_unsafe 0, n_attempted at least 3, climb success at least 0.9, agreement with $h \le 0.11$ m at least 0.8. All seven
pass on the held-out seeds, so the task is verified. Note what each threshold can and cannot show. The error thresholds are 13 and 21
times the measured worst values, which says the synthetic sensor is not the limit; they would only bind with a biased sensor. The
`n_unsafe = 0` check is meaningful only if a step near the limit is attempted, and the draws did not reach 110 to 150 mm, which is why
I ran the probe.

### Failure analysis
What failed on the way, and what could. (1) On the tuning seeds the task showed "fail" because seed 0 drew 110 mm: the rule is
conservative by $2\sigma_h = 6.8$ mm, so about 6 % of draws are refused although legal, and with three seeds one such draw breaks two
checks. Larger samples fix this; moving the thresholds would hide the conservatism, so I did not. (2) The mistake a reader can make
is to quote $\sigma_h = 3.4$ mm as the accuracy of this sensor: here the plane fit reaches 0.15 mm, the 3.4 mm is the Gazebo depth
camera's figure from 11.02, and the margin covers the bias that a real camera pose error would add. (3) A step within about 0.01 m
below 0.11 m is accepted only if $\hat h \le 0.1032$ m, so the largest step ever attempted is about 0.103 m; the climbing of the
0.104 to 0.110 m band is therefore not demonstrated by this task. (4) The riser must be in view: the camera is 0.8 m from a step edge at 0.5 m, so the riser of a step of height $h$ is hit by rays with
depression between $\arctan((0.32 - h)/0.8)$ and $\arctan(0.32/0.8) = 21.8^\circ$, for $h = 0.15$ m that is 12 to 22 degrees, inside the
$-30$ to $-4$ degree fan. A fan that started at $-15^\circ$ would lose the lower riser and `detect_step` would fall back to the near
boundary of the top. The floor plane needs at least 50 points within 8 mm of the floor.

### Next task
Stage 10 (autonomous navigation) calls this decision when a route crosses a step.
