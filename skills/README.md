# Skills: the motion laboratory and the skill contract

A skill is a movement the robot can be asked to perform again tomorrow, by another program, from a slightly different start,
and that either finishes or stops safely. This chapter turns "make the Go2 crouch" into that kind of object. The method is the
same for a crouch, a wave, a step-up or a recovery from a fall:

```
author  ->  check feasibility  ->  preview  ->  execute with feedback  ->  evaluate on held-out conditions  ->  save
```

The package `skills/motionlab/` implements each arrow on top of the modules: kinematics and IK from module 04, dynamics from
module 05, contact detection from module 06, joint control from module 07, the support polygon and the ground-reaction-force
(GRF) QP from module 08, gait control from module 09 and attitude from module 11. It writes no kinematics or controller of its
own. The worked example, task EX01 (crouch and rise), is in [`stage_template/`](stage_template/README.md), which is also the
template for the new task stages 12 to 15 of [`curriculum/skills-spec.md`](../curriculum/skills-spec.md).

## Prerequisites

- [Module 04](../modules/m04_kinematics/README.md): leg FK, Jacobian, closed-form IK, workspace boundary.
- [Module 07](../modules/m07_control/README.md): joint PD, stance computed torque (`STANCE_CT`, wn = 20 rad/s, zeta = 1).
- [Module 08](../modules/m08_balance/README.md): CoM, support polygon margin, GRF QP with friction pyramid and torque rows.
- Maths: polynomials, the chain rule, a 3 x 3 SVD.

## 1. The skill contract

| Part | Question it answers | In code (`motionlab.Skill`) |
|---|---|---|
| precondition | May the skill start from this state? | `precondition(m, d) -> (ok, reason)`; `standing` = four feet above 12 N, tilt below 5 deg, base still |
| objective | What should happen? | `plan(m, d) -> Traj`, built from the measured start state, or `None` with `duration` for a timed controller |
| controller | Which law makes it happen? | factory `controller(m, ref) -> ctrl(m, d)`: `joint_ct`, `joint_pdg` (module 07), `balance_hold` (08), `locomotion` (09) |
| termination | When is it done? | default: reference finished and every joint within `tol` = 0.03 rad and below 0.5 rad/s; `timeout` after the reference ends |
| safety | When must it stop, and how? | `Safety`: estimated tilt, base height, non-foot floor contact, joint speed; on violation the runner switches to module 08 balance (four feet down) or a joint hold and reports `aborted` |
| metrics | How well did it go? | joint and foot tracking error, jerk, completion time, falls, tilt, contact consistency, energy, peak torque, foot slip; for a timed controller (`plan=None`) tracking, jerk, contact consistency and slip are `None`, since there is no reference and the feet step by design |

`run_skill(m, d, skill)` returns one of `success`, `infeasible`, `precondition_failed`, `aborted`, `cancelled`, `timeout`,
with the reason, the log and the metrics. A skill that cannot start or would break a limit says so before anything moves.

## 2. The method, step by step, with the calls a task author makes

| Step | Call | Notes |
|---|---|---|
| author | `keyframes`, `interpolate`, `hold`, `capture`, `edit`, `save_keyframes` / `load_keyframes` | joint space |
| | `line`, `circle`, `figure_eight`, `heart`, `parametric` + `foot_paths(m, q, {leg: curve}, T)` | Cartesian, module 04 IK, legs synchronised on one clock |
| | `body_shift(m, q, [(displacement, T), ...])` | body moves, feet planted |
| | `com_offset(m, q, lift, margin)`; skill `com_shift(lift)` | the body displacement that puts the CoM `margin` inside the other feet's triangle; run it before lifting a foot |
| | `mirror`, `mirror_curve`, `blend(a, b, overlap)`, `traj.scaled(k)`, `traj.then(other)`, `min_duration` | |
| check | `check(m, d, traj)` | joint limits, speed, reachability, stance slip, touchdown height, self-collision, body-floor contact, CoM margin, GRF, torque |
| preview | `preview(m, report, 'x.mp4')` | renders the checked kinematic sweep, no physics |
| execute | `run_skill(m, d, skill, rec, monitor=at((t, 'pause'), (t, 'resume'), (t, 'cancel')))` | `Player` gives pause and resume |
| compose | `sequence(m, d, [s1, s2], recover=return_to_stand())` | stops at the first failure; recovers after abort or cancel |
| timed | `Skill(name, None, locomotion('trot', (vx, vy, wz)), duration=T)` | module 09 gait for T seconds; success = no abort |
| evaluate | `evaluate(skill, entry, 'tuning' or 'heldout')`, `judge`, `freeze` | perturbed starts from `perturbed_start(seed)` |
| save | `save_skill(spec, result)`, `load_skill(name)`, `build(spec)` | only skills verified on held-out seeds are saved to `library/` |

A skill saved in the library is data, not code (`library/crouch_and_rise.json`):

```json
{"name": "crouch_and_rise", "kind": "body", "interp": "quintic",
 "moves": [[[0, 0, -0.10], 1.2], [[0, 0, -0.10], 0.3], [[0, 0, 0], 1.2]],
 "controller": {"type": "joint_ct", "wn": 20.0, "zeta": 1.0}, "precondition": "standing", ...}
```

`kind` is `keyframes` (named joint frames and moves), `body` (body displacements with the feet planted) or `samples` (any
trajectory, for example a Cartesian gesture after IK, with a quintic approach from the measured posture).

## 3. Theory

### 3.1 Time scaling: separate the path from the clock

Intuition: a movement is a path (where the joints go) and a clock (how fast you move along it). Keep them apart and you can
make any movement slower or faster without re-authoring it, and you can say in advance what that does to speed, acceleration
and torque.

Write a rest-to-rest joint move from $q_0$ to $q_1$ in $T$ seconds as

$$
q(t) = q_0 + s(\tau)\,\Delta q, \qquad \tau = t/T \in [0,1], \qquad \Delta q = q_1 - q_0 ,
$$

with a scalar time scaling $s(\tau)$, $s(0)=0$, $s(1)=1$. By the chain rule, with $s' = ds/d\tau$:

$$
\dot q = \frac{s'(\tau)}{T}\,\Delta q, \qquad \ddot q = \frac{s''(\tau)}{T^2}\,\Delta q, \qquad \dddot q = \frac{s'''(\tau)}{T^3}\,\Delta q .
$$

Units check: $\Delta q$ in rad, $T$ in s, so $\dot q$ in rad/s, $\ddot q$ in rad/s². The direction of motion in joint space is
fixed ($\Delta q$); only the speed along it changes. Every joint arrives at the same time.

**Cubic.** Ask for rest at both ends: $s'(0)=s'(1)=0$. Four conditions fix four coefficients of
$s = a_0 + a_1\tau + a_2\tau^2 + a_3\tau^3$:

$$
s(0)=0 \Rightarrow a_0=0,\quad s'(0)=0 \Rightarrow a_1=0,\quad s(1)=1 \Rightarrow a_2+a_3=1,\quad s'(1)=0 \Rightarrow 2a_2+3a_3=0,
$$

so $a_3=-2$, $a_2=3$:

$$
s_3(\tau) = 3\tau^2 - 2\tau^3,\qquad s_3' = 6\tau(1-\tau),\qquad s_3'' = 6 - 12\tau .
$$

The velocity peaks at $\tau = 1/2$ with $s_3' = 1.5$. The acceleration is $\pm 6$ at the ends, and it was 0 just before the
start: the cubic asks for an acceleration step, so an infinite jerk, at both ends (figure below, third panel).

**Quintic.** Add zero acceleration at both ends, six conditions on $s = \sum_{k=0}^{5} a_k \tau^k$. At $\tau=0$ they give
$a_0=a_1=a_2=0$. At $\tau = 1$:

$$
\begin{aligned}
a_3 + a_4 + a_5 &= 1 &&\text{(i) position}\\
3a_3 + 4a_4 + 5a_5 &= 0 &&\text{(ii) velocity}\\
6a_3 + 12a_4 + 20a_5 &= 0 &&\text{(iii) acceleration}
\end{aligned}
$$

(iii)/2 − (ii) gives $2a_4 + 5a_5 = 0$; (ii) − 3 (i) gives $a_4 + 2a_5 = -3$. Then $a_4 = -3 - 2a_5$,
$2(-3-2a_5) + 5a_5 = 0$, so $a_5 = 6$, $a_4 = -15$, $a_3 = 10$:

$$
s_5(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5,\quad s_5' = 30\tau^2(1-\tau)^2,\quad s_5'' = 60\,\tau(1-\tau)(1-2\tau),\quad s_5''' = 60(1 - 6\tau + 6\tau^2).
$$

The velocity peaks at $\tau = 1/2$: $s_5' = 30/16 = 1.875$. The acceleration peaks where $s_5'''=0$,
$\tau = (3 \mp \sqrt3)/6$; there $\tau(1-\tau) = 1/6$ and $|1-2\tau| = 1/\sqrt3$, so $|s_5''|_{\max} = 10/\sqrt3 \approx 5.774$.
The jerk is finite everywhere and the move starts and ends with zero acceleration. This is the minimum-jerk profile of Flash
and Hogan for a rest-to-rest move, and the same polynomial as `sim.min_jerk`. `test_closed_forms_solve_the_boundary_value_problems`
solves both linear systems numerically and checks the coefficients.

**Changing the duration.** Replace $T$ by $kT$ (`traj.scaled(k)`): positions along the path are unchanged, velocities scale
by $1/k$, accelerations by $1/k^2$. In the rigid-body equation $\tau = M(q)\ddot q + h(q, \dot q) + g(q)$ the gravity part is
unchanged, the Coriolis part scales by $1/k^2$ and the inertial part by $1/k^2$. A movement twice as fast needs four times the
inertial torque, and the speed limit is reached last: the shortest $T$ allowed by speed alone is

$$
T_{\min,\text{speed}} = \max_j \frac{1.875\,|\Delta q_j|}{\dot q_{j,\max}} \quad\text{(quintic)},
$$

`min_duration()`. The next section shows that for the crouch another limit binds long before this one.

**The contact limit on a fast crouch.** The feet can push on the floor but not pull. Summing the vertical forces on the whole
robot, $\sum_i f_{z,i} = m(g + \ddot c_z) \ge 0$, so the CoM may not fall faster than gravity: $\ddot c_z \ge -g$. A quintic
descent of the CoM by $\Delta c$ has $\ddot c_{z,\min} = -5.774\,\Delta c / T^2$, so

$$
T \ge \sqrt{\frac{5.774\,\Delta c}{g}} .
$$

### 3.2 Playback with pause and resume

A `Player` runs the trajectory on its own clock $\sigma$ (trajectory time) that advances at a rate $r(t) \in [0,1]$,
$\dot\sigma = r$. The reference and its derivatives follow by the chain rule:

$$
q_{\text{ref}} = q(\sigma),\qquad \dot q_{\text{ref}} = r\,q'(\sigma),\qquad \ddot q_{\text{ref}} = r^2 q''(\sigma) + \dot r\, q'(\sigma).
$$

`pause(t)` moves $r$ from its current value to 0 along a quintic over `ramp` = 0.25 s, `resume(t)` back to 1. Setting $r=0$
instantly would make $\dot q_{\text{ref}}$ jump from $q'(\sigma)$ to 0; the controller would then see a velocity step and
answer with a torque spike of $k_d$ times that step.

### 3.3 Blending

To join movement $a$ to movement $b$ without stopping, overlap the last $T_b$ seconds of $a$ with the first $T_b$ of $b$ and
mix with a weight $w(\tau)$, $\tau$ running from 0 to 1 over the overlap:

$$
q = (1-w)\,q_a + w\,q_b,\quad
\dot q = (1-w)\dot q_a + w\dot q_b + \dot w\,(q_b - q_a),\quad
\ddot q = (1-w)\ddot q_a + w\ddot q_b + 2\dot w(\dot q_b - \dot q_a) + \ddot w\,(q_b - q_a),
$$

with $\dot w = s'(\tau)/T_b$, $\ddot w = s''(\tau)/T_b^2$. With the quintic $s$, $w$, $\dot w$ and $\ddot w$ vanish at both
ends of the overlap, so the blend is as smooth as its inputs, even when $b$ does not start where $a$ ends
(`test_blend_is_continuous`, 0.05 rad gap).

### 3.4 Where is the body during a planned motion?

A joint trajectory says nothing about the base. With three or more feet planted, the base pose is whatever keeps them where
they are: find $(R, p)$ minimising $\sum_{i \in \text{stance}} \| R f_i(q) + p - P_i \|^2$, with $f_i(q)$ the base-frame foot
(module 04 FK) and $P_i$ its world position. This is the Umeyama/Kabsch problem: centre both point sets, take the SVD of their
cross-covariance $U\Sigma V^\top$, $R = U\,\mathrm{diag}(1,1,\det UV^\top)\,V^\top$, $p = \bar P - R\bar f$ (module 11's
`umeyama`). If the residual is not zero, the stance feet must move relative to each other: the plan requires a slip. The
check reports the largest residual as `stance_slip` and rejects above 5 mm.

## 4. Worked example on the Go2: crouch and rise (task EX01)

Seed 0 of the tuning set: friction scaled by 0.818, payload 0.405 kg, mass 15.61 kg, standing joint angles offset by
N(0, 0.03 rad). The skill lowers the body 0.10 m with the feet planted (`body_shift`), holds 0.3 s, rises; each move 1.2 s,
quintic.

Front-left leg in the plan, start to bottom: thigh 0.9038 → 1.1782 rad, knee −1.8094 → −2.3538 rad, so $\Delta q_\text{knee} =
-0.544$ rad. The quintic formulas predict a peak knee speed $1.875 \times 0.544 / 1.2 = 0.851$ rad/s and a peak knee
acceleration $5.774 \times 0.544 / 1.2^2 = 2.18$ rad/s². The plan has 0.848 rad/s and 2.30 rad/s²: the plan is a straight
line of the feet in the base frame, converted by IK, so in joint space it is close to, but not exactly, a scaled quintic.
The knee's speed limit is 20.06 rad/s (URDF, module 04 `QD_MAX`), so the plan uses 0.043 of it, which is what `check` reports
as `joint_speed`. By speed alone the move could take 0.052 s (`min_duration`).

The contact limit is tighter. In the plan the CoM drops by $\Delta c = 0.0926$ m (less than the 0.100 m of the base, because the
legs fold under it), so $T \ge \sqrt{5.774 \times 0.0926 / 9.81} = 0.233$ s, or 0.231 s with the check's 2 % tolerance on the
wrench residual. Bisecting the time scale on `check` found the fastest accepted move at 0.231 s, rejected below it by `grf`:
the derivation and the GRF QP agree to the millisecond.

The whole report of the nominal plan: joint-limit margin 0.334 rad, joint speed 0.043, stance slip 4e-8 m, no self or
floor contact, CoM margin 0.135 m, GRF residual 0.0003, torque 0.18 of the actuator limit (module 07 inverse dynamics with
the four feet held).

![The three time scalings for the Go2 knee in the crouch](figures/time_scaling.png)

*The knee in the crouch (−0.544 rad in 1.2 s) under the three time scalings. Linear: velocity steps, so acceleration
impulses. Cubic: acceleration steps of ±2.27 rad/s² at both ends. Quintic: everything continuous up to the jerk.
`python skills/time_scaling_figure.py`.*

### Second worked example: lift the front-left foot 4 cm (foot paths)

Take one leg off a four-legged table and it stands only if its centre of mass is over the triangle of the three legs left. A
Go2 standing square has its CoM near the middle of the rectangle of its feet, which lies on the diagonal FR–RL. Lift FL and
the CoM sits on an edge of the new triangle with zero margin, so the body first has to move toward the three feet that stay,
with all four still planted.

**Margin and the shift it needs.** Let the binding edge run from foot $a$ to foot $b$ (ground projections, counter-clockwise
polygon), $e = (b - a)/\|b - a\|$, and $n = (-e_y, e_x)$ its unit inward normal. The margin of the CoM projection $c$ to that
edge is the signed distance (module 08 `margin` takes the minimum over the edges)

$$\mathrm{margin} = n^\top (c - a).$$

Move the body by $s\,u$, with $u$ a horizontal unit vector and $s$ in metres, feet planted. The base and everything rigid with
it moves by $s\,u$, the feet do not move, the thighs and calves move by something in between, so the CoM moves by
$\Delta c = \kappa\, s\, u$ with $0 < \kappa < 1$ (the mass-weighted share of the shift). With $a$ fixed,

$$\mathrm{margin}(s) = \mathrm{margin}_0 + \kappa\, s\, n^\top u
\quad\Rightarrow\quad
s = \frac{\mathrm{margin}^* - \mathrm{margin}_0}{\kappa\, n^\top u},$$

metres on both sides ($\kappa$ and $n^\top u$ are dimensionless). Assumptions: the same edge binds over the whole shift,
$\kappa$ is constant over a few centimetres, and the base frame is level (the `standing` precondition allows 5 deg). `com_offset`
does not use this formula: it bisects the exact margin, module 08 `com` over the IK posture, along $u$ = from the CoM to the
centroid of the three feet that stay down (the direction module 09 uses before its one-leg lift). The formula checks it.

**Numbers, tuning seed 0** (payload 0.405 kg, mass 15.61 kg), base frame, from the measured posture `d.qpos[7:19]` after
`perturbed_start(0)`. CoM (−1.3, 0.0) mm. Feet FR (177.6, −136.8), RL (−181.5, 135.1), RR (−175.9, −139.9) mm. The binding
edge is FR–RL, $n = (-0.604, -0.797)$, $\mathrm{margin}_0 = -1.1$ mm: the CoM is just outside the triangle. The centroid of
the three feet is (−60.0, −47.2) mm, 75.3 mm away, so $u = (-0.779, -0.627)$ and $n^\top u = 0.970$. Moving the body 45.9 mm
along $u$ moved the CoM 42.4 mm, $\kappa = 0.924$ (the legs are 8.29 kg of the 15.61 kg, and most of each leg's mass is in
the hip and thigh, which travel with the body). For $\mathrm{margin}^* = 40$ mm:

$$s = \frac{0.040 - (-0.0011)}{0.924 \times 0.970} = 0.0459\ \text{m},$$

the bisection's answer, displacement (−35.7, −28.8, 0) mm.

**The code.**

```python
m, d, _ = ml.perturbed_start(0)
FL_UP = (False, True, True, True)                  # stance of FL, FR, RL, RR while FL is in the air

def lift_fl(m, d, h=0.04, T=0.8):
    q = d.qpos[7:19].copy()                        # the measured posture, not sim.Q_STAND
    f = ml.legs(m)[0].fk(q[:3])                    # FL foot in the base frame (module 04 FK)
    up = ml.foot_paths(m, q, {'FL': ml.line(f, f + [0, 0, h])}, T)          # legs in the dict are swing by default
    down = ml.foot_paths(m, up.q[-1], {'FL': ml.line(f + [0, 0, h], f)}, T)
    return up.then(ml.hold(up.q[-1], 0.5, FL_UP)).then(down).then(ml.hold(down.q[-1], 0.3))   # hold() defaults to 4 down

rs = ml.sequence(m, d, [ml.com_shift('FL'), ml.Skill('lift_FL', lift_fl), ml.return_to_stand()])
```

`com_shift('FL')` is a skill (`body_shift` by `com_offset` from the measured start); `lift_FL` plans from wherever the shift
left the robot; `return_to_stand` moves the body back over the nominal feet. For a circle instead of a lift, replace `up`
with `ml.foot_paths(m, q, {'FL': ml.circle(f, 0.02)}, T)`: `circle` starts at the point it is given, and `foot_paths` raises
if a curve starts more than 1 mm from the foot. What I measured (`test_single_foot_lift_needs_com_shift` runs seed 0):

| Skill | Seed 0 | Seed 1 |
|---|---|---|
| `lift_FL` alone | `infeasible`, `com_margin` −3.7 mm | |
| `com_shift_FL` | success, 1.00 s, foot slip 3.0 mm | success, 1.00 s, foot slip 2.8 mm |
| `lift_FL`, checked CoM margin | 37.2 mm | 40.7 mm |
| `lift_FL` | success, 2.40 s, contact consistency 1.000, slip 0.3 mm, foot RMS 5.0 mm, peak torque 0.26, tilt 0.73 deg | success, 2.40 s, 1.000, 0.3 mm, 4.9 mm, 0.30, 1.14 deg |
| `return_to_stand` | success, 1.50 s | success, 1.50 s |

The check's margin (37.2 mm on seed 0) is below the 40 mm `com_offset` aimed for because the check works in the world frame
with the base pose fitted to the stance feet (the start is tilted by the joint offsets) and with the foot-sphere centres from
MuJoCo; `com_offset` works in the level base frame from module 04 FK. The `com_margin` limit is 20 mm, so the 40 mm target
leaves room for that difference. Contact consistency 1.000 says module 06's detector saw FL leave the floor and come back
when the plan said so.

## 5. Results: held-out evaluation of EX01

Thresholds, seeds and perturbations were written in `stage_template/acceptance.json` before the held-out run and frozen by it
together with `task_EX01.py` (`acceptance.lock.json`, hash 877fc4dca193de28). Held-out seeds 1000 to 1009: friction scale
0.50 to 0.81, payload 0.02 to 1.40 kg. Worst seed per check, from `stage_template/results/EX01.json`:

| Check | Measured (worst of 10) | Acceptance | Key |
|---|---|---|---|
| skills that succeeded | 10 / 10 | all | `success_rate` |
| falls | 0 | 0 | `n_falls` |
| joint RMS tracking error | 0.0083 rad | ≤ 0.02 rad | `joint_rms_error_rad` |
| foot RMS tracking error (base frame) | 2.6 mm | ≤ 10 mm | `foot_rms_error_m` |
| body drop reached | 0.0994 m | ≥ 0.090 m | `min_drop_m` |
| return height error | 1.6 mm | ≤ 5 mm | `max_return_error_m` |
| max tilt (start included) | 2.53 deg | ≤ 3.0 deg | `max_tilt_deg` |
| contact consistency (module 06 detector vs plan) | 1.000 | ≥ 0.99 | `contact_consistency` |
| completion time | 2.70 s | ≤ 3.2 s | `completion_s` |
| peak torque / limit | 0.241 | ≤ 0.6 | `peak_torque_frac` |
| max foot slip | 4.9 mm | ≤ 8 mm | `max_foot_slip_m` |
| 12.5 x faster plan rejected before motion | yes (`grf` 4.1, `torque` 1.30) | yes | `too_fast_rejected` |
| 0.20 m drop rejected before motion | yes (`reachable` 23 mm, `body_ground`, `torque` 1.09) | yes | `too_deep_rejected` |

![EX01 on the ten held-out seeds](stage_template/figures/EX01_crouch_and_rise.png)

*Left: base height, measured (grey) and planned (amber dashed), ten held-out seeds. Middle: measured minus planned height.
Right: each seed's value divided by its threshold.*

[![Held-out seed 1000](stage_template/media/EX01_crouch_and_rise.png)](stage_template/media/EX01_crouch_and_rise.mp4)

[video: held-out seed 1000, contact forces drawn](stage_template/media/EX01_crouch_and_rise.mp4)

## 6. What I observed while building this

- **Joint keyframes slid the feet.** My first crouch was two joint keyframes, `Q_STAND` and (0, 1.25, −2.5) per leg, quintic.
  On the nominal start it passed every check. On tuning seed 0 the check rejected it with `stance_slip` = 20.0 mm: the
  start posture carries 0.03 rad joint offsets, and a straight joint-space line from a perturbed posture to a nominal one
  moves the feet relative to each other. I rewrote the crouch as a body displacement with the feet planted (`body_shift`);
  the residual dropped to 4e-8 m. For any motion with feet on the ground, author the feet, not the joints.
- **The ±1.5 mm height error is joint friction.** The middle panel of the figure shows the base 1.5 mm above the plan while
  descending and holding, and 1.5 mm below while rising. The sign follows the direction of motion, which pointed at Coulomb
  friction. With `m.dof_frictionloss` set from 0.2 N m to 0 (seed 0) the largest height error fell from 1.62 mm to 0.59 mm
  and the joint RMS error from 0.0061 to 0.0024 rad. Raising wn from 20 to 40 rad/s gave 0.36 mm; lowering it to 10 rad/s gave
  6.7 mm and the skill ended in `timeout`, because the joints stayed outside the 0.03 rad arrival tolerance for the full
  second after the reference. The termination tolerance and the controller's friction band must be chosen together.
- **The checker's limit is a little conservative, not wrong.** I ran the crouch in MuJoCo with the check disabled at three
  speeds (seed 0). At the fastest accepted move, 0.231 s: success, peak torque 0.53 of the limit, slip 4.4 mm. At 0.185 s
  (rejected): still success, slip 9.8 mm, peak torque 0.67. At 0.138 s: `timeout`, slip 19 mm, peak torque 0.98. The robot
  survives a little beyond the quasi-static limit because the feet unload briefly instead of pulling; the slip shows the
  price.
- **The 4.9 mm foot slip is rolling.** It does not change with the controller (4.5 to 4.9 mm for wn = 10, 20, 40). The calf
  pitches by 0.27 rad during the crouch; a 22 mm sphere rolling without slip moves its centre by $0.022 \times 0.27 = 5.9$ mm,
  the same order as measured. This is why the slip threshold is 8 mm and not 1 mm.
- **Pause and cancel.** Pausing at 0.6 s and resuming at 1.4 s (seed 5) completed in 3.50 s, the plan plus the 0.8 s pause.
  Cancelling at 0.8 s with the body half lowered, then running `return_to_stand` (a `body_shift` back to the nominal mean foot
  height) succeeded. My first `return_to_stand` interpolated the joints back to `Q_STAND` and was rejected by `stance_slip`,
  the same lesson as the first bullet.
- **Measured jerk is 25 to 35 % above the reference.** Over the held-out seeds the RMS joint jerk of the measured angles was
  6.2 to 6.7 rad/s³ against 4.95 to 5.21 rad/s³ for the reference (per-seed values in `results/EX01.json`). Feedback adds
  high-frequency content; compare jerk to the reference's, not to zero.
- **Predicted torque is a lower bound.** The check predicted 0.18 of the limit, the runs peaked at 0.24: the prediction has no
  feedback torque and no friction.
- **A foot path from `Q_STAND` slid the planted feet.** My first 4 cm FL lift on seed 0 started from `sim.Q_STAND`: rejected
  with `stance_slip` 20.9 mm and `com_margin` 0.1 mm. The robot stands at `d.qpos[7:19]`, with the 0.03 rad offsets; FK of
  `Q_STAND` puts the three planted feet where they are not. From the measured posture the slip was 0.0 mm and only
  `com_margin` failed (−3.7 mm), which `com_shift` fixes (section 4).
- **A hold after the lift planted the foot in the air.** `up.then(ml.hold(up.q[-1], 0.5))`, with `hold` at its default of four
  feet down, passed `stance_slip`, because the check fixes a foot that touches down at the place it lands, and that place was
  40 mm above the floor. The `touchdown` check measures the height of a foot at the sample where the plan turns it from swing
  to stance and rejects this plan with 40 mm.
- **A trot is not a slip.** `Skill('trot', None, locomotion('trot', (0.2, 0, 0)), duration=3.0)` on seed 0: success, no fall,
  the base moved 0.571 m and each foot 0.55 to 0.58 m from where it started. The slip metric measures that distance for every
  foot planned down, and a timed skill has no plan, so it would report walking as slip; the joint error would compare the
  joints with themselves (the reference of a timed skill is the measured posture) and the jerk with itself. These metrics are
  `None` for a timed skill. Tilt (4.63 deg), peak torque (0.56), energy (557 J) and falls still apply (`test_locomotion_timed_skill`).

## 7. Pitfalls and checks

- **Start the curve at the foot.** `foot_paths` raises if a curve starts more than 1 mm from the current foot. A curve that
  starts elsewhere makes the IK jump in one 2 ms sample, which the speed check would then report as a 100x violation with a
  confusing time stamp. Prepend `line(current_foot, curve_start)`.
- **Mirror means negate the hip only.** The hip axes are along x; reflecting y → −y reverses rotations about x and leaves
  rotations about y unchanged, so thigh and knee keep their sign (`test_mirror_is_the_sagittal_reflection`, 1e-12 m). Front
  to back is not a mirror: the Go2's knees all bend backwards.
- **A cubic is not "smooth enough" for a heavy leg.** Its acceleration steps at both ends (figure). With a PD or computed
  torque controller the step appears as a torque step of $M \ddot q$; with the crouch numbers, 2.27 rad/s² at the knee.
- **Scale the clock, not the gains.** If a motion saturates, slow it with `scaled(k)` and re-check: inertial torque falls as
  $1/k^2$. Raising gains does not reduce the torque the motion needs.
- **Friction in the check is the model's.** `Limits.from_model` reads the foot and floor friction of the model you pass
  (MuJoCo combines a pair by the maximum) and uses the inscribed pyramid $\mu/\sqrt2$. A held-out seed with friction scaled by
  0.5 is checked with 0.28, not with the nominal 0.57.
- **The check is quasi-static for the base.** It ignores the rate of change of angular momentum and the base velocity in the
  torque prediction. Good for posture skills; a spin or a jump needs those terms (`ponytail:` comment in `feasibility.py`).
- **Start a foot path from the measured posture, and set the stance of every segment.** Pass `d.qpos[7:19]`, never
  `sim.Q_STAND`: FK of a posture the robot is not in puts the planted feet in the wrong place (20.9 mm `stance_slip` on seed
  0, section 6). `foot_paths` marks the legs it moves as swing (`stance=None`); pass `stance=(True,) * 4` when a moved foot
  stays down, as `body_shift` does. `interpolate`, `hold` and `keyframes` default to four feet down: a hold while FL is up
  needs `stance=(False, True, True, True)`, or `touchdown` rejects it. Lift a foot only after `com_shift(leg)` (or a
  `body_shift` by `com_offset`); the worked example is in section 4.
- **Healthy run, quick look.** `contact_consistency` 1.0 for a four-foot skill, `max_foot_slip_m` a few mm, peak torque well
  under 1, and a height error that tracks the motion direction at the friction-band level. A slip that grows with speed means
  the plan is asking for more than friction; a tilt that grows during a symmetric posture means a foot lost contact.

## 8. Held-out protocol

Tuning seeds are for development; run them as often as needed (`--split tuning`, writes `results/<id>-tuning.json`, status
`tuning-pass` or `tuning-fail`, never `verified`). Held-out seeds are run for acceptance (`--split heldout`). The first
held-out run hashes the task's checks, seeds and conditions and the bytes of `task_<id>.py` (the skill spec, gains,
tolerances, safety limits and the code that computes the measured values) into `acceptance.lock.json`. A later held-out run
with a different hash raises `ProtocolError` until `"changes"` in `acceptance.json` holds an entry naming the task and the
frozen hash, with a reason:

```json
{"id": "EX01", "old_hash": "467acc1efd0d3658", "date": "2026-11-30", "change": "old and new values", "reason": "why"}
```

The runner then stores that entry in the lock with the new hash and the previous lock record, so the lock holds every frozen
version. An entry names one hash, so it allows one re-freeze. Deleting a lock entry does not reopen a task: when
`results/<id>.json` exists, its `acceptance_hash` counts as frozen. The stage test checks that each held-out result's hash
equals the lock and the current files, and that every re-freeze in the lock cites an entry of `changes`. The hash covers the
task file only; a helper module the task imports from elsewhere is not covered, so keep what decides the result in
`task_<id>.py`. Seeds overlapping between the splits are refused. A check passes only if the worst seed passes, so one bad seed fails the
task. Each seed builds a fresh model with its own perturbation (`perturbed_start`): friction scale, payload on the base,
joint offsets of the standing posture, then 0.5 s of module 07 stance computed torque.

## 9. Stage template

`stage_template/` is copied to `tasks/s12_<name>/` (and 13, 14, 15) to start a new stage:

```
tasks/s12_<name>/
  README.md             one section per task, the 10 headings of curriculum/spec.md
  acceptance.json       per task: checks, tuning_seeds, heldout_seeds, conditions, basis; "changes" log
  acceptance.lock.json  written by the held-out runs, never by hand; a re-freeze keeps the changes entry that allowed it
  run.py                python run.py <id>|all [--split tuning|heldout] [--video] -> motionlab.stage_main
  task_<id>.py          one file per task: run(args) -> {'measured', 'per_seed', 'outputs', 'skill_spec'}
  results/<id>.json     held-out result: status, checks, measured, per-seed metrics, hash, command, load
  figures/  media/
  tests/test_stage_template.py   every id has a task file; seeds disjoint; results re-judge; held-out hash = lock = files;
                                 every re-freeze cites a changes entry
```

`args` carries `id`, `split`, `video`, `entry` (the task's acceptance entry), `stage`, `figures`, `media`. When a held-out run
is `verified` and the task returned `skill_spec`, the runner saves it to `skills/library/`.

## 10. Running it

```bash
.venv-modules/bin/python -m pytest -q skills                                          # 31 tests, about 27 s
.venv-modules/bin/python skills/stage_template/run.py EX01 --split tuning             # 3 seeds, about 17 s
DISPLAY=:1 MUJOCO_GL=glfw flock /tmp/go2_render.lock \
  .venv-modules/bin/python skills/stage_template/run.py EX01 --split heldout --video   # 10 seeds, figure, video, library
.venv-modules/bin/python skills/time_scaling_figure.py
```

## 11. Limits and what comes next

- The runner reads joint encoders, foot forces and an ideal gyro; height and floor contact for the aborts come from MuJoCo
  truth. Module 11's InEKF can replace the truth height when a skill must run without it.
- `joint_ct` holds the planned stance feet still but does not regulate the CoM. Skills with fewer than four feet down (lift a
  leg, wave, the heart gesture) run after `com_shift(leg)`, a kinematic body shift computed once from the measured posture
  (section 4; `test_each_check_rejects` shows a front-foot lift without it rejected with 0.5 mm margin). Nothing corrects
  the CoM during the lift if the payload moves or the robot is pushed; module 09's `Locomotion.xy_offset`, which regulates
  the CoM in closed loop during its own one-leg lift, is the controller for a lift that must reject pushes.
- Contact-rich skills (self-righting, climbing) need a contact-aware state machine on top of `sequence`; trajectory
  optimisation and learned policies plug in as a `plan` or a `controller` factory without changing the contract.

## References

- K. M. Lynch and F. C. Park, *Modern Robotics*, Cambridge University Press, 2017, Section 9.2 (time scaling, cubic and quintic
  polynomials).
- T. Flash and N. Hogan, "The coordination of arm movements: an experimentally confirmed mathematical model", *Journal of
  Neuroscience* 5(7), 1985 (minimum-jerk profile).
- S. Umeyama, "Least-squares estimation of transformation parameters between two point patterns", *IEEE TPAMI* 13(4), 1991
  (the pose fit of Section 3.4, as implemented in module 11).
- This repository: module 04 (IK, workspace, `QD_MAX`), module 07 (`stance_computed_torque`, `contact_consistent_id`),
  module 08 (`com`, `hull`, `margin`, `solve_grf`), module 06 (`detect_contact`), module 11 (`LegOdometry`, `umeyama`).
