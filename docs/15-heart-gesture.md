# 15. The heart gesture, five ways

| | |
|---|---|
| Goal | Draw a heart in the air with the two front feet, five times, each implementation more capable than the last: joint keyframes, mirrored Cartesian paths through IK, contact-aware control on a feasible support, a constrained optimisation of the heart over the Go2's reachable workspace, and a learned policy that imitates the controller under pushes. Measure each one on the same five starts. |
| Time | 3 h: 1.5 h reading and derivations, 1.5 h of runs (the slowest step, the imitation training, took 17 min on 10 processes on a busy machine). |
| Before you start | [Chapter 14](14-design-a-skill.md) (the skill method); stage 13 tasks [PB12 to PB15](../tasks/s13_posture-and-gestures/README.md) (raise both front legs, rear-supported posture, symmetric front legs, the heart); [module 16](../modules/m16_learning/README.md) (behaviour cloning and DAgger). |
| You will learn | why a gesture that looks right in an animation falls over in physics; how keyframe count, IK and mirroring decide the shape; what support a quadruped needs to free both front legs; how to write a gesture as a constrained optimisation and which constraint binds on this robot; what an imitation policy copies and what it does not. |

The heart is a geometric reference, not a motion. Two feet trace its two halves; the rest of the robot has to make that possible.
Each section below runs one implementation from [`skills/tutorials/heart.py`](../skills/tutorials/heart.py) on fresh seeds 3000 to
3004 (PB15's perturbations: friction scale 0.5 to 1.0, payload 0 to 1.5 kg, joint offsets sd 0.03 rad), with no push, a 60 N side
push for 0.2 s one second into the heart, and a 60 N push backwards for 0.2 s two seconds in. Results are in
`skills/tutorials/results/heart_*.json`.

```bash
.venv-modules/bin/python skills/tutorials/heart.py kinematic     # 1: keyframes vs Cartesian, kinematic, 13 s
.venv-modules/bin/python skills/tutorials/heart.py standing      # 1 and 2 executed from the four-legged stand, 13 s
.venv-modules/bin/python skills/tutorials/heart.py contact       # 3: PB15 on 5 seeds x 3 push conditions, 29 s on 15 processes
.venv-modules/bin/python skills/tutorials/heart.py optimise      # 4: the workspace optimisation, 62 s on 32 processes
.venv-modules/bin/python skills/tutorials/heart.py optimised     # 4: the optimum executed, 28 s
.venv-modules/bin/python skills/tutorials/heart.py imitate 4     # 5: BC + 4 DAgger rounds, 17 min at load 60
.venv-modules/bin/python skills/tutorials/heart.py traces && .venv-modules/bin/python skills/tutorials/heart.py figure
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python skills/tutorials/heart.py video
```

The times are wall times from my last run, on a 32-core machine shared with other jobs (load average 9 to 60); the result
files do not depend on them: every rerun reproduced the previous JSON.

## The curve and the seven steps

The heart is the classical curve, scaled so that its width (32 units) is $w$ metres:

$$
x(\theta) = 16\sin^3\theta,\qquad y(\theta) = 13\cos\theta - 5\cos 2\theta - 2\cos 3\theta - \cos 4\theta, \qquad \text{scale } k = w/32 .
$$

The left foot draws $\theta \in [0, \pi]$ from the top cusp to the bottom tip, the right foot the mirror image, both on one
quintic clock (`motionlab.heart`, `foot_paths`, `mirror_curve`). Two 22 mm foot spheres touch below 44 mm, so the halves are
shifted $\pm 0.03$ m and never closer than 60 mm. For $w = 0.12$ m each half is 0.19 m long and 0.1085 m tall.

The spec's seven steps, and where each lives in the implementation that finally works (PB15):

| step | PB15 phase | what does it |
|---|---|---|
| 1 stable stand | precondition | `motionlab.standing`: four feet above 12 N, tilt below 5 deg, base still |
| 2 transition to a feasible rear-supported posture | A crouch, B unfold (0 to 3.3 s) | a whole-body path: base pose chosen, planted feet fixed, closed-form IK per leg |
| 3 balance with the front legs free | hold (3.3 to 3.55 s) | the CoM over the support of both rear calves and feet, joint PD with contact-force feedforward |
| 4 symmetric Cartesian foot trajectories | D heart (3.55 to 7.55 s) | `foot_paths` with `heart` and `mirror_curve` |
| 5 joint references | inside `foot_paths` | module 04 closed-form IK, nearest branch |
| 6 execution with feedback and balance | whole skill | `joint_pd_cf` (kp 150, kd 8, feedforward low-passed 0.3 s), `run_skill` safety |
| 7 return to four-foot support | return, B and A reversed (7.55 to 11.7 s) | the forward plan played backwards |

## 1. Kinematic animation: joint keyframes

**Idea.** An animator would pose the legs at a few points of the heart and let the software interpolate. Take $K$ joint
configurations at equal steps of the curve (IK of each point) and join them with rest-to-rest quintics.

**What the interpolation does to the shape.** Between two keyframes every joint moves on a straight line in joint space. For a
short segment the forward kinematics is nearly linear, so the foot moves on a nearly straight chord between two points of the
curve. The largest gap between a circular arc of radius $\rho$ and its chord of length $\ell$ is the sagitta

$$
e = \rho - \sqrt{\rho^2 - \ell^2/4} = \rho\left(1 - \sqrt{1 - \tfrac{\ell^2}{4\rho^2}}\right) \approx \frac{\ell^2}{8\rho} \quad (\ell \ll \rho),
$$

from the first term of $\sqrt{1-u} = 1 - u/2 + \dots$. With $K$ segments on a curve of length $L$, $\ell = L/K$ and
$e \approx L^2/(8\rho K^2)$: the shape error falls as $1/K^2$. Every keyframe is also a stop, because a rest-to-rest move has
zero velocity at both ends.

**Measured** (`heart kinematic`, seed 3000's raised posture, no physics), shape error = largest distance from a point of the
planned half heart to the drawn path:

| keyframes $K$ | 4 | 6 | 8 | 12 | 16 | 24 | 48 | Cartesian + IK |
|---|---|---|---|---|---|---|---|---|
| shape error (mm) | 26.0 | 17.0 | 11.3 | 5.7 | 3.3 | 1.5 | 0.4 | 0.12 |
| peak joint speed (rad/s) | 0.75 | 0.85 | 0.88 | 0.92 | 1.01 | 0.99 | 1.06 | 0.57 |
| stops | 4 | 6 | 8 | 12 | 16 | 24 | 48 | 0 |

From $K = 8$ to 16 the error fell by 3.4, from 16 to 48 by 8.3; $1/K^2$ predicts 4 and 9. The first figure panel below shows
the same data on log axes. The curve's two cusps have unbounded curvature, which is why small $K$ falls short of the law. The
stops cost speed: with 16 keyframes the joints peak at 1.01 rad/s, 1.8 times the Cartesian path's 0.57 rad/s for the same 4 s.

**In physics, from the stand.** A real robot has to stand while it gestures. I ran the 8-keyframe heart from the four-legged
stand (`heart standing`): the front feet rise to the cusp 0.07 m above and 0.1 m ahead of their stance, then draw.
`motionlab.check` rejected all five seeds before motion with `com_margin` (two feet down: the support is a line, margin
$-\infty$) and `grf` (wrench residual 0.17 to 0.19 of $mg$: no force distribution on two feet balances the moment). Forced to run
anyway, every seed aborted with "body touched the floor" 0.26 to 0.33 s after the start.

That time follows from a pivot. With the front feet up, the robot rotates about its rear feet. The CoM is $d = 0.19$ m ahead of
them at height $h \approx 0.28$ m; treating the robot as a point mass at $r = \sqrt{d^2 + h^2} = 0.34$ m from the pivot, the moment
balance $m r^2 \ddot\phi = m g d$ gives $\ddot\phi = 9.81 \times 0.19 / 0.34^2 = 16$ rad/s². The head is about 0.5 m from the
pivot and 0.2 m above the floor, so it lands after $\phi \approx 0.4$ rad, at $t = \sqrt{2\phi/\ddot\phi} = 0.22$ s. The measured
0.26 to 0.33 s is later because the feet leave the floor gradually over the first part of the lift (my reading; the point-mass
inertia is also an underestimate).

## 2. Cartesian motion: mirrored foot paths and IK

**Idea.** Write the heart in Cartesian space and let IK produce the joint references at every 2 ms sample (`foot_paths`). The
right half is the left half reflected in the sagittal plane: `mirror_curve` maps $y \to -y$. In joint space that reflection
negates only the hip abduction angle; thigh and knee keep their sign, since their axes are along $y$ and a reflection in $y$
leaves rotations about $y$ unchanged (`test_mirror_is_the_sagittal_reflection` in `skills/tests`).

**Measured.** The kinematic shape error is 0.12 mm (the table above), from the IK's nearest-branch choice and the 2 ms sampling;
the drawn halves are mirror images by construction. In physics from the stand the result is the same as for the keyframes:
check rejected with `com_margin` and `grf` on all five seeds, body on the floor after 0.25 to 0.31 s when forced. Better
geometry does nothing for balance.

<video controls muted playsinline src="../media/c15-cartesian-falls.mp4"></video>

*The Cartesian heart from the four-legged stand, seed 3000, check disabled, contact forces drawn: the front feet rise and the
robot pitches onto its head within 0.3 s. 1.8 s.*

## 3. Contact-aware control with a feasible support

**Idea.** Change what carries the weight before freeing the front legs. Stage 13 found the support (PB12 to PB15): the hind legs
fold into an L, each knee on the floor with the calf lying forward and the foot in front, so each rear leg touches the floor along a
0.21 m segment and the two segments are 0.28 m apart. The CoM sits over that rectangle, 0.17 m of the 0.21 m from knee to foot.
The derivation (why the rump cannot be the support, the L geometry, the load split) is in
[PB15](../tasks/s13_posture-and-gestures/README.md#pb15-heart-gesture); this chapter uses its plan and controller unchanged.

The controller is joint PD plus the static torques that the measured contact forces require:

$$
\tau = K_p (q_d - q) + K_d(\dot q_d - \dot q) + \mathrm{LP}_{0.3\,\mathrm{s}}\!\left[\, g_j(q) - \sum_c J_{c,j}^\top f_c \right],
$$

read from MuJoCo as `qfrc_bias - qfrc_constraint` on the joint rows. Without the feedforward the posture error at rest is the
unmodelled torque divided by $K_p$; with it the PD only corrects the motion.

**Measured** (`heart contact`), worst of five seeds:

| condition | stood up after | shape error | foot RMS | front feet on the floor | CoM margin in the window | max tilt |
|---|---|---|---|---|---|---|
| no push | 5 / 5 | 0.46 mm | 1.0 mm | 0 | 40.8 mm | 14.6 deg |
| 60 N side push | 5 / 5 | 1.54 mm | 1.2 mm | 0.84 of the weight | hull collapsed | 19.3 deg |
| 60 N push backwards | 5 / 5 | 0.69 mm | 1.1 mm | 0.05 | hull collapsed | 20.8 deg |

"Hull collapsed" means that at some sample fewer than three rear contacts carried 0.5 N, so the support had no area. Under the
side push a front foot touched the floor and briefly carried 0.84 of the robot's weight: the robot caught itself with a gesturing
leg. That catch was not designed; the PD on a front foot near its target simply met the floor.

**A finding PB15 did not report.** The peak torque was 1.00 of the limit on three of five seeds without a push (0.98 on a fourth). I looked at seed 3002: the
rear-right thigh sat at its 23.7 N m limit for 1.12 s, from 4.48 to 5.60 s, inside the heart. Its knee lost floor contact (the
three rear contacts were left calf, left foot, right foot), so the right hip carried the right side's load through a longer lever.
PB15's failure analysis (item 3) describes the lost knee; the saturation is its cost. The skill still succeeds because a saturated
joint here only means the posture sags until the contact geometry shares the load again.

## 4. Whole-body optimisation under contact and actuator constraints

**Idea.** PB15 chose the heart's size (0.12 m) and position (cusp at $(0.36, 0.03, -0.22)$ m in the base frame) by hand. Ask
instead: over the whole reachable workspace, where should the cusp be and how large can the heart get?

**The problem.** Decision variables: width $w$ and cusp $c = (c_x, c_y, c_z)$ in the base frame of the raised posture, with
$c_y = 0.03$ m fixed by the foot gap. With $p_i(s; w, c)$ the target of front foot $i$ at curve parameter $s$, $q(s)$ the joint
vector after IK, and the rear legs and base fixed at the measured heart-start state,

$$
\max_{w,\,c}\; w \quad \text{subject to, for all } s \in [0,1] \text{ and } i \in \{\text{FL}, \text{FR}\}:
$$

$$
\begin{aligned}
&\text{IK}(p_i(s)) \text{ exists} && \text{(reach)}\\
&q_{\min} + 0.05 \le q(s) \le q_{\max} - 0.05 && \text{(joint limits, rad)}\\
&|\dot q_j(s)| \le 0.5\,\dot q_{j,\max} && \text{(speed)}\\
&\|p_{\text{FL}}(s) - p_{\text{FR}}(s)\| \ge 0.05 && \text{(foot gap, m)}\\
&\text{no contact between robot geoms} && \text{(self-collision)}\\
&z_{\text{foot},i}(s) - r_\text{foot} \ge 0.02 && \text{(floor clearance, m)}\\
&\mathrm{margin}\big(\mathrm{CoM}(q(s)),\ \mathrm{hull}(\text{rear contacts})\big) \ge 0.03 && \text{(balance, m)}\\
&|\tau_j(s)| \le 0.5\,\tau_{j,\max}\ (\text{front}),\quad |\tau_j(s)| \le 0.95\,\tau_{j,\max}\ (\text{rear}) && \text{(actuators)}
\end{aligned}
$$

with $\tau = M(q)\ddot q + h(q, \dot q) - J_c^\top f_c$ from MuJoCo's inverse dynamics (`mj_inverse`) at the state, so the rear rows
include the soft-contact forces of the support, and the time law of the heart is the quintic over $T = 4$ s. The full form in the
spec adds a balance cost and a smoothness cost $\int \|\dddot q\|^2 dt$; here the smoothness is fixed by the quintic and balance is
a constraint, which turns the problem into "largest feasible heart", whose answer can be checked by hand.

**How it is solved.** Reachability and collision are not smooth in $(w, c)$, so a gradient method has nothing to follow at the
boundary. The problem has three variables, so I solve it exactly on a grid: for every cusp on a 2 cm grid ($c_x$ 0.22 to 0.46 m,
$c_z$ $-0.32$ to $-0.12$ m, 143 cusps) bisect the largest feasible width in [0.02, 0.30] m (9 halvings, 0.5 mm), then take the best
cusp. Bisection is valid when a heart that fits also fits when shrunk about its cusp, which holds for every constraint above
except, in principle, self-collision (a smaller heart keeps the feet nearer each other; the gap constraint covers that). Each
candidate is checked on 100 samples of the curve: 143 x 10 evaluations, 62 s on 32 processes. The constraint evaluator is
`Evaluator` in `heart.py`; it reuses `foot_paths`, the rear contacts of `task_PB15.rear_contacts` and its `hull_margin`.

**Result** (`skills/tutorials/results/heart_optimise.json`):

| | PB15 heart | optimum |
|---|---|---|
| cusp (base frame, m) | (0.36, 0.03, −0.22) | (0.26, 0.03, −0.18) |
| width | 120 mm | 141 mm |
| floor clearance | **14.9 mm** (violates 20 mm) | 20.1 mm (active) |
| CoM margin to the rear hull | 42.5 mm | 47.7 mm |
| front torque / limit | 0.086 | 0.119 |
| rear torque / limit | 0.777 | 0.777 |
| joint-limit margin | 0.48 rad | 0.21 rad |

75 of the 143 cusps admit a heart of at least 20 mm (second panel of the figure). The binding constraint is floor clearance:
the heart's tip hangs $0.0825\,w/0.12$ below the cusp, so raising the cusp allows a larger heart until the thighs meet
(PB15 found the same wall: with the feet at $x = 0.4$, $z = -0.16$ m the thighs interpenetrate by 37 mm). Moving the cusp back to
$c_x = 0.26$ m lets it rise to $-0.18$ m without collision. The PB15 heart passed only 14.9 mm above the floor, which is inside my
20 mm clearance: it worked, with less room than I would now accept.

My first run of the optimiser had no floor constraint. Its answer was 0.193 m, and just above it the front "torque" jumped to
13 and then 2138 times the limit. The foot had gone through the floor in the kinematic check, and inverse dynamics answered the
penetration with an enormous contact force. A constraint that looks like an actuator limit was a missing geometric one.

**Time.** For the optimum, the duration sweep (same evaluator) shows how the clock scales the dynamics:

| $T$ (s) | 4 | 3 | 2 | 1.5 | 1 | 0.75 | 0.5 |
|---|---|---|---|---|---|---|---|
| peak joint speed / limit | 0.034 | 0.045 | 0.067 | 0.090 | 0.135 | 0.179 | 0.269 |
| front torque / limit | 0.119 | 0.145 | 0.197 | 0.250 | 0.364 | 0.426 | 0.736 |

Speed scales exactly as $1/T$ ($0.0337 \times 4/0.5 = 0.270$). Torque is gravity plus a part that scales as $1/T^2$
([`skills/README.md`](../skills/README.md) section 3.1): at 4 s it is mostly gravity, at 0.5 s mostly inertia, and the 0.5 limit is
crossed between 0.75 and 0.5 s. The gesture could be eight times faster before the front motors bind; the 4 s is for the viewer.

**Executed** (`heart optimised`, PB15 controller on the optimal heart), worst of five seeds:

| condition | stood up after | shape error | foot RMS | CoM margin | max tilt |
|---|---|---|---|---|---|
| no push | 5 / 5 | 0.58 mm | 1.2 mm | 38.5 mm | 15.3 deg |
| 60 N side push | 5 / 5 | 4.90 mm | 3.3 mm | hull collapsed | 19.6 deg |
| 60 N push backwards | 5 / 5 | 0.67 mm | 1.2 mm | hull collapsed | 21.5 deg |

The optimum ran on every start. Two numbers moved against the prediction: the measured CoM margin (38.5 mm worst) is below the
optimiser's 47.7 mm, because the optimiser used seed 3000's four-contact support and on seeds 3002 and 3003 a knee lifts
(margin 38 to 40 mm there); and the side push costs the larger heart more shape (4.9 mm against 1.5 mm), since its feet are
further from the hips and the same body motion moves them further.

<video controls muted playsinline src="../media/c15-optimised-heart.mp4"></video>

*The optimised heart (141 mm), seed 3000, from the stand onto the hind legs, the heart, and back to four feet. 12.2 s.*

## 5. Motion imitation with module 16

**Idea.** Replace the hand-built controller during the gesture by a policy learned from it, as motion-imitation work does with
animal or animation references (Peng et al. 2020, below), and ask whether it reproduces the reference when pushed.

**Set-up.** During the heart and the return of the feet (4.6 s), every 4 ms the policy maps an observation to 12 joint torques:

$$
o = \big[\tau_g,\ \sin 2\pi k\tau_g,\ \cos 2\pi k\tau_g\ (k = 1,2,3),\ q,\ \dot q,\ R^\top(-e_z),\ \omega\big] \in \mathbb{R}^{37},
$$

with $\tau_g \in [0,1]$ the gesture clock, the joint angles and rates, gravity and angular rate in the base frame (what encoders and
an IMU with an attitude filter give; no base position). The PB15 controller is the expert outside the window and the teacher inside
it. The network is module 16's `MLP` (37-128-128-12, tanh), trained with its `fit` (Adam, minibatch 256, 40 epochs) on the mean
squared torque error. Training seeds 0 to 9, each with a random push of 20 to 80 N for 0.2 s; the comparison seeds 3000 to 3004 are
never trained on.

Behaviour cloning (BC) fits the expert's torques on the expert's own rollouts (with torque noise of 5 % of the limit, so it also
sees states slightly off its path). DAgger then lets the student drive, asks the expert what it would have done in every visited
state, adds those labels and refits. The reason is the derivation in [module 16](../modules/m16_learning/README.md) ("Behaviour
cloning and why it compounds"): a cloned policy's small error moves it to states the expert never visited, where its error is
larger, and over a horizon of $H$ steps the cost grows as $\epsilon H^2$ rather than $\epsilon H$; DAgger trains on the student's
own state distribution and brings it back to linear.

**Measured** (`heart imitate 4`; `results/heart_imitation.json`):

| round | samples | no push | side push | push backwards |
|---|---|---|---|---|
| BC | 11 500 | 1 of 5 aborted, worst 59.0 mm | 5 of 5 aborted | 1 of 5 aborted, 59.0 mm |
| DAgger 1 | 21 215 | 10.2 mm | 2 of 5 aborted | 10.4 mm |
| DAgger 2 | 31 818 | 6.7 mm | 33.7 mm | 12.1 mm |
| DAgger 4 | 54 818 | 6.6 mm | 27.3 mm | 7.3 mm |
| expert (implementation 3) | | 0.46 mm | 1.54 mm | 0.69 mm |

Values are the worst shape error of the seeds that finished; "aborted" is the safety limit of 38 deg tilt. The BC policy fell
over: the aborted runs ended at 175 to 180 deg, the robot on its back. After two DAgger rounds no seed fell in any condition.

![The heart five ways](img/c15-heart-five-ways.png)

*From left: keyframe shape error against $K$ with the $1/K^2$ law through $K = 8$, and the Cartesian path's 0.12 mm; the
largest feasible width for every cusp of the grid (white: none), PB15's heart and the optimum; the recorded front feet of
implementations 3, 4 and 5 in the base frame, seed 3000, no push; implementations 3 and 5 under the side push.*

![Imitation over the DAgger rounds](img/c15-imitation-rounds.png)

*Worst shape error on the comparison seeds after behaviour cloning (round 0) and each DAgger round, per push condition; a
condition with an aborted seed is not plotted and its count is written instead.*

What the student learned and what it did not. It learned to keep the robot up through the gesture under pushes it had seen in
training, which BC alone did not. It did not learn to draw: 6.6 mm against 0.46 mm without a push, and 27 mm against 1.5 mm under
the side push (fourth panel: the student's feet wander off the lobes after the push and come back). The expert's accuracy comes from
two things the policy cannot see in its observation: the reference $q_d(t)$, which the expert reads directly, and the measured
contact forces in its feedforward. The student has to infer the reference from the clock features and the forces from nothing.
Training loss also stopped falling after round 2 (0.017 normalised MSE) and rose to 0.034 as harder states entered the data set,
which says the 128-unit network is near its capacity for this data, not that more rounds would converge to the expert.

<video controls muted playsinline src="../media/c15-imitation-push.mp4"></video>

*The DAgger policy (round 4) draws the heart on seed 3000 and is pushed sideways with 60 N for 0.2 s one second in; contact forces
drawn. 12.2 s.*

## The five side by side

Same seeds 3000 to 3004; energy is $\int \sum_j |\tau_j \dot q_j|\,dt$ over the whole skill (mean), torque the worst seed.

| implementation | runs in physics | shape error, no push | shape error, side push | energy | peak torque |
|---|---|---|---|---|---|
| 1 keyframes ($K$ = 8) | no: rejected by the check, falls in 0.3 s | 11.3 mm (kinematic) | | | |
| 2 Cartesian + IK | no: rejected by the check, falls in 0.3 s | 0.12 mm (kinematic) | | | |
| 3 contact-aware (PB15) | 15 / 15 | 0.46 mm | 1.54 mm | 127 J | 1.00 |
| 4 optimised (141 mm) | 15 / 15 | 0.58 mm | 4.90 mm | 139 J | 1.00 |
| 5 imitation (DAgger 4) | 15 / 15 | 6.55 mm | 27.3 mm | 140 J | 1.00 |

Each level adds what the previous one lacked: 2 fixes the shape of 1, 3 adds the support that 1 and 2 never had, 4 finds the
largest gesture the support and the motors allow, 5 swaps the model-based controller for a learned one and pays for it in accuracy.

## Pitfalls and checks

- **An animation is not a plan.** Both kinematic versions looked right; neither had a support. Run `motionlab.check` before you
  watch a preview, and read `com_margin` and `grf` first.
- **Keyframes cut corners as $1/K^2$** and stop at every keyframe. For a curve, use Cartesian samples through IK; keep keyframes
  for postures.
- **Mirror means negate the hip only.** Thigh and knee keep their sign; front to back is not a mirror on the Go2 (all knees bend
  backwards).
- **Check floor clearance explicitly.** Without it an optimiser reports a penetration as an actuator limit, thousands of times the
  real one.
- **A saturated joint can hide in a success.** PB15 succeeds while the rear-right thigh sits at its limit for over a second. Log
  the peak torque per joint and the time spent above 0.98 of the limit, not only success.
- **Imitation needs the expert's information.** If the expert reads the reference and the contact forces, give the policy the
  reference (or its error) in the observation, or expect millimetres to become centimetres.
- **Healthy run, quick look**: front load 0 in the heart window, CoM margin 35 to 50 mm, pitch settled to 12 to 14 deg before the
  heart starts (PB15 figure), shape error under a millimetre.

## Expert notes

- The optimisation is quasi-static in the base: it fixes the base pose at the measured heart start and ignores the change in
  angular momentum. That is why it predicted 47.7 mm of margin and the robot showed 38.5 mm; a trajectory optimisation over the
  base motion (or MPC, module 10) would include it.
- The support itself is statically indeterminate (two knees, two feet, soft contacts). Which knee carries load depends on
  millimetres of posture, so any constraint that uses rear torques or the hull should be evaluated on several starts, not one.
- On hardware the L posture puts the knee on the floor. The Go2's knee is a joint housing, not a foot, and its friction, wear and
  sensing are not those of the foot (my inference; I did not test hardware). A hardware version would need a pad, or a support on the
  feet only, which PB15's failure analysis (item 2) shows has no static margin.
- Learned policies for gestures in the literature imitate references under randomisation with far more data (millions of steps,
  Peng et al. 2020; Hwangbo et al. 2019 for recovery). With 55 000 samples, module 16's MLP reached survival, not precision.

## References

- X. B. Peng, E. Coumans, T. Zhang, T.-W. Lee, J. Tan, S. Levine, "Learning agile robotic locomotion skills by imitating
  animals", RSS 2020.
- S. Ross, G. Gordon, D. Bagnell, "A reduction of imitation learning and structured prediction to no-regret online learning"
  (DAgger), AISTATS 2011.
- K. M. Lynch and F. C. Park, *Modern Robotics*, 2017, section 9.2 (time scaling).
- This repository: [PB12 to PB15](../tasks/s13_posture-and-gestures/README.md), [`skills/README.md`](../skills/README.md),
  [module 16](../modules/m16_learning/README.md), module 04 (closed-form IK), module 07 (inverse dynamics).
