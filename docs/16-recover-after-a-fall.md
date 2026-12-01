# 16. Recover after a fall

| | |
|---|---|
| Goal | Compare three ways of getting the Go2 back on its feet, keyframe, contact-aware and learned, on the same 20 fallen starts, by success, time, energy, peak torque, impacts and final stability; then see how a recovery is bounded (retries, safe termination) and how a navigation mission calls it. |
| Time | 2 h: 45 min theory, 30 min of runs (the comparison takes 40 s on 30 processes, each learned primitive about 5 min of training), 45 min reading the results and the mission. |
| Before you start | Stage 14 tasks [FR05, FR07 to FR12](../tasks/s14_fall-recovery/README.md) (posture label, get-up, rolls, flip, the decision loop, obstructed recovery); [module 16](../modules/m16_learning/README.md) (the cross-entropy method); [chapter 14](14-design-a-skill.md). |
| You will learn | why one stand-up motion only works from one posture; what "contact-aware" adds and what it costs in impacts; how policy search from rollouts finds a roll without a model; how to bound retries and stop safely; where recovery sits in a mission. |

Push recovery (module 08: keep the feet under the CoM while standing) and self-righting after a completed fall are different
problems. Here the fall is over: the robot rests on its belly, a side or its back, the feet carry little or nothing, and the
controller has to change which part of the body carries the weight. Stage 14 built and verified each piece; this chapter runs
three complete recoveries side by side. Code: [`skills/tutorials/recovery.py`](../skills/tutorials/recovery.py); results in
`skills/tutorials/results/recovery_*.json`.

```bash
.venv-modules/bin/python skills/tutorials/recovery.py train side 20        # learned roll, development starts 4000 to 4005
.venv-modules/bin/python skills/tutorials/recovery.py train inverted 30    # learned flip
.venv-modules/bin/python skills/tutorials/recovery.py compare               # 3 methods x 4 postures x 5 seeds, 40 s
.venv-modules/bin/python skills/tutorials/recovery.py figure
DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python skills/tutorials/recovery.py video
```

The 40 s is the wall time of my last run, on a 32-core machine at a load average near 1. The table is from that run. The same 20
starts were run at two earlier states of FR05's `PostureClassifier` (the files are in `skills/tutorials/results/`). Before it required 1.0 s of
quiet before committing a posture label (`recovery_compare_history_2026-12-01-before-fr05-quiet-1s.json`), and with that wait for every class
(`recovery_compare_history_2026-12-01-before-fr05-plane-gate.json`). The table is from the classifier that waits 1.0 s only for the side and back
labels and commits a belly-down label as soon as the rest gate opens. Only the rows that observe after a motion changed: contact-aware inverted
(9.55 to 9.90 s with the wait for every class, 8.58 to 8.93 s now, the same as before any wait), learned left (8.38 to 8.46 s, now 7.42 to 7.53 s),
learned right (8.40 to 8.45 s, now 7.43 to 7.49 s) and learned inverted (14.35 to 14.40 s, now 12.54 to 12.59 s; 11.58 to 11.62 s before any wait).
In seed 5000's learned left roll the observation before the get-up lasts 0.53 s (3.11 to 3.64 s) where it lasted 1.49 s with the wait for
every class; the roll ends on the belly. The learned flip still has one observation that waits the full second (3.94 to 5.42 s in seed 5000), the one after it leaves
the robot on a side, so it is 0.96 s slower than before any wait. The first observation, before the first primitive, is not delayed (the label is
committed at 0.3 s in all three), so the contact-aware roll from a side (4.80 to 4.90 s) did not change. Energy, impacts, peak torque
and force are the same to the digit printed below.

## The same initial conditions for all three

`scenes.fallen(seed, posture)` drops the robot in the requested posture with its joints limp around the folded posture `Q_LIE`
plus noise (sd 0.05 rad), a random heading, a friction scale in [0.5, 1.0] and a payload in [0, 1.5] kg, and lets it settle for up
to 3 s. Postures prone, left, right and inverted, seeds 5000 to 5004: 20 starts. A method stands the robot up when stage 14's
predicate holds for 1 s: four feet above 12 N, tilt under 5 deg, speed under 0.05 m/s, base at least 0.27 m high (`FR07 Tracker`).

## Three recoveries

**Keyframe.** One motion on a clock, whatever the posture: fold the legs to `Q_LIE` in 1.2 s, pause 0.3 s, extend to the
standing posture in 1.5 s, under joint PD with the static stance torques (FR07's get-up through FR11's `getup`). If the robot is
not standing, rest 1 s and repeat, three times at most, then a damped joint hold (safe stop). FR11's `getup` has an IMU guard that
stops it when the body is more than 70 deg from upright; I switched the guard off, because a keyframe recovery has no sensing in
the loop.

**Contact-aware.** FR11's runner unchanged: hold the joints until the accelerometer, at rest, gives a posture label (FR05), run the
primitive for that label (FR07 get-up for prone; FR08's roll for the left side, mirrored for the right, which waits until the IMU
says the body is belly-down before it stands; FR11's two-keyframe flip for the back), observe again, retry up to 8 times within
19 s, safe stop otherwise. It reacts to what the body is doing, not to the clock.

**Learned.** The same runner with the roll and the flip replaced by keyframe pairs found from rollouts. Each primitive is 26
numbers: two keyframes of the 12 joint angles and their two durations, played as quintic moves under joint PD (100 N m/rad,
3 N m s/rad), then a 1 s hold. The prone get-up is not learned: FR07's works on every seed.

## Theory

**Why one get-up cannot serve every posture.** Standing up from prone is a statics problem the motors win easily: at the folded
posture a foot carrying $W/4 = 38.3$ N is 0.205 m behind the knee, so the knee needs $38.3 \times 0.205 = 7.9$ N m, 0.17 of its
45.43 N m limit (stage 14, "Statics of getting up"). From a side, the same joint motion moves the feet in the body's sagittal
plane, which is now vertical: the legs sweep through the air, and no foot ever pushes down. The motion is reachable and cheap and
does nothing. The posture decides which motion is useful; that is the information a keyframe recovery lacks.

**Rolling from a side.** The robot rolls onto its belly when its CoM passes over the floor edge it pivots on, 0.057 m away (half
the trunk height). Legs moved by $\Delta y$ move the CoM by $(m_\text{legs}/M)\,\Delta y = 0.53\,\Delta y$, so the legs must
shift by at least $0.057/0.53 = 0.108$ m toward the belly, and the torque about the edge at tipping is $W d = 153.1 \times 0.057 =
8.7$ N m (stage 14, "Rolling over the body edge"). The motion that achieves this needs no precision: the learned roll converged in
three iterations (below).

**Impact force.** After the tipping point the trunk falls onto its belly. For a body of effective mass $m_e$ hitting a contact of
stiffness $k$ at speed $v$, energy balance $\tfrac12 m_e v^2 = \tfrac12 k x_{\max}^2$ gives the peak deflection $x_{\max} =
v\sqrt{m_e/k}$ and the peak force

$$
F_{\max} = k\,x_{\max} = v\sqrt{k\, m_e}.
$$

The peak force is proportional to the landing speed: a roll that lets the trunk down at a third of the speed hits a third as hard.
I count an impact as a non-foot floor force above $2W = 306$ N (lying on a side already carries about $W$), once per event.

**Policy search with the cross-entropy method.** The learned primitive is the parameter vector $\theta \in \mathbb R^{26}$ that
maximises the expected return $J(\theta)$ over starts, with no model of the dynamics. Module 16's `cem` samples a population from
$\mathcal N(\mu, \mathrm{diag}\,\sigma^2)$, keeps the $n_e$ best and refits

$$
\mu \leftarrow \frac{1}{n_e}\sum_{i \in E} \theta_i, \qquad \sigma_j \leftarrow \max\Big(\sqrt{\tfrac{1}{n_e}\textstyle\sum_{i\in E}(\theta_{ij}-\mu_j)^2},\ \sigma_{\min}\Big),
$$

the maximum-likelihood Gaussian of the elite set ([module 16](../modules/m16_learning/README.md), "The cross-entropy method").
Return of one candidate on one start: the up-component of the body $z$ axis after the motion and a 1 s hold, $u_z = (R e_z)_z \in
[-1, 1]$; over the six development starts $J = \overline{u_z} + 0.5\,\min u_z - 0.5\,\overline{s}$, with $s$ the share of time
any motor is at 98 % of its limit. The minimum rewards a primitive that works on every start; the saturation term asks for
headroom. Population 48, elite 8, $\mu_0 = $ (`Q_LIE`, `Q_LIE`, 0.8 s, 0.8 s), $\sigma_0 = 0.8$ rad and 0.3 s: the search starts
with no motion in mind. The update is module 16's, applied to a whole population at once so 32 processes stay busy (`cem` itself
evaluates one candidate at a time).

**Retries.** If an attempt succeeds independently with probability $p$, $n$ attempts succeed with $1 - (1-p)^n$: with $p = 0.8$,
three attempts give 0.992. The independence is the catch. A start that defeats an attempt usually defeats the next one the same way
(the same obstacle, the same joint limit), so a retry must change something (re-observe the posture, try the other primitive) or
it only adds time and impacts. A budget in both attempts and time bounds the worst case, and the safe stop at the end must leave the
robot still, with its joints inside their range and its motors unsaturated (FR11's `unsafe_stop` test).

## Results

Twenty starts per method (`results/recovery_compare.json`). Time is from the start of the recovery to the moment the standing
predicate has held for 1 s; energy is $\int\sum_j|\tau_j\dot q_j|\,dt$; final stability is measured over the last second.

| method | posture | stood up | time (s) | energy (J, mean) | peak torque / limit | impacts > 2W | peak body force (N) | attempts |
|---|---|---|---|---|---|---|---|---|
| keyframe | prone | 5 / 5 | 3.78 | 40 | 0.32 | 0 | 49 | 1 |
| | left | 0 / 5 | | 69 | 0.33 | 0 | 163 | 3, safe stop |
| | right | 0 / 5 | | 70 | 0.31 | 0 | 174 | 3, safe stop |
| | inverted | 0 / 5 | | 48 | 0.18 | 0 | 169 | 3, safe stop |
| contact-aware | prone | 5 / 5 | 4.08 | 40 | 0.32 | 0 | 98 | 1 |
| | left | 5 / 5 | 4.80 to 4.90 | 224 | 1.00 | 17 | 1635 | 1 |
| | right | 5 / 5 | 4.80 to 4.92 | 224 | 1.00 | 21 | 1648 | 1 |
| | inverted | 5 / 5 | 8.58 to 8.93 | 202 | 1.00 | 25 | 1122 | 3 |
| learned | prone | 5 / 5 | 4.08 | 40 | 0.32 | 0 | 98 | 1 |
| | left | 5 / 5 | 7.42 to 7.53 | 169 | 0.79 | 6 | 456 | 2 |
| | right | 5 / 5 | 7.43 to 7.49 | 170 | 0.82 | 6 | 472 | 2 |
| | inverted | 5 / 5 | 12.54 to 12.59 | 265 | 0.87 | 10 | 616 | 4 |

Every start that stood ended at 0.275 m or higher with tilt under 0.15 deg and the weakest foot carrying 37 N or more, except the
keyframe prone starts, whose weakest foot carried 17.3 N (the keyframe method holds the stand with joint PD for 1 s before the
final hold; the runner's methods go straight to the stance feedforward).

![Three recoveries compared](img/c16-recovery-compare.png)

*Per posture and method: starts that stood up, worst time to stand, mean energy, worst peak torque, total impacts above twice the
weight.*

<video controls muted playsinline src="../media/c16-contact-vs-learned.mp4"></video>

*Left-side start, seed 5000. Left: contact-aware (FR08's roll). Right: learned roll. The contact-aware roll throws the body over
in one swing; the learned one tips it, waits, and folds. 12.3 s.*

What I saw:

- **The keyframe get-up is the best recovery from prone and useless elsewhere.** From prone it was fastest (3.78 s, no observe
  phase) at the lowest energy. From a side it moved the legs through the air three times and stopped, still on the side
  (`final_posture` left or right, base 0.155 m). From the back it waved the legs upwards. It never hurt the robot (no impact, peak
  torque 0.33) and never helped it.
- **The contact-aware roll is fast and violent.** 4.8 to 4.9 s from a side, but the motors saturate for 0.34 to 0.35 s and the body
  lands with up to 1648 N, 10.8 times the weight. Stage 14 measured the same swing: the trunk first tips away from the belly side
  and then rolls over at up to 384 deg/s (FR08 ablation). The flip from the back needs three attempts on every seed: the flip
  leaves the robot on a side or on its belly, the runner observes and runs the next primitive.
- **The learned roll trades time for gentleness.** 7.4 to 7.5 s from a side, 2.6 s slower, with peak torque 0.79 to 0.82, no
  saturation, 6 impacts against 17 to 21, and a peak force of 456 N, 3.6 times lower. By the impact formula, a 3.6 times lower
  force means a landing about 3.6 times slower if the trunk and floor stiffness are the same (my inference; I did not log the
  landing speed). The return rewarded uprightness and penalised saturation; it never asked for speed, and it got none.
- **The learned roll was easy to find.** From `Q_LIE` with no prior motion, the mean candidate reached $u_z = 1.00$ (belly down) on
  all six development starts after the third iteration (iteration 2 in the log), 3 x 48 x 6 = 864 rollouts. That fits the theory: a 0.108 m leg shift and
  8.7 N m are a large target. The flip reached $u_z = 0.80$ after eight iterations and plateaued at 0.87 (30 deg from upright) after fifteen: it lands the robot
  on its belly with the body tilted, and the runner's next observe-and-get-up finishes the job, hence four attempts.
- **Learned on development starts, tested on others.** The primitives saw seeds 4000 to 4005 only, all left-side or inverted;
  the right side used the mirror image (`F9.mirror_q`) and still stood 5 of 5. Six development starts gave the same $u_z$ to two
  decimals: the resting side posture hardly depends on the drawn friction and payload, which is why so few starts sufficed.

## Retries and safe termination

- **Keyframe**: three attempts and a damped hold. All 15 failed starts ended still and inside the joint range; the budget did its
  job, and the method never learned that it was failing.
- **Contact-aware** (FR11): observe, act, observe; at most 8 attempts or 19 s. A primitive that leaves the posture unchanged counts as
  a stall. On 50 random held-out starts FR11 stood 50 of 50 with no unsafe stop ([FR11](../tasks/s14_fall-recovery/README.md#fr11-recover-from-randomised-joint-configurations)).
- **Obstructed**: when a box blocks the roll, FR12's monitor declares the stall from the IMU and stops the roll in at most 5.5 s,
  10 of 10 held-out starts, no false abort ([FR12](../tasks/s14_fall-recovery/README.md#fr12-detect-an-obstructed-recovery)). A
  recovery that cannot succeed must say so; repeating it only adds impacts.
- **Escalation**: a mission caps recoveries (project 15 below: two per mission). After the cap, or a recovery that ends in a safe
  stop, the mission ends there and reports `fell, not recovered`: that is the point where an operator takes
  over.

## How navigation calls recovery

A fall during a mission is a handover of the motors, then three questions: is the robot up, is it standing well enough to walk,
and where is it now. FR17 answers them on module 15's box mission, and [project 15](../projects/p15_skill-mission/README.md) reuses
the same chain inside a longer mission:

1. **Detect.** FR06's `FallMonitor` reads the IMU every control tick during locomotion: tilt above 45 deg, or a predicted tilt
   above 75 deg 0.1 s ahead. The owner changes from `locomotion` to `recovery`; the InEKF is frozen, because its leg-odometry model
   assumes feet on the floor.
2. **Recover.** The FR11 runner (this chapter's contact-aware method).
3. **Reinitialise.** Module 09's stand gait until FR15's gate (standing, base at least 0.27 m, 0.3 s), then 1 s still: gyro bias
   and gravity direction from the averages.
4. **Re-localise.** A lidar scan matched to the known box outline, prior inflated to 1 m and 10 deg (FR16/FR17); a new InEKF
   starts at the matched pose. In project 15's shove runs (a 450 N, 0.12 s side blow 17 s into the mission, five held-out
   starts) every start fell, recovered once, walked again 11.7 to 13.2 s after the blow and re-localised 2.0 to 64.7 mm from the true
   position; before FR05's quiet wait the figures were 8.7 to 11.1 s and 4.2 to 39.7 mm.
5. **Resume.** The Navigator re-plans from the new estimate to the same goal.
6. **Approach again.** A recovery or a re-localisation is not the end of a phase: the mission walks back to the step's sensing
   distance, faces it, assesses it and lines up before it climbs. A climb that was refused leaves the robot standing, so the same
   stand gate and scan match run again (no get-up) and the approach is repeated, once at most. Project 15 shows both.

## Pitfalls and checks

- **Label before you act.** At rest the accelerometer is a gravity sensor; FR05's cones of 45 deg cover the sphere, so every rest
  has a label. Acting before the body is still mislabels a rocking robot.
- **A guard is part of the method.** FR11's `toppled` check turns a blind get-up into a refusal. Switching it off (as the keyframe
  baseline does) is how you see what the motion alone does.
- **Score impacts, not only success.** Two methods with 5 of 5 differ by a factor 3.6 in peak force. On hardware the second
  number decides how many recoveries the gearboxes survive.
- **Saturation is a symptom.** The contact-aware roll and flip saturate for 0.34 to 0.39 s per recovery; the learned one never does. A recovery
  that needs 100 % of the torque has no margin for a heavier payload.
- **Retry with a change.** Re-observe and pick again; identical retries on the same obstacle are FR12's stall.
- **Healthy run, quick look**: label committed within 0.3 s of rest, a roll that ends belly-down with $u_z > 0.95$, a get-up
  whose weakest foot rises above 12 N before 2 s, base at 0.288 m at the end.

## Expert notes

- The learned primitives are open-loop keyframes chosen by a learned search; the closed loop is the runner around them. A learned
  feedback policy (Hwangbo et al. 2019, Lee et al. 2019) maps proprioception to joint targets at every tick and recovers from
  states no keyframe anticipates, at the price of millions of simulated steps and a careful reward. Module 16's numpy MLP and ES
  could start that work; this chapter shows how far 5 880 rollouts (roll, 20 iterations of 48 candidates and the mean on six starts) and 8 820 (flip, 30 iterations) go.
- The return function decided the result: uprightness and no saturation gave a slow, gentle roll. Adding a time penalty would
  move the learned roll toward the contact-aware one; whether it then keeps the lower impacts is the next experiment.
- Simulated impacts depend on MuJoCo's soft-contact parameters, so the 1648 N and 456 N are model numbers. Their ratio is more
  trustworthy than either value.
- On hardware, the rolls swing the legs fast near the floor; FR08's joint-speed peaks and FR14's torque clip (0.9 of the limit)
  are the margins to keep.

## References

- J. Hwangbo, J. Lee, A. Dosovitskiy, D. Bellicoso, V. Tsounis, V. Koltun, M. Hutter, "Learning agile and dynamic motor skills for
  legged robots", *Science Robotics* 4(26), 2019 (learned recovery from a fall on ANYmal).
- J. Lee, J. Hwangbo, M. Hutter, "Robust recovery controller for a quadrupedal robot using deep reinforcement learning",
  arXiv:1901.07517, 2019.
- R. Y. Rubinstein, D. P. Kroese, *The Cross-Entropy Method*, Springer, 2004.
- This repository: [stage 14](../tasks/s14_fall-recovery/README.md), [module 16](../modules/m16_learning/README.md),
  [project 15](../projects/p15_skill-mission/README.md).
