# Skill-development curriculum: custom motion, recovery and autonomous behaviours

Owner's specification, 2026-11-30. It extends `curriculum/spec.md` (stages 1 to 11) from navigating A to B to designing,
implementing, combining and validating arbitrary behaviours with the control, locomotion, sensing and navigation already in
this repository. Every task below is a **specification** until it has been run and its acceptance test passed; statuses
follow `curriculum/spec.md` (verified, failed, spec).

A **skill** is a reusable capability with a defined initial state, objective, control method, termination condition and
safety constraints. Walking, climbing a step, recovering from a fall, sitting, waving, a heart gesture and an autonomous
mission are examples of one engineering method, not unrelated demonstrations.

## Skill hierarchy

| Level | Content |
|---|---|
| 0 Actuation | joint position, velocity and torque |
| 1 Motion primitives | move a foot, shift weight, raise the body |
| 2 Postural skills | stand, crouch, sit, balance, lift a leg |
| 3 Locomotion skills | walk, trot, turn, climb, descend |
| 4 Custom behaviours | self-right, wave, dance, gestures |
| 5 Sensor-driven skills | detect, approach, interact, recover |
| 6 Autonomous missions | navigate, select skills, execute, verify, recover |

## Methods for custom movements

| Method | Suitable tasks | Level |
|---|---|---|
| Joint-space keyframes | crouching, sitting, stretching | basic |
| Joint trajectory interpolation (cubic, quintic) | smooth posture transitions, gestures | basic |
| Cartesian trajectories and IK | foot movements, waving, drawing shapes | basic to intermediate |
| Contact-aware state machines | standing up, climbing, recovery sequences | intermediate |
| Impedance control | compliant interaction, uncertain contacts | intermediate |
| Whole-body control | weight transfer, coordinated gestures, dynamic balance | advanced |
| Trajectory optimisation | complex contact transitions, self-righting | advanced |
| MPC | dynamic locomotion, disturbance rejection | advanced |
| Motion retargeting | reproducing animations or recordings | advanced |
| Imitation learning | animal-like, expressive movements | advanced |
| Reinforcement learning | robust recovery, jumping, difficult terrain | research |

References to read before citing (verify each): ros2_control Joint Trajectory Controller (cubic/quintic keyframes); Disney
Research differentiable optimal control for animation-to-robot motion (2023) and ReActor (2026); Hwangbo et al., Science
Robotics 2019 (learned locomotion and recovery); Peng et al., Learning Agile Robotic Locomotion Skills by Imitating Animals
(2020); bipedal locomotion on quadrupeds demonstrated on Go2 (2025); Unitree RL Lab; Unitree MuJoCo.

## A. Motion primitives and trajectory design (stage 12)

Reuse modules 04 and 07; do not write another kinematics or control implementation.

| ID | Task | Method |
|---|---|---|
| MP01 | Save and restore a joint configuration | keyframes |
| MP02 | Transition between two postures | joint interpolation |
| MP03 | Generate a smooth movement | cubic / quintic interpolation |
| MP04 | Change movement duration | trajectory time scaling |
| MP05 | Move a foot along a straight line | IK |
| MP06 | Move a foot along a circle | parametric trajectory |
| MP07 | Draw a figure-eight with one foot | Cartesian trajectory |
| MP08 | Mirror a movement to the opposite leg | coordinate transformation |
| MP09 | Execute synchronised leg movements | multi-joint trajectory |
| MP10 | Blend two movements smoothly | trajectory blending |
| MP11 | Pause and resume a movement | trajectory execution |
| MP12 | Reject an infeasible movement | constraint checking |

## B. Posture, balance and expressive movements (stage 13)

| ID | Task | Required capability |
|---|---|---|
| PB01 | Transition from lying down to standing | joint control |
| PB02 | Stand and hold posture | balance |
| PB03 | Crouch and rise | body-height control |
| PB04 | Sit and return to standing | contact transition |
| PB05 | Bow forward | body posture and IK |
| PB06 | Stretch the front legs | workspace constraints |
| PB07 | Shift weight to the rear legs | centre-of-mass control |
| PB08 | Lift one front leg | three-leg balance |
| PB09 | Wave with one front leg | foot trajectory tracking |
| PB10 | Perform a handshake gesture | impedance control |
| PB11 | Tap the ground with one foot | contact detection |
| PB12 | Raise both front legs | reduced-contact balance |
| PB13 | Maintain a rear-supported posture | whole-body control |
| PB14 | Move both front legs symmetrically | coordinated IK |
| PB15 | Perform a heart gesture | two-leg motion and balance |
| PB16 | Perform a short dance | skill composition |
| PB17 | Return safely from an interrupted gesture | recovery and cancellation |

PB12 to PB17 need substantially more validation than four-legged standing.

## C. Fall detection and self-recovery (stage 14)

| ID | Task | Verification |
|---|---|---|
| FR01 | Detect excessive body tilt | detection accuracy |
| FR02 | Detect loss of normal foot contact | contact-state accuracy |
| FR03 | Distinguish crouching from falling | false-positive rate |
| FR04 | Detect a completed fall | detection latency |
| FR05 | Classify prone, side and inverted postures | classification accuracy |
| FR06 | Interrupt locomotion following a fall | command arbitration |
| FR07 | Recover from a belly-down posture | stable standing |
| FR08 | Recover from the left side | recovery completion |
| FR09 | Recover from the right side | recovery completion |
| FR10 | Recover from a back-down posture | self-righting |
| FR11 | Recover from randomised joint configurations | success rate |
| FR12 | Detect an obstructed recovery | safe failure |
| FR13 | Recover on a mildly inclined surface | stability |
| FR14 | Recover after an external disturbance | repeatability |
| FR15 | Reinitialise locomotion after recovery | walking capability |
| FR16 | Reassess localisation after recovery | estimator consistency |
| FR17 | Resume an interrupted navigation mission | mission completion |

Push recovery (module 08) and self-righting after a completed fall are different control problems.

## D. Terrain and physical interaction (stage 15)

Where a task duplicates stage 5 or 11, link to it rather than rebuilding it.

| ID | Task | Progression |
|---|---|---|
| TI01 | Walk on an inclined surface | known geometry |
| TI02 | Walk across a lateral slope | roll stabilisation |
| TI03 | Place one foot on a platform | Cartesian control |
| TI04 | Climb a single step | contact sequencing |
| TI05 | Descend a single step | controlled weight transfer |
| TI06 | Cross a small obstacle | swing clearance |
| TI07 | Cross a narrow gap | foothold reachability |
| TI08 | Walk across stepping stones | explicit footholds |
| TI09 | Traverse uneven ground | adaptive foot placement |
| TI10 | Recover from foot slip | contact estimation |
| TI11 | Push a lightweight object with a foot | compliant control |
| TI12 | Press a simulated button | perception and interaction |
| TI13 | Open a lightweight hinged obstacle | contact-rich planning |
| TI14 | Detect and climb an unknown step | perceptive locomotion |

## E. Dynamic and athletic movements (optional simulation laboratories)

Small vertical hop; forward jump; controlled landing; jump onto a platform; running and bounding; hind-leg walking;
handstand; acrobatic movement. None is presented as hardware-safe or as a validated Go2 capability until tested.

## Tutorials

- **Heart gesture**, five implementations in increasing capability: kinematic animation (joint keyframes), Cartesian motion
  (mirrored foot trajectories and IK), contact-aware control (feasible support while the front legs move), whole-body
  optimisation (track the gesture under contact and actuator constraints), motion imitation (a policy that reproduces the
  reference under disturbances). Seven steps: stable stand, transition to a feasible rear-supported posture, balance with the
  front legs free, symmetric Cartesian foot trajectories, joint references, execution with feedback and balance, return to
  four-foot support. The heart curve is a geometric reference that must be adapted to the reachable workspace and balance.
  Advanced form: minimise gesture + balance + smoothness costs subject to joint position, velocity and torque limits,
  dynamics, contact and friction feasibility, self-collision, reachable foot targets and stable entry and exit.
- **Recover after falling**, three implementations compared on the same initial conditions (success, time, energy, peak
  joint torque, unexpected impacts, final stability): keyframe recovery, contact-aware recovery, learned recovery. Recovery is
  a reusable behaviour callable during navigation, with bounded retries, safe termination and operator escalation.

## Motion laboratory

A lightweight Python + MuJoCo environment built on the existing modules: save and edit joint postures, define Cartesian foot
targets, create and interpolate keyframes, configure support contacts and duration, preview in simulation, check physical
constraints before execution, record and evaluate the behaviour, save a verified movement as a reusable skill. A graphical
editor can come later.

## ROS 2 integration

Extend `src/go2_mujoco_bridge` (module 18), do not create another framework. `/cmd_vel` continuous locomotion; `/joint_states`;
`/imu/data`; `/execute_skill` action for discrete behaviours (feedback, cancellation, timeouts, explicit success or failure);
`/skill_state`; `/safety_state`. Nav2, manual control, recovery and custom motion never command the same actuators at once:
explicit controller ownership and mode-dependent safe stopping. Example composite mission: navigate to a target, stop and
stabilise, greet, return to standing, navigate toward a step, assess traversability, climb, resume navigation, return to start.
Known limitations to fix before presenting a hardware-independent skill framework: DriveOnHeading measures distance with
simulator ground truth; the custom ros2_control hardware interface is not implemented.

## Priorities

P0 audit and consolidate the curriculum. P1 keyframe and trajectory authoring (04, 07); standing, sitting, crouching and
single-leg gestures (07, 08); controlled posture transitions (08, 09). P2 single-step climbing and descending (04, 08, 09);
fall detection and basic self-righting (08, 11); ROS 2 skill execution and arbitration (18, project 11). P3 two-front-leg
gestures and dynamic balance (08, 10); perception-driven terrain and interaction (12, 14, 15); motion composition and
autonomous missions (projects 10, 13). P4 motion imitation and learned recovery (16); systematic robustness evaluation (17).

## Validation and publication

Every skill documents its operating conditions, acceptance criteria and recorded evidence: kinematic feasibility (joint
limits, reachability, self-collision), dynamic feasibility (torque, velocity, contact, friction), motion quality (tracking
error, smoothness, completion time), stability (falls, body orientation, contact consistency), robustness (perturbed initial
conditions, friction, disturbances), ROS integration (feedback, cancellation, timing, controller ownership) and
reproducibility (commands, configurations, seeds, results, video). **Tuning scenarios and held-out acceptance tests are
separate**: thresholds and seeds for acceptance are fixed before the held-out runs and never tuned on them.

The goal is not hundreds of hard-coded demonstrations but a systematic method for developing behaviours that have never been
implemented in the repository before.
