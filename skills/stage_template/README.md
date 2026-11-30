# Stage template (copy to `tasks/s<NN>_<name>/`)

Each task of a stage gets one section with the ten headings of [`curriculum/spec.md`](../../curriculum/spec.md), its own
`task_<id>.py`, an entry in `acceptance.json` and a `results/<id>.json`. Status is `verified` only from a held-out run that
passed; `failed` keeps the measured numbers and the cause; `spec` means not built. The method and the API are in
[`skills/README.md`](../README.md).

To start a stage: copy this folder, delete `results/`, `figures/`, `media/`, `acceptance.lock.json`, `task_EX01.py` and the
EX01 entries of `acceptance.json` (the task and its `changes`), then for each task write the acceptance entry first (checks,
seeds, conditions, basis), then `task_<id>.py`, then run tuning seeds until it passes, then the held-out seeds once. The
held-out run freezes the entry and the task file together (`skills/README.md` section 8).

```bash
python run.py <id> --split tuning          # as often as needed
python run.py <id> --split heldout         # acceptance; freezes the entry and task_<id>.py
python -m pytest -q tests
```

---

## EX01 Crouch and rise (example task)

Status: **verified** on held-out seeds 1000 to 1009 (`results/EX01.json`).

### Objective
Lower the body 0.10 m with all four feet planted, hold, rise back, from a perturbed standing start, and stop safely if
anything goes wrong.

### Prerequisites
Stage 3 task 3.04 (crouch with the stage 3 posture controller); modules 04, 07, 08.

### Theory
Quintic time scaling, the contact limit $T \ge \sqrt{5.774\,\Delta c / g}$ on a fast descent, and the base pose from the
stance feet: [`skills/README.md`](../README.md) sections 3.1 and 3.4.

### Implementation
`task_EX01.py`: `SPEC` (kind `body`, moves 0.10 m down in 1.2 s, hold 0.3 s, up in 1.2 s, controller module 07 stance
computed torque wn = 20 rad/s, zeta = 1), built by `motionlab.build`; `rejections()` checks a 12.5 x faster plan and a 0.20 m
drop; `motionlab.evaluate` runs the seeds.

### Execution
```bash
.venv-modules/bin/python skills/stage_template/run.py EX01 --split tuning
DISPLAY=:1 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python skills/stage_template/run.py EX01 --split heldout --video
```
Tuning: 3 seeds, 17 s wall. Held-out: 10 seeds.

### Demonstration
![EX01 held-out](figures/EX01_crouch_and_rise.png)

[![seed 1000](media/EX01_crouch_and_rise.png)](media/EX01_crouch_and_rise.mp4) [video](media/EX01_crouch_and_rise.mp4)

### Measurement
Worst seed of ten: joint RMS error 0.0083 rad, foot RMS error 2.6 mm, drop 0.0994 m, return error 1.6 mm, tilt 2.53 deg,
contact consistency 1.000, completion 2.70 s, peak torque 0.241 of the limit, foot slip 4.9 mm (`results/EX01.json`).

### Acceptance
All 13 checks of `acceptance.json` EX01 pass; table in [`skills/README.md`](../README.md) section 5.

### Failure analysis
Joint keyframes from `Q_STAND` to a nominal crouch were rejected on tuning seed 0 with a 20.0 mm stance slip, which is why the
task authors body displacements. With wn = 10 rad/s the skill ended in `timeout` (joint friction band larger than the
0.03 rad arrival tolerance). Run with the check disabled, a 0.138 s crouch slid the feet 19 mm and peaked at 0.98 of the
torque limit. Details in [`skills/README.md`](../README.md) section 6.

### Next task
The saved skill `skills/library/crouch_and_rise.json` is reused as a posture transition in stage 13 (PB03 crouch and rise,
PB16 short dance) and as the pattern for `return_to_stand` after a cancelled gesture (PB17).
