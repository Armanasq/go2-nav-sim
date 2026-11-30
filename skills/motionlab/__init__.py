"""Motion laboratory for the Go2 in MuJoCo: author a movement, check it, preview it, execute it as a skill, evaluate it on
held-out conditions, save it. Built on modules 04 (kinematics), 05 (dynamics), 06 (contact detection), 07 (joint control),
08 (balance), 09 (locomotion) and 11 (attitude); nothing here re-implements them.

    trajectory   keyframes, time scaling, joint interpolation, Cartesian foot curves + IK, mirror, sync, blend, Player
    feasibility  check(m, d, traj) before execution; preview(m, report, mp4) renders the kinematic sweep
    skill        Skill contract, controllers, run_skill, metrics, sequence (cancel, recover on abort)
    protocol     evaluate on tuning or held-out seeds, judge against acceptance.json, freeze, registry, stage runner
See skills/README.md."""
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]                 # go2-nav-sim/
MODULES = ROOT / 'modules'
for _p in ('', 'm04_kinematics', 'm05_dynamics', 'm06_sensors', 'm07_control', 'm08_balance', 'm09_locomotion',
           'm11_estimation', 'm00_math'):
    if str(MODULES / _p) not in sys.path:
        sys.path.append(str(MODULES / _p))                          # appended: module validate.py files must not shadow

from .trajectory import (DT, Traj, Player, scaling, interpolate, hold, keyframes, capture, edit, save_keyframes,  # noqa: E402
                         load_keyframes, min_duration, body_shift, com_offset, line, circle, figure_eight, heart, parametric,
                         foot_paths, mirror, mirror_curve, blend, legs)
from .feasibility import Limits, check, preview  # noqa: E402
from .skill import (Safety, Skill, joint_ct, joint_pdg, balance_hold, locomotion, standing, anything, at, run_skill,  # noqa: E402
                    sequence, return_to_stand, com_shift)
from .protocol import (ProtocolError, perturbed_start, evaluate, judge, freeze, save_skill, load_skill, build,  # noqa: E402
                       stage_main)
