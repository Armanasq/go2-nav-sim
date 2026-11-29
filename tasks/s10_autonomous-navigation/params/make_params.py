#!/usr/bin/env python3
"""params/nav2_s10.yaml = the stack's config/nav2_params.yaml + the changes below (the stack's file is only read).
usage: python3 tasks/s10_autonomous-navigation/params/make_params.py"""
import pathlib, yaml

HERE = pathlib.Path(__file__).resolve().parent
BASE = HERE.parents[2] / 'src/go2_nav_sim/config/nav2_params.yaml'
# CHAMP turns 0.05 m/s into 0.011 m/s and 0.13 into 0.104 (results/runs/deadzone.txt, deadzone.py). RPP slows to its
# min_approach_linear_velocity (Humble default 0.05) near the goal, so the robot stood 0.29 m from it until Nav2 gave up.
CHANGES = {('controller_server', 'FollowPath', 'min_approach_linear_velocity'): 0.12,
           ('controller_server', 'FollowPath', 'regulated_linear_scaling_min_speed'): 0.12,
           # With a final heading to reach, RPP switches between "drive to the goal" and "rotate to the goal heading" at the
           # goal checker's 0.25 m, and each phase was shorter than CHAMP needs to start a step: the robot stood 0.2-0.3 m
           # from the goal for 60-190 s (attempt 2 of 10.03 and 10.07). Position only; the final heading is still measured.
           ('controller_server', 'general_goal_checker', 'yaw_goal_tolerance'): 3.14}

p = yaml.safe_load(BASE.read_text())
for (node, *keys), v in CHANGES.items():
    d = p[node]['ros__parameters']
    for k in keys[:-1]:
        d = d[k]
    print(f'{node}.{".".join(keys)}: {d.get(keys[-1], "(default)")} -> {v}')
    d[keys[-1]] = v
(HERE / 'nav2_s10.yaml').write_text(yaml.safe_dump(p, sort_keys=False))
