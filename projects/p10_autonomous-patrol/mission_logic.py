"""The parts of the capstone mission that need no ROS: map frames, and how the command chain is scored.
Tested by test_mission_logic.py."""
import math
import pathlib

import numpy as np

# Pose (x, y, yaw) of each known map's frame in the world frame of make_arena.py.
# arena_slam.yaml is project 7's saved map: its frame is where the robot stood when slam_toolbox started, and project 7's
# rigid fit put it at (-4.498, -3.513), turned by +0.59 deg (projects/p07_build-a-map/README.md, "Using the map in project 8").
MAP_POSES = {'arena.yaml': (0.0, 0.0, 0.0), 'arena_fine.yaml': (0.0, 0.0, 0.0), 'arena_xfine.yaml': (0.0, 0.0, 0.0),
             'arena_slam.yaml': (-4.498, -3.513, math.radians(0.59))}


def map_pose(yaml_path):
    """Pose of the map frame in the world, from the file name of the map that map_server loaded. KeyError if unknown:
    a map in an unknown frame would put every waypoint in the wrong place, so refuse it instead of guessing."""
    return MAP_POSES[pathlib.Path(yaml_path).name]


def to_map(T, x, y, yaw=0.0):
    """World point (x, y, yaw) in the map frame whose pose in the world is T = (tx, ty, th):  p_map = R(-th) (p - t)."""
    tx, ty, th = T
    c, s = math.cos(th), math.sin(th)
    dx, dy = x - tx, y - ty
    return c * dx + s * dy, -s * dx + c * dy, yaw - th


def to_world(T, x, y, yaw=0.0):
    """Inverse of to_map:  p = R(th) p_map + t."""
    tx, ty, th = T
    c, s = math.cos(th), math.sin(th)
    return tx + c * x - s * y, ty + s * x + c * y, yaw + th


def hold_age(t_in, t_out):
    """For each output time, how long ago the latest input arrived (s); NaN before the first input.
    This is the delay a sample-and-hold node adds: it republishes the newest input on its own timer."""
    t_in, t_out = np.asarray(t_in, float), np.asarray(t_out, float)
    i = np.searchsorted(t_in, t_out, side='right') - 1
    age = t_out - t_in[i.clip(0)]
    return np.where(i >= 0, age, np.nan)


def held_value(t_in, v_in, t_out):
    """The input value a sample-and-hold sees at each output time (latest input at or before it); NaN before the first."""
    t_in, v_in = np.asarray(t_in, float), np.asarray(v_in, float)
    i = np.searchsorted(t_in, np.asarray(t_out, float), side='right') - 1
    return np.where(i >= 0, v_in[i.clip(0)], np.nan)


def ramp_stop(v, timeout, a):
    """Predicted time and distance from the last command to a zero output for the p02 limiter:
    walk at v for the timeout, then decelerate at a.  t = T + v/a,  d = v T + v^2 / (2 a)."""
    return timeout + v / a, v * timeout + v * v / (2 * a)


def age_pmf(intervals, h=0.005, k_max=12):
    """Distribution of hold_age when the input arrives with these gaps (s) and every clock sits on an h grid.
    The age at a random output tick is the backward recurrence time of the input stream: P(age = k h) = P(gap > k h) / E[gap/h].
    With every gap equal to the output period D it is uniform on 0, h, ..., D - h. Last entry: P(age >= (k_max - 1) h)."""
    g = np.round(np.asarray(intervals, float) / h)
    p = np.array([(g > k).mean() for k in range(k_max)]) / g.mean()
    p[-1] = 1.0 - p[:-1].sum()
    return p


def cross_track(points, path):
    """Signed distance (m) from each point (N x 2) to the polyline path (M x 2), positive to the left of the direction of travel:
    the lateral error e of a path follower."""
    P, A, B = np.asarray(points, float)[:, None, :], np.asarray(path, float)[None, :-1, :], np.asarray(path, float)[None, 1:, :]
    AB, AP = B - A, P - A
    u = np.clip((AP * AB).sum(-1) / np.maximum((AB * AB).sum(-1), 1e-12), 0.0, 1.0)
    dist = np.linalg.norm(P - (A + u[..., None] * AB), axis=-1)
    k = dist.argmin(1); r = np.arange(len(dist))
    side = AB[0, k, 0] * AP[r, k, 1] - AB[0, k, 1] * AP[r, k, 0]          # z of AB x AP: > 0 left of the segment
    return np.where(side >= 0, 1.0, -1.0) * dist[r, k]


def pursuit_pole(tau, a, steps=100):
    """Dominant closed-loop pole (1/s) of the linearised pure-pursuit loop with a pure delay tau (s) in the steering,
    s^2 + (2 a s + 2 a^2) e^(-s tau) = 0, a = v / L. Newton's method, followed from the tau = 0 root -a + a j in small steps."""
    s = complex(-a, a)
    for t in np.linspace(0.0, tau, steps + 1)[1:]:
        for _ in range(30):
            ex = np.exp(-s * t)
            s -= (s * s + (2 * a * s + 2 * a * a) * ex) / (2 * s + (2 * a - t * (2 * a * s + 2 * a * a)) * ex)
    return s
