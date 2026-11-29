#!/usr/bin/env python3
"""Write the four stage-9 Gazebo worlds and their true occupancy maps from one geometry table.
usage: python3 tasks/s09_mapping-and-localization/worlds/make_worlds.py
The SDF helpers come from src/go2_nav_sim/scripts/make_arena.py. The robot always spawns on A = (-4.5, -3.5) facing +x
(sim.launch.py), so every world is laid out around A. Each world also loads gazebo_ros_state, which provides
/gazebo/set_entity_state for the kidnapped-robot test (9.10)."""
import math, pathlib, sys
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
PKG = HERE.parents[2] / 'src/go2_nav_sim'
sys.path.insert(0, str(PKG / 'scripts'))
from make_arena import box_model, marker      # noqa: E402

A = (-4.5, -3.5)
RES, MARGIN, T, H, DOOR = 0.05, 0.5, 0.2, 1.0, 1.0     # cell, map margin, wall thickness and height, door width (m)


def walls(x0, x1, y0, y1):
    """Four walls centred on the bounds: inner faces 0.1 m inside them."""
    cx, cy, w, h = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    return [(cx, y1, w + T, T), (cx, y0, w + T, T), (x1, cy, T, h), (x0, cy, T, h)]


def wall_x(x, y0, y1, door):
    """Wall along y at x from y0 to y1 with a DOOR-wide gap centred on y = door."""
    a, b = door - DOOR / 2, door + DOOR / 2
    return [(x, (y0 + a) / 2, T, a - y0), (x, (b + y1) / 2, T, y1 - b)]


def wall_y(y, x0, x1, door):
    a, b = door - DOOR / 2, door + DOOR / 2
    return [((x0 + a) / 2, y, a - x0, T), ((b + x1) / 2, y, x1 - b, T)]


# rects (x, y, sx, sy); grid = bounds of the true map (x0, x1, y0, y1), default: the walls' bounds plus MARGIN;
# route = waypoints after A, world frame
ROOM, CORRIDOR, ROOMS = (-6.0, 1.0, -5.0, 1.0), (-6.0, 14.0, -4.5, -2.5), (-6.0, 2.0, -5.0, 3.0)
OUT = [(-4.5, -1.5), (0.0, -1.5), (1.0, -1.0), (1.0, 1.6), (-1.0, 1.8)]
WORLDS = {
    # one 6 m wall 1.2 m to the robot's left. The true map stops at the wall's centre line: the far side is never seen.
    'one_wall': dict(rects=[(-3.0, -2.3, 6.0, T)], grid=(-7.0, 1.0, -5.0, -2.3), route=[(-1.0, -3.5), A]),
    # 7 x 6 m room, one lap
    'room': dict(rects=walls(*ROOM), bounds=ROOM, route=[(-0.5, -3.5), (-0.5, -0.5), (-4.5, -0.5), A]),
    # 20 m long, 1.8 m wide between the faces; walk 13 m east and back
    'corridor': dict(rects=walls(*CORRIDOR), bounds=CORRIDOR, route=[(8.5, -3.5), A]),
    # three rooms: west (start) -> door in x = -2 at y = -1.5 -> south-east -> door in y = 0 at x = 1 -> north-east; and back
    'rooms': dict(rects=walls(*ROOMS) + wall_x(-2.0, -5.0, 3.0, door=-1.5) + wall_y(0.0, -2.0, 2.0, door=1.0),
                  bounds=ROOMS, route=OUT + OUT[-2::-1] + [A]),
}


def grid_bounds(name):
    if 'grid' in WORLDS[name]:
        return WORLDS[name]['grid']
    x0, x1, y0, y1 = WORLDS[name]['bounds']
    return x0 - MARGIN, x1 + MARGIN, y0 - MARGIN, y1 + MARGIN


def clearance(name, px, py):
    """Distance from a point to the nearest wall surface (0 inside one)."""
    return min(math.hypot(max(abs(px - x) - sx / 2, 0.0), max(abs(py - y) - sy / 2, 0.0)) for x, y, sx, sy in WORLDS[name]['rects'])


def occupancy(name):
    """Boolean grid (row 0 = min y) and its origin; a cell is occupied when its centre lies inside a wall."""
    x0, x1, y0, y1 = grid_bounds(name)
    nx, ny = int(round((x1 - x0) / RES)), int(round((y1 - y0) / RES))
    X, Y = np.meshgrid(x0 + (np.arange(nx) + .5) * RES, y0 + (np.arange(ny) + .5) * RES)
    occ = np.zeros((ny, nx), bool)
    for x, y, sx, sy in WORLDS[name]['rects']:
        occ |= (abs(X - x) <= sx / 2) & (abs(Y - y) <= sy / 2)
    return occ, (x0, y0)


def world_sdf(name):
    w = WORLDS[name]
    up = (PKG.parent / 'third_party/unitree-go2-ros2/robots/configs/go2_config/worlds/default.world').read_text()
    g0 = up.index("<model name='ground_plane'>"); g1 = up.index('</model>', g0) + len('</model>')   # CHAMP's high-friction ground
    m = [up[g0:g1].replace('Gazebo/Grey', 'Gazebo/DarkGrey')]
    m += [box_model(f'wall{i}', *r, H, 'White') for i, r in enumerate(w['rects'])]
    m += [marker('marker_A', *A, '0.1 0.8 0.2')]
    return f'''<?xml version="1.0"?>
<sdf version="1.6"><world name="{name}">
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so"><ros><namespace>/gazebo</namespace></ros>
      <update_rate>1.0</update_rate></plugin>
    <light name="sun" type="directional"><cast_shadows>1</cast_shadows><pose>0 0 10 0 0 0</pose><diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular><direction>-0.5 0.5 -1</direction></light>
    <gravity>0 0 -9.8</gravity>
    <physics name="default_physics" default="0" type="ode"><max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor><real_time_update_rate>1000</real_time_update_rate></physics>
    <scene><ambient>0.45 0.45 0.45 1</ambient><background>0.7 0.78 0.9 1</background><shadows>1</shadows></scene>
{chr(10).join(m)}
</world></sdf>
'''


def main():
    for name in WORLDS:
        (HERE / f'{name}.world').write_text(world_sdf(name))
        occ, (ox, oy) = occupancy(name)
        img = np.where(occ, 0, 254).astype(np.uint8)[::-1]          # PGM row 0 = top = max y
        (HERE / f'{name}.pgm').write_bytes(f'P5\n{img.shape[1]} {img.shape[0]}\n255\n'.encode() + img.tobytes())
        (HERE / f'{name}.yaml').write_text(f'image: {name}.pgm\nmode: trinary\nresolution: {RES}\norigin: [{ox}, {oy}, 0.0]\n'
                                           'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
        print(f'{name:9s} {img.shape[1]}x{img.shape[0]} cells, route {len(WORLDS[name]["route"])} waypoints')


if __name__ == '__main__':
    main()
