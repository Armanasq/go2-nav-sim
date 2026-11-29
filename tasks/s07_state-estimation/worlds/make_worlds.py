#!/usr/bin/env python3
"""Write the two stage 7 worlds from the stack's arena.world, so physics, light and ground plane stay the same.
    python3 tasks/s07_state-estimation/worlds/make_worlds.py
low_friction.world  the arena with the ground plane's friction lowered from mu 100 / mu2 50 to 0.2 (7.04). Gazebo applies the
                    smaller of the two surfaces' values, and the Go2 feet have mu 0.6, so the contact goes from 0.6 to 0.2.
corridor.world      two flat parallel walls 2 m apart along x through marker A, closed at X0 and X1 (7.15). From every robot
                    position of the 7.15 walk both ends are further than the 12 m range crop of lidar_odom.py, so the scan
                    sees only the two walls."""
import pathlib

HERE = pathlib.Path(__file__).resolve().parent
ARENA = HERE.parents[2] / 'src/go2_nav_sim/worlds/arena.world'
A = (-4.5, -3.5)                                   # marker A == make_arena.A, where sim.launch.py spawns the robot
X0, X1, HALF_W, WALL_T, WALL_H = -18.0, 14.0, 1.0, 0.2, 1.2
MU = 0.2


def box(name, x, y, sx, sy, h):
    return (f'    <model name="{name}"><static>1</static><pose>{x} {y} {h / 2} 0 0 0</pose><link name="l">\n'
            f'      <collision name="c"><geometry><box><size>{sx} {sy} {h}</size></box></geometry></collision>\n'
            f'      <visual name="v"><geometry><box><size>{sx} {sy} {h}</size></box></geometry></visual></link></model>')


def low_friction_world():
    s = ARENA.read_text()
    assert s.count('<mu>100</mu>') == 1 and s.count('<mu2>50</mu2>') == 1
    return s.replace('<mu>100</mu>', f'<mu>{MU}</mu>').replace('<mu2>50</mu2>', f'<mu2>{MU}</mu2>')


def corridor_world():
    s = ARENA.read_text()
    head = s[:s.index('    <model name="floor_grid">')]          # header, physics, scene and ground plane of the arena
    cx, L = (X0 + X1) / 2, X1 - X0
    walls = [box('corridor_n', cx, A[1] + HALF_W + WALL_T / 2, L, WALL_T, WALL_H),
             box('corridor_s', cx, A[1] - HALF_W - WALL_T / 2, L, WALL_T, WALL_H),
             box('corridor_w', X0 - WALL_T / 2, A[1], WALL_T, 2 * HALF_W + 2 * WALL_T, WALL_H),
             box('corridor_e', X1 + WALL_T / 2, A[1], WALL_T, 2 * HALF_W + 2 * WALL_T, WALL_H)]
    return head + '\n'.join(walls) + '\n</world></sdf>\n'


if __name__ == '__main__':
    (HERE / 'low_friction.world').write_text(low_friction_world())
    (HERE / 'corridor.world').write_text(corridor_world())
    print('wrote', HERE / 'low_friction.world', HERE / 'corridor.world')
