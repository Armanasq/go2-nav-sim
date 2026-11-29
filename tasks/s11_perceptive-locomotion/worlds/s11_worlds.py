#!/usr/bin/env python3
"""Write the Gazebo inputs of stage 11 (single source of truth for their geometry).
  s11_arena.world  the arena (src/go2_nav_sim/worlds/arena.world) plus gazebo_ros_state, so run.py can read link states and
                   put the robot back on marker A between trials (/gazebo/set_entity_state). Steps, bars and rough patches
                   are spawned into it per trial with box_sdf().
usage: python3 tasks/s11_perceptive-locomotion/worlds/s11_worlds.py"""
import pathlib
import random

HERE = pathlib.Path(__file__).resolve().parent
ARENA = HERE.parents[2] / 'src/go2_nav_sim/worlds/arena.world'
STATE = ('    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so"><ros><namespace>/gazebo</namespace></ros>'
         '<update_rate>100</update_rate></plugin>\n')


def box_sdf(name, sx, sy, h, material='Wood'):
    """A static box whose model origin is its bottom centre (spawn it at z = 0): SDF string for /spawn_entity."""
    return (f'<?xml version="1.0"?><sdf version="1.6"><model name="{name}"><static>1</static><link name="l">'
            f'<pose>0 0 {h / 2:.4f} 0 0 0</pose>'
            f'<collision name="c"><geometry><box><size>{sx} {sy} {h}</size></box></geometry></collision>'
            f'<visual name="v"><geometry><box><size>{sx} {sy} {h}</size></box></geometry><material><script>'
            f'<uri>file://media/materials/scripts/gazebo.material</uri><name>Gazebo/{material}</name></script></material>'
            f'</visual></link></model></sdf>')


def rough_cells(x0, y0, nx, ny, cell, h_lo, h_hi, seed):
    """nx * ny square blocks of side `cell` from corner (x0, y0), heights uniform in [h_lo, h_hi] (at least 2 mm, so every
    block has a collision box): list of (cx, cy, h)."""
    rng = random.Random(seed)
    return [(x0 + (i + 0.5) * cell, y0 + (j + 0.5) * cell, max(0.002, rng.uniform(h_lo, h_hi))) for i in range(nx) for j in range(ny)]


def rough_sdf(name, cells, cell, material='Grey'):
    """One static model holding a box per cell (cx, cy, h) in world coordinates: spawn it at the origin."""
    parts = []
    for k, (cx, cy, h) in enumerate(cells):
        g = f'<geometry><box><size>{cell} {cell} {h:.4f}</size></box></geometry>'
        parts.append(f'<collision name="c{k}"><pose>{cx:.4f} {cy:.4f} {h / 2:.4f} 0 0 0</pose>{g}</collision>'
                     f'<visual name="v{k}"><pose>{cx:.4f} {cy:.4f} {h / 2:.4f} 0 0 0</pose>{g}<material><script>'
                     f'<uri>file://media/materials/scripts/gazebo.material</uri><name>Gazebo/{material}</name></script>'
                     f'</material></visual>')
    return (f'<?xml version="1.0"?><sdf version="1.6"><model name="{name}"><static>1</static><link name="l">'
            + ''.join(parts) + '</link></model></sdf>')


if __name__ == '__main__':
    w = ARENA.read_text()
    (HERE / 's11_arena.world').write_text(w.replace('</world>', STATE + '</world>'))
    print('wrote', HERE / 's11_arena.world')
