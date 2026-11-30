#!/usr/bin/env python3
"""4.15 fix: a speed-scheduled gait. CHAMP's phase generator has one gait (trot: leg clock offsets 0, .5, .5, 0). champ_4_15/ holds a
patched phase_generator.h + leg_controller.h that blend to a walk (duty 0.75, offsets 0, .5, .75, .25) below 0.13 m/s and back to
the trot above 0.17 m/s, with every leg phase continuous through the change. The patched CHAMP is built into /tmp/fix_73 (build.sh).
usage: python3 fix_4_15.py N     (stack restarted with the patched controller; runs the 0.05..0.30 m/s sweep N times)"""
import os, subprocess, sys
import numpy as np
_m = sys.modules['__main__']
R = _m if hasattr(_m, 'TASKS') else __import__('run')     # under `python3 run.py` the running module is __main__: share its node and state
import gait as g

HERE = R.HERE
PREFIX = '/tmp/fix_73/install'
SWEEP = R.SWEEP


def overlay(on):
    """Put the patched champ packages first on the environment that ros2 launch inherits (on) or take them out again (off)."""
    if on and not os.path.isdir(f'{PREFIX}/champ_base'):
        subprocess.run(['bash', str(HERE / 'champ_4_15/build.sh')], check=True)
    ap = [p for p in os.environ.get('AMENT_PREFIX_PATH', '').split(':') if p and not p.startswith(PREFIX)]
    ld = [p for p in os.environ.get('LD_LIBRARY_PATH', '').split(':') if p and not p.startswith(PREFIX)]
    if on:
        ap = [f'{PREFIX}/champ_base', f'{PREFIX}/champ'] + ap
        ld = [f'{PREFIX}/champ_base/lib', f'{PREFIX}/champ/lib'] + ld
    os.environ['AMENT_PREFIX_PATH'], os.environ['LD_LIBRARY_PATH'] = ':'.join(ap), ':'.join(ld)


def bring_up_scheduled():
    overlay(True)
    R.bring_up('default')
    R.STATE['gait'] = 'sched415'            # not the stack the other tasks expect: ensure() restarts it


def sweep(names):
    return [R.drive(m, [(6.0, v, 0, 0) for v in SWEEP]) for m in names]


def window(run, k):
    return run['pre'] + 6.0 * k + 2.0, run['pre'] + 6.0 * (k + 1)


def stats(run, k):
    ta, tb = window(run, k)
    s = g.gait_stats(run['ft'], R.swings_of(run), ta, tb)
    return None if s is None else dict(period_s=s['period'], duty=s['duty'], phase=s['phase'], window=(ta, tb))


def t415():
    """Task body for run.py: 3 sweeps with the scheduled gait; the gait counts as changed only if it changes in every run."""
    import math
    import matplotlib.pyplot as plt
    bring_up_scheduled()
    names = R.rep_names('4.15')
    runs = sweep(names)
    rows = []
    for run in runs:
        st = {}
        for k in (0, len(SWEEP) - 1):
            s = stats(run, k); assert s is not None
            ta, tb = s['window']
            i, j = np.searchsorted(run['t'], [ta, tb])
            v, _ = g.heading_speed(run['t'][i:j], run['x'][i:j], run['y'][i:j], run['yaw'][i:j])
            st[SWEEP[k]] = dict(period_s=s['period_s'], duty=s['duty'], phase={f: s['phase'][f] for f in g.FEET}, window=(ta, tb), speed=v)
        slow, fast = st[SWEEP[0]], st[SWEEP[-1]]
        changes = abs(slow['phase']['lh'] - fast['phase']['lh']) > 0.15 or abs(slow['duty'] - fast['duty']) > 0.1
        rows.append(dict(slow=slow, fast=fast, gait_changes_with_speed=bool(changes), min_base_z_m=float(run['z'].min())))
    met = dict(runs=rows, gait_changes_with_speed=all(r['gait_changes_with_speed'] for r in rows), n_runs=len(rows),
               source='champ_4_15/phase_generator.h: walk (offsets 0, .5, .75, .25, duty .75, 1 s stride) under 0.13 m/s, trot above 0.17 m/s, '
                      'phases continuous over a 2 s blend, 4 cm lateral body sway in the walk')
    run, r0 = runs[0], rows[0]
    fig, axs = plt.subplots(2, 1, figsize=(6.4, 3.8))
    for ax, s, vc in zip(axs, (r0['slow'], r0['fast']), (SWEEP[0], SWEEP[-1])):
        R.footfall_axes(ax, run, s['window'][0], s['window'][0] + 2.0)
        ax.set_title(f"vx {vc} m/s: duty factor {s['duty']:.2f}, lh phase {s['phase']['lh']:.2f}", fontsize=9)
    fig.suptitle('4.15 footfall at the slowest and fastest command: a walk, then a trot', fontsize=10)
    out = R.save(fig, '4-15_gait_types')
    overlay(False)
    R.bring_up('default')              # leave the stack the other tasks expect
    return met, out


if __name__ == '__main__':
    n = int(sys.argv[1])
    bring_up_scheduled()
    names = [f'4.15_walk_s{k}' for k in range(n)]
    for m, run in zip(names, sweep(names)):
        print(m, 'zmin', round(float(run['z'].min()), 3))
        for k, vc in enumerate(SWEEP):
            s = stats(run, k)
            print(vc, None if s is None else (round(s['period_s'], 2), round(s['duty'], 2), {f: None if p is None else round(p, 2) for f, p in s['phase'].items()}))
    R.node().send(); R.EXEC.shutdown(); R.SPIN[0].join(timeout=10); R.NODE.destroy_node()
    import rclpy; rclpy.try_shutdown()
