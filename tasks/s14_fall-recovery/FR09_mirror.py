"""FR09 mirror test: reflect FR08's left-side start through the world plane y = 0, run the FR09 skill on it, and compare the base
path with FR08's own run, reflected back. If the skill is the mirror of the original, the two paths agree to the level the contact
solver breaks symmetry. Writes results/FR09_mirror.json. Own run: .venv-modules/bin/python FR09_mirror.py (no rendering)."""
import json
import pathlib
import sys

import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR09 as T  # noqa: E402
import scenes as S  # noqa: E402
import motionlab as ml  # noqa: E402

F8 = T.F8

def reflect_state(d):
    """qpos of the mirror-image robot: position y -> -y, R -> P R P (quaternion (w, x, y, z) -> (w, -x, y, -z)), joints by T.mirror_q."""
    q = d.qpos.copy()
    q[:3] = d.qpos[:3] * [1, -1, 1]; q[3:7] = d.qpos[3:7] * [1, -1, 1, -1]; q[7:] = T.mirror_q(d.qpos[7:])
    return q


def main(seeds=(0, 1, 2)):
    out = []
    for s in seeds:
        m, d, cond = S.fallen(s, 'left')
        qm = reflect_state(d)
        sk8, _ = F8.make_skill()
        r8 = ml.run_skill(m, d, sk8, None, feasibility=False)
        lg8 = r8['log']
        m2, d2, _ = S.fallen(s, 'left')
        d2.qpos[:] = qm; d2.qvel[:] = 0
        mujoco.mj_forward(m2, d2)
        sk9, _ = T.make_skill()
        r9 = ml.run_skill(m2, d2, sk9, None, feasibility=False)
        lg9 = r9['log']
        n = min(len(lg8['t']), len(lg9['t']))
        b8 = lg8['base'][:n, :3] * [1, -1, 1]; b9 = lg9['base'][:n, :3]
        dev = np.linalg.norm(b8 - b9, axis=1)
        out.append(dict(seed=s, status_left=r8['status'], status_right=r9['status'], t_left=r8['metrics']['completion_s'],
                        t_right=r9['metrics']['completion_s'], max_base_dev_m=float(dev.max()), dev_at_1s_m=float(dev[np.searchsorted(lg8['t'][:n] - lg8['t'][0], 1.0)]),
                        tilt_dev_deg=float(np.abs(lg8['tilt'][:n] - lg9['tilt'][:n]).max())))
        print(out[-1], flush=True)
    (HERE / 'results' / 'FR09_mirror.json').write_text(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
