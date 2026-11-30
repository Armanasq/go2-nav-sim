"""Stage 15 plumbing (nothing here decides a result): load the stage 5 module without copying it, write scene files next to this
stage, run motion-lab code in a scene of our own, aggregate the worst case over seeds, draw the per-seed threshold figure.
Named ti_common because modules/common.py must stay importable. The acceptance hash covers task_<id>.py only, so every number
and every rule that decides a result is in the task file."""
import contextlib
import importlib.util
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
import motionlab as ml  # noqa: E402
import mujoco  # noqa: E402
import sim  # noqa: E402
from common import SCENE_XML  # noqa: E402  (modules/common.py)

SCENES = HERE / 'scenes'
R_FOOT = sim.FOOT_RADIUS
FOOT_SOLIMP = '0.015 1 0.022'


def stage(name):
    """Import tasks/<name>/run.py once as a module (stage 5: s05_terrain) and point its scene writer at this stage's scenes/
    (same depth below the repository root, so the include path of the Go2 model still holds, as 11.05's mujoco_path does)."""
    key = f'_stage_{name}'
    if key not in sys.modules:
        d = ROOT / 'tasks' / name
        if str(d) not in sys.path:
            sys.path.append(str(d))
        spec = importlib.util.spec_from_file_location(key, d / 'run.py')
        mod = importlib.util.module_from_spec(spec)
        sys.modules[key] = mod
        spec.loader.exec_module(mod)
        mod.G.SCENES = SCENES
        SCENES.mkdir(exist_ok=True)
    return sys.modules[key]


def write_scene(name, geoms, floor_z=0.0, floor=True, assets=''):
    """scene.xml with the Go2 include path made valid from scenes/, the floor plane moved to floor_z (or removed), `geoms`
    (MJCF text: geoms, or bodies with joints) added to the world body and `assets` (MJCF text) before the world body."""
    xml = SCENE_XML.read_text()
    rel = pathlib.Path('../../../modules/assets/unitree_go2')
    xml = xml.replace('<include file="go2.xml"/>', f'<include file="{rel}/go2.xml"/>\n  <compiler meshdir="{rel}/assets"/>')
    plane = '<geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>'
    assert plane in xml
    new = f'<geom name="floor" size="0 0 0.05" pos="0 0 {floor_z}" type="plane" material="groundplane"/>' if floor else ''
    xml = xml.replace(plane, new + '\n    ' + '\n    '.join(geoms))
    if assets:
        xml = xml.replace('<worldbody>', assets + '\n  <worldbody>', 1)
    SCENES.mkdir(exist_ok=True)
    path = SCENES / f'{name}.xml'
    path.write_text(xml)
    return path


def friction_attr(mu):
    """Terrain contact parameters that win over the foot's (priority 2 against the foot's 1), with the foot's solimp."""
    return f' priority="2" condim="6" friction="{mu:.4f} 0.02 0.01" solimp="{FOOT_SOLIMP}"'


@contextlib.contextmanager
def in_scene(path):
    """Make sim.load() (used by motionlab.perturbed_start and evaluate) load `path` instead of the empty floor scene."""
    old = sim.load

    def load(scene=True):
        m = mujoco.MjModel.from_xml_path(str(path))
        m.vis.global_.offwidth, m.vis.global_.offheight = max(m.vis.global_.offwidth, sim.MAX_W), max(m.vis.global_.offheight, sim.MAX_H)
        return m, mujoco.MjData(m)
    sim.load = load
    try:
        yield
    finally:
        sim.load = old


def run_chain(m, d, skills, rec=None, monitor=None):
    """motionlab.sequence without the in-runner check: the scene has contact geometry the check cannot tell from a collision
    (it counts every non-floor contact as self_collision and sweeps a robot-only state), so the plan is checked on the robot-only
    model by preflight() and the skills run with feasibility=False. Stops at the first skill that does not succeed."""
    out = []
    for s in skills:
        r = ml.run_skill(m, d, s, rec, monitor, feasibility=False)
        out.append(r)
        if r['status'] != 'success':
            break
    return out


def preflight(seed, entry, plan, lift='FL'):
    """motionlab.check of com_shift(lift) followed by plan(m, d) on the robot-only model at the seed's perturbed start (the same
    draws as in the scene: perturbed_start draws friction, payload and joint offsets from the seed in that order). plan(m, d)
    is built from the posture after the shift. Returns (report, m, d, shift)."""
    m, d, _ = ml.perturbed_start(seed, entry['conditions'])
    shift = ml.com_shift(lift).plan(m, d)
    d2 = mujoco.MjData(m); d2.qpos[:] = d.qpos; d2.qpos[7:19] = shift.q[-1]; mujoco.mj_forward(m, d2)
    return ml.check(m, d, shift.then(plan(m, d2))), m, d, shift


def contact_wrench(m, d, geom, other=None):
    """Sum over the contacts of `geom` (with `other` if given): force on `geom` (3, world), and the list of (point, force on geom)."""
    f6, F, pts = np.zeros(6), np.zeros(3), []
    for i in range(d.ncon):
        c = d.contact[i]
        if geom not in (c.geom1, c.geom2) or (other is not None and other not in (c.geom1, c.geom2)):
            continue
        mujoco.mj_contactForce(m, d, i, f6)
        f = c.frame.reshape(3, 3).T @ f6[:3]                 # world force on geom2 (the normal points from geom1 to geom2)
        f = f if c.geom2 == geom else -f
        F += f; pts.append((c.pos.copy(), f))
    return F, pts


def worst(rows, lower=(), higher=(), all_true=(), any_true=()):
    """Worst case over per-seed dicts: max of `lower` keys, min of `higher` keys, False if any is False for `all_true`, True if
    any is True for `any_true`. A key missing or None in some row makes the aggregate None, which fails its check."""
    out = {}
    for ks, f in ((lower, max), (higher, min)):
        for k in ks:
            v = [r.get(k) for r in rows]
            out[k] = None if any(x is None for x in v) else float(f(v))
    for k in all_true:
        out[k] = bool(all(r.get(k) is True for r in rows))
    for k in any_true:
        out[k] = bool(any(r.get(k) is True for r in rows))
    return out


def threshold_figure(rows, entry, path, title, keys=None):
    """One column per check with a threshold, one dot per seed, value / threshold (1 = the threshold, green inside)."""
    import figstyle as fs
    import matplotlib.pyplot as plt
    ks = [(k, list(v.items())[0]) for k, v in entry['checks'].items() if k in (keys or entry['checks'])
          and list(v.items())[0][0] in ('max', 'min') and list(v.items())[0][1] != 0]
    ks = [(k, op, x) for k, (op, x) in ks if all(isinstance(r.get(k), (int, float)) and not isinstance(r.get(k), bool) for r in rows)]
    fig, ax = plt.subplots(figsize=(max(5.0, 0.9 * len(ks) + 1.5), 3.2))
    for i, (k, op, x) in enumerate(ks):
        v = np.array([r[k] for r in rows], float) / x
        good = v <= 1 if op == 'max' else v >= 1
        ax.scatter(np.full(len(v), i) + np.linspace(-0.15, 0.15, len(v)), v, s=12, color=[fs.C['good'] if g else fs.C['bad'] for g in good])
    ax.axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax.set_xticks(range(len(ks)), [k.replace('_', ' ') for k, _, _ in ks], rotation=35, ha='right', fontsize=7)
    ax.set(ylabel='value / threshold', title=title)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def write_nominal_scenes():
    """Write the nominal scene of every new task (the scenes/ files the README names). python ti_common.py"""
    for tid in ('TI03', 'TI08', 'TI10', 'TI11', 'TI12', 'TI13'):
        spec = importlib.util.spec_from_file_location(f't_{tid}', HERE / f'task_{tid}.py')
        mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
        print(mod.nominal_scene())


if __name__ == '__main__':
    write_nominal_scenes()
