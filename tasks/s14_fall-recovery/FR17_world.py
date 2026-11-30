"""FR17 helpers: the module 15 box mission model with the stage's friction and payload draw, and the shove."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills')); sys.path.insert(0, str(HERE))
import motionlab as ml  # noqa: E402,F401
import sim  # noqa: E402
import mujoco  # noqa: E402
import scenes as S  # noqa: E402
import navigation as N  # noqa: E402

RES, XR, YR = 0.05, (-1.0, 5.5), (-3.0, 3.0)


def mission_model(seed, conditions=None):
    """(m, d, cond): the box world with friction scale and payload drawn as scenes.scene does (same rng order)."""
    c = {**S.CONDITIONS, **(conditions or {})}
    rng = np.random.default_rng(seed)
    m, d = N.build_model(S.NAV['world'])
    k, pay = rng.uniform(*c['friction_scale']), rng.uniform(*c['payload_kg'])
    m.geom_friction[:, 0] *= k
    m.body_mass[sim.index(m).base] += pay
    mujoco.mj_setConst(m, d)
    return m, d, dict(seed=int(seed), friction_scale=float(k), payload_kg=float(pay))


def navigator():
    occ, org = N.occupancy(S.NAV['world'], RES, XR, YR)
    return N.Navigator(occ, RES, org, S.NAV['goal'])
