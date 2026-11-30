"""Code shared by the tasks of stage 12 (motion primitives). Every task_<id>.py states PIN, the first 12 hex digits of the
sha256 of this file, and refuses to run when it differs: the frozen hash of a task (motionlab.protocol.freeze) covers the
task file only, so pinning the helper in the task file puts this file under the same freeze. Changing this file therefore
means re-pinning every task and logging the change in acceptance.json "changes" for each task that was already frozen.

Contents: the seed loop (seed_loop), worst-seed aggregation, the foot gesture (lift, curve, lower) executed after a CoM shift,
geometry measures on a measured foot trace, a recorder that draws the planned curve and the foot trail, and a per-seed
value/threshold panel."""
import hashlib
import pathlib
import sys

import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
from common import LEGS  # noqa: E402

FL_UP = (False, True, True, True)


def pin(expected):
    got = hashlib.sha256(pathlib.Path(__file__).read_bytes()).hexdigest()[:12]
    if got != expected:
        raise RuntimeError(f'mp_common.py is {got}, the task file pins {expected}: re-pin and log the change')


# ---- seeds and aggregation ----------------------------------------------------------------------------------------------

def aggregate(rows, rules):
    """Worst seed per key. rules = {key: 'max' | 'min' | 'all' | 'sum'}; rows without the key are skipped."""
    out = {}
    for k, how in rules.items():
        v = [r[k] for r in rows if r.get(k) is not None]
        if not v:
            continue
        out[k] = (float(max(v)) if how == 'max' else float(min(v)) if how == 'min' else bool(all(v)) if how == 'all'
                  else float(sum(v)))
    return out


def seed_loop(args, seed_fn, rules, figure_fn, name, cam=None, overlay=False, extra=None):
    """Run seed_fn(m, d, cond, rec, entry) on every seed of args.split from motionlab.perturbed_start. It returns a dict of
    scalars (and bools); keys starting with '_' hold arrays for the figure and are not stored. The first seed is recorded when
    args.video. Returns the dict that motionlab.stage_main expects."""
    entry, seeds = args.entry, args.entry[f'{args.split}_seeds']
    rows, video, still = [], None, None
    for s in seeds:
        m, d, cond = ml.perturbed_start(s, entry['conditions'])
        rec = None
        if args.video and s == seeds[0]:
            rec = TraceRecorder(m, args.media / f'{args.id}_{name}.mp4', **{**dict(width=960, height=540, distance=1.5,
                                azimuth=150, elevation=-12, contacts=True), **(cam or {})})
        row = seed_fn(m, d, cond, rec, entry)
        if rec is not None:
            video = rec.close(); still = rec.still(d, args.media / f'{args.id}_{name}.png'); rec.__exit__()
        rows.append(dict(seed=int(s), friction_scale=cond['friction_scale'], payload_kg=cond['payload_kg'], **row))
    measured = aggregate(rows, rules)
    measured['n_seeds'] = len(rows)
    if extra:
        measured.update(extra(rows))
    fig = f'{args.id}_{name}' + ('' if args.split == 'heldout' else '_tuning')
    figure_fn(rows, entry, measured, args.figures / fig)
    per_seed = [{k: v for k, v in r.items() if not k.startswith('_')} for r in rows]
    outputs = [f'figures/{fig}.png'] + ([f'media/{video.name}', f'media/{pathlib.Path(still).name}'] if video else [])
    return dict(measured=measured, per_seed=per_seed, outputs=outputs)


def stitch(results, f):
    """Time (s from the first skill's start) and f(log) of a list of run_skill results laid end to end."""
    t, y, off = [], [], 0.0
    for r in results:
        if 'log' not in r:
            continue
        t.append(r['log']['t'] + off); y.append(f(r['log'])); off += r['t_end'] - r['t_start']
    return np.concatenate(t), np.concatenate(y)


def run_ok(results):
    """(all skills succeeded, any fell) over a list of run_skill results."""
    return all(r['status'] == 'success' for r in results), any(r.get('metrics', {}).get('fell', False) for r in results)


# ---- geometry of a measured foot trace ----------------------------------------------------------------------------------

def foot_trace(m, Q, leg):
    """Base-frame foot positions (N, 3) for joint angles Q (N, 12): module 04 forward kinematics."""
    i = LEGS.index(leg); L = ml.legs(m)[i]
    return np.array([L.fk(q[3 * i:3 * i + 3]) for q in Q])


def dist_to_curve(points, curve, n=4000):
    """Distance from each point to the polyline of curve(s), s in [0, 1] sampled n times."""
    C = curve(np.linspace(0, 1, n))
    return np.sqrt(((points[:, None, :] - C[None, ::2, :]) ** 2).sum(-1)).min(1)


def hausdorff(points, curve, n=2000):
    """Symmetric Hausdorff distance between a point set and the curve."""
    C = curve(np.linspace(0, 1, n))
    D = np.sqrt(((points[:, None, :] - C[None]) ** 2).sum(-1))
    return float(max(D.min(1).max(), D.min(0).max()))


def curve_phase(log, t0, t1):
    """Samples of a run log whose reference time lies in [t0, t1]."""
    return (log['tau_ref'] >= t0) & (log['tau_ref'] <= t1) & log['running']


# ---- the foot gesture: lift, curve, lower, executed after a CoM shift --------------------------------------------------------

def gesture_plan(m, q, leg, make_curve, T_curve, h=0.05, T_lift=0.8):
    """Plan from the measured posture q: leg's foot rises h in T_lift, follows make_curve(p0) (a curve starting at p0 = foot
    + h) in T_curve, comes back to p0's curve end and lowers to the start. The lifted leg is planned as swing throughout, the
    other three as stance. Returns (Traj, info) with info = f (start foot), p0, curve, t_curve = (t0, t1)."""
    i = LEGS.index(leg); f = ml.legs(m)[i].fk(q[3 * i:3 * i + 3]); p0 = f + [0, 0, h]
    curve = make_curve(p0); p1 = curve(np.array([1.0]))[0]
    up = ml.foot_paths(m, q, {leg: ml.line(f, p0)}, T_lift)
    cur = ml.foot_paths(m, up.q[-1], {leg: curve}, T_curve)
    to_start = ml.foot_paths(m, cur.q[-1], {leg: ml.line(p1, f)}, T_lift)
    tr = up.then(cur).then(to_start).then(ml.hold(to_start.q[-1], 0.3))
    return tr, dict(f=f, p0=p0, p1=p1, curve=curve, t_curve=(T_lift, T_lift + T_curve), i=i)


def gesture_skills(leg, make_curve, T_curve, h=0.05, T_lift=0.8, margin=0.04, box=None):
    """[com_shift(leg), gesture, return_to_stand()]; box (a dict) receives the gesture's info each time it is planned."""
    def plan(m, d):
        tr, info = gesture_plan(m, d.qpos[7:19].copy(), leg, make_curve, T_curve, h, T_lift)
        if box is not None:
            box.update(info, traj=tr)
        return tr
    return [ml.com_shift(leg, margin), ml.Skill(f'gesture_{leg}', plan), ml.return_to_stand()]


def run_gesture(m, d, leg, make_curve, T_curve, rec=None, monitor=None, box=None, **kw):
    """Run com_shift, gesture and return_to_stand in order with run_skill; stops at the first failure. Returns the results."""
    box = {} if box is None else box
    sk = gesture_skills(leg, make_curve, T_curve, box=box, **kw)
    out = []
    for s in sk:
        if rec is not None and s.name.startswith('gesture'):                     # draw the planned curve before it moves
            tr, info = gesture_plan(m, d.qpos[7:19].copy(), leg, make_curve, T_curve, kw.get('h', 0.05), kw.get('T_lift', 0.8))
            rec.show(leg, info['curve'])
        r = ml.run_skill(m, d, s, rec, monitor if s.name.startswith('gesture') else None)
        out.append(r)
        if r['status'] != 'success':
            break
    return out, box


# ---- recorder with the planned curve and the foot trail ---------------------------------------------------------------------

class TraceRecorder(sim.Recorder):
    """sim.Recorder that also draws, in every frame, the planned curve (amber, base frame carried by the base pose) and the
    trail of the foot named by show(): small spheres added to the scene, no model change."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.leg, self.curve, self.trail = None, None, []

    def show(self, leg, curve):
        self.leg, self.curve, self.trail = leg, curve, []

    def render(self, d):
        if not self.ok:
            return None
        self.renderer.update_scene(d, camera=self.cam, scene_option=self.opt)
        if self.leg is not None:
            scn = self.renderer.scene
            p, _, R = sim.base_pose(d)
            pts = [(R @ x + p, 0.004, (0.79, 0.52, 0.06, 1.0)) for x in self.curve(np.linspace(0, 1, 90))]
            f = sim.foot_positions(self.m, d)[LEGS.index(self.leg)]
            if not self.trail or np.linalg.norm(f - self.trail[-1]) > 0.004:
                self.trail.append(f.copy())
            pts += [(x, 0.003, (0.04, 0.45, 0.66, 1.0)) for x in self.trail[-300:]]
            for pos, r, rgba in pts:
                if scn.ngeom >= scn.maxgeom:
                    break
                mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([r, 0, 0]),
                                    np.asarray(pos, float), np.eye(3).ravel(), np.asarray(rgba, np.float32))
                scn.ngeom += 1
        return self.renderer.render()


# ---- figure panel ---------------------------------------------------------------------------------------------------------------

def ratio_panel(ax, rows, entry, measured):
    """One column per numeric max/min check: each seed's value over its threshold (min rules: threshold over value), 1 = limit.
    Checks that only exist as a task-level number are drawn from `measured`."""
    keys, k = [], 0
    for key, rule in entry['checks'].items():
        (op, x), = rule.items()
        if op == 'equals' or isinstance(x, bool) or x == 0:
            continue
        v = np.array([r[key] for r in rows if r.get(key) is not None] or [measured.get(key, np.nan)], float)
        ratio = v / x if op == 'max' else x / np.maximum(v, 1e-12)
        ax.scatter(np.full(len(ratio), k) + np.linspace(-0.15, 0.15, len(ratio)), np.clip(ratio, 0, 2.0), s=10,
                   color=[fs.C['good'] if r <= 1 else fs.C['bad'] for r in ratio])
        keys.append(key.replace('_', ' ')[:22]); k += 1
    ax.axhline(1.0, color=fs.C['bad'], lw=0.8, ls=':')
    ax.set_xticks(range(len(keys)), keys, rotation=70, ha='right', fontsize=6.5)
    ax.set(ylabel='value / threshold', title='per seed, 1 = limit', ylim=(0, 2.05))
