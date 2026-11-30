"""Evaluation protocol, registry and stage runner.

Held-out protocol. Each acceptance entry fixes, before any held-out run: the checks (thresholds), tuning_seeds, heldout_seeds
(disjoint) and the perturbation conditions; the task file task_<id>.py fixes the skill spec (moves, gains, tolerances, safety)
and how the measured values are computed. Tuning runs may be repeated while the skill is developed; they never produce a
`verified` status. The first held-out run writes a hash of the entry and the task file to acceptance.lock.json; a later
held-out run with a different hash is refused (ProtocolError) until acceptance.json "changes" holds an entry
{id, old_hash, reason} naming the frozen hash. That entry is then stored in the lock with the new hash. A deleted lock entry
does not reopen a task: the hash recorded in results/<id>.json counts as frozen. A check passes only if the worst seed
passes it.

Registry. save_skill() writes library/<name>.json (the data spec of the skill + its held-out evidence) and refuses anything
not verified on held-out seeds. load_skill() + build() turn a saved spec back into a Skill."""
import argparse
import datetime
import hashlib
import importlib.util
import json
import os
import pathlib
import time

import mujoco
import numpy as np

import sim
from .skill import Safety, Skill, anything, balance_hold, joint_ct, joint_pdg, run_skill, standing
from .trajectory import Traj, body_shift, interpolate, keyframes

LIBRARY = pathlib.Path(__file__).resolve().parents[1] / 'library'
CONDITIONS = dict(joint_offset_sd_rad=0.03, friction_scale=[0.5, 1.0], payload_kg=[0.0, 1.5], settle_s=0.5)
LOWER_BETTER = ('completion_s', 'joint_rms_error_rad', 'joint_max_error_rad', 'foot_rms_error_m', 'jerk_rms_rad_s3',
                'max_tilt_deg', 'max_tilt_est_deg', 'attitude_est_error_deg', 'energy_J', 'peak_torque_frac',
                'max_foot_slip_m', 'base_z_min_m')
HIGHER_BETTER = ('contact_consistency',)


class ProtocolError(RuntimeError):
    pass


# ---- perturbed start ------------------------------------------------------------------------------------------------------

def perturbed_start(seed, conditions=None):
    """Fresh model and data, the Go2 standing in a perturbed condition drawn from seed: every geom's sliding friction scaled
    (MuJoCo combines a pair by the maximum, so the foot-floor coefficient scales the same), a payload added to the base, the
    standing joint angles offset by Gaussian noise; then settle_s of module 07 stance computed torque holding that posture.
    Returns (m, d, the drawn condition)."""
    c = {**CONDITIONS, **(conditions or {})}
    rng = np.random.default_rng(seed)
    m, d = sim.load()
    k, pay = rng.uniform(*c['friction_scale']), rng.uniform(*c['payload_kg'])
    m.geom_friction[:, 0] *= k
    m.body_mass[sim.index(m).base] += pay
    mujoco.mj_setConst(m, d)                                    # body_subtreemass and friends follow the new mass
    q0 = sim.Q_STAND + rng.normal(0, c['joint_offset_sd_rad'], 12)
    sim.place_on_ground(m, d, q0)
    hold = joint_ct()(m, lambda d: (q0, np.zeros(12), np.zeros(12), np.ones(4, bool)))
    sim.run(m, d, hold, c['settle_s'])
    return m, d, dict(seed=int(seed), friction_scale=float(k), payload_kg=float(pay), q0=q0.tolist())


# ---- evaluation and judging ------------------------------------------------------------------------------------------------

def _seeds(entry):
    tune, held = list(entry['tuning_seeds']), list(entry['heldout_seeds'])
    if set(tune) & set(held):
        raise ProtocolError(f'tuning and held-out seeds overlap: {sorted(set(tune) & set(held))}')
    return {'tuning': tune, 'heldout': held}


def evaluate(skill, entry, split='tuning', rec_seed=None, rec_factory=None):
    """Run `skill` once per seed of the split from perturbed_start(seed, entry['conditions']). rec_factory(m) -> Recorder
    is used for seed rec_seed. Returns (measured: worst case over seeds + success_rate + n_falls, runs: per-seed results)."""
    runs = []
    for s in _seeds(entry)[split]:
        m, d, cond = perturbed_start(s, entry.get('conditions'))
        rec = rec_factory(m) if rec_factory and s == rec_seed else None
        r = run_skill(m, d, skill, rec)
        if rec is not None:
            r['video'] = rec.close(); r['still'] = rec.still(d, pathlib.Path(r['video']).with_suffix('.png')) if r['video'] else None
            rec.__exit__()
        runs.append(dict(r, condition=cond))
    measured = dict(success_rate=float(np.mean([r['status'] == 'success' for r in runs])),
                    n_falls=int(sum(r.get('metrics', {}).get('fell', False) for r in runs)), n_seeds=len(runs))
    for k in LOWER_BETTER + HIGHER_BETTER:
        vals = [r['metrics'][k] for r in runs if r.get('metrics', {}).get(k) is not None]
        if vals:
            measured[k] = float(max(vals) if k in LOWER_BETTER else min(vals))
    return measured, runs


def judge(checks, measured):
    """{key: {max|min|equals: x}} against measured. A missing key fails. Returns (per-check dict, all passed)."""
    out, ok = {}, True
    for key, rule in checks.items():
        (op, x), = rule.items()
        v = measured.get(key)
        p = v is not None and bool(v <= x if op == 'max' else v >= x if op == 'min' else v == x)
        out[key] = dict(value=v, rule=f'{op} {x}', passed=p); ok &= p
    return out, ok


def task_file(stage_dir, tid):
    return pathlib.Path(stage_dir) / f'task_{tid.replace(".", "_")}.py'


def _entry_hash(entry, task_src=None):
    """Hash of the frozen part of an acceptance entry and of the task file's bytes (None when there is no task file)."""
    keep = {k: entry.get(k) for k in ('checks', 'tuning_seeds', 'heldout_seeds', 'conditions')}
    if task_src is not None:            # ponytail: the task file only; helpers it imports from elsewhere are not covered
        keep['task_sha256'] = hashlib.sha256(task_src).hexdigest()
    return hashlib.sha256(json.dumps(keep, sort_keys=True).encode()).hexdigest()[:16]


def stage_hash(stage_dir, tid, entry):
    f = task_file(stage_dir, tid)
    return _entry_hash(entry, f.read_bytes() if f.exists() else None)


def freeze(stage_dir, tid, entry, changes=()):
    """Before a held-out run: hash the entry and task_<tid>.py. First held-out run: record the hash. Same hash: accept.
    Different hash: accept only if `changes` (acceptance.json "changes") has an entry with id == tid, old_hash == the frozen
    hash and a non-empty reason; store it in the lock with the previous lock record. Returns the hash."""
    stage = pathlib.Path(stage_dir)
    path = stage / 'acceptance.lock.json'
    lock = json.loads(path.read_text()) if path.exists() else {}
    h = stage_hash(stage, tid, entry)
    old = lock.get(tid, {}).get('hash')
    res = stage / 'results' / f'{tid}.json'
    if old is None and res.exists():                            # lock entry deleted after a held-out run
        old = json.loads(res.read_text()).get('acceptance_hash')
    if old == h and tid in lock:
        return h
    rec = dict(hash=h, frozen=datetime.datetime.now().isoformat(timespec='seconds'))
    if old is not None and old != h:
        logged = [c for c in changes if isinstance(c, dict) and c.get('id') == tid and c.get('old_hash') == old
                  and str(c.get('reason', '')).strip()]
        if not logged:
            raise ProtocolError(f'{tid}: thresholds, seeds, conditions or {task_file(stage, tid).name} changed after the '
                                f'held-out run frozen as {old} (now {h}). Add {{"id": "{tid}", "old_hash": "{old}", '
                                f'"reason": ...}} to "changes" in acceptance.json to re-run.')
        rec.update(change=logged[-1], previous=lock.get(tid))
    lock[tid] = rec
    path.write_text(json.dumps(lock, indent=1) + '\n')
    return h


# ---- registry ---------------------------------------------------------------------------------------------------------------

def save_skill(spec, result, library=LIBRARY):
    """Save a verified movement as a reusable skill: library/<name>.json = {spec, evidence}. Refuses unverified work."""
    if result.get('split') != 'heldout' or result.get('status') != 'verified':
        raise ProtocolError(f'{spec["name"]}: only a skill verified on held-out seeds is saved '
                            f'(got split={result.get("split")}, status={result.get("status")})')
    build(spec)                                                 # the spec must rebuild
    path = pathlib.Path(library) / f'{spec["name"]}.json'; path.parent.mkdir(parents=True, exist_ok=True)
    ev = {k: result.get(k) for k in ('id', 'stage', 'command', 'acceptance_hash', 'measured', 'date')}
    path.write_text(json.dumps(dict(spec=spec, evidence=ev), indent=1, default=float) + '\n')
    return path


def load_skill(name, library=LIBRARY):
    return json.loads((pathlib.Path(library) / f'{name}.json').read_text())['spec']


CONTROLLERS = dict(joint_ct=joint_ct, joint_pdg=joint_pdg, balance_hold=balance_hold)
PRECONDITIONS = dict(standing=standing, anything=anything)


def build(spec):
    """Skill from a data spec:
        {name, kind: keyframes, frames: {name: [12]}, moves: [[frame, T], ...], interp,
         controller: {type, **gains}, precondition, safety: {...}, timeout, tol}
    or kind: body with moves [[body displacement (3,) m from the start pose, T], ...] (feet planted, body_shift),
    or kind: samples with t, q (N x 12), stance (N x 4) and approach_s (quintic move from the measured posture to q[0])."""
    ctl = dict(spec.get('controller', {'type': 'joint_ct'}))
    make = CONTROLLERS[ctl.pop('type')](**ctl)
    if spec['kind'] == 'keyframes':
        frames = {k: np.asarray(v, float) for k, v in spec['frames'].items()}
        plan = lambda m, d: keyframes(d.qpos[7:].copy(), spec['moves'], frames, spec.get('interp', 'quintic'))  # noqa: E731
    elif spec['kind'] == 'body':
        plan = lambda m, d: body_shift(m, d.qpos[7:].copy(), spec['moves'], spec.get('interp', 'quintic'))  # noqa: E731
    elif spec['kind'] == 'samples':
        t, q = np.asarray(spec['t'], float), np.asarray(spec['q'], float)
        st = np.asarray(spec['stance'], bool)
        qd = np.gradient(q, t, axis=0); body = Traj(t, q, qd, np.gradient(qd, t, axis=0), st)
        plan = lambda m, d: interpolate(d.qpos[7:].copy(), q[0], spec.get('approach_s', 1.0), 'quintic', st[0]).then(body)  # noqa: E731
    else:
        raise ValueError(f'unknown skill kind {spec["kind"]!r}')
    return Skill(spec['name'], plan, make, PRECONDITIONS[spec.get('precondition', 'standing')],
                 safety=Safety(**spec.get('safety', {})), timeout=spec.get('timeout', 1.0), tol=spec.get('tol', 0.03))


# ---- stage runner: python tasks/<stage>/run.py <id>|all [--split tuning|heldout] [--video] -----------------------------------

def stage_main(stage_dir, argv=None):
    """Dispatch to stage_dir/task_<id>.py (dots in the id become underscores), whose run(args) returns a dict with
    'measured' (and optionally 'outputs', 'per_seed', 'skill_spec'). Judges against acceptance.json, writes
    results/<id>.json (held-out) or results/<id>-tuning.json, and saves skill_spec to the library when verified."""
    stage = pathlib.Path(stage_dir).resolve()
    acc = json.loads((stage / 'acceptance.json').read_text())
    ids = [k for k in acc if not k.startswith('_') and k != 'changes']
    ap = argparse.ArgumentParser(prog=f'python {stage.name}/run.py')
    ap.add_argument('ids', nargs='+', help=f'task ids or all: {" ".join(ids)}')
    ap.add_argument('--split', choices=('tuning', 'heldout'), default='tuning')
    ap.add_argument('--video', action='store_true', help='record the demonstration (wrap in flock /tmp/go2_render.lock)')
    a = ap.parse_args(argv)
    todo = ids if a.ids == ['all'] else a.ids
    unknown = [i for i in todo if i not in ids]
    if unknown:
        ap.error(f'unknown ids {unknown}; known: {ids}')
    status = {}
    for tid in todo:
        entry = acc[tid]; _seeds(entry)
        h = freeze(stage, tid, entry, acc.get('changes', [])) if a.split == 'heldout' else None
        spec = importlib.util.spec_from_file_location(f'task_{tid}', task_file(stage, tid))
        mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
        t0 = time.time()
        args = argparse.Namespace(id=tid, split=a.split, video=a.video, entry=entry, stage=stage,
                                  figures=stage / 'figures', media=stage / 'media')
        out = mod.run(args)
        checks, ok = judge(entry['checks'], out['measured'])
        st = ('verified' if ok else 'failed') if a.split == 'heldout' else ('tuning-pass' if ok else 'tuning-fail')
        res = dict(id=tid, stage=stage.name, title=entry.get('title'), split=a.split, status=st, checks=checks,
                   measured=out['measured'], seeds=entry[f'{a.split}_seeds'], acceptance_hash=h,
                   outputs=out.get('outputs', []), per_seed=out.get('per_seed', []),
                   details={k: v for k, v in out.items() if k not in ('measured', 'per_seed', 'outputs', 'skill_spec')},
                   command=f'python {stage.name}/run.py {tid} --split {a.split}', mujoco=mujoco.__version__,
                   wall_s=round(time.time() - t0, 1), load_avg_1min=round(os.getloadavg()[0], 1),
                   date=datetime.date.today().isoformat())
        if st == 'verified' and out.get('skill_spec'):
            res['library'] = str(save_skill(out['skill_spec'], res).relative_to(LIBRARY.parents[1]))
        (stage / 'results').mkdir(exist_ok=True)
        name = tid if a.split == 'heldout' else f'{tid}-tuning'
        (stage / 'results' / f'{name}.json').write_text(json.dumps(res, indent=1, default=float) + '\n')
        print(f'{tid} {st}: ' + ', '.join(f'{k}={v["value"]:.4g}' if isinstance(v['value'], float) else f'{k}={v["value"]}'
                                       for k, v in checks.items()), flush=True)
        status[tid] = st
    return status
