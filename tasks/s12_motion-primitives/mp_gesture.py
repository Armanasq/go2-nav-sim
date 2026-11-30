"""Code shared by the foot-gesture tasks of stage 12 (MP05 to MP08, MP11): run the gesture skill sequence (com_shift, gesture,
return_to_stand) from mp_common, collect the numbers every such task reports, and polyline distances that are exact for the
plan (a point-to-segment distance, so the sampling of the curve does not enter). Every task file that imports this module states
PIN, the first 12 hex digits of the sha256 of this file; the stage hash of a task covers the task file only, so the pin puts this
file under the same freeze (see mp_common.py)."""
import hashlib
import pathlib

import numpy as np

import mp_common as mc

ml = mc.ml


def pin(expected):
    got = hashlib.sha256(pathlib.Path(__file__).read_bytes()).hexdigest()[:12]
    if got != expected:
        raise RuntimeError(f'mp_gesture.py is {got}, the task file pins {expected}: re-pin and log the change')


# ---- geometry ----------------------------------------------------------------------------------------------------------------

def poly_dist(P, V, chunk=256):
    """Distance from each point of P (n, 3) to the polyline through V (k, 3): point-to-segment, exact on straight segments."""
    A, Bv = V[:-1], V[1:]
    e = Bv - A
    L2 = np.maximum((e ** 2).sum(1), 1e-30)
    out = np.empty(len(P))
    for i in range(0, len(P), chunk):
        p = P[i:i + chunk, None, :]
        w = np.clip(((p - A) * e).sum(-1) / L2, 0, 1)
        out[i:i + chunk] = np.sqrt(((p - (A + w[..., None] * e)) ** 2).sum(-1)).min(1)
    return out


def hausdorff_poly(points, curve, n=20000):
    """Symmetric Hausdorff distance between a point sequence (joined as a polyline) and curve(s), s in [0, 1]."""
    C = curve(np.linspace(0, 1, n))
    return float(max(poly_dist(points, C).max(), poly_dist(C[::10], points).max()))


def joint_jump_ratio(tr):
    """Largest joint step between two samples over max|qd| DT: 1 for a smooth plan, many for an IK branch flip."""
    return float(np.abs(np.diff(tr.q, axis=0)).max() / (np.abs(tr.qd).max() * ml.DT))


def curve_samples(tr, info):
    """Index range of the plan samples on the curve (between the lift and the lower)."""
    t0, t1 = info['t_curve']
    return (tr.t >= t0 - 1e-9) & (tr.t <= t1 + 1e-9)


def plan_trace(m, tr, info, leg):
    """Base-frame foot positions of the plan on the curve (module 04 FK of the IK joint angles) and their times."""
    k = curve_samples(tr, info)
    return mc.foot_trace(m, tr.q[k], leg), tr.t[k]


def plan_residual(m, tr, leg):
    """Largest distance between the FK of the planned joint angles and the planned foot target (IK exactness), whole plan."""
    i = mc.LEGS.index(leg)
    k = ~np.isnan(tr.feet[:, i, 0])
    return float(np.linalg.norm(mc.foot_trace(m, tr.q[k], leg) - tr.feet[k, i], axis=1).max())


# ---- running the gesture ----------------------------------------------------------------------------------------------------

def gesture_run(m, d, rec, leg, make_curve, T_curve, monitor=None, **kw):
    """com_shift, gesture, return_to_stand with run_skill. Returns (row, extra): row holds the numbers every gesture task
    judges (success_rate and n_falls always); extra = dict(results, box, trace, tau) with the measured base-frame foot trace and
    the plan time of its samples on the curve, or None when a skill failed."""
    out, box = mc.run_gesture(m, d, leg, make_curve, T_curve, rec=rec, monitor=monitor, **kw)
    ok, fell = mc.run_ok(out)
    if len(out) < 3 or not ok:
        return dict(success_rate=0.0, n_falls=int(fell), reason=[f"{r['skill']}: {r['status']} {r['reason']}" for r in out]), None
    g = out[1]
    k = g['metrics']
    row = dict(success_rate=1.0, n_falls=int(fell), foot_rms_error_m=k['foot_rms_error_m'], joint_rms_error_rad=k['joint_rms_error_rad'],
               max_foot_slip_m=max(r['metrics']['max_foot_slip_m'] for r in out),
               peak_torque_frac=max(r['metrics']['peak_torque_frac'] for r in out),
               contact_consistency=min(r['metrics']['contact_consistency'] for r in out),
               max_tilt_deg=max(r['metrics']['max_tilt_deg'] for r in out),
               com_margin_m=float(g['feasibility']['worst']['com_margin']), completion_s=k['completion_s'])
    mask = mc.curve_phase(g['log'], *box['t_curve'])
    return row, dict(results=out, box=box, trace=mc.foot_trace(m, g['log']['q'][mask], leg), tau=g['log']['tau_ref'][mask],
                     t=g['log']['t'][mask], mask=mask)
