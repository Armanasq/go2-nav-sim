"""Feasibility check of a planned Traj, run before anything moves. Kinematic checks use the whole trajectory; the others
sweep it every `stride` samples with the base pose implied by the stance feet.

    joint_limit     q within the MJCF joint ranges
    joint_speed     |qd| <= the URDF speed limits (module 04 diffik.QD_MAX; the MJCF has none)
    reachable       every Cartesian foot target has an IK solution inside the limits (module 04), distance to the workspace
    stance_slip     the stance feet can stay where they are: the rigid fit (module 11 umeyama) of the body-frame stance feet
                    onto their world positions leaves a residual below 5 mm
    touchdown       a foot the plan turns from swing to stance is on the floor (within 5 mm) at that moment; a hold() or
                    interpolate() after a lift, left at their four-feet-down default, plans the lifted foot as planted
    self_collision  MuJoCo contacts between robot geoms at each swept pose (mj_fwdPosition), and robot-floor contacts of
    body_ground     anything other than a foot
    com_margin      CoM (module 08 com) inside the stance support polygon by min_margin (module 08 hull, margin)
    grf             a ground reaction force with fz >= 0, inside the friction pyramid and the torque limits, produces the
                    wrench the CoM acceleration needs (module 08 GRF QP); residual below 2 % of m g. It fails when the
                    plan asks the CoM to fall faster than g (feet would have to pull) or to push sideways beyond friction
    torque          rigid-body inverse dynamics with the stance feet held (module 07 contact_consistent_id) within the
                    actuator limits times torque_frac
The base pose follows from the stance feet: with three or more feet down, (R, p) = argmin sum |R f_i(q) + p - P_i|^2."""
from dataclasses import dataclass, field

import mujoco
import numpy as np

import balance as B                                            # module 08
import control as C                                            # module 07
import sim
from common import G, quat_to_R
from diffik import QD_MAX, distance_to_workspace               # module 04
from dynamics import Tree                                      # module 05
from estimation import umeyama                                 # module 11
from .trajectory import legs

SLIP_TOL = 0.005        # m, stance-foot fit residual accepted as rolling and soft-contact play, not a slip


@dataclass
class Limits:
    lo: np.ndarray
    hi: np.ndarray
    tau_max: np.ndarray
    qd_max: np.ndarray = field(default_factory=lambda: np.tile(QD_MAX, 4))
    mu: float = B.MU                 # inscribed pyramid; from_model reads the model's (possibly scaled) friction
    min_margin: float = 0.02         # m, as stage 3 (tasks/s03_posture-and-balance/lib.py MIN_MARGIN)
    torque_frac: float = 0.9         # keep 10 % of every actuator for feedback
    wrench_tol: float = 0.02         # fraction of m g

    @classmethod
    def from_model(cls, m, **kw):
        idx = sim.index(m)
        jid = m.dof_jntid[idx.qvel]
        mu = max(m.geom_friction[idx.feet, 0].max(), m.geom_friction[0, 0]) / np.sqrt(2)   # MuJoCo pairs take the max
        return cls(m.jnt_range[jid, 0].copy(), m.jnt_range[jid, 1].copy(), m.actuator_ctrlrange[idx.act, 1].copy(),
                   **{'mu': mu, **kw})


def _mat2quat(R):
    q = np.empty(4); mujoco.mju_mat2Quat(q, np.ascontiguousarray(R).ravel()); return q


def check(m, d, traj, limits=None, stride=5):
    """Check traj, starting from the measured state d. Returns a report: ok, failures [{check, t, value, limit}], worst
    {check: value}, and the swept poses (t, qpos) for preview()."""
    lim = limits or Limits.from_model(m)
    fails, worst = [], {}

    def flag(name, bad, value, limit, t):
        worst[name] = value
        if bad:
            fails.append(dict(check=name, t=float(t), value=value, limit=limit))

    # whole-trajectory kinematic checks
    over = np.maximum(lim.lo - traj.q, traj.q - lim.hi)                           # > 0 outside the range
    k = np.unravel_index(np.argmax(over), over.shape)
    flag('joint_limit', over[k] > 1e-9, float(over[k]), 0.0, traj.t[k[0]])
    sp = np.abs(traj.qd) / lim.qd_max
    k = np.unravel_index(np.argmax(sp), sp.shape)
    flag('joint_speed', sp[k] > 1, float(sp[k]), 1.0, traj.t[k[0]])
    L = legs(m)
    if traj.unreachable is not None and traj.unreachable.any():
        ks, ls = np.nonzero(traj.unreachable)
        dist = max(float(distance_to_workspace(L[i], traj.feet[j, i])) for j, i in zip(ks, ls))
        flag('reachable', True, dist, 0.0, traj.t[ks[0]])
    else:
        worst['reachable'] = 0.0

    # sweep: base pose from the stance feet, then collisions, support, forces, torques
    idx, T = sim.index(m), Tree(m)
    mass = float(m.body_subtreemass[idx.base])
    ks = np.unique(np.r_[np.arange(0, len(traj.t), stride), len(traj.t) - 1])
    p, _, R = sim.base_pose(d)
    Pw = sim.foot_positions(m, d)                                                 # world stance feet, start
    prev = traj.stance[0].copy()
    z_floor = float(np.median(Pw[:, 2]))                                          # foot-sphere centre height when down
    qpos, slip, td, t_td = np.zeros((len(ks), 19)), 0.0, 0.0, 0.0
    for n, j in enumerate(ks):
        q = traj.q[j]; st = traj.stance[j]
        f = np.array([Li.fk(q[3 * i:3 * i + 3]) for i, Li in enumerate(L)])
        for i in np.flatnonzero(st & ~prev):                                      # touchdown: foot fixed where it lands
            Pw[i] = R @ f[i] + p
            if abs(Pw[i, 2] - z_floor) > td:
                td, t_td = abs(Pw[i, 2] - z_floor), traj.t[j]
        if st.sum() >= 3:
            _, R, p = umeyama(f[st], Pw[st])
            slip = max(slip, float(np.linalg.norm(f[st] @ R.T + p - Pw[st], axis=1).max()))
        prev = st.copy()
        qpos[n] = np.r_[p, _mat2quat(R), q]
    flag('stance_slip', slip > SLIP_TOL, slip, SLIP_TOL, traj.t[ks[-1]])
    flag('touchdown', td > SLIP_TOL, td, SLIP_TOL, t_td)

    ts = traj.t[ks]
    com = np.array([B.com(T, x) for x in qpos])
    cdd = np.gradient(np.gradient(com, ts, axis=0), ts, axis=0) if len(ks) > 2 else np.zeros_like(com)
    feet_geoms = set(idx.feet.tolist())
    d2 = mujoco.MjData(m)

    def count(name, t):
        c, t0 = res[name]
        res[name] = (c + 1, t if t0 is None else t0)
    res = dict(self_collision=(0, None), body_ground=(0, None), com_margin=(np.inf, None), grf=(0.0, None),
               torque=(0.0, None))
    for n, j in enumerate(ks):
        d2.qpos[:] = qpos[n]; mujoco.mj_fwdPosition(m, d2)
        st = traj.stance[j]
        for c in d2.contact[:d2.ncon]:
            if c.dist > 0:
                continue
            g1, g2 = int(c.geom1), int(c.geom2)
            if 0 in (g1, g2):
                if (g1 + g2) not in feet_geoms:                                    # floor is geom 0
                    count('body_ground', ts[n])
            else:
                count('self_collision', ts[n])
        P = d2.geom_xpos[idx.feet][st].copy(); P[:, 2] = 0.0                       # contact points on the floor
        mg = B.margin(com[n], B.hull(P)) if st.sum() >= 3 else -np.inf
        if mg < res['com_margin'][0]:
            res['com_margin'] = (mg, ts[n])
        if not st.any():
            continue
        feet = [(m.geom_bodyid[g] - 1, x) for g, x in zip(idx.feet[st], P)]
        J, gq = C.contact_jacobian(T, qpos[n], feet), T.gravity_torque(qpos[n])
        w = np.r_[mass * (cdd[n] + [0, 0, G]), 0, 0, 0]          # ponytail: no rate of angular momentum; add it for fast spins
        Ai, bi = B.friction_rows(len(P), lim.mu)
        At, bt = B.torque_rows(J[:, 6:], gq[6:], lim.tau_max * lim.torque_frac)
        Aw = B.wrench_matrix(P, com[n])
        try:
            fg = B.solve_grf(Aw, w, np.vstack([Ai, At]), np.r_[bi, bt])[0]
            r = float(np.linalg.norm(Aw @ fg - w) / (mass * G))
        except (ValueError, RuntimeError):
            r = np.inf
        if r > res['grf'][0]:
            res['grf'] = (r, ts[n])
        v = np.r_[np.zeros(6), traj.qd[j]]
        tau = C.contact_consistent_id(T, qpos[n], v, traj.qdd[j], feet)[0]
        tf = float(np.max(np.abs(tau) / lim.tau_max))
        if tf > res['torque'][0]:
            res['torque'] = (tf, ts[n])
    flag('self_collision', res['self_collision'][0] > 0, res['self_collision'][0], 0, res['self_collision'][1] or 0)
    flag('body_ground', res['body_ground'][0] > 0, res['body_ground'][0], 0, res['body_ground'][1] or 0)
    flag('com_margin', res['com_margin'][0] < lim.min_margin, float(res['com_margin'][0]), lim.min_margin,
         res['com_margin'][1] or 0)
    flag('grf', res['grf'][0] > lim.wrench_tol, res['grf'][0], lim.wrench_tol, res['grf'][1] or 0)
    flag('torque', res['torque'][0] > lim.torque_frac, res['torque'][0], lim.torque_frac, res['torque'][1] or 0)
    return dict(ok=not fails, failures=fails, worst=worst, t=ts, qpos=qpos, com=com)


def preview(m, report, mp4, png=None, **cam):
    """Render the swept poses of a feasibility report without physics: the kinematic preview of the motion."""
    d = mujoco.MjData(m)
    with sim.Recorder(m, mp4, **cam) as rec:
        for t, x in zip(report['t'], report['qpos']):
            d.qpos[:] = x; d.time = t; mujoco.mj_forward(m, d); rec(m, d)
        out = rec.close()
        if png:
            rec.still(d, png)
    return out


def tilt_deg(qpos):
    """Angle between the body z axis and the world z axis."""
    return float(np.degrees(np.arccos(np.clip(quat_to_R(qpos[3:7])[2, 2], -1, 1))))

