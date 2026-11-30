"""Pre-run survey for the stage 13 specification: runs motionlab.check (kinematic and quasi-static, no physics rollout) on the
nominal plans of PB01 to PB11 from the tuning-seed-0 standing start and measures the geometry the thresholds rest on. Writes
results/spec_survey.json. Not a task: it produces no status. python spec_survey.py"""
import json, pathlib, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / 'skills'), str(HERE.parents[1] / 'modules')]
import motionlab as ml  # noqa: E402
import balance as B  # noqa: E402
import scenes  # noqa: E402
import sim  # noqa: E402
from dynamics import Tree  # noqa: E402
from diffik import distance_to_workspace  # noqa: E402
from motionlab.trajectory import legs, line, parametric, LEGS  # noqa: E402

out = {}
brief = lambda r: dict(ok=bool(r['ok']), worst={k: float(v) for k, v in r['worst'].items()},  # noqa: E731
                       failures=sorted({f['check'] for f in r['failures']}))
m, d, cond = ml.perturbed_start(0)
q0, L, T = d.qpos[7:].copy(), legs(m), Tree(m)
F0 = np.array([l.fk(q0[3 * i:3 * i + 3]) for i, l in enumerate(L)])
out['geometry'] = dict(mass_kg=float(m.body_subtreemass[1]), payload_kg=cond['payload_kg'], feet_base_frame_m=F0.round(4).tolist(),
                       base_height_m=float(d.qpos[2]), com_base_frame=B.com(T, np.r_[0, 0, 0, 1, 0, 0, 0, q0]).round(4).tolist())

def rot_y(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
# PB05 bow: body pitched nose down by th about the mid-point of the feet, feet planted
c0 = F0.mean(0)
for th in (0.15, 0.25, 0.35):
    Fn = (F0 - c0) @ rot_y(th) + c0                                  # R^T f, R = Ry(th): nose down
    tr = ml.foot_paths(m, q0, {l: line(F0[i], Fn[i]) for i, l in enumerate(LEGS)}, 2.0, stance=(True,) * 4)
    out[f'PB05_bow_{th}'] = brief(ml.check(m, d, tr))
for th in (0.6, 0.8):
    Fn = (F0 - c0) @ rot_y(th) + c0
    tr = ml.foot_paths(m, q0, {l: line(F0[i], Fn[i]) for i, l in enumerate(LEGS)}, 2.0, stance=(True,) * 4)
    out[f'PB05_bow_{th}'] = brief(ml.check(m, d, tr))
# PB06 / PB07 body shifted back with the four feet planted
for dx in (0.04, 0.08, 0.12):
    tr = ml.body_shift(m, q0, [([-dx, 0, 0], 1.5)])
    out[f'PB06_07_shift_back_{dx}'] = brief(ml.check(m, d, tr))
    reach = [float(distance_to_workspace(L[i], F0[i] + [dx, 0, 0])) for i in (0, 1)]
    out[f'PB06_07_shift_back_{dx}']['front_dist_to_workspace_m'] = reach
reach = [float(__import__('diffik').reach_radius(l)) for l in L]
ext = lambda dx, dz=0.0: [float(np.linalg.norm(F0[i] + [dx, 0, dz] - L[i].hip) / reach[i]) for i in (0, 1)]  # noqa: E731
out['PB06_leg_extension'] = dict(reach_radius_m=reach[0], stand=ext(0), **{f'back_{dx}': ext(dx) for dx in (0.08, 0.12, 0.16, 0.20, 0.24)},
                                 back_0_12_down_0_06=ext(0.12, 0.06))
for dx in (0.14, 0.16, 0.20, 0.24):
    tr = ml.body_shift(m, q0, [([-dx, 0, 0], 1.5)])
    out[f'PB06_shift_back_{dx}'] = brief(ml.check(m, d, tr))
x_f, x_r = F0[:2, 0].mean(), F0[2:, 0].mean()
out['PB07_rear_share'] = {f'{dx}': float((B.com(T, np.r_[0, 0, 0, 1, 0, 0, 0, q0])[0] - dx - x_f) / (x_r - x_f)) for dx in (0, 0.04, 0.08)}
# PB08 lift front-left foot 0.05 m after the CoM shift, and back down
try:
    sh = ml.com_offset(m, q0, 'FL', 0.04); out['PB08_com_offset_m'] = sh.round(4).tolist()
    s1 = ml.body_shift(m, q0, [(sh, 1.0)]); qs = s1.q[-1]
    f = np.array([l.fk(qs[3 * i:3 * i + 3]) for i, l in enumerate(L)])[0]
    up = ml.foot_paths(m, qs, {'FL': line(f, f + [0, 0, 0.05])}, 1.0)
    out['PB08_shift_then_lift'] = brief(ml.check(m, d, s1.then(up)))
    # PB09 wave: foot up 0.08 and out, three lateral swings of +-0.05 m in 3 s
    hi = f + [0.03, 0.04, 0.08]
    upw = ml.foot_paths(m, qs, {'FL': line(f, hi)}, 1.0)
    wave = ml.foot_paths(m, upw.q[-1], {'FL': parametric(lambda s: hi + np.outer(np.sin(2 * np.pi * 3 * s), [0, 0.05, 0]))}, 3.0, stance=(False, True, True, True))
    out['PB09_wave'] = brief(ml.check(m, d, s1.then(upw).then(wave)))
    # PB11 tap: foot to 0.04 above the standing height then down to -0.0 at 0.15 m/s (dummy plan only checks kinematics)
    dn = ml.foot_paths(m, qs, {'FL': line(f, f + [0, 0, 0.05])}, 1.0)
    out['PB11_tap_stroke_m'] = 0.05
    # PB10 handshake reach: foot to the hand centre (world 0.30, 0.142, 0.14) with the base at its start pose
    p, _, R = sim.base_pose(d)
    hand_b = R.T @ (scenes.HAND0 - p); pad_b = R.T @ (np.array([*scenes.PAD_XY, scenes.PAD_TOP + sim.FOOT_RADIUS]) - p)
    out['PB10_hand_in_base_frame_m'] = hand_b.round(4).tolist(); out['PB10_dist_to_FL_workspace_m'] = float(distance_to_workspace(L[0], hand_b))
    out['PB10_extension'] = float(np.linalg.norm(hand_b - L[0].hip) / reach[0])
    out['PB11_pad_foot_target_base_m'] = pad_b.round(4).tolist(); out['PB11_dist_to_FL_workspace_m'] = float(distance_to_workspace(L[0], pad_b))
    out['PB11_extension'] = float(np.linalg.norm(pad_b - L[0].hip) / reach[0])
except Exception as e:
    out['PB08_error'] = repr(e)
# PB12 two feet only: the lab cannot check it
tr = ml.foot_paths(m, q0, {'FL': line(F0[0], F0[0] + [0, 0, 0.03]), 'FR': line(F0[1], F0[1] + [0, 0, 0.03])}, 1.0)
out['PB12_standing_two_feet_lifted'] = brief(ml.check(m, d, tr))
# PB01 plan from the lying start
m1, d1, c1 = scenes.lying_start(0)
sk = ml.build(dict(name='stand_up', kind='keyframes', frames=dict(rest=list(scenes.Q_REST), stand=list(sim.Q_STAND)),
                   moves=[['stand', 2.5]], interp='quintic', controller=dict(type='joint_ct'), precondition='anything'))
tr = sk.plan(m1, d1)
out['PB01_lying'] = dict(base_height_m=float(d1.qpos[2]), foot_Fz_N=sim.foot_forces(m1, d1)[:, 2].round(1).tolist(), check=brief(ml.check(m1, d1, tr)))
# PB04 / PB12 / PB13 sit probes: pose held 2 s by soft joint PD (kp 60, kd 2) from the floor; every contact that carries force
import mujoco  # noqa: E402
from common import quat_to_R  # noqa: E402

def sit_probe(front, rear):
    mm, dd = sim.load(); qq = np.array([0, *front, 0, *front, 0, *rear, 0, *rear], float)
    sim.place_on_ground(mm, dd, qq); sim.run(mm, dd, sim.joint_pd(mm, qq, kp=60.0, kd=2.0), 2.0)
    byb, f6 = {}, np.zeros(6)
    for i in range(dd.ncon):
        c = dd.contact[i]
        if 0 in (c.geom1, c.geom2):
            g = c.geom2 if c.geom1 == 0 else c.geom1; mujoco.mj_contactForce(mm, dd, i, f6)
            if f6[0] <= 1e-6:
                continue
            k = mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_BODY, mm.geom_bodyid[g]) + ('/foot' if g in sim.index(mm).feet else '')
            byb[k] = round(byb.get(k, 0.0) + float(f6[0]), 1)
    return dict(front=front, rear=rear, base_z_m=float(dd.qpos[2]), pitch_y_deg=float(np.degrees(np.arcsin(-quat_to_R(dd.qpos[3:7])[2, 0]))),
                front_foot_z_m=sim.foot_positions(mm, dd)[:2, 2].round(3).tolist(), max_speed=float(abs(dd.qvel[:6]).max()),
                normal_force_by_body_N=byb)
out['sit_probe_note'] = 'pitch_y is the rotation about +y: negative = nose up'
out['PB04_sit_probe'] = {str(th): sit_probe((0.9, -1.8), (th, -2.7)) for th in (2.6, 3.0, 3.2)}
out['PB12_raise_probe'] = {f'{f}': sit_probe(f, (3.0, -2.7)) for f in ((0.3, -2.0), (0.3, -2.4), (0.0, -2.0))}
out['weight_N'] = float(m.body_subtreemass[1] * 9.81)
pathlib.Path(HERE / 'results').mkdir(exist_ok=True)
(HERE / 'results' / 'spec_survey.json').write_text(json.dumps(out, indent=1, default=float) + '\n')
print(json.dumps(out, default=float)[:3500])
