"""TI13 open a lightweight hinged obstacle (contact-rich). Scene: scenes/TI13_door.xml, a 0.45 m wide, 0.25 m tall, 0.5 kg panel on a
vertical hinge at x = 0.45 m, y = +-0.25 m (the side is drawn per seed), z 0.175 to 0.425 m, i.e. at trunk height. Hinge friction
loss 0.2 to 0.6 N m, damping 0.2 N m s/rad, no spring: it stays where it is pushed. The robot trots at 0.20 m/s straight at the panel
(module 09 gait through motionlab.locomotion), pushes it open with the trunk and walks through; the skill ends when the base is 0.9 m
ahead of its start. The pass uses the whole body: a contact-rich plan means choosing the line, the speed and the stopping rule
from the hinge torque budget (README theory), not a joint trajectory. The line (class Line): the base is steered 0.06 m towards the
panel's free end until it reaches the panel (longer lever, so the same hinge torque needs less force, and the hip on that side clears
the free end), then back to y = 0 by x = 0.55 m so the hip on the hinge side finishes the opening slowly."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402
import motionlab as ml  # noqa: E402
import mujoco  # noqa: E402
import sim  # noqa: E402

REUSES = ('motionlab.locomotion', 'motionlab.run_skill', 'module 09 trot gait')
X_DOOR, HINGE_Y, WIDTH, THICK, Z_LO, Z_HI = 0.45, 0.25, 0.45, 0.015, 0.175, 0.425      # m
MASS_KG, FRICTION_LOSS, DAMPING = (0.3, 0.8), (0.2, 0.6), 0.2
V_CMD, X_DONE, T_RUN = 0.20, 0.90, 14.0
N_AVG = 10                       # steps (20 ms): the force is the 20 ms mean of the contact force on the panel, a load cell's bandwidth; one step of a stiff contact is not a measurement
SOLREF = '0.3 1'     # s, damping ratio: the mocap panel looks immovable to the contact solver, whose damper then pushes back with 2/solref_time * m_eff * v (75 N at 0.08 s with 15 kg at 0.2 m/s); a long time constant keeps that below the 30 N budget
Y_OFF, X_A, X_B, K_LINE, VY_MAX = 0.06, 0.30, 0.55, 1.5, 0.12   # m, m, m, 1/s, m/s: line y = -side * Y_OFF (towards the panel's free end) until base x = X_A, back to y = 0 by X_B; P law on vy
X_PASS = 0.75                    # m, base x at which the door angle is read: 0.30 m past the hinge line, the trunk's rear 0.11 m past it


def door_scene(side=1, mass=0.5, floss=0.4, name='TI13_door'):
    """side = +1: hinge at y = +0.25, the panel hangs towards -y; -1 mirrors it. Positive hinge angle swings the free end towards +x.
    The panel is a mocap body; Probe integrates its hinge (modules 05 to 09 assume the robot is the only moving body). mass and
    floss are the seed's, passed to Probe, not written into the scene."""
    zc, hz = (Z_LO + Z_HI) / 2, (Z_HI - Z_LO) / 2
    body = (f'<body name="door" mocap="true" pos="{X_DOOR} {side * HINGE_Y} 0">'
            f'<geom name="door_geom" type="box" size="{THICK / 2} {WIDTH / 2} {hz}" pos="0 {-side * WIDTH / 2:.4f} {zc}" priority="2" solref="{SOLREF}" rgba="0.3 0.6 0.4 1"/></body>')
    post = f'<geom type="cylinder" fromto="{X_DOOR} {side * HINGE_Y} 0 {X_DOOR} {side * HINGE_Y} {Z_HI}" size="0.012" contype="0" conaffinity="0" rgba="0.3 0.3 0.3 1"/>'
    return ti.write_scene(name, [post, body])


class Line:
    """Module 09 controller whose lateral command holds the base at y = y_ref: vy = clip(K_LINE (y_ref - y), +-VY_MAX).
    The plan's choice of line: pushing the panel nearer its free end gives a longer lever for the same hinge torque."""

    def __init__(self, inner, side):
        self.inner, self.side = inner, side

    def __call__(self, m, d):
        y_ref = -self.side * Y_OFF * float(np.clip((X_B - d.qpos[0]) / (X_B - X_A), 0.0, 1.0))
        self.inner.cmd[1] = float(np.clip(K_LINE * (y_ref - d.qpos[1]), -VY_MAX, VY_MAX))
        return self.inner(m, d)

    def __getattr__(self, k):
        return getattr(self.inner, k)


def nominal_scene():
    return door_scene()


class Probe:
    """monitor: integrates the panel's hinge, I w' = tau_contact - c w - floss sign(w) (Coulomb friction, sticking while |tau| <= floss),
    I = m (W^2 / 3 + t^2 / 12), 0 <= angle <= 1.75 rad, from the contact torque about the hinge axis, and writes the mocap pose (one
    step of lag). Records the angle, the contact force on the panel and the angle when the base first passes X_PASS."""

    def __init__(self, m, side, mass, floss):
        self.geom = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'door_geom')
        self.mid = int(m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'door')])
        self.side, self.floss, self.I = side, floss, mass * (WIDTH ** 2 / 3 + THICK ** 2 / 12)
        self.th, self.w = 0.0, 0.0
        self.angle, self.F, self.at_pass, self.t_pass = [], [], None, None

    def __call__(self, m, d, name, t):
        dt = m.opt.timestep
        F, pts = ti.contact_wrench(m, d, self.geom)
        tau = self.side * sum((p[0] - X_DOOR) * f[1] - (p[1] - self.side * HINGE_Y) * f[0] for p, f in pts)
        if abs(self.w) < 1e-9 and abs(tau) <= self.floss:
            w = 0.0
        else:
            w = self.w + dt * (tau - DAMPING * self.w) / self.I
            lim = self.floss * dt / self.I
            w = np.sign(w) * max(abs(w) - lim, 0.0) if abs(w) > lim else 0.0
        th = self.th + w * dt
        if th < 0.0 or th > 1.75:
            th, w = min(max(th, 0.0), 1.75), 0.0
        self.th, self.w = th, w
        psi = self.side * th
        d.mocap_quat[self.mid] = [np.cos(psi / 2), 0.0, 0.0, np.sin(psi / 2)]
        self.angle.append(float(th)); self.F.append(float(np.linalg.norm(F)))
        if self.at_pass is None and d.qpos[0] >= X_PASS:
            self.at_pass, self.t_pass = th, t
        return None


def one_seed(seed, entry, rec_factory=None):
    rng = np.random.default_rng(30_000 + seed)
    side, mass, floss = int(rng.choice([-1, 1])), float(rng.uniform(*MASS_KG)), float(rng.uniform(*FRICTION_LOSS))
    with ti.in_scene(door_scene(side, mass, floss, f'TI13_door_s{seed}')):
        m, d, cond = ml.perturbed_start(seed, entry['conditions'])
    pr, rec = Probe(m, side, mass, floss), rec_factory(m) if rec_factory else None
    loco = ml.locomotion('trot', (V_CMD, 0.0, 0.0))
    skill = ml.Skill('push_through_door', None, lambda m_, ref: Line(loco(m_, ref), side), duration=T_RUN,
                     done=lambda m_, d_, st: d_.qpos[0] >= X_DONE and np.linalg.norm(d_.qvel[:2]) < 0.5)
    r = ml.run_skill(m, d, skill, rec, monitor=pr)
    k = r.get('metrics', {})
    row = dict(seed=int(seed), side=side, mass_kg=mass, friction_loss_Nm=floss, status=r['status'], reason=r['reason'],
               success=r['status'] == 'success' and pr.at_pass is not None, fell=bool(k.get('fell', True)),
               door_angle_at_pass_deg=float(np.degrees(pr.at_pass)) if pr.at_pass is not None else None,
               peak_door_force_N=float(np.convolve(pr.F, np.ones(N_AVG) / N_AVG, 'valid').max()) if len(pr.F) >= N_AVG else None, max_tilt_deg=k.get('max_tilt_deg'),
               mean_speed_m_s=float((X_DONE) / k['completion_s']) if k.get('completion_s') else None,
               friction_scale=cond['friction_scale'], payload_kg=cond['payload_kg'])
    if rec is not None:
        video = rec.close(); row['video'] = video
        row['still'] = rec.still(d, pathlib.Path(video).with_suffix('.png')) if video else None
        rec.__exit__()
    return row


def run(args):
    entry, seeds = args.entry, args.entry[f'{args.split}_seeds']
    video = args.media / f'{args.id}_door.mp4'
    rf = (lambda m: sim.Recorder(m, video, width=960, height=540, distance=1.8, azimuth=120, elevation=-20, contacts=True)) if args.video else None
    rows = []
    for s in seeds:
        rows.append(one_seed(s, entry, rf if args.video and s == seeds[0] else None))
        print(f'  seed {s}: {rows[-1]["status"]} {rows[-1]["reason"]}, door {rows[-1]["door_angle_at_pass_deg"]}', flush=True)
    measured = ti.worst(rows, lower=('peak_door_force_N', 'max_tilt_deg'), higher=('door_angle_at_pass_deg', 'mean_speed_m_s'))
    measured.update(success_rate=float(np.mean([r['success'] for r in rows])), n_falls=int(sum(r['fell'] for r in rows)))
    name = f'{args.id}_{args.split}'
    ti.threshold_figure(rows, entry, args.figures / name, f'{args.id} per seed, 1 = threshold ({args.split})')
    outs = [f'figures/{name}.png'] + ([f'media/{video.name}', f'media/{video.with_suffix(".png").name}'] if args.video else [])
    return dict(measured=measured, per_seed=rows, outputs=outs)
