"""Stage 5 part B shared code: steps, obstacles, gaps and stairs of known geometry, crossed by the part A crawl (lib.py,
imported, not copied) with footholds chosen away from edges.

Interface: the same as part A. The twelve MuJoCo <motor> actuators (joint torque, gear 1, ctrlrange +-23.7 N m hip and thigh,
+-45.43 N m knee) are driven every 2 ms by the stage 3 posture controller; a gait only writes the posture references. The
terrain is known: heights come from rays cast down onto the terrain boxes (lib.Terrain). Unlike part A, each step is planned
from the measured state: place() calls Posture.anchor() first (REANCHOR), which re-reads the base pose and the four feet. That
stands in for a state estimator localised against the terrain map; walking open loop, the base drifted 25 to 45 mm ahead of
its reference over a course and the calves hit the risers (README part B, results/B-ablate.json).

What part B adds:
    scenes      boxes on (or instead of) the floor: a step, a low obstacle, a gap, consecutive steps, a staircase
    footholds   a foothold is valid when the terrain under a disc of radius EDGE around the foot centre is flat (height spread
                under FLAT_TOL) and not the bottom of a gap; each leg takes the farthest valid foothold up to its nominal target,
                or, if that would shorten the step by more than SHORT, the nearest valid one beyond it (up to L_FAR)
    crawl_to    the part A crawl (lib.crawl_step) with those footholds, each leg capped at a given x
    cross_edge  the single-step sequence: approach and stop the front feet D_STOP before the edge, place FL then FR on the
                other side, transfer the weight forward, walk the rear feet to D_STOP before the edge, place RL then RR,
                restore the stance and level the trunk. The same code goes up and down (the swing heights come from the
                terrain) and forward or backward: the descent walks backward down the edge it came up, rear feet first,
                because the Go2 calf rises backwards from the foot and would catch the edge when stepping forward down.
                Walking backward, each leg uses the same code with the travel direction reversed."""
import os
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import lib as G  # noqa: E402
from lib import LEGS, ORDER, R_FOOT, Rejected, Fell, s03  # noqa: E402
import sim  # noqa: E402
from kinematics import Leg  # noqa: E402  (m04, on sys.path through lib -> s03 -> s02)

EDGE = 0.040        # m, foothold centre to the nearest height change: foot radius 22 mm + 18 mm for placement error
FLAT_TOL = 0.002    # m, height spread allowed under a foothold disc
Z_GAP = -0.2        # m, terrain lower than this is the bottom of a gap, never a foothold
SHORT = 0.04        # m, a step may be shortened by this much to stay before an edge; more, and the leg crosses instead
L_FAR = 0.24        # m, longest step the foothold search may choose (the IK rejects it if the leg cannot reach)
D_STOP = 0.080      # m, front (then rear) foot centre to the edge when the robot stops before it (planned; open-loop drift eats some)
A_ON = 0.080        # m, foot centre past the edge when placed on the other side
LEAN = 0.5          # fraction of the way to the stance after the step that the trunk plane moves before a leading-leg swing
DESCENT = dict(sgn=-1, d_stop=0.05, a=0.06, lean=1.0)   # backward down the step: shorter step, trunk lowered fully first (reach)
BIAS = 0.02         # m, forward push of the CoM target in the travel direction (lib.crawl_step default)
ORDER_BACK = ('FL', 'RL', 'FR', 'RR')
GAIT = dict(T=(1.2, 0.2, 0.6, 0.2), margin=0.04, clearance=0.04)   # part A crawl with the shift slowed from 0.6 s to 1.2 s:
                    # at 0.6 s the stance feet slid 12 to 19 mm per step sequence (results/shift-0.6s/, README 5.05)
L_NOM = 0.12        # m, part A step length
CALF_S = (0.033, 0.20)   # m, tested stretch of the foot-to-knee line. go2.xml: lower calf cylinder r 11 mm, 32.5 to 97.5 mm
                         # from the foot centre; upper cylinder r 12 mm, about 94 mm up to the knee at 212 mm. The last sample
                         # is at 198 mm: edges more than 112 mm above the foot can be missed (README, 5.05 and 5.10)
CALF_R = 0.022      # m, the larger cylinder radius (12 mm) plus 10 mm margin
FRONT, REAR = [0, 1], [2, 3]
STONE = 'rgba="0.55 0.5 0.42 1"'
REANCHOR = True     # place(): re-read the base pose and the four feet before each step (Posture.anchor); False = part A open loop


# ---- scenes ------------------------------------------------------------------------------------------------------------------

def boxes_scene(name, boxes, floor_z=0.0):
    """scene.xml plus boxes (x0, x1, z0, z1), 1.2 m wide in y, as group-0 terrain geoms. floor_z moves the floor plane."""
    geoms = [f'<geom name="blk{k}" type="box" size="{(x1 - x0) / 2:.4f} 0.6 {(z1 - z0) / 2:.4f}" '
             f'pos="{(x0 + x1) / 2:.4f} 0 {(z0 + z1) / 2:.4f}" {STONE}/>' for k, (x0, x1, z0, z1) in enumerate(boxes)]
    tmp = G.write_scene(f'{name}.tmp{os.getpid()}', geoms, floor_z=floor_z)   # per-process name, then an atomic rename:
    path = tmp.with_name(f'{name}.xml')                                          # two trials in parallel may write one scene
    os.replace(tmp, path)
    return path


def step_scene(h, x_e, length=0.70):
    """A platform of height h from x_e to x_e + length, floor before and after it."""
    return boxes_scene(f'step_{1000 * h:g}mm_e{1000 * x_e:g}', [(x_e, x_e + length, 0.0, h)])


def obstacle_scene(h, x_o=0.45, w=0.05):
    """A bar of height h and depth w (x) across the path."""
    return boxes_scene(f'obstacle_{1000 * h:g}mm', [(x_o, x_o + w, 0.0, h)])


def gap_scene(w, x_g=0.45):
    """Ground (box tops at z = 0) with a gap of width w from x_g; the floor plane is 1 m down."""
    return boxes_scene(f'gap_{1000 * w:g}mm', [(-2.0, x_g, -0.3, 0.0), (x_g + w, 4.0, -0.3, 0.0)], floor_z=-1.0)


def stairs_scene(n, h, tread, x_e=0.45, landing=0.9, name=None):
    """n steps of rise h and depth `tread` from x_e, then a landing `landing` long at height n h (stacked boxes)."""
    end = x_e + (n - 1) * tread + landing
    return boxes_scene(name or f'stairs_{n}x{1000 * h:g}mm_t{1000 * tread:g}',
                       [(x_e + k * tread, end, 0.0, (k + 1) * h) for k in range(n)])


# ---- terrain and footholds -----------------------------------------------------------------------------------------------------

class StepTerrain(G.Terrain):
    """lib.Terrain for piecewise-flat terrain: slope by central differences over 4 mm, not 50 mm, so a foothold 40 mm from an
    edge reads as flat (with 50 mm the edge would tilt it and lift the foot target by up to 9 mm)."""

    def slope(self, xy, h=0.004):
        return super().slope(xy, h)

    zc, calf = R_FOOT - 0.013, np.deg2rad(39.0)          # set from the standing robot by prepare()

    def valid(self, x, y):
        """Foothold test: terrain under the centre and 16 points on a circle of radius EDGE within FLAT_TOL, above Z_GAP, and
        the calf corridor free: the calf leaves the foot backwards (-x, the robot never turns here) at elevation `calf`; from
        CALF_S[0] to CALF_S[1] along it the terrain must stay CALF_R below its axis. Without that test a foot placed just past
        a bar, or just down a step walking forward, gets its calf on the edge behind it."""
        a = np.linspace(0, 2 * np.pi, 16, endpoint=False)
        z = [self.z(x, y)] + [self.z(x + EDGE * np.cos(t), y + EDGE * np.sin(t)) for t in a]
        if not (max(z) - min(z) < FLAT_TOL and min(z) > Z_GAP):
            return False
        c, sn = np.cos(self.calf), np.sin(self.calf)
        return all(self.z(x - s * c, y) < z[0] + self.zc + s * sn - CALF_R for s in np.arange(*CALF_S, 0.005))

    def edges(self, x0, x1, y=0.0, step=0.002):
        """x of every height change along y between x0 and x1, with the heights on both sides: [(x, z_before, z_after)]."""
        xs = np.arange(x0, x1, step)
        z = np.array([self.z(x, y) for x in xs])
        k = np.flatnonzero(np.abs(np.diff(z)) > 1e-4)
        return [(float(xs[j] + step / 2), float(z[j]), float(z[j + 1])) for j in k]


def foothold(tr, y, x0, x_t, x_far, sgn=1, step=0.005):
    """Walking in direction sgn (+1 forward, -1 backward) from x0: the farthest valid foothold from x0 + 5 mm up to x_t; if
    that is more than SHORT short of x_t, the nearest valid one beyond x_t up to x_far instead (cross the edge or the
    obstacle). Rejected('no_foothold') if there is none."""
    u = lambda a, b: np.arange(0.0, sgn * (b - a) + 1e-9, step)  # noqa: E731   distances along the travel direction
    back = next((x_t - sgn * k for k in u(x0 + sgn * 0.005, x_t) if tr.valid(x_t - sgn * k, y)), None)
    if back is not None and sgn * (x_t - back) <= SHORT:
        return float(back)
    fwd = next((x_t + sgn * k for k in u(x_t, x_far)[1:] if tr.valid(x_t + sgn * k, y)), None)
    if fwd is not None:
        return float(fwd)
    if back is not None:
        return float(back)
    raise Rejected('no_foothold', f'no flat foothold between x = {x0:.3f} and {x_far:.3f} m at y = {y:.3f} m')


def prepare(pose, m):
    """After lib.spawn: swap in StepTerrain, record the soft-contact sinkage and the standing stance (foot x relative to the
    stance centre, CoM offset from the foot centroid)."""
    pose.terrain = tr = StepTerrain(m)
    o, _, f = pose.L[0].frames(sim.Q_STAND[:3])                    # m04 FK, standing: knee = calf joint origin
    v = o[2] - f
    tr.calf = float(np.arctan2(v[2], -v[0]))                       # elevation of the foot-to-knee line, towards the rear
    pose.sink = np.mean([P[2] - tr.foot_z(P) - tr.centre_offset(P) for P in pose.P])
    tr.zc = R_FOOT + pose.sink                                       # foot centre above the terrain when standing
    pose.off = pose.P[:, 0] - pose.P[:, 0].mean()
    pose.c_off = pose.com_world(pose.p, pose.rpy)[:2] - pose.P[:, :2].mean(0)
    return tr


def place(pose, leg, x, ev, gait=GAIT, bias=0.02, lean=LEAN):
    """One crawl step of `leg` to foot-centre x (its y kept): lib.crawl_step (shift, unload, swing, load) with one change. The
    shift puts the trunk at height H0 above, and pitched along, the plane through the stance moved `lean` of the way from the
    current feet to the feet after the step (the swing foot at its target), so the body leans into a step up or down before
    the foot leaves the ground. lean = 0 is crawl_step exactly; on flat ground every lean is. Appends (leg, phase, t0, t1)
    to ev like crawl_step."""
    i, T, tr = LEGS.index(leg), gait['T'], pose.terrain
    if REANCHOR:
        pose.anchor()                       # all four feet loaded: plan this step from where the feet and base really are
    xy1 = np.array([x, pose.P[i, 1]])
    P1 = pose.P.copy()
    P1[i] = [x, xy1[1], tr.foot_z(xy1) + tr.centre_offset(xy1) + pose.sink]
    t = pose.d.time
    p, rpy = G.body_target(pose, pose.P + lean * (P1 - pose.P), G.com_target(pose, leg, gait['margin'], bias))
    pose.move(T[0], p=p, rpy=rpy); G.check_upright(pose); ev.append((leg, 'shift', t, pose.d.time)); t = pose.d.time
    w = pose.w.copy(); w[i] = 0.0
    pose.move(T[1], w=w); G.check_upright(pose); ev.append((leg, 'unload', t, pose.d.time)); t = pose.d.time
    path = G.swing_path(pose, i, xy1, T[2], gait['clearance'])
    N = len(path)
    PP = np.repeat(pose.P[None], N, 0); PP[:, i] = path
    pose.execute(pose.path(np.tile(pose.p, (N, 1)), np.tile(pose.rpy, (N, 1)), PP, np.tile(pose.w, (N, 1))))
    G.check_upright(pose); ev.append((leg, 'swing', t, pose.d.time)); t = pose.d.time
    w = pose.w.copy(); w[i] = 1.0
    pose.move(T[3], w=w); G.check_upright(pose); ev.append((leg, 'load', t, pose.d.time))


def leading(sgn):
    """Legs that meet the terrain first: the front pair walking forward (sgn +1), the rear pair walking backward."""
    return FRONT if sgn > 0 else REAR


def crawl_to(pose, caps, ev, sgn=1, L=L_NOM, max_cycles=30, gait=GAIT, lean=LEAN):
    """Crawl in direction sgn until no leg can move. Forward the legs go in lib.ORDER (RL, FL, RR, FR); backward in ORDER_BACK
    (FL, RL, FR, RR: on each side the trailing leg, then the leading one). Each cycle every leg aims at the stance centre at the
    cycle start plus its standing offset plus sgn L, not past caps[i], and takes foothold() of that. The leading pair leans
    (place, LEAN), the trailing pair does not. Returns the number of steps taken."""
    tr, n = pose.terrain, 0
    for _ in range(max_cycles):
        xc, moved = pose.P[:, 0].mean(), False
        for leg in (ORDER if sgn > 0 else ORDER_BACK):
            i = LEGS.index(leg)
            x0 = pose.P[i, 0]
            x_t = sgn * min(sgn * (xc + pose.off[i] + sgn * L), sgn * caps[i])
            if sgn * (x_t - x0) < 0.005:
                continue
            x = foothold(tr, pose.P[i, 1], x0, x_t, sgn * min(sgn * (x0 + sgn * L_FAR), sgn * caps[i]), sgn)
            if sgn * (x - x0) < 0.005:
                continue
            place(pose, leg, x, ev, gait, bias=sgn * BIAS, lean=lean if i in leading(sgn) else 0.0)
            n, moved = n + 1, True
        if not moved:
            return n
    raise Rejected('max_cycles', f'{max_cycles} cycles without reaching the caps')


def level(pose, ev, T=1.0, hold=1.0):
    """CoM back over the feet (standing offset), trunk height H0 above the foot plane, pitch along it, then hold."""
    t = pose.d.time
    p, rpy = G.body_target(pose, pose.P, pose.P[:, :2].mean(0) + pose.c_off)
    pose.move(T, p=p, rpy=rpy); pose.hold(hold); G.check_upright(pose)
    ev.append(('all', 'level', t, pose.d.time))


def transfer(pose, ev, T=1.0, hold=0.4):
    """Move the CoM projection forward to the foot centroid plus the standing offset, body on the (tilted) foot plane."""
    t = pose.d.time
    p, rpy = G.body_target(pose, pose.P, pose.P[:, :2].mean(0) + pose.c_off)
    pose.move(T, p=p, rpy=rpy); pose.hold(hold); G.check_upright(pose)
    ev.append(('all', 'transfer', t, pose.d.time))


def cross_edge(pose, x_e, ev, marks, tag, sgn=1, d_stop=D_STOP, a=A_ON, lean=LEAN):
    """Single-step sequence over the edge at x_e, walking in direction sgn (+1 forward: the front feet go first; -1 backward:
    the rear feet go first), up or down (the swing heights come from the terrain). Approach until the leading feet stand
    d_stop before the edge, place the leading feet (left, then right) a past it, transfer the weight, walk the trailing feet
    to d_stop before the edge, place them a past it, restore the stance and level the trunk. marks[f'{tag}:<phase>'] is the
    index into pose._log where each phase starts: approach, the two leading legs, transfer, the two trailing legs, settle, end."""
    span = pose.off[FRONT].mean() - pose.off[REAR].mean()          # standing front-to-rear foot distance
    mark = lambda ph: marks.__setitem__(f'{tag}:{ph}', len(pose._log))  # noqa: E731
    lead, trail = leading(sgn), leading(-sgn)
    stop, on = x_e - sgn * d_stop, x_e + sgn * a
    caps = np.empty(4)
    mark('approach')
    caps[lead], caps[trail] = stop, stop - sgn * span
    crawl_to(pose, caps, ev, sgn, lean=lean)
    for i in lead:
        mark(LEGS[i]); place(pose, LEGS[i], on, ev, bias=sgn * BIAS, lean=lean)
    mark('transfer')
    transfer(pose, ev)
    caps[lead], caps[trail] = stop + sgn * (span + (d_stop + a) / 2), stop   # stance stretched by half a step, compressed after
    crawl_to(pose, caps, ev, sgn)
    for i in trail:
        mark(LEGS[i]); place(pose, LEGS[i], on, ev, bias=sgn * BIAS, lean=0.0)
    mark('settle')
    caps[lead], caps[trail] = on + sgn * span, on
    crawl_to(pose, caps, ev, sgn)
    level(pose, ev)
    mark('end')


def run_safely(fn, *args, **kw):
    """fn(*args) -> 'done', or the reason it stopped: 'fell: ...' (lib.check_upright) or 'rejected: <reason>: <detail>'."""
    try:
        fn(*args, **kw)
        return 'done'
    except Fell as e:
        return f'fell: {e}'
    except Rejected as e:
        return f'rejected: {e}'


# ---- reachable workspace (m04 kinematics) -----------------------------------------------------------------------------------------

def swing_rise_limit(m, leg='FL', xs=np.linspace(-0.06, 0.10, 17), margin=0.05, dz=0.001):
    """Highest rise of the foot centre above its standing position (Q_STAND, trunk level and still) that the m04 closed-form IK
    reaches with every joint at least `margin` rad inside its limits, at each forward offset x in xs. Returns (xs, rise)."""
    L = Leg(m, leg)
    f0 = L.fk(sim.Q_STAND[:3])
    rise = []
    for x in xs:
        best = 0.0
        for z in np.arange(0.0, 0.30, dz):
            sols = L.ik_closed_form(f0 + [x, 0.0, z])
            if any(np.all(q >= L.lo + margin) and np.all(q <= L.hi - margin) for q in sols):
                best = z
            elif z > best + 0.01:
                break
        rise.append(best)
    return xs, np.array(rise)


# ---- measurements ------------------------------------------------------------------------------------------------------------

def segment_log(pose, a, b=None):
    """pose.log() restricted to moves a..b (indices into pose._log)."""
    L = pose._log[a:b]
    return {k: np.concatenate([x[k] for x in L]) for k in L[0]} if L else None


def risers(tr, y, x0=-1.0, x1=3.0, dx=0.002):
    """Every vertical riser of the terrain along the line y: [(x, z_lo, z_hi)], x located to 1 micrometre by bisection between
    the two 2 mm scan samples that straddle the height change. A gap's riser is taken down to z = -0.3 m."""
    xs = np.arange(x0, x1, dx)
    zs = np.array([tr.z(u, y) for u in xs])
    out = []
    for j in np.flatnonzero(np.abs(np.diff(zs)) > 1e-4):
        a, b = xs[j], xs[j + 1]
        for _ in range(11):
            c = (a + b) / 2
            a, b = (c, b) if abs(tr.z(c, y) - zs[j]) < 1e-4 else (a, c)
        lo, hi = sorted((max(zs[j], -0.3), max(zs[j + 1], -0.3)))
        out.append((float((a + b) / 2), float(lo), float(hi)))
    return out


def swing_clearance(tr, feet, every=1, span=0.10):
    """Distance from a foot sphere (centres `feet`, (N, 3)) to the terrain risers within +-span in x, in the x-z plane:
    point to vertical segment, minus the sphere radius. Flat ground is not an edge, so a swing on the flat returns +inf.
    The risers are found once along the mean y of the samples (the terrains of part B do not change along y).
    Returns (N // every,) metres, one per sample (every 2 ms by default)."""
    # The first version scanned 2 mm around every 5th sample: risers 1 mm off, up to 8 mm of foot travel skipped between
    # samples. The 5.10 and 5.15 runs both measured its grid value 5.000 mm; rounding passed one and failed the other.
    P = np.asarray(feet)[::every]
    d = np.full(len(P), np.inf)
    for xk, lo, hi in risers(tr, float(P[:, 1].mean())):
        near = np.abs(P[:, 0] - xk) <= span
        dz = np.maximum(0.0, np.maximum(lo - P[:, 2], P[:, 2] - hi))
        d = np.where(near, np.minimum(d, np.hypot(P[:, 0] - xk, dz)), d)
    return d - R_FOOT


def step_records(pose, log, ev):
    """One record per placed foot (crawl swing + load), in order: leg, time, target, measured foot centre at the end of the
    load phase, placement error (3D, along x, and 3D with the base drift removed: foot relative to the base against target
    relative to the base reference), contact, and the smallest distance from the swinging foot to a terrain
    edge during the swing (inf when the swing passes no edge)."""
    t, out = log['t'], []
    sw = [e for e in ev if e[1] == 'swing' and '-' not in e[0]]
    for leg, _, a, b in sw:
        i = LEGS.index(leg)
        ld = next((e for e in ev if e[0] == leg and e[1] == 'load' and e[2] >= b - 1e-9), (leg, 'load', b, b))  # run stopped in the load
        j = min(np.searchsorted(t, ld[3] - 1e-9), len(t) - 1)
        k = (t >= a) & (t <= b)
        if not k.any():
            continue
        c = swing_clearance(pose.terrain, log['feet'][k, i])
        e = log['feet'][j, i] - log['ref_P'][j, i]
        eb = e - (log['p'][j] - log['ref_p'][j])                       # the same error with the base drift removed
        out.append(dict(leg=leg, t=float(b), target=log['ref_P'][j, i].tolist(), foot=log['feet'][j, i].tolist(),
                        placement_error_m=float(np.linalg.norm(e)), placement_error_x_m=float(e[0]),
                        placement_error_body_m=float(np.linalg.norm(eb)),
                        contact=bool(not np.isnan(log['cp'][j, i, 0])), edge_clearance_m=float(c.min())))
    return out
