"""Motion authoring. Every function returns a Traj: the 12 joint angles sampled every DT with their velocities and
accelerations, the planned stance mask, and (for Cartesian motions) the base-frame foot targets.

Joint motions are q(t) = q0 + s(t / T) (q1 - q0) with a time scaling s (linear, cubic or quintic, README derivation).
Cartesian motions sample a curve p(s) at the same s(t) and convert every sample with module 04's closed-form IK, keeping the
solution closest to the previous one. Joint order is FL, FR, RL, RR x hip, thigh, calf (sim.py)."""
import json
import pathlib
from dataclasses import dataclass, replace

import numpy as np

import balance as B                                             # module 08
import sim
from common import JOINTS, LEGS
from dynamics import Tree                                       # module 05
from kinematics import Leg                                      # module 04

DT = 0.002                                                      # s, sample period = MuJoCo physics step
PEAK = {'linear': (1.0, np.inf), 'cubic': (1.5, 6.0), 'quintic': (1.875, 10 / np.sqrt(3))}   # max ds/dtau, max |d2s/dtau2|


# ---- time scaling ---------------------------------------------------------------------------------------------------------

def scaling(kind, tau):
    """s(tau) and its first three tau-derivatives for tau = t / T. Outside [0, 1] s is held (derivatives zero).
    cubic: s = 3 tau^2 - 2 tau^3 (zero end velocity); quintic: s = 10 tau^3 - 15 tau^4 + 6 tau^5 (zero end velocity and
    acceleration)."""
    tau = np.asarray(tau, float)
    x, inside = np.clip(tau, 0, 1), ((tau >= 0) & (tau <= 1)).astype(float)
    z = np.zeros_like(x)
    if kind == 'linear':
        s, s1, s2, s3 = x, z + 1, z, z
    elif kind == 'cubic':
        s, s1, s2, s3 = 3 * x ** 2 - 2 * x ** 3, 6 * x - 6 * x ** 2, 6 - 12 * x, z - 12
    elif kind == 'quintic':
        s = 10 * x ** 3 - 15 * x ** 4 + 6 * x ** 5
        s1, s2, s3 = 30 * x ** 2 - 60 * x ** 3 + 30 * x ** 4, 60 * x - 180 * x ** 2 + 120 * x ** 3, 60 - 360 * x + 360 * x ** 2
    else:
        raise ValueError(f'unknown time scaling {kind!r}: linear, cubic or quintic')
    return s, s1 * inside, s2 * inside, s3 * inside


def min_duration(dq, qd_max, kind='quintic', qdd_max=None):
    """Shortest T for a rest-to-rest move of dq that keeps |qd| <= qd_max (and |qdd| <= qdd_max): peak qd = PEAK1 |dq| / T,
    peak qdd = PEAK2 |dq| / T^2."""
    p1, p2 = PEAK[kind]
    T = float(np.max(p1 * np.abs(dq) / qd_max))
    if qdd_max is not None:
        T = max(T, float(np.max(np.sqrt(p2 * np.abs(dq) / qdd_max))))
    return T


# ---- the trajectory type ----------------------------------------------------------------------------------------------------

@dataclass
class Traj:
    t: np.ndarray                    # (N,) s, from 0
    q: np.ndarray                    # (N, 12) rad
    qd: np.ndarray                   # (N, 12) rad/s
    qdd: np.ndarray                  # (N, 12) rad/s^2
    stance: np.ndarray               # (N, 4) bool, planned foot contact
    feet: np.ndarray | None = None   # (N, 4, 3) base-frame foot targets (m), nan where a foot has no Cartesian target
    unreachable: np.ndarray | None = None   # (N, 4) bool, IK found no solution within the joint limits

    @property
    def duration(self):
        return float(self.t[-1])

    def _at(self, A, t):
        k = np.clip(np.searchsorted(self.t, t) - 1, 0, len(self.t) - 2)
        w = np.clip((t - self.t[k]) / (self.t[k + 1] - self.t[k]), 0, 1)
        return A[k] + w * (A[k + 1] - A[k])

    def __call__(self, t):
        """(q, qd, qdd) at time t, linear between samples, held after the end (velocity and acceleration zero there)."""
        if len(self.t) == 1 or t >= self.t[-1]:
            return self.q[-1].copy(), np.zeros(12), np.zeros(12)
        return self._at(self.q, t), self._at(self.qd, t), self._at(self.qdd, t)

    def stance_at(self, t):
        return self.stance[min(int(np.searchsorted(self.t, t)), len(self.t) - 1)]

    def resample(self, t_new):
        f = lambda A: None if A is None else np.array([self._at(A, x) for x in t_new])  # noqa: E731
        k = np.minimum(np.searchsorted(self.t, t_new), len(self.t) - 1)
        un = None if self.unreachable is None else self.unreachable[k]
        return Traj(np.asarray(t_new, float), f(self.q), f(self.qd), f(self.qdd), self.stance[k], f(self.feet), un)

    def scaled(self, k):
        """Same path, k times slower (k > 1) or faster: t -> k t, qd -> qd / k, qdd -> qdd / k^2. Resampled at DT."""
        r = replace(self, t=self.t * k, qd=self.qd / k, qdd=self.qdd / k ** 2)
        return r.resample(np.arange(0, r.duration + DT / 2, DT))

    def then(self, other):
        """self followed by other. other must start where self ends (1 mrad), otherwise the reference would jump."""
        jump = np.abs(other.q[0] - self.q[-1]).max()
        if jump > 1e-3:
            raise ValueError(f'trajectories do not join: {jump:.3g} rad jump; start the second one at the first one\'s end')
        cat = lambda a, b: None if a is None and b is None else np.concatenate(   # noqa: E731
            [_fill(a, self, b), _fill(b, other, a)[1:]])
        return Traj(np.r_[self.t, other.t[1:] + self.t[-1]], np.r_[self.q, other.q[1:]], np.r_[self.qd, other.qd[1:]],
                    np.r_[self.qdd, other.qdd[1:]], np.r_[self.stance, other.stance[1:]], cat(self.feet, other.feet),
                    cat(self.unreachable, other.unreachable))


def _fill(a, tr, like):
    """a, or a neutral array shaped like `like` for tr's samples (nan targets, False unreachable) when a is None."""
    if a is not None:
        return a
    return np.full((len(tr.t),) + like.shape[1:], np.nan if like.dtype.kind == 'f' else False, like.dtype)


# ---- joint space ----------------------------------------------------------------------------------------------------------

def interpolate(q0, q1, T, kind='quintic', stance=(True,) * 4):
    """Rest-to-rest move q0 -> q1 in T seconds: q = q0 + s(t/T) dq, qd = s'(t/T) dq / T, qdd = s''(t/T) dq / T^2."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    st = lambda n: np.tile(np.asarray(stance, bool), (n, 1))  # noqa: E731
    if T <= 0:
        return Traj(np.zeros(1), q1[None], np.zeros((1, 12)), np.zeros((1, 12)), st(1))
    t = np.arange(0, T + DT / 2, DT)
    s, s1, s2, _ = scaling(kind, t / T)
    dq = q1 - q0
    return Traj(t, q0 + s[:, None] * dq, s1[:, None] * dq / T, s2[:, None] * dq / T ** 2, st(len(t)))


def hold(q, T, stance=(True,) * 4):
    return interpolate(q, q, T, 'linear', stance)


def keyframes(q_start, moves, frames=None, kind='quintic', stance=(True,) * 4):
    """Chain of rest-to-rest moves from q_start. moves = [(frame name or 12 angles, duration s)]; the same frame twice in a
    row is a hold. frames maps names to angles (load_keyframes)."""
    q = np.asarray(q_start, float)
    tr = hold(q, 0.0, stance)
    for target, T in moves:
        q1 = np.asarray(frames[target] if isinstance(target, str) else target, float)
        tr = tr.then(interpolate(q, q1, T, kind, stance)); q = q1
    return tr


def capture(m, d):
    """Current joint angles (12,) of the simulated robot: the keyframe the robot is in."""
    return d.qpos[sim.index(m).qpos].copy()


def edit(q, leg, joint, value):
    """Copy of q with one joint set, e.g. edit(q, 'FL', 'calf', -2.0)."""
    q = np.array(q, float); q[3 * LEGS.index(leg) + JOINTS.index(joint)] = value
    return q


def save_keyframes(path, frames):
    path = pathlib.Path(path); path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({'units': 'rad', 'order': 'FL, FR, RL, RR x hip, thigh, calf',
                                'frames': {k: np.round(np.asarray(v, float), 6).tolist() for k, v in frames.items()}},
                               indent=1) + '\n')


def load_keyframes(path):
    raw = json.loads(pathlib.Path(path).read_text())['frames']
    frames = {k: np.asarray(v, float) for k, v in raw.items()}
    bad = [k for k, v in frames.items() if v.shape != (12,)]
    if bad:
        raise ValueError(f'keyframes {bad} do not have 12 joint angles')
    return frames


# ---- Cartesian foot curves (base frame), each a function s (n,) -> points (n, 3) starting at `start` for s = 0 -------------

def _uv(u, v):
    return np.asarray(u, float), np.asarray(v, float)


def line(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return lambda s: a + np.asarray(s)[:, None] * (b - a)


def circle(start, r, u=(1, 0, 0), v=(0, 0, 1)):
    """One turn of radius r in the plane spanned by unit vectors u, v (default sagittal x-z), starting and ending at start."""
    u, v = _uv(u, v); c = np.asarray(start, float) - r * u
    return lambda s: c + r * (np.cos(2 * np.pi * np.asarray(s))[:, None] * u + np.sin(2 * np.pi * np.asarray(s))[:, None] * v)


def figure_eight(start, a, b=None, u=(1, 0, 0), v=(0, 0, 1)):
    """Lemniscate of Gerono, half-width a along u and half-height b / 2 along v, crossing at start."""
    u, v = _uv(u, v); b = a if b is None else b; p0 = np.asarray(start, float)
    return lambda s: p0 + a * np.sin(2 * np.pi * np.asarray(s))[:, None] * u + b * (
        np.sin(2 * np.pi * np.asarray(s)) * np.cos(2 * np.pi * np.asarray(s)))[:, None] * v


def heart(start, width, u=(0, 1, 0), v=(0, 0, 1)):
    """Heart curve x = 16 sin^3 th, y = 13 cos th - 5 cos 2th - 2 cos 3th - cos 4th (width 32 units), scaled to `width` m,
    starting at the top cusp (th = 0, y = 5) placed at start. Default plane: lateral-vertical, the curve faces forward."""
    u, v = _uv(u, v); p0, k = np.asarray(start, float), width / 32.0

    def p(s):
        th = 2 * np.pi * np.asarray(s)
        x = 16 * np.sin(th) ** 3
        y = 13 * np.cos(th) - 5 * np.cos(2 * th) - 2 * np.cos(3 * th) - np.cos(4 * th) - 5
        return p0 + k * (x[:, None] * u + y[:, None] * v)
    return p


def parametric(fn):
    """Any user curve fn(s) -> (n, 3), checked for shape on three samples."""
    out = np.asarray(fn(np.array([0.0, 0.5, 1.0])))
    if out.shape != (3, 3):
        raise ValueError(f'curve must map s (n,) to points (n, 3), got shape {out.shape}')
    return lambda s: np.asarray(fn(np.asarray(s, float)), float)


def mirror_curve(c):
    """Reflect a base-frame curve in the sagittal plane (y -> -y): the left leg's curve becomes the right leg's."""
    return lambda s: c(s) * np.array([1.0, -1.0, 1.0])


def legs(m):
    return [Leg(m, l) for l in LEGS]


def foot_paths(m, q_start, paths, T, kind='quintic', stance=None, tol=1e-3):
    """Synchronised Cartesian motion: every leg in paths = {leg: curve} follows its base-frame curve at the same s(t / T);
    the other legs hold q_start. Each sample is converted by module 04's closed-form IK, keeping the branch closest to the
    previous sample. A sample with no solution keeps the previous angles and is flagged in .unreachable (the feasibility
    check rejects it). Joint velocity and acceleration are central differences of the IK samples."""
    L = legs(m)
    q_start = np.asarray(q_start, float)
    t = np.arange(0, T + DT / 2, DT); s = scaling(kind, t / T)[0]
    Q = np.tile(q_start, (len(t), 1)); feet = np.full((len(t), 4, 3), np.nan); un = np.zeros((len(t), 4), bool)
    for leg, curve in paths.items():
        i = LEGS.index(leg); sl = slice(3 * i, 3 * i + 3)
        P = curve(s); feet[:, i] = P
        gap = np.linalg.norm(P[0] - L[i].fk(q_start[sl]))
        if gap > tol:
            raise ValueError(f'{leg} curve starts {gap * 1e3:.1f} mm from the foot; prepend a line() from the current foot')
        q = q_start[sl].copy()
        for k, p in enumerate(P):
            sol = L[i].ik_closed_form(p)
            if len(sol):
                q = sol[np.argmin(np.abs(sol - q).sum(1))]
            else:
                un[k, i] = True
            Q[k, sl] = q
    qd = np.gradient(Q, DT, axis=0); qdd = np.gradient(qd, DT, axis=0)
    if stance is None:
        stance = [l not in paths for l in LEGS]
    return Traj(t, Q, qd, qdd, np.tile(np.asarray(stance, bool), (len(t), 1)), feet, un)


def body_shift(m, q_start, moves, kind='quintic'):
    """Move the body with all four feet planted: moves = [(displacement of the body from its start pose (3,) m, base frame,
    duration s)]. Each foot target in the base frame is its start position minus the displacement, so the plan is
    contact-consistent by construction (joint keyframes are not when the start posture is perturbed: README, pitfalls)."""
    L = legs(m); q = np.asarray(q_start, float)
    F0 = np.array([Li.fk(q[3 * i:3 * i + 3]) for i, Li in enumerate(L)])
    tr, prev = None, np.zeros(3)
    for disp, T in moves:
        disp = np.asarray(disp, float)
        seg = foot_paths(m, q if tr is None else tr.q[-1], {l: line(F0[i] - prev, F0[i] - disp) for i, l in enumerate(LEGS)},
                         T, kind, stance=(True,) * 4)
        tr, prev = seg if tr is None else tr.then(seg), disp
    return tr


def com_offset(m, q_start, lift, margin=0.04):
    """Body displacement (3,) m, base frame, for body_shift: the horizontal move, feet planted, that brings the CoM (module 08
    com) `margin` inside the support triangle of the feet that stay down (module 08 hull, margin), along the line from the CoM
    to that triangle's centroid. Module 09 makes the same shift with Locomotion.xy_offset before its one-leg lift. lift is a
    leg name or a list of names. Kinematic: the masses of the legs moving under the body are included through the IK."""
    L, T, q = legs(m), Tree(m), np.asarray(q_start, float)
    lift = [lift] if isinstance(lift, str) else list(lift)
    keep = [i for i, l in enumerate(LEGS) if l not in lift]
    if len(keep) < 3:
        raise ValueError('com_offset needs three feet down')
    F0 = np.array([Li.fk(q[3 * i:3 * i + 3]) for i, Li in enumerate(L)])
    V = B.hull(F0[keep])

    def marg(disp):                                             # margin after the body moves by disp, feet planted
        qe = q.copy()
        for i, Li in enumerate(L):
            sol = Li.ik_closed_form(F0[i] - disp)
            if not len(sol):
                return -np.inf
            qe[3 * i:3 * i + 3] = sol[np.argmin(np.abs(sol - q[3 * i:3 * i + 3]).sum(1))]
        return B.margin(B.com(T, np.r_[disp, 1.0, 0, 0, 0, qe]), V)     # base moved by disp, feet where they were
    c0 = B.com(T, np.r_[0.0, 0, 0, 1, 0, 0, 0, q])
    u = np.r_[F0[keep, :2].mean(0) - c0[:2], 0.0]; dist = np.linalg.norm(u); u /= dist
    s = np.linspace(0, 2 * dist, 41)                            # ponytail: grid then bisection; margin is not monotonic in s
    ok = [k for k, x in enumerate(s) if marg(x * u) >= margin]
    if not ok:
        raise ValueError(f'no body shift reaches a {margin * 1e3:.0f} mm margin over the feet {[LEGS[i] for i in keep]}')
    if ok[0] == 0:
        return np.zeros(3)
    lo, hi = s[ok[0] - 1], s[ok[0]]
    for _ in range(30):
        lo, hi = (lo, (lo + hi) / 2) if marg((lo + hi) / 2 * u) >= margin else ((lo + hi) / 2, hi)
    return hi * u


# ---- mirror and blend ------------------------------------------------------------------------------------------------------

SWAP = np.array([1, 0, 3, 2])                                   # FL <-> FR, RL <-> RR


def mirror(traj):
    """Left-right mirror: legs swap sides, hip abduction changes sign, thigh and knee keep theirs (their axes are along y,
    which the reflection y -> -y leaves unchanged). Foot targets are reflected."""
    sign = np.tile([-1.0, 1.0, 1.0], 4)
    cols = (3 * SWAP[:, None] + np.arange(3)).ravel()
    feet = None if traj.feet is None else traj.feet[:, SWAP] * np.array([1.0, -1.0, 1.0])
    un = None if traj.unreachable is None else traj.unreachable[:, SWAP]
    return Traj(traj.t.copy(), traj.q[:, cols] * sign, traj.qd[:, cols] * sign, traj.qdd[:, cols] * sign,
                traj.stance[:, SWAP], feet, un)


def blend(a, b, overlap, kind='quintic'):
    """a then b with the last `overlap` s of a and the first `overlap` s of b overlapped: q = (1 - w) q_a + w q_b, w = s(tau)
    over the overlap. With quintic w and C2 inputs the result is C2 (velocity and acceleration continuous)."""
    n = int(round(overlap / DT))
    if n < 1 or n >= min(len(a.t), len(b.t)):
        raise ValueError('overlap must be at least DT and shorter than both trajectories')
    A = a.resample(a.t[-1] - overlap + DT * np.arange(n + 1)); B = b.resample(DT * np.arange(n + 1))
    w, w1, w2, _ = scaling(kind, np.linspace(0, 1, n + 1))
    w, w1, w2 = w[:, None], w1[:, None] / overlap, w2[:, None] / overlap ** 2
    D, Dd = B.q - A.q, B.qd - A.qd
    mid = Traj(DT * np.arange(n + 1), A.q + w * D, A.qd + w * Dd + w1 * D,
               A.qdd + w * (B.qdd - A.qdd) + 2 * w1 * Dd + w2 * D, A.stance & B.stance)
    head = a.resample(a.t[a.t <= a.t[-1] - overlap + 1e-9])
    tail = replace(b.resample(b.t[b.t >= overlap - 1e-9]), t=b.t[b.t >= overlap - 1e-9] - overlap)
    strip = lambda x: replace(x, feet=None, unreachable=None)   # noqa: E731   blended foot targets are not tracked
    return strip(head).then(mid).then(strip(tail))


# ---- playback with pause and resume ------------------------------------------------------------------------------------------

class Player:
    """Playback clock for a Traj. Trajectory time tau advances at rate r: dtau/dt = r. pause() and resume() move r between 1
    and 0 with a quintic ramp of `ramp` seconds, so the reference decelerates instead of stopping dead. The reference is
        q = q(tau),  qd = r q'(tau),  qdd = r^2 q''(tau) + r_dot q'(tau)."""

    def __init__(self, traj, ramp=0.25):
        self.traj, self.ramp = traj, ramp
        self.tau, self.t_last, self.r0, self.r1, self.t_switch = 0.0, None, 1.0, 1.0, -np.inf

    def rate(self, t):
        s, s1, _, _ = scaling('quintic', (t - self.t_switch) / self.ramp)
        return float(self.r0 + (self.r1 - self.r0) * s), float((self.r1 - self.r0) * s1 / self.ramp)

    def pause(self, t):
        self.r0, self.r1, self.t_switch = self.rate(t)[0], 0.0, t

    def resume(self, t):
        self.r0, self.r1, self.t_switch = self.rate(t)[0], 1.0, t

    @property
    def done(self):
        return self.tau >= self.traj.duration

    def __call__(self, t):
        r, rdot = self.rate(t)
        if self.t_last is not None:
            self.tau += r * (t - self.t_last)                    # ponytail: explicit Euler on tau, exact while r is constant
        self.t_last = t
        q, qd, qdd = self.traj(self.tau)
        return q, r * qd, r * r * qdd + rdot * qd
