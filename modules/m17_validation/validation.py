"""Module 17: a validation harness over the integrated MuJoCo stack of module 15 (InEKF, A* + DWA, module 09 trot).

Three parts, all from first principles:
  1. Domain randomisation of one run: the physics model is perturbed (trunk mass, foot friction), the sensors get scaled noise,
     the torque reaches the motors late. The controller and the estimator keep the nominal model: they are never told.
  2. Per-run metrics: outcome and its cause, ATE of the estimate, cross-track error to the plan, speed tracking, loop timing.
  3. Statistics over runs: binomial confidence intervals (Wald, Wilson, Clopper-Pearson), the exact McNemar test for paired
     conditions, percentile bootstrap, a logistic fragility curve fitted by Newton's method, and delay margins of a PD loop.

Reused, not rewritten: module 15 `run_mission`, `build_model`, `Navigator`, `Proprioception`, `make_controller`; module 11
`umeyama` / `ate`; module 06 `Inertial`, `quantise`. MuJoCo is used to build and step the world and as ground truth.
Nothing here edits module 15: `randomised()` swaps two of its module-level factories for the duration of one run."""
import contextlib
import math
import pathlib
import sys
import time
from dataclasses import dataclass, asdict

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'm15_navigation'))
import navigation as N  # noqa: E402  (imports sim first, which sets MUJOCO_GL)
import mujoco  # noqa: E402
import sim  # noqa: E402

E11, S06 = N.E11, N.S06
CTRL_DT = N.CTRL_DT                                  # 4 ms: one latency step is one control tick
SUCCESS_TOL = 0.30                                   # m, true final distance that counts as arrived (module 15)
DEADLINE_MS = 1e3 * CTRL_DT                          # the controller tick must finish inside its own period

# the ranges of the task; one draw per run, in this order, from rng([seed_base, i]): the same run index i sees the same
# values in every condition (common random numbers), so conditions can be compared pair by pair
RANGES = dict(mass=(0.9, 1.1), mu=(0.4, 1.2), noise=(1.0, 3.0), latency_ms=(0.0, 12.0))
NOMINAL = dict(mass=1.0, mu=0.8, noise=1.0, latency_ms=0.0)          # mu 0.8: the MJCF foot (go2.xml class foot)
CONDITIONS = {'nominal': (), 'mass': ('mass',), 'friction': ('mu',), 'noise': ('noise',), 'latency': ('latency_ms',),
              'all': ('mass', 'mu', 'noise', 'latency_ms')}


@dataclass
class Params:
    seed: int = 0
    mass: float = 1.0              # total robot mass factor; the difference is added to (or taken from) the trunk
    mu: float = 0.8                # foot-floor Coulomb friction (set on the foot geoms, which have priority 1)
    noise: float = 1.0             # factor on IMU white noise, bias random walk, initial bias sd and foot-force noise
    latency_ms: float = 0.0        # torque transport delay, rounded to whole control ticks of 4 ms
    delay_legs: str = 'all'        # 'all', or only the legs the controller has in 'stance' / 'swing' (advanced diagnostic)
    sensor_latency_ms: float = 0.0  # delay of everything the sensors report (IMU, encoders, contact flags), whole ticks
    contact_settle_ms: float = 60.0  # time after touchdown before the filter may anchor the foot: module 15's 60 ms, or GATED_MS
    lead_ms: float = 0.0           # swing-loop delay compensation: the swing PD acts on the foot state this far ahead (README)
    lead_ref_ms: float = 0.0       # ... and tracks the Bezier reference this far ahead in swing progress

    @property
    def latency_ticks(self):
        return int(round(self.latency_ms / (1e3 * CTRL_DT)))

    @property
    def sensor_latency_ticks(self):
        return int(round(self.sensor_latency_ms / (1e3 * CTRL_DT)))


GATED_MS = 100.0      # touchdown gate of the fixed estimator (README, "Latency: the estimate arrives, the robot does not")


def sample(cond, i, seed_base=17, settle_ms=60.0):
    """Params of run i of a condition. All four values are drawn every time; those the condition does not randomise are reset
    to nominal. Latency is drawn on the 4 ms grid {0, 4, 8, 12} ms."""
    rng = np.random.default_rng([seed_base, i])
    v = dict(mass=rng.uniform(*RANGES['mass']), mu=rng.uniform(*RANGES['mu']), noise=rng.uniform(*RANGES['noise']),
             latency_ms=1e3 * CTRL_DT * rng.integers(0, round(RANGES['latency_ms'][1] / (1e3 * CTRL_DT)) + 1))
    out = {k: (v[k] if k in CONDITIONS[cond] else NOMINAL[k]) for k in NOMINAL}
    return Params(seed=1000 + i, contact_settle_ms=settle_ms, **out)


# ---- 1. domain randomisation -------------------------------------------------------------------------------------------------

def perturb(m, p):
    """Apply mass and friction of p to a compiled model in place. Mass: the trunk absorbs (p.mass - 1) * M_total, its inertia
    scaled by the same ratio (a payload spread like the trunk). Friction: the foot geoms carry priority 1 in the Menagerie
    MJCF, so MuJoCo takes their friction for the contact and ignores the floor's; both are set so the floor agrees.
    Returns the nominal total mass."""
    M = float(m.body_subtreemass[1])
    base = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'base')
    r = (m.body_mass[base] + (p.mass - 1.0) * M) / m.body_mass[base]
    m.body_mass[base] *= r; m.body_inertia[base] *= r
    feet = sim.index(m).feet
    floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
    m.geom_friction[feet, 0] = p.mu; m.geom_friction[floor, 0] = p.mu
    mujoco.mj_setConst(m, mujoco.MjData(m))                    # body_subtreemass and the other derived constants
    return M


class NoisyProprioception(N.Proprioception):
    """Module 15's sensors with every noise term multiplied by k. The initial biases are module 15's own draws times k, so the
    same seed gives the same direction of bias at every noise level (paired runs). L > 0 delays everything read() returns
    by L control ticks (the sensor-path latency of the sim-to-sim test); for the first L ticks the first reading is held."""

    def __init__(self, m, seed, k=1.0, L=0, **kw):
        super().__init__(m, seed, **kw)
        self.k, self.L, self.queue = k, int(L), []
        g, a = self.gyro, self.acc
        self.gyro = S06.Inertial(N=k * g.N, K=k * g.K, q=g.q, limit=g.limit, b0=k * g.b0)
        self.acc = S06.Inertial(N=k * a.N, K=k * a.K, q=a.q, limit=a.limit, b0=k * a.b0)
        self.true_bias = (self.gyro.b0.copy(), self.acc.b0.copy())

    def physics_step(self, m, d, stance=None):
        # module 15's method with the foot-force sd scaled; contact='schedule' is not used by this harness
        self.buf_g.append(d.sensordata[self.sl_g].copy()); self.buf_a.append(d.sensordata[self.sl_a].copy())
        Fz = sim.foot_forces(m, d)[:, 2] + self.k * N.SIGMA_F * self.rng.standard_normal(4)
        self.state = np.where(self.state, Fz > N.F_OFF, Fz > N.F_ON)
        self.run = np.where(self.state, self.run + 1, 0)
        self.q_prev, self.q = self.q, S06.quantise(d.qpos[self.idx.qpos], N.ENC_RES)

    def read(self):
        self.queue.append(super().read())
        if len(self.queue) > self.L + 1:
            self.queue.pop(0)
        return self.queue[0]


class TappedBridge(N.Bridge):
    """Module 15's state bridge, unchanged unless oracle_feet is set. hold['bridge'] gives ground-truth meters access to the
    filter (which feet it holds as contacts). oracle_feet=True is an intervention on the estimator only: the filter's
    contact-point input (module 11's rolling-foot velocity, body frame) is replaced by the true velocity of each foot-sphere
    centre, so a foot the filter anchors moves exactly as the real one does, slip included."""

    def __init__(self, *a, oracle_feet=False, hold=None, **kw):
        super().__init__(*a, **kw)
        self.oracle_feet, self._buf = oracle_feet, np.zeros(6)
        if hold is not None:
            hold['bridge'] = self

    def tick(self, d):
        if self.oracle_feet and self.flt is not None and 'contact_inputs' not in vars(self.flt):
            self.flt.contact_inputs = lambda q, dq, w: self.true_inputs(d)
        return super().tick(d)

    def true_inputs(self, d):
        u = np.zeros((4, 3))
        for i, g in enumerate(self.idx.feet):
            mujoco.mj_objectVelocity(self.m, d, mujoco.mjtObj.mjOBJ_GEOM, int(g), self._buf, 0)   # world frame
            u[i] = self.flt.R.T @ self._buf[3:]          # the filter applies d_i += R_hat u_i dt
        return u


class Delayed:
    """A controller whose torque reaches the motors L control ticks after it was computed (a pure transport delay, as a
    bus, a driver queue or a slow loop would add). Attribute reads and writes go to the wrapped controller, so module 15's
    loop sees the same object. For the first L ticks the first torque is held.

    legs selects which joints get the late torque (the others get the fresh one); the leg's mode is the controller's schedule
    at this tick and `age` counts the ticks since that leg last changed mode:
      'all'         every joint (the randomised latency of the harness)
      'stance'      legs in stance;  'swing'  legs in swing
      'handover'    legs in their first L ticks of swing: they receive the stance torque computed before lift-off
      'swing_loop'  legs in swing after their first L ticks: a pure delay inside the swing PD loop, no stance torque"""
    MODES = ('all', 'stance', 'swing', 'handover', 'swing_loop')

    def __init__(self, ctrl, L, legs='all'):
        assert legs in self.MODES, legs
        for k, v in (('c', ctrl), ('L', int(L)), ('buf', []), ('legs', legs), ('prev', None), ('age', np.zeros(4, int))):
            object.__setattr__(self, k, v)

    def __getattr__(self, k):
        return getattr(self.c, k)

    def __setattr__(self, k, v):
        setattr(self.c, k, v)

    def __call__(self, m, d):
        tau = np.array(self.c(m, d), float)
        self.buf.append(tau)
        if len(self.buf) > self.L + 1:
            self.buf.pop(0)
        if self.legs == 'all':
            return self.buf[0]
        st = np.asarray(self.c.stance, bool)
        age = np.zeros(4, int) if self.prev is None else np.where(st == self.prev, self.age + 1, 0)
        object.__setattr__(self, 'age', age); object.__setattr__(self, 'prev', st.copy())
        late = {'stance': st, 'swing': ~st, 'handover': ~st & (age < self.L), 'swing_loop': ~st & (age >= self.L)}[self.legs]
        return np.where(np.repeat(late, 3), self.buf[0], tau)


def lead_swing(c, lead_s):
    """Delay compensation of the swing loop, on this controller instance only: the swing foot's position is replaced by its
    prediction lead_s ahead, P + lead_s V (the torque that is computed now acts then). Stance feet are untouched."""
    feet = c.feet

    def led(q, v_w, w_w, R):
        P, J, V = feet(q, v_w, w_w, R)
        sw = ~c.gait.state(c.t_last)[0]
        return np.where(sw[:, None], P + lead_s * V, P), J, V
    c.feet = led


def _built(mk, m_nom, ctrl, kw, lead_ms=0.0):
    c = mk(m_nom, ctrl)
    if lead_ms:
        lead_swing(c, 1e-3 * lead_ms)
    for k, v in (kw or {}).items():          # e.g. swing gains kp_sw, kd_sw of module 09
        assert hasattr(c, k), k
        setattr(c, k, v)
    return c


@contextlib.contextmanager
def randomised(m_nom, p, ctrl_kw=None, oracle_feet=False, hold=None):
    """Inside the block, module 15's run_mission builds its controller from the nominal model m_nom (so it keeps the nominal
    mass), sets ctrl_kw on it, wraps it in the latency, reads its sensors through NoisyProprioception(p.noise) with the
    sensor-path latency, and builds its state bridge as a TappedBridge."""
    mk, pr, br, pc, sref = N.make_controller, N.Proprioception, N.Bridge, time.perf_counter, N.L9.swing_ref
    time.perf_counter = time.thread_time      # module 15 times its ticks with perf_counter: count this thread's CPU time, not
    # the wall time, which on a shared machine (load 20 on 32 cores) is the scheduler's queue and not the controller's work
    N.make_controller = lambda m, ctrl='trot': Delayed(_built(mk, m_nom, ctrl, ctrl_kw, p.lead_ms), p.latency_ticks, p.delay_legs)
    if p.lead_ref_ms:                         # the reference is read lead_ref_ms further along the swing (progress capped at 1)
        N.L9.swing_ref = lambda p0, pf, h, s, T, *a: sref(p0, pf, h, min(s + 1e-3 * p.lead_ref_ms / T, 1.0), T, *a)
    N.Proprioception = lambda m, seed, **kw: NoisyProprioception(m, seed, p.noise, p.sensor_latency_ticks,
                                                                 **{'settle': p.contact_settle_ms * 1e-3, **kw})
    N.Bridge = lambda *a, **kw: TappedBridge(*a, oracle_feet=oracle_feet, hold=hold, **kw)
    try:
        yield
    finally:
        N.make_controller, N.Proprioception, N.Bridge, time.perf_counter, N.L9.swing_ref = mk, pr, br, pc, sref


# ---- 2. one run and its metrics ----------------------------------------------------------------------------------------------

BOXW = N.World(boxes=[(2.0, 0.3, 0.4, 0.6, 0.5)])     # module 15's fundamental mission: one box between A and B
START, GOAL = (0.0, 0.0, 0.0), (4.0, 0.0)
T_MAX = 25.0


def run(p, world=BOXW, start=START, goal=GOAL, t_max=T_MAX, keep_qpos=False, on_step=None, ctrl_kw=None, oracle_feet=False,
        hold=None):
    """One randomised mission. on_step(m, d) is called after every physics step (module 15's `rec` hook; ground truth for
    scoring only); hold['bridge'] is the mission's state bridge. Returns (metrics dict, raw module 15 output)."""
    m, d = N.build_model(world); m_nom, _ = N.build_model(world)
    perturb(m, p)
    occ, org = N.occupancy(world, 0.05, (-1, 5), (-2, 2))
    nav = N.Navigator(occ, 0.05, org, goal)
    with randomised(m_nom, p, ctrl_kw, oracle_feet, hold):
        o = N.run_mission(m, d, N.Mission(start, goal, t_max, p.seed), nav, estimator='inekf', keep_qpos=keep_qpos,
                          log_every=0.04 if keep_qpos else 0.05, rec=on_step)
    return metrics(o, p), o


def cause(o):
    """Why a run failed, first cause that applies, or None for a success."""
    if o.get('fault'):
        return 'fault'
    if o['fell']:
        return 'fall'
    if o['collided']:
        return 'collision'
    if not o['reached']:
        return 'timeout'
    if o['final_err_true'] > SUCCESS_TOL:
        return 'goal_miss'
    return None


def down(r):
    """The robot was lost: it fell, or module 08's QP had no feasible start. A fault ends module 15's mission with no torque
    command, which on hardware is a collapse; in this harness the 53 faults came at 12 to 49 degrees of logged tilt (median
    35, README, failure analysis)."""
    return bool(r['fell'] or r['cause'] == 'fault')


def cross_track(P, path):
    """Distance of each point of P (n, 2) to the polyline path (k, 2)."""
    A, B = path[:-1], path[1:]
    AB = B - A; L2 = np.maximum((AB ** 2).sum(1), 1e-12)
    t = np.clip(((P[:, None] - A[None]) * AB[None]).sum(2) / L2[None], 0, 1)
    Q = A[None] + t[..., None] * AB[None]
    return np.sqrt(((P[:, None] - Q) ** 2).sum(2)).min(1)


def metrics(o, p):
    c = cause(o)
    k0 = np.searchsorted(o['t'], o['t_start'] or 0.0)
    t, P, Pe = o['t'][k0:], o['p'][k0:], o['p_est'][k0:]
    out = dict(params=asdict(p), success=c is None, cause=c, fell=bool(o['fell']), final_err_true=o['final_err_true'],
               est_err_end=o['est_err_end'], time_s=None if np.isnan(o['time_s']) else float(o['time_s']),
               min_clear=o['min_clear'], t_end=float(o['t'][-1]) if len(o['t']) else 0.0)
    if len(t) > 10:
        e = P - Pe
        out['err_rms_raw_m'] = float(np.sqrt((e ** 2).sum(1).mean()))          # what the navigator acted on
        out['ate_m'] = E11.ate(Pe, P)[0]                                       # Sturm et al.: after rigid alignment
        out['err_xy_max_m'] = float(np.hypot(*e[:, :2].T).max())
        # cross-track: the true base against the plan in force at each time
        xt = np.full(len(t), np.nan)
        for j, (tp, path) in enumerate(o['paths']):
            t_next = o['paths'][j + 1][0] if j + 1 < len(o['paths']) else np.inf
            sel = (t >= tp) & (t < t_next)
            if sel.any() and len(path) > 1:
                xt[sel] = cross_track(P[sel, :2], np.asarray(path))
        out['xtrack_rms_m'] = float(np.sqrt(np.nanmean(xt ** 2))) if np.isfinite(xt).any() else None
        out['xtrack_max_m'] = float(np.nanmax(xt)) if np.isfinite(xt).any() else None
        cmd, vt = o['cmd'][k0:], o['v_true'][k0:]
        out['v_track_rms_mps'] = float(np.sqrt(np.mean((cmd[:, 0] - vt[:, 0]) ** 2)))
        out['tilt_max_deg'] = float(o['tilt'][k0:].max())
    cm = o['ctrl_ms']
    out.update(ctrl_ms_p50=float(np.median(cm)), ctrl_ms_p99=float(np.percentile(cm, 99)), ctrl_ms_max=float(cm.max()),
               deadline_miss_frac=float(np.mean(cm > DEADLINE_MS)), n_ticks=int(len(cm)),
               nav_ms_p95=float(np.percentile(o['nav_ms'], 95)) if len(o['nav_ms']) else None)
    return out


# ---- 3. statistics -----------------------------------------------------------------------------------------------------------

def z_of(conf):
    """Two-sided standard normal quantile, by bisection on erf (no scipy in the method)."""
    lo, hi, target = 0.0, 10.0, conf
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if math.erf(mid / math.sqrt(2)) < target else (lo, mid)
    return 0.5 * (lo + hi)


def wald(k, n, conf=0.95):
    ph, z = k / n, z_of(conf)
    h = z * math.sqrt(ph * (1 - ph) / n)
    return max(0.0, ph - h), min(1.0, ph + h)


def wilson(k, n, conf=0.95):
    """Invert the score test |ph - p| <= z sqrt(p (1-p) / n): the roots of a quadratic in p."""
    ph, z = k / n, z_of(conf)
    c = (ph + z * z / (2 * n)) / (1 + z * z / n)
    h = z / (1 + z * z / n) * math.sqrt(ph * (1 - ph) / n + z * z / (4 * n * n))
    return max(0.0, c - h), min(1.0, c + h)


def binom_cdf(k, n, p):
    """P(X <= k), X ~ Bin(n, p), summed term by term."""
    if k < 0:
        return 0.0
    if k >= n:
        return 1.0
    return float(sum(math.comb(n, j) * p ** j * (1 - p) ** (n - j) for j in range(k + 1)))


def clopper_pearson(k, n, conf=0.95):
    """Exact interval: the lower bound is the p at which P(X >= k) = alpha/2, the upper the p at which P(X <= k) = alpha/2.
    Both tails are monotone in p, so bisection finds them."""
    a = (1 - conf) / 2

    def root(f):                      # f increasing in p, f(0) < 0 < f(1)
        lo, hi = 0.0, 1.0
        for _ in range(100):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if f(mid) < 0 else (lo, mid)
        return 0.5 * (lo + hi)
    lower = 0.0 if k == 0 else root(lambda p: (1 - binom_cdf(k - 1, n, p)) - a)
    upper = 1.0 if k == n else root(lambda p: a - binom_cdf(k, n, p))
    return lower, upper


def runs_needed(p_max, conf=0.95):
    """Smallest n such that n successes in n runs give a one-sided upper bound on the failure rate below p_max:
    (1 - p_max)^n <= 1 - conf."""
    return math.ceil(math.log(1 - conf) / math.log(1 - p_max))


def mcnemar(a, b):
    """Exact two-sided McNemar test on paired booleans a, b (same seeds): under H0 the discordant pairs split 50/50.
    Returns (n01, n10, p)."""
    a, b = np.asarray(a, bool), np.asarray(b, bool)
    n01, n10 = int(np.sum(~a & b)), int(np.sum(a & ~b))
    nd = n01 + n10
    if nd == 0:
        return n01, n10, 1.0
    p = min(1.0, 2 * binom_cdf(min(n01, n10), nd, 0.5))
    return n01, n10, p


def bootstrap_ci(x, stat=np.median, conf=0.95, B=4000, seed=0):
    """Percentile bootstrap: resample x with replacement B times, take the alpha/2 and 1 - alpha/2 quantiles of stat."""
    x = np.asarray(x, float); rng = np.random.default_rng(seed)
    s = np.array([stat(x[rng.integers(0, len(x), len(x))]) for _ in range(B)])
    a = (1 - conf) / 2
    return float(np.quantile(s, a)), float(np.quantile(s, 1 - a))


def logistic_fit(x, y, iters=50):
    """MLE of p(y=1 | x) = 1 / (1 + exp(-(b0 + b1 x))) by Newton's method on the log-likelihood.
    Gradient X^T (y - p), Hessian -X^T W X with W = diag(p (1-p)). Returns (beta, covariance = (X^T W X)^-1, n_iter)."""
    X = np.c_[np.ones(len(x)), np.asarray(x, float)]; y = np.asarray(y, float)
    b = np.zeros(2)
    for it in range(iters):
        p = 1 / (1 + np.exp(-X @ b))
        H = X.T @ (X * (p * (1 - p))[:, None])
        step = np.linalg.solve(H + 1e-12 * np.eye(2), X.T @ (y - p))
        b = b + step
        if np.abs(step).max() < 1e-12:
            break
    p = 1 / (1 + np.exp(-X @ b))
    H = X.T @ (X * (p * (1 - p))[:, None])
    return b, np.linalg.inv(H), it + 1


def separated(x, y):
    """True when one threshold splits the outcomes, ties allowed at one x (complete or quasi-complete separation): the
    logistic MLE then does not exist, the slope grows without bound under Newton's method."""
    x, y = np.asarray(x, float), np.asarray(y, bool)
    if y.all() or (~y).all():
        return True
    return bool(x[y].min() >= x[~y].max())


def fragility(x, y):
    """Point where failures reach one half. Logistic MLE when it exists; under separation, linear interpolation of the
    per-level failure fraction, with the bracket of levels as its interval."""
    x, y = np.asarray(x, float), np.asarray(y, bool)
    if not separated(x, y):
        b, cov, it = logistic_fit(x, y)
        x5, sd = x50(b, cov)
        return dict(method='logistic', beta=b.tolist(), x50=x5, sd=sd, lo=x5 - 2 * sd, hi=x5 + 2 * sd, iters=it)
    lv = np.unique(x); fr = np.array([y[x == v].mean() for v in lv])
    j = int(np.argmax(fr >= 0.5))
    if fr[j] < 0.5:
        return dict(method='none', x50=None, sd=None, lo=float(lv[-1]), hi=None)
    if j == 0:
        return dict(method='interp', x50=float(lv[0]), sd=None, lo=None, hi=float(lv[0]))
    x5 = lv[j - 1] + (0.5 - fr[j - 1]) / (fr[j] - fr[j - 1]) * (lv[j] - lv[j - 1])
    return dict(method='interp', x50=float(x5), sd=None, lo=float(lv[j - 1]), hi=float(lv[j]))


def x50(b, cov):
    """Point where the fitted probability is 1/2, x50 = -b0 / b1, with its delta-method sd."""
    g = np.array([-1 / b[1], b[0] / b[1] ** 2])
    return float(-b[0] / b[1]), float(np.sqrt(g @ cov @ g))


# ---- delay margin of a PD loop on a mass ---------------------------------------------------------------------------------

def delay_margin(kp, kd, mass=1.0):
    """Continuous time: L(s) = (kd s + kp) e^{-s tau} / (mass s^2). Gain crossover from |kd j w + kp| = mass w^2, phase margin
    atan(kd w_c / kp); the delay that uses it up is tau = PM / w_c. Returns (w_c rad/s, PM rad, tau s)."""
    a, b = kd / mass, kp / mass
    wc = math.sqrt((a * a + math.sqrt(a ** 4 + 4 * b * b)) / 2)
    pm = math.atan2(a * wc, b)
    return wc, pm, pm / wc


def discrete_delay_limit(kp, kd, mass=1.0, T=CTRL_DT, h=0.002, L_max=60):
    """Second check, no frequency domain: the plant integrated exactly per physics step h (double integrator), the PD force
    computed every T from the state, applied L control ticks later. Smallest L whose closed loop has spectral radius >= 1."""
    n = round(T / h)
    Ad = np.array([[1, h], [0, 1]]); Bd = np.array([h * h / 2, h]) / mass
    A_T = np.linalg.matrix_power(Ad, n); B_T = sum(np.linalg.matrix_power(Ad, j) @ Bd for j in range(n))
    K = np.array([kp, kd])
    for L in range(L_max + 1):
        # state [x, v, u_{k-1}, ..., u_{k-L}]: u_k = -K x_k enters the queue, u_{k-L} is applied
        dim = 2 + L
        A = np.zeros((dim, dim))
        if L == 0:
            A[:2, :2] = A_T - np.outer(B_T, K)
        else:
            A[:2, :2] = A_T; A[:2, 1 + L] = B_T
            A[2, :2] = -K
            for j in range(1, L):
                A[2 + j, 1 + j] = 1.0
        if np.abs(np.linalg.eigvals(A)).max() >= 1.0:
            return L
    return None


def leg_delay_limit(M, B, J, kp, kd, b_ctrl, T=CTRL_DT, h=0.002, L_max=60):
    """The swing leg as three joints on a fixed base, linearised at one pose: M qdd = u_applied - B qd, with module 09's swing
    law u = -kp J^T J q - kd J^T J qd + b_ctrl qd (Cartesian PD through J^T, plus the term that cancels the MJCF joint
    damping B). The physical damping acts at once; u arrives L control ticks late. Integrated as MuJoCo's Euler step treats
    damping (implicitly): v+ = v + h (M + h B)^-1 (u - B v), q+ = q + h v+. Smallest L with spectral radius >= 1."""
    n = round(T / h); I3 = np.eye(3)
    Mi = np.linalg.inv(M + h * B)
    A1 = np.block([[I3, h * (I3 - h * Mi @ B)], [np.zeros((3, 3)), I3 - h * Mi @ B]]); B1 = np.vstack([h * h * Mi, h * Mi])
    AT, BT = np.eye(6), np.zeros((6, 3))
    for _ in range(n):
        AT, BT = A1 @ AT, A1 @ BT + B1
    G = np.hstack([-kp * J.T @ J, -(kd * J.T @ J - b_ctrl * I3)])
    for L in range(L_max + 1):
        A = np.zeros((6 + 3 * L, 6 + 3 * L))
        if L == 0:
            A[:6, :6] = AT + BT @ G
        else:
            A[:6, :6] = AT; A[:6, 3 + 3 * L:] = BT; A[6:9, :6] = G     # u_k enters the queue, u_{k-L} is applied
            for j in range(1, L):
                A[6 + 3 * j:9 + 3 * j, 3 + 3 * j:6 + 3 * j] = I3
        if np.abs(np.linalg.eigvals(A)).max() >= 1.0:
            return L
    return None
