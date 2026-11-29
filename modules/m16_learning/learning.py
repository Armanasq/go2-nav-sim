"""Learning-based locomotion of the Go2 from first principles, numpy only: the velocity-tracking problem written as an MDP
(observation, action, reward, termination), a multilayer perceptron with hand-written backpropagation, the Adam optimiser,
behaviour cloning and DAgger of module 09's model-based controller, and two black-box reinforcement-learning methods
(an antithetic evolution strategy on a residual policy, and the cross-entropy method on gait parameters).

Reused, not rewritten: module 09 `Locomotion` (the expert: gait scheduler, Raibert footholds, Bezier swing, GRF QP),
`gaits`, `rotz`, `yaw_of`; module 10 `MPCLocomotion` (second model-based baseline, evaluation only). MuJoCo is used to
step the simulation and to read the simulated state; the policy's observation is built here from that state the way a
state estimator (module 11) would deliver it.

Conventions: world z up; joint vectors FL, FR, RL, RR x hip, thigh, calf; velocity commands (vx, vy, wz) in the heading
frame (base yawed, roll and pitch removed), as in module 09. Actions are 12 joint torques (N m) at the control rate."""
import pathlib, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
for p in (HERE.parent, HERE.parent / 'm09_locomotion', HERE.parent / 'm10_mpc'):
    sys.path.insert(0, str(p))
import mujoco  # noqa: E402
import sim  # noqa: E402
from common import quat_to_R  # noqa: E402
import locomotion as L9  # noqa: E402                                     (module 09)

CTRL_DT = 0.004                       # s, 250 Hz policy and expert rate, as module 09's validation
TROT = L9.gaits()['trot']             # period 0.4 s, duty 0.5, diagonal pairs
TAU_MAX = np.tile([23.7, 23.7, 45.43], 4)
FOOT_MU = 0.8                         # go2.xml foot friction (class "foot", priority 1, so it is the contact friction)
CMD_LO, CMD_HI = np.array([-0.4, -0.3, -1.0]), np.array([0.8, 0.3, 1.0])
CMD_ACC = np.array([1.0, 1.0, 2.0])   # command rate limits (m/s^2, m/s^2, rad/s^2), module 09's ACC
E_MAX = 0.05                          # m, module 09's clip on the integrated position error

# ---- observation -------------------------------------------------------------------------------------------------------------
OBS_NAMES = (['v_b'] * 3 + ['w_b'] * 3 + ['g_b'] * 3 + ['z'] + ['q-q0'] * 12 + ['dq'] * 12 + ['cmd'] * 3 + ['phase'] * 2 +
             ['e_xy'] * 2 + ['e_yaw'])
N_OBS, N_ACT = len(OBS_NAMES), 12


class CommandIntegrator:
    """The command integrator of module 09, kept outside the expert so a policy can observe it. Each tick:
        p_d += Rz(yaw_d) [vx, vy] dt,   yaw_d += wz dt,   e = clip(p_d - p, +-E_MAX) (and p_d dragged back by the excess).
    Its state is what makes module 09 a controller with memory; without it in the observation the expert's action is not a
    function of what the student sees (README, Theory)."""

    def __init__(self, d, height):
        R = quat_to_R(d.qpos[3:7])
        self.p_d = np.r_[d.qpos[:2], height]; self.yaw_d = L9.yaw_of(R); self.t_last = None

    def update(self, d, cmd):
        dt = 0.0 if self.t_last is None else d.time - self.t_last
        self.t_last = d.time
        v_d = L9.rotz(self.yaw_d) @ np.r_[cmd[0], cmd[1], 0.0]
        self.p_d[:2] += v_d[:2] * dt; self.yaw_d += cmd[2] * dt
        e = self.p_d[:2] - d.qpos[:2]
        e_c = np.clip(e, -E_MAX, E_MAX)
        self.p_d[:2] -= e - e_c
        return e_c


def observe(d, cmd, integ, t_gait):
    """N_OBS observation: base velocity (body), angular velocity (body), gravity direction (body), base height, joint angles
    relative to the standing pose, joint rates, command, trot phase (sin, cos), integrated position error (heading frame) and
    yaw error. Updates the integrator, so call it exactly once per control tick."""
    R = quat_to_R(d.qpos[3:7]); yaw = L9.yaw_of(R)
    e_w = integ.update(d, cmd)
    e_h = L9.rotz(yaw)[:2, :2].T @ e_w
    ph = 2 * np.pi * np.mod(t_gait / TROT.period, 1.0)
    return np.concatenate([R.T @ d.qvel[:3], d.qvel[3:6], -R[2], [d.qpos[2]], d.qpos[7:] - sim.Q_STAND, d.qvel[6:], cmd,
                           [np.sin(ph), np.cos(ph)], e_h, [np.arctan2(np.sin(integ.yaw_d - yaw), np.cos(integ.yaw_d - yaw))]])


def heading_velocity(d):
    """(vx, vy) in the heading frame and the world yaw rate: the quantities the command asks for."""
    R = quat_to_R(d.qpos[3:7])
    v_h = L9.rotz(L9.yaw_of(R)).T @ d.qvel[:3]
    return v_h[:2], (R @ d.qvel[3:6])[2]


# ---- reward and termination --------------------------------------------------------------------------------------------------
REWARD_W = dict(lin=1.0, yaw=0.5, vz=2.0, rp=0.05, tau=2e-5, dtau=2e-6, fall=-10.0)
SIGMA_V, SIGMA_W = 0.25, 0.5          # m/s, rad/s: kernel widths of the tracking terms


def reward(d, cmd, tau, tau_prev, w=REWARD_W):
    """Per-tick reward (README, Theory): bounded tracking kernels minus quadratic regularisers. Returns (r, terms)."""
    v, wz = heading_velocity(d)
    w_b = d.qvel[3:6]
    terms = dict(lin=np.exp(-np.sum((v - cmd[:2]) ** 2) / SIGMA_V ** 2), yaw=np.exp(-(wz - cmd[2]) ** 2 / SIGMA_W ** 2),
                 vz=-d.qvel[2] ** 2, rp=-(w_b[0] ** 2 + w_b[1] ** 2), tau=-float(tau @ tau),
                 dtau=-float((tau - tau_prev) @ (tau - tau_prev)))
    return sum(w[k] * terms[k] for k in terms), terms


def fallen(d):
    """Termination: base below 0.15 m or tilt above 60 degrees (module 10's fall test)."""
    R = quat_to_R(d.qpos[3:7])
    return d.qpos[2] < 0.15 or R[2, 2] < 0.5


# ---- multilayer perceptron and Adam --------------------------------------------------------------------------------------------

class MLP:
    """y = W_L h_{L-1} + b_L,  h_l = tanh(W_l h_{l-1} + b_l),  h_0 = (x - mu_x) / s_x;  output de-normalised y s_y + mu_y.
    Parameters live in one flat vector `theta` (views per layer) so Adam, ES and the gradient check all see one array."""

    def __init__(self, sizes, rng, out_gain=1.0):
        self.sizes = list(sizes)
        shapes = [(o, i) for i, o in zip(sizes[:-1], sizes[1:])]
        n = sum(o * i + o for o, i in shapes)
        self.theta = np.zeros(n)
        self.W, self.b, k = [], [], 0
        for li, (o, i) in enumerate(shapes):
            self.W.append(self.theta[k:k + o * i].reshape(o, i)); k += o * i
            self.b.append(self.theta[k:k + o]); k += o
            gain = out_gain if li == len(shapes) - 1 else 1.0
            self.W[-1][:] = rng.normal(0, gain / np.sqrt(i), (o, i))        # LeCun normal: unit-variance pre-activations
        self.mu_x, self.s_x = np.zeros(sizes[0]), np.ones(sizes[0])
        self.mu_y, self.s_y = np.zeros(sizes[-1]), np.ones(sizes[-1])

    def set_norm(self, X, Y):
        self.mu_x, self.s_x = X.mean(0), X.std(0) + 1e-6
        self.mu_y, self.s_y = Y.mean(0), Y.std(0) + 1e-6

    def forward(self, x, cache=False):
        """Normalised output (n, out) for normalised input rows x. With cache=True also returns the layer activations."""
        hs = [x]
        for W, b in zip(self.W[:-1], self.b[:-1]):
            hs.append(np.tanh(hs[-1] @ W.T + b))
        y = hs[-1] @ self.W[-1].T + self.b[-1]
        return (y, hs) if cache else y

    def backward(self, hs, gy):
        """Gradient of a loss with dL/dy = gy (n, out) with respect to theta, by the chain rule layer by layer:
        dL/dW_l = delta_l^T h_{l-1},  dL/db_l = sum delta_l,  delta_{l-1} = (delta_l W_l) * (1 - h_{l-1}^2)."""
        g = np.zeros_like(self.theta); views = self._views(g)
        delta = gy
        for li in range(len(self.W) - 1, -1, -1):
            gW, gb = views[li]
            gW[:] = delta.T @ hs[li]; gb[:] = delta.sum(0)
            if li:
                delta = (delta @ self.W[li]) * (1 - hs[li] ** 2)
        return g

    def _views(self, g):
        out, k = [], 0
        for W, b in zip(self.W, self.b):
            gW = g[k:k + W.size].reshape(W.shape); k += W.size
            gb = g[k:k + b.size]; k += b.size
            out.append((gW, gb))
        return out

    def __call__(self, obs):
        """Policy action in physical units for one observation (or a batch)."""
        return self.forward((np.asarray(obs) - self.mu_x) / self.s_x) * self.s_y + self.mu_y

    def mse(self, Xn, Yn):
        """Loss 1/(2n) sum ||y - y*||^2 on normalised data and its gradient."""
        y, hs = self.forward(Xn, cache=True)
        r = y - Yn
        return 0.5 * np.mean(np.sum(r ** 2, 1)), self.backward(hs, r / len(Xn))

    def copy(self):
        c = MLP.__new__(MLP); c.sizes = list(self.sizes); c.theta = self.theta.copy()
        c.W, c.b, k = [], [], 0
        for W, b in zip(self.W, self.b):
            c.W.append(c.theta[k:k + W.size].reshape(W.shape)); k += W.size
            c.b.append(c.theta[k:k + b.size]); k += b.size
        c.mu_x, c.s_x, c.mu_y, c.s_y = self.mu_x.copy(), self.s_x.copy(), self.mu_y.copy(), self.s_y.copy()
        return c


class Adam:
    """Kingma and Ba (2015), Algorithm 1: m = b1 m + (1 - b1) g, v = b2 v + (1 - b2) g^2,
    theta -= lr (m / (1 - b1^t)) / (sqrt(v / (1 - b2^t)) + eps). Updates `theta` in place (a view stays valid)."""

    def __init__(self, theta, lr=1e-3, b1=0.9, b2=0.999, eps=1e-8):
        self.theta, self.lr, self.b1, self.b2, self.eps = theta, lr, b1, b2, eps
        self.m, self.v, self.t = np.zeros_like(theta), np.zeros_like(theta), 0

    def step(self, g):
        self.t += 1
        self.m = self.b1 * self.m + (1 - self.b1) * g
        self.v = self.b2 * self.v + (1 - self.b2) * g * g
        mh, vh = self.m / (1 - self.b1 ** self.t), self.v / (1 - self.b2 ** self.t)
        self.theta -= self.lr * mh / (np.sqrt(vh) + self.eps)


def fit(net, X, Y, rng, epochs=30, batch=256, lr=1e-3, val=0.1, renorm=True):
    """Supervised regression of Y on X with minibatch Adam. Returns the per-epoch (train, validation) loss history."""
    if renorm:
        net.set_norm(X, Y)
    Xn, Yn = (X - net.mu_x) / net.s_x, (Y - net.mu_y) / net.s_y
    perm = rng.permutation(len(X)); nv = int(val * len(X))
    iv, it = perm[:nv], perm[nv:]
    opt, hist = Adam(net.theta, lr), []
    for ep in range(epochs):
        opt.lr = lr * (0.5 * (1 + np.cos(np.pi * ep / epochs)))         # cosine schedule to settle the last epochs
        idx = rng.permutation(it)
        for k in range(0, len(idx), batch):
            j = idx[k:k + batch]
            opt.step(net.mse(Xn[j], Yn[j])[1])
        hist.append((net.mse(Xn[it[:20000]], Yn[it[:20000]])[0], net.mse(Xn[iv], Yn[iv])[0] if nv else np.nan))
    return np.array(hist)


# ---- environment and rollouts --------------------------------------------------------------------------------------------------

_SETTLED = {}


def settled_state(m):
    """Base and joint state after 0.5 s of module 09's stand gait from sim.place_on_ground (computed once per model), always
    at the nominal foot friction: the cache is filled by the first reset, so without this the start state of every later
    episode would depend on the friction of whichever scenario happened to run first (README, Tips and pitfalls)."""
    key = id(m)
    if key not in _SETTLED:
        feet = sim.index(m).feet; mu = m.geom_friction[feet, 0].copy()
        set_friction(m, FOOT_MU)
        d = mujoco.MjData(m); sim.place_on_ground(m, d)
        c = L9.Locomotion(m, L9.gaits()['stand'])
        sim.run(m, d, c, 0.5, CTRL_DT)
        m.geom_friction[feet, 0] = mu
        _SETTLED[key] = (d.qpos.copy(), d.qvel.copy(), c.height)
    return _SETTLED[key]


def make_env(friction=FOOT_MU):
    """(m, d) on the floor with the foot friction set (contact friction is the foot's: priority 1 in go2.xml)."""
    m, d = sim.load()
    set_friction(m, friction)
    return m, d


def set_friction(m, mu):
    """Foot sliding friction, in place (the floor's 1.0 is overridden: the foot geoms have priority 1)."""
    m.geom_friction[sim.index(m).feet, 0] = mu


def reset(m, d):
    qpos, qvel, h = settled_state(m)
    mujoco.mj_resetData(m, d)
    d.qpos[:], d.qvel[:] = qpos, qvel
    mujoco.mj_forward(m, d)
    return h


def random_command_profile(rng, dur, seg=2.0, p_zero=0.25):
    """Piecewise-constant command levels drawn uniformly in [CMD_LO, CMD_HI] (each component zero with probability p_zero),
    one level per `seg` seconds, rate limited by CMD_ACC. Returns cmd(t)."""
    n = int(np.ceil(dur / seg))
    lv = rng.uniform(CMD_LO, CMD_HI, (n, 3)) * (rng.random((n, 3)) > p_zero)
    return rate_limited([(seg, l) for l in lv])


def rate_limited(segments):
    """Command function from [(duration, (vx, vy, wz)), ...], rate limited by CMD_ACC (module 09's `profile`)."""
    ends = np.cumsum([s for s, _ in segments]); levels = np.array([l for _, l in segments], float)
    st = dict(t=0.0, u=np.zeros(3))

    def cmd(t):
        k = min(int(np.searchsorted(ends, t, side='right')), len(levels) - 1)
        dt = max(t - st['t'], 0.0); st['t'] = t
        st['u'] = st['u'] + np.clip(levels[k] - st['u'], -CMD_ACC * dt, CMD_ACC * dt)
        return st['u'].copy()
    return cmd


class Expert:
    """Module 09's controller on the trot gait, started at phase 0 at t = 0, as a callable expert(m, d, cmd) -> torques."""

    def __init__(self, m, kind='m09', **kw):
        if kind == 'm10':
            import mpc as M10
            self.c = M10.MPCLocomotion(m, TROT, **kw)
        else:
            self.c = L9.Locomotion(m, TROT, **kw)

    def __call__(self, m, d, cmd):
        self.c.cmd[:] = cmd
        return self.c(m, d)


def rollout(m, d, policy, cmd_fn, dur, expert=None, beta=0.0, rng=None, noise=0.0, residual=None, log=False,
            on_step=None):
    """One episode from the settled stand. Every control tick: observation o_t, student action a_t = policy(o_t)
    (+ residual(o_t)), optional expert label a*_t, executed action = a* with probability beta else a (DAgger mixing), plus
    Gaussian torque noise of `noise` times TAU_MAX. Stops early on a fall. Returns a dict: obs, labels, rewards, velocities,
    commands, fallen, and the summed reward terms."""
    h = reset(m, d)
    integ = CommandIntegrator(d, h)
    lo, hi = m.actuator_ctrlrange.T
    act = sim.index(m).act
    O, A, Rw, V, Cm, T = [], [], [], [], [], []
    tau_prev = np.zeros(12); fell = False; terms_sum = {}
    if expert is None and policy is None:
        raise ValueError('rollout needs a policy or an expert')
    dec = round(CTRL_DT / m.opt.timestep)
    for k in range(round(dur / CTRL_DT)):
        t = d.time
        cmd = cmd_fn(t)
        o = observe(d, cmd, integ, t)
        try:
            a_exp = expert(m, d, cmd) if expert is not None else None
        except ValueError:                     # module 08's QP has no feasible start: counted as a fall, as in module 10
            fell = True
            break
        if policy is None or (expert is not None and rng is not None and beta > 0 and rng.random() < beta):
            tau = a_exp.copy()
        else:
            tau = policy(o)
            if residual is not None:
                tau = tau + residual(o)
        if noise > 0:
            tau = tau + rng.normal(0, noise, 12) * TAU_MAX
        tau = np.clip(tau, lo[act], hi[act])
        d.ctrl[act] = tau
        for _ in range(dec):
            mujoco.mj_step(m, d)
            if on_step:
                on_step(m, d)
        r, terms = reward(d, cmd, tau, tau_prev)
        tau_prev = tau
        for kk, vv in terms.items():
            terms_sum[kk] = terms_sum.get(kk, 0.0) + vv
        v, wz = heading_velocity(d)
        O.append(o); Rw.append(r); V.append([*v, wz]); Cm.append(cmd); T.append(t)
        if a_exp is not None:
            A.append(a_exp)
        if fallen(d):
            fell = True; Rw[-1] += REWARD_W['fall']
            break
    out = dict(obs=np.array(O), labels=np.array(A) if A else None, rewards=np.array(Rw), vel=np.array(V),
               cmd=np.array(Cm), t=np.array(T), fallen=fell, terms=terms_sum, duration=len(T) * CTRL_DT)
    if log:
        out['qpos_end'] = d.qpos.copy()
    return out


def tracking_error(ep, window):
    """Mean heading-frame velocity over the last `window` seconds against the command at the end: (|e_xy| m/s, |e_wz| rad/s).
    A fallen episode returns (nan, nan)."""
    if ep['fallen']:
        return np.nan, np.nan
    n = max(1, int(round(window / CTRL_DT)))
    vm = ep['vel'][-n:].mean(0); c = ep['cmd'][-1]
    return float(np.hypot(*(vm[:2] - c[:2]))), float(abs(vm[2] - c[2]))


# ---- behaviour cloning and DAgger ---------------------------------------------------------------------------------------------

def collect_expert(m, d, rng, n_episodes, dur, noise=0.0):
    """Expert rollouts on random command profiles (optionally with torque noise injected, so the data covers the expert's
    corrections of its own small errors). Returns stacked (obs, labels)."""
    X, Y = [], []
    for _ in range(n_episodes):
        ep = rollout(m, d, None, random_command_profile(rng, dur), dur, expert=Expert(m), rng=rng, noise=noise)
        X.append(ep['obs']); Y.append(ep['labels'])
    return np.vstack(X), np.vstack(Y)


def dagger_round(m, d, net, rng, n_episodes, dur, beta):
    """Run the student (expert with probability beta per tick), label every visited state with the expert. The expert is
    stepped on every tick, so its internal state (swing lift-off points, integrator) follows the visited trajectory."""
    X, Y, falls, ret = [], [], 0, []
    for _ in range(n_episodes):
        ep = rollout(m, d, net, random_command_profile(rng, dur), dur, expert=Expert(m), beta=beta, rng=rng)
        X.append(ep['obs']); Y.append(ep['labels']); falls += ep['fallen']; ret.append(ep['rewards'].sum())
    return np.vstack(X), np.vstack(Y), falls, ret


# ---- black-box reinforcement learning --------------------------------------------------------------------------------------

def centered_ranks(f):
    """Fitness shaping of Salimans et al. (2017): ranks mapped linearly to [-0.5, 0.5]. Invariant to any monotone reward
    transformation, so the step does not depend on the reward's scale."""
    r = np.empty(len(f)); r[np.argsort(f)] = np.arange(len(f))
    return r / (len(f) - 1) - 0.5


def es_step(theta, fitness_fn, rng, n_pairs, sigma):
    """Antithetic evolution-strategy gradient estimate of J(theta) = E_eps[F(theta + sigma eps)]:
        g = 1 / (n sigma) sum_i u_i eps_i over the 2 n samples +-eps_i, u the centred ranks (README, Theory).
    Returns (g, fitness of the 2 n perturbations, perturbations)."""
    eps = rng.normal(size=(n_pairs, len(theta)))
    f = np.array([fitness_fn(theta + s * sigma * e) for e in eps for s in (1, -1)])
    u = centered_ranks(f).reshape(n_pairs, 2)
    g = ((u[:, 0] - u[:, 1])[:, None] * eps).sum(0) / (2 * n_pairs * sigma)
    return g, f, eps


def cem(fitness_fn, mu, sd, rng, iters, pop, elite, sd_min=None, lo=None, hi=None, log=None):
    """Cross-entropy method: sample pop candidates from N(mu, diag sd^2), keep the `elite` best, refit mu and sd to them
    (the maximum-likelihood Gaussian of the elite set). Returns (mu, history of (best, elite mean, mu fitness proxy))."""
    hist = []
    for it in range(iters):
        X = mu + sd * rng.normal(size=(pop, len(mu)))
        if lo is not None:
            X = np.clip(X, lo, hi)
        f = np.array([fitness_fn(x) for x in X])
        e = np.argsort(f)[::-1][:elite]
        mu, sd = X[e].mean(0), X[e].std(0)
        if sd_min is not None:
            sd = np.maximum(sd, sd_min)
        hist.append((f.max(), f[e].mean(), f.mean()))
        if log:
            log(it, f, mu, sd)
    return mu, np.array(hist)


class LinearResidual:
    """delta tau = scale TAU_MAX tanh(K [z_F; 1]): a bounded linear residual on a subset F of the normalised observation
    z = (o - mu) / s of the base policy, with a bias column. `features` names OBS_NAMES groups (default: the body-level
    ones, README: why not the joint states)."""
    BODY = ('v_b', 'w_b', 'g_b', 'cmd', 'e_xy', 'e_yaw')

    def __init__(self, base, scale=0.1, features=BODY):
        self.base, self.scale = base, scale
        self.mask = np.isin(np.array(OBS_NAMES), features)
        self.n_in = int(self.mask.sum()) + 1
        self.K = np.zeros((N_ACT, self.n_in))

    @property
    def n_params(self):
        return self.K.size

    def set(self, theta):
        self.K = np.asarray(theta).reshape(N_ACT, self.n_in)
        return self

    def __call__(self, o):
        z = ((o - self.base.mu_x) / self.base.s_x)[self.mask]
        return TAU_MAX * self.scale * np.tanh(self.K @ np.r_[z, 1.0])


# ---- persistence and diagnostics ----------------------------------------------------------------------------------------------

def save_mlp(net, path):
    np.savez(path, theta=net.theta, sizes=np.array(net.sizes), mu_x=net.mu_x, s_x=net.s_x, mu_y=net.mu_y, s_y=net.s_y)


def load_mlp(path):
    z = np.load(path)
    net = MLP(z['sizes'].tolist(), np.random.default_rng(0))
    net.theta[:] = z['theta']
    net.mu_x, net.s_x, net.mu_y, net.s_y = z['mu_x'], z['s_x'], z['mu_y'], z['s_y']
    return net


def nn_distance(Xq, Xref, scale, chunk=512):
    """Distance from each row of Xq to its nearest row of Xref, after dividing every coordinate by `scale` (the training
    data's standard deviation): how far a visited observation is from anything the policy was trained on."""
    R = Xref / scale; r2 = np.sum(R ** 2, 1)
    out = np.empty(len(Xq))
    for k in range(0, len(Xq), chunk):
        Q = Xq[k:k + chunk] / scale
        D2 = np.sum(Q ** 2, 1)[:, None] - 2 * Q @ R.T + r2[None]
        out[k:k + chunk] = np.sqrt(np.maximum(D2.min(1), 0))
    return out
