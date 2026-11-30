"""Module 16 experiment: checks the numpy MLP, Adam, ES and CEM against references; clones module 09 by behaviour cloning and
DAgger; tunes module 09's gait parameters with CEM and a residual on the student with ES; compares learned and model-based
tracking on the same commands and under randomised foot friction. Writes results.json, figures/, media/ and the policy files.

usage: .venv-modules/bin/python modules/m16_learning/validate.py           full run: 22 min measured (1342 s, `t_total_s`,
                                                                            load averages 10.4 to 17.7 on a shared 32-core
                                                                            machine, `load_average_*`);
                                                                            DISPLAY=:0 for video
       .venv-modules/bin/python modules/m16_learning/validate.py --quick   re-measures the acceptance keys from the saved
                                                                            policies, no training; writes results_quick.json
       .venv-modules/bin/python modules/m16_learning/validate.py --probes  side experiments cited in the README prose;
                                                                            writes results_probes.json; 671 s measured
                                                                            (`t_total_s` there), over the few-minute budget
       .venv-modules/bin/python modules/m16_learning/validate.py --probes-eta   probes 10 and 11 alone (ES at 1x and 4x eta;
                                                                            settle order), merged into results_probes.json;
                                                                            about 290 s measured (the two `t_s` there)
       .venv-modules/bin/python modules/m16_learning/validate.py --plots   redraws the figures from results.json"""
import os
os.environ.setdefault('OMP_NUM_THREADS', '2'); os.environ.setdefault('OPENBLAS_NUM_THREADS', '2')   # shared machine
os.environ.setdefault('DISPLAY', ':0')
import contextlib, fcntl, json, pathlib, sys, time  # noqa: E402
import numpy as np  # noqa: E402
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
import learning as Lr  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import mujoco  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
C = fs.C
# controller colours: model-based violet (C['est2']), learned blue (C['est']), each tuned variant hatched or dashed, module 10 light
CTRL = dict(m09=dict(bar=dict(color=C['est2']), line=dict(color=C['est2'], marker='o', ls='-')),
            m09_cem=dict(bar=dict(color='white', edgecolor=C['est2'], hatch='////', lw=0.8),
                         line=dict(color=C['est2'], marker='s', ls='--', mfc='white')),
            m10=dict(bar=dict(color=C['est2'], alpha=0.4)),
            dagger=dict(bar=dict(color=C['est']), line=dict(color=C['est'], marker='o', ls='-')),
            dagger_es=dict(bar=dict(color='white', edgecolor=C['est'], hatch='////', lw=0.8),
                           line=dict(color=C['est'], marker='s', ls='--', mfc='white')))
FIG, MEDIA = HERE / 'figures', HERE / 'media'

# ---- experiment design, fixed before the run ---------------------------------------------------------------------------------
SEED = 0
EVAL_CMDS = [(0, 0, 0), (0.3, 0, 0), (0.5, 0, 0), (0.8, 0, 0), (-0.3, 0, 0), (0, 0.25, 0), (0, -0.25, 0), (0, 0, 0.8),
             (0, 0, -0.8), (0.4, 0, 0.5)]
EVAL_DUR, EVAL_WIN = 4.0, 2.0              # s per command, last EVAL_WIN s averaged
N_EXPERT, EP_DUR = 16, 6.0                 # expert episodes for behaviour cloning, s each
DAGGER_BETAS, N_DAGGER = [0.5, 0.25, 0.1, 0.0, 0.0, 0.0], 8   # run 1 used [0.5, 0.25, 0.0]: README, failure analysis
N_PROFILES = 10                 # random command profiles (changing commands, as in training), EP_DUR s each, fixed seed
HIDDEN = (128, 128)
MUS = [0.25, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0]   # friction sweep (foot sliding friction; nominal 0.8)
SW_CMDS = [(0.5, 0, 0), (0, 0.25, 0), (0.4, 0, 0.5)]
SW_DUR, SW_WIN = 3.0, 1.5
# CEM on module 09 gait parameters x = [stroke, swing height (m), Raibert gain / sqrt(h/g), wn_xy (rad/s)]
CEM_X0, CEM_SD0 = np.array([0.5, 0.07, 1.0, 6.0]), np.array([0.25, 0.02, 0.3, 2.0])
CEM_LO, CEM_HI = np.array([0.0, 0.03, 0.2, 2.0]), np.array([1.0, 0.12, 2.0, 10.0])
CEM_POP, CEM_ELITE, CEM_ITERS, CEM_DUR = 8, 3, 4, 2.5
CEM_SC = [(0.3, (0.6, 0, 0)), (0.3, (0, 0.25, 0.5)), (0.8, (0.6, 0, 0.6))]
# ES on a residual of the student: fixed training scenarios (common random numbers), held-out test set
ES_TR = [(0.4, (0.5, 0, 0)), (0.35, (0.3, 0.15, 0.3)), (0.5, (0.7, 0, 0)), (0.8, (0, 0.25, -0.5)), (0.45, (0.2, -0.2, 0)),
         (0.6, (0.6, 0, 0.6))]
ES_TR_RUN2 = list(ES_TR)    # the six scenarios of runs 1 and 2; the probes that replay those runs keep them
# run 3: the student falls on commands near the stability edge at low friction (module 09's stance damper moved that edge),
# and the six scenarios above contain no fall, so the residual never saw the region where a fall costs -10 and ends the episode
ES_TR = ES_TR + [(0.3, (0.6, 0, 0.3)), (0.3, (0.6, 0.1, 0))]
ES_TE = [(mu, c) for mu in (0.3, 0.4) for c in ((0.5, 0, 0), (0, 0.25, 0), (0.3, 0, 0.5), (0.7, 0, 0))]
ES_ITERS, ES_PAIRS, ES_SIGMA, ES_LR, ES_DUR = 15, 6, 0.02, 0.02, 2.5
ES_LR_RUN2 = 0.005    # run 2's eta; the probes that replay run 2 (es_eta_x4, es_fresh, es_m09, first attempt) keep it

ACCEPT = {
    # fundamental
    'mlp_grad_vs_fd_rel': ('<', 1e-6), 'adam_vs_lstsq_max': ('<', 1e-8), 'es_grad_cos_quadratic': ('>', 0.95),
    'es_cos_vs_theory_rel_max': ('<', 0.15), 'cem_quadratic_err': ('<', 1e-3), 'rank_shaping_invariance_max': ('<', 1e-12),
    'integrator_vs_expert_max': ('<', 1e-12), 'reward_tick_max': ('<=', 1.5),
    # intermediate
    'bc_val_loss': ('<', 0.1), 'bc_falls': ('>=', 3), 'dagger_falls': ('<=', 0), 'dagger_exy_mean_mps': ('<', 0.05),
    'dagger_exy_max_mps': ('<', 0.1), 'dagger_ewz_max_radps': ('<', 0.1), 'dagger_minus_m09_exy_mean_mps': ('<', 0.02),
    'inference_speedup_over_m09': ('>', 10.0), 'dagger_profile_falls': ('<=', 1),   # added after run 1, before run 2
    'es_train_ratio': ('>', 1.2), 'es_test_ratio': ('>=', 1.0), 'es_nominal_exy_increase_mps': ('<', 0.02),   # RL: ES
    'video_mb_max': ('<', 6.0),
    # advanced (hybrid): CEM on module 09's gait parameters
    'cem_fitness_ratio': ('>', 1.2), 'cem_sweep_falls_minus_m09': ('<', 0), 'cem_nominal_exy_increase_mps': ('<', 0.02),
}

# Record of acceptance changes: key -> (old op, old threshold, new op, new threshold, reason). README, "ES: why 20% was
# unreachable and what replaced it", derives the bound.
ACCEPT_CHANGES = {
    'es_train_ratio': ('>', 1.2, '>', 1.05,
                       'ceiling 625 ticks x 1.5 per tick = 937.5 over the start return 801.9 is 1.169 < 1.2, so 1.2 was '
                       'unreachable by any residual; 1.05 closes 30% of the 16.9% headroom (1 + 0.3 * 0.169 = 1.051). '
                       'Restored to > 1.2 when training moved to eight scenarios: start return 673.2, ceiling 937.5 / 673.2 = 1.39, '
                       'so 1.2 is reachable again, and the run reaches 1.206'),
}


def check(key, val):
    op, thr = ACCEPT[key]
    if val is None or (isinstance(val, float) and np.isnan(val)):
        return False
    return {'<': val < thr, '<=': val <= thr, '>': val > thr, '>=': val >= thr}[op]


@contextlib.contextmanager
def render_lock():
    """Renders on this machine run one at a time (shared X server)."""
    with open('/tmp/go2_render.lock', 'w') as fh:
        fcntl.flock(fh, fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(fh, fcntl.LOCK_UN)


# ---- controllers on the same harness -----------------------------------------------------------------------------------------

def run_spec(m, d, spec, cmd_fn, dur, on_step=None):
    if spec['type'] == 'expert':
        return Lr.rollout(m, d, None, cmd_fn, dur, expert=Lr.Expert(m, spec.get('kind', 'm09'), **spec.get('kw', {})),
                          on_step=on_step)
    return Lr.rollout(m, d, spec['net'], cmd_fn, dur, residual=spec.get('res'), on_step=on_step)


def profile_falls(m, d, spec, n=None):
    """Falls and mean return on N_PROFILES random command profiles (seeded, the same for every controller)."""
    rng = np.random.default_rng(SEED + 99); falls, ret, t_fall = 0, [], []
    for _ in range(n or N_PROFILES):
        ep = run_spec(m, d, spec, Lr.random_command_profile(rng, EP_DUR), EP_DUR)
        falls += ep['fallen']; ret.append(float(ep['rewards'].sum()))
        if ep['fallen']:
            t_fall.append(ep['duration'])
    return dict(falls=int(falls), ret_mean=float(np.mean(ret)), t_fall=t_fall)


def evaluate(m, d, spec, cmds, mu=Lr.FOOT_MU, dur=EVAL_DUR, win=EVAL_WIN):
    """Per command: (fallen, |e_xy| m/s, |e_wz| rad/s, return)."""
    Lr.set_friction(m, mu); out = []
    for c in cmds:
        ep = run_spec(m, d, spec, Lr.rate_limited([(dur, c)]), dur)
        out.append((bool(ep['fallen']), *Lr.tracking_error(ep, win), float(ep['rewards'].sum())))
    Lr.set_friction(m, Lr.FOOT_MU)
    return out


def summarise(rows):
    ex = np.array([r[1] for r in rows], float); ew = np.array([r[2] for r in rows], float)
    ok = ~np.isnan(ex)
    return dict(falls=int(sum(r[0] for r in rows)), exy_mean=float(np.mean(ex[ok])) if ok.any() else np.nan,
                exy_max=float(np.max(ex[ok])) if ok.any() else np.nan, ewz_max=float(np.max(ew[ok])) if ok.any() else np.nan,
                ret_mean=float(np.mean([r[3] for r in rows])), rows=[list(map(lambda v: v if not isinstance(v, float) or
                                                                                  not np.isnan(v) else None, r)) for r in rows])


# ---- fundamental -------------------------------------------------------------------------------------------------------------

def es_cosine(rng, dim, n_pairs, trials, sigma=1e-3):
    """Mean cosine between the antithetic ES estimate (raw differences, no ranks) and the true gradient of a quadratic."""
    Q = np.diag(np.linspace(1, 5, dim)); cs = []
    for _ in range(trials):
        th = rng.normal(size=dim); g = -Q @ th
        eps = rng.normal(size=(n_pairs, dim))
        F = lambda t: -0.5 * t @ Q @ t  # noqa: E731
        ge = np.mean([(F(th + sigma * e) - F(th - sigma * e)) / (2 * sigma) * e for e in eps], 0)
        cs.append(ge @ g / np.linalg.norm(ge) / np.linalg.norm(g))
    return float(np.mean(cs))


def fundamental(res):
    rng = np.random.default_rng(SEED)
    # backprop against central differences
    net = Lr.MLP([6, 9, 7, 3], rng); X = rng.normal(size=(25, 6)); Y = rng.normal(size=(25, 3))
    _, g = net.mse(X, Y); th = net.theta.copy(); fd = np.zeros_like(th); h = 1e-6
    for i in range(len(th)):
        net.theta[:] = th; net.theta[i] += h; fp = net.mse(X, Y)[0]
        net.theta[i] -= 2 * h; fm = net.mse(X, Y)[0]; fd[i] = (fp - fm) / (2 * h)
    net.theta[:] = th
    res['mlp_grad_vs_fd_rel'] = float(np.abs(fd - g).max() / np.abs(g).max())
    # Adam on linear least squares against the normal-equation solution
    A = rng.normal(size=(200, 10)); b = A @ rng.normal(size=10) + 0.1 * rng.normal(size=200)
    x = np.zeros(10); opt = Lr.Adam(x, lr=0.05); traj = []
    for k in range(3000):
        opt.step(A.T @ (A @ x - b) / len(A)); traj.append(x.copy())
        if k == 1500:
            opt.lr = 0.005
    xs = np.linalg.lstsq(A, b, rcond=None)[0]
    res['adam_vs_lstsq_max'] = float(np.abs(x - xs).max())
    res['adam_err_curve'] = [float(np.abs(t - xs).max()) for t in traj[::50]]
    # Adam's first steps: |delta theta_i| = lr regardless of the gradient scale (bias correction)
    x1 = np.zeros(3); o1 = Lr.Adam(x1, lr=0.01); o1.step(np.array([1e-6, 1.0, 1e3]))
    res['adam_first_step'] = x1.tolist()
    # ES: gradient direction on a quadratic, and the cosine against the theory sqrt(n / (n + d - 1))
    res['es_grad_cos_quadratic'] = es_cosine(rng, 20, 2000, 3)
    snr = []
    for dim in (20, 192):
        for n in (2, 6, 16, 64):
            meas = es_cosine(rng, dim, n, 60); theory = np.sqrt(n / (n + dim - 1))
            snr.append(dict(dim=dim, n=n, measured=meas, theory=float(theory)))
    res['es_snr'] = snr
    res['es_cos_vs_theory_rel_max'] = float(max(abs(s['measured'] - s['theory']) / s['theory'] for s in snr if s['n'] >= 6))
    # rank shaping: the ES step is unchanged by a monotone transform of the fitness
    f = rng.normal(size=12)
    res['rank_shaping_invariance_max'] = float(np.abs(Lr.centered_ranks(f) - Lr.centered_ranks(np.exp(3 * f) - 7)).max())
    # CEM on a shifted 4-D quadratic
    target = np.array([0.3, -1.2, 2.0, 0.7])
    mu, hist = Lr.cem(lambda z: -np.sum((z - target) ** 2), np.zeros(4), np.ones(4) * 2, rng, 40, 30, 6)
    res['cem_quadratic_err'] = float(np.abs(mu - target).max())
    # MDP pieces on a module 09 rollout: integrator copy against the expert's own, and the reward terms
    m, d = Lr.make_env()
    ex = Lr.Expert(m); cmdf = Lr.rate_limited([(1.5, (0.5, 0, 0)), (1.5, (0.2, 0.2, 0.6))])
    h_ = Lr.reset(m, d); integ = Lr.CommandIntegrator(d, h_); err = 0.0; R, terms, tau_prev = [], [], np.zeros(12)
    for k in range(int(3.0 / Lr.CTRL_DT)):
        c = cmdf(d.time); o = Lr.observe(d, c, integ, d.time); tau = ex(m, d, c)
        err = max(err, float(np.abs(integ.p_d - ex.c.p_d).max()), abs(integ.yaw_d - ex.c.yaw_d))
        d.ctrl[sim.index(m).act] = np.clip(tau, *m.actuator_ctrlrange.T)
        mujoco.mj_step(m, d); mujoco.mj_step(m, d)
        r, tm = Lr.reward(d, c, d.ctrl.copy(), tau_prev); tau_prev = d.ctrl.copy(); R.append(r); terms.append(tm)
    assert len(o) == Lr.N_OBS
    res['integrator_vs_expert_max'] = err
    res['reward_tick_max'] = float(np.max(R))
    res['reward_expert_mean_terms'] = {k: float(np.mean([t[k] for t in terms])) for k in terms[0]}
    res['reward_expert_weighted_terms'] = {k: Lr.REWARD_W[k] * v for k, v in res['reward_expert_mean_terms'].items()}
    res['reward_expert_tick_mean'] = float(np.mean(R))
    return m, d


# ---- intermediate: behaviour cloning and DAgger ------------------------------------------------------------------------------

def intermediate(res, m, d, store):
    rng = np.random.default_rng(SEED + 1)
    t0 = time.time()
    X, Y = Lr.collect_expert(m, d, rng, N_EXPERT, EP_DUR)
    res['expert_samples'] = len(X); res['t_collect_s'] = time.time() - t0
    store['X_expert'] = X.copy()
    net = Lr.MLP([Lr.N_OBS, *HIDDEN, Lr.N_ACT], rng)
    hist = Lr.fit(net, X, Y, rng, epochs=40)
    res['bc_loss_hist'] = hist.tolist(); res['bc_val_loss'] = float(hist[-1, 1])
    res['label_std_Nm'] = net.s_y.tolist()
    bc = net.copy(); store['bc'] = bc
    Lr.save_mlp(bc, HERE / 'policy_bc.npz')
    s = summarise(evaluate(m, d, dict(type='policy', net=bc), EVAL_CMDS)); res['bc_eval'] = s; res['bc_falls'] = s['falls']
    rounds = [dict(round=0, beta=None, n=len(X), val=float(hist[-1, 1]), falls=s['falls'], exy_mean=s['exy_mean'],
                   loss_hist=hist.tolist())]
    for k, beta in enumerate(DAGGER_BETAS, 1):
        t1 = time.time()
        Xa, Ya, falls, ret = Lr.dagger_round(m, d, net, rng, N_DAGGER, EP_DUR, beta)
        X, Y = np.vstack([X, Xa]), np.vstack([Y, Ya])
        h = Lr.fit(net, X, Y, rng, epochs=25)
        s = summarise(evaluate(m, d, dict(type='policy', net=net), EVAL_CMDS))
        rounds.append(dict(round=k, beta=beta, n=len(X), val=float(h[-1, 1]), falls=s['falls'], exy_mean=s['exy_mean'],
                           train_falls=int(falls), loss_hist=h.tolist(), t_s=time.time() - t1))
        print(f'  DAgger round {k} beta {beta}: {len(X)} samples, val {h[-1, 1]:.4f}, eval falls {s["falls"]}, '
              f'e_xy mean {s["exy_mean"]:.4f}', flush=True)
    res['dagger_rounds'] = rounds
    store['net'] = net; store['X_all'], store['Y_all'] = X, Y
    Lr.save_mlp(net, HERE / 'policy_dagger.npz')
    s = summarise(evaluate(m, d, dict(type='policy', net=net), EVAL_CMDS)); res['dagger_eval'] = s
    res['dagger_falls'], res['dagger_exy_mean_mps'] = s['falls'], s['exy_mean']
    res['dagger_exy_max_mps'], res['dagger_ewz_max_radps'] = s['exy_max'], s['ewz_max']
    # model-based baselines on the same commands
    for name, spec in (('m09', dict(type='expert', kind='m09')), ('m10', dict(type='expert', kind='m10'))):
        res[f'{name}_eval'] = summarise(evaluate(m, d, spec, EVAL_CMDS))
    res['dagger_minus_m09_exy_mean_mps'] = res['dagger_exy_mean_mps'] - res['m09_eval']['exy_mean']
    res['profiles_dagger'] = profile_falls(m, d, dict(type='policy', net=net))
    res['dagger_profile_falls'] = res['profiles_dagger']['falls']
    # inference cost: one student call against one module 09 call, same process
    o = store['X_expert'][100]
    t1 = time.perf_counter()
    for _ in range(2000):
        net(o)
    t_net = (time.perf_counter() - t1) / 2000
    Lr.reset(m, d); E = Lr.Expert(m); tt = []
    for k in range(300):
        t1 = time.perf_counter(); tau = E(m, d, np.array([0.5, 0, 0])); tt.append(time.perf_counter() - t1)
        d.ctrl[sim.index(m).act] = np.clip(tau, *m.actuator_ctrlrange.T); mujoco.mj_step(m, d); mujoco.mj_step(m, d)
    res['t_policy_us'], res['t_m09_us'] = t_net * 1e6, float(np.median(tt)) * 1e6
    res['inference_speedup_over_m09'] = res['t_m09_us'] / res['t_policy_us']
    res['load_average_intermediate'] = os.getloadavg()
    # covariate shift: distance of visited observations from the expert data, plain BC against DAgger, 0.5 m/s
    sub = store['X_expert'][rng.choice(len(store['X_expert']), min(4000, len(store['X_expert'])), replace=False)]
    scale = store['X_expert'].std(0) + 1e-6
    shift = {}
    for name, spec in (('expert', dict(type='expert')), ('bc', dict(type='policy', net=bc)),
                       ('dagger', dict(type='policy', net=net))):
        ep = run_spec(m, d, spec, Lr.rate_limited([(EVAL_DUR, (0.5, 0, 0))]), EVAL_DUR)
        shift[name] = dict(t=ep['t'].tolist(), dist=Lr.nn_distance(ep['obs'], sub, scale).tolist(),
                           z=ep['obs'][:, 9].tolist(), vx=ep['vel'][:, 0].tolist(), fallen=bool(ep['fallen']))
    res['shift'] = shift
    # label fit: student against expert on one DAgger-visited episode, FL knee
    ep = Lr.rollout(m, d, net, Lr.rate_limited([(2.0, (0.5, 0, 0))]), 2.0, expert=Lr.Expert(m))
    res['label_fit'] = dict(t=ep['t'].tolist(), expert=ep['labels'][:, 2].tolist(), student=net(ep['obs'])[:, 2].tolist())
    res['label_fit_rms_Nm'] = float(np.sqrt(np.mean((net(ep['obs']) - ep['labels']) ** 2, 0)).mean())


def exploration(res, m, d, store):
    """Added after the prototype runs, no acceptance row: observation ablations and the stability margin."""
    rng = np.random.default_rng(SEED + 5)
    names = np.array(Lr.OBS_NAMES); X, Y = store['X_all'], store['Y_all']
    abl = {}
    for drop in (('e_xy', 'e_yaw'), ('phase',)):
        keep = ~np.isin(names, drop)
        net = Lr.MLP([int(keep.sum()), *HIDDEN, Lr.N_ACT], rng); h = Lr.fit(net, X[:, keep], Y, rng, epochs=25)

        class Sub:
            def __call__(self, o, net=net, keep=keep):
                return net(o[keep])
        s = summarise(evaluate(m, d, dict(type='policy', net=Sub()), EVAL_CMDS))
        abl['-'.join(drop)] = dict(val=float(h[-1, 1]), falls=s['falls'], exy_mean=s['exy_mean'])
    res['ablation_obs'] = abl
    # stability margin: random linear residuals on all 42 inputs added to the student and to the expert
    net = store['net']; resid = Lr.LinearResidual(net, 0.1, features=tuple(set(Lr.OBS_NAMES)))
    scen = [(0.8, (0.5, 0, 0)), (0.8, (0, 0, 0.8)), (0.5, (0.3, 0.2, 0))]
    margin = []
    for who, sigmas, draws in (('student', (0.005, 0.01, 0.02, 0.05), 4), ('expert', (0.05, 0.1), 2)):
        for sg in sigmas:
            falls = 0; n = 0
            for _ in range(draws):
                resid.set(sg * rng.normal(size=resid.n_params))
                for mu, c in scen:
                    Lr.set_friction(m, mu)
                    if who == 'student':
                        ep = Lr.rollout(m, d, net, Lr.rate_limited([(3.0, c)]), 3.0, residual=resid)
                    else:
                        E = Lr.Expert(m); lab = {}

                        def ex(m_, d_, cmd, E=E, lab=lab):
                            lab['a'] = E(m_, d_, cmd); return lab['a']
                        ep = Lr.rollout(m, d, lambda o, lab=lab: lab['a'], Lr.rate_limited([(3.0, c)]), 3.0, expert=ex,
                                        residual=resid)
                    falls += ep['fallen']; n += 1
            Lr.set_friction(m, Lr.FOOT_MU)
            rms = 0.1 * sg * np.sqrt(resid.n_in) * Lr.TAU_MAX.mean()
            margin.append(dict(who=who, sigma=sg, falls=int(falls), n=n, resid_scale_Nm=float(rms)))
    res['margin'] = margin


# ---- RL stage: CEM on gait parameters (advanced level), ES on a residual (intermediate level), friction sweep ----------------

K_DEFAULT = [None]           # module 09's default Raibert gain sqrt(h_com / g), read from the controller in main()


def gait_kw(x):
    """Module 09 keyword arguments from the CEM vector [stroke, h_sw, k / sqrt(h/g), wn_xy]."""
    return dict(stroke=float(x[0]), h_sw=float(x[1]), k_raibert=float(x[2]) * K_DEFAULT[0],
                wn=(float(x[3]), float(x[3]), 12.0))


def advanced(res, m, d, store):
    rng = np.random.default_rng(SEED + 2)
    net = store['net']
    # CEM over module 09 gait parameters
    t0 = time.time()

    def F_cem(x):
        tot = 0.0
        for mu, c in CEM_SC:
            Lr.set_friction(m, mu)
            ep = Lr.rollout(m, d, None, Lr.rate_limited([(CEM_DUR, c)]), CEM_DUR, expert=Lr.Expert(m, **gait_kw(x)))
            tot += ep['rewards'].sum()
        Lr.set_friction(m, Lr.FOOT_MU)
        return tot / len(CEM_SC)
    f0 = F_cem(CEM_X0); log = []

    def cem_log(it, f, mu, sd):
        log.append(dict(it=it, f=f.tolist(), mu=mu.tolist(), sd=sd.tolist()))
        print(f'  CEM iter {it}: best {f.max():.1f}, mean {f.mean():.1f}, mu {np.round(mu, 3)}', flush=True)
    mu, hist = Lr.cem(F_cem, CEM_X0.copy(), CEM_SD0.copy(), rng, CEM_ITERS, CEM_POP, CEM_ELITE,
                      sd_min=0.02 * (CEM_HI - CEM_LO), lo=CEM_LO, hi=CEM_HI, log=cem_log)
    f_mu = F_cem(mu)
    res['cem'] = dict(x0=CEM_X0.tolist(), f0=f0, mu=mu.tolist(), f_mu=f_mu, hist=hist.tolist(), log=log,
                      t_s=time.time() - t0, evals=CEM_POP * CEM_ITERS + 2)
    res['cem_fitness_ratio'] = f_mu / f0
    store['cem_x'] = mu
    # ES over a residual on the student
    t0 = time.time()
    resid = Lr.LinearResidual(net, 0.1)

    def F_es(theta, scen, dur):
        resid.set(theta); R, falls = [], 0
        for mu_, c in scen:
            Lr.set_friction(m, mu_)
            ep = Lr.rollout(m, d, net, Lr.rate_limited([(dur, c)]), dur, residual=resid)
            R.append(ep['rewards'].sum()); falls += ep['fallen']
        Lr.set_friction(m, Lr.FOOT_MU)
        return float(np.mean(R)), int(falls)
    theta = np.zeros(resid.n_params); opt = Lr.Adam(theta, lr=ES_LR)
    tr0, te0 = F_es(theta, ES_TR, ES_DUR), F_es(theta, ES_TE, EVAL_DUR)
    curve = [dict(it=-1, train=tr0[0], train_falls=tr0[1])]
    for it in range(ES_ITERS):
        g, f, _ = Lr.es_step(theta, lambda th: F_es(th, ES_TR, ES_DUR)[0], rng, ES_PAIRS, ES_SIGMA)
        opt.step(-g)
        tr = F_es(theta, ES_TR, ES_DUR)
        curve.append(dict(it=it, train=tr[0], train_falls=tr[1], pert_mean=float(f.mean()), pert_max=float(f.max()),
                          theta_norm=float(np.linalg.norm(theta))))
        print(f'  ES iter {it}: train {tr[0]:.1f} ({tr[1]} falls), |theta| {np.linalg.norm(theta):.3f}', flush=True)
    te1 = F_es(theta, ES_TE, EVAL_DUR)
    res['es'] = dict(n_params=resid.n_params, curve=curve, train0=tr0, train1=curve[-1]['train'], test0=te0, test1=te1,
                     t_s=time.time() - t0, rollouts=ES_ITERS * (2 * ES_PAIRS + 1) * len(ES_TR))
    res['es_train_ratio'] = curve[-1]['train'] / tr0[0]
    res['es_test_ratio'] = te1[0] / te0[0]
    np.save(HERE / 'es_residual.npy', theta)
    resid_final = Lr.LinearResidual(net, 0.1).set(theta.copy()); store['resid'] = resid_final
    # learned against model-based on the same commands (nominal friction)
    res['cem_eval'] = summarise(evaluate(m, d, dict(type='expert', kw=gait_kw(mu)), EVAL_CMDS))
    res['es_eval'] = summarise(evaluate(m, d, dict(type='policy', net=net, res=resid_final), EVAL_CMDS))
    res['cem_nominal_exy_increase_mps'] = res['cem_eval']['exy_mean'] - res['m09_eval']['exy_mean']
    res['es_nominal_exy_increase_mps'] = res['es_eval']['exy_mean'] - res['dagger_eval']['exy_mean']
    for name, spec in (('m09', dict(type='expert')), ('m09_cem', dict(type='expert', kw=gait_kw(mu))),
                       ('dagger_es', dict(type='policy', net=net, res=resid_final))):
        res[f'profiles_{name}'] = profile_falls(m, d, spec)
    # friction sweep
    specs = dict(m09=dict(type='expert'), m09_cem=dict(type='expert', kw=gait_kw(mu)),
                 dagger=dict(type='policy', net=net), dagger_es=dict(type='policy', net=net, res=resid_final))
    sweep = {}
    for name, spec in specs.items():
        sweep[name] = {str(f): summarise(evaluate(m, d, spec, SW_CMDS, mu=f, dur=SW_DUR, win=SW_WIN)) for f in MUS}
        print(f'  sweep {name}: falls per mu {[sweep[name][str(f)]["falls"] for f in MUS]}', flush=True)
    res['sweep'] = sweep
    tot = {k: sum(v[str(f)]['falls'] for f in MUS) for k, v in sweep.items()}
    res['sweep_falls'] = tot
    res['cem_sweep_falls_minus_m09'] = tot['m09_cem'] - tot['m09']
    res['load_average_advanced'] = os.getloadavg()


# ---- media ---------------------------------------------------------------------------------------------------------------------

def media(res, m, d, store):
    MEDIA.mkdir(exist_ok=True); written = []
    seq = [(2.0, (0, 0, 0)), (3.0, (0.5, 0, 0)), (3.0, (0.3, 0, 0.8)), (3.0, (0, 0.25, 0)), (3.0, (0.7, 0, 0))]
    dur = sum(s for s, _ in seq)
    with render_lock():
        m.mat_reflectance[:] = 0.0
        rec = sim.Recorder(m, MEDIA / 'dagger_walk.mp4', width=960, height=540, distance=1.6, azimuth=150, elevation=-15,
                           contacts=True)
        if not rec.ok:
            res['video'] = 'renderer unavailable'; return
        stills = {}

        def on_step(m_, d_):
            rec(m_, d_)
            if 'a' not in stills and d_.time >= 4.0:
                stills['a'] = rec.still(d_, MEDIA / 'dagger_walk.png')
        ep = Lr.rollout(m, d, store['net'], Lr.rate_limited(seq), dur, on_step=on_step)
        rec.close(); written.append(MEDIA / 'dagger_walk.mp4')
        if 'a' not in stills:
            rec.still(d, MEDIA / 'dagger_walk.png')
        res['video_walk'] = dict(fallen=bool(ep['fallen']), duration=ep['duration'])
        rec2 = sim.Recorder(m, MEDIA / 'bc_fall.mp4', width=960, height=540, distance=1.6, azimuth=150, elevation=-15,
                            contacts=True)
        ep = Lr.rollout(m, d, store['bc'], Lr.rate_limited([(4.0, (0.5, 0, 0))]), 4.0, on_step=rec2)
        t_fall = d.time
        sim.run(m, d, None, 1.0, on_step=rec2)                         # zero torque after the fall, to show where it ends
        rec2.close(); rec2.still(d, MEDIA / 'bc_fall.png'); written.append(MEDIA / 'bc_fall.mp4')
        res['video_bc'] = dict(fallen=bool(ep['fallen']), t_fall=t_fall)
        rec.__exit__(); rec2.__exit__()
    m.mat_reflectance[:] = sim.load()[0].mat_reflectance
    res['videos'] = {p.name: p.stat().st_size / 1e6 for p in written}
    res['video_mb_max'] = max(res['videos'].values())


# ---- figures -----------------------------------------------------------------------------------------------------------------

def fig_pipeline():
    fig, ax = fs.diagram(7.6, 4.8, xlim=(0, 1.9), ylim=(-0.13, 1.12))
    fs.box(ax, (0.02, 0.62), 0.36, 0.22, 'MuJoCo Go2\n(2 ms step)', color=C['gt'])
    fs.box(ax, (0.55, 0.62), 0.36, 0.22, 'observation $o_t$\n42 numbers', color=C['ink'])
    fs.box(ax, (1.08, 0.62), 0.36, 0.22, 'MLP policy\n42-128-128-12', color=C['est'])
    fs.box(ax, (1.52, 0.62), 0.34, 0.22, 'torques $\\tau_t$\n250 Hz', color=C['ink'])
    fs.arrow(ax, (0.38, 0.73), (0.55, 0.73)); fs.arrow(ax, (0.91, 0.73), (1.08, 0.73)); fs.arrow(ax, (1.44, 0.73), (1.52, 0.73))
    ax.annotate('', xy=(0.2, 0.84), xytext=(1.69, 0.84), arrowprops=dict(arrowstyle='-|>', color=C['muted'],
                connectionstyle='arc3,rad=0.2', lw=1.0))
    ax.text(0.95, 1.08, 'closed loop: the policy chooses the states it will see next', ha='center', color=C['muted'],
            fontsize=8.5)
    fs.box(ax, (0.55, 0.26), 0.36, 0.2, 'module 09 expert\n(default gait)\nlabels $a^*_t$', color=C['est2'])
    fs.box(ax, (1.08, 0.26), 0.36, 0.2, 'dataset $D$\nfit with Adam', color=C['est'])
    fs.arrow(ax, (0.73, 0.62), (0.73, 0.46)); ax.text(0.71, 0.54, 'visited states', ha='right', va='center', fontsize=8.5)
    fs.arrow(ax, (0.91, 0.36), (1.08, 0.36))
    fs.arrow(ax, (1.26, 0.46), (1.26, 0.62)); ax.text(1.28, 0.54, 'new weights', ha='left', va='center', fontsize=8.5)
    # CEM tunes a separate copy of module 09 that drives the robot itself; the DAgger labels come from the default gait
    fs.box(ax, (0.02, 0.26), 0.36, 0.2, 'module 09 with\nthe CEM gait\n(not a labeller)', color=C['est2'])
    fs.box(ax, (0.02, 0.02), 0.78, 0.13, 'RL, CEM: 4 gait parameters of module 09', color=C['est2'])
    fs.box(ax, (1.0, 0.02), 0.86, 0.13, 'RL, ES: bounded residual $\\delta\\tau$ on the student', color=C['est'])
    fs.arrow(ax, (0.2, 0.15), (0.2, 0.26)); fs.arrow(ax, (1.69, 0.15), (1.69, 0.62))
    ax.text(1.71, 0.4, 'adds $\\delta\\tau$', ha='left', va='center', fontsize=8.5)
    ax.text(0.95, -0.07, 'BC: the expert acts and labels.   DAgger: the student acts, the expert only labels.',
            ha='center', va='center', color=C['ink'], fontsize=8.5)
    fs.save(fig, FIG / 'pipeline')


def plots(res):
    # BC / DAgger learning curves
    fig, axs = plt.subplots(1, 2, figsize=(8.0, 3.2))
    k0 = 0
    for r in res['dagger_rounds']:
        h = np.array(r['loss_hist']); ep = np.arange(k0, k0 + len(h))
        axs[0].plot(ep, h[:, 0], color=C['est'], lw=1.0, label='train' if r['round'] == 0 else None)
        axs[0].plot(ep, h[:, 1], color=C['est2'], lw=1.0, label='validation' if r['round'] == 0 else None)
        axs[0].axvline(k0, color=C['grid'], lw=0.8); axs[0].text(k0 + 1, 0.27, f"r{r['round']}", color=C['muted'], fontsize=8)
        k0 += len(h)
    axs[0].set(xlabel='epoch (all rounds)', ylabel='loss (normalised torque MSE / 2)', yscale='log',
               title='Offline loss barely moves after round 0'); axs[0].legend()
    rr = res['dagger_rounds']
    x = [r['round'] for r in rr]
    xa = np.array(x, float)
    axs[1].bar(xa - 0.18, [r['falls'] for r in rr], 0.36, color=C['est'], label=f'fixed commands (of {len(EVAL_CMDS)})')
    axs[1].bar(xa[1:] + 0.18, [r['train_falls'] for r in rr[1:]], 0.36, color=C['est2'],
               label=f'own training episodes (of {N_DAGGER})')
    axs[1].set(xlabel='DAgger round (0 = plain BC)', ylabel='falls', title='Closed-loop falls per round', xticks=x)
    axs[1].set_xticklabels(['BC'] + [f"{r['round']}\nβ={r['beta']}" for r in rr[1:]], fontsize=7.5)
    axs[1].legend(fontsize=7.5)
    fs.save(fig, FIG / 'dagger_curves')
    # covariate shift
    fig, axs = plt.subplots(2, 1, figsize=(7.0, 4.4), sharex=True)
    for name, col, ls, lw in (('bc', C['bad'], '-', 1.0), ('dagger', C['est'], '-', 1.0), ('expert', C['est2'], '--', 1.2)):
        s = res['shift'][name]
        axs[0].plot(s['t'], s['dist'], color=col, lw=lw, ls=ls, label=name + (' (fell)' if s['fallen'] else ''))
        axs[1].plot(s['t'], s['z'], color=col, lw=lw, ls=ls)
    axs[0].set_yscale('symlog', linthresh=2)
    axs[0].set(ylabel='nearest expert sample\n(normalised distance)', title='Covariate shift at 0.5 m/s, nominal friction')
    axs[0].legend(ncol=3); axs[1].set(xlabel='time (s)', ylabel='base height (m)')
    fs.save(fig, FIG / 'covariate_shift')
    # tracking comparison
    # colours (README, Validation): model-based violet, learned blue; the tuned variant of each is hatched, module 10 light
    names = [('m09', 'module 09 (expert)', CTRL['m09']), ('m10', 'module 10 MPC', CTRL['m10']),
             ('cem_eval', 'module 09 + CEM gait', CTRL['m09_cem']), ('dagger_eval', 'DAgger MLP', CTRL['dagger']),
             ('es_eval', 'MLP + ES residual', CTRL['dagger_es'])]
    fig, axs = plt.subplots(1, 2, figsize=(8.6, 3.4))
    w = 0.16
    for k, (key, lab, col) in enumerate(names):
        s = res[key] if key.endswith('_eval') else res[key + '_eval']
        exy = [r[1] if r[1] is not None else np.nan for r in s['rows']]
        ewz = [r[2] if r[2] is not None else np.nan for r in s['rows']]
        xs = np.arange(len(EVAL_CMDS)) + (k - 2) * w
        axs[0].bar(xs, exy, w, label=lab, **col['bar']); axs[1].bar(xs, ewz, w, **col['bar'])
        for i, r in enumerate(s['rows']):
            if r[0]:
                axs[0].plot(xs[i], 0.002, 'x', color=C['bad'])
    lab = [f'{c[0]:g},{c[1]:g},{c[2]:g}' for c in EVAL_CMDS]
    for a in axs:
        a.set_xticks(range(len(EVAL_CMDS))); a.set_xticklabels(lab, rotation=60, fontsize=7.5)
        a.set_xlabel('command (vx m/s, vy m/s, wz rad/s)')
    axs[0].set(ylabel='|mean v_xy − command| (m/s)', title='Speed error, last 2 s of 4 s')
    axs[1].set(ylabel='|mean ω_z − command| (rad/s)', title='Yaw-rate error')
    axs[0].legend(fontsize=7.5)
    fs.save(fig, FIG / 'tracking')
    # friction sweep
    fig, axs = plt.subplots(1, 2, figsize=(8.0, 3.3))
    for key, lab in (('m09', 'module 09'), ('m09_cem', 'module 09 + CEM gait'), ('dagger', 'DAgger MLP'),
                     ('dagger_es', 'MLP + ES residual')):
        sw = res['sweep'][key]
        axs[0].plot(MUS, [len(SW_CMDS) - sw[str(f)]['falls'] for f in MUS], label=lab, **CTRL[key]['line'])
        axs[1].plot(MUS, [sw[str(f)]['ret_mean'] for f in MUS], **CTRL[key]['line'])
    axs[0].axvline(Lr.FOOT_MU, color=C['muted'], lw=0.8, ls='--'); axs[1].axvline(Lr.FOOT_MU, color=C['muted'], lw=0.8, ls='--')
    axs[0].set(xlabel='foot friction μ', ylabel=f'commands survived (of {len(SW_CMDS)})', title='Survival against friction',
               yticks=range(len(SW_CMDS) + 1))
    axs[1].set(xlabel='foot friction μ', ylabel=f'return over {SW_DUR:g} s', title='Return against friction (dashed: training μ)')
    axs[0].legend(fontsize=7.5)
    fs.save(fig, FIG / 'friction_sweep')
    # RL learning curves
    fig, axs = plt.subplots(1, 3, figsize=(9.6, 3.2))
    c = res['cem']; it = np.arange(len(c['hist']))
    for j, lg in enumerate(c['log']):
        axs[0].plot([j] * len(lg['f']), lg['f'], '.', color=C['muted'], ms=3)
    axs[0].plot(it, np.array(c['hist'])[:, 0], 'o-', color=C['est2'], label='best')
    axs[0].plot(it, np.array(c['hist'])[:, 1], 's--', color=C['est2'], mfc='white', label='elite mean')
    axs[0].axhline(c['f0'], color=C['ink'], ls=':', lw=0.9, label='default gait')
    axs[0].set(xlabel='CEM iteration', ylabel='mean return (3 scenarios)', title='CEM on 4 gait parameters', xticks=it)
    axs[0].legend(fontsize=7.5)
    mus = np.array([c['x0']] + [lg['mu'] for lg in c['log']])
    for j, (nm, mk, ls) in enumerate(zip(['stroke', 'h_sw / 0.1 m', 'k / √(h/g)', 'ωn_xy / 10'], 'os^D', ['-', '--', '-.', ':'])):
        sc = [1, 10, 1, 0.1][j]           # one controller (module 09 + CEM), so one colour; parameters by marker and line
        axs[1].plot(np.arange(len(mus)) - 1, mus[:, j] * sc, marker=mk, ls=ls, color=C['est2'], label=nm)
    axs[1].set(xlabel='CEM iteration (−1 = start)', ylabel='parameter (scaled)', title='Where CEM moved the gait'); axs[1].legend(fontsize=7.5)
    e = res['es']['curve']
    axs[2].plot([p['it'] for p in e], [p['train'] for p in e], 'o-', color=C['est'], label='training scenarios')
    axs[2].plot([p['it'] for p in e[1:]], [p['pert_max'] for p in e[1:]], '.', color=C['muted'], label='best perturbation')
    axs[2].text(0.02, 0.97, f"held-out (μ 0.3, 0.4; 8 runs):\n{res['es']['test0'][0]:.0f} before, {res['es']['test1'][0]:.0f} after",
                transform=axs[2].transAxes, va='top', fontsize=7.5, color=C['ink'])
    axs[2].set(xlabel='ES iteration', ylabel='mean return', title=f"ES on a {res['es']['n_params']}-parameter residual")
    axs[2].legend(fontsize=7)
    fs.save(fig, FIG / 'rl_curves')
    # fundamentals: ES cosine against theory, reward kernel, Adam
    fig, axs = plt.subplots(1, 3, figsize=(9.6, 3.0))
    for dim, col in ((20, C['est']), (192, C['est2'])):
        s = [x for x in res['es_snr'] if x['dim'] == dim]
        axs[0].plot([x['n'] for x in s], [x['measured'] for x in s], 'o', color=col, label=f'measured, d = {dim}')
        nn = np.geomspace(2, 64, 50); axs[0].plot(nn, np.sqrt(nn / (nn + dim - 1)), '-', color=col, lw=0.9)
    axs[0].set(xscale='log', xlabel='antithetic pairs n', ylabel='cos(ĝ, ∇F)', title='ES direction quality (lines: theory)')
    axs[0].legend(fontsize=7.5)
    e_ = np.linspace(-0.8, 0.8, 200)
    axs[1].plot(e_, np.exp(-e_ ** 2 / Lr.SIGMA_V ** 2), color=C['est'], label='exp(−e²/σ²), σ = 0.25 m/s')
    axs[1].plot(e_, 1 - e_ ** 2 / Lr.SIGMA_V ** 2, color=C['muted'], ls='--', label='1 − e²/σ² (quadratic)')
    axs[1].set(ylim=(-1.5, 1.1), xlabel='speed error e (m/s)', ylabel='tracking reward', title='Bounded kernel against quadratic')
    axs[1].legend(fontsize=7)
    axs[2].semilogy(np.arange(len(res['adam_err_curve'])) * 50, res['adam_err_curve'], color=C['est'])
    axs[2].set(xlabel='Adam step', ylabel='max |x − x_lstsq|', title='Adam against least squares')
    fs.save(fig, FIG / 'fundamentals')
    # label fit
    fig, ax = plt.subplots(figsize=(7.0, 2.8))
    lf = res['label_fit']
    ax.plot(lf['t'], lf['expert'], color=C['est2'], lw=3.0, label='module 09 label')
    ax.plot(lf['t'], lf['student'], color=C['est'], lw=1.0, label='student')
    ax.set(xlabel='time (s)', ylabel='FL knee torque (N m)', title='Student against expert on a student-driven episode')
    ax.legend()
    fs.save(fig, FIG / 'label_fit')


# ---- probes: the side experiments the README cites (python validate.py --probes, writes results_probes.json) -------------------

def expert_with_residual(m, resid, **kw):
    """Module 09 plus a residual: rollout() adds the residual only to a policy, so the policy returns the expert's action."""
    E = Lr.Expert(m, **kw); lab = {}

    def ex(m_, d_, cmd):
        lab['a'] = E(m_, d_, cmd); return lab['a']
    return ex, (lambda o: lab['a'])


def friction_ratio(m, d, stroke, v, mu=0.8, dur=3.0, win=2.0, fz_min=20.0):
    """|f_t| / f_z on stance feet above fz_min, once per control tick over the last `win` s: commanded by module 09's QP
    (controller.f) and measured (MuJoCo contact force). Returns p95 of both and the fraction of measured foot-ticks > 0.3."""
    Lr.set_friction(m, mu); E = Lr.Expert(m, stroke=stroke); com, mea, n = [], [], [0]

    def on_step(m_, d_):
        n[0] += 1
        if n[0] % 2 or d_.time < dur - win:
            return
        for F, out in ((E.c.f, com), (sim.foot_forces(m_, d_), mea)):
            for f in F:
                if abs(f[2]) > fz_min:
                    out.append(np.hypot(f[0], f[1]) / abs(f[2]))
    ep = Lr.rollout(m, d, None, Lr.rate_limited([(dur, (v, 0, 0))]), dur, expert=E, on_step=on_step)
    Lr.set_friction(m, Lr.FOOT_MU)
    return dict(stroke=stroke, v=v, fallen=bool(ep['fallen']), cmd_p95=float(np.percentile(com, 95)),
                meas_p95=float(np.percentile(mea, 95)), meas_above_0p3=float(np.mean(np.array(mea) > 0.3)), n=len(mea))


def scenario_draw(rng, n):
    """n constant-command scenarios with friction uniform in [0.35, 0.8] and a command uniform in the command box."""
    return [(float(rng.uniform(0.35, 0.8)), tuple(rng.uniform(Lr.CMD_LO, Lr.CMD_HI))) for _ in range(n)]


def es_run(m, d, net, resid, sigma, lr, iters, pairs, rng, fresh=False, expert_kw=None, train=ES_TR_RUN2, dur=ES_DUR):
    """ES as in advanced(), optionally on new random scenarios every iteration (fresh=True), or with module 09 as the
    base controller (expert_kw not None). Logs the return on the fixed `train` set after every step."""
    def F(theta, scen, dur=dur):
        resid.set(theta); R, falls = [], 0
        for mu_, c in scen:
            Lr.set_friction(m, mu_)
            if expert_kw is None:
                ep = Lr.rollout(m, d, net, Lr.rate_limited([(dur, c)]), dur, residual=resid)
            else:
                ex, pol = expert_with_residual(m, resid, **expert_kw)
                ep = Lr.rollout(m, d, pol, Lr.rate_limited([(dur, c)]), dur, expert=ex, residual=resid)
            R.append(ep['rewards'].sum()); falls += ep['fallen']
        Lr.set_friction(m, Lr.FOOT_MU)
        return float(np.mean(R)), int(falls)
    theta = np.zeros(resid.n_params); opt = Lr.Adam(theta, lr=lr)
    tr = F(theta, train); curve = [dict(it=-1, train=tr[0], train_falls=tr[1])]
    for it in range(iters):
        scen = scenario_draw(rng, len(train)) if fresh else train
        g, f, _ = Lr.es_step(theta, lambda th: F(th, scen)[0], rng, pairs, sigma)
        opt.step(-g)
        tr = F(theta, train)
        curve.append(dict(it=it, train=tr[0], train_falls=tr[1], draw_mean=float(f.mean()),
                          theta_norm=float(np.linalg.norm(theta))))
        print(f'    ES it {it}: fixed-set return {tr[0]:.1f} ({tr[1]} falls), |theta| {np.linalg.norm(theta):.3f}', flush=True)
    return theta, curve, F


def margin_sweep(m, d, net, resid, who, sigmas, draws, rng, scen=((0.8, (0.5, 0, 0)), (0.8, (0, 0, 0.8)), (0.5, (0.3, 0.2, 0)))):
    """Falls under random residuals K ~ N(0, sigma^2) on the student or on module 09, 3 s per scenario (exploration())."""
    out = []
    for sg in sigmas:
        falls = n = 0
        for _ in range(draws):
            resid.set(sg * rng.normal(size=resid.n_params))
            for mu, c in scen:
                Lr.set_friction(m, mu)
                if who == 'student':
                    ep = Lr.rollout(m, d, net, Lr.rate_limited([(3.0, c)]), 3.0, residual=resid)
                else:
                    ex, pol = expert_with_residual(m, resid)
                    ep = Lr.rollout(m, d, pol, Lr.rate_limited([(3.0, c)]), 3.0, expert=ex, residual=resid)
                falls += ep['fallen']; n += 1
        Lr.set_friction(m, Lr.FOOT_MU)
        out.append(dict(who=who, n_params=resid.n_params, sigma=sg, step_norm=float(sg * np.sqrt(resid.n_params)),
                        falls=int(falls), n=n))
        print(f'    margin {who} d={resid.n_params} sigma {sg}: {falls} of {n} falls', flush=True)
    return out


def settle_order(m, d, net):
    """Pitfall check for Lr.settled_state: before its fix, the cached start state was settled at whatever foot friction the
    first reset met. Rebuild that old start for mu = ES_TR_RUN2[0][0] = 0.4 (what a fresh process running ES met first) and
    measure the start-state difference and the zero-residual ES training return from each start."""
    rz = Lr.LinearResidual(net, 0.1)

    def F0():
        R = []
        for mu_, c in ES_TR_RUN2:
            Lr.set_friction(m, mu_)
            R.append(Lr.rollout(m, d, net, Lr.rate_limited([(ES_DUR, c)]), ES_DUR, residual=rz)['rewards'].sum())
        Lr.set_friction(m, Lr.FOOT_MU)
        return float(np.mean(R))
    nominal = Lr.settled_state(m); f_nom = F0()
    Lr.set_friction(m, ES_TR[0][0]); d2 = mujoco.MjData(m); sim.place_on_ground(m, d2)
    c2 = Lr.L9.Locomotion(m, Lr.L9.gaits()['stand']); sim.run(m, d2, c2, 0.5, Lr.CTRL_DT); Lr.set_friction(m, Lr.FOOT_MU)
    Lr._SETTLED[id(m)] = (d2.qpos.copy(), d2.qvel.copy(), c2.height)
    try:
        f_old = F0()
    finally:
        Lr._SETTLED[id(m)] = nominal
    return dict(mu_first=ES_TR[0][0], qpos_max_abs_diff=float(np.abs(d2.qpos - nominal[0]).max()),
                zero_resid_train_nominal=f_nom, zero_resid_train_old_order=f_old)


def es_eta_x4(m, d, net):
    """One-factor probe: the module's ES (advanced()) run twice in this process, at the module's eta and at 4 times it;
    sigma, the 192 parameters, the six fixed scenarios, 6 pairs and 15 iterations are unchanged. Both runs start from the
    same replayed rng (advanced() let CEM draw CEM_ITERS blocks of CEM_POP x 4 normals first), so they draw the same
    perturbations and differ only in eta. The x1 run is also a replay of run 2's ES (results.json['es'])."""
    def replayed():
        rng = np.random.default_rng(SEED + 2)
        for _ in range(CEM_ITERS):
            rng.normal(size=(CEM_POP, len(CEM_X0)))
        return rng
    out = dict(sigma=ES_SIGMA, run2_curve=[c['train'] for c in json.loads((HERE / 'results.json').read_text())['es']['curve']])
    for k in (1, 4):
        t0, la0 = time.time(), os.getloadavg()
        th, curve, F = es_run(m, d, net, Lr.LinearResidual(net, 0.1), ES_SIGMA, k * ES_LR_RUN2, ES_ITERS, ES_PAIRS, replayed())
        out[f'eta_x{k}'] = dict(eta=k * ES_LR_RUN2, n_params=len(th), curve=curve, test0=F(np.zeros_like(th), ES_TE, EVAL_DUR),
                                test1=F(th, ES_TE, EVAL_DUR), train_ratio=curve[-1]['train'] / curve[0]['train'],
                                t_s=time.time() - t0, load_average_start=la0, load_average_end=os.getloadavg())
    return out


def es_six_scenarios(m, d, net):
    """Run 3's first ES, kept as a probe: advanced()'s CEM draws (they advance the random stream) and ES loop, but on the six
    training scenarios of runs 1 and 2. Then the held-out scenarios one by one for: no residual, this residual (six) and the
    saved residual of the module (ES_TR, eight scenarios)."""
    rng = np.random.default_rng(SEED + 2)

    def F_cem(x):
        tot = 0.0
        for mu_, c in CEM_SC:
            Lr.set_friction(m, mu_)
            tot += Lr.rollout(m, d, None, Lr.rate_limited([(CEM_DUR, c)]), CEM_DUR, expert=Lr.Expert(m, **gait_kw(x)))['rewards'].sum()
        Lr.set_friction(m, Lr.FOOT_MU)
        return tot / len(CEM_SC)
    Lr.cem(F_cem, CEM_X0.copy(), CEM_SD0.copy(), rng, CEM_ITERS, CEM_POP, CEM_ELITE, sd_min=0.02 * (CEM_HI - CEM_LO), lo=CEM_LO, hi=CEM_HI)
    resid = Lr.LinearResidual(net, 0.1)

    def rows(theta, scen, dur):
        out = []
        for mu_, c in scen:
            Lr.set_friction(m, mu_)
            ep = Lr.rollout(m, d, net, Lr.rate_limited([(dur, c)]), dur, residual=resid.set(theta))
            out.append(dict(mu=mu_, cmd=c, ret=float(ep['rewards'].sum()), fell=bool(ep['fallen']), ticks=len(ep['rewards'])))
        Lr.set_friction(m, Lr.FOOT_MU)
        return out
    F = lambda th, scen, dur: float(np.mean([r['ret'] for r in rows(th, scen, dur)]))   # noqa: E731
    theta = np.zeros(resid.n_params); opt = Lr.Adam(theta, lr=ES_LR); tr0 = F(theta, ES_TR_RUN2, ES_DUR); curve = [tr0]
    for it in range(ES_ITERS):
        g, _, _ = Lr.es_step(theta, lambda th: F(th, ES_TR_RUN2, ES_DUR), rng, ES_PAIRS, ES_SIGMA)
        opt.step(-g); curve.append(F(theta, ES_TR_RUN2, ES_DUR))
    z, t8 = np.zeros_like(theta), np.load(HERE / 'es_residual.npy')
    return dict(train_curve=curve, train_ratio=curve[-1] / curve[0],
                held_out={k: rows(th, ES_TE, EVAL_DUR) for k, th in (('no_residual', z), ('six_scenarios', theta), ('eight_scenarios', t8))},
                train_rows={k: rows(th, ES_TR, ES_DUR) for k, th in (('no_residual', z), ('six_scenarios', theta), ('eight_scenarios', t8))})


def first_alarm(t, bad):
    i = np.flatnonzero(bad)
    return float(t[i[0]]) if len(i) else None


def probes():
    """Side experiments behind numbers in the README prose. Probes 1 to 9 took 671 s on one core (results_probes.json,
    t_total_s, before probes 10 and 11 were added). Probe 10 (ES at 1x and 4x eta) is timed in its two t_s, 289 s
    together; probe 11 (settle order) has no timing of its own. --probes-eta runs probes 10 and 11 alone; a fresh --probes
    run takes the 671 s of probes 1 to 9 plus theirs."""
    t_all = time.time(); P = dict(load_average_start=os.getloadavg())
    m, d = Lr.make_env()
    K_DEFAULT[0] = float(Lr.Expert(m).c.k_raibert)
    net = Lr.load_mlp(HERE / 'policy_dagger.npz'); bc = Lr.load_mlp(HERE / 'policy_bc.npz')
    run2 = json.loads((HERE / 'results.json').read_text())
    # 1. friction ratio against stroke (module 09 at mu 0.8)
    print('probe: friction ratio', flush=True)
    P['friction_ratio'] = [friction_ratio(m, d, s, v) for v in (0.5, 0.7) for s in (0.5, 0.0)]
    # 2. telling the QP the true friction: mu = 0.3 with the pyramid at 0.3 / sqrt 2 against the default 0.8 / sqrt 2
    print('probe: pyramid', flush=True)
    P['pyramid_mu0p3'] = {name: summarise(evaluate(m, d, dict(type='expert', kw=kw), SW_CMDS, mu=0.3, dur=SW_DUR, win=SW_WIN))
                          for name, kw in (('default', {}), ('true_mu', dict(mu=0.3 / np.sqrt(2))))}
    # 3. wall time of one 4 s rollout: module 10 MPC against module 09, same process
    wall = {}
    for kind in ('m09', 'm10'):
        t0 = time.time(); run_spec(m, d, dict(type='expert', kind=kind), Lr.rate_limited([(4.0, (0.5, 0, 0))]), 4.0)
        wall[kind] = time.time() - t0
    P['wall_4s_rollout_s'] = wall; P['load_average_wall'] = os.getloadavg()
    # 4. more expert data of the same kind: BC on 16 against 24 episodes; the first 16 are run 2's (same seed and draws)
    print('probe: BC data size', flush=True)
    t0 = time.time(); X, Y = Lr.collect_expert(m, d, np.random.default_rng(SEED + 1), 24, EP_DUR)
    n16 = int(round(16 * EP_DUR / Lr.CTRL_DT))
    P['bc_data_t_collect_s'] = time.time() - t0
    P['bc_data_same_as_run2'] = float(np.abs(X[:n16].mean(0) - bc.mu_x).max())     # run 2's BC normaliser came from these
    bcd = {}
    for name, n in (('16_episodes', n16), ('24_episodes', len(X))):
        rng = np.random.default_rng(SEED + 7); nb = Lr.MLP([Lr.N_OBS, *HIDDEN, Lr.N_ACT], rng)
        h = Lr.fit(nb, X[:n], Y[:n], rng, epochs=40); s = summarise(evaluate(m, d, dict(type='policy', net=nb), EVAL_CMDS))
        bcd[name] = dict(samples=n, val=float(h[-1, 1]), falls=s['falls'])
        print(f'    BC {name}: val {h[-1, 1]:.4f}, falls {s["falls"]} of {len(EVAL_CMDS)}', flush=True)
    P['bc_data'] = bcd
    # 5. out-of-distribution monitor calibrated out of sample: thresholds from expert episodes 17 to 24 (not in run 2's BC
    #    data), tested on run 2's BC policy on the 10 fixed commands and, for false alarms, on the DAgger student
    print('probe: monitor', flush=True)
    rng = np.random.default_rng(SEED + 8)
    sub = X[:n16][rng.choice(n16, 4000, replace=False)]; scale = X[:n16].std(0) + 1e-6
    held = X[n16:]
    d_held = Lr.nn_distance(held, sub, scale)
    thr = dict(dist=float(d_held.max()), z_lo=float(held[:, 9].min()), tilt=float(np.abs(held[:, 6:8]).max()))

    def alarms(ep):
        dist = Lr.nn_distance(ep['obs'], sub, scale); t = ep['t']
        body = (ep['obs'][:, 9] < thr['z_lo']) | (np.abs(ep['obs'][:, 6:8]).max(1) > thr['tilt'])
        return dict(t_dist=first_alarm(t, dist > thr['dist']), t_body=first_alarm(t, body), fallen=bool(ep['fallen']),
                    t_end=float(t[-1]))
    mon = dict(thresholds=thr, held_samples=len(held), held_dist_p95=float(np.percentile(d_held, 95)), bc=[], dagger=[])
    for c in EVAL_CMDS:
        mon['bc'].append(alarms(run_spec(m, d, dict(type='policy', net=bc), Lr.rate_limited([(EVAL_DUR, c)]), EVAL_DUR)))
        mon['dagger'].append(alarms(run_spec(m, d, dict(type='policy', net=net), Lr.rate_limited([(EVAL_DUR, c)]), EVAL_DUR)))
    P['monitor'] = mon
    # 6. stability margin of the run 2 student and of module 09 under larger random residuals (all 42 inputs + bias)
    print('probe: margin', flush=True)
    rng = np.random.default_rng(SEED + 9)
    r_all = Lr.LinearResidual(net, 0.1, features=tuple(set(Lr.OBS_NAMES))); r_body = Lr.LinearResidual(net, 0.1)
    P['margin'] = (margin_sweep(m, d, net, r_all, 'student', (0.05, 0.1, 0.2, 0.4), 4, rng) +
                   margin_sweep(m, d, net, r_body, 'student', (0.02, 0.05, 0.1, 0.2, 0.4), 4, rng) +
                   margin_sweep(m, d, net, r_all, 'expert', (0.2, 0.4), 2, rng))
    # 7. the first ES attempt's settings on the run 2 student: all 42 inputs, sigma 0.05, Adam 0.02, new scenarios each iteration
    print('probe: ES, first-attempt settings', flush=True)
    rng = np.random.default_rng(SEED + 10); t0 = time.time()
    th, curve, F = es_run(m, d, net, Lr.LinearResidual(net, 0.1, features=tuple(set(Lr.OBS_NAMES))), 0.05, 0.02, 10, ES_PAIRS,
                          rng, fresh=True)
    P['es_first_attempt'] = dict(n_params=len(th), curve=curve, test1=F(th, ES_TE), t_s=time.time() - t0)
    # 8. the module's ES settings but new scenarios every iteration (no common random numbers)
    print('probe: ES without common random numbers', flush=True)
    rng = np.random.default_rng(SEED + 11); t0 = time.time()
    th, curve, F = es_run(m, d, net, Lr.LinearResidual(net, 0.1), ES_SIGMA, ES_LR_RUN2, ES_ITERS, ES_PAIRS, rng, fresh=True)
    P['es_fresh'] = dict(n_params=len(th), curve=curve, test0=F(np.zeros_like(th), ES_TE), test1=F(th, ES_TE),
                         t_s=time.time() - t0)
    # 9. hybrid: the same bounded residual on module 09 itself (base controller model-based), CEM's scenarios
    print('probe: ES residual on module 09', flush=True)
    rng = np.random.default_rng(SEED + 12); t0 = time.time()
    th, curve, F = es_run(m, d, net, Lr.LinearResidual(net, 0.1), ES_SIGMA, ES_LR_RUN2, 6, 4, rng, expert_kw={},
                          train=CEM_SC, dur=CEM_DUR)
    P['es_m09'] = dict(n_params=len(th), curve=curve, t_s=time.time() - t0, cem_f0=run2['cem']['f0'],
                       note='residual reads the student normaliser only to scale its inputs')
    # 10. one factor: the module's ES with only eta x 4; 11. the settled-state pitfall (both added after the first probes
    #     run; --probes-eta runs them alone)
    print('probe: ES, eta x 4 only; settle order', flush=True)
    P['es_eta_x4'] = es_eta_x4(m, d, net); P['settle_order'] = settle_order(m, d, net)
    P['t_total_s'] = time.time() - t_all; P['load_average_end'] = os.getloadavg()
    (HERE / 'results_probes.json').write_text(json.dumps(to_json(P), indent=1))
    print(f'probes total {P["t_total_s"]:.0f} s')


# ---- quick mode: re-measure the acceptance keys from the saved policies (python validate.py --quick) ------------------------

def quick():
    """Reviewer's check within a few minutes: fundamentals rerun; BC, DAgger, ES residual and CEM gait re-evaluated from
    policy_bc.npz, policy_dagger.npz, es_residual.npy and results.json['cem']['mu']; training is not repeated. Keys that
    need training or the friction sweep (bc_val_loss, cem_sweep_falls_minus_m09) are taken from results.json and marked so.
    Writes results_quick.json with each value, its run 2 value and the check."""
    t_all = time.time(); run2 = json.loads((HERE / 'results.json').read_text())
    res = dict(load_average_start=os.getloadavg())
    m, d = fundamental(res)
    K_DEFAULT[0] = float(Lr.Expert(m).c.k_raibert)
    bc, net = Lr.load_mlp(HERE / 'policy_bc.npz'), Lr.load_mlp(HERE / 'policy_dagger.npz')
    resid = Lr.LinearResidual(net, 0.1).set(np.load(HERE / 'es_residual.npy')); mu = np.array(run2['cem']['mu'])
    res['bc_eval'] = summarise(evaluate(m, d, dict(type='policy', net=bc), EVAL_CMDS)); res['bc_falls'] = res['bc_eval']['falls']
    s = summarise(evaluate(m, d, dict(type='policy', net=net), EVAL_CMDS)); res['dagger_eval'] = s
    res['dagger_falls'], res['dagger_exy_mean_mps'] = s['falls'], s['exy_mean']
    res['dagger_exy_max_mps'], res['dagger_ewz_max_radps'] = s['exy_max'], s['ewz_max']
    res['m09_eval'] = summarise(evaluate(m, d, dict(type='expert'), EVAL_CMDS))
    res['dagger_minus_m09_exy_mean_mps'] = s['exy_mean'] - res['m09_eval']['exy_mean']
    res['dagger_profile_falls'] = profile_falls(m, d, dict(type='policy', net=net))['falls']
    ep = Lr.rollout(m, d, net, Lr.rate_limited([(1.0, (0.5, 0, 0))]), 1.0); o = ep['obs'][100]
    t1 = time.perf_counter()
    for _ in range(2000):
        net(o)
    t_net = (time.perf_counter() - t1) / 2000
    Lr.reset(m, d); E = Lr.Expert(m); tt = []
    for k in range(300):
        t1 = time.perf_counter(); tau = E(m, d, np.array([0.5, 0, 0])); tt.append(time.perf_counter() - t1)
        d.ctrl[sim.index(m).act] = np.clip(tau, *m.actuator_ctrlrange.T); mujoco.mj_step(m, d); mujoco.mj_step(m, d)
    res['inference_speedup_over_m09'] = float(np.median(tt)) / t_net

    def F_cem(x):
        tot = 0.0
        for mu_, c in CEM_SC:
            Lr.set_friction(m, mu_)
            tot += Lr.rollout(m, d, None, Lr.rate_limited([(CEM_DUR, c)]), CEM_DUR, expert=Lr.Expert(m, **gait_kw(x)))['rewards'].sum()
        Lr.set_friction(m, Lr.FOOT_MU)
        return tot / len(CEM_SC)
    res['cem_fitness_ratio'] = F_cem(mu) / F_cem(CEM_X0)
    res['cem_eval'] = summarise(evaluate(m, d, dict(type='expert', kw=gait_kw(mu)), EVAL_CMDS))
    res['cem_nominal_exy_increase_mps'] = res['cem_eval']['exy_mean'] - res['m09_eval']['exy_mean']

    def F_es(r, scen, dur):
        R = []
        for mu_, c in scen:
            Lr.set_friction(m, mu_); R.append(Lr.rollout(m, d, net, Lr.rate_limited([(dur, c)]), dur, residual=r)['rewards'].sum())
        Lr.set_friction(m, Lr.FOOT_MU)
        return float(np.mean(R))
    zero = Lr.LinearResidual(net, 0.1)
    res['es_train_ratio'] = F_es(resid, ES_TR, ES_DUR) / F_es(zero, ES_TR, ES_DUR)
    res['es_test_ratio'] = F_es(resid, ES_TE, EVAL_DUR) / F_es(zero, ES_TE, EVAL_DUR)
    res['es_test_2p5s'] = [F_es(zero, ES_TE, ES_DUR), F_es(resid, ES_TE, ES_DUR)]   # same length as the probes' held-out runs
    res['es_eval'] = summarise(evaluate(m, d, dict(type='policy', net=net, res=resid), EVAL_CMDS))
    res['es_nominal_exy_increase_mps'] = res['es_eval']['exy_mean'] - s['exy_mean']
    res['video_mb_max'] = max(p.stat().st_size for p in MEDIA.glob('*.mp4')) / 1e6
    cached = ('bc_val_loss', 'cem_sweep_falls_minus_m09')
    out = {}
    for k in ACCEPT:
        v = run2[k] if k in cached else res.get(k)
        out[k] = dict(value=v, run2=run2[k], source='results.json (not re-run)' if k in cached else 'measured now',
                      passed=bool(check(k, v)))
        print(f"{'pass' if out[k]['passed'] else 'MISS'}  {k}: {v} (run 2: {run2[k]}; {out[k]['source']})")
    res['checks'] = out; res['t_total_s'] = time.time() - t_all; res['load_average_end'] = os.getloadavg()
    (HERE / 'results_quick.json').write_text(json.dumps(to_json(res), indent=1))
    print(f'quick total {res["t_total_s"]:.0f} s')


def to_json(o):
    if isinstance(o, dict):
        return {k: to_json(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [to_json(v) for v in o]
    if isinstance(o, (np.floating, float)):
        return None if np.isnan(o) else float(o)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    if isinstance(o, np.ndarray):
        return to_json(o.tolist())
    return o


def advanced_only():
    """Rerun advanced() (CEM, ES, sweep) on policy_dagger.npz and merge its keys into results.json; the intermediate and
    media stages are not repeated (the ES residual is not used in the videos). Rebuilds checks and the figures."""
    t0 = time.time(); res = json.loads((HERE / 'results.json').read_text()); m, d = Lr.make_env()
    K_DEFAULT[0] = float(Lr.Expert(m).c.k_raibert)
    advanced(res, m, d, dict(net=Lr.load_mlp(HERE / 'policy_dagger.npz')))
    res['t_advanced_s'] = time.time() - t0
    res['checks'] = {k: dict(value=res.get(k), op=op, threshold=thr, passed=bool(check(k, res.get(k))))
                     for k, (op, thr) in ACCEPT.items()}
    (HERE / 'results.json').write_text(json.dumps(to_json(res), indent=1)); fig_pipeline(); plots(res)
    for k, v in res['checks'].items():
        print(f"{'pass' if v['passed'] else 'MISS'}  {k}: {v['value']} ({v['op']} {v['threshold']})")


def main():
    t_all = time.time()
    res = dict(seed=SEED, load_average_start=os.getloadavg(), ctrl_dt=Lr.CTRL_DT, eval_cmds=EVAL_CMDS, mus=MUS)
    store = {}
    print('fundamental', flush=True); t = time.time(); m, d = fundamental(res); res['t_fundamental_s'] = time.time() - t
    K_DEFAULT[0] = float(Lr.Expert(m).c.k_raibert); res['k_raibert_default_s'] = K_DEFAULT[0]
    print('intermediate', flush=True); t = time.time(); intermediate(res, m, d, store); res['t_intermediate_s'] = time.time() - t
    print('exploration', flush=True); t = time.time(); exploration(res, m, d, store); res['t_exploration_s'] = time.time() - t
    print('advanced', flush=True); t = time.time(); advanced(res, m, d, store); res['t_advanced_s'] = time.time() - t
    print('media', flush=True); t = time.time(); media(res, m, d, store); res['t_media_s'] = time.time() - t
    fig_pipeline(); plots(res)
    res['checks'] = {k: dict(value=res.get(k), op=op, threshold=thr, passed=bool(check(k, res.get(k))))
                     for k, (op, thr) in ACCEPT.items()}
    res['t_total_s'] = time.time() - t_all
    (HERE / 'results.json').write_text(json.dumps(to_json(res), indent=1))
    for k, v in res['checks'].items():
        print(f"{'pass' if v['passed'] else 'MISS'}  {k}: {v['value']} ({v['op']} {v['threshold']})")
    print(f'total {res["t_total_s"]:.0f} s')


if __name__ == '__main__':
    if '--plots' in sys.argv:              # redraw the figures from results.json without rerunning the experiment
        fig_pipeline(); plots(json.loads((HERE / 'results.json').read_text()))
    elif '--advanced' in sys.argv:         # rerun advanced() alone on the saved student, patch results.json (about 9 min)
        advanced_only()
    elif '--quick' in sys.argv:            # re-measure the acceptance keys from the saved policies, no training
        quick()
    elif '--probes-eta' in sys.argv:       # probes 10 and 11 alone, merged into results_probes.json
        m_, d_ = Lr.make_env(); P_ = json.loads((HERE / 'results_probes.json').read_text())
        net_ = Lr.load_mlp(HERE / 'policy_dagger.npz')
        P_['es_eta_x4'] = to_json(es_eta_x4(m_, d_, net_)); P_['settle_order'] = to_json(settle_order(m_, d_, net_))
        (HERE / 'results_probes.json').write_text(json.dumps(P_, indent=1))
        print({k: round(v['train_ratio'], 4) for k, v in P_['es_eta_x4'].items() if k.startswith('eta_x')})
    elif '--probes-es6' in sys.argv:       # the six-scenario ES of run 3, per held-out scenario (about 6 min), merged into results_probes.json
        m_, d_ = Lr.make_env(); K_DEFAULT[0] = float(Lr.Expert(m_).c.k_raibert); P_ = json.loads((HERE / 'results_probes.json').read_text())
        P_['es_six_scenarios'] = to_json(es_six_scenarios(m_, d_, Lr.load_mlp(HERE / 'policy_dagger.npz')))
        (HERE / 'results_probes.json').write_text(json.dumps(P_, indent=1)); print(P_['es_six_scenarios']['train_ratio'])
    elif '--probes' in sys.argv:           # the side experiments cited in the README prose
        probes()
    else:
        main()
