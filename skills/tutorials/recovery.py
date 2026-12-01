"""Chapter 16 (docs/16-recover-after-a-fall.md): three recoveries compared on the same 20 starts (four postures x seeds 5000 to
5004, tasks/s14_fall-recovery/scenes.fallen, the stage's friction, payload and joint-offset draw):

  keyframe        one get-up sequence played on a clock whatever the posture (fold to Q_LIE, extend to Q_STAND, joint PD with
                  the static stance torques: FR07's motion), repeated up to 3 times, then a safe stop
  contact-aware   the FR11 runner unchanged: IMU posture label (FR05), the primitive for that label (FR07 get-up, FR08/FR09 roll
                  with its wait-for-belly-down gate, FR11 flip), re-observe, retry, safe stop
  learned         the same runner with the roll and the flip replaced by keyframe pairs found by the cross-entropy method of
                  module 16 (learning.cem) from rollouts on development starts (seeds 4000 to 4005), starting from Q_LIE

usage: .venv-modules/bin/python skills/tutorials/recovery.py train side|inverted [iters]
       .venv-modules/bin/python skills/tutorials/recovery.py compare
       DISPLAY=:0 MUJOCO_GL=glfw flock /tmp/go2_render.lock .venv-modules/bin/python skills/tutorials/recovery.py video
Results: skills/tutorials/results/recovery_*.json, docs/img/c16-*.png, media/c16-*.mp4."""
import concurrent.futures as cf
import copy
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
S14 = ROOT / 'tasks' / 's14_fall-recovery'
sys.path[:0] = [str(S14), str(ROOT / 'skills'), str(ROOT / 'modules')]
import motionlab as ml  # noqa: E402,F401  (sets up modules/ on the path)
import scenes as S  # noqa: E402
import FR11_recover as R11  # noqa: E402
import task_FR09 as F9  # noqa: E402
import mujoco  # noqa: E402
import sim  # noqa: E402
from common import quat_to_R  # noqa: E402

RES = HERE / 'results'; RES.mkdir(exist_ok=True)
POSTURES = ('prone', 'left', 'right', 'inverted')
SEEDS = [5000, 5001, 5002, 5003, 5004]
DEV = [4000, 4001, 4002, 4003, 4004, 4005]
KP, KD = 100.0, 3.0                         # the flip's joint PD (FR11)
W = None


# ---- scoring (ground truth, never fed back) ----------------------------------------------------------------------------------
class Score:
    """Called after every physics step: energy, peak torque, impacts of anything but a foot on the floor."""

    def __init__(self, m):
        self.idx = sim.index(m); self.feet = set(int(g) for g in self.idx.feet)
        self.tmax = m.actuator_ctrlrange[self.idx.act, 1]
        self.W = float(m.body_subtreemass[1] * 9.81)
        self.energy = 0.0; self.peak = 0.0; self.impacts = 0; self.peak_body_N = 0.0; self.quiet = 1.0
        self.f6 = np.zeros(6)

    def __call__(self, m, d):
        tau = d.actuator_force[self.idx.act]
        self.energy += float(np.abs(tau * d.qvel[6:]).sum()) * m.opt.timestep
        self.peak = max(self.peak, float(np.max(np.abs(tau) / self.tmax)))
        F = 0.0
        for i in range(d.ncon):
            c = d.contact[i]
            if 0 in (c.geom1, c.geom2) and (c.geom1 + c.geom2) not in self.feet:
                mujoco.mj_contactForce(m, d, i, self.f6); F += self.f6[0]
        self.peak_body_N = max(self.peak_body_N, F)
        # an impact: a non-foot floor force above twice the weight (resting on the side carries about one weight), counted once
        # per event; a new event needs 0.1 s below the threshold first
        if F > 2 * self.W:
            self.impacts += int(self.quiet >= 0.1); self.quiet = 0.0
        else:
            self.quiet += m.opt.timestep


# ---- the three recoveries ----------------------------------------------------------------------------------------------------
class Keyframe(R11.Runner):
    """No posture label: the FR07 get-up (via the runner's fold-then-extend) on a clock, up to three times. The runner's
    `toppled` guard (IMU: body more than 70 deg from upright stops the get-up) is switched off: a keyframe recovery has no
    sensing in the loop."""
    def toppled(self):
        return False

    def run(self):
        self.attempts = []
        for a in range(3):
            if self.tr.t_done is not None:
                break
            self.attempts.append((float(self.now()), 'blind', S.true_posture(self.d)))
            self.getup()
            self.advance(self.pd(self.d.qpos[7:].copy(), R11.KP_HOLD, R11.KD_HOLD), 1.0)   # let it come to rest
        if self.tr.t_done is None:
            self.safe_stop(); return False
        self.mark('HOLD_END')
        self.advance(self.pdg_hold(sim.Q_STAND), R11.T_END_HOLD, ignore_done=True)
        return bool(self.tr.rows[-1][5])


def keyframe_pair(p):
    """26 numbers -> (k1, k2, T1, T2)."""
    p = np.asarray(p, float)
    return p[:12], p[12:24], float(p[24]), float(p[25])


def play_pair(step, d, p, after=1.0):
    """Two quintic keyframe moves from the measured joints, joint PD, then a damped hold of the last frame."""
    k1, k2, T1, T2 = keyframe_pair(p)
    qs = d.qpos[7:].copy(); t0 = d.time
    n = round((T1 + T2 + after) / 0.002)
    for _ in range(n):
        t = d.time - t0
        q = qs + (k1 - qs) * R11.smooth5(t / T1) if t < T1 else k1 + (k2 - k1) * R11.smooth5((t - T1) / T2) if t < T1 + T2 else k2
        if step(KP * (q - d.qpos[7:]) - KD * d.qvel[6:]):
            return


class Learned(R11.Runner):
    """The FR11 runner with its roll (left, mirrored for right) and its flip replaced by the learned keyframe pairs."""
    P = None

    def skill_roll(self, which):
        self.mark('LEARNED_ROLL_' + which)
        p = np.array(self.P['side'], float)
        if which == 'right':
            p = np.r_[F9.mirror_q(p[:12]), F9.mirror_q(p[12:24]), p[24:]]
        play_pair(lambda tau: (self.step(tau), self.tr.t_done is not None)[1], self.d, p)

    def flip(self):
        self.mark('LEARNED_FLIP')
        play_pair(lambda tau: (self.step(tau), self.tr.t_done is not None)[1], self.d, self.P['inverted'])


METHODS = dict(keyframe=Keyframe, contact=R11.Runner, learned=Learned)


def trial(args):
    method, posture, seed = args
    m, d, cond = S.fallen(seed, posture)
    sc = Score(m)
    cls = METHODS[method]
    if method == 'learned':
        cls.P = json.loads((RES / 'recovery_learned.json').read_text())['params']
    r = cls(m, d, seed, rec=sc)
    t0 = d.time
    ok = r.run()
    rows = np.array(r.tr.rows)
    last = rows[rows[:, 0] >= d.time - 1.0]
    v, w = sim.base_velocity(d)
    return dict(method=method, posture=posture, seed=seed, rested=bool(cond['rested']),
                friction_scale=cond['friction_scale'], payload_kg=cond['payload_kg'], success=bool(ok),
                time_s=float(r.tr.t_done - t0) if r.tr.t_done is not None else None,
                energy_J=sc.energy, peak_torque_frac=sc.peak, impacts=sc.impacts, peak_body_force_N=sc.peak_body_N,
                final_posture=S.true_posture(d), final_tilt_deg=S.true_tilt_deg(d), final_height_m=float(d.qpos[2]),
                final_min_foot_N=float(last[:, 4].min()), final_speed=float(np.linalg.norm(v)),
                attempts=len(getattr(r, 'attempts', [])), phases=[(round(t, 2), n) for t, n, _ in r.phases],
                safe_stop=any(n == 'SAFE_STOP' for _, n, _ in r.phases), torque_sat_s=r.torque_sat)


def compare():
    jobs = [(k, p, s) for k in METHODS for p in POSTURES for s in SEEDS]
    with cf.ProcessPoolExecutor(30) as ex:
        rows = list(ex.map(trial, jobs))
    for k in METHODS:
        for p in POSTURES:
            rs = [r for r in rows if r['method'] == k and r['posture'] == p]
            ok = [r for r in rs if r['success']]
            print(f'{k:8s} {p:9s} success {len(ok)}/5  time {max([r["time_s"] for r in ok], default=float("nan")):.2f}  '
                  f'energy {np.mean([r["energy_J"] for r in rs]):.0f}  peak {max(r["peak_torque_frac"] for r in rs):.2f}  '
                  f'impacts {sum(r["impacts"] for r in rs)}  safe stops {sum(r["safe_stop"] for r in rs)}', flush=True)
    (RES / 'recovery_compare.json').write_text(json.dumps(rows, indent=1, default=float) + '\n')


# ---- learning the roll and the flip (module 16 cem) --------------------------------------------------------------------------
_STARTS = {}


def _start(posture, seed):
    if (posture, seed) not in _STARTS:
        m, d, _ = S.fallen(seed, posture)
        _STARTS[(posture, seed)] = (m, copy.copy(d))
    m, d = _STARTS[(posture, seed)]
    return m, copy.copy(d)


def rollout(args):
    """Upright measure after the keyframe pair from one development start: body z axis up component after 1 s of hold,
    in [-1, 1]; plus the share of the time any joint torque was saturated."""
    p, posture, seed = args
    m, d = _start(posture, seed)
    idx = sim.index(m); lo, hi = m.actuator_ctrlrange[idx.act].T
    sat = [0, 0]

    def step(tau):
        tau = np.clip(tau, lo, hi); d.ctrl[idx.act] = tau
        mujoco.mj_step(m, d)
        sat[0] += int(np.any(np.abs(tau) >= 0.98 * hi)); sat[1] += 1
        return False
    play_pair(step, d, p)
    return float(quat_to_R(d.qpos[3:7])[2, 2]), sat[0] / max(sat[1], 1)


def train(which='side', iters='20'):
    posture = 'left' if which == 'side' else 'inverted'
    m, _, _ = S.scene(1)
    lo_j, hi_j = S._limits(m)
    lo = np.r_[lo_j, lo_j, 0.3, 0.3]; hi = np.r_[hi_j, hi_j, 1.5, 1.5]
    mu = np.r_[S.Q_LIE, S.Q_LIE, 0.8, 0.8]                   # no prior motion: both keyframes start at the lying posture
    sd = np.r_[np.full(24, 0.8), 0.3, 0.3]
    rng = np.random.default_rng(0)
    ex = cf.ProcessPoolExecutor(32)
    log = []

    def fitness_batch(X):
        jobs = [(x, posture, s) for x in X for s in DEV]
        out = np.array(list(ex.map(rollout, jobs, chunksize=2))).reshape(len(X), len(DEV), 2)
        uz, sat = out[..., 0], out[..., 1]
        return uz.mean(1) + 0.5 * uz.min(1) - 0.5 * sat.mean(1), uz

    # learning.cem evaluates one candidate at a time; the same update is applied here to a batch so the pool stays busy
    pop, elite = 48, 8
    for it in range(int(iters)):
        X = np.clip(mu + sd * rng.normal(size=(pop, len(mu))), lo, hi)
        f, uz = fitness_batch(X)
        e = np.argsort(f)[::-1][:elite]
        mu, sd = X[e].mean(0), np.maximum(X[e].std(0), np.r_[np.full(24, 0.03), 0.02, 0.02])
        fm, uzm = fitness_batch(mu[None])
        log.append(dict(it=it, best=float(f.max()), elite=float(f[e].mean()), mean_fit=float(fm[0]), mean_uz=uzm[0].tolist()))
        print(f'{which} it {it}: best {f.max():.3f} elite {f[e].mean():.3f} mean-candidate {fm[0]:.3f} upright {np.round(uzm[0], 2)}', flush=True)
    ex.shutdown()
    p = RES / 'recovery_learned.json'
    cur = json.loads(p.read_text()) if p.exists() else dict(params={}, log={})
    cur['params'][which] = mu.tolist(); cur['log'][which] = log
    cur['method'] = 'cross-entropy method (module 16 learning.cem update, batched), pop 48, elite 8, dev seeds 4000-4005'
    p.write_text(json.dumps(cur, indent=1) + '\n')



def figure():
    import figstyle as fs
    import matplotlib.pyplot as plt
    rows = json.loads((RES / 'recovery_compare.json').read_text())
    keys = [('success', 'stood up (of 5)'), ('time_s', 'time to stand (s), worst'), ('energy_J', 'energy (J), mean'),
            ('peak_torque_frac', 'peak torque / limit, worst'), ('impacts', 'impacts above 2 W, total')]
    col = dict(keyframe=fs.C['gt'], contact=fs.C['est'], learned=fs.C['plan'])
    fig, ax = plt.subplots(1, len(keys), figsize=(16, 3.3))
    for a, (k, title) in zip(ax, keys):
        for j, meth in enumerate(METHODS):
            v = []
            for p in POSTURES:
                rs = [r for r in rows if r['method'] == meth and r['posture'] == p]
                x = [r[k] for r in rs if r[k] is not None]
                v.append(sum(x) if k in ('success', 'impacts') else (max(x) if x and k != 'energy_J' else (np.mean(x) if x else np.nan)))
            a.bar(np.arange(4) + (j - 1) * 0.27, v, 0.27, color=col[meth], label=meth)
        a.set_xticks(range(4), POSTURES); a.set_title(title, fontsize=9)
    ax[2].legend(fontsize=7, loc='upper left')
    fig.tight_layout(); fs.save(fig, ROOT / 'docs' / 'img' / 'c16-recovery-compare'); plt.close(fig)


def video():
    """Contact-aware and learned recovery from the same left-side start (seed 5000), side by side."""
    import subprocess
    out = ROOT / 'media'
    for meth in ('contact', 'learned'):
        m, d, _ = S.fallen(5000, 'left')
        rec = sim.Recorder(m, out / f'_c16_{meth}.mp4', width=640, height=360, distance=1.6, azimuth=150, elevation=-15)
        sc = Score(m)
        cls = METHODS[meth]
        if meth == 'learned':
            cls.P = json.loads((RES / 'recovery_learned.json').read_text())['params']
        cls(m, d, 5000, rec=lambda m, d: (sc(m, d), rec(m, d))).run()
        rec.close(); rec.__exit__()
    a, b = out / '_c16_contact.mp4', out / '_c16_learned.mp4'
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', str(a), '-i', str(b), '-filter_complex',
                    '[0:v]tpad=stop_mode=clone:stop_duration=6[l];[1:v]tpad=stop_mode=clone:stop_duration=6[r];[l][r]hstack=inputs=2:shortest=1[v]',
                    '-map', '[v]', '-t', '14', '-c:v', 'libx264', '-crf', '26', '-pix_fmt', 'yuv420p', str(out / 'c16-contact-vs-learned.mp4')], check=True)
    a.unlink(); b.unlink()


if __name__ == '__main__':
    globals()[sys.argv[1]](*sys.argv[2:])
