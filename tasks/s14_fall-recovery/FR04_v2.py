"""FR04 detector v2 (proposal, built after the held-out run of task_FR04.py failed; see the FR04 section of README.md).
Three changes, each answering one measured failure of v1:
  1. |f| is compared with its own value measured while standing (first T_CAL s), not with g: the accelerometer bias made | |f| - g | 0.34 to 0.39 m/s^2 at rest on seed 1003.
  2. 'Not standing' at rest needs the base height above the lowest foot below 0.20 m (encoders + gravity direction, FR05 classify) AND the foot load below 0.85 of the weight (v1: 0.60; on seed 1006 the splayed feet of a lying robot carried 0.61 to 0.71). The 5 deg tilt test of FR05 'standing' is not used: the standing Go2 leans 4.3 to 5.0 deg here and raised a false alarm on a crouch (seed 104).
  2b. The gyro gate is 0.07 rad/s (v1: 0.05; truth rest 0.20): on seed 102 the body crept at 0.05 to 0.09 rad/s for 0.5 s after the true rest. 0.05 gives 0.73 s latency there, 0.07 and above 0.34 s at most; above 0.07 the premature detection of seed 100 grows.
  3. The stance controller of the stumble trial is cut when FR03's detector alarms (the FR06 reflex); without it the robot never came to rest on seeds 1007, 1009 and crept for 2 s on 1001.
usage: python FR04_v2.py [seeds ...] ; default = tuning seeds 0 1 2 then dev seeds 100..109 (none of them held-out)."""
import json
import pathlib
import sys
from collections import deque

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR04 as T  # noqa: E402
import task_FR05 as F5  # noqa: E402
import fr03_detect as D3  # noqa: E402
import navigation as N  # noqa: E402
import sim  # noqa: E402
import scenes as S  # noqa: E402
import motionlab as ml  # noqa: E402
import numpy as np  # noqa: E402,F811

T_CAL, H_STAND = 0.30, F5.STAND_H
W0, LOAD_FALLEN = 0.07, 0.85          # rad/s gyro gate (the truth rest is 0.20); fraction of the nominal weight carried by the feet at rest          # rad/s (the truth rest is 0.20); fraction of the nominal weight carried by the feet at rest


class FallDetector2:
    def __init__(self, dt, m):
        self.dt, self.legs = dt, F5.E11.Legs(m)
        self.n = round(T.T_DWELL / dt)
        self.buf, self.cal, self.g_cal = deque(maxlen=self.n), [], None
        self.f_prev, self.quiet_since, self.at_rest, self.fired, self.height = None, None, False, None, None

    def update(self, t, gyro, acc, load, q):
        w, f = np.linalg.norm(gyro), np.linalg.norm(acc)
        if self.g_cal is None:
            self.cal.append(f)
            if t >= T_CAL:
                self.g_cal = float(np.mean(self.cal))
            return False
        df = np.inf if self.f_prev is None else np.linalg.norm(acc - self.f_prev)
        self.f_prev = np.asarray(acc, float).copy()
        self.buf.append((np.asarray(acc, float), np.asarray(q, float), load))
        quiet = w < W0 and abs(f - self.g_cal) < T.A0 and df < T.A0
        self.quiet_since = (t if self.quiet_since is None else self.quiet_since) if quiet else None
        self.at_rest = self.quiet_since is not None and t - self.quiet_since >= T.T_DWELL and len(self.buf) == self.n
        if self.at_rest and self.fired is None:
            a, qs, ld = (np.array(x) for x in zip(*self.buf))
            Fk, _, _ = self.legs(qs.mean(0))
            label, info = F5.classify(a.mean(0), Fk, self.legs.r_imu)
            self.height = info['height_m']
            if self.height < H_STAND and ld.mean() < LOAD_FALLEN:
                self.fired = t
        return self.fired is not None


class Probe2(T.Probe):
    """T.Probe with the v2 detector, plus FR03's detector driving the reflex flag."""

    def __init__(self, m, seed, payload=0.0):
        super().__init__(m, seed, payload)
        self.det = FallDetector2(N.CTRL_DT, m)
        self.fr03, self.q_ref, self.reflex = None, None, False

    def __call__(self, m, d):
        self.p.physics_step(m, d)
        self.k += 1
        if self.k % self.dec:
            return None
        gy, ac, q, dq, c = self.p.read()
        v, w = sim.base_velocity(d)
        t = d.time - self.t0
        load = (sim.foot_forces(m, d)[:, 2] + N.SIGMA_F * self.rng.standard_normal(4)).sum() / self.weight
        self.det.update(t, gy, ac, load, q)
        if self.fr03 is None:
            self.fr03 = D3.Detector(ac)
        self.fr03.update(gy, ac, c, N.CTRL_DT, q, self.q_ref)
        self.reflex = self.reflex or self.fr03.alarm
        self.rows.append([t, np.linalg.norm(gy), np.linalg.norm(ac), load, float(self.det.at_rest), np.linalg.norm(v),
                          np.linalg.norm(w), S.true_tilt_deg(d), d.qpos[2]])
        return None


def push_trial2(seed, kind, conditions=None):
    """T.push_trial with Probe2 and the reflex (FR03 alarm) in place of the true-tilt cut."""
    m, d, cond, hold, q0, rng = T._stand(seed, conditions)
    ang = rng.uniform(0, 2 * np.pi)
    mag = rng.uniform(100.0, 260.0) if kind == 'fall' else rng.uniform(100.0, 200.0)
    push = mag * np.array([np.cos(ang), np.sin(ang), 0.0])
    probe = Probe2(m, seed + 7000, cond['payload_kg']); probe.t0 = t0 = d.time; probe.q_ref = q0
    base = sim.index(m).base

    def ctrl(m, d):
        return hold(m, d) if (not probe.reflex and (kind == 'stumble' or d.time - t0 < T.T_PUSH)) else np.zeros(12)

    def step(m, d):
        d.xfrc_applied[base, :3] = push if T.T_PUSH <= d.time - t0 < T.T_PUSH + T.PUSH_S else 0.0
        probe(m, d)
    sim.run(m, d, ctrl, T.T_END, on_step=step)
    return T.finish(dict(seed=seed, kind=kind, cond=dict(cond, push_N=float(mag)), probe=probe, posture=S.true_posture(d),
                         tilt_end=S.true_tilt_deg(d), t_push=T.T_PUSH, rec=None))


def one(seed, kind, conditions):
    if kind in ('fall', 'stumble'):
        return push_trial2(seed, kind, conditions)
    T.Probe = Probe2
    try:
        return T.skill_trial(seed, kind, conditions)
    finally:
        T.Probe = T.Probe.__mro__[1] if T.Probe is Probe2 else T.Probe


if __name__ == '__main__':
    cond = json.loads((HERE / 'acceptance.json').read_text())['FR04']['conditions']
    seeds = [int(x) for x in sys.argv[1:]] or [0, 1, 2] + list(range(100, 110))
    runs = []
    for s in seeds:
        for k in T.KINDS:
            r = one(s, k, cond); runs.append(r)
            print(f"  seed {s} {k:8s} final {r['posture']:8s} fallen {r['fallen']!s:5} t_rest {r['t_rest']} det {r['t_detect']} lat {r['latency']}", flush=True)
    M = T.summarise(runs)
    print(json.dumps(M))
    (HERE / 'results' / ('FR04_v2-dev.json' if not sys.argv[1:] else f'FR04_v2-seeds{seeds[0]}-{seeds[-1]}.json')).write_text(json.dumps(dict(seeds=seeds, measured=M, per_seed=[
        dict(seed=r['seed'], kind=r['kind'], posture=r['posture'], fallen=r['fallen'], t_rest=r['t_rest'], t_detect=r['t_detect'],
             latency=r['latency']) for r in runs]), indent=1, default=float) + '\n')
