"""FR05 diagnosis on extra tuning seeds (3000 + n, not tuning 0-2, not held-out 1000-1009, not dev 2000-2009).
Per tumble drop (tilt, true posture, gate, committed label, estimate, turn rate every 0.02 s) on extra seeds that are neither tuning (0-2), held-out (1000-1009) nor dev (2000-2009).
  python FR05_diag.py LO HI out.json    drops for seeds LO..HI-1, three per seed (k = 0, 1, 2)"""
import json, pathlib, sys, time
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR05 as T
import scenes as S

STRIDE = 5          # keep every 5th sample (0.02 s)


def drop(seed, k, cond=S.CONDITIONS):
    log = []
    def on_step(m, d, clf, lab, ac):
        w = float(np.linalg.norm(T.sim.base_velocity(d)[1]))
        if len(clf.buf) == clf.n:
            g, a, _ = (np.array(x) for x in zip(*clf.buf)); fb = a.mean(0)
            ang = np.degrees(np.arccos(np.clip((a @ fb) / (np.linalg.norm(a, axis=1) * np.linalg.norm(fb)), -1, 1)))
            gm, gmean, sp = float(np.linalg.norm(g, axis=1).max()), float(np.linalg.norm(g.mean(0))), float(ang.max())
        else:
            gm = gmean = sp = 9.9
        log.append((d.time, S.true_tilt_deg(d), S.true_posture(d), bool(clf.still), lab, w, gm, gmean, sp, clf.rate, clf.estimate))
    m, d, _ = S.random_fallen(seed + k * T.SEED_STEP, {**cond, 'drop_gap_m': T.GAP_TUMBLE, 'settle_s': 0.0})
    r = T.stream(m, d, seed + k * T.SEED_STEP, T.T_TUMBLE, on_step=on_step)
    return log, r

if __name__ == '__main__':
    lo, hi = int(sys.argv[1]), int(sys.argv[2])
    out = []
    t0 = time.time()
    for s in range(lo, hi):
        for k in range(3):
            log, r = drop(s, k)
            out.append(dict(seed=s + k * T.SEED_STEP, **{n: [x[c] for x in log[::STRIDE]] for n, c in
                           (('t', 0), ('tilt', 1), ('post', 2), ('still', 3), ('lab', 4), ('w', 5), ('rate', 9), ('est', 10))}))
        print(s, round(time.time() - t0), flush=True)
    pathlib.Path(sys.argv[3]).write_text(json.dumps(out))
