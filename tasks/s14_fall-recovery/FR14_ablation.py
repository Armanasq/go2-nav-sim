"""FR14 ablation (tuning seeds only): the same repeats with no push, and with the motor clip at 1.0 tau_max. Writes results/FR14_ablation.json."""
import concurrent.futures as cf, json, multiprocessing as mp, pathlib, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import FR14_exec as X
import task_FR14 as T

def job(a):
    seed, post, rep, push, clip = a
    o, _, _ = X.recover_with_push(seed, post, rep, None, push=push, tau_clip=clip)
    return dict(seed=seed, posture=post, rep=rep, push=push, clip=clip, success=o['success'], rec=o['recovery_s'], peak_tau=o['peak_tau'], t_push=o['t_push'])

if __name__ == '__main__':
    cond = json.loads((HERE / 'acceptance.json').read_text())['FR14']['conditions']
    out = {}
    for name, push, clip in (('no_push', False, X.TAU_CLIP), ('clip_1.0', True, 1.0)):
        jobs = [(s, T.POSTURES[i], r, push, clip) for i, s in enumerate(range(5)) for r in range(5)]
        with cf.ProcessPoolExecutor(10, mp_context=mp.get_context('spawn')) as ex:
            R = list(ex.map(job, jobs))
        out[name] = dict(rows=R, per_start={s: dict(n_ok=sum(r['success'] for r in R if r['seed'] == s),
                         t_mean=float(np.mean([r['rec'] for r in R if r['seed'] == s and r['rec']])),
                         t_sd=float(np.std([r['rec'] for r in R if r['seed'] == s and r['rec']], ddof=1)),
                         peak_tau=max(r['peak_tau'] for r in R if r['seed'] == s)) for s in range(5)})
        print(name, json.dumps(out[name]['per_start'], default=float), flush=True)
    (HERE / 'results' / 'FR14_ablation.json').write_text(json.dumps(out, indent=1, default=float))
