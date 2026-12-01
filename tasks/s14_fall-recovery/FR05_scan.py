"""FR05 diagnosis of the second method change, on extra tuning-side seeds (not 0-2, not 1000-1009, not 20000-20009, not 30000-30009).
  python FR05_scan.py rest KIND LO N OUT   N at-rest trials of KIND (standing, prone, left, right, inverted) on seeds LO..LO+N-1: true tilt,
                                           final estimate, committed label, commit time, classifier tilt and height
  python FR05_scan.py pools OUT            the 3360 tumble drops of seeds 3100-3659 and 4000-4559 (k = 0, 1, 2): first committed label, final
                                           estimate, true posture at the end, rest start, whether the body rested
  python FR05_scan.py plane LO N           N standing trials: true tilt, accelerometer tilt, foot-plane tilt, angle between the two normals"""
import json, pathlib, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR05 as T
import scenes as S
from multiprocessing import Pool


def rest(a):
    kind, s = a
    r, _ = T.at_rest_trial(s, kind, S.CONDITIONS)
    i = r['info']
    return dict(seed=s, truth=r['truth'], final=r['final'], com=r['committed'], tc=r['t_commit'], tilt_true=r['tilt_true'], z=r['z_true'],
                tilt=None if not i else i['tilt_deg'], h=None if not i else i['height_m'])


def pool(a):
    s, k = a
    r, _ = T.tumble_trial(s, k, S.CONDITIONS)
    return dict(seed=r['seed'], truth=r['truth'], first=r['first'], final=r['final'], tc=r['t_commit'], trest=r['t_rest'], rested=r['rested'])


def plane(s):
    m, d, cond, ctrl = T.standing_scene(s, S.CONDITIONS)
    clf = T.PostureClassifier(m)
    T.stream(m, d, s, 1.0, torque=ctrl, clf=clf)
    a = np.array([x[1] for x in clf.buf]); qs = np.array([x[2] for x in clf.buf])
    F, _, _ = clf.legs(qs.mean(0)); P = np.asarray(F) + clf.legs.r_imu
    n = np.linalg.svd(P - P.mean(0))[2][-1]; n = n if n[2] > 0 else -n
    u = a.mean(0) / np.linalg.norm(a.mean(0))
    return s, S.true_tilt_deg(d), np.degrees(np.arccos(u[2])), np.degrees(np.arccos(n[2])), np.degrees(np.arccos(np.clip(n @ u, -1, 1)))


if __name__ == '__main__':
    mode = sys.argv[1]
    with Pool(24) as p:
        if mode == 'rest':
            kind, lo, n = sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
            rows = p.map(rest, [(kind, s) for s in range(lo, lo + n)])
            bad = [r for r in rows if r['final'] != r['truth'] or r['com'] != r['truth']]
            print(kind, len(rows), 'wrong estimate or no/wrong commit:', len(bad))
            pathlib.Path(sys.argv[5]).write_text(json.dumps(rows))
        elif mode == 'pools':
            rows = p.map(pool, [(s, k) for lo, hi in ((3100, 3660), (4000, 4560)) for s in range(lo, hi) for k in range(3)], chunksize=8)
            rs = [r for r in rows if r['rested']]
            print('drops', len(rows), 'rested', len(rs), 'first label != true posture', sum(1 for r in rows if r['first'] and r['first'] != r['truth']),
                  'final right at rest', sum(1 for r in rs if r['final'] == r['truth']), 'never commit', sum(1 for r in rows if r['first'] is None))
            pathlib.Path(sys.argv[2]).write_text(json.dumps(rows))
        else:
            rows = np.array(p.map(plane, range(int(sys.argv[2]), int(sys.argv[2]) + int(sys.argv[3]))))
            e = rows[:, 3] - rows[:, 1]
            print('foot plane minus true tilt: mean %.3f sd %.3f; accelerometer minus true: sd %.3f' % (e.mean(), e.std(), (rows[:, 2] - rows[:, 1]).std()))
