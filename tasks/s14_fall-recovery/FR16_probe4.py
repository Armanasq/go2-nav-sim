"""Per-axis consistency of the window of one seed: mean e_i^2 / S_ii (1 for a consistent axis) and the innovations of the height update. read-only probe."""
import sys, json, numpy as np
import task_FR16 as T
entry = json.loads((T.HERE / 'acceptance.json').read_text())['FR16']
inn = []
orig = T.height_update
def wrapped(f, sd=0.01):
    idx = np.flatnonzero(f.active)
    if len(idx) >= 2: inn.append([f.d[i][2] - T.N.FOOT_Z for i in idx])
    return orig(f, sd)
T.height_update = wrapped
res, aux = T.episode(int(sys.argv[1]), entry)
W = [r for r in res['rows'] if r['phase'] == 'window']
e = np.array([r['p'] - r['pt'] for r in W]); S = np.array([np.diag(r['S']) for r in W])
print('mean e^2/S per axis', np.round((e ** 2 / S).mean(0), 2), ' rms e (mm)', np.round(1000 * np.sqrt((e ** 2).mean(0)), 1), ' mean sd (mm)', np.round(1000 * np.sqrt(S.mean(0)), 1))
x = np.concatenate(inn); print('innovation d_z - FOOT_Z: mean %.4f sd %.4f n %d' % (x.mean(), x.std(), len(x)))
