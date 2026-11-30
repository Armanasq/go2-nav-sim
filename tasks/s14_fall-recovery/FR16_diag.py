"""Diagnosis of one finished seed (read-only; no change to task_FR16.py): the fix error and the error growth in the window."""
import sys, json, numpy as np
import task_FR16 as T
entry = json.loads((T.HERE / 'acceptance.json').read_text())['FR16']
res, aux = T.episode(int(sys.argv[1]), entry)
W = [r for r in res['rows'] if r['phase'] == 'window']
print('fix', {k: (np.round(v, 3).tolist() if k in ('x', 'x0') else v) for k, v in res['fix'].items() if k not in ('cov',)})
for r in W[::20] + [W[-1]]:
    e = r['p'] - r['pt']
    print('%.2f err %.3f (%.3f %.3f %.3f)  sd %.3f  yaw %.2f  truth %s' % (r['t'], np.linalg.norm(e), *e, np.sqrt(np.trace(r['S']) / 3), np.degrees(T.wrap(T.yaw_of(r['R']) - T.yaw_of(r['Rt']))), np.round(r['pt'][:2], 2)))
print('cov diag of fix (m^2, m^2, rad^2)', np.diag(np.array(res['fix']['cov'])))
