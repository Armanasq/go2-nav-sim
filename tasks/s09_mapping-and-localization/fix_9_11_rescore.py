#!/usr/bin/env python3
"""Score the fresh mapping runs of fix_9_11.py (tag n, default slam_toolbox parameters) with the old and the new 9.11 score.
-> results/9.11_fresh.json"""
import json
import numpy as np
import run as R, compare_9_11 as C

out, M = {}, R.RES / '9.11_maps'
for w in ('room', 'corridor', 'rooms'):
    rows = []
    for k in range(1, 6):
        n = f'9.11_n_{w}{k}'
        log = R.A.load_log(R.RUNS / f'{n}.csv')
        sm = R.A.score_map(w, M / f'{n}.yaml', R.A.anchor(log['gt'], log['est']))
        fit = None if sm['fit'] is None else np.array(sm['fit'])
        nat = {b: C.native_iou(w, M / f'{n}.yaml', fit, band=b) for b in (0.0, C.BAND_M)}
        rows.append(dict(run=n, iou_resampled=sm['fitted']['iou_occupied'], iou_native_band0=round(float(nat[0.0]['iou']), 4),
                         iou_native=round(float(nat[C.BAND_M]['iou']), 4), precision_native=round(float(nat[C.BAND_M]['precision']), 4),
                         recall_native=round(float(nat[C.BAND_M]['recall']), 4), mapped_per_outline=round(float(nat[C.BAND_M]['mapped_per_outline']), 2)))
    out[w] = rows
    print(w, [r['iou_resampled'] for r in rows], [r['iou_native_band0'] for r in rows], [r['iou_native'] for r in rows], flush=True)
out['min_iou_native'] = min(r['iou_native'] for w in ('room', 'corridor', 'rooms') for r in out[w])
out['min_iou_resampled'] = min(r['iou_resampled'] for w in ('room', 'corridor', 'rooms') for r in out[w])
(R.RES / '9.11_fresh.json').write_text(json.dumps(out, indent=1))
print('min native', out['min_iou_native'], 'min resampled', out['min_iou_resampled'])
