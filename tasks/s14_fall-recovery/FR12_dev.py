"""FR12 dev: blocked and free runs on the tuning seeds. usage: python FR12_dev.py [dist ...]"""
import json, pathlib, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR12 as T
ACC = json.loads((HERE / 'acceptance.json').read_text())['FR12']
dists = [float(x) for x in sys.argv[1:]] or [T.BOX_DIST]
for blocked in (False, True):
    for dist in (dists if blocked else [0]):
        for s in ACC['tuning_seeds']:
            r = T.one(s, ACC['conditions'], blocked, dist or T.BOX_DIST)
            mt = r['metrics'] or {}
            print(f"blocked={blocked} dist={dist} seed={s} {r['status']} '{r['reason']}' stop={mt.get('stop_t')} retries={mt.get('retries')} "
                  f"peakTau={mt.get('peak_torque_frac')} before={mt.get('torque_before_stop')} after={mt.get('torque_after_stop')} "
                  f"lim={mt.get('n_limit_samples')} v1s={mt.get('speed_after_1s')} tilt_end={mt.get('tilt_end_deg')} maxtilt={mt.get('max_tilt_deg')} rec={mt.get('recovery_s')}", flush=True)
            print('    ', r['st']['events'], flush=True)
