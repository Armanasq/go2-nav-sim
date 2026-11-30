"""5.01 fix experiments: crawl variants on the flat and on the 5 deg ramp. usage: fix_5_01.py scene(flat|5) T0 T1 T2 T3 margin bias"""
import json, sys
import run as R
import lib as G

def variant(scene, T, margin, bias):
    sc = G.flat_scene() if scene == 'flat' else G.ramp_scene(float(scene))
    m, *_ = R.walk(sc, 0.9, T=tuple(T), margin=margin, bias=bias)
    return {k: m.get(k) for k in ('completed', 'speed_m_s', 'max_stance_slip_m', 'median_stance_slip_m', 'min_three_leg_margin_m',
            'max_roll_error_deg', 'max_pitch_error_deg', 'max_torque_fraction', 'n_other_contacts_max', 'outcome')}

def repeat(n):
    """Full 5.01 acceptance run, result kept as results/5.01-run<n>.json (run.py 5.01 writes results/5.01.json)."""
    meas, _ = R.TASKS['5.01']()
    checks, ok = R.judge('5.01', meas)
    (R.RES / f'5.01-run{n}.json').write_text(json.dumps(dict(status='verified' if ok else 'failed', checks=checks, measured=meas), indent=1, default=float) + '\n')
    print(n, ok, flush=True)


if __name__ == '__main__' and sys.argv[1] == 'rep':
    repeat(sys.argv[2])
elif __name__ == '__main__':
    a = sys.argv[1:]
    out = variant(a[0], [float(x) for x in a[1:5]], float(a[5]), float(a[6]))
    print(json.dumps(dict(args=a, **out)))
