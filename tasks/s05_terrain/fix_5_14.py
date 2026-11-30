"""5.14 fix: the foothold rule's edge distance includes the rolling of the foot after landing (see README 5.14)."""
import contextlib

import lib_step as S

ROLL = 0.008     # m, a foot rolls forward about 7.9 mm between landing and lift-off (B-diagnose, rolling rows of 5.14)
EDGE_514 = S.EDGE + ROLL   # foothold disc radius: 22 mm foot + 18 mm placement + 8 mm rolling


@contextlib.contextmanager
def edge(v=EDGE_514):
    """lib_step.EDGE = v for the duration of the block (StepTerrain.valid reads the module global), then restored."""
    old, S.EDGE = S.EDGE, v
    try:
        yield
    finally:
        S.EDGE = old


def trial(h, e=EDGE_514):
    import run
    with edge(e):
        r, _ = run.course_trial('stairs2', h)
    return {k: v for k, v in r.items() if k != 'placements'}


if __name__ == '__main__':
    import sys, json
    from multiprocessing import Pool
    es = [float(x) for x in sys.argv[1:]]
    with Pool(len(es)) as p:
        for e, r in zip(es, p.starmap(trial, [(0.05, e) for e in es])):
            print(e, r['outcome'], r['completed'], 'clr', round(r['min_edge_clearance_m'] * 1e3, 2), 'land', round(r['min_landing_edge_distance_m'] * 1e3, 1),
                  'slip', round(r['max_stance_slip_m'] * 1e3, 2), 'roll', round(r['max_roll_error_deg'], 2), 'pitch', round(r['max_pitch_error_deg'], 2),
                  'tq', round(r['max_torque_fraction'], 2), 'oc', r['n_other_contacts_max'])
