#!/usr/bin/env python3
"""Break-it experiment for module 12: range used as depth.
  mj_multiRay returns the range r along the unit ray; the pinhole model wants the depth z = r / |d_C|. The bug feeds r to
  measure() as if it were z, so every point moves out along its ray by the factor |d_C| (1 at the optical axis, 1.52 in the image
  corners). For a point at true height h seen from a camera at height z_cam the height error is (|d_C| - 1)(h - z_cam): zero on
  the optical axis, largest at the image edges, always downwards for a surface below the camera.
  point_check: scan 0 (base x = 0, flat floor), noise-free, the per-pixel height error against that formula.
  maps: the 56 noisy scans of validate.py fused with the correct depth and with the bug; error, NEES and 2-sigma coverage on
      constant-height cells, and the slope, label and traversability numbers of validate.advanced.
Adds the key 'break_it' to results.json and changes no other key.
usage: python break_it.py"""
import importlib.util, json, pathlib, sys, time
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
_spec = importlib.util.spec_from_file_location('m12_validate_break', HERE / 'validate.py')   # by path: another module's validate.py may be cached
V = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V)      # imports sim first, which sets MUJOCO_GL
import perception as P  # noqa: E402


def point_check(cam, s):
    n = np.linalg.norm(cam.pixel_dirs().reshape(-1, 3), axis=1)
    ok = np.isfinite(s['z0'].ravel())
    _, h, _, _ = P.measure(s['z0'], cam, s['R'], s['t'])
    _, hb, _, _ = P.measure((s['z0'].ravel() * n).reshape(s['z0'].shape), cam, s['R'], s['t'])
    z_cam = float(P.cam_pose(cam, s['R'], s['t'])[1][2])
    pred = (n[ok] - 1) * (h - z_cam)
    return dict(base_x_m=float(s['x']), camera_z_m=z_cam, valid_pixels=int(ok.sum()), ray_norm_range=[float(n[ok].min()), float(n[ok].max())],
                height_err_min_m=float((hb - h).min()), height_err_max_m=float((hb - h).max()),
                height_err_vs_formula_max_m=float(np.abs((hb - h) - pred).max()))


def main():
    t0 = time.time()
    boxes, cam, m, d, site = V.setup()
    S = V.collect_scans(boxes, cam, m, d, site)
    n = np.linalg.norm(cam.pixel_dirs(), axis=-1)
    Sb = [dict(s, z=s['z'] * n) for s in S]                            # the bug: range where depth is meant
    M = V.P.ElevationMap(); Hc, *masks = V.cell_classes(boxes, M); X, Y = M.centres()
    res = dict(point_check=point_check(cam, S[0]))
    keep = ('trav_slope_rmse_deg', 'trav_step_rmse_m', 'trav_t_rmse', 'label_acc_interior', 'label_recall_interior')
    for name, scans in (('correct', S), ('range_as_depth', Sb)):
        Mx = V.build_map(cam, scans)[0]; st = V.stats(Mx, Hc, masks[0]); adv, A = V.advanced(Mx, Hc, X, Y)
        flat = A['inn'] & (A['Lt'] == P.FLAT) & np.isfinite(A['Fe'][0])
        e = (Mx.h - Hc)[np.isfinite(Mx.var) & masks[0]]
        res[name] = dict(rmse_const_m=st['rmse'], nees_const_mean=st['nees'], cover2s_const=st['cover2s'],
                         mean_err_const_m=float(e.mean()), maxabs_const_m=st['maxabs'],
                         slope_flat_interior_median_deg=float(np.degrees(np.median(A['Fe'][0][flat]))),
                         **{k: adv[k] for k in keep})
    res['wall_time_s'] = time.time() - t0
    path = HERE / 'results.json'; R = json.loads(path.read_text()); R['break_it'] = res
    path.write_text(json.dumps(R, indent=1, default=float))
    print(json.dumps(res, indent=1, default=float))


if __name__ == '__main__':
    main()
