#!/usr/bin/env python3
"""Run the detector on frames saved by snapshot.py and compare bearing and range with ground truth.
usage: python3 projects/p09_see-and-reach/detect.py FRAME.npz ..."""
import math, sys
import numpy as np
import seek

B, CAM_X = (4.0, 3.0), 0.28                  # marker B (make_arena.py); camera 0.28 m ahead of base_link


def measure(path):
    z = np.load(path)
    rgb, depth, K, (x, y, th) = z['rgb'], z['depth'], z['K'], z['pose']
    cx, cy = x + CAM_X * math.cos(th), y + CAM_X * math.sin(th)
    tb = math.atan2(B[1] - cy, B[0] - cx) - th
    m = dict(rgb=rgb, depth=depth, K=K, true_bearing=math.atan2(math.sin(tb), math.cos(tb)), true_range=math.hypot(B[0] - cx, B[1] - cy))
    blob = seek.largest_blob(seek.red_mask(rgb))
    if blob is not None:
        vs, us = blob
        m.update(vs=vs, us=us, bearing=seek.bearing(us.mean(), K[0, 2], K[0, 0]), range=seek.marker_range(vs, us, depth, K))
    return m


if __name__ == '__main__':
    for f in sys.argv[1:]:
        m = measure(f)
        found = (f'{len(m["us"])} px, bearing {math.degrees(m["bearing"]):+.1f} deg, range {m["range"]:.3f} m' if 'us' in m
                 else 'no marker')
        print(f'{f.split("/")[-1]}: {found}   true: bearing {math.degrees(m["true_bearing"]):+.1f} deg, range {m["true_range"]:.3f} m')
