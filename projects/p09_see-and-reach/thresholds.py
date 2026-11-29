#!/usr/bin/env python3
"""Count the pixels that pass the red test in saved frames, for several saturation and value thresholds.
usage: python3 projects/p09_see-and-reach/thresholds.py FRAME.npz ..."""
import sys
import cv2
import numpy as np

S_MIN, V_MIN = (120, 150, 170), (100, 140, 160, 180)
print('frame'.ljust(16) + ''.join(f'S{s}/V{v}'.rjust(10) for s in S_MIN for v in V_MIN))
for f in sys.argv[1:]:
    hsv = cv2.cvtColor(np.load(f)['rgb'], cv2.COLOR_RGB2HSV)
    red = (hsv[..., 0] <= 10) | (hsv[..., 0] >= 170)
    n = [int((red & (hsv[..., 1] >= s) & (hsv[..., 2] >= v)).sum()) for s in S_MIN for v in V_MIN]
    print(f.split('/')[-1].ljust(16) + ''.join(str(k).rjust(10) for k in n))
