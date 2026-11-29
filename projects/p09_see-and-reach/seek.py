"""Pure logic for project 9, no ROS: find the red marker in an image, measure its bearing and range, choose a command."""
import math
import cv2
import numpy as np

R_MARKER = 0.4        # marker B is a disc of radius 0.4 m (make_arena.py)


def red_mask(rgb, s_min=150, v_min=160):
    """True where a pixel is saturated, bright red. Red sits at both ends of OpenCV's hue circle (0..179), so two hue bands.
    The brick texture has red pixels with saturation up to 233 but value at most 142; the marker is emissive and its pixels
    have value 160 to 255 (thresholds.py), so value, not saturation, separates them."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    return ((h <= 10) | (h >= 170)) & (s >= s_min) & (v >= v_min)


def largest_blob(mask, min_area=20):
    """Pixel rows and columns of the largest 8-connected region of mask, or None if it has fewer than min_area pixels."""
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    if n < 2:
        return None
    best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[best, cv2.CC_STAT_AREA] < min_area:
        return None
    return np.nonzero(labels == best)


def bearing(u, cx, fx):
    """Angle from the optical axis to image column u, positive to the left (ROS convention, counter-clockwise)."""
    return math.atan2(cx - u, fx)


def far_pixel(vs, us, depth, K):
    """(horizontal distance, image column) of the region pixel farthest from the camera, or None if no pixel has a depth.
    Each pixel with depth z (along the optical axis, which is horizontal here) lies z ahead and (cx - u) z / fx to the left."""
    z = depth[vs, us]
    ok = np.isfinite(z)
    if not ok.any():
        return None
    z, us = z[ok], us[ok]
    dist = np.hypot(z, (K[0, 2] - us) * z / K[0, 0])
    i = int(np.argmax(dist))
    return float(dist[i]), int(us[i])


def marker_range(vs, us, depth, K, radius=R_MARKER):
    """Horizontal distance from the camera to the centre of the disc, or None if no blob pixel has a depth.
    The farthest point of a disc from any point outside it is on the line through the centre, at distance d + radius, and
    that point stays in view until the camera is about 0.20 m from the centre (the disc's top is 0.02 m above the floor, so
    the camera is 0.23 m above it and the bottom row meets it 0.60 m ahead), long after the near half of the disc has left
    the bottom of the image. So d = (farthest distance) - radius. The maximum, not a percentile: dropping the top 2 % of
    pixels removed the far rim and read 4 to 8 cm short (synthetic views as in test_seek.py, 1 to 3.75 m); 7 mm depth noise
    moves the maximum by about 1 cm."""
    fp = far_pixel(vs, us, depth, K)
    return None if fp is None else fp[0] - radius


def range_is_cut(vs, us, depth, K, width, tol=0.03):
    """True when the region's largest distance is reached, within tol metres, in the first or last image column. Then the
    far rim is outside the image and the range is only a lower bound (0.305 m read for a true 0.387 m in one run). Testing
    the column of the single farthest pixel is not enough: near the side the distance changes by under a millimetre over ten
    columns, so 7 mm of depth noise (and the pixel grid) puts that pixel a few columns inside the side (0.688 m read for a
    true 0.723 m). tol = 0.03 m is about four noise sigmas; it still misses about 1 % of noisy cut views, so command() does
    not rely on it to avoid stopping on a cut range (it never stops while the marker is off centre). A region that merely
    touches a side is fine: centred at 0.75 m the near chord of the disc reaches the image sides at about 0.6 m while the
    far rim, 1.1 m away, is mid-image."""
    z = depth[vs, us]
    ok = np.isfinite(z)
    if not ok.any():
        return False
    z, us = z[ok], us[ok]
    dist = np.hypot(z, (K[0, 2] - us) * z / K[0, 0])
    side = (us == 0) | (us == width - 1)
    return bool(side.any()) and float(dist[side].max()) >= float(dist.max()) - tol


def command(b, rng, stop=0.5, k_w=1.0, k_v=0.4, v_max=0.3, w_max=0.5, v_min=0.08, turn_first=0.25, cut=False):
    """(v, w, done) for bearing b (rad) and range rng (m). Turn on the spot while the marker is more than turn_first rad off
    centre (and do not stop then either), otherwise walk with a speed proportional to the distance still to go and keep
    steering it to the centre.
    cut: range_is_cut(), the far rim is outside the image and rng is only a lower bound: turn towards the marker, at least
    0.2 rad/s, and never walk or stop on that range."""
    w = max(-w_max, min(w_max, k_w * b))
    if cut:
        return 0.0, math.copysign(max(0.2, abs(w)), b), False
    # Before the stop test: a region cut by the image side is always more than 0.37 rad off centre (sweep minimum
    # 0.374 rad, results/cut_sweep.txt), so its short range can never stop the robot.
    if abs(b) > turn_first:
        return 0.0, w, False
    if rng <= stop:
        return 0.0, 0.0, True
    return max(v_min, min(v_max, k_v * (rng - stop))), w, False
