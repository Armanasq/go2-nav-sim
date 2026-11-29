"""Tests for seek.py on synthetic images: a red disc on a flat floor seen by a pinhole camera like the Go2's."""
import math
import numpy as np
import seek

W, H, F, CAM_H = 640, 360, 467.74, 0.25          # image size, focal length (px) and camera height (m) as in the simulation
K = np.array([[F, 0, 320.5], [0, F, 180.5], [0, 0, 1]])


def floor_view(cx_m, cy_m, radius=0.4, cam_h=CAM_H):
    """RGB and depth of a flat grey floor with a red disc centred cx_m ahead and cy_m to the left of the camera, cam_h above it."""
    v, u = np.mgrid[0:H, 0:W].astype(float)
    down = (v - K[1, 2]) / F                       # tan of the angle below the optical axis
    with np.errstate(divide='ignore', invalid='ignore'):
        z = np.where(down > 0, cam_h / down, np.inf)  # depth along the optical axis of the floor point in each pixel
    left = (K[0, 2] - u) * z / F
    rgb = np.full((H, W, 3), 60, np.uint8)
    rgb[np.hypot(z - cx_m, left - cy_m) <= radius] = (255, 80, 54)
    return rgb, z.astype(np.float32)


def test_mask_keeps_marker_red_and_drops_brick_red():
    # the marker's median colour, the most saturated red brick pixel in results/frames/at_A.npz, the brightest brick pixel
    # with saturation >= 150 in results/frames/bricks.npz, orange, the floor
    px = np.array([[[255, 80, 54], [115, 60, 40], [142, 81, 58], [255, 140, 0], [60, 60, 60]]], np.uint8)
    assert seek.red_mask(px).tolist() == [[True, False, False, False, False]]


def test_largest_blob_ignores_specks():
    m = np.zeros((50, 50), bool); m[10:20, 10:20] = True; m[40, 40] = True
    vs, us = seek.largest_blob(m)
    assert len(us) == 100 and us.min() == 10
    assert seek.largest_blob(np.zeros((5, 5), bool)) is None


def test_bearing_sign_and_size():
    assert seek.bearing(320.5, 320.5, F) == 0
    assert seek.bearing(0, 320.5, F) > 0                      # left edge of the image is to the left
    assert math.isclose(seek.bearing(320.5 - F, 320.5, F), math.pi / 4)


def test_range_and_bearing_of_a_disc_ahead_and_to_the_side():
    for x, y in [(3.0, 0.0), (2.0, 0.6), (1.5, -0.3)]:
        rgb, depth = floor_view(x, y)
        vs, us = seek.largest_blob(seek.red_mask(rgb))
        assert abs(seek.marker_range(vs, us, depth, K) - math.hypot(x, y)) < 0.03
        assert abs(seek.bearing(us.mean(), K[0, 2], F) - math.atan2(y, x)) < 0.05


def test_range_when_the_near_half_is_below_the_image():
    rgb, depth = floor_view(0.5, 0.0)              # floor is visible from 0.66 m, the disc spans 0.1 to 0.9 m
    vs, us = seek.largest_blob(seek.red_mask(rgb))
    assert vs.max() == H - 1                        # cut by the bottom of the image
    assert abs(seek.marker_range(vs, us, depth, K) - 0.5) < 0.02


def test_command_turns_first_then_walks_and_stops():
    v, w, done = seek.command(0.8, 3.0)
    assert v == 0 and w == 0.5 and not done
    v, w, done = seek.command(-0.1, 3.0)
    assert v == 0.3 and math.isclose(w, -0.1) and not done
    v, w, done = seek.command(0.0, 0.55)
    assert v == 0.08 and not done                   # v_min: the last centimetres do not take forever
    assert seek.command(0.0, 0.49) == (0.0, 0.0, True)


def test_command_never_stops_on_a_region_cut_by_the_image_side():
    assert seek.command(0.4, 0.3) == (0.0, 0.4, False)                 # off centre: turn, even inside the stop distance
    assert seek.command(0.5, 0.3, cut=True) == (0.0, 0.5, False)       # reads inside the stop distance: turn, do not stop
    assert seek.command(-0.1, 2.0, cut=True) == (0.0, -0.2, False)     # small bearing: still turn, at least 0.2 rad/s


def test_region_at_the_image_side_reads_short():
    rgb, depth = floor_view(0.45, -0.6)            # disc 0.75 m away, 53 deg to the right: only its edge is in view
    vs, us = seek.largest_blob(seek.red_mask(rgb))
    assert us.max() == W - 1                        # cut by the right side of the image
    assert seek.marker_range(vs, us, depth, K) < math.hypot(0.45, -0.6) - 0.05
    assert seek.range_is_cut(vs, us, depth, K, W)                  # the farthest pixel is in the last column


def test_centred_disc_touching_the_sides_is_not_cut():
    # 0.23 m: the camera height above the disc's top face in the simulation. Bottom row meets it 0.60 m ahead, where the
    # near chord of a disc 0.72 m ahead and 5 cm to the left spans more than the image width; the far rim is mid-image
    rgb, depth = floor_view(0.72, 0.05, cam_h=0.23)
    vs, us = seek.largest_blob(seek.red_mask(rgb))
    assert us.min() == 0                                           # touches the left side ...
    assert not seek.range_is_cut(vs, us, depth, K, W)             # ... but the range is the real one
    assert abs(seek.marker_range(vs, us, depth, K) - math.hypot(0.72, 0.05)) < 0.02


def test_cut_region_is_flagged_with_depth_noise():
    # the same 0.75 m, 53 deg view with the simulated camera's 7 mm Gaussian depth noise: the farthest pixel often lands a
    # few columns inside the side (2 of 6 stops in Gazebo), but the side column's distance is still within noise of it
    rng = np.random.default_rng(0)
    missed = 0
    for d, b in [(0.75, -53), (0.9, -40), (0.6, -45)]:             # the 0.9 m view is cut by 1.8 cm, the others by 3 to 12 cm
        rgb, depth = floor_view(d * math.cos(math.radians(b)), d * math.sin(math.radians(b)), cam_h=0.23)
        vs, us = seek.largest_blob(seek.red_mask(rgb))
        assert seek.marker_range(vs, us, depth, K) < d - 0.01       # really cut, even without noise
        inside = 0
        for _ in range(30):
            noisy = depth + rng.normal(0, 0.007, depth.shape).astype(np.float32)
            inside += seek.far_pixel(vs, us, noisy, K)[1] != W - 1
            cut = seek.range_is_cut(vs, us, noisy, K, W)
            missed += not cut
            bear, rng_ = seek.bearing(us.mean(), K[0, 2], F), seek.marker_range(vs, us, noisy, K)
            assert not seek.command(bear, rng_, stop=0.7, cut=cut)[2], (d, b)    # never stops on the short range
        assert inside > 10                                          # the old test (farthest pixel in the last column) misses
    assert missed <= 3                                              # of 90 noisy views


def test_centred_disc_touching_the_sides_is_not_cut_with_depth_noise():
    rgb, depth = floor_view(0.72, 0.05, cam_h=0.23)
    vs, us = seek.largest_blob(seek.red_mask(rgb))
    rng = np.random.default_rng(1)
    for _ in range(50):
        noisy = depth + rng.normal(0, 0.007, depth.shape).astype(np.float32)
        assert not seek.range_is_cut(vs, us, noisy, K, W)
