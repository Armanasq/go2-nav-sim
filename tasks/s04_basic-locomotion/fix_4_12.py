"""4.12 walk a curve: the command (vx, wz) is rescaled by the speed and yaw-rate gains measured on this robot, in this session.

The trot walks slower than commanded (4.14: 0.185 m/s at 0.2), so (vx, wz) = (0.2, 0.3) draws a circle smaller than
r = vx / wz. achieved() measures what the walk really did over the quarter circle from the displacement between its two ends
(the chord of the arc, so the foot-by-foot wiggle does not count as distance travelled). calibrate() walks the curve,
rescales the command by wanted / achieved and walks it again (fixed-point iteration).

Both gains are rescaled, each from the mean of n runs: one run scatters by about 0.005 m/s and 0.006 rad/s. The yaw rate rises
by about 0.004 rad/s when vx goes from 0.2 to 0.226 (first round: 0.296-0.302 rad/s; walks at the corrected speed with wz left
alone: 0.303 rad/s on average, +3.9 deg at the end of the quarter circle), so wz has to be measured at the corrected speed,
which is why there are two rounds."""
import math
import numpy as np

V, W = 0.2, 0.3
T = (math.pi / 2) / W
RAD = V / W


def achieved(run, T=T):
    """(v, w) of the walk over [pre, pre + T]: w = heading change / T, r = chord / (2 sin(dpsi / 2)), v = r w."""
    m = (run['t'] >= run['pre']) & (run['t'] <= run['pre'] + T)
    x, y, yaw = run['x'][m], run['y'][m], run['yaw'][m]
    dpsi = float(yaw[-1] - yaw[0])
    r = float(np.hypot(x[-1] - x[0], y[-1] - y[0]) / (2 * math.sin(dpsi / 2)))
    return r * dpsi / T, dpsi / T


def calibrate(drive, rounds=2, n=5, tag='4.12_cal', v=V, w=W):
    """Command (v, w) that achieves (V, W): each round walks n quarter circles at the current command and rescales (vx, wz) by the
    mean achieved gains."""
    hist = []
    for k in range(rounds):
        got = [achieved(drive(f'{tag}{k}_{i}', [(T, v, 0, w)])) for i in range(n)]
        va, wa = (float(np.mean(c)) for c in zip(*got))
        hist.append(dict(cmd_v=v, cmd_w=w, v_achieved=va, w_achieved=wa))
        v, w = v * V / va, w * W / wa
    return v, w, hist


def write_params(path, v, w, hist):
    path.write_text(f"# written by fix_4_12.calibrate: command that walks the quarter circle v = {V} m/s, w = {W} rad/s\n"
                    f"vx: {v:.4f}\nwz: {w:.4f}\nrounds: {len(hist)}\n")
