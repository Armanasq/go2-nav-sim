"""7.01: the zero-rate update and the scale factor the gyro integral uses. Pure numpy; `python3 fix_7_01.py` runs its self-check."""
import numpy as np

# Simulated gyro z / true yaw rate during a steady turn of 0.5 rad/s: mean 1.00266, std 0.00106 over 18 turns of 9 fresh simulators
# (each turn measured from 0.3 s after its start to its end against the /odom_gt yaw change). Held fixed, like a rate-table calibration.
GYRO_SCALE = 1.00266


def zero_rate_update(t, w, thr=0.08, win=0.5):
    """z rate with the stationary stretches set to zero. A sample is stationary when every |w| in the trailing win seconds is
    below thr rad/s (causal: only samples up to t are used). Returns the rate to integrate."""
    t, w = np.asarray(t, float), np.asarray(w, float)
    lo = np.searchsorted(t, t - win, side='right')
    c = np.concatenate([[0], np.cumsum(np.abs(w) >= thr)])
    return np.where(c[np.arange(len(t)) + 1] - c[lo] == 0, 0.0, w)


def heading_rate(t, w):
    """Yaw rate to integrate: stationary stretches zeroed, the rest divided by the calibrated gyro scale factor."""
    return zero_rate_update(t, w) / GYRO_SCALE


if __name__ == '__main__':
    t = np.arange(0, 10, 0.01); w = np.full_like(t, -0.008); w[(t >= 2) & (t < 6)] = 0.5     # 4 s turn at 0.5 rad/s, offset while standing
    r = zero_rate_update(t, w)
    assert np.all(r[t < 2] == 0) and np.all(r[(t >= 2) & (t < 6)] == 0.5)                      # stand zeroed, turn untouched
    assert np.all(r[t >= 6.6] == 0) and np.all(r[(t >= 6.01) & (t < 6.4)] == -0.008)              # 0.5 s of lag after the turn ends
    assert np.allclose(heading_rate(t, w)[(t >= 2) & (t < 6)], 0.5 / GYRO_SCALE)                   # turn rate divided by the scale factor
    print('ok')
