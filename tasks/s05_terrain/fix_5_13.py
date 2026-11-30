"""5.13 method: a crawl whose body shift is sized to the friction available, on a foot whose rolling resistance is that of a
rubber ball (MuJoCo rolling friction is a length: torque limit = coefficient x normal force).

shift_time: the body (mass M) accelerates over the stance feet; the ground must supply M a. The minimum-jerk shift of
distance d in time T has peak acceleration (10 sqrt(3) / 3) d / T^2 = 5.77 d / T^2. Keep that force within a fraction kappa of
the friction left over after holding the weight on the slope, M g (mu - tan(theta)):  T >= sqrt(5.77 d / (kappa g (mu - tan theta))).
rolling_length: rolling resistance torque = Crr * r * N for a rubber ball on a hard floor (Crr about 0.014), so the coefficient
is Crr r = 0.014 x 0.022 m = 0.3 mm; the MJCF value 10 mm (kept for the other tasks) is the 45 % of the radius."""
import numpy as np
import lib as G
import run as R

D_SHIFT, KAPPA = 0.09, 0.25            # largest CoM shift per crawl step (m; 87 mm, 10 deg crawl, README 5.13), share of the spare friction
CRR, T_MIN, T_MAX = 0.014, 0.6, 2.4


def shift_time(mu, slope_deg=0.0):
    spare = mu - np.tan(np.deg2rad(slope_deg))
    return float(np.clip(np.sqrt(5.77 * D_SHIFT / (KAPPA * 9.81 * spare)), T_MIN, T_MAX)) if spare > 0 else T_MAX


def rolling_length():
    return CRR * G.R_FOOT


def walk(scene, x_goal, mu, slope_deg=0.0):
    """run.walk (crawl) with shift_time(mu) and the rubber rolling coefficient on the low-friction terrain (geoms of priority 2)."""
    try:
        m, d, pose, terrain = G.spawn(scene)
    except G.Rejected as e:
        return dict(completed=False, outcome=f'rejected at spawn: {e.reason}'), None, [], None
    m.geom_friction[m.geom_priority == 2, 2] = rolling_length()
    n0 = len(pose._log)
    events, outcome = G.crawl(pose, x_goal, **{**R.GAIT, 'T': (shift_time(mu, slope_deg), *R.GAIT['T'][1:])})
    log = pose.log(n0)
    return R.walk_metrics(pose, log, events, outcome), log, events, pose
