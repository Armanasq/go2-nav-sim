"""FR10 helper: the FR08 side-to-stand skill with its keyframes and lying posture as arguments, and the FR09 mirror as a flag.

FR08 (read only) puts its roll keyframe at 2.719 rad on a calf whose range ends at 2.7227 rad and lies down in a posture whose
calf sits 0.073 rad from the same end, so the limp calf sags into the stop when the weight comes on. FR10 must report no joint within
0.01 rad of a range limit, so the roll and the lying posture are arguments here and the task passes versions with a margin.
Same state machine as FR08: ROLL (two keyframes, PD), WAIT (IMU: belly down and still), LIE (quintic to q_lie), STAND (module 07 'pdg')."""
import importlib.util
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
sys.path.insert(0, str(HERE))
import motionlab as ml  # noqa: E402
import sim  # noqa: E402


def _load(name):
    sp = importlib.util.spec_from_file_location(f'fr10side_{name}', HERE / f'task_{name}.py')
    mod = importlib.util.module_from_spec(sp); sp.loader.exec_module(mod)
    return mod


F8, F9 = _load('FR08'), _load('FR09')


def roll_traj(q0, lower, upper, mirror, t_key=F8.T_KEY):
    """ROLL reference from q0: FR08's two keyframes for a left-side start; for a right-side start the mirror image (as FR09)."""
    f1, f2 = (F8.frame(lower[k], upper[k]) for k in ('f1', 'f2'))
    if not mirror:
        return ml.keyframes(q0, [(f1, t_key[0]), (f2, t_key[1])], None, 'quintic', stance=(False,) * 4)
    left = ml.keyframes(F9.mirror_q(q0), [(f1, t_key[0]), (f2, t_key[1])], None, 'quintic', stance=(False,) * 4)
    return ml.mirror(left)


def make_ctrl_factory(lower, upper, q_lie, mirror, st):
    """controller(m, ref) -> ctrl(m, d), logging (t, phase) into st['phase_log'] (t from the first call)."""
    kp, kd = F8.KP, F8.KD

    def controller(m, ref):
        pdg = ml.joint_pdg(kp, kd)
        S_ = dict(t0=None, phase='ROLL', t_ph=0.0, roll=None, up=None, hold=None, t_up=0.0)

        def go(phase, d):
            S_['phase'], S_['t_ph'] = phase, d.time
            st['phase_log'].append((float(d.time - S_['t0']), phase))

        def ctrl(m, d):
            if S_['t0'] is None:
                S_['t0'] = S_['t_ph'] = d.time
                S_['roll'] = roll_traj(d.qpos[7:].copy(), lower, upper, mirror)
                st['phase_log'].append((0.0, 'ROLL'))
            ph, tp = S_['phase'], d.time - S_['t_ph']
            gyro, acc = F8.imu(m, d)
            if ph == 'ROLL':
                q, qd, _ = S_['roll'](min(tp, S_['roll'].duration))
                if tp >= S_['roll'].duration:
                    go('WAIT', d)
                return F8._pd(d, q, qd, F8.KP_ROLL, F8.KD_ROLL)
            if ph == 'WAIT':
                q = S_['roll'].q[-1]
                belly = acc[2] / max(np.linalg.norm(acc), 1e-9) > F8.BELLY_DOWN_COS and np.linalg.norm(gyro) < F8.STILL_W
                if belly:
                    q0 = d.qpos[7:].copy()
                    S_['up'] = ml.interpolate(q0, q_lie, F8.T_LIE).then(ml.interpolate(q_lie, sim.Q_STAND, F8.T_STAND))
                    S_['t_up'] = d.time
                    go('LIE', d)
                elif tp > F8.WAIT_MAX_S:
                    st['reason'] = 'roll failed: no belly-down posture seen by the IMU'
                    S_['hold'] = d.qpos[7:].copy(); go('FAILED', d)
                return F8._pd(d, q, np.zeros(12), F8.KP_ROLL, F8.KD_ROLL)
            if ph == 'FAILED':
                return F8._pd(d, S_['hold'], np.zeros(12), kp, kd)
            tu = d.time - S_['t_up']
            q, qd, qdd = S_['up'](tu)
            if ph == 'LIE' and tu >= F8.T_LIE:
                go('STAND', d)
            if ph == 'LIE':
                return F8._pd(d, q, qd, kp, kd)
            return pdg(m, lambda d: (q, qd, qdd, np.ones(4, bool)))(m, d)
        return ctrl
    return controller
