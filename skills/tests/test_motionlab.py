"""Acceptance tests of the motion laboratory: interpolation maths, Cartesian paths through module 04 IK, mirroring, blending,
pause/resume, the feasibility checker (one rejection per check kind), the held-out protocol, the registry, and one short
simulated run of each runner path (success, cancel + recover, safety abort, CoM shift + foot lift, a timed gait)."""
import json

import numpy as np
import pytest

import motionlab as ml
import sim
from motionlab.protocol import ProtocolError


@pytest.fixture(scope='module')
def standing():
    m, d = sim.load(); sim.place_on_ground(m, d)
    return m, d, ml.capture(m, d)


# ---- interpolation and time scaling --------------------------------------------------------------------------------------

@pytest.mark.parametrize('kind', ['cubic', 'quintic'])
def test_scaling_boundary_conditions_and_derivatives(kind):
    s, s1, s2, s3 = ml.scaling(kind, np.array([0.0, 1.0]))
    assert np.allclose(s, [0, 1]) and np.allclose(s1, 0)
    if kind == 'quintic':
        assert np.allclose(s2, 0)
    x = np.linspace(0.01, 0.99, 99); h = 1e-6
    for k, (a, b) in enumerate(zip(ml.scaling(kind, x)[:3], ml.scaling(kind, x)[1:])):
        fd = (ml.scaling(kind, x + h)[k] - ml.scaling(kind, x - h)[k]) / (2 * h)
        assert np.allclose(fd, b, atol=1e-5)
    p1, p2 = ml.trajectory.PEAK[kind]
    xx = np.linspace(0, 1, 100001)
    assert np.isclose(ml.scaling(kind, xx)[1].max(), p1, rtol=1e-6)
    assert np.isclose(np.abs(ml.scaling(kind, xx)[2]).max(), p2, rtol=1e-4)


def test_closed_forms_solve_the_boundary_value_problems():
    """Coefficients of s(tau) = sum a_k tau^k from the boundary conditions (README derivation) equal the closed forms."""
    row = lambda tau, der, n: [np.prod(range(k - der + 1, k + 1)) * tau ** (k - der) if k >= der else 0 for k in range(n)]  # noqa: E731
    A3 = np.array([row(0, 0, 4), row(1, 0, 4), row(0, 1, 4), row(1, 1, 4)], float)
    assert np.allclose(np.linalg.solve(A3, [0, 1, 0, 0]), [0, 0, 3, -2])
    A5 = np.array([row(t, k, 6) for k in range(3) for t in (0, 1)], float)
    assert np.allclose(np.linalg.solve(A5, [0, 1, 0, 0, 0, 0]), [0, 0, 0, 10, -15, 6])


def test_interpolation_time_scaling_and_min_duration():
    q0, q1 = sim.Q_STAND, np.tile([0.0, 1.25, -2.5], 4)
    a = ml.interpolate(q0, q1, 1.0)
    assert np.allclose(a.q[0], q0) and np.allclose(a.q[-1], q1) and np.allclose(a.qd[[0, -1]], 0)
    b = a.scaled(2.0)
    assert np.isclose(b.duration, 2.0)
    assert np.isclose(np.abs(b.qd).max(), np.abs(a.qd).max() / 2, rtol=1e-3)
    assert np.isclose(np.abs(b.qdd).max(), np.abs(a.qdd).max() / 4, rtol=1e-2)
    lim = np.tile(ml.feasibility.QD_MAX, 4)
    T = ml.min_duration(q1 - q0, lim)
    assert np.isclose((np.abs(ml.interpolate(q0, q1, T).qd) / lim).max(), 1.0, rtol=1e-3)


def test_keyframes_roundtrip_and_edit(tmp_path):
    frames = dict(stand=sim.Q_STAND, crouch=ml.edit(sim.Q_STAND, 'FL', 'calf', -2.4))
    assert frames['crouch'][2] == -2.4 and frames['crouch'][5] == sim.Q_STAND[5]
    ml.save_keyframes(tmp_path / 'k.json', frames)
    back = ml.load_keyframes(tmp_path / 'k.json')
    assert all(np.allclose(back[k], frames[k]) for k in frames)
    tr = ml.keyframes(sim.Q_STAND, [('crouch', 0.5), ('crouch', 0.2), ('stand', 0.5)], back)
    assert np.isclose(tr.duration, 1.2) and np.allclose(tr.q[-1], sim.Q_STAND)
    (tmp_path / 'bad.json').write_text(json.dumps(dict(frames=dict(x=[0.0] * 11))))
    with pytest.raises(ValueError):
        ml.load_keyframes(tmp_path / 'bad.json')


# ---- Cartesian, mirror, blend, player ------------------------------------------------------------------------------------

@pytest.mark.parametrize('make', [lambda f: ml.circle(f, 0.04), lambda f: ml.figure_eight(f, 0.04),
                                  lambda f: ml.heart(f, 0.08, u=(1, 0, 0)), lambda f: ml.line(f, f + [0.03, 0, 0.05]),
                                  lambda f: ml.parametric(lambda s: f + 0.02 * np.c_[np.sin(np.pi * s), 0 * s, 1 - np.cos(np.pi * s)])])
def test_foot_curve_through_ik(standing, make):
    m, d, q0 = standing
    L = ml.legs(m); f0 = L[0].fk(q0[:3]); c = make(f0)
    tr = ml.foot_paths(m, q0, {'FL': c}, 1.0)
    assert not tr.unreachable.any()
    err = max(np.linalg.norm(L[0].fk(q[:3]) - p) for q, p in zip(tr.q, tr.feet[:, 0]))
    assert err < 1e-9
    assert np.allclose(tr.q[:, 3:], q0[3:])                                   # other legs hold
    assert np.allclose(c(np.array([0.0]))[0], f0)


def test_curve_must_start_at_the_foot(standing):
    m, d, q0 = standing
    with pytest.raises(ValueError):
        ml.foot_paths(m, q0, {'FL': ml.circle([0.2, 0.14, -0.2], 0.04)}, 1.0)


def test_mirror_is_the_sagittal_reflection(standing):
    m, d, q0 = standing
    L = ml.legs(m); f0 = L[0].fk(q0[:3])
    tr = ml.foot_paths(m, q0, {'FL': ml.figure_eight(f0, 0.04, u=(0, 1, 0))}, 1.0)
    mi = ml.mirror(tr)
    fl = np.array([L[0].fk(q[:3]) for q in tr.q]); fr = np.array([L[1].fk(q[3:6]) for q in mi.q])
    assert np.abs(fr - fl * [1, -1, 1]).max() < 1e-12
    assert (mi.stance == tr.stance[:, [1, 0, 3, 2]]).all()
    direct = ml.foot_paths(m, ml.mirror(tr).q[0], {'FR': ml.mirror_curve(ml.figure_eight(f0, 0.04, u=(0, 1, 0)))}, 1.0)
    assert np.abs(direct.q - mi.q).max() < 1e-9


def test_blend_is_continuous():
    q0, q1, q2 = sim.Q_STAND, np.tile([0.0, 1.1, -2.2], 4), np.tile([0.2, 0.9, -1.8], 4)
    a, b = ml.interpolate(q0, q1, 1.0), ml.interpolate(q1 + 0.05, q2, 1.0)    # b does not start where a ends
    c = ml.blend(a, b, 0.3)
    assert np.isclose(c.duration, 1.7)
    for x in (c.q, c.qd):
        assert np.abs(np.diff(x, axis=0)).max() < 0.05                        # no step at either seam
    assert np.allclose(c.q[-1], q2) and np.allclose(c.q[0], q0)
    assert np.abs(np.gradient(c.q, ml.DT, axis=0) - c.qd).max() < 0.05      # qd consistent with q


def test_player_pause_and_resume():
    tr = ml.interpolate(sim.Q_STAND, np.tile([0.0, 1.25, -2.5], 4), 1.0)
    p = ml.Player(tr, ramp=0.2)
    ts = np.arange(0, 2.0, ml.DT); Q, V = [], []
    for t in ts:
        if np.isclose(t, 0.3):
            p.pause(t)
        if np.isclose(t, 1.0):
            p.resume(t)
        q, qd, _ = p(t); Q.append(q); V.append(qd)
    Q, V = np.array(Q), np.array(V)
    held = (ts > 0.55) & (ts < 1.0)
    assert np.abs(Q[held] - Q[held][0]).max() < 1e-12 and np.abs(V[held]).max() < 1e-12
    assert np.abs(np.diff(V, axis=0)).max() < 0.05                            # velocity continuous through both ramps
    assert p.done and np.allclose(Q[-1], tr.q[-1])


# ---- feasibility ----------------------------------------------------------------------------------------------------------

def test_feasible_crouch_passes(standing):
    m, d, q0 = standing
    r = ml.check(m, d, ml.body_shift(m, q0, [([0, 0, -0.10], 1.2), ([0, 0, 0], 1.2)]))
    assert r['ok'], r['failures']
    assert r['worst']['stance_slip'] < 1e-6 and r['worst']['com_margin'] > 0.1


def _failed(r):
    return {f['check'] for f in r['failures']}


def test_each_check_rejects(standing):
    m, d, q0 = standing
    crouch = ml.body_shift(m, q0, [([0, 0, -0.10], 1.2), ([0, 0, 0], 1.2)])
    assert {'torque', 'grf'} <= _failed(ml.check(m, d, crouch.scaled(0.08)))                 # too fast
    assert {'joint_limit', 'body_ground'} <= _failed(ml.check(m, d, ml.interpolate(q0, np.tile([0.0, 1.4, -2.8], 4), 1.0)))
    q1 = q0.copy(); q1[0], q1[3] = -0.6, 0.6                                                    # hips inward: legs cross
    assert 'self_collision' in _failed(ml.check(m, d, ml.interpolate(q0, q1, 1.0, stance=(False, False, True, True))))
    f0 = ml.legs(m)[0].fk(q0[:3])
    lift = ml.foot_paths(m, q0, {'FL': ml.line(f0, f0 + [0, 0, 0.06])}, 0.5)                    # no CoM shift first
    assert _failed(ml.check(m, d, lift)) == {'com_margin'}
    held = lift.then(ml.hold(lift.q[-1], 0.3))                                                  # hold() default: FL "down" in the air
    assert 'touchdown' in _failed(ml.check(m, d, held))
    far = ml.foot_paths(m, q0, {'FL': ml.line(f0, f0 + [0, 0, -0.2])}, 0.5)
    r = ml.check(m, d, far)
    assert 'reachable' in _failed(r) and r['worst']['reachable'] > 0.05
    fast = ml.interpolate(q0, ml.edit(q0, 'FL', 'calf', -1.0), 0.05, stance=(False, True, True, True))
    assert 'joint_speed' in _failed(ml.check(m, d, fast))
    q_kf = q0 + np.r_[0.05, 0, 0, np.zeros(9)]                                                   # one hip only: feet must slide
    assert 'stance_slip' in _failed(ml.check(m, d, ml.interpolate(q0, q_kf, 1.0)))


# ---- protocol and registry -----------------------------------------------------------------------------------------------

ENTRY = dict(checks={'success_rate': {'min': 1.0}}, tuning_seeds=[0, 1], heldout_seeds=[100, 101], conditions={})


def test_seed_sets_must_be_disjoint(tmp_path):
    with pytest.raises(ProtocolError):
        ml.protocol._seeds(dict(ENTRY, heldout_seeds=[1, 2]))


def test_freeze_refuses_changed_thresholds(tmp_path):
    h = ml.freeze(tmp_path, 'X01', ENTRY)
    assert ml.freeze(tmp_path, 'X01', dict(ENTRY)) == h
    with pytest.raises(ProtocolError):
        ml.freeze(tmp_path, 'X01', dict(ENTRY, checks={'success_rate': {'min': 0.8}}))


def test_freeze_covers_the_task_file_and_needs_a_logged_change(tmp_path):
    task = tmp_path / 'task_X01.py'; task.write_text('SPEC = dict(wn=20.0)\n')
    h = ml.freeze(tmp_path, 'X01', ENTRY)
    task.write_text('SPEC = dict(wn=40.0)\n')                                     # spec tuned after the held-out run
    with pytest.raises(ProtocolError):
        ml.freeze(tmp_path, 'X01', ENTRY)
    lock = tmp_path / 'acceptance.lock.json'
    (tmp_path / 'results').mkdir(); (tmp_path / 'results' / 'X01.json').write_text(json.dumps({'acceptance_hash': h}))
    lock.write_text('{}')                                                           # deleting the lock entry does not reopen it
    with pytest.raises(ProtocolError):
        ml.freeze(tmp_path, 'X01', ENTRY)
    with pytest.raises(ProtocolError):                                              # a change must name this task and old hash
        ml.freeze(tmp_path, 'X01', ENTRY, [dict(id='X02', old_hash=h, reason='r'), dict(id='X01', old_hash='0' * 16, reason='r'),
                                           dict(id='X01', old_hash=h, reason=' ')])
    c = dict(id='X01', old_hash=h, reason='wn 20 -> 40: 6.7 mm height error at wn 20')
    h2 = ml.freeze(tmp_path, 'X01', ENTRY, [c])
    rec = json.loads(lock.read_text())['X01']
    assert h2 != h and rec['hash'] == h2 and rec['change'] == c
    task.write_text('SPEC = dict(wn=30.0)\n')                                     # the logged change is used up
    with pytest.raises(ProtocolError):
        ml.freeze(tmp_path, 'X01', ENTRY, [c])


def test_judge():
    checks, ok = ml.judge({'a': {'max': 1}, 'b': {'min': 2}, 'c': {'equals': 0}}, dict(a=1.0, b=1.0, c=0))
    assert not ok and checks['a']['passed'] and not checks['b']['passed'] and checks['c']['passed']
    assert not ml.judge({'missing': {'max': 1}}, {})[1]


def test_registry_saves_only_verified(tmp_path):
    spec = dict(name='tiny', kind='body', moves=[[[0, 0, -0.05], 0.5], [[0, 0, 0], 0.5]])
    with pytest.raises(ProtocolError):
        ml.save_skill(spec, dict(split='tuning', status='tuning-pass'), tmp_path)
    p = ml.save_skill(spec, dict(split='heldout', status='verified', measured={}), tmp_path)
    assert ml.load_skill('tiny', tmp_path) == json.loads(p.read_text())['spec']
    assert ml.build(ml.load_skill('tiny', tmp_path)).name == 'tiny'


# ---- runner (simulation) ------------------------------------------------------------------------------------------------

CROUCH = dict(name='crouch_and_rise', kind='body', moves=[[[0, 0, -0.10], 1.2], [[0, 0, -0.10], 0.3], [[0, 0, 0], 1.2]])


def test_run_skill_success():
    m, d, _ = ml.perturbed_start(0)
    r = ml.run_skill(m, d, ml.build(CROUCH))
    k = r['metrics']
    assert r['status'] == 'success' and not k['fell']
    assert k['joint_rms_error_rad'] < 0.02 and k['contact_consistency'] == 1.0 and k['foot_rms_error_m'] < 0.01
    assert 0.09 < k['base_z_start_m'] - k['base_z_min_m'] < 0.11


def test_cancel_then_recover():
    m, d, _ = ml.perturbed_start(1)
    rs = ml.sequence(m, d, [ml.build(CROUCH)], recover=ml.return_to_stand(), monitor=ml.at((0.8, 'cancel')))
    assert [r['status'] for r in rs] == ['cancelled', 'success']


def test_unsafe_motion_aborts_when_unchecked():
    m, d, q0 = ml.perturbed_start(2)
    deep = ml.Skill('deep', lambda m, d: ml.interpolate(d.qpos[7:].copy(), np.tile([0.0, 1.4, -2.72], 4), 0.8))
    assert ml.run_skill(m, d, deep)['status'] == 'infeasible'
    r = ml.run_skill(m, d, deep, feasibility=False)
    assert r['status'] == 'aborted' and r['reason'] == 'body touched the floor'


def _lift_fl(m, d, h=0.04, T=0.8):
    """FL up h and down again from the measured posture; the hold keeps FL in swing (stance passed explicitly)."""
    q = d.qpos[7:19].copy(); f = ml.legs(m)[0].fk(q[:3])
    up = ml.foot_paths(m, q, {'FL': ml.line(f, f + [0, 0, h])}, T)
    down = ml.foot_paths(m, up.q[-1], {'FL': ml.line(f + [0, 0, h], f)}, T)
    return up.then(ml.hold(up.q[-1], 0.5, (False, True, True, True))).then(down).then(ml.hold(down.q[-1], 0.3))


def test_single_foot_lift_needs_com_shift():
    m, d, _ = ml.perturbed_start(0)
    lift = ml.Skill('lift_FL', _lift_fl)
    r = ml.run_skill(m, d, lift)
    assert r['status'] == 'infeasible' and r['reason'] == 'com_margin'
    rs = ml.sequence(m, d, [ml.com_shift('FL'), lift, ml.return_to_stand()])
    assert [r['status'] for r in rs] == ['success'] * 3 and not any(r['metrics']['fell'] for r in rs)
    k = rs[1]['metrics']
    assert rs[1]['feasibility']['worst']['com_margin'] > 0.02 and k['contact_consistency'] > 0.99
    assert k['max_foot_slip_m'] < 0.005 and k['foot_rms_error_m'] < 0.01


def test_locomotion_timed_skill():
    m, d, _ = ml.perturbed_start(0)
    r = ml.run_skill(m, d, ml.Skill('trot', None, ml.locomotion('trot', (0.2, 0, 0)), duration=3.0))
    k = r['metrics']
    assert r['status'] == 'success' and not k['fell'] and r['log']['base'][-1, 0] - r['log']['base'][0, 0] > 0.3
    assert all(k[x] is None for x in ('joint_rms_error_rad', 'jerk_rms_rad_s3', 'max_foot_slip_m', 'contact_consistency'))


def test_library_skills_rebuild():
    for p in ml.protocol.LIBRARY.glob('*.json'):
        saved = json.loads(p.read_text())
        assert saved['evidence']['measured'] and ml.build(saved['spec']).name == p.stem
