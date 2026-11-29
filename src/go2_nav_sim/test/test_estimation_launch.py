"""The launch arguments of estimation.launch.py decide what the EKF fuses; check each mode hands it what the comments say."""
import importlib.util, pathlib
import pytest
import yaml
pytest.importorskip('ament_index_python', reason='the launch file imports ROS 2; run with ROS sourced (source env.sh)')
pytest.importorskip('launch', reason='the launch file imports ROS 2 launch; run with ROS sourced (source env.sh)')

PKG = pathlib.Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('estimation', PKG / 'launch/estimation.launch.py'); assert spec is not None and spec.loader is not None; est = importlib.util.module_from_spec(spec); spec.loader.exec_module(est)
ORDER = 'x y z roll pitch yaw vx vy vz vroll vpitch vyaw ax ay az'.split()       # robot_localization's state order
EKF: dict = yaml.safe_load((PKG / 'config/ekf.yaml').read_text())['odom_ekf']['ros__parameters']  # type: ignore[index]  # PyYAML has no stubs
fused = lambda cfg: {n for n, on in zip(ORDER, cfg) if on}


def test_lidar_mode_is_ekf_yaml_lidar_x_y_yaw_and_the_imu_yaw_rate():
    odom, ekf = est.overrides('lidar', False, 0.0)
    assert ekf == {} and 'yaw_variance' not in odom                   # ekf.yaml and the lidar_odom default as they are
    assert fused(EKF['odom0_config']) == {'x', 'y', 'yaw'} and fused(EKF['imu0_config']) == {'vyaw'}
    assert est.EKF_YAW == 'lidar'


def test_lidar_yaw_variance_default_is_usable():
    src = (PKG / 'scripts/lidar_odom.py').read_text()
    var = float(src.split("P('yaw_variance', ")[1].split(')')[0])
    assert 0 < var < 1e-2                                              # below (5.7 deg)^2, so the EKF does use it


def test_imu_mode_drops_the_lidar_yaw():
    odom, ekf = est.overrides('imu', False, 0.0)
    assert fused(ekf['odom0_config']) == {'x', 'y'} and 'imu0_config' not in ekf      # the IMU rate stays fused
    assert odom['yaw_variance'] >= 1e2


def test_gyro_bias_switches_the_imu_topic_in_both_modes():
    for mode in ('imu', 'lidar'):
        assert est.overrides(mode, True, 0.0)[1]['imu0'] == 'imu/corrected'
        assert est.overrides(mode, False, 0.005)[1]['imu0'] == 'imu/corrected'
