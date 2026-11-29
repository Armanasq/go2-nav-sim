"""Checks for three small pieces: the height-band startup warning (lidar_odom.py), AMCL's half-cell map copy
(half_cell_map.py) and the nav.launch.py parameter rewrite that points AMCL at it."""
import importlib.util, pathlib, sys
import pytest
import yaml

pytest.importorskip('rclpy')                                    # the scripts are ROS nodes; the functions tested need no graph
PKG = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / 'scripts'))
from lidar_odom import band_warning  # noqa: E402
from half_cell_map import half_cell_shifted  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402


@pytest.mark.parametrize('trunk_z, min_h, ok', [
    (0.225, 0.09, True),      # sim legs, estimation legs (trunk_tf.py, foot_radius 0.02)
    (0.426, 0.30, True),      # sim champ, estimation champ (CHAMP's constant)
    (0.426, 0.09, False),     # sim champ, estimation legs: band edge 0.12 m under the floor
    (0.225, 0.30, False),     # sim legs, estimation champ: band edge 0.30 m up
])
def test_band_warning_catches_a_base_tf_mismatch(trunk_z, min_h, ok):
    assert (band_warning(trunk_z, min_h) is None) == ok


def test_half_cell_shift_moves_only_the_origin():
    m = OccupancyGrid(); m.info.resolution = 0.025; m.info.width, m.info.height = 4, 3
    m.info.origin.position.x, m.info.origin.position.y = -6.5, -5.5; m.data = list(range(12))
    s = half_cell_shifted(m)
    assert (s.info.origin.position.x, s.info.origin.position.y) == pytest.approx((-6.4875, -5.4875))
    assert list(s.data) == list(m.data) and s.info.width == 4 and m.info.origin.position.x == -6.5   # input untouched
    # AMCL's index of a point, MAP_GXWX: floor((x - origin)/res + 0.5). On the shifted copy the centre of map_server's
    # cell i, origin + (i + 1/2) res, lands in the middle of AMCL's cell i instead of on its border with cell i + 1.
    i, x = 2, -6.5 + 2.5 * 0.025
    assert (x - s.info.origin.position.x) / 0.025 + 0.5 == pytest.approx(i + 0.5)
    assert (x - m.info.origin.position.x) / 0.025 + 0.5 == pytest.approx(i + 1.0)


def test_nav_launch_points_only_amcl_at_its_own_map():
    spec = importlib.util.spec_from_file_location('nav', PKG / 'launch/nav.launch.py')
    assert spec is not None and spec.loader is not None
    nav = importlib.util.module_from_spec(spec); spec.loader.exec_module(nav)
    P = yaml.safe_load((PKG / 'config/nav2_params.yaml').read_text())
    Q = nav.amcl_on_own_map(P)
    assert Q['amcl']['ros__parameters']['map_topic'] == 'amcl_map'
    assert P['amcl']['ros__parameters'].get('map_topic', 'map') == 'map'      # the input is not modified
    Q['amcl']['ros__parameters'].pop('map_topic'); P['amcl']['ros__parameters'].pop('map_topic', None)
    assert Q == P                                                # nothing else changed
