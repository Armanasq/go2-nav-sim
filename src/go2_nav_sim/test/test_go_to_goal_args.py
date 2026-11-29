"""go_to_goal.parse_args: goal coordinates and the --settle option in any order."""
import pathlib, sys
import pytest

pytest.importorskip('nav2_simple_commander')            # go_to_goal imports Nav2's Simple Commander; needs ROS sourced
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from go_to_goal import SETTLE, parse_args  # noqa: E402


def test_settle_is_taken_out_wherever_it_is():
    assert parse_args(['1', '2', '0.5', '--settle', '10']) == (['1', '2', '0.5'], 10)
    assert parse_args(['--settle', '3', '1', '2', '0.5']) == (['1', '2', '0.5'], 3)


def test_default_is_no_standing_updates():
    assert parse_args([]) == ([], SETTLE) and SETTLE == 0
