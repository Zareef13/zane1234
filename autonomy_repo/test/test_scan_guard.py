"""Check that local scan protection leaves usable motion in a narrow lane."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from scan_guard import limit_motion


def test_slow_then_stop_for_a_wall_ahead():
    assert 0.0 < limit_motion(np.array([[0.19, 0.0]]), 0.15, 0.0, 0.125)[0] < 0.15
    assert limit_motion(np.array([[0.135, 0.0]]), 0.15, 0.0, 0.125)[0] == 0.0


def test_close_parallel_wall_allows_straight_motion_and_turning_in_place():
    wall = np.column_stack((np.linspace(-0.2, 0.3, 31), np.full(31, 0.12)))
    assert limit_motion(wall, 0.15, 0.0, 0.125) == (0.15, 0.0)
    assert limit_motion(wall, 0.0, 0.4, 0.125) == (0.0, 0.4)


def test_added_clearance_stops_an_approach_and_allows_parallel_motion():
    close_ahead = np.array([[0.155, 0.0]])
    assert limit_motion(close_ahead, 0.15, 0.0, 0.145)[0] == 0.0
    wall = np.column_stack((np.linspace(-0.23, 0.30, 54), np.full(54, 0.142)))
    assert limit_motion(wall, 0.15, 0.0, 0.145) == (0.15, 0.0)


def test_turning_towards_a_wall_has_a_different_limit_from_turning_away():
    wall = np.column_stack((np.linspace(-0.2, 0.3, 31), np.full(31, 0.13)))
    assert limit_motion(wall, 0.15, -0.4, 0.125) == (0.15, -0.4)
    assert limit_motion(wall, 0.15, 0.4, 0.125)[0] < 0.15


def test_in_place_turn_checks_the_rear_corner_near_a_wall():
    wall_return = np.array([[-0.108, 0.054]])
    assert limit_motion(wall_return, 0.0, -0.4, 0.125) == (0.0, -0.4)
    assert limit_motion(wall_return, 0.0, 0.4, 0.125)[1] < 0.4
