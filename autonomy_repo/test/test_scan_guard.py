"""Check that local scan protection leaves usable motion in a narrow lane."""

from pathlib import Path
import json
import math
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from scan_guard import footprint_distance, limit_motion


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


def test_turn_preserves_existing_small_body_gap_but_allows_escape():
    point = np.array([[-0.115, 0.06]])
    assert 0.0 < footprint_distance(point)[0] < .015
    assert limit_motion(point, 0.0, .4, .17)[1] < .4
    assert limit_motion(point, 0.0, -.4, .17) == (0.0, -.4)


def test_larger_scan_buffer_keeps_a_40cm_corridor_usable():
    x = np.linspace(-.4, .5, 100)
    walls = np.vstack((np.column_stack((x, np.full_like(x, .20))),
                       np.column_stack((x, np.full_like(x, -.20)))))
    assert limit_motion(walls, .15, 0.0, .17) == (.15, 0.0)
    assert limit_motion(walls, 0.0, .4, .17) == (0.0, .4)


def test_larger_scan_buffer_slows_before_old_buffer():
    point = np.array([[.23, 0.]])
    old_speed = limit_motion(point, .15, 0.0, .145)[0]
    new_speed = limit_motion(point, .15, 0.0, .17)[0]
    assert 0. < new_speed < old_speed


def test_recorded_lateral_fence_stall_allows_only_slow_body_clear_motion():
    fixture = Path(__file__).parent/'fixtures/lateral_fence_scan.json'
    points = np.array(json.loads(fixture.read_text())['points'])
    v, w = limit_motion(points, .15, 0., .17)
    assert 0. < v <= .05
    assert w == 0.
    stopping_distance = .28*v + v*v/(2*.5) + .015
    for x in np.linspace(0., stopping_distance, 80):
        assert footprint_distance(points-(x, 0.)).min() >= .04


def test_lateral_fallback_does_not_bypass_a_front_obstacle():
    fixture = Path(__file__).parent/'fixtures/lateral_fence_scan.json'
    points = np.array(json.loads(fixture.read_text())['points'])
    points = np.vstack((points, [.17, 0.]))
    assert limit_motion(points, .15, 0., .17) == (0., 0.)


def test_nearly_zero_translation_uses_checked_in_place_turn():
    points = np.array([[-.115, .06]])
    assert limit_motion(points, 1e-9, .4, .17) == limit_motion(points, 0., .4, .17)


@pytest.mark.parametrize('wall_y', [.10, .11, .12, .14, .17, .20])
@pytest.mark.parametrize('speed', [0., .02, .04, .08, .15])
@pytest.mark.parametrize('turn', [-.4, -.2, .2, .4])
def test_returned_stopping_arc_does_not_sweep_body_into_parallel_wall(wall_y, speed, turn):
    """Independently integrate returned controls and check the actual chassis."""
    wall = np.column_stack((np.linspace(-.5, .5, 201), np.full(201, wall_y)))
    v, w = limit_motion(wall, speed, turn, .17)
    if v:
        stopping_distance = .28 * abs(v) + v*v / (2*.5)
        distances = np.linspace(0., stopping_distance, 80)
        angles = w / v * distances
    else:
        distances = np.zeros(80)
        angles = np.linspace(0., math.copysign(.28*abs(w) + w*w/2, w), 80)
    for travel, yaw in zip(distances, angles):
        if v and w:
            center = (v/w * math.sin(yaw), v/w * (1-math.cos(yaw)))
        else:
            center = (travel, 0.)
        c, s = math.cos(yaw), math.sin(yaw)
        local = (wall-center) @ np.array([[c, -s], [s, c]])
        assert footprint_distance(local).min() >= -.002
