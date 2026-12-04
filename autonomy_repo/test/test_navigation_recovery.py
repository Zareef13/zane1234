"""Regressions found by the off-center corridor rollout sweep."""
import numpy as np
import pytest

from stress_navigation import case
from test_navigation_clearance import corridor
from navigator import Navigator


@pytest.mark.parametrize('bend', [False, True])
def test_off_center_angled_start_recovers_without_wall_hugging(bend):
    result = case(.45, bend, -.6, -.025)
    assert result['passed'], result
    assert result['min_gap'] > .025
    assert result['max_stall'] < 10


def test_smoothing_retains_cardinal_escape_from_inflated_start():
    grid = corridor(10, 7)
    path = np.array([[.15, .5], [.20, .5], [.25, .55], [.30, .60]])
    assert not grid.is_free(path[0])
    shortened = Navigator.shorten_path(path, grid)
    assert any(np.allclose(point, path[1]) for point in shortened)


def test_truly_blocked_corridor_is_rejected_instead_of_forcing_motion():
    result = case(.25, False, 0., 0.)
    assert not result['passed']
    assert result['reason'] == 'no_path'


@pytest.mark.parametrize('scenario', ['open', 'rear_obstacle', 'stale_scan', 'pause', 'done', 'timeout', 'distance', 'no_rear_scan'])
def test_bounded_retreat_respects_scan_and_mission(scenario):
    from types import SimpleNamespace
    from rclpy.time import Time
    now = Time(seconds=10)
    node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(now=lambda: now),
        backoff_started=Time(seconds=8 if scenario == 'timeout' else 9.9),
        backoff_position=np.array([0., 0.]),
        state=SimpleNamespace(x=.061 if scenario == 'distance' else 0., y=0.),
        paused=scenario == 'pause', mission_complete=scenario == 'done',
        scan_can_reverse=scenario != 'no_rear_scan',
        scan_time=Time(seconds=8 if scenario == 'stale_scan' else 10),
        scan_points=np.array([[-.12, 0.]]) if scenario == 'rear_obstacle' else np.array([[.16, 0.], [-1., 0.]]),
        get_parameter=lambda _: SimpleNamespace(value=.17),
    )
    finished = []
    node.finish_blocked_route = lambda: finished.append(True)
    control = Navigator.backoff_control(node)
    if scenario == 'open':
        assert control.v == pytest.approx(-.04)
        assert not finished
    else:
        assert control.v == 0.
        assert finished
    assert control.omega == 0.


@pytest.mark.parametrize('rear_value,covered', [(1., True), (float('nan'), False), (float('inf'), True)])
def test_reverse_requires_usable_rear_scan(rear_value, covered):
    from types import SimpleNamespace as NS
    from geometry_msgs.msg import Quaternion
    ranges = np.ones(360)
    angles = np.arange(360)*np.pi/180
    ranges[np.cos(angles)<-.7] = rear_value
    tf = NS(rotation=Quaternion(w=1.), translation=NS(x=0., y=0.))
    node = NS(scan_tf=NS(lookup_transform=lambda *args: NS(transform=tf)),
              get_clock=lambda: NS(now=lambda: 0))
    msg = NS(ranges=ranges, range_min=.01, range_max=10., angle_min=0.,
             angle_increment=np.pi/180, header=NS(frame_id='laser'))
    Navigator.scan_callback(node, msg)
    assert bool(node.scan_can_reverse) == covered
