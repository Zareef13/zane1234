"""ROS-specific regression: Humble TF history must not cross simulator runs."""
from collections import deque
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
pytest.importorskip('rclpy')
pytest.importorskip('asl_tb3_msgs.msg')
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from tf2_ros import Buffer, TransformException

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from dashboard import Dashboard
from dashboard_server import DashboardState
from semantic_road_map import RoadEvidence


def test_sim_restart_replaces_future_tf_and_keeps_camera_mount():
    now = [100.]
    board = DashboardState(clock=lambda: now[0])
    buffer = Buffer()
    mount = TransformStamped()
    mount.header.frame_id, mount.child_frame_id = 'base', 'camera'
    mount.transform.rotation.w = 1.
    mount.transform.translation.z = .2
    buffer.set_transform_static(mount, 'test')
    moving = TransformStamped()
    moving.header.frame_id, moving.child_frame_id = 'odom', 'base'
    moving.header.stamp.sec = 100
    moving.transform.rotation.w = 1.
    moving.transform.translation.x = 9.
    buffer.set_transform(moving, 'test')
    fake = SimpleNamespace(board=board, road_session=board.session, tf_buffer=buffer,
        road_evidence=RoadEvidence(), road_pending=deque([{}]), road_free_space=object(),
        last_updates={'map': 123}, transforms={'old': {}},
        road_static_transforms={'camera': mount})
    old_session = board.session
    now[0] = 1.
    Dashboard.sync_run(fake)
    moving.header.stamp.sec = 1
    moving.transform.translation.x = .3
    buffer.set_transform(moving, 'test')
    projected = buffer.lookup_transform('odom', 'camera', Time(seconds=1))
    assert projected.transform.translation.x == .3
    assert projected.transform.translation.z == .2
    with pytest.raises(TransformException):
        buffer.lookup_transform('odom', 'camera', Time(seconds=100))
    assert not fake.road_pending and fake.road_free_space is None
    assert fake.road_session == board.session != old_session
    # Normal updates leave valid transforms intact.
    Dashboard.sync_run(fake)
    assert buffer.lookup_transform('odom', 'camera', Time(seconds=1))
