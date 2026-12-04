"""Tests for dashboard_server.py (no ROS). Run from the repo root with:

    python3 -m pytest autonomy_repo/test -q
"""

import json
from pathlib import Path
import sys
import threading
import urllib.error
import urllib.request

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from dashboard_server import DashboardState, start_server, stop_server  # noqa: E402


class FakeClock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


@pytest.fixture
def clock():
    return FakeClock()


@pytest.fixture
def board(clock):
    state = DashboardState(clock=clock)
    state.set_pose(0.0, 0.0, 0.0)
    state.set_mission_state("exploring")
    return state


def kinds(state):
    return [e["kind"] for e in state.snapshot()["events"]]


def test_stop_sign_hold_is_timed_and_reported(board, clock):
    clock.now += 3.0
    board.set_mission_state("stop_sign")
    clock.now += 5.5
    board.set_mission_state("exploring")
    snap = board.snapshot()
    assert snap["stop_holds"] == [5.5]
    assert snap["events"][-1]["text"] == "Stopped 5.5 s at the stop sign. Resuming."
    assert snap["events"][-1]["say"] == "Clear. Resuming."
    assert [m["kind"] for m in snap["markers"]] == ["stop_sign"]


def test_repeated_state_messages_are_ignored(board, clock):
    for _ in range(5):
        board.set_mission_state("exploring")
    assert kinds(board) == ["info"]


def test_pedestrian_during_stop_counts_both(board, clock):
    board.set_mission_state("stop_sign")
    clock.now += 1.0
    board.set_mission_state("pedestrian")
    clock.now += 6.0
    board.set_mission_state("exploring")
    snap = board.snapshot()
    assert snap["stop_holds"] == [7.0]
    assert snap["pedestrian_waits"] == [6.0]
    assert snap["events"][-1]["text"] == (
        "Stopped 7.0 s at the stop sign and waited 6.0 s for the pedestrian. Resuming."
    )


def test_live_stop_timer_for_the_progress_bar(board, clock):
    board.set_mission_state("stop_sign")
    clock.now += 2.25
    assert board.snapshot()["stop_seconds"] == 2.25
    board.set_mission_state("exploring")
    assert board.snapshot()["stop_seconds"] is None


def test_rudolph_then_done_freezes_the_mission_clock(board, clock):
    clock.now += 40.0
    board.set_rudolph_found(True)
    board.set_mission_state("done")
    board.set_mission_complete(True)
    clock.now += 30.0
    snap = board.snapshot()
    assert snap["elapsed"] == 40.0
    assert not snap["clock_running"]
    assert snap["mission_complete"] and snap["rudolph_found"]
    assert kinds(board)[-2:] == ["rudolph", "complete"]
    assert snap["events"][-1]["text"] == "Mission complete. Christmas is saved."
    board.set_rudolph_found(True)                    # latched topic repeats
    assert kinds(board).count("rudolph") == 1


def test_dance_then_resume(board, clock):
    board.set_rudolph_found(True)
    board.set_mission_state("celebrating")
    clock.now += 4.0
    board.set_mission_state("exploring")
    assert board.snapshot()["events"][-1]["text"] == "Dance finished. Exploring the rest of the course."


def test_distance_trail_and_jumps(board):
    for i in range(1, 11):
        board.set_pose(0.1 * i, 0.0, 0.0)            # 1 m in 10 cm steps
    board.set_pose(5.0, 5.0, 0.0)                    # relocalisation jump, not driving
    snap = board.snapshot()
    assert snap["distance_m"] == 1.0
    assert len(snap["trail"]["points"]) == 12
    assert board.snapshot(trail_from=10)["trail"]["points"] == [(1.0, 0.0), (5.0, 5.0)]


def test_incremental_events(board, clock):
    board.set_mission_state("pedestrian")
    first = board.snapshot()["events"]
    later = board.snapshot(events_after=first[-1]["id"])["events"]
    assert later == []
    board.set_mission_state("exploring")
    assert [e["kind"] for e in board.snapshot(events_after=first[-1]["id"])["events"]] == ["resume"]


def test_camera_fps(board, clock):
    for _ in range(11):
        board.set_frame(b"jpeg", "rgb8; jpeg compressed bgr8")
        clock.now += 0.2
    camera = board.snapshot()["camera"]
    assert camera["frames"] == 11 and camera["fps"] == 5.0


def test_named_cameras_are_independent_and_stale_fps_drops(board, clock):
    board.set_frame(b"raw image", camera="raw", stamp=1.25)
    clock.now += .25
    board.set_frame(b"raw next", camera="raw", stamp=1.5)
    board.set_frame(b"road image", camera="road")
    assert board.latest_frame("raw")[0] == b"raw next"
    assert board.latest_frame("road")[0] == b"road image"
    assert board.latest_frame("mask") is None
    assert board.snapshot()["cameras"]["raw"]["fps"] == 4
    clock.now += 4
    assert board.snapshot()["cameras"]["raw"]["fps"] == 0
    assert board.snapshot()["cameras"]["raw"]["stamp"] == 1.5


def test_freshness_uses_wall_time_when_simulation_pauses(clock):
    wall = FakeClock()
    state = DashboardState(clock=clock, wall_clock=wall)
    state.set_pose(0, 0, 0)
    state.set_mission_state("stop_sign")
    state.set_frame(b"image", camera="raw")
    state.set_telemetry("velocity", {"linear": [0, 0, 0]})
    wall.now += 10
    snap = state.snapshot()
    assert snap["stop_seconds"] == 0
    assert snap["cameras"]["raw"]["age"] == 10
    assert snap["telemetry"]["velocity"]["age"] == 10


def test_camera_demand_and_json_validation(board, clock):
    assert not board.camera_wanted("road")
    board.request_camera("road")
    assert board.camera_wanted("road")
    assert not board.camera_wanted("raw")
    clock.now += 6
    assert not board.camera_wanted("road")
    with pytest.raises(ValueError):
        board.set_telemetry("scan", {"range": float("inf")})


def test_unconstrained_goal_heading_is_valid_json(board):
    board.set_goal(1.2, 3.4, float("nan"))
    data = json.loads(json.dumps(board.snapshot(), allow_nan=False))
    assert data["telemetry"]["goal"]["data"] == [1.2, 3.4, None]
    board.set_goal(float("nan"), 2, 0)
    assert board.snapshot()["telemetry"]["goal"]["data"] == [1.2, 3.4, None]


# ------------------------------------------------------------------- HTTP
@pytest.fixture
def served(tmp_path):
    page = tmp_path / "dashboard.html"
    page.write_text("<!DOCTYPE html><title>Test page</title>")
    state = DashboardState()
    server = start_server(state, port=0, page=page)
    yield state, f"http://127.0.0.1:{server.server_address[1]}"
    stop_server(server)


def test_page_and_status(served):
    state, base = served
    state.set_mission_state("stop_sign")
    with urllib.request.urlopen(base + "/") as response:
        assert b"Test page" in response.read()
    with urllib.request.urlopen(base + "/status?events_after=0&trail_from=0") as response:
        status = json.load(response)
    assert status["state"] == "stop_sign"
    assert status["events"][0]["kind"] == "stop_sign"


def test_frame_and_stream(served):
    state, base = served
    with pytest.raises(urllib.error.HTTPError) as missing:
        urllib.request.urlopen(base + "/frame")
    assert missing.value.code == 503

    jpeg = b"\xff\xd8 fake jpeg \xff\xd9"
    threading.Timer(0.3, state.set_frame, args=(jpeg,)).start()
    with urllib.request.urlopen(base + "/stream", timeout=5) as response:
        assert response.headers["Content-Type"].startswith("multipart/x-mixed-replace")
        chunk = response.read1(4096)
        while jpeg not in chunk:
            chunk += response.read1(4096)
    assert b"Content-Type: image/jpeg" in chunk
    with urllib.request.urlopen(base + "/frame") as response:
        assert response.read() == jpeg


def test_named_frame_and_versioned_map_endpoints(served):
    state, base = served
    state.set_frame(b"raw", camera="raw")
    state.set_frame(b"road", camera="road")
    for camera in ("raw", "road"):
        with urllib.request.urlopen(base+"/frame?camera="+camera) as response:
            assert response.read() == camera.encode()
    with pytest.raises(urllib.error.HTTPError) as invalid:
        urllib.request.urlopen(base+"/stream?camera=unknown")
    assert invalid.value.code == 400
    state.set_map(b"png1", {"width": 2})
    with urllib.request.urlopen(base+"/map.png?v=1") as response:
        assert response.read() == b"png1"
    state.set_map(b"png2", {"width": 3})
    with pytest.raises(urllib.error.HTTPError):
        urllib.request.urlopen(base+"/map.png?v=1")
    with urllib.request.urlopen(base+"/map.png?v=2") as response:
        assert response.read() == b"png2"


def test_empty_stream_disconnect_releases_viewer(served):
    import socket
    import time
    from urllib.parse import urlsplit
    state, base = served
    address = urlsplit(base)
    connection = socket.create_connection((address.hostname, address.port))
    connection.sendall(b"GET /stream?camera=mask HTTP/1.0\r\n\r\n")
    connection.recv(4096)
    connection.close()
    end = time.monotonic()+3
    while time.monotonic() < end:
        time.sleep(.1)
        if state.viewer_count("mask") == 0:
            break
    assert state.viewer_count("mask") == 0


def test_clock_rewind_clears_previous_run_and_old_incremental_cursors(board, clock):
    clock.now += 10
    board.set_pose(1, 0, 0)
    board.set_rudolph_found(True)
    board.set_mission_state('done')
    board.set_map(b'old map', {'width': 1})
    board.set_telemetry('road_map', {'cells': [[1, 2]]})
    board.set_frame(b'old frame', camera='raw')
    board.add_viewer(1, 'raw')
    old = board.snapshot()
    clock.now = 1
    board.set_pose(0, 0, 0)
    board.set_mission_state('exploring')
    new = board.snapshot(events_after=999, trail_from=999, session=old['session'])
    assert new['session'] != old['session']
    assert new['trail'] == {'from': 0, 'points': [(0, 0)]}
    assert len(new['events']) == 1
    assert new['distance_m'] == 0 and new['elapsed'] == 0
    assert not new['mission_complete'] and not new['rudolph_found']
    assert not new['markers'] and not new['telemetry'] and new['map'] is None
    assert board.latest_frame('raw') is None
    assert board.viewer_count('raw') == 1


def test_new_mission_after_done_resets_without_clock_rewind(board, clock):
    board.set_pose(1, 0, 0)
    board.set_mission_state('done')
    previous = board.snapshot()['session']
    clock.now += 20
    board.set_mission_state('exploring')
    new = board.snapshot()
    assert new['session'] != previous
    assert new['trail']['points'] == []
    assert not new['mission_complete'] and new['distance_m'] == 0


def test_pause_resume_does_not_reset_current_run(board, clock):
    previous = board.snapshot()['session']
    board.set_pose(.2, 0, 0)
    board.set_mission_state('pedestrian')
    clock.now += 5
    board.set_mission_state('exploring')
    new = board.snapshot()
    assert new['session'] == previous
    assert new['distance_m'] == .2
    assert new['pedestrian_waits'] == [5]


def test_snapshot_detects_rewind_before_new_sensor_messages(board, clock):
    previous = board.snapshot()['session']
    clock.now = 0
    assert board.snapshot()['session'] != previous
    assert board.snapshot()['trail']['points'] == []
