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
