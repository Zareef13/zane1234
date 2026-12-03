"""Tests for mission_rules.py. Run from the repo root with:

    python3 -m pytest autonomy_repo/test -q
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))

from mission_rules import (  # noqa: E402
    DONE, EXPLORING, PEDESTRIAN, PERSON, RUDOLPH, STOP, STOP_SIGN,
    MissionRules, RulesConfig,
)


def see(rules, label, start, frames, fps=10.0):
    """Feed `frames` detections of `label` starting at time `start`."""
    t = start
    for _ in range(frames):
        rules.add_detection(label, t)
        t += 1.0 / fps
    return t


def run(rules, start, end, xy=(0.0, 0.0), step=0.1):
    """Call update() from start to end; return every event in order."""
    events, t = [], start
    while t <= end + 1e-9:
        events += rules.update(t, xy)
        t = round(t + step, 6)
    return events


def test_single_frame_does_not_stop():
    r = MissionRules()
    r.add_detection(STOP, 0.0)
    assert r.update(0.0) == []
    assert r.state == EXPLORING


def test_stop_sign_holds_at_least_five_seconds():
    r = MissionRules()
    t = see(r, STOP, 0.0, 3)
    assert r.update(t, (0, 0)) == ["stop_sign"]
    stopped_at = t
    run(r, t, stopped_at + 4.9)
    assert r.state == STOP_SIGN
    events = run(r, stopped_at + 5.0, stopped_at + 6.0)
    assert events == ["resume"]
    assert r.state == EXPLORING


def test_same_sign_ignored_until_robot_moves_one_metre():
    r = MissionRules()
    t = see(r, STOP, 0.0, 3)
    r.update(t, (0, 0))
    run(r, t, t + 6.0)                      # hold finishes
    assert r.state == EXPLORING
    # Sign still visible while driving away 0.5 m: no second stop.
    t2 = see(r, STOP, t + 6.0, 20)
    assert run(r, t + 6.0, t2, xy=(0.5, 0.0)) == []
    # After 1 m (and the 3 s minimum) a fresh sighting stops the robot.
    run(r, t2, t2 + 1.0, xy=(1.5, 0.0))
    assert r.stop_sign_armed()
    t3 = see(r, STOP, t2 + 1.1, 3)
    assert r.update(t3, (1.5, 0.0)) == ["stop_sign"]


def test_rearm_falls_back_to_time_without_pose():
    r = MissionRules(RulesConfig(rearm_time_without_pose=10.0))
    t = see(r, STOP, 0.0, 3)
    r.update(t, None)
    run(r, t, t + 6.0, xy=None)
    assert not r.stop_sign_armed()
    run(r, t + 6.0, t + 6.0 + 10.0, xy=None)
    assert r.stop_sign_armed()


def test_pedestrian_waits_until_gone_for_three_seconds():
    r = MissionRules()
    t = see(r, PERSON, 0.0, 3)
    assert r.update(t, (0, 0)) == ["pedestrian"]
    # Person stays in view for 8 s.
    t = see(r, PERSON, t, 80)
    assert run(r, 0.3, t) == []
    assert r.state == PEDESTRIAN
    # Gone: still waiting at 2.9 s, resumed by 3.1 s.
    run(r, t, t + 2.85)
    assert r.state == PEDESTRIAN
    assert run(r, t + 2.9, t + 3.2) == ["resume"]


def test_pedestrian_during_stop_sign_extends_hold():
    r = MissionRules()
    t = see(r, STOP, 0.0, 3)
    r.update(t, (0, 0))
    stop_t = t
    # Person appears 1 s into the hold and leaves at once.
    tp = see(r, PERSON, stop_t + 1.0, 3)
    assert r.update(tp, (0, 0)) == ["pedestrian"]
    # Person gone 3 s later (~4.3 s), but the 5.5 s hold is not over yet.
    run(r, tp, stop_t + 5.4)
    assert r.state == PEDESTRIAN
    assert run(r, stop_t + 5.5, stop_t + 6.0) == ["resume"]
    assert not r.stop_sign_armed()          # that sign was already obeyed


def test_rudolph_needs_stronger_evidence():
    r = MissionRules()
    t = see(r, RUDOLPH, 0.0, 4)
    assert r.update(t) == []
    t = see(r, RUDOLPH, t, 1)
    assert r.update(t) == ["rudolph"]
    assert r.done and r.paused


def test_rudolph_overrides_and_is_final():
    r = MissionRules()
    t = see(r, PERSON, 0.0, 3)
    r.update(t)
    t = see(r, RUDOLPH, t, 5)
    assert r.update(t) == ["rudolph"]
    assert r.state == DONE
    see(r, PERSON, t, 30)
    assert run(r, t, t + 10) == []
    assert r.state == DONE


def test_unknown_labels_are_ignored():
    r = MissionRules()
    see(r, "airplane", 0.0, 10)
    assert r.update(1.0) == []
    assert r.state == EXPLORING


def test_labels_are_case_and_space_insensitive():
    r = MissionRules()
    t = see(r, " Stop Sign ", 0.0, 3)
    assert r.update(t, (0, 0)) == ["stop_sign"]
