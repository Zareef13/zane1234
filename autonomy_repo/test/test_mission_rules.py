"""Tests for mission_rules.py. Run from the repo root with:

    python3 -m pytest autonomy_repo/test -q
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))

from mission_rules import (  # noqa: E402
    CELEBRATING, DONE, EXPLORING, PEDESTRIAN, PERSON, RUDOLPH, STOP, STOP_SIGN,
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


def test_same_sign_ignored_while_visible_even_after_driving_away():
    r = MissionRules()
    t = see(r, STOP, 0.0, 3)
    r.update(t, (0, 0))
    run(r, t, t + 6.0)                      # hold finishes
    assert r.state == EXPLORING
    # Continuous sightings after the old rearm distance must not stop the trip.
    t2 = see(r, STOP, t + 6.0, 20)
    assert run(r, t + 6.0, t2, xy=(1.5, 0.0)) == []
    assert not r.stop_sign_armed()
    # Once the old sign leaves view, a later sighting starts a fresh hold.
    run(r, t2, t2 + 2.0, xy=(1.5, 0.0))
    assert r.stop_sign_armed()
    t3 = see(r, STOP, t2 + 2.1, 3)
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


def test_pedestrian_holds_with_old_sign_still_visible():
    r = MissionRules()
    t = see(r, STOP, 0.0, 3)
    r.update(t, (0.0, 0.0))
    run(r, t, t + 6.0)
    t = see(r, PERSON, t + 6.0, 3)
    assert r.update(t, (0.2, 0.0)) == ["pedestrian"]
    t = see(r, STOP, t, 45)
    assert run(r, t - 4.5, t, xy=(0.2, 0.0)) == ["resume"]
    assert r.state == EXPLORING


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
    assert r.update(t) == ["rudolph", "complete"]
    assert r.done and r.paused


def test_stop_sign_seen_while_waiting_for_person_still_gets_full_hold():
    r = MissionRules()
    t = see(r, PERSON, 0.0, 3)
    assert r.update(t) == ["pedestrian"]
    t = see(r, STOP, t + 1.0, 3)
    assert r.update(t) == ["stop_sign"]
    assert run(r, t, t + 5.4) == []
    assert run(r, t + 5.5, t + 5.7) == ["resume"]


def test_rudolph_overrides_and_is_final():
    r = MissionRules()
    t = see(r, PERSON, 0.0, 3)
    r.update(t)
    t = see(r, RUDOLPH, t, 5)
    assert r.update(t) == ["rudolph", "complete"]
    assert r.state == DONE
    see(r, PERSON, t, 30)
    assert run(r, t, t + 10) == []
    assert r.state == DONE


def test_one_dance_then_explore_until_all_reachable_frontiers_are_done():
    r = MissionRules(RulesConfig(explore_after_rudolph=True, celebration_duration=4.0))
    t = see(r, RUDOLPH, 0.0, 5)
    assert r.update(t) == ["rudolph", "celebrate"]
    assert r.state == CELEBRATING and r.paused
    assert r.update(t + 3.9) == []
    assert r.update(t + 4.1) == ["celebration_finished"]
    assert r.state == EXPLORING and not r.paused and not r.done
    t = see(r, RUDOLPH, t + 4.5, 20)
    assert r.update(t) == []
    assert r.update(t + 0.1, exploration_complete=True) == ["complete"]
    assert r.done and r.paused


def test_dance_waits_for_pedestrian_and_still_runs_if_map_is_already_explored():
    r = MissionRules(RulesConfig(explore_after_rudolph=True, celebration_duration=4.0))
    t = see(r, PERSON, 0.0, 3)
    assert r.update(t, exploration_complete=True) == ["pedestrian"]
    t = see(r, RUDOLPH, t + 0.1, 5)
    assert r.update(t, exploration_complete=True) == ["rudolph"]
    assert r.state == PEDESTRIAN
    assert r.update(t + 3.0, exploration_complete=True) == ["resume", "celebrate"]
    assert r.state == CELEBRATING
    assert r.update(t + 7.1, exploration_complete=True) == ["celebration_finished", "complete"]
    assert r.done


def test_stop_sign_interrupts_the_dance():
    r = MissionRules(RulesConfig(explore_after_rudolph=True, celebration_duration=4.0))
    t = see(r, RUDOLPH, 0.0, 5)
    r.update(t)
    t = see(r, STOP, t + 1.0, 3)
    assert r.update(t) == ["stop_sign"]
    assert r.state == STOP_SIGN
    assert r.update(t + 5.4) == []
    assert r.update(t + 5.6) == ["resume", "celebrate"]
    assert r.state == CELEBRATING


def test_unknown_labels_are_ignored():
    r = MissionRules()
    see(r, "airplane", 0.0, 10)
    assert r.update(1.0) == []
    assert r.state == EXPLORING


def test_labels_are_case_and_space_insensitive():
    r = MissionRules()
    t = see(r, " Stop Sign ", 0.0, 3)
    assert r.update(t, (0, 0)) == ["stop_sign"]


def test_first_confident_person_detection_pauses_immediately():
    rules = MissionRules()
    rules.add_detection(PERSON, 1.)
    rules.update(1., (0,0))
    assert rules.state == PEDESTRIAN
    rules.update(3.9, (0,0))
    assert rules.state == PEDESTRIAN
    rules.update(4.1, (0,0))
    assert rules.state == EXPLORING
