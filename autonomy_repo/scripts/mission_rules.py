#!/usr/bin/env python3
"""Decision rules for the Saving Christmas demo, with no ROS dependency.

mission_manager.py feeds detections and the robot position in here and acts
on the state that comes out. Keeping the rules free of ROS means they can be
tested on a laptop with fake time (see test/test_mission_rules.py).

States:
    exploring    driving normally
    stop_sign    holding still at a stop sign
    pedestrian   holding still until the pedestrian has left
    done         Rudolph found, the run is over

Priority: Rudolph > pedestrian > stop sign.
"""

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Dict, List, Optional, Tuple

EXPLORING = "exploring"
STOP_SIGN = "stop_sign"
PEDESTRIAN = "pedestrian"
DONE = "done"

STOP = "stop sign"
PERSON = "person"
RUDOLPH = "teddy bear"

Point = Optional[Tuple[float, float]]


@dataclass
class RulesConfig:
    # A class counts as seen after this many detections within the window.
    confirm_count: int = 3
    confirm_window: float = 1.0
    # Rudolph ends the run, so it needs stronger evidence.
    rudolph_confirm_count: int = 5
    rudolph_confirm_window: float = 1.5
    # Stop signs: hold time, then ignore signs until the robot has moved on.
    stop_hold: float = 5.5
    rearm_distance: float = 1.0
    rearm_min_time: float = 3.0
    rearm_time_without_pose: float = 10.0
    # Pedestrians: resume after this long with no person detection.
    person_clear_time: float = 3.0


class MissionRules:
    def __init__(self, config: Optional[RulesConfig] = None):
        self.cfg = config or RulesConfig()
        self.state = EXPLORING
        self._seen: Dict[str, Deque[float]] = {
            STOP: deque(), PERSON: deque(), RUDOLPH: deque()
        }
        self._last_seen: Dict[str, Optional[float]] = {
            STOP: None, PERSON: None, RUDOLPH: None
        }
        self._stop_started: Optional[float] = None
        self._stop_xy: Point = None
        self._stop_ended: Optional[float] = None
        self._stop_armed = True

    # ------------------------------------------------------------------ input
    def add_detection(self, label: str, now: float) -> None:
        """Record one detector frame that reported `label`."""
        label = label.strip().lower()
        if label not in self._seen:
            return
        self._seen[label].append(now)
        self._last_seen[label] = now

    # ------------------------------------------------------------------ query
    @property
    def paused(self) -> bool:
        return self.state != EXPLORING

    @property
    def done(self) -> bool:
        return self.state == DONE

    def confirmed(self, label: str, now: float) -> bool:
        if label == RUDOLPH:
            count, window = self.cfg.rudolph_confirm_count, self.cfg.rudolph_confirm_window
        else:
            count, window = self.cfg.confirm_count, self.cfg.confirm_window
        times = self._seen[label]
        while times and now - times[0] > window:
            times.popleft()
        return len(times) >= count

    def stop_sign_armed(self) -> bool:
        return self._stop_armed

    # ----------------------------------------------------------------- update
    def update(self, now: float, xy: Point = None) -> List[str]:
        """Advance the state machine. Returns the events that happened,
        e.g. ["stop_sign"], ["resume"], ["rudolph"]; usually an empty list."""
        if self.state == DONE:
            return []

        events: List[str] = []
        self._maybe_rearm(now, xy)

        if self.confirmed(RUDOLPH, now):
            self.state = DONE
            return ["rudolph"]

        person_now = self.confirmed(PERSON, now)

        if self.state == EXPLORING:
            if person_now:
                self.state = PEDESTRIAN
                events.append("pedestrian")
            elif self._stop_armed and self.confirmed(STOP, now):
                self._start_stop(now, xy)
                self.state = STOP_SIGN
                events.append("stop_sign")

        elif self.state == STOP_SIGN:
            if person_now:
                # Keep the stop-sign timer running; the pedestrian wait
                # can only end once the 5 s hold is also over.
                self.state = PEDESTRIAN
                events.append("pedestrian")
            elif now - self._stop_started >= self.cfg.stop_hold:
                self._end_stop(now)
                self.state = EXPLORING
                events.append("resume")

        elif self.state == PEDESTRIAN:
            last = self._last_seen[PERSON]
            person_gone = last is None or now - last >= self.cfg.person_clear_time
            hold_over = (
                self._stop_started is None
                or now - self._stop_started >= self.cfg.stop_hold
            )
            if person_gone and hold_over:
                if self._stop_started is not None:
                    self._end_stop(now)
                self.state = EXPLORING
                events.append("resume")

        return events

    # ---------------------------------------------------------------- helpers
    def _start_stop(self, now: float, xy: Point) -> None:
        self._stop_started = now
        self._stop_xy = xy
        self._stop_armed = False

    def _end_stop(self, now: float) -> None:
        self._stop_started = None
        self._stop_ended = now

    def _maybe_rearm(self, now: float, xy: Point) -> None:
        if self._stop_armed or self._stop_ended is None:
            return
        since = now - self._stop_ended
        if since < self.cfg.rearm_min_time:
            return
        if xy is not None and self._stop_xy is not None:
            moved = math.hypot(xy[0] - self._stop_xy[0], xy[1] - self._stop_xy[1])
            if moved < self.cfg.rearm_distance:
                return
        elif since < self.cfg.rearm_time_without_pose:
            return
        self._stop_armed = True
        # Forget detections of the sign we just stopped for.
        self._seen[STOP].clear()
