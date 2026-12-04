#!/usr/bin/env python3
"""Decision rules for the Saving Christmas demo, with no ROS dependency.

mission_manager.py feeds detections and the robot position in here and acts
on the state that comes out. Keeping the rules free of ROS means they can be
tested on a laptop with fake time (see test/test_mission_rules.py).

States:
    exploring    driving normally
    stop_sign    holding still at a stop sign
    pedestrian   holding still until the pedestrian has left
    celebrating  turning in place after finding Rudolph
    done         the mission's completion conditions have been met
"""

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Dict, List, Optional, Tuple

EXPLORING = "exploring"
STOP_SIGN = "stop_sign"
PEDESTRIAN = "pedestrian"
CELEBRATING = "celebrating"
DONE = "done"

STOP = "stop sign"
PERSON = "person"
RUDOLPH = "teddy bear"

Point = Optional[Tuple[float, float]]


@dataclass
class RulesConfig:
    # Stop on the first accepted sign report: hardware inference may be slower
    # than the confirmation window. Confidence filtering happens in the detector.
    # Keep the count configurable; hold/rearm logic prevents immediate repeats.
    confirm_count: int = 1
    confirm_window: float = 1.0
    # A confident person report pauses immediately; release still requires 3 s clear.
    person_confirm_count: int = 1
    # Require repeated evidence, allowing slow CPU inference (~2 s/report).
    # This is temporal filtering of the teddy-bear proxy, not object identity.
    rudolph_confirm_count: int = 2
    rudolph_confirm_window: float = 5.0
    explore_after_rudolph: bool = False
    celebration_duration: float = 0.0
    # Stop signs: hold once, then wait for the sign to leave view before rearming.
    stop_hold: float = 5.5
    stop_clear_time: float = 1.5
    rearm_distance: float = 1.0
    rearm_min_time: float = 3.0
    rearm_time_without_pose: float = 10.0
    # Pedestrians: resume after this long with no person detection.
    person_clear_time: float = 3.0


class MissionRules:
    def __init__(self, config: Optional[RulesConfig] = None):
        self.cfg = config or RulesConfig()
        self.state = EXPLORING
        self._traffic_state = EXPLORING
        self.rudolph_found = False
        self._celebration_started: Optional[float] = None
        self._celebration_finished = False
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
        # Keep the history bounded even while a visible stop sign is disarmed.
        self.confirmed(label, now)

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
        elif label == PERSON:
            count, window = self.cfg.person_confirm_count, self.cfg.confirm_window
        else:
            count, window = self.cfg.confirm_count, self.cfg.confirm_window
        times = self._seen[label]
        while times and now - times[0] > window:
            times.popleft()
        return len(times) >= count

    def stop_sign_armed(self) -> bool:
        return self._stop_armed

    # ----------------------------------------------------------------- update
    def update(self, now: float, xy: Point = None, exploration_complete: bool = False) -> List[str]:
        """Advance traffic and mission state. Return the events for this tick."""
        if self.done:
            return []

        events: List[str] = []
        if not self.rudolph_found and self.confirmed(RUDOLPH, now):
            self.rudolph_found = True
            events.append("rudolph")
            self._celebration_finished = self.cfg.celebration_duration <= 0.0

        ready_to_finish = not self.cfg.explore_after_rudolph or exploration_complete
        if self.rudolph_found and self._celebration_finished and ready_to_finish:
            self.state = DONE
            return events + ["complete"]

        self._maybe_rearm(now, xy)
        self._update_traffic(now, xy, events)
        self.state = self._traffic_state
        if (self.rudolph_found and not self.cfg.explore_after_rudolph
                and self._traffic_state != EXPLORING):
            # A confirmed find ends this mission. A conflicting person/sign
            # report cancels the optional dance; never drive through the hold
            # or wait indefinitely for a stationary plush to disappear.
            self._celebration_started = None
            self._celebration_finished = True
            self.state = DONE
            return events + ["celebration_cancelled", "complete"]
        if self._traffic_state != EXPLORING:
            self._celebration_started = None
        elif self.rudolph_found and not self._celebration_finished:
            if self._celebration_started is None:
                self._celebration_started = now
                events.append("celebrate")
            if now - self._celebration_started < self.cfg.celebration_duration:
                self.state = CELEBRATING
            else:
                self._celebration_finished = True
                events.append("celebration_finished")
                if ready_to_finish:
                    self.state = DONE
                    events.append("complete")

        return events

    def _update_traffic(self, now: float, xy: Point, events: List[str]) -> None:
        person_now = self.confirmed(PERSON, now)
        if self._stop_armed and self.confirmed(STOP, now):
            # Seeing both at once still starts the sign's minimum hold.
            self._start_stop(now, xy)
            events.append("stop_sign")

        if self._traffic_state == EXPLORING:
            if person_now:
                self._traffic_state = PEDESTRIAN
                events.append("pedestrian")
            elif self._stop_started is not None:
                self._traffic_state = STOP_SIGN

        elif self._traffic_state == STOP_SIGN:
            if person_now:
                # Keep the stop-sign timer running; the pedestrian wait
                # can only end once the 5 s hold is also over.
                self._traffic_state = PEDESTRIAN
                events.append("pedestrian")
            elif now - self._stop_started >= self.cfg.stop_hold:
                self._end_stop(now)
                self._traffic_state = EXPLORING
                events.append("resume")

        elif self._traffic_state == PEDESTRIAN:
            last = self._last_seen[PERSON]
            person_gone = last is None or now - last >= self.cfg.person_clear_time
            hold_over = (
                self._stop_started is None
                or now - self._stop_started >= self.cfg.stop_hold
            )
            if person_gone and hold_over:
                if self._stop_started is not None:
                    self._end_stop(now)
                self._traffic_state = EXPLORING
                events.append("resume")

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
        last_sign = self._last_seen[STOP]
        if last_sign is not None and now - last_sign < self.cfg.stop_clear_time:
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
