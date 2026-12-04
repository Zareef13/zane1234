#!/usr/bin/env python3
"""Live web dashboard for the Saving Christmas demo, with no ROS dependency.

dashboard.py feeds ROS messages into DashboardState; this module keeps the
mission summary and serves it to a browser:

    /          the dashboard page (dashboard.html)
    /status    JSON: state, stats, and the events and path points that are new
    /stream    the camera as a multipart JPEG stream, for an <img> tag
    /frame     the latest camera frame as one image

Everything here is Python's standard library, so the lab computer needs no
extra packages. Preview the page without ROS, on any computer with Python 3:

    python3 dashboard_server.py --demo        # then open http://localhost:8080
"""

import argparse
from collections import deque
import json
import math
from pathlib import Path
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable, Dict, List, Optional, Tuple
from urllib.parse import parse_qs, urlsplit

from mission_rules import CELEBRATING, DONE, EXPLORING, PEDESTRIAN, STOP_SIGN

MAX_EVENTS = 200
TRAIL_STEP = 0.05   # m between stored path points
CAMERA_NAMES = ("raw", "road", "mask", "detector")
POSE_JUMP = 0.5     # m; a larger step between poses is a relocalisation, not driving


class DashboardState:
    """Thread-safe mission summary. ROS callbacks write, web requests read."""

    def __init__(self, stop_hold: float = 5.5, clock: Callable[[], float] = time.monotonic,
                 wall_clock: Optional[Callable[[], float]] = None):
        self._lock = threading.Lock()
        self._new_frame = threading.Condition(self._lock)
        self.clock = clock
        self.wall_clock = wall_clock or clock
        self.stop_hold = stop_hold
        self.session = secrets.token_hex(4)    # lets the page notice a restart
        self.created = clock()
        self._last_clock = self.created
        self.mission_started: Optional[float] = None
        self.mission_ended: Optional[float] = None

        self.state: Optional[str] = None
        self.state_since = self.created
        self.stop_started: Optional[float] = None
        self.pedestrian_started: Optional[float] = None
        self.stop_holds: List[float] = []
        self.pedestrian_waits: List[float] = []
        self.rudolph_found = False
        self.exploration_complete = False
        self.mission_complete = False

        self.pose: Optional[Tuple[float, float, float]] = None
        self.distance = 0.0
        self.trail: List[Tuple[float, float]] = []
        self.markers: List[Dict] = []
        self.events: List[Dict] = []
        self._event_id = 0
        self.detection: Optional[Tuple[str, float]] = None

        self.cameras = {name: {"frame": None, "type": "image/jpeg", "id": 0,
                              "times": deque(maxlen=30), "viewers": 0, "requested": None,
                              "stamp": None, "topic": "", "available": False}
                        for name in CAMERA_NAMES}
        self.telemetry = {}
        self.map_image = None
        self.map_info = None
        self.map_version = 0
        self.demo_frame: Optional[str] = None

    def _reset_run_locked(self, now):
        """Discard run data without interrupting connected camera viewers."""
        self.session = secrets.token_hex(4)
        self.created = self._last_clock = self.state_since = now
        self.mission_started = self.mission_ended = None
        self.state = None
        self.stop_started = self.pedestrian_started = None
        self.stop_holds = []
        self.pedestrian_waits = []
        self.rudolph_found = self.exploration_complete = self.mission_complete = False
        self.pose = None
        self.distance = 0.0
        self.trail = []
        self.markers = []
        self.events = []
        self._event_id = 0
        self.detection = None
        self.telemetry.clear()
        self.map_image = self.map_info = None
        self.demo_frame = None
        for stream in self.cameras.values():
            stream['frame'] = stream['stamp'] = None
            stream['times'].clear()

    def _check_clock_locked(self):
        now = self.clock()
        if now < self._last_clock - .5:
            self._reset_run_locked(now)
        self._last_clock = now
        return now

    def check_clock(self):
        with self._lock:
            self._check_clock_locked()
            return self.session

    # ------------------------------------------------------------- inputs
    def set_mission_state(self, state: str) -> None:
        state = state.strip().lower()
        with self._lock:
            now = self._check_clock_locked()
            if state == EXPLORING and (self.state == DONE or self.mission_complete):
                self._reset_run_locked(now)
            if state == self.state:
                return
            now = self.clock()
            previous, self.state, self.state_since = self.state, state, now
            if previous is None and state == EXPLORING:
                self._event(now, "info", "Mission manager online. Exploring.", mark=False)
            elif state == STOP_SIGN:
                if self.stop_started is None:
                    self.stop_started = now
                self._event(now, "stop_sign", "Stop sign detected. Holding.",
                            say="Stop sign. Holding for five seconds.")
            elif state == PEDESTRIAN:
                self.pedestrian_started = now
                self._event(now, "pedestrian", "Pedestrian detected. Waiting until they leave.",
                            say="Pedestrian ahead. Waiting.")
            elif state == CELEBRATING:
                self._close_holds(now)
                self._event(now, "celebrate", "Rudolph dance.", mark=False)
            elif state == DONE:
                self._close_holds(now)
                self.mission_ended = self.mission_ended or now
                if self.rudolph_found:
                    self._event(now, "complete", "Mission complete. Christmas is saved.",
                                say="Mission complete.", mark=False)
                else:
                    self._event(now, "complete", "Mission complete.",
                                say="Mission complete.", mark=False)
            elif state == EXPLORING:
                held = self._close_holds(now)
                if held:
                    self._event(now, "resume", f"{held}. Resuming.", say="Clear. Resuming.",
                                mark=False)
                elif previous == CELEBRATING:
                    self._event(now, "resume", "Dance finished. Exploring the rest of the course.",
                                mark=False)
                else:
                    self._event(now, "resume", "Exploring.", mark=False)
            else:
                self._event(now, "info", f"Mission state: {state}", mark=False)

    def set_rudolph_found(self, found: bool) -> None:
        with self._lock:
            self._check_clock_locked()
            if found and not self.rudolph_found:
                self.rudolph_found = True
                self._event(self.clock(), "rudolph", "Rudolph found.",
                            say="Rudolph found! Christmas is saved!")

    def set_exploration_complete(self, complete: bool) -> None:
        with self._lock:
            self._check_clock_locked()
            if complete and not self.exploration_complete:
                self._event(self.clock(), "exploration",
                            "Exploration complete. No reachable frontiers left.",
                            say="Exploration complete.", mark=False)
            self.exploration_complete = complete

    def set_mission_complete(self, complete: bool) -> None:
        with self._lock:
            self._check_clock_locked()
            if complete and not self.mission_complete:
                self.mission_complete = True
                self.mission_ended = self.mission_ended or self.clock()

    def set_pose(self, x: float, y: float, theta: float) -> None:
        with self._lock:
            now = self._check_clock_locked()
            if self.mission_started is None:
                self.mission_started = now
            if self.pose is not None and self.mission_ended is None:
                step = math.hypot(x - self.pose[0], y - self.pose[1])
                if step < POSE_JUMP:
                    self.distance += step
            self.pose = (x, y, theta)
            last = self.trail[-1] if self.trail else None
            if last is None or math.hypot(x - last[0], y - last[1]) >= TRAIL_STEP:
                self.trail.append((round(x, 3), round(y, 3)))

    def note_detection(self, label: str) -> None:
        with self._lock:
            self._check_clock_locked()
            self.detection = (label.strip(), self.clock())

    def set_goal(self, x, y, theta):
        # Exploration deliberately uses NaN for an unconstrained goal heading.
        if not math.isfinite(x) or not math.isfinite(y):
            return
        self.set_telemetry("goal", [x, y, theta if math.isfinite(theta) else None], frame="map")

    def set_frame(self, data: bytes, image_format: str = "jpeg", camera: str = "detector",
                  stamp=None) -> None:
        with self._new_frame:
            stream = self.cameras[camera]
            stream["frame"] = bytes(data)
            stream["type"] = "image/png" if "png" in image_format.lower() else "image/jpeg"
            stream["id"] += 1
            stream["times"].append(self.wall_clock())
            stream["stamp"] = stamp
            self._new_frame.notify_all()

    def configure_camera(self, camera, topic, available):
        with self._lock:
            self.cameras[camera].update(topic=topic, available=available)

    def set_telemetry(self, name, data, stamp=None, frame=None):
        # Reject invalid JSON numbers at the boundary, before they break the UI.
        json.dumps(data, allow_nan=False)
        with self._lock:
            self._check_clock_locked()
            self.telemetry[name] = {"data": data, "stamp": stamp, "frame": frame,
                                    "received": self.wall_clock()}

    def set_map(self, image, info):
        with self._lock:
            self._check_clock_locked()
            self.map_version += 1
            self.map_image = bytes(image)
            self.map_info = dict(info, version=self.map_version, received=self.wall_clock())

    def latest_map(self, version=None):
        with self._lock:
            if version is not None and version != self.map_version:
                return None
            return self.map_image

    def request_camera(self, camera):
        with self._lock:
            self.cameras[camera]["requested"] = self.wall_clock()

    # ------------------------------------------------------------ outputs
    def wait_frame(self, after_id: int, timeout: float, camera: str = "detector"):
        with self._new_frame:
            stream = self.cameras[camera]
            self._new_frame.wait_for(lambda: stream["id"] != after_id, timeout)
            if stream["frame"] is None or stream["id"] == after_id:
                return None
            return stream["id"], stream["frame"], stream["type"]

    def add_viewer(self, change: int, camera: str = "detector") -> None:
        with self._lock:
            self.cameras[camera]["viewers"] = max(0, self.cameras[camera]["viewers"]+change)

    def viewer_count(self, camera: str = "detector") -> int:
        with self._lock:
            return self.cameras[camera]["viewers"]

    def camera_wanted(self, camera, grace=5):
        with self._lock:
            stream = self.cameras[camera]
            return stream["viewers"] > 0 or (stream["requested"] is not None
                and self.wall_clock()-stream["requested"] < grace)

    def latest_frame(self, camera: str = "detector"):
        with self._lock:
            stream = self.cameras[camera]
            return (stream["frame"], stream["type"]) if stream["frame"] is not None else None

    def _camera_status(self, stream):
        times = list(stream["times"])
        age = self.wall_clock()-times[-1] if times else None
        fps = (len(times)-1)/(times[-1]-times[0]) if len(times)>1 and times[-1]>times[0] else 0
        return {"frames": stream["id"], "fps": round(fps if age is not None and age < 3 else 0, 1),
                "age": None if age is None else round(age, 2), "stamp": stream["stamp"],
                "topic": stream["topic"], "available": stream["available"]}

    def snapshot(self, events_after: int = 0, trail_from: int = 0, session=None) -> Dict:
        with self._lock:
            now = self._check_clock_locked()
            if session is not None and session != self.session:
                events_after = trail_from = 0
            trail_from = max(0, min(trail_from, len(self.trail)))
            return {
                "session": self.session,
                "state": self.state or "waiting",
                "state_seconds": round(now - self.state_since, 2),
                "stop_hold": self.stop_hold,
                "stop_seconds": round(now - self.stop_started, 2) if self.stop_started is not None else None,
                "elapsed": round(self._elapsed(now), 1),
                "clock_running": self.mission_started is not None and self.mission_ended is None,
                "distance_m": round(self.distance, 2),
                "stop_holds": [round(d, 1) for d in self.stop_holds],
                "pedestrian_waits": [round(d, 1) for d in self.pedestrian_waits],
                "rudolph_found": self.rudolph_found,
                "exploration_complete": self.exploration_complete,
                "mission_complete": self.mission_complete or self.state == DONE,
                "pose": None if self.pose is None else [round(v, 3) for v in self.pose],
                "detection": None if self.detection is None else {
                    "label": self.detection[0], "age": round(now - self.detection[1], 2)},
                "camera": self._camera_status(self.cameras["detector"]),
                "cameras": {name: self._camera_status(stream) for name, stream in self.cameras.items()},
                "telemetry": {name: dict(data=record["data"], stamp=record["stamp"], frame=record["frame"],
                    age=round(self.wall_clock()-record["received"], 2)) for name, record in self.telemetry.items()},
                "map": None if self.map_info is None else dict(self.map_info,
                    age=round(self.wall_clock()-self.map_info["received"], 2)),
                "events": [e for e in self.events if e["id"] > events_after],
                "trail": {"from": trail_from, "points": self.trail[trail_from:]},
                "markers": list(self.markers),
                "demo_frame": self.demo_frame,
            }

    # ------------------------------------------------------------ helpers
    def _elapsed(self, now: float) -> float:
        start = self.mission_started if self.mission_started is not None else now
        end = self.mission_ended if self.mission_ended is not None else now
        return max(0.0, end - start)

    def _close_holds(self, now: float) -> str:
        """End any stop-sign hold or pedestrian wait and describe it."""
        parts = []
        if self.stop_started is not None:
            held = now - self.stop_started
            self.stop_holds.append(held)
            parts.append(f"stopped {held:.1f} s at the stop sign")
            self.stop_started = None
        if self.pedestrian_started is not None:
            waited = now - self.pedestrian_started
            self.pedestrian_waits.append(waited)
            parts.append(f"waited {waited:.1f} s for the pedestrian")
            self.pedestrian_started = None
        text = " and ".join(parts)
        return text[:1].upper() + text[1:]

    def _event(self, now: float, kind: str, text: str, say: Optional[str] = None,
               mark: bool = True) -> None:
        self._event_id += 1
        event = {"id": self._event_id, "t": round(self._elapsed(now), 1), "kind": kind,
                 "text": text, "say": say}
        if mark and self.pose is not None:
            event["x"], event["y"] = self.pose[0], self.pose[1]
            self.markers.append({"kind": kind, "x": self.pose[0], "y": self.pose[1]})
        self.events.append(event)
        del self.events[:-MAX_EVENTS]


# ------------------------------------------------------------------ web server
def find_page() -> Path:
    here = Path(__file__).resolve().parent
    for candidate in (here / "dashboard.html", here.parent / "web" / "dashboard.html",
                      Path(__file__).parent / "dashboard.html"):
        if candidate.exists():
            return candidate
    raise FileNotFoundError("dashboard.html not found next to dashboard_server.py or in ../web")


class DashboardServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, state: DashboardState, page: Path):
        self.state = state
        self.page = page
        self.stopping = False
        super().__init__(address, DashboardHandler)


class DashboardHandler(BaseHTTPRequestHandler):
    server: DashboardServer

    def log_message(self, *args):   # keep the robot terminal readable
        pass

    def do_GET(self):
        url = urlsplit(self.path)
        query = parse_qs(url.query)
        camera = query.get("camera", ["detector"])[0]
        if url.path in ("/frame", "/stream") and camera not in CAMERA_NAMES:
            self._send(400, b"Unknown camera", "text/plain")
            return
        try:
            if url.path in ("/", "/index.html"):
                self._send(200, self.server.page.read_bytes(), "text/html; charset=utf-8")
            elif url.path == "/status":
                query = parse_qs(url.query)
                status = self.server.state.snapshot(
                    events_after=_int(query, "events_after"),
                    trail_from=_int(query, "trail_from"),
                    session=query.get("session", [None])[0],
                )
                self._send(200, json.dumps(status).encode(), "application/json")
            elif url.path == "/frame":
                self.server.state.request_camera(camera)
                latest = self.server.state.latest_frame(camera)
                if latest is None:
                    self._send(503, b"No camera frames yet", "text/plain")
                else:
                    self._send(200, latest[0], latest[1])
            elif url.path == "/stream":
                self._stream(camera)
            elif url.path == "/map.png":
                data = self.server.state.latest_map(_int(query, "v") if "v" in query else None)
                self._send(200 if data else 503, data or b"No map yet", "image/png" if data else "text/plain")
            elif url.path == "/favicon.ico":
                self._send(204, b"", "image/x-icon")
            else:
                self._send(404, b"Not found", "text/plain")
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _send(self, code: int, body: bytes, content_type: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _stream(self, camera="detector") -> None:
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        state = self.server.state
        state.add_viewer(1, camera)
        try:
            last = 0
            while not self.server.stopping and state is self.server.state:
                frame = state.wait_frame(last, timeout=1.0, camera=camera)
                if frame is None:
                    import select
                    import socket
                    if select.select([self.connection], [], [], 0)[0]:
                        if not self.connection.recv(1, socket.MSG_PEEK):
                            break
                    continue
                last, data, content_type = frame
                header = f"--frame\r\nContent-Type: {content_type}\r\nContent-Length: {len(data)}\r\n\r\n"
                self.wfile.write(header.encode() + data + b"\r\n")
                self.wfile.flush()
        finally:
            state.add_viewer(-1, camera)


def _int(query: Dict[str, List[str]], name: str) -> int:
    try:
        return int(query.get(name, ["0"])[0])
    except ValueError:
        return 0


def start_server(state: DashboardState, host: str = "127.0.0.1", port: int = 8080,
                 page: Optional[Path] = None) -> DashboardServer:
    """Serve the dashboard from a background thread and return the server."""
    server = DashboardServer((host, port), state, page or find_page())
    threading.Thread(target=server.serve_forever, name="dashboard-http", daemon=True).start()
    return server


def stop_server(server: DashboardServer) -> None:
    server.stopping = True
    server.shutdown()
    server.server_close()


# ------------------------------------------------------------------ demo mode
DEMO_ROUTE = [(3.15, 1.60), (3.15, 2.75), (1.20, 2.80), (0.30, 2.10), (0.30, 0.90),
              (0.45, 0.35), (1.60, 0.28), (2.35, 0.30), (2.35, 1.55)]
DEMO_SCRIPT = [  # (seconds from start, mission state, Rudolph found, exploration complete)
    (0.0, EXPLORING, False, False),
    (9.0, STOP_SIGN, False, False),
    (14.6, EXPLORING, False, False),
    (21.0, PEDESTRIAN, False, False),
    (28.5, EXPLORING, False, False),
    (35.0, CELEBRATING, True, False),
    (39.0, EXPLORING, True, False),
    (47.0, DONE, True, True),
]
DEMO_LENGTH = 62.0
DEMO_FRAMES = {EXPLORING: "road", STOP_SIGN: "stop_sign", PEDESTRIAN: "person",
               CELEBRATING: "teddy_bear", DONE: "teddy_bear"}


def demo_pose(distance: float) -> Tuple[float, float, float]:
    """Position after driving `distance` metres along DEMO_ROUTE."""
    for (ax, ay), (bx, by) in zip(DEMO_ROUTE, DEMO_ROUTE[1:]):
        length = math.hypot(bx - ax, by - ay)
        if distance <= length:
            f = distance / length
            return ax + f * (bx - ax), ay + f * (by - ay), math.atan2(by - ay, bx - ax)
        distance -= length
    (ax, ay), (bx, by) = DEMO_ROUTE[-2], DEMO_ROUTE[-1]
    return bx, by, math.atan2(by - ay, bx - ax)


def run_demo(server: DashboardServer, frames_dir: Optional[Path], rate: float = 10.0) -> None:
    """Replay a scripted mission forever, restarting every DEMO_LENGTH seconds."""
    frames = {}
    if frames_dir is not None:
        for name in set(DEMO_FRAMES.values()):
            path = frames_dir / f"{name}.jpg"
            if path.exists():
                frames[name] = path.read_bytes()
    while not server.stopping:
        state = DashboardState()
        server.state = state
        start, driven, step = time.monotonic(), 0.0, 0
        while time.monotonic() - start < DEMO_LENGTH and not server.stopping:
            t = time.monotonic() - start
            current = [row for row in DEMO_SCRIPT if row[0] <= t][-1]
            _, mission, rudolph, explored = current
            if mission == EXPLORING:
                driven += 0.16 / rate
            x, y, theta = demo_pose(driven)
            if mission == CELEBRATING:
                theta += 0.8 * math.sin(3.0 * t)
            state.set_pose(x, y, theta)
            if rudolph:
                state.set_rudolph_found(True)
            if explored:
                state.set_exploration_complete(True)
                state.set_mission_complete(True)
            state.set_mission_state(mission)
            label = {STOP_SIGN: "stop sign", PEDESTRIAN: "person"}.get(mission)
            if label or (rudolph and mission == CELEBRATING):
                state.note_detection(label or "teddy bear")
            name = DEMO_FRAMES.get(mission, "road")
            state.demo_frame = name
            if name in frames and step % 2 == 0:
                state.set_frame(frames[name])
            step += 1
            time.sleep(1.0 / rate)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--demo", action="store_true", help="replay a scripted mission (no ROS needed)")
    parser.add_argument("--host", default="127.0.0.1", help="0.0.0.0 to allow other computers")
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()
    if not args.demo:
        parser.error("without ROS only --demo is available; on the robot use dashboard.py")
    server = start_server(DashboardState(), args.host, args.port)
    print(f"Dashboard demo on http://{'localhost' if args.host == '127.0.0.1' else args.host}:{args.port}")
    frames_dir = Path(__file__).resolve().parent.parent / "test" / "frames"
    try:
        run_demo(server, frames_dir if frames_dir.exists() else None)
    except KeyboardInterrupt:
        pass
    finally:
        stop_server(server)


if __name__ == "__main__":
    main()
