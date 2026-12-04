#!/usr/bin/env python3
"""Read-only ROS telemetry and on-demand camera views for the demo website."""

import json
from collections import deque
import math
import time

import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformException
from sensor_msgs.msg import BatteryState, CameraInfo, CompressedImage, Image, Imu, LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray
from asl_tb3_msgs.msg import TurtleBotState

from dashboard_server import DashboardState, start_server, stop_server
from semantic_road_map import (FreeSpace, ProjectionUnavailable, RoadEvidence,
    project_pixels, sample_regions, transform_matrix, transform_points)

LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
STATIC_TF_QOS = QoSProfile(depth=100, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
CAMERA_IDLE_SECONDS = 5.0


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec*1e-9


def finite(value):
    return float(value) if math.isfinite(value) else None


def vector(value):
    return [finite(value.x), finite(value.y), finite(value.z)]


def quaternion(value):
    return vector(value) + [finite(value.w)]


class Dashboard(Node):
    def __init__(self):
        super().__init__("dashboard")
        cv2.setNumThreads(1)
        for name, default in (("host", "127.0.0.1"), ("port", 8080),
                ("image_topic", "/detector_image/compressed"), ("raw_image_topic", "/image"),
                ("road_image_topic", "/road_markings/image"), ("mask_image_topic", "/road_markings/mask"),
                ("road_ground_z", 0.0), ("road_projection_range", .9), ("image_fps", 4.0), ("best_effort_camera", False), ("stop_hold", 5.5)):
            self.declare_parameter(name, default)
        self.board = DashboardState(stop_hold=float(self.get_parameter("stop_hold").value),
            clock=lambda: self.get_clock().now().nanoseconds*1e-9, wall_clock=time.monotonic)
        board = self.board
        self.bridge = CvBridge()
        self.last_updates = {}
        self.transforms = {}
        self.road_static_transforms = {}
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30), node=self)
        self.road_evidence = RoadEvidence()
        self.road_pending = deque(maxlen=20)
        self.road_calibration = None
        self.road_free_space = None
        self.road_map_frame = "map"
        self.road_status = "Waiting for calibrated camera observations"
        self.road_session = board.session
        self.road_projection_config = None
        self.camera_topics = {key: self.get_parameter(param).value for key, param in (
            ("raw", "raw_image_topic"), ("road", "road_image_topic"),
            ("mask", "mask_image_topic"), ("detector", "image_topic"))}
        self.camera_subs = {}
        self.idle_since = {}
        self.image_fps = max(.5, min(15., float(self.get_parameter("image_fps").value)))
        self.create_subscription(String, "/mission_state", lambda m: board.set_mission_state(m.data), LATCHED)
        for topic, callback in (("rudolph_found", board.set_rudolph_found),
                ("exploration_complete", board.set_exploration_complete),
                ("mission_complete", board.set_mission_complete)):
            self.create_subscription(Bool, "/"+topic, lambda m, cb=callback: cb(m.data), LATCHED)
        self.create_subscription(TurtleBotState, "/state", lambda m: board.set_pose(m.x, m.y, m.theta), 10)
        self.create_subscription(String, "/detector_class", lambda m: board.note_detection(m.data), 10)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
        for topic in ("planned_path", "smoothed_path"):
            self.create_subscription(Path, "/"+topic, lambda m, key=topic: self.on_path(key, m), 1)
        self.create_subscription(TurtleBotState, "/cmd_nav", lambda m: board.set_goal(m.x, m.y, m.theta), 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_velocity, 1)
        self.create_subscription(Odometry, "/odom", self.on_odometry, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/camera_info", self.on_camera_info, qos_profile_sensor_data)
        self.create_subscription(BatteryState, "/battery_state", self.on_battery, qos_profile_sensor_data)
        self.create_subscription(String, "/road_markings/observations", self.on_road, 1)
        self.create_subscription(String, "/road_markings/status", lambda m: board.set_telemetry("road_status", m.data), 1)
        self.create_subscription(MarkerArray, "/exploration_markers", self.on_markers, LATCHED)
        self.create_subscription(Bool, "/pause_navigation", lambda m: board.set_telemetry("paused", m.data), LATCHED)
        self.create_subscription(Bool, "/nav_success", lambda m: board.set_telemetry("nav_success", m.data), 1)
        self.create_subscription(TFMessage, "/tf", self.on_tf, qos_profile_sensor_data)
        self.create_subscription(TFMessage, "/tf_static", lambda m: self.on_tf(m, static=True), STATIC_TF_QOS)
        # Viewer cleanup must continue even when simulation time is paused.
        self.create_timer(1., self._manage_camera, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(.20, self.update_road_map, clock=Clock(clock_type=ClockType.STEADY_TIME))
        host = self.get_parameter("host").value
        port = int(self.get_parameter("port").value)
        self.server = start_server(board, host, port)
        shown = "localhost" if host in ("127.0.0.1", "0.0.0.0") else host
        self.get_logger().info(f"Dashboard ready: http://{shown}:{self.server.server_address[1]} (read-only)")

    def due(self, key, hz=5):
        now = time.monotonic()
        if now-self.last_updates.get(key, -math.inf) < 1/hz:
            return False
        self.last_updates[key] = now
        return True

    def record(self, key, data, msg):
        self.board.set_telemetry(key, data, stamp(msg.header), msg.header.frame_id)

    def on_velocity(self, msg):
        if self.due("velocity"):
            self.board.set_telemetry("velocity", {"linear": vector(msg.linear), "angular": vector(msg.angular)})

    def on_odometry(self, msg):
        if self.due("odometry"):
            self.record("odometry", {"position": vector(msg.pose.pose.position),
                "orientation": quaternion(msg.pose.pose.orientation), "child_frame": msg.child_frame_id,
                "linear": vector(msg.twist.twist.linear), "angular": vector(msg.twist.twist.angular)}, msg)

    def on_imu(self, msg):
        if self.due("imu", 2):
            self.record("imu", {"orientation": quaternion(msg.orientation),
                "acceleration": vector(msg.linear_acceleration), "angular_velocity": vector(msg.angular_velocity)}, msg)

    def on_battery(self, msg):
        self.record("battery", {"voltage": finite(msg.voltage), "current": finite(msg.current),
            "percentage": finite(msg.percentage) if 0 <= msg.percentage <= 1 else None}, msg)

    def on_camera_info(self, msg):
        calibration = {"width": msg.width, "height": msg.height, "k": list(msg.k), "d": list(msg.d),
            "distortion_model": msg.distortion_model, "frame_id": msg.header.frame_id.lstrip("/")}
        if (msg.binning_x > 1 or msg.binning_y > 1 or msg.roi.x_offset or msg.roi.y_offset
                or msg.roi.width not in (0, msg.width) or msg.roi.height not in (0, msg.height)):
            self.road_evidence.clear()
            self.road_pending.clear()
            self.road_calibration = None
            self.road_status = "Cropped/binned camera calibration is not supported"
        else:
            if self.road_calibration is not None and self.road_calibration != calibration:
                self.road_evidence.clear()
                self.road_pending.clear()
            self.road_calibration = calibration
        if self.due("camera_info", 1):
            self.record("camera_info", {"width": msg.width, "height": msg.height,
                "k": list(msg.k), "d": list(msg.d), "distortion_model": msg.distortion_model}, msg)

    def on_road(self, msg):
        self.sync_run()
        try:
            observation = json.loads(msg.data)
            self.board.set_telemetry("road", observation)
            if observation.get("valid"):
                self.road_pending.append((observation, time.monotonic()))
        except (ValueError, TypeError):
            self.get_logger().warning("Ignoring invalid road observation JSON", throttle_duration_sec=10)

    def on_scan(self, msg):
        if not self.due("scan", 3):
            return
        stride = max(1, math.ceil(len(msg.ranges)/180))
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        self.record("scan", {"angle_min": msg.angle_min, "angle_increment": msg.angle_increment*stride,
            "range_max": finite(msg.range_max), "range_min": finite(msg.range_min),
            "ranges": [finite(r) if msg.range_min <= r <= msg.range_max else None for r in msg.ranges[::stride]],
            "nearest": min(valid) if valid else None, "sample_count": len(msg.ranges)}, msg)

    def on_path(self, key, msg):
        stride = max(1, math.ceil(len(msg.poses)/600))
        points = [[p.pose.position.x, p.pose.position.y] for p in msg.poses[::stride]]
        if msg.poses:
            last = msg.poses[-1].pose.position
            if not points or points[-1] != [last.x, last.y]:
                points.append([last.x, last.y])
        self.record(key, points, msg)

    def on_map(self, msg):
        self.sync_run()
        if not self.due("map", 1) or not msg.info.width or not msg.info.height:
            return
        grid = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        pixels = np.where(grid < 0, 170, 255-np.clip(grid, 0, 100)*2.55).astype(np.uint8)
        # Keep grid row order: the canvas performs the map-to-screen Y flip.
        ok, encoded = cv2.imencode(".png", pixels)
        if not ok:
            return
        q = msg.info.origin.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        frame = msg.header.frame_id.lstrip("/")
        if frame != self.road_map_frame:
            self.road_evidence.clear()
            self.road_pending.clear()
        self.road_map_frame = frame
        self.road_free_space = FreeSpace(grid, msg.info.resolution,
            vector(msg.info.origin.position)[:2]+[yaw])
        self.board.set_map(encoded.tobytes(), {"width": msg.info.width, "height": msg.info.height,
            "resolution": msg.info.resolution, "origin": vector(msg.info.origin.position)[:2]+[yaw],
            "frame": msg.header.frame_id, "stamp": stamp(msg.header),
            "known_fraction": float(np.count_nonzero(grid >= 0)/grid.size)})

    def on_markers(self, msg):
        # Preserve DELETE/DELETEALL so the page does not retain old goals/pockets.
        self.board.set_telemetry("exploration_markers", [{"id": m.id, "ns": m.ns,
            "action": m.action, "type": m.type, "frame": m.header.frame_id,
            "position": vector(m.pose.position), "scale": vector(m.scale),
            "points": [vector(p)[:2] for p in m.points[::max(1, math.ceil(len(m.points)/2000))]]}
            for m in msg.markers])

    def on_tf(self, msg, static=False):
        self.sync_run()
        for transform in msg.transforms:
            if static:
                self.road_static_transforms[transform.child_frame_id] = transform
                self.tf_buffer.set_transform_static(transform, "dashboard")
            else:
                self.tf_buffer.set_transform(transform, "dashboard")
            self.transforms[transform.child_frame_id] = {"parent": transform.header.frame_id,
                "child": transform.child_frame_id, "translation": vector(transform.transform.translation),
                "rotation": quaternion(transform.transform.rotation), "stamp": stamp(transform.header)}
        if self.due("tf", 1):
            self.board.set_telemetry("transforms", list(self.transforms.values()))

    def road_transform(self, target, source, at):
        msg = self.tf_buffer.lookup_transform(target, source, at)
        return transform_matrix(vector(msg.transform.translation), quaternion(msg.transform.rotation))

    def sync_run(self):
        session = self.board.check_clock()
        if session == self.road_session:
            return
        self.road_session = session
        self.road_evidence.clear()
        self.road_pending.clear()
        self.road_free_space = None
        self.last_updates.clear()
        self.transforms.clear()
        # Humble's Buffer does not automatically clear on a /clock rewind.
        # Old future-dated samples otherwise reject the new run's odometry.
        self.tf_buffer.clear()
        for transform in self.road_static_transforms.values():
            self.tf_buffer.set_transform_static(transform, "dashboard")
        self.road_status = "New run; waiting for map and camera observations"

    def update_road_map(self):
        self.sync_run()
        now = self.get_clock().now().nanoseconds*1e-9
        try:
            if self.road_calibration is None:
                raise ProjectionUnavailable("Waiting for camera calibration")
            if self.road_free_space is None:
                raise ProjectionUnavailable("Waiting for the SLAM map")
            ground_z = float(self.get_parameter("road_ground_z").value)
            max_range = float(self.get_parameter("road_projection_range").value)
            if not math.isfinite(ground_z) or not .2 <= max_range <= 3:
                raise ProjectionUnavailable("Projection requires a finite ground height and a 0.2–3 m range")
            if self.road_projection_config != (ground_z, max_range):
                self.road_evidence.clear()
                self.road_projection_config = (ground_z, max_range)
            for _ in range(min(3, len(self.road_pending))):
                observation, received = self.road_pending[0]
                source = observation.get("stamp", {})
                image_stamp = source.get("sec", 0)+source.get("nanosec", 0)*1e-9
                if (image_stamp <= 0 or now-image_stamp > 2 or image_stamp-now > .1
                        or time.monotonic()-received > 4):
                    self.road_pending.popleft()
                    self.road_status = "Skipped stale image observations"
                    continue
                if image_stamp > now:
                    break  # Let /clock catch up; never fuse a future observation.
                if (self.road_evidence.last_stamp is not None
                        and image_stamp <= self.road_evidence.last_stamp):
                    self.road_pending.popleft()
                    continue
                frame = observation.get("frame_id", "").lstrip("/")
                calibration = self.road_calibration
                if (frame != calibration["frame_id"] or observation.get("image_size") !=
                        [calibration["width"], calibration["height"]]):
                    self.road_pending.popleft()
                    raise ProjectionUnavailable("Image and camera calibration do not match")
                # Exact image-time lookup: never attach old pixels to the current robot pose.
                at = Time(nanoseconds=round(image_stamp*1e9), clock_type=ClockType.ROS_TIME)
                try:
                    camera_to_odom = self.road_transform("odom", frame, at)
                    map_from_odom = self.road_transform(self.road_map_frame, "odom", at)
                except TransformException as error:
                    self.road_status = "Waiting for the camera transform at image time"
                    self.get_logger().warning(f"Road projection: {error}", throttle_duration_sec=10)
                    break
                self.road_pending.popleft()
                groups = {}
                camera_in_map = transform_points([camera_to_odom[:3, 3]], map_from_odom)[0]
                for kind, key in (("yellow", "yellow_regions"), ("white", "white_regions"),
                                  ("crossing", "crosswalk_bars")):
                    polygons = observation.get(key, [])
                    if kind == "crossing" and not observation.get("crosswalk_repeated"):
                        polygons = []
                    pixels = sample_regions(polygons, observation["image_size"])
                    points, _ = project_pixels(pixels, calibration, camera_to_odom, ground_z, max_range)
                    in_map = transform_points(points, map_from_odom)
                    groups[kind] = in_map[self.road_free_space.visible(in_map, camera_in_map)]
                w, h = observation["image_size"]
                footprint, valid = project_pixels([[0, h*.35], [w-1, h*.35], [w-1, h-1], [0, h-1]],
                    calibration, camera_to_odom, ground_z, max_range)
                clear, _ = project_pixels(observation.get("clear_road_pixels", []),
                    calibration, camera_to_odom, ground_z, min(max_range, 1.0))
                clear = transform_points(clear, map_from_odom)
                clear = clear[self.road_free_space.visible(clear, camera_in_map)]
                footprint = transform_points(footprint, map_from_odom)
                self.road_evidence.observe(groups, image_stamp,
                    footprint if len(valid)==4 else [], clear_points=clear,
                    view_angle=math.atan2((map_from_odom @ camera_to_odom)[1, 2],
                                          (map_from_odom @ camera_to_odom)[0, 2]))
                self.road_status = "Mapping observed paint on the ground plane"
            layer = self.road_evidence.snapshot(now, self.road_free_space)
            layer.update(status=self.road_status, frame=self.road_map_frame,
                max_range=float(self.get_parameter("road_projection_range").value),
                observation_age=None if self.road_evidence.last_stamp is None else now-self.road_evidence.last_stamp)
            if layer['observation_age'] is not None and layer['observation_age'] > 2:
                layer['status'] = "Retained road markings; waiting for fresh camera observations"
                layer['footprint'] = []
            self.board.set_telemetry("road_map", layer, frame=self.road_map_frame)
        except (TransformException, ProjectionUnavailable, ValueError, TypeError, KeyError) as error:
            # A clear waiting state is preferable to a plausible but misplaced overlay.
            self.board.set_telemetry("road_map", {"cells": [], "footprint": [],
                "status": str(error) if not isinstance(error, TransformException) else "Waiting for map / odom transform",
                "frame": self.road_map_frame, "observations": self.road_evidence.frames,
                "confirmed_cells": 0, "cell_size": self.road_evidence.cell_size}, frame=self.road_map_frame)

    def _on_image(self, msg, camera):
        if not self.due("image_"+camera, self.image_fps):
            return
        if isinstance(msg, CompressedImage):
            self.board.set_frame(bytes(msg.data), msg.format, camera, stamp(msg.header))
            return
        try:
            pixels = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            if pixels.shape[1] > 960:
                pixels = cv2.resize(pixels, (960, round(pixels.shape[0]*960/pixels.shape[1])))
            ok, jpeg = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 78])
            if ok:
                self.board.set_frame(jpeg.tobytes(), "jpeg", camera, stamp(msg.header))
        except (CvBridgeError, cv2.error) as exc:
            self.get_logger().warning(f"Cannot display {camera}: {exc}", throttle_duration_sec=10)

    def _manage_camera(self):
        now = time.monotonic()
        for camera, topic in self.camera_topics.items():
            self.board.configure_camera(camera, topic, self.count_publishers(topic) > 0)
            if self.board.camera_wanted(camera):
                self.idle_since.pop(camera, None)
                if camera not in self.camera_subs:
                    compressed = camera == "detector"
                    qos = qos_profile_sensor_data if compressed or self.get_parameter("best_effort_camera").value else 1
                    self.camera_subs[camera] = self.create_subscription(CompressedImage if compressed else Image,
                        topic, lambda m, key=camera: self._on_image(m, key), qos)
            elif camera in self.camera_subs:
                self.idle_since.setdefault(camera, now)
                if now-self.idle_since[camera] >= CAMERA_IDLE_SECONDS:
                    self.destroy_subscription(self.camera_subs.pop(camera))

    def destroy_node(self):
        if hasattr(self, "server"):
            stop_server(self.server)
        super().destroy_node()


def main():
    rclpy.init()
    node = Dashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
