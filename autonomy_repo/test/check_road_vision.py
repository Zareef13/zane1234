#!/usr/bin/env python3
"""Read-only check of the simulated camera and road-paint pipeline."""

import argparse
import json
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=60)
    parser.add_argument("--save-dir", type=Path, default=Path("/tmp/road-vision-check"))
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("check_road_vision")
    bridge = CvBridge()
    frames, overlays, observations = [], [], []
    info = []
    node.create_subscription(Image, "/image", lambda msg: frames.append(msg), 1)
    node.create_subscription(Image, "/road_markings/image", lambda msg: overlays.append(msg), 1)
    node.create_subscription(CameraInfo, "/camera_info", lambda msg: info.append(msg), 1)
    node.create_subscription(String, "/road_markings/observations", lambda msg: observations.append(json.loads(msg.data)), 10)
    start = time.monotonic()
    try:
        while time.monotonic()-start < args.timeout:
            rclpy.spin_once(node, timeout_sec=.1)
            for messages in (frames, overlays, info, observations):
                del messages[:-100]
            valid = [o for o in observations if o.get("valid")]
            paint = [o for o in valid if o["yellow_segments"] or o["white_segments"]]
            if len(frames) >= 5 and len(overlays) >= 5 and info and len(paint) >= 3:
                break
        valid = [o for o in observations if o.get("valid")]
        paint = [o for o in valid if o["yellow_segments"] or o["white_segments"]]
        assert len(frames) >= 5, "No camera frames: check road_vision:=true and the simulator patch"
        assert len(overlays) >= 5 and len(valid) >= 3, "Road detector is not producing observations"
        assert info and info[-1].k[0] > 0 and info[-1].k[4] > 0, "Camera calibration stream missing"
        assert (info[-1].width, info[-1].height) == (frames[-1].width, frames[-1].height)
        assert paint, "Camera is working but no paint was observed in the current view"
        raw_stamps = {(m.header.stamp.sec, m.header.stamp.nanosec) for m in frames}
        assert any((o["stamp"]["sec"], o["stamp"]["nanosec"]) in raw_stamps for o in valid)
        args.save_dir.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.save_dir / "camera.jpg"), bridge.imgmsg_to_cv2(frames[-1], "bgr8"))
        cv2.imwrite(str(args.save_dir / "markings.jpg"), bridge.imgmsg_to_cv2(overlays[-1], "bgr8"))
        (args.save_dir / "observations.json").write_text(json.dumps(valid[-1], indent=2) + "\n")
        print(f"PASS: {len(frames)} camera frames, {len(overlays)} overlays, {len(paint)} observations with paint.")
        print(f"Image size {frames[-1].width}x{frames[-1].height}; camera intrinsics and source timestamps verified.")
        print(f"Saved camera view, overlay and observations to {args.save_dir}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
