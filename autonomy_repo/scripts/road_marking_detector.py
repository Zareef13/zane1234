#!/usr/bin/env python3
"""Observe /image from Gazebo or the USB camera, without commanding motion."""

import json
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from road_markings import CrossingHistory, PaintHistory, detect_markings


class RoadMarkingDetector(Node):
    def __init__(self):
        super().__init__("road_marking_detector")
        # Leave CPU time for Gazebo, SLAM and control on the shared machine.
        cv2.setNumThreads(1)
        self.declare_parameter("roi_fraction", .30)
        self.declare_parameter("yellow_h_min", 16)
        self.declare_parameter("yellow_h_max", 40)
        self.declare_parameter("white_v_min", 145)
        self.declare_parameter("white_s_max", 65)
        self.declare_parameter("best_effort_camera", False)
        camera_qos = QoSProfile(depth=1, reliability=(ReliabilityPolicy.BEST_EFFORT
            if self.get_parameter("best_effort_camera").value else ReliabilityPolicy.RELIABLE))
        self.bridge = CvBridge()
        self.history = CrossingHistory()
        self.paint_history = PaintHistory()
        self.last_stamp = None
        self.last_frame = None
        self.stale_reported = False
        self.overlay_pub = self.create_publisher(Image, "/road_markings/image", 1)
        self.mask_pub = self.create_publisher(Image, "/road_markings/mask", 1)
        self.observations_pub = self.create_publisher(String, "/road_markings/observations", 10)
        self.status_pub = self.create_publisher(String, "/road_markings/status", 10)
        self.create_subscription(Image, "/image", self.on_image, camera_qos)
        self.create_timer(.5, self.check_stale)
        self.get_logger().info("Watching /image. Road observations are pixel candidates; motion control is unchanged.")

    def check_stale(self):
        if self.last_frame is None or time.monotonic()-self.last_frame > 1.5:
            if not self.stale_reported:
                self.history.clear()
                self.paint_history.clear()
                self.status_pub.publish(String(data="waiting_for_camera"))
                self.observations_pub.publish(String(data=json.dumps({"valid": False, "reason": "no_fresh_image"})))
                self.stale_reported = True

    def on_image(self, msg):
        started = time.monotonic()
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as error:
            self.get_logger().warning(f"Cannot decode camera image: {error}", throttle_duration_sec=5)
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if ((self.last_frame is not None and started-self.last_frame > 1.5)
                or (self.last_stamp is not None and (stamp <= self.last_stamp or stamp-self.last_stamp > 1))):
            self.history.clear()
            self.paint_history.clear()
        self.last_stamp = stamp
        options = {name: self.get_parameter(name).value for name in (
            "roi_fraction", "yellow_h_min", "yellow_h_max", "white_v_min", "white_s_max")}
        overlay, mask, observations = detect_markings(image, history=self.paint_history, **options)
        repeated = self.history.update(observations["crosswalk_candidate"])
        observations.update({"valid": True, "crosswalk_repeated": repeated,
                             "frame_id": msg.header.frame_id,
                             "stamp": {"sec": msg.header.stamp.sec, "nanosec": msg.header.stamp.nanosec}})
        summary = (f"paint patches: yellow {len(observations['yellow_regions'])} | white {len(observations['white_regions'])}"
                   f" | crossing {'candidate' if observations['crosswalk_candidate'] else 'none'}")
        cv2.putText(overlay, summary, (8, 23), cv2.FONT_HERSHEY_SIMPLEX, .48, (0, 0, 0), 3)
        cv2.putText(overlay, summary, (8, 23), cv2.FONT_HERSHEY_SIMPLEX, .48, (255, 255, 255), 1)
        for pixels, publisher in ((overlay, self.overlay_pub), (mask, self.mask_pub)):
            output = self.bridge.cv2_to_imgmsg(pixels, encoding="bgr8")
            output.header = msg.header
            publisher.publish(output)
        self.observations_pub.publish(String(data=json.dumps(observations, allow_nan=False)))
        self.status_pub.publish(String(data=summary))
        self.last_frame = started
        self.stale_reported = False


def main():
    rclpy.init()
    node = RoadMarkingDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
