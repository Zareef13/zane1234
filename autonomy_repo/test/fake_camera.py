#!/usr/bin/env python3
"""Fake detector camera for testing the dashboard in Gazebo.

The simulator has no camera, so this publishes the illustrated frames in
test/frames as /detector_image/compressed, choosing the one that matches
/mission_state (stop sign, pedestrian or Rudolph). Run it beside the
simulator, from the workspace root, after sourcing ROS and the workspace:

    python3 src/zane1234/autonomy_repo/test/fake_camera.py

Never run it on the robot: the real detector publishes this topic there.
"""

from array import array
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

FRAMES = Path(__file__).resolve().parent / "frames"
BY_STATE = {"stop_sign": "stop_sign", "pedestrian": "person",
            "celebrating": "teddy_bear", "done": "teddy_bear"}


class FakeCamera(Node):
    def __init__(self):
        super().__init__("fake_dashboard_camera")
        self.frames = {path.stem: array("B", path.read_bytes()) for path in FRAMES.glob("*.jpg")}
        self.state = "exploring"
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/mission_state", self.on_state, latched)
        self.pub = self.create_publisher(CompressedImage, "/detector_image/compressed", 10)
        self.create_timer(0.2, self.publish)
        self.get_logger().info(f"Publishing {len(self.frames)} sample frames at 5 Hz")

    def on_state(self, msg):
        self.state = msg.data

    def publish(self):
        name = BY_STATE.get(self.state, "road")
        msg = CompressedImage(format="jpeg", data=self.frames[name])
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera"
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FakeCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
