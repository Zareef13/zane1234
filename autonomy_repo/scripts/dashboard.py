#!/usr/bin/env python3
"""Web dashboard for the Saving Christmas demo.

This node only listens. It publishes nothing, so it cannot change how the
robot drives, and the mission runs the same with or without it.

    in:  /mission_state (String)           exploring / stop_sign / pedestrian / celebrating / done
         /rudolph_found, /exploration_complete, /mission_complete (Bool, latched)
         /state (TurtleBotState)            position, for distance and the path map
         /detector_class (String)           what the detector sees right now
         /detector_image/compressed         camera view with detection boxes, only
                                            while a browser is watching the stream

    web: http://localhost:8080  (parameters: host, port; host:=0.0.0.0 lets other computers in)

The web server and the mission bookkeeping live in dashboard_server.py,
which has no ROS dependency and is unit tested.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, String
from asl_tb3_msgs.msg import TurtleBotState

from dashboard_server import DashboardState, start_server, stop_server

LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
CAMERA_IDLE_SECONDS = 5.0   # stop pulling frames over Wi-Fi this long after the last viewer leaves


class Dashboard(Node):
    def __init__(self):
        super().__init__("dashboard")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 8080)
        self.declare_parameter("image_topic", "/detector_image/compressed")
        self.declare_parameter("stop_hold", 5.5)   # display only: length of the progress bar

        self.board = DashboardState(stop_hold=float(self.get_parameter("stop_hold").value))
        board = self.board
        self.create_subscription(String, "/mission_state", lambda m: board.set_mission_state(m.data), LATCHED)
        self.create_subscription(Bool, "/rudolph_found", lambda m: board.set_rudolph_found(m.data), LATCHED)
        self.create_subscription(
            Bool, "/exploration_complete", lambda m: board.set_exploration_complete(m.data), LATCHED)
        self.create_subscription(Bool, "/mission_complete", lambda m: board.set_mission_complete(m.data), LATCHED)
        self.create_subscription(TurtleBotState, "/state", lambda m: board.set_pose(m.x, m.y, m.theta), 10)
        self.create_subscription(String, "/detector_class", lambda m: board.note_detection(m.data), 10)

        self.camera_sub = None
        self.idle_since = None
        self.create_timer(1.0, self._manage_camera)

        host = self.get_parameter("host").value
        port = int(self.get_parameter("port").value)
        try:
            self.server = start_server(board, host, port)
        except OSError as exc:
            self.get_logger().error(f"Could not open the dashboard on port {port}: {exc}. Try port:=8081")
            raise
        shown = "localhost" if host in ("127.0.0.1", "0.0.0.0") else host
        self.get_logger().info(f"Dashboard ready: open http://{shown}:{port}")

    def _on_image(self, msg: CompressedImage):
        self.board.set_frame(bytes(msg.data), msg.format)

    def _manage_camera(self):
        """Subscribe to the camera only while someone is watching it."""
        watching = self.board.viewer_count() > 0
        now = self.get_clock().now().nanoseconds * 1e-9
        if watching:
            self.idle_since = None
            if self.camera_sub is None:
                topic = self.get_parameter("image_topic").value
                self.camera_sub = self.create_subscription(
                    CompressedImage, topic, self._on_image, qos_profile_sensor_data)
                self.get_logger().info(f"Streaming {topic} to the dashboard")
        elif self.camera_sub is not None:
            if self.idle_since is None:
                self.idle_since = now
            elif now - self.idle_since >= CAMERA_IDLE_SECONDS:
                self.destroy_subscription(self.camera_sub)
                self.camera_sub = None
                self.get_logger().info("No dashboard viewers; camera stream paused")

    def destroy_node(self):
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
