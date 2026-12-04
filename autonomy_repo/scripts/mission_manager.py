#!/usr/bin/env python3
"""Mission manager for the Saving Christmas demo.

Turns detector output into robot behaviour:
    stop sign   -> stop for 5.5 s, then drive on even if the sign stays visible
    person      -> stop until no person has been seen for 3 s
    teddy bear  -> record Rudolph and apply the configured celebration and finish rule

The rules themselves live in mission_rules.py (plain Python, unit tested).
This node only wires them to ROS:

    in:   /detector_class (String)       one message per frame with a target
          /state (TurtleBotState)        robot position, for the stop-sign re-arm
          /exploration_complete (Bool)  reachable frontiers have been exhausted
    out:  /pause_navigation (Bool)       read by navigator.py and frontier_exploration.py
          /mission_complete (Bool)       read by navigator.py and the explorer
          /mission_state (String)        for debugging: ros2 topic echo /mission_state
          /mission_markers (MarkerArray) where each object was seen, for RViz

It also sets the detector's target_classes and threshold at startup, so the
detector on the robot needs no manual configuration.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters
from std_msgs.msg import Bool, String
from asl_tb3_msgs.msg import TurtleBotState
from visualization_msgs.msg import Marker, MarkerArray

from mission_rules import MissionRules, RulesConfig, PERSON, RUDOLPH, STOP

LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)

MARKER_STYLE = {
    "stop_sign": ("Stop sign", (0.89, 0.0, 0.17)),
    "pedestrian": ("Pedestrian", (0.1, 0.45, 0.95)),
    "rudolph": ("Rudolph", (0.55, 0.33, 0.1)),
}

BANNER = r"""
 ****************************************************
 *                                                  *
 *        RUDOLPH FOUND  -  CHRISTMAS IS SAVED      *
 *                                                  *
 ****************************************************
"""


class MissionManager(Node):
    def __init__(self):
        super().__init__("mission_manager")

        defaults = RulesConfig()
        for name, value in vars(defaults).items():
            self.declare_parameter(name, value)
        self.declare_parameter("detector_node", "/mobilenet_detector")
        self.declare_parameter("configure_detector", True)
        self.declare_parameter("detector_classes", [STOP, PERSON, RUDOLPH])
        self.declare_parameter("detector_threshold", 0.5)
        self.declare_parameter("marker_frame", "map")
        self.declare_parameter("marker_offset", 0.5)

        self.rules = MissionRules(self._read_config())
        self.add_on_set_parameters_callback(self._on_param_change)

        self.xy = None
        self.theta = 0.0
        self.markers = []
        self.exploration_complete = False

        self.create_subscription(String, "/detector_class", self._on_detection, 10)
        self.create_subscription(TurtleBotState, "/state", self._on_state, 10)
        self.create_subscription(Bool, "/exploration_complete", self._on_exploration, LATCHED)

        self.pause_pub = self.create_publisher(Bool, "/pause_navigation", LATCHED)
        self.done_pub = self.create_publisher(Bool, "/mission_complete", LATCHED)
        self.rudolph_pub = self.create_publisher(Bool, "/rudolph_found", LATCHED)
        self.state_pub = self.create_publisher(String, "/mission_state", LATCHED)
        self.marker_pub = self.create_publisher(MarkerArray, "/mission_markers", LATCHED)

        self.create_timer(0.1, self._tick)
        self.create_timer(0.5, self._publish_status)

        # Detector configuration through its set_parameters service.
        detector = self.get_parameter("detector_node").value.rstrip("/")
        self.detector_client = self.create_client(SetParameters, f"{detector}/set_parameters")
        self.detector_configured = False
        self._last_detector_warning = None
        self.create_timer(1.0, self._configure_detector)

        self.get_logger().info("Mission manager ready. Exploring.")

    # ------------------------------------------------------------- parameters
    def _read_config(self) -> RulesConfig:
        values = {
            name: self.get_parameter(name).value for name in vars(RulesConfig())
        }
        return RulesConfig(**values)

    def _on_param_change(self, params):
        rule_names = set(vars(RulesConfig()))
        for p in params:
            if p.name in rule_names:
                setattr(self.rules.cfg, p.name, p.value)
            if p.name in ("detector_classes", "detector_threshold"):
                self.detector_configured = False     # push again on next timer
        return SetParametersResult(successful=True)

    # ----------------------------------------------------------------- inputs
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_detection(self, msg: String):
        self.rules.add_detection(msg.data, self._now())

    def _on_state(self, msg: TurtleBotState):
        self.xy = (msg.x, msg.y)
        self.theta = msg.theta

    def _on_exploration(self, msg: Bool):
        self.exploration_complete = msg.data

    # ------------------------------------------------------------------- loop
    def _tick(self):
        events = self.rules.update(self._now(), self.xy, self.exploration_complete)
        for event in events:
            self._announce(event)
            if event in MARKER_STYLE:
                self._add_marker(event)
        if events:
            self._publish_status()

    def _announce(self, event: str):
        log = self.get_logger()
        if event == "stop_sign":
            log.info(f"STOP SIGN: holding for {self.rules.cfg.stop_hold:.1f} s")
        elif event == "pedestrian":
            log.info("PEDESTRIAN: waiting until they have left")
        elif event == "resume":
            log.info("Traffic clear")
        elif event == "rudolph":
            print(BANNER, flush=True)
            log.info("Rudolph found")
        elif event == "celebrate":
            log.info("Rudolph dance")
        elif event == "celebration_finished" and not self.rules.done:
            log.info("Dance finished. Continuing exploration")
        elif event == "celebration_cancelled":
            log.info("Confirmed find: skipping the remaining dance because traffic requires a stop")
        elif event == "complete":
            log.info("Mission complete")

    def _publish_status(self):
        self.pause_pub.publish(Bool(data=self.rules.paused))
        if self.rules.rudolph_found:
            self.rudolph_pub.publish(Bool(data=True))
        if self.rules.done:
            self.done_pub.publish(Bool(data=True))
        self.state_pub.publish(String(data=self.rules.state))

    # ---------------------------------------------------------------- markers
    def _add_marker(self, event: str):
        if self.xy is None:
            return
        label, (r, g, b) = MARKER_STYLE[event]
        offset = self.get_parameter("marker_offset").value
        x = self.xy[0] + offset * math.cos(self.theta)
        y = self.xy[1] + offset * math.sin(self.theta)
        frame = self.get_parameter("marker_frame").value
        stamp = self.get_clock().now().to_msg()
        index = len(self.markers) // 2

        dot = Marker()
        dot.header.frame_id = frame
        dot.header.stamp = stamp
        dot.ns, dot.id = "finds", index
        dot.type, dot.action = Marker.CYLINDER, Marker.ADD
        dot.pose.position.x, dot.pose.position.y, dot.pose.position.z = x, y, 0.1
        dot.pose.orientation.w = 1.0
        dot.scale.x = dot.scale.y = 0.15
        dot.scale.z = 0.2
        dot.color.r, dot.color.g, dot.color.b, dot.color.a = r, g, b, 0.9

        text = Marker()
        text.header = dot.header
        text.ns, text.id = "labels", index
        text.type, text.action = Marker.TEXT_VIEW_FACING, Marker.ADD
        text.pose.position.x, text.pose.position.y, text.pose.position.z = x, y, 0.35
        text.pose.orientation.w = 1.0
        text.scale.z = 0.15
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        text.text = label

        self.markers += [dot, text]
        self.marker_pub.publish(MarkerArray(markers=self.markers))

    # --------------------------------------------------------------- detector
    def _configure_detector(self):
        if not self.get_parameter("configure_detector").value:
            return
        if not self.detector_client.service_is_ready():
            self.detector_configured = False         # re-apply after a restart
            now = self._now()
            if self._last_detector_warning is None or now - self._last_detector_warning > 5.0:
                self._last_detector_warning = now
                self.get_logger().warn(
                    f"Detector {self.get_parameter('detector_node').value} not found yet; "
                    "is the detector running on the robot with the same ROS_DOMAIN_ID?"
                )
            return
        if self.detector_configured:
            return

        classes = list(self.get_parameter("detector_classes").value)
        threshold = float(self.get_parameter("detector_threshold").value)
        request = SetParameters.Request()
        request.parameters = [
            Parameter("target_classes", Parameter.Type.STRING_ARRAY, classes).to_parameter_msg(),
            Parameter("threshold", Parameter.Type.DOUBLE, threshold).to_parameter_msg(),
        ]
        self.detector_configured = True               # avoid duplicate requests
        future = self.detector_client.call_async(request)
        future.add_done_callback(
            lambda f: self._on_detector_configured(f, classes, threshold)
        )

    def _on_detector_configured(self, future, classes, threshold):
        try:
            results = future.result().results
        except Exception as exc:  # service went away mid-call
            self.detector_configured = False
            self.get_logger().warn(f"Could not configure detector: {exc}")
            return
        if all(r.successful for r in results):
            self.get_logger().info(
                f"Detector set to {classes} at threshold {threshold:.2f}"
            )
        else:
            self.detector_configured = False
            reasons = "; ".join(r.reason for r in results if not r.successful)
            self.get_logger().warn(f"Detector rejected settings: {reasons}")


def main():
    rclpy.init()
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
