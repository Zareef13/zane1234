#!/usr/bin/env python3
"""Drive the simulated detector and verify the live Gazebo demo using ROS topics."""

import math
import os
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from visualization_msgs.msg import MarkerArray

from asl_tb3_msgs.msg import TurtleBotState


class Rehearsal(Node):
    def __init__(self):
        super().__init__("demo_rehearsal", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.state = None
        self.xy = None
        self.speed = None
        self.command = None
        self.last_person_detection = None
        self.complete = False
        self.covered = False
        self.dance_started = None
        self.dance_directions = set()
        self.markers = set()
        self.goals_reached = 0
        self.map_xy = None
        self.frontier = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/mission_state", self.on_state, 10)
        self.create_subscription(String, "/detector_class", self.on_detection, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self.on_command, 10)
        self.create_subscription(Bool, "/mission_complete", self.on_complete, latched)
        self.create_subscription(Bool, "/exploration_complete", self.on_covered, latched)
        self.create_subscription(MarkerArray, "/mission_markers", self.on_markers, latched)
        self.create_subscription(TurtleBotState, "/state", self.on_map_pose, 10)
        self.create_subscription(TurtleBotState, "/cmd_nav", self.on_frontier, 10)
        self.create_subscription(Bool, "/nav_success", self.on_nav_result, 10)
        self.detector = self.create_client(SetParameters, "/mobilenet_detector/set_parameters")

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_state(self, msg):
        if msg.data == "celebrating" and self.state != msg.data:
            self.dance_started = self.now()
        self.state = msg.data

    def on_detection(self, msg):
        if msg.data == "person":
            self.last_person_detection = self.now()

    def on_odom(self, msg):
        position = msg.pose.pose.position
        self.xy = (position.x, position.y)
        self.speed = (abs(msg.twist.twist.linear.x), abs(msg.twist.twist.angular.z))

    def on_command(self, msg):
        self.command = (abs(msg.linear.x), abs(msg.angular.z))
        if self.state == "celebrating" and self.now() - self.dance_started > 0.25:
            if abs(msg.linear.x) > 1e-6:
                raise RuntimeError("Rudolph dance commanded forward motion")
            if abs(msg.angular.z) > 0.05:
                self.dance_directions.add(1 if msg.angular.z > 0 else -1)

    def on_complete(self, msg):
        self.complete = msg.data

    def on_covered(self, msg):
        self.covered = msg.data

    def on_markers(self, msg):
        self.markers = {marker.text for marker in msg.markers if marker.text}

    def on_map_pose(self, msg):
        self.map_xy = (msg.x, msg.y)

    def on_frontier(self, msg):
        goal = (msg.x, msg.y)
        self.frontier = goal if self.map_xy is not None and math.dist(goal, self.map_xy) > 0.2 else None

    def on_nav_result(self, msg):
        if msg.data and self.frontier is not None and math.dist(self.frontier, self.map_xy) <= 0.15:
            self.goals_reached += 1
            self.frontier = None

    def wait_for(self, predicate, description, timeout=50):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise RuntimeError(f"Timed out waiting for {description} (mission state: {self.state})")
            rclpy.spin_once(self, timeout_sec=0.05)

    def show(self, *labels):
        request = SetParameters.Request()
        request.parameters = [
            Parameter("visible_classes", Parameter.Type.STRING_ARRAY, list(labels)).to_parameter_msg()
        ]
        result = self.detector.call_async(request)
        self.wait_for(result.done, "simulated detector parameter response", timeout=5)
        if not all(item.successful for item in result.result().results):
            raise RuntimeError("The running detector did not accept visible_classes")

    def wait_for_drive(self):
        start = self.xy
        self.wait_for(
            lambda: self.state == "exploring" and math.dist(self.xy, start) >= 0.12
            and self.command is not None and self.command[0] > 0.04,
            "the robot to drive at least 0.12 m",
        )

    def check_stopped(self):
        if self.command is None or max(self.command) > 1e-6:
            raise RuntimeError(f"Expected zero /cmd_vel in {self.state}, got {self.command}")
        if self.speed is None or self.speed[0] > 0.03 or self.speed[1] > 0.10:
            raise RuntimeError(f"Expected the base to be stopped in {self.state}, got {self.speed}")

    def verify_hold(self, state, start, duration):
        def held():
            elapsed = self.now() - start
            if self.state != state:
                if elapsed >= duration:
                    return True
                raise RuntimeError(f"{state} ended after {elapsed:.2f} s, expected {duration:.1f} s")
            if elapsed >= 0.6:
                self.check_stopped()
            return elapsed >= duration

        self.wait_for(held, f"{duration:.1f} s of {state}")

    def run(self):
        self.wait_for(lambda: self.xy is not None and self.detector.service_is_ready(), "Gazebo and detector")
        for topic in ("/clock", "/mission_state", "/cmd_vel"):
            if self.count_publishers(topic) > 1:
                raise RuntimeError(f"Multiple publishers on {topic}. Start one demo in this ROS domain.")
        self.wait_for_drive()
        print("Exploration drove the Gazebo base.", flush=True)

        self.show("stop sign")
        self.wait_for(lambda: self.state == "stop_sign", "stop-sign response", timeout=10)
        stop_started = self.now()
        self.verify_hold("stop_sign", stop_started, 5.0)
        self.wait_for(lambda: self.state == "exploring", "stop-sign release", timeout=10)
        stopped_xy = self.xy
        print(f"Stop sign held for {self.now() - stop_started:.2f} s and released while still visible.", flush=True)
        released_at = self.now()

        def passed_sign():
            if self.state != "exploring":
                raise RuntimeError(f"The visible stop sign retriggered the hold ({self.state})")
            return math.dist(self.xy, stopped_xy) >= 1.15 and self.now() - released_at >= 4.0

        self.wait_for(passed_sign, "the robot to travel over one metre with the sign still visible", timeout=105)
        print("The robot drove more than one metre without stopping again at the same sign.", flush=True)

        self.show("stop sign", "person")
        self.wait_for(lambda: self.state == "pedestrian", "pedestrian response", timeout=10)
        self.verify_hold("pedestrian", self.now(), 7.0)
        self.show("stop sign")
        self.wait_for(lambda: self.state == "exploring", "pedestrian release", timeout=10)
        elapsed = self.now() - self.last_person_detection
        if elapsed < 2.9:
            raise RuntimeError(f"Resumed only {elapsed:.2f} s after the last person detection")
        print(f"Pedestrian held while visible and released after {elapsed:.2f} s clear.", flush=True)
        goals_at_release = self.goals_reached
        self.wait_for_drive()
        self.wait_for(lambda: self.goals_reached > goals_at_release,
                      "the next frontier to be reached after the pedestrian leaves", timeout=90)
        print("Exploration reached another frontier after the pedestrian left.", flush=True)

        self.show("teddy bear")
        self.wait_for(lambda: self.state == "celebrating", "Rudolph dance", timeout=12)
        self.wait_for(lambda: self.state != "celebrating", "the dance to finish", timeout=15)
        if self.dance_directions != {-1, 1}:
            raise RuntimeError("The base did not turn in both directions")
        print("Rudolph dance turned both ways in place.", flush=True)
        expected_markers = {"Stop sign", "Pedestrian", "Rudolph"}
        if self.markers != expected_markers:
            raise RuntimeError(f"Expected all three RViz finds, got {self.markers}")
        print("The mission published all three RViz markers.", flush=True)
        goals_after_dance = self.goals_reached
        self.wait_for(lambda: self.goals_reached > goals_after_dance or self.covered,
                      "a frontier reached after Rudolph or map coverage", timeout=90)
        if self.goals_reached > goals_after_dance:
            print("Exploration reached another frontier after Rudolph.", flush=True)
        self.wait_for(lambda: self.covered and self.complete and self.state == "done",
                      "all reachable frontiers and mission completion", timeout=480)
        self.verify_hold("done", self.now(), 3.0)
        print("Exploration finished and the Gazebo base stayed stopped.", flush=True)


def main():
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise SystemExit("Set ROS_LOCALHOST_ONLY=1 for the Gazebo rehearsal.")
    rclpy.init()
    rehearsal = Rehearsal()
    try:
        rehearsal.run()
    finally:
        rehearsal.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
