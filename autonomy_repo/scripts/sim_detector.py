#!/usr/bin/env python3
"""Publish simulated detections and show the controlled props in Gazebo."""

import json
import math
from pathlib import Path
from xml.etree import ElementTree
from xml.sax.saxutils import escape

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from std_msgs.msg import Bool, String

from asl_tb3_lib.tf_utils import quaternion_to_yaw
from asl_tb3_msgs.msg import TurtleBotState
from mission_rules import PERSON, RUDOLPH, STOP


PROP_NAMES = {PERSON: "demo_pedestrian", RUDOLPH: "demo_rudolph"}
CITY_SIGN_POSITION = (3.55, 1.40)
CITY_SIGNS = {
    "stop_northeast": (3.45, 2.67),
    "stop_west": (0.14, 1.83),
    "stop_south": (1.55, 0.14),
}
CITY_CROSSINGS = ((3.19, 2.26), (2.34, 1.16), (0.28, 0.88))
CITY_RUDOLPH = (0.45, 0.35)


def course_walls(world_file):
    for model in ElementTree.parse(world_file).find("world").findall("model"):
        if not model.get("name", "").startswith("wall_"):
            continue
        x, y, _, _, _, yaw = map(float, model.findtext("pose").split())
        half_length = float(model.findtext("./link/collision/geometry/box/size").split()[0]) / 2
        dx, dy = half_length * math.cos(yaw), half_length * math.sin(yaw)
        yield (x - dx, y - dy), (x + dx, y + dy)


def wall_between(origin, target, walls):
    x, y = origin
    dx, dy = target[0] - x, target[1] - y
    for (ax, ay), (bx, by) in walls:
        wx, wy = bx - ax, by - ay
        cross = dx * wy - dy * wx
        if abs(cross) < 1e-9:
            continue
        offset_x, offset_y = ax - x, ay - y
        sight = (offset_x * wy - offset_y * wx) / cross
        wall = (offset_x * dy - offset_y * dx) / cross
        if 0.0 < sight < 1.0 and 0.0 <= wall <= 1.0:
            return True
    return False


def prop_sdf(label):
    folder = "pedestrian" if label == PERSON else "rudolph"
    return (Path(get_package_share_directory("autonomy_repo")) /
            "worlds" / folder / "model.sdf").read_text()


def stop_sign_sdf(name, mesh, yaw=0.0):
    # Source OBJ uses Y for height. At the old .3 scale the red face was
    # above the road camera; orient the front toward the approach as well.
    return (
        f"<sdf version='1.8'><model name='{name}'><static>true</static>"
        f"<link name='sign'><visual name='mesh'><pose>0 0 -.06 1.57079632679 0 {yaw}</pose>"
        "<visibility_flags>2</visibility_flags>"
        f"<geometry><mesh><uri>{mesh}</uri><scale>.18 .18 .18</scale>"
        "</mesh></geometry><material><lighting>false</lighting><ambient>1 1 1 1</ambient>"
        "<diffuse>1 1 1 1</diffuse><emissive>1 1 1 1</emissive><pbr><metal>"
        f"<albedo_map>{mesh.rsplit('/', 1)[0]}/StopSign_Diffuse.png</albedo_map>"
        f"<emissive_map>{mesh.rsplit('/', 1)[0]}/StopSign_Diffuse.png</emissive_map>"
        "<metalness>0</metalness><roughness>1</roughness></metal></pbr>"
        "</material></visual></link></model></sdf>"
    )


class SimDetector(Node):
    def __init__(self):
        super().__init__("mobilenet_detector")
        self.declare_parameter("target_class", STOP)
        self.declare_parameter("target_classes", Parameter.Type.STRING_ARRAY)
        self.declare_parameter("threshold", 0.5)
        self.declare_parameter("visible_class", "")
        self.declare_parameter("visible_classes", Parameter.Type.STRING_ARRAY)
        self.declare_parameter("confidence", 0.95)
        self.declare_parameter("gazebo_props", False)
        self.declare_parameter("publish_detections", True)
        self.declare_parameter("pedestrian_sdf", "")
        self.declare_parameter("rudolph_sdf", "")
        self.declare_parameter("pedestrian_yaw", 0.0)
        for parameter in ("pedestrian_sdf", "rudolph_sdf"):
            path = self.get_parameter(parameter).value
            if path:
                ElementTree.parse(path)  # Fail at startup for missing or malformed assets.
        self.declare_parameter("course", "project_city")
        self.declare_parameter("auto_stop_sign", False)
        self.declare_parameter("traffic_course", False)
        self.declare_parameter("rudolph_position", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("pedestrian_trigger_distance", 1.05)
        self.declare_parameter("rudolph_detection_distance", 1.20)
        self.declare_parameter("stop_detection_distance", .90)
        self.declare_parameter("camera_horizontal_fov", 1.22)
        self.pose = None
        self.localized = False
        self.props = {}
        self.pending = set()
        self.gazebo_props = self.get_parameter("gazebo_props").value
        self.course = self.get_parameter("course").value
        self.auto_stop_sign = self.course == "project_city" and self.get_parameter("auto_stop_sign").value
        self.traffic_course = self.gazebo_props and self.get_parameter("traffic_course").value
        self.sign_yaws = {}
        self.crossings_seen = set()
        self.crossing = None
        self.crossing_started = None
        self.next_crossing_time = 0.0
        if self.traffic_course:
            worlds = Path(get_package_share_directory("asl_tb3_sim")) / "worlds"
            self.sign_mesh = escape((worlds / "stop_sign" / "stopsign.obj").as_uri())
            self.signs = CITY_SIGNS
            self.crossings = CITY_CROSSINGS
            self.rudolph = CITY_RUDOLPH
            self.original_sign = CITY_SIGN_POSITION
            if self.course == "demo_arena":
                worlds = Path(get_package_share_directory("autonomy_repo")) / "worlds"
                with (worlds / "demo_arena.traffic.json").open() as layout_file:
                    layout = json.load(layout_file)
                self.signs = layout["stop_signs"]
                self.sign_yaws = layout.get("stop_sign_yaws", {})
                self.crossings = layout["pedestrian_crossings"]
                self.rudolph = layout["rudolph"]
                self.original_sign = None
            self.walls = list(course_walls(worlds / f"{self.course}.sdf"))
        if self.gazebo_props:
            self.spawn = self.create_client(SpawnEntity, "/world/default/create")
            self.remove = self.create_client(DeleteEntity, "/world/default/remove")
        if self.gazebo_props or self.auto_stop_sign:
            self.create_subscription(PoseStamped, "/sim/pose", self.on_pose, qos_profile_sensor_data)
        if self.auto_stop_sign or self.traffic_course:
            self.create_subscription(TurtleBotState, "/state", self.on_state, 10)

        self.publish_detections = self.get_parameter("publish_detections").value
        self.bool_pub = self.create_publisher(Bool, "/detector_bool", 10) if self.publish_detections else None
        self.class_pub = self.create_publisher(String, "/detector_class", 10) if self.publish_detections else None
        self.create_timer(0.2, self.publish_frame)

    def publish_frame(self):
        visible = self.get_parameter_or("visible_classes").value or [
            self.get_parameter("visible_class").value
        ]
        targets = self.get_parameter_or("target_classes").value or [
            self.get_parameter("target_class").value
        ]
        visible = set(visible)
        if self.traffic_course and self.localized:
            visible.update(self.traffic_labels())
        elif self.auto_stop_sign and self.localized and self.near(CITY_SIGN_POSITION):
            visible.add(STOP)
        if self.gazebo_props:
            self.update_props(visible)
            visible.difference_update(PROP_NAMES)
            visible.update(self.visible_props())
        if not self.publish_detections:
            return  # Scene management only; never bypass camera recognition.
        detected = visible.intersection(targets)
        if self.get_parameter("confidence").value <= self.get_parameter("threshold").value:
            detected.clear()
        self.bool_pub.publish(Bool(data=bool(detected)))
        for label in sorted(detected):
            self.class_pub.publish(String(data=label))

    def on_pose(self, msg):
        self.pose = msg.pose

    def on_state(self, _msg):
        self.localized = True

    def visible_props(self):
        if PERSON in self.props:
            yield PERSON
        if RUDOLPH in self.props and self.can_see(self.props[RUDOLPH],
                self.get_parameter("rudolph_detection_distance").value):
            yield RUDOLPH

    def near(self, position, distance=0.55):
        return self.pose is not None and math.dist(
            position, (self.pose.position.x, self.pose.position.y)
        ) <= distance

    def can_see(self, position, distance=0.55):
        if not self.near(position, distance):
            return False
        origin = (self.pose.position.x, self.pose.position.y)
        bearing = math.atan2(position[1]-origin[1], position[0]-origin[0])
        yaw = quaternion_to_yaw(self.pose.orientation)
        relative = math.atan2(math.sin(bearing-yaw), math.cos(bearing-yaw))
        if abs(relative) > self.get_parameter("camera_horizontal_fov").value/2:
            return False
        return not self.traffic_course or not wall_between(origin, position, self.walls)

    def traffic_labels(self):
        for name, position in self.signs.items():
            if name not in self.pending and name not in self.props:
                sdf = stop_sign_sdf(name, self.sign_mesh, self.sign_yaws.get(name, 0.0))
                self.place_prop(name, name, position, sdf)
        sign_positions = (self.props[name] for name in self.signs if name in self.props)
        original_visible = self.original_sign is not None and self.can_see(self.original_sign)
        if original_visible or any(self.can_see(position, self.get_parameter("stop_detection_distance").value) for position in sign_positions):
            yield STOP
        yield RUDOLPH

        now = self.get_clock().now().nanoseconds * 1e-9
        if self.crossing is not None and PERSON in self.props:
            if self.crossing_started is None:
                self.crossing_started = now
            elif now - self.crossing_started >= 7.0:
                self.crossing = self.crossing_started = None
                self.next_crossing_time = now + 12.0
        if self.crossing is None and now >= self.next_crossing_time:
            for index, position in enumerate(self.crossings):
                if index not in self.crossings_seen and self.can_see(position, self.get_parameter("pedestrian_trigger_distance").value):
                    self.crossings_seen.add(index)
                    self.crossing = position
                    break
        if self.crossing is not None:
            yield PERSON

    def update_props(self, visible):
        for label, name in PROP_NAMES.items():
            if label in self.pending or (label in visible) == (label in self.props):
                continue
            self.change_prop(label, name, label in visible)

    def change_prop(self, label, name, present):
        position = None
        if present:
            if self.pose is None:
                return
            yaw = quaternion_to_yaw(self.pose.orientation)
            position = (
                self.pose.position.x + 0.45 * math.cos(yaw),
                self.pose.position.y + 0.45 * math.sin(yaw),
            )
            fixed = self.get_parameter_or("rudolph_position").value
            if label == RUDOLPH and fixed is not None and len(fixed) == 2:
                position = tuple(fixed)
            elif label == RUDOLPH and self.traffic_course:
                position = self.rudolph
            elif label == PERSON and self.crossing is not None:
                position = self.crossing
            path = self.get_parameter("pedestrian_sdf" if label == PERSON else "rudolph_sdf").value
            sdf = Path(path).read_text() if path else prop_sdf(label)
            yaw = self.get_parameter("pedestrian_yaw").value if label == PERSON else 0.
            self.place_prop(label, name, position, sdf, yaw=yaw)
            return
        else:
            if not self.remove.service_is_ready():
                return
            request = DeleteEntity.Request(entity=Entity(name=name, type=Entity.MODEL))
            future = self.remove.call_async(request)
        self.pending.add(label)
        future.add_done_callback(lambda result: self.prop_changed(label, position, result))

    def place_prop(self, label, name, position, sdf, yaw=0.0):
        if not self.spawn.service_is_ready():
            return
        request = SpawnEntity.Request()
        request.entity_factory.name = name
        model = ElementTree.fromstring(sdf)
        model.find('model').set('name', name)
        request.entity_factory.sdf = ElementTree.tostring(model, encoding='unicode')
        request.entity_factory.pose.position.x, request.entity_factory.pose.position.y = position
        request.entity_factory.pose.orientation.z = math.sin(yaw/2)
        request.entity_factory.pose.orientation.w = math.cos(yaw/2)
        self.pending.add(label)
        future = self.spawn.call_async(request)
        future.add_done_callback(lambda result: self.prop_changed(label, position, result))

    def prop_changed(self, label, position, result):
        self.pending.discard(label)
        if result.exception() is not None or not result.result().success:
            self.get_logger().warn(f"Gazebo did not update {label}", throttle_duration_sec=5.0)
        elif position is None:
            self.props.pop(label, None)
            self.get_logger().info(f"Removed {label} from Gazebo")
        else:
            self.props[label] = position
            self.get_logger().info(f"Placed {label} in Gazebo at ({position[0]:.2f}, {position[1]:.2f})")


def main():
    rclpy.init()
    node = SimDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
