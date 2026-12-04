"""Launch the Gazebo world traced from the Saving Christmas handout."""

import json
import math
import tempfile
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def setup_arena(context):
    worlds = Path(get_package_share_directory("autonomy_repo")) / "worlds"
    with (worlds / "demo_arena.traffic.json").open() as layout_file:
        x, y = json.load(layout_file)["spawn"]
    if LaunchConfiguration('spawn_x').perform(context):
        x = float(LaunchConfiguration('spawn_x').perform(context))
    if LaunchConfiguration('spawn_y').perform(context):
        y = float(LaunchConfiguration('spawn_y').perform(context))
    robot_sdf = Path(get_package_share_directory("asl_tb3_sim")) / "models" / "asl_tb3.sdf"
    actions = []
    if LaunchConfiguration("camera_enabled").perform(context).lower() == "true":
        pitch = float(LaunchConfiguration("camera_pitch").perform(context))
        height = float(LaunchConfiguration("camera_height").perform(context))
        if not (0 < height < 1 and 0 <= pitch < 1.2):
            raise ValueError("camera_height must be 0–1 m and camera_pitch 0–1.2 rad downward")
        model = ElementTree.parse(robot_sdf)
        base = model.find("./model/link[@name='base_link']")
        base.append(ElementTree.fromstring(f"""
          <sensor name="road_camera" type="camera">
            <pose>0.08 0 {height} 0 {pitch} 0</pose>
            <always_on>true</always_on><update_rate>8</update_rate>
            <topic>/sim_camera/image</topic>
            <camera>
              <horizontal_fov>1.22</horizontal_fov>
              <image><width>640</width><height>480</height><format>R8G8B8</format></image>
              <clip><near>0.03</near><far>8</far></clip>
              <camera_info_topic>/sim_camera/camera_info</camera_info_topic>
              <optical_frame_id>road_camera_optical_frame</optical_frame_id>
              <noise><type>gaussian</type><mean>0</mean><stddev>0.003</stddev></noise>
            </camera>
          </sensor>"""))
        with tempfile.NamedTemporaryFile(prefix="demo-camera-", suffix=".sdf", delete=False) as output:
            model.write(output, encoding="utf-8", xml_declaration=True)
            robot_sdf = Path(output.name)

        def cleanup(_context):
            robot_sdf.unlink(missing_ok=True)
            return []

        actions.extend([
            LogInfo(msg=f"Simulated road camera model: {robot_sdf}"),
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
            Node(package="ros_gz_bridge", executable="parameter_bridge", name="road_camera_bridge",
                 arguments=["/sim_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
                            "/sim_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"],
                 parameters=[{"qos_overrides./image.publisher.reliability": "best_effort",
                              "qos_overrides./image.publisher.depth": 1}],
                 remappings=[("/sim_camera/image", "/image"), ("/sim_camera/camera_info", "/camera_info")]),
            Node(package="tf2_ros", executable="static_transform_publisher", name="road_camera_mount",
                 arguments=["0.08", "0", str(height), "0", str(pitch), "0", "base_link", "road_camera_link"]),
            Node(package="tf2_ros", executable="static_transform_publisher", name="road_camera_optical",
                 arguments=["0", "0", "0", str(-math.pi/2), "0", str(-math.pi/2),
                            "road_camera_link", "road_camera_optical_frame"]),
        ])
    actions.extend([
        AppendEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", str(worlds)),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("asl_tb3_sim"), "launch", "root.launch.py"]),
            launch_arguments={
                "world": str(worlds / "demo_arena.sdf"),
                "x_init": str(x),
                "y_init": str(y),
                "robot_sdf": str(robot_sdf),
            }.items(),
        ),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('spawn_x', default_value=''),
        DeclareLaunchArgument('spawn_y', default_value=''),
        DeclareLaunchArgument("road_vision", default_value="false"),
        DeclareLaunchArgument("camera_enabled", default_value=LaunchConfiguration("road_vision")),
        DeclareLaunchArgument("camera_height", default_value="0.16"),
        DeclareLaunchArgument("camera_pitch", default_value="0.35"),
        OpaqueFunction(function=setup_arena),
    ])
