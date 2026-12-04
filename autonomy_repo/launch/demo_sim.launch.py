"""Launch Gazebo with selectable geometric rehearsal or real camera inference."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def check_vision_course(context):
    if ((LaunchConfiguration("road_vision").perform(context) == "true"
            or LaunchConfiguration("detector_backend").perform(context) == "mobilenet")
            and LaunchConfiguration("course").perform(context) != "demo_arena"):
        raise ValueError("Camera vision currently requires course:=demo_arena")
    if LaunchConfiguration('detector_backend').perform(context) == 'mobilenet':
        return [LogInfo(msg='Real MobileNet: scene geometry supplies no detection labels. '
                        'The default pedestrian is a 30 cm 3D toy; recognition must be tested. '
                        'Rudolph is a 3D plush approximation; teddy-bear recognition must also be tested.')]
    return []


def generate_launch_description():
    course = LaunchConfiguration("course")
    real_detector = PythonExpression(["'", LaunchConfiguration("detector_backend"), "' == 'mobilenet'"])
    camera = PythonExpression(["'", LaunchConfiguration("road_vision"), "' == 'true' or '", LaunchConfiguration("detector_backend"), "' == 'mobilenet'"])
    demo_arena = PythonExpression(["'", course, "' == 'demo_arena'"])
    traffic = PythonExpression(["'", LaunchConfiguration("traffic_course"), "' == 'true' and '", course, "' != 'maze'"])
    return LaunchDescription([
        DeclareLaunchArgument("course", default_value="project_city", choices=["project_city", "maze", "demo_arena"]),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("road_vision", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("detector_backend", default_value="geometry", choices=["geometry", "mobilenet"]),
        DeclareLaunchArgument("detector_python", default_value="python3"),
        DeclareLaunchArgument("pedestrian_sdf", default_value=""),
        DeclareLaunchArgument("rudolph_sdf", default_value=""),
        DeclareLaunchArgument("camera_height", default_value="0.16"),
        DeclareLaunchArgument("camera_pitch", default_value="0.35"),
        OpaqueFunction(function=check_vision_course),
        DeclareLaunchArgument("gazebo_props", default_value="true"),
        DeclareLaunchArgument("auto_stop_sign", default_value="false"),
        DeclareLaunchArgument("pedestrian_trigger_distance", default_value="1.05"),
        DeclareLaunchArgument("stop_detection_distance", default_value="0.90"),
        DeclareLaunchArgument("rudolph_detection_distance", default_value="1.20"),
        DeclareLaunchArgument("traffic_course", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("lidar_guard", default_value="true"),
        DeclareLaunchArgument("clearance_window", default_value="7"),
        DeclareLaunchArgument("look_around", default_value="false"),
        DeclareLaunchArgument("explore_after_rudolph", default_value="true"),
        DeclareLaunchArgument("celebration_duration", default_value="4.0"),
        DeclareLaunchArgument("dashboard", default_value="false"),
        DeclareLaunchArgument("dashboard_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("dashboard_port", default_value="8080"),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("asl_tb3_sim"), "launch", [course, ".launch.py"]]),
            condition=UnlessCondition(demo_arena),
        ),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("autonomy_repo"), "launch", "demo_arena.launch.py"]),
            condition=IfCondition(demo_arena),
            launch_arguments={
                "road_vision": LaunchConfiguration("road_vision"),
                "camera_enabled": camera,
                "camera_height": LaunchConfiguration("camera_height"),
                "camera_pitch": LaunchConfiguration("camera_pitch"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PathJoinSubstitution([
                FindPackageShare("autonomy_repo"), "launch", "frontier_exploration.launch.py"
            ]),
            launch_arguments={
                "use_sim_time": "true",
                "rviz": LaunchConfiguration("rviz"),
                "explore_after_rudolph": LaunchConfiguration("explore_after_rudolph"),
                "celebration_duration": LaunchConfiguration("celebration_duration"),
                "lidar_guard": LaunchConfiguration("lidar_guard"),
                "clearance_window": LaunchConfiguration("clearance_window"),
                "road_vision": LaunchConfiguration("road_vision"),
                "road_vision_best_effort_camera": "true",
                "search_after_mapping": traffic,
                "look_around": LaunchConfiguration("look_around"),
                "dashboard": LaunchConfiguration("dashboard"),
                "dashboard_host": LaunchConfiguration("dashboard_host"),
                "dashboard_port": LaunchConfiguration("dashboard_port"),
                "dashboard_best_effort_camera": "true",
            }.items(),
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="demo_prop_bridge",
            arguments=[
                "/world/default/create@ros_gz_interfaces/srv/SpawnEntity"
                "@gz.msgs.EntityFactory@gz.msgs.Boolean",
                "/world/default/remove@ros_gz_interfaces/srv/DeleteEntity"
                "@gz.msgs.Entity@gz.msgs.Boolean",
            ],
            condition=IfCondition(LaunchConfiguration("gazebo_props")),
            output="screen",
        ),
        Node(
            package="autonomy_repo",
            executable="sim_detector.py",
            name=PythonExpression(["'sim_scene' if '", LaunchConfiguration("detector_backend"), "' == 'mobilenet' else 'mobilenet_detector'"]),
            parameters=[{
                "use_sim_time": True,
                "publish_detections": ParameterValue(PythonExpression(["not (", real_detector, ")"]), value_type=bool),
                "pedestrian_sdf": ParameterValue(LaunchConfiguration("pedestrian_sdf"), value_type=str),
                "rudolph_sdf": ParameterValue(LaunchConfiguration("rudolph_sdf"), value_type=str),
                "gazebo_props": LaunchConfiguration("gazebo_props"),
                "course": course,
                "auto_stop_sign": LaunchConfiguration("auto_stop_sign"),
                "pedestrian_trigger_distance": ParameterValue(LaunchConfiguration("pedestrian_trigger_distance"), value_type=float),
                "stop_detection_distance": ParameterValue(LaunchConfiguration("stop_detection_distance"), value_type=float),
                "rudolph_detection_distance": ParameterValue(LaunchConfiguration("rudolph_detection_distance"), value_type=float),
                "traffic_course": ParameterValue(traffic, value_type=bool),
            }],
            output="screen",
        ),
        Node(package="image_transport", executable="republish", name="mobilenet_image_compressor",
             arguments=["raw", "compressed"],
             remappings=[("in", "/detector_image"), ("out/compressed", "/detector_image/compressed")],
             parameters=[{"use_sim_time": True}],condition=IfCondition(real_detector),output="screen"),
        Node(package="autonomy_repo", executable="mobilenet_camera.py",
             prefix=[LaunchConfiguration("detector_python")],
             parameters=[{"use_sim_time": True, "target_classes": ["stop sign", "person", "teddy bear"]}],
             condition=IfCondition(real_detector), output="screen"),
    ])
