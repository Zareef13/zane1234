"""Launch Gazebo, frontier exploration and a simulated MobileNet detector."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    course = LaunchConfiguration("course")
    demo_arena = PythonExpression(["'", course, "' == 'demo_arena'"])
    traffic = PythonExpression(["'", LaunchConfiguration("traffic_course"), "' == 'true' and '", course, "' != 'maze'"])
    clearance = PythonExpression([
        "5 if '", course, "' == 'demo_arena' and '", LaunchConfiguration("lidar_guard"), "' == 'true' else 7",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("course", default_value="project_city", choices=["project_city", "maze", "demo_arena"]),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("gazebo_props", default_value="true"),
        DeclareLaunchArgument("auto_stop_sign", default_value="false"),
        DeclareLaunchArgument("traffic_course", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("lidar_guard", default_value="true"),
        DeclareLaunchArgument("look_around", default_value="false"),
        DeclareLaunchArgument("explore_after_rudolph", default_value="true"),
        DeclareLaunchArgument("celebration_duration", default_value="4.0"),
        DeclareLaunchArgument("dashboard", default_value="false"),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("asl_tb3_sim"), "launch", [course, ".launch.py"]]),
            condition=UnlessCondition(demo_arena),
        ),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("autonomy_repo"), "launch", "demo_arena.launch.py"]),
            condition=IfCondition(demo_arena),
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
                "clearance_window": clearance,
                "search_after_mapping": traffic,
                "look_around": LaunchConfiguration("look_around"),
                "dashboard": LaunchConfiguration("dashboard"),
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
            parameters=[{
                "use_sim_time": True,
                "gazebo_props": LaunchConfiguration("gazebo_props"),
                "course": course,
                "auto_stop_sign": LaunchConfiguration("auto_stop_sign"),
                "traffic_course": ParameterValue(traffic, value_type=bool),
            }],
            output="screen",
        ),
    ])
