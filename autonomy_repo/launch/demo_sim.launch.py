"""Launch Gazebo, frontier exploration and a simulated MobileNet detector."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world_launch = [LaunchConfiguration("course"), ".launch.py"]
    traffic = PythonExpression([
        "'", LaunchConfiguration("traffic_course"), "' == 'true' and '",
        LaunchConfiguration("course"), "' == 'project_city'",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("course", default_value="project_city", choices=["project_city", "maze"]),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("gazebo_props", default_value="true"),
        DeclareLaunchArgument("auto_stop_sign", default_value="false"),
        DeclareLaunchArgument("traffic_course", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("lidar_guard", default_value="true"),
        DeclareLaunchArgument("explore_after_rudolph", default_value="true"),
        DeclareLaunchArgument("celebration_duration", default_value="4.0"),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("asl_tb3_sim"), "launch", world_launch]),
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
                "search_after_mapping": traffic,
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
                "auto_stop_sign": LaunchConfiguration("auto_stop_sign"),
                "traffic_course": ParameterValue(traffic, value_type=bool),
            }],
            output="screen",
        ),
    ])
