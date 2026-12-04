#!/usr/bin/env python3
"""Saving Christmas demo: exploration plus stop sign / pedestrian / Rudolph handling.

Simulation (after `ros2 launch asl_tb3_sim maze.launch.py`):
    ros2 launch autonomy_repo frontier_exploration.launch.py

Real robot (after bringup and the detector are running on the robot):
    ros2 launch autonomy_repo frontier_exploration.launch.py use_sim_time:=false

Switches:
    rviz:=false             don't open RViz
    state_publisher:=false  if something else already publishes /state
    mission:=false          exploration only, no detection handling
    explore_after_rudolph:=true  wait for exploration to finish after the find
    celebration_duration:=4.0    enable a short in-place dance
    dashboard:=true         serve the live web dashboard on http://localhost:8080
                            (dashboard_host:=0.0.0.0 lets other computers open it)
    road_vision:=true       process the physical camera's /image for road paint
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    sim_time = {"use_sim_time": use_sim_time}
    celebration = {
        "celebration_duration": ParameterValue(LaunchConfiguration("celebration_duration"), value_type=float)
    }
    clearance = {
        "clearance_window": ParameterValue(LaunchConfiguration("clearance_window"), value_type=int)
    }

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("state_publisher", default_value="true"),
            DeclareLaunchArgument("mission", default_value="true"),
            DeclareLaunchArgument("detector_node", default_value="/mobilenet_detector"),
            DeclareLaunchArgument("detector_class_topic", default_value="/detector_class"),
            DeclareLaunchArgument("explore_after_rudolph", default_value="false"),
            DeclareLaunchArgument("celebration_duration", default_value="0.0"),
            DeclareLaunchArgument("lidar_guard", default_value="false"),
            DeclareLaunchArgument("search_after_mapping", default_value="false"),
            DeclareLaunchArgument("look_around", default_value="true"),
            DeclareLaunchArgument("clearance_window", default_value="7"),
            DeclareLaunchArgument("dashboard", default_value="false"),
            DeclareLaunchArgument("dashboard_host", default_value="127.0.0.1"),
            DeclareLaunchArgument("dashboard_port", default_value="8080"),
            DeclareLaunchArgument("dashboard_best_effort_camera", default_value="false"),
            DeclareLaunchArgument("road_vision", default_value="false"),
            DeclareLaunchArgument("road_vision_best_effort_camera", default_value="true"),

            IncludeLaunchDescription(
                PathJoinSubstitution(
                    [FindPackageShare("asl_tb3_sim"), "launch", "rviz.launch.py"]
                ),
                launch_arguments={
                    "config": PathJoinSubstitution(
                        [FindPackageShare("autonomy_repo"), "rviz", "default.rviz"]
                    ),
                    "use_sim_time": use_sim_time,
                }.items(),
                condition=IfCondition(LaunchConfiguration("rviz")),
            ),

            # /state from TF
            Node(
                executable="state_publisher.py",
                package="asl_tb3_lib",
                parameters=[sim_time],
                condition=IfCondition(LaunchConfiguration("state_publisher")),
            ),

            Node(
                executable="navigator.py",
                package="autonomy_repo",
                parameters=[sim_time, celebration, clearance, {
                    "lidar_guard": LaunchConfiguration("lidar_guard"),
                }],
                output="screen",
            ),

            Node(
                executable="frontier_exploration.py",
                package="autonomy_repo",
                parameters=[sim_time, clearance, {
                    "search_after_mapping": LaunchConfiguration("search_after_mapping"),
                    "look_around": LaunchConfiguration("look_around"),
                }],
                output="screen",
            ),

            Node(
                executable="mission_manager.py",
                package="autonomy_repo",
                parameters=[sim_time, celebration, {
                    "detector_node": LaunchConfiguration("detector_node"),
                    "explore_after_rudolph": LaunchConfiguration("explore_after_rudolph"),
                }],
                remappings=[("/detector_class", LaunchConfiguration("detector_class_topic"))],
                output="screen",
                condition=IfCondition(LaunchConfiguration("mission")),
            ),

            Node(
                executable="road_marking_detector.py",
                package="autonomy_repo",
                parameters=[sim_time, {
                    "best_effort_camera": ParameterValue(
                        LaunchConfiguration("road_vision_best_effort_camera"), value_type=bool),
                }],
                output="screen",
                condition=IfCondition(LaunchConfiguration("road_vision")),
            ),

            # Listen-only web dashboard; it publishes nothing.
            Node(
                executable="dashboard.py",
                package="autonomy_repo",
                parameters=[sim_time, {
                    "host": LaunchConfiguration("dashboard_host"),
                    "port": ParameterValue(LaunchConfiguration("dashboard_port"), value_type=int),
                    "best_effort_camera": ParameterValue(LaunchConfiguration("dashboard_best_effort_camera"), value_type=bool),
                }],
                output="screen",
                condition=IfCondition(LaunchConfiguration("dashboard")),
            ),
        ]
    )
