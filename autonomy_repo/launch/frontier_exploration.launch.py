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
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    sim_time = {"use_sim_time": use_sim_time}

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("state_publisher", default_value="true"),
            DeclareLaunchArgument("mission", default_value="true"),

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
                parameters=[sim_time],
                output="screen",
            ),

            Node(
                executable="frontier_exploration.py",
                package="autonomy_repo",
                parameters=[sim_time],
                output="screen",
            ),

            Node(
                executable="mission_manager.py",
                package="autonomy_repo",
                parameters=[sim_time],
                output="screen",
                condition=IfCondition(LaunchConfiguration("mission")),
            ),
        ]
    )
