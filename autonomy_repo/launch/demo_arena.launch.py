"""Launch the Gazebo world traced from the Saving Christmas handout."""

import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    worlds = Path(get_package_share_directory("autonomy_repo")) / "worlds"
    with (worlds / "demo_arena.traffic.json").open() as layout_file:
        x, y = json.load(layout_file)["spawn"]
    return LaunchDescription([
        AppendEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", str(worlds)),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare("asl_tb3_sim"), "launch", "root.launch.py"]),
            launch_arguments={
                "world": str(worlds / "demo_arena.sdf"),
                "x_init": str(x),
                "y_init": str(y),
            }.items(),
        ),
    ])
