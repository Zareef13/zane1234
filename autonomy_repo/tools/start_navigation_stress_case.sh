#!/bin/bash
set -e
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
workspace=$(cd "$script_dir/../../../.." && pwd)
cd "$workspace"
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=197 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=nav_stress_197 GZ_PARTITION=nav_stress_197
export DISABLE_GUI=1 INSIDE_VM=1 LIBGL_ALWAYS_SOFTWARE=1
export DISPLAY=${DISPLAY:-:0}
exec ros2 launch "$script_dir/../launch/navigation_stress.launch.py" spawn_x:="$1" spawn_y:="$2" "${@:3}"
