#!/usr/bin/env bash
# Launch the stationary Rudolph preview with its complete local environment.
set -e
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace="$(cd -- "$script_dir/../../../.." && pwd)"
cd "$workspace"
source /opt/ros/humble/setup.bash
if [[ ! -f install/local_setup.bash ]]; then
  echo 'Build the ROS workspace first; install/local_setup.bash is missing.' >&2
  exit 1
fi
source install/local_setup.bash
detector_python="${DETECTOR_PYTHON:-/tmp/detector-check-env/bin/python}"
if [[ ! -x "$detector_python" ]]; then
  echo "Missing detector interpreter: $detector_python. See src/zane1234/MOBILENET_SIM.md for setup." >&2
  exit 1
fi
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=mobilenet_camera_check_96 GZ_PARTITION=mobilenet_camera_check_96
export FASTRTPS_DEFAULT_PROFILES_FILE="$workspace/src/zane1234/autonomy_repo/configs/vision_fastdds.xml"
export TORCH_HOME=/tmp/detector-check-weights
export INSIDE_VM=1 LIBGL_ALWAYS_SOFTWARE=1
unset DISABLE_GUI
printf '%s\n' 'Starting Gazebo and RViz for the stationary Rudolph preview. Dashboard: http://localhost:8081' 'Enable raw/detector camera panels. Stop with Ctrl+C in this terminal.'
exec ros2 launch autonomy_repo mobilenet_sim_test.launch.py \
  detector_python:="$detector_python" \
  preview_rudolph:=true camera_pitch:=0.0 \
  dashboard:=true dashboard_port:=8081 rviz:=true
