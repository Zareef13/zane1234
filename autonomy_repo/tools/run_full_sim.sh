#!/usr/bin/env bash
# Launch the complete autonomous arena demo with camera-based MobileNet inference.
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
printf '%s\n' \
  'Starting the full autonomous demo: Gazebo, RViz, exploration, traffic and camera vision.' \
  'Dashboard: http://localhost:8081 — enable the raw, detector and road-overlay cameras.' \
  'Rudolph handling still uses the teddy bear proxy class; it is not custom Rudolph recognition.' \
  'Stop the whole launch with Ctrl+C in this terminal.'
exec ros2 launch autonomy_repo demo_sim.launch.py \
  course:=demo_arena detector_backend:=mobilenet \
  detector_python:="$detector_python" \
  traffic_course:=true gazebo_props:=true \
  road_vision:=true lidar_guard:=true \
  explore_after_rudolph:=false celebration_duration:=4.0 \
  rviz:=true dashboard:=true dashboard_port:=8081 "$@"
