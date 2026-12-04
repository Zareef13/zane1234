#!/bin/bash
# Three independent, navigation-only Gazebo starts; results and logs per case.
set -eo pipefail
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
workspace=$(cd "$script_dir/../../../.." && pwd)
cd "$workspace"
source /opt/ros/humble/setup.bash
source install/local_setup.bash
output=${1:-"$workspace/artifacts/navigation-stress-$(date +%Y%m%d-%H%M%S)"}
mkdir -p "$output"
output=$(cd "$output" && pwd)
unit=autonomy-navigation-stress
if systemctl --user is-active --quiet "$unit"; then
    echo "An isolated navigation stress run is already active; finish it first." >&2
    exit 1
fi
export ROS_DOMAIN_ID=197 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=nav_stress_197 GZ_PARTITION=nav_stress_197
export ROS_LOG_DIR="$output/ros-logs"
export DISABLE_GUI=1 INSIDE_VM=1 LIBGL_ALWAYS_SOFTWARE=1
cleanup() { systemctl --user stop "$unit" >/dev/null 2>&1 || true; }
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
failed=0
for entry in 'west:0.25:0.43' 'northwest:0.30:3.20' 'rudolph_bend:4.00:1.47'; do
    IFS=: read -r name spawn_x spawn_y <<< "$entry"
    # The case script sources the workspace inside the isolated user service.
    systemd-run --user --unit="$unit" --collect --property=KillMode=control-group \
      --setenv="ROS_DOMAIN_ID=$ROS_DOMAIN_ID" --setenv="ROS_LOCALHOST_ONLY=1" \
      --setenv="IGN_PARTITION=$IGN_PARTITION" --setenv="GZ_PARTITION=$GZ_PARTITION" \
      --setenv="ROS_LOG_DIR=$ROS_LOG_DIR" --setenv="DISABLE_GUI=1" \
      --setenv="INSIDE_VM=1" --setenv="LIBGL_ALWAYS_SOFTWARE=1" \
      /bin/bash "$script_dir/start_navigation_stress_case.sh" "$spawn_x" "$spawn_y"
    invocation=$(systemctl --user show "$unit" --property=InvocationID --value)
    python3 "$script_dir/../test/check_navigation_run.py" --seconds 180 --wall-timeout 600 \
      --output "$output/$name.json" || failed=1
    journalctl --user "_SYSTEMD_INVOCATION_ID=$invocation" --no-pager > "$output/$name.log"
    cleanup
 done
exit "$failed"
