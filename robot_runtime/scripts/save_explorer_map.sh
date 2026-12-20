#!/usr/bin/env bash
# Save the current map before stopping: it is lost when slam_toolbox exits.
# Writes <name>.pgm + <name>.yaml (image) and <name>.posegraph + .data (to resume SLAM).
# Usage: save_explorer_map.sh [name]
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

MAPS="$HOME/robot_runtime/maps"
mkdir -p "$MAPS"
BASE="$MAPS/${1:-map_$(date +%Y%m%d_%H%M%S)}"

timeout 30 ros2 run nav2_map_server map_saver_cli -f "$BASE" </dev/null >/dev/null 2>&1
timeout 30 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$BASE'}" </dev/null >/dev/null 2>&1
ros2 daemon stop </dev/null >/dev/null 2>&1

for ext in pgm yaml posegraph data; do
  [ -s "$BASE.$ext" ] || { echo "NOT saved: $BASE.$ext is missing" >&2; exit 1; }
done
echo "saved $BASE (.pgm .yaml .posegraph .data)"
