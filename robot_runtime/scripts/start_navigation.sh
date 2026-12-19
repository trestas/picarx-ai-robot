#!/usr/bin/env bash
set -e

echo "=== STARTING NAVIGATION PHASE ==="

source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

activate_node () {
  local node_name="$1"
  local state
  state=$(ros2 lifecycle get "$node_name" 2>/dev/null || true)

  echo "--- $node_name : $state"

  if echo "$state" | grep -q "unconfigured"; then
    ros2 lifecycle set "$node_name" configure || true
    ros2 lifecycle set "$node_name" activate || true
  elif echo "$state" | grep -q "inactive"; then
    ros2 lifecycle set "$node_name" activate || true
  elif echo "$state" | grep -q "active"; then
    echo "$node_name already active"
  else
    echo "Unknown state for $node_name"
  fi
}

activate_node /planner_server
activate_node /controller_server
activate_node /behavior_server
activate_node /bt_navigator

echo "--- Final lifecycle states ---"
ros2 lifecycle get /planner_server || true
ros2 lifecycle get /controller_server || true
ros2 lifecycle get /behavior_server || true
ros2 lifecycle get /bt_navigator || true

echo "--- Navigation actions ---"
ros2 action list | grep navigate || true

echo "=== NAVIGATION PHASE DONE ==="
