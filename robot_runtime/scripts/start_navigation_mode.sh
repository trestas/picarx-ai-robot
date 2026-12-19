#!/usr/bin/env bash
set -e

echo "=== STARTING EXPLORATION MODE ==="

export HOME=/home/arvydas
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

source "$HOME/03_picarx_base_hw/.venv/bin/activate"
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"

LOG_DIR="$HOME/robot_runtime/logs"
mkdir -p "$LOG_DIR"

echo "[1/8] Cleaning old ROS processes..."

PATTERNS=(
  "ekf_node"
  "slam_toolbox"
  "navigation_launch.py"
  "controller_server"
  "planner_server"
  "bt_navigator"
  "behavior_server"
  "collision_monitor"
  "velocity_smoother"
  "waypoint_follower"
  "route_server"
  "opennav_docking"
  "sllidar_node"
  "wheel_odometry_node"
  "hardware_bridge_node"
  "cmd_vel_bridge_node"
  "exploration_node.py"
)

kill_matching() {
  local sig="$1"

  for p in "${PATTERNS[@]}"; do
    mapfile -t PIDS < <(
      pgrep -f "$p" | grep -v "^$$$" || true
    )

    if [ "${#PIDS[@]}" -gt 0 ]; then
      kill "-$sig" "${PIDS[@]}" >/dev/null 2>&1 || true
    fi
  done
}

kill_matching TERM
sleep 2
kill_matching KILL
sleep 2

echo "[2/8] Starting base hardware / lidar / odometry stack..."
nohup "$HOME/robot_runtime/scripts/start_exploration_stack.sh" \
  > "$LOG_DIR/base_stack.log" 2>&1 &

sleep 6

#echo "[3/8] Starting EKF..."
#nohup ros2 run robot_localization ekf_node \
#  --ros-args \
#  --params-file "$HOME/12_robot_localization/config/ekf_imu.yaml" \
#  > "$LOG_DIR/ekf.log" 2>&1 &
#
#sleep 3

echo "[4/8] Starting SLAM Toolbox..."
nohup ros2 run slam_toolbox async_slam_toolbox_node \
  --ros-args \
  --params-file "$HOME/13_slam_toolbox/config/slam.yaml" \
  > "$LOG_DIR/slam.log" 2>&1 &

sleep 3

echo "[5/8] Activating SLAM Toolbox..."
ros2 lifecycle set /slam_toolbox configure || true
sleep 1
ros2 lifecycle set /slam_toolbox activate || true
sleep 3

echo "[6/8] Waiting for /map and TF..."
timeout 20 bash -c 'until ros2 topic echo --once /map >/dev/null 2>&1; do sleep 1; done' || {
  echo "ERROR: /map not available. Check $LOG_DIR/slam.log"
  exit 1
}

timeout 20 bash -c 'until ros2 run tf2_ros tf2_echo map odom >/tmp/tf_map_odom.log 2>&1; do sleep 1; done' || true
timeout 20 bash -c 'until ros2 run tf2_ros tf2_echo odom base_link >/tmp/tf_odom_base.log 2>&1; do sleep 1; done' || true

echo "[7/8] Starting Nav2..."
nohup ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=false \
  params_file:="$HOME/16_navigation/config/nav2_params.yaml" \
  > "$LOG_DIR/nav2.log" 2>&1 &

sleep 8

timeout 20 bash -c 'until ros2 topic echo --once /scan >/dev/null 2>&1; do sleep 1; done' || true
timeout 20 bash -c 'until ros2 topic echo --once /odometry/filtered >/dev/null 2>&1; do sleep 1; done' || true
timeout 20 bash -c 'until ros2 action list | grep -q "^/navigate_to_pose$"; do sleep 1; done' || true

#echo "[8/8] Starting exploration node..."
#nohup python3 "$HOME/picarx-ai-robot/stages/17_exploration/src/exploration_node.py" \
#  > "$LOG_DIR/exploration.log" 2>&1 &
#
#sleep 2
#
echo "=== STATUS ==="
echo "--- Nodes ---"
ros2 node list | grep -E "ekf|slam|wheel|bridge|nav|planner|controller|exploration" || true

echo "--- TF publishers ---"
ros2 topic info /tf -v | grep "Node name" || true

#echo "=== EXPLORATION MODE STARTED ==="
echo "Logs:"
echo "$LOG_DIR/base_stack.log"
echo "$LOG_DIR/ekf.log"
echo "$LOG_DIR/slam.log"
echo "$LOG_DIR/nav2.log"
echo "$LOG_DIR/exploration.log"
