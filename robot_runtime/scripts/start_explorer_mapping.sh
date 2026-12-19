#!/usr/bin/env bash
# Sensors, odometry and SLAM for the rebuilt system. Nothing here drives the robot:
# base_node moves only when something publishes /cmd_vel.
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

RUNTIME="$HOME/robot_runtime"
LOG="$RUNTIME/logs/explorer"
mkdir -p "$LOG"

"$RUNTIME/scripts/stop_explorer_mapping.sh" >/dev/null

run() {
  local name=$1
  shift
  nohup "$@" >"$LOG/$name.log" 2>&1 </dev/null &
}

# the lidar is mounted rotated 180 degrees about the vertical axis
run tf_laser ros2 run tf2_ros static_transform_publisher \
  --z 0.12 --yaw 3.14159 --frame-id base_link --child-frame-id laser
run tf_imu ros2 run tf2_ros static_transform_publisher \
  --z 0.05 --frame-id base_link --child-frame-id imu_link
run lidar ros2 launch sllidar_ros2 sllidar_a1_launch.py
sleep 4
run base ros2 run picarx_control base_node
run lidar_odom ros2 run picarx_control lidar_odom_node
run ekf ros2 run robot_localization ekf_node --ros-args --params-file "$RUNTIME/config/ekf_explorer.yaml"
sleep 5
run slam ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file "$RUNTIME/config/slam_explorer.yaml"
sleep 5
timeout 15 ros2 lifecycle set /slam_toolbox configure </dev/null
timeout 15 ros2 lifecycle set /slam_toolbox activate </dev/null
# the daemon would otherwise keep an SSH session open
ros2 daemon stop </dev/null >/dev/null 2>&1
echo "started, logs in $LOG"
