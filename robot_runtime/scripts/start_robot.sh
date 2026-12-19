#!/usr/bin/env bash
set -e

LOG_DIR=/home/arvydas/robot_runtime/logs
mkdir -p "$LOG_DIR"

echo "=== STARTING PICAR-X ROBOT STACK (HEADLESS MODE) ==="

# švarus restart
pkill -f static_transform_publisher || true
pkill -f imu_node || true
pkill -f ekf_node || true
pkill -f sllidar || true
pkill -f nav2 || true
pkill -f map_server || true
pkill -f amcl || true
pkill -f controller_server || true
pkill -f planner_server || true
pkill -f bt_navigator || true
pkill -f cmd_vel_bridge_node || true
pkill -f wheel_odometry_node || true

sleep 2

# 1. base_link -> base_footprint
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 base_link base_footprint
' > "$LOG_DIR/tf_base_footprint.log" 2>&1 &

# 2. base_link -> laser
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run tf2_ros static_transform_publisher 0 0 0.12 0 0 3.14159 base_link laser
' > "$LOG_DIR/tf_laser.log" 2>&1 &

# 3. base_link -> imu_link
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run tf2_ros static_transform_publisher 0 0 0.05 0 0 0 base_link imu_link
' > "$LOG_DIR/tf_imu.log" 2>&1 &

sleep 2

# 4. IMU node
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run picarx_control imu_node
' > "$LOG_DIR/imu_node.log" 2>&1 &

# 5. EKF
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run robot_localization ekf_node --ros-args --params-file /home/arvydas/12_robot_localization/config/ekf_imu.yaml
' > "$LOG_DIR/ekf.log" 2>&1 &

# 6. LiDAR
nohup bash -lc '
source /home/arvydas/03_picarx_base_hw/.venv/bin/activate
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch sllidar_ros2 sllidar_a1_launch.py
' > "$LOG_DIR/lidar.log" 2>&1 &

sleep 4

# 7. Nav2 bringup
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch nav2_bringup bringup_launch.py map:=/home/arvydas/14_map_save/maps/room_map.yaml params_file:=/home/arvydas/16_navigation/config/nav2_params.yaml use_sim_time:=false
' > "$LOG_DIR/nav2.log" 2>&1 &

sleep 4

# 8. cmd_vel bridge
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run picarx_control cmd_vel_bridge_node
' > "$LOG_DIR/cmd_vel_bridge.log" 2>&1 &

# 9. wheel odometry
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run picarx_control wheel_odometry_node
' > "$LOG_DIR/wheel_odometry.log" 2>&1 &

sleep 5

echo "=== ROBOT STACK STARTED ==="
echo "Logai: $LOG_DIR"
