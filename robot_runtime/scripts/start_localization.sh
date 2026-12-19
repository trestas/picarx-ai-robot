#!/usr/bin/env bash
set -e

LOG_DIR=/home/arvydas/robot_runtime/logs
mkdir -p "$LOG_DIR"

echo "=== STARTING LOCALIZATION STACK ==="

~/robot_runtime/scripts/stop_robot.sh || true
sleep 2

# TF
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 base_link base_footprint
' > "$LOG_DIR/tf_base_footprint.log" 2>&1 &

nohup bash -lc '
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run tf2_ros static_transform_publisher 0 0 0.12 0 0 3.14159 base_link laser
' > "$LOG_DIR/tf_laser.log" 2>&1 &

nohup bash -lc '
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run tf2_ros static_transform_publisher 0 0 0.05 0 0 0 base_link imu_link
' > "$LOG_DIR/tf_imu.log" 2>&1 &

sleep 2

# IMU
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run picarx_control imu_node
' > "$LOG_DIR/imu_node.log" 2>&1 &

# wheel odometry
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run picarx_control wheel_odometry_node
' > "$LOG_DIR/wheel_odometry.log" 2>&1 &

sleep 2

# EKF
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run robot_localization ekf_node --ros-args --params-file /home/arvydas/12_robot_localization/config/ekf_imu.yaml
' > "$LOG_DIR/ekf.log" 2>&1 &

# LiDAR
nohup bash -lc '
source /home/arvydas/03_picarx_base_hw/.venv/bin/activate
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch sllidar_ros2 sllidar_a1_launch.py
' > "$LOG_DIR/lidar.log" 2>&1 &

sleep 4

# Nav2 bringup
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch nav2_bringup bringup_launch.py \
map:=/home/arvydas/14_map_save/maps/room_map.yaml \
params_file:=/home/arvydas/16_navigation/config/nav2_params.yaml \
use_sim_time:=false
' > "$LOG_DIR/nav2.log" 2>&1 &

sleep 4

# cmd_vel bridge
nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run picarx_control cmd_vel_bridge_node
' > "$LOG_DIR/cmd_vel_bridge.log" 2>&1 &

echo "=== LOCALIZATION STACK STARTED ==="
echo "Toliau vykdyk:"
echo "1) ~/robot_runtime/scripts/start_full_stack.sh"
echo "arba ranka: set_initial_pose -> palaukti map->odom -> start_navigation.sh"
