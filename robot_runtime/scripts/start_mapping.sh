#!/usr/bin/env bash
set -e

LOG_DIR=/home/arvydas/robot_runtime/logs
mkdir -p "$LOG_DIR"

echo "=== STOPPING PREVIOUS STACK ==="
~/robot_runtime/scripts/stop_robot.sh || true
sleep 2

echo "=== STARTING TF PUBLISHERS ==="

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

echo "=== STARTING SENSORS ==="

nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run picarx_control imu_node
' > "$LOG_DIR/imu_node.log" 2>&1 &

nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run picarx_control wheel_odometry_node
' > "$LOG_DIR/wheel_odometry.log" 2>&1 &

sleep 2

echo "=== STARTING EKF ==="

nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run robot_localization ekf_node --ros-args --params-file /home/arvydas/12_robot_localization/config/ekf_imu.yaml
' > "$LOG_DIR/ekf.log" 2>&1 &

echo "=== STARTING LIDAR ==="

nohup bash -lc '
source /home/arvydas/03_picarx_base_hw/.venv/bin/activate
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch sllidar_ros2 sllidar_a1_launch.py
' > "$LOG_DIR/lidar.log" 2>&1 &

sleep 3

echo "=== STARTING CMD_VEL BRIDGE ==="

nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run picarx_control cmd_vel_bridge_node
' > "$LOG_DIR/cmd_vel_bridge.log" 2>&1 &

sleep 2

echo "=== STARTING SLAM TOOLBOX (mapping mode) ==="

nohup bash -lc '
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=/home/arvydas/13_slam_toolbox/config/slam.yaml \
  use_sim_time:=false
' > "$LOG_DIR/slam.log" 2>&1 &

sleep 5

echo ""
echo "=== MAPPING STACK STARTED ==="
echo ""
echo "Valdymas roboto:"
echo "  source /opt/ros/jazzy/setup.bash && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
echo "  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/cmd_vel_nav"
echo ""
echo "Kai nuskanuosi kambarį, išsaugok žemėlapį:"
echo "  ~/robot_runtime/scripts/save_map.sh"
