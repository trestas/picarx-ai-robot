#!/usr/bin/env bash
set -e

source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

mkdir -p /home/arvydas/robot_runtime/logs

gnome-terminal -- bash -lc 'source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 base_link base_footprint'
gnome-terminal -- bash -lc 'source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; ros2 run tf2_ros static_transform_publisher 0 0 0.12 0 0 3.14159 base_link laser'
gnome-terminal -- bash -lc 'source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; ros2 run tf2_ros static_transform_publisher 0 0 0.05 0 0 0 base_link imu_link'

gnome-terminal -- bash -lc "source /home/arvydas/03_picarx_base_hw/.venv/bin/activate; source /opt/ros/jazzy/setup.bash; source /home/arvydas/ros2_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; sudo -E bash -c 'source /opt/ros/jazzy/setup.bash && source /home/arvydas/ros2_ws/install/setup.bash && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && ros2 run picarx_control imu_node'"

gnome-terminal -- bash -lc 'source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; ros2 run robot_localization ekf_node --ros-args --params-file /home/arvydas/12_robot_localization/config/ekf_imu.yaml'

gnome-terminal -- bash -lc "source /home/arvydas/03_picarx_base_hw/.venv/bin/activate; source /opt/ros/jazzy/setup.bash; source /home/arvydas/ros2_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; ros2 launch sllidar_ros2 sllidar_a1_launch.py"

gnome-terminal -- bash -lc 'source /opt/ros/jazzy/setup.bash; source /home/arvydas/ros2_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; ros2 launch nav2_bringup bringup_launch.py map:=/home/arvydas/14_map_save/maps/room_map.yaml params_file:=/home/arvydas/16_navigation/config/nav2_params.yaml use_sim_time:=false'

gnome-terminal -- bash -lc "source /home/arvydas/03_picarx_base_hw/.venv/bin/activate; source /opt/ros/jazzy/setup.bash; source /home/arvydas/ros2_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; sudo -E bash -c 'source /opt/ros/jazzy/setup.bash && source /home/arvydas/ros2_ws/install/setup.bash && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && ros2 run picarx_control cmd_vel_bridge_node'"
