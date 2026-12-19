#!/usr/bin/env bash
# base_node goes first: it stops the motors on SIGTERM.
for pattern in 'lib/picarx_control/[b]ase_node' 'lib/picarx_control/[l]idar_odom_node' \
  '[a]sync_slam_toolbox_node' '[e]kf_node' '[s]tatic_transform_publisher' \
  '[s]llidar_a1_launch' 'lib/sllidar_ros2/[s]llidar_node'; do
  pkill -TERM -f "$pattern"
done
sleep 3
echo "stopped"
