#!/usr/bin/env bash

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

ros2 daemon stop || true
ros2 daemon start
