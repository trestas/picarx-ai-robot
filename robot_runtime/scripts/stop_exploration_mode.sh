#!/bin/bash

echo "=== STOPPING EXPLORATION MODE ==="

pkill -f exploration_node.py || true

pkill -f nav2 || true
pkill -f bt_navigator || true
pkill -f controller_server || true
pkill -f planner_server || true
pkill -f behavior_server || true
pkill -f waypoint_follower || true
pkill -f velocity_smoother || true
pkill -f collision_monitor || true
pkill -f docking_server || true

pkill -f slam_toolbox || true
pkill -f ekf_node || true

pkill -f picarx || true
pkill -f hardware_bridge || true
pkill -f wheel_odometry || true
pkill -f imu_node || true
pkill -f sllidar || true

pkill -f ros2 || true

sleep 2

echo "=== ALL PROCESSES STOPPED ==="
