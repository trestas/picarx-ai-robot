#!/usr/bin/env bash
# Server for the Android app (port 8090). Drives nothing until the app asks for it.
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
exec ros2 run picarx_control app_server_node "$@"
