#!/bin/bash

source /home/arvydas/03_picarx_base_hw/.venv/bin/activate
source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

python3 /home/arvydas/18_openclaw_telegram/src/manual_drive_node.py

