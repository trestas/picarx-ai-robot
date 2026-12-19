#!/usr/bin/env bash
set -e

source ~/03_picarx_base_hw/.venv/bin/activate
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

source ~/18_openclaw_telegram/config/telegram.env
source ~/18_openclaw_telegram/config/llm.env

mkdir -p ~/18_openclaw_telegram/logs

python3 ~/18_openclaw_telegram/src/telegram_robot_agent.py \
  >> ~/18_openclaw_telegram/logs/telegram_agent.log 2>&1
