#!/usr/bin/env bash

MAP_DIR=/home/arvydas/14_map_save/maps
TIMESTAMP=$(date +%Y%m%d_%H%M%S)

echo "=== SAVING MAP ==="

# Backup old map
if [ -f "$MAP_DIR/room_map.yaml" ]; then
    cp "$MAP_DIR/room_map.yaml" "$MAP_DIR/room_map_backup_${TIMESTAMP}.yaml"
    cp "$MAP_DIR/room_map.pgm"  "$MAP_DIR/room_map_backup_${TIMESTAMP}.pgm"
    echo "Backup: room_map_backup_${TIMESTAMP}"
fi

source /opt/ros/jazzy/setup.bash
source /home/arvydas/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

ros2 run nav2_map_server map_saver_cli \
  -f "$MAP_DIR/room_map" \
  --ros-args -p save_map_timeout:=5.0

echo ""
echo "=== ŽEMĖLAPIS IŠSAUGOTAS: $MAP_DIR/room_map.yaml ==="
echo "Patikrink: ls -la $MAP_DIR/"
