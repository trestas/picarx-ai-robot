#!/usr/bin/env bash
set -e

echo "=== FULL STACK START ==="

source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

~/robot_runtime/scripts/start_localization.sh

echo "Waiting for localization stack to settle..."
sleep 10

echo "Setting initial pose..."
ros2 service call /set_initial_pose nav2_msgs/srv/SetInitialPose "{
  pose: {
    header: {frame_id: map},
    pose: {
      pose: {
        position: {x: 0.0, y: 0.0, z: 0.0},
        orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
      },
      covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
                   0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
                   0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                   0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                   0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                   0.0, 0.0, 0.0, 0.0, 0.0, 0.068]
    }
  }
}" || true

ros2 service call /request_nomotion_update std_srvs/srv/Empty "{}" || true

echo "Waiting for map -> odom ..."
for i in $(seq 1 20); do
  if ros2 topic echo --once /amcl_pose >/dev/null 2>&1; then
    echo "AMCL pose received"
    break
  fi
  sleep 2
done

~/robot_runtime/scripts/start_navigation.sh

echo "=== FULL STACK READY ==="
echo "Now you can run exploration or navigate_to_pose"
