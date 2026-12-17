#!/usr/bin/env bash
set -euo pipefail

echo "Зупиняю процеси симуляції (Gazebo, SITL, MAVROS, ROS 2)..."

for pattern in \
  "r02_mission_node" \
  "r02_mission.launch.py" \
  "mavros_node" \
  "parameter_bridge" \
  "rviz2" \
  "sim_vehicle.py" \
  "mavproxy.py" \
  "arducopter" \
  "gz sim" \
  "ruby.*gz sim"
do
  pkill -f "$pattern" 2>/dev/null || true
done

sleep 1
echo "Готово, усе зупинено."
