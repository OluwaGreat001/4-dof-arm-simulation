#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /root/4_DOF_ARM_SIMULATION/install/setup.bash

until ros2 service list 2>/dev/null | grep -q "/spawn_entity"; do
  sleep 1
done

python3 /root/4_DOF_ARM_SIMULATION/setup_scene.py || true
python3 /root/4_DOF_ARM_SIMULATION/spawn_gazebo_scene.py
