#!/usr/bin/env bash
set -euo pipefail
cd /root/4_DOF_ARM_SIMULATION
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch 4_dof_arm_moveit_config bringup.launch.py 2>&1 | tee /tmp/bringup.log &
BRINGUP_PID=$!
trap 'kill ${BRINGUP_PID} 2>/dev/null || true' EXIT

echo "Waiting for /move_action..."
until ros2 action list 2>/dev/null | grep -q "/move_action"; do
  sleep 2
done
sleep 5

python3 run_pipe_stab.py
