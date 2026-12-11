#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /home/liyong/Projects/lekiwi-ros2-humble/.venvs/ros2/bin/activate
cd /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws
python -m colcon build --symlink-install --packages-select lekiwi_ros2_bridge
