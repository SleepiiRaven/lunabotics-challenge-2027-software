#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$SCRIPT_DIR/ros2"

cd "$WORKSPACE_DIR"
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --build-base build --install-base install
source install/setup.bash

# Navigation must be the only publisher commanding the wheels.
exec ros2 launch lunabotics_sim gazebo_model.launch.py "$@"
