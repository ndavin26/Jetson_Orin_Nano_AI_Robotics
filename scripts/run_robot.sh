#!/usr/bin/env bash
set -euo pipefail
ROOT="$(dirname "$0")/.."
cd "$ROOT/ros2_ws"
source install/setup.bash
ros2 launch jetson_ai_nav_robot robot.launch.py
