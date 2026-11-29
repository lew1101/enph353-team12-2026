#!/usr/bin/env bash
set -e

cd "$(dirname "$0")"

echo "[Graphics] $(glxinfo -B | sed -n 's/^OpenGL renderer string: //p')"

source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source install/setup.bash

ros2 launch vehicle_bringup drone_sim.launch.py "$@"
