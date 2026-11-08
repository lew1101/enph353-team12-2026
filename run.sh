#!/usr/bin/env bash
set -e

cd "$(dirname "$0")"

source ./install/setup.bash
ros2 launch vehicle_bringup drone_sim.launch.py "$@"
