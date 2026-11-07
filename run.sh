#!/usr/bin/env bash

set -e 

source ./install/setup.bash
ros2 launch vehicle_bringup drone_sim.launch.py "$@"
