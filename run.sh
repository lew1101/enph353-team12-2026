#!/usr/bin/env bash

set -e 

source ./install/setup.bash
ros2 launch my_robot_bringup my_robot.launch.py
