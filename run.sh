#!/usr/bin/env bash
set -e

cd "$(dirname "$0")"

if [[ -n ${DISPLAY:-} ]] && [[ $(uname -r) == *microsoft* ]]; then
    # Gazebo's Qt GUI can fail to create an EGL context under WSLg.
    export QT_XCB_GL_INTEGRATION="${QT_XCB_GL_INTEGRATION:-xcb_glx}"
fi

echo "[Graphics] $(glxinfo -B | sed -n 's/^OpenGL renderer string: //p')"

source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source install/setup.bash

ros2 launch vehicle_bringup drone_sim.launch.py "$@"
