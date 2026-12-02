#!/usr/bin/env bash
set -e

cd "$(dirname "$0")"

launch_file=drone_sim.launch.py
case "${1:-}" in
    simulation)
        launch_file=simulation.launch.py
        shift
        ;;
    flight)
        launch_file=flight.launch.py
        shift
        ;;
esac

if [[ $launch_file != flight.launch.py ]]; then
    if [[ -n ${DISPLAY:-} ]] && [[ $(uname -r) == *microsoft* ]]; then
        # Gazebo's Qt GUI can fail to create an EGL context under WSLg.
        export QT_XCB_GL_INTEGRATION="${QT_XCB_GL_INTEGRATION:-xcb_glx}"
    fi

    echo "[Graphics] $(glxinfo -B | sed -n 's/^OpenGL renderer string: //p')"
fi

source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source install/setup.bash

ros2 launch vehicle_bringup "$launch_file" "$@"
