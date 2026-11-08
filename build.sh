#!/usr/bin/env bash
set -e pipefail

cd "$(dirname "$0")"

set +u
source /opt/ros/jazzy/setup.bash 
set -u

colcon build --symlink-install \
    --base-paths src vendor \
    --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

./scripts/generate_compile_commands.sh
