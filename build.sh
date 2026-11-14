#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "$0")"

source /opt/ros/jazzy/setup.bash
source .venv/bin/activate

python -m colcon build --symlink-install \
    --base-paths src vendor \
    --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

./scripts/generate_compile_commands.sh
