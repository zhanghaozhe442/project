#!/usr/bin/env bash
set -e
agv_build_ws="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/foxy/setup.bash
cd "$agv_build_ws"
exec /usr/bin/python3 /usr/bin/colcon build --base-paths "$agv_build_ws/src" \
    --packages-select agv_interfaces agv_vision --symlink-install "$@" \
    --cmake-args -DBUILD_TESTING=OFF -DPYTHON_EXECUTABLE=/usr/bin/python3
