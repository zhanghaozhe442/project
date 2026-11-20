#!/usr/bin/env bash
set -e
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/agv_env.sh"
exec "$AGV_PYTHON_EXECUTABLE" /opt/ros/foxy/bin/ros2 launch \
    "$AGV_WS/src/agv_vision/launch/vision_manual.launch.py" \
    source_dir:="$AGV_WS/src/agv_vision" \
    python_executable:="$AGV_PYTHON_EXECUTABLE" \
    tested_model_path:="$AGV_YOLO_MODEL" \
    serial_port:="$AGV_SERIAL_PORT" main_camera_index:="$AGV_MAIN_CAMERA_INDEX" "$@"
