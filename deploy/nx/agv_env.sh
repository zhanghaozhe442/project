#!/usr/bin/env bash
# 安装到NX工作区根目录后source，不在此脚本中启动设备或任务。
export AGV_WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/foxy/setup.bash
if [ -f "$AGV_WS/install/setup.bash" ]; then
    source "$AGV_WS/install/setup.bash"
fi
export AGV_PYTHON_EXECUTABLE="${AGV_PYTHON_EXECUTABLE:-$AGV_WS/.agv_runtime_20261110T155429Z/bin/python3}"
export AGV_YOLO_MODEL="${AGV_YOLO_MODEL:-$AGV_WS/models/best_computer_20261110T155429Z.engine}"
export AGV_SERIAL_PORT="${AGV_SERIAL_PORT:-/dev/ttyUSB0}"
export AGV_MAIN_CAMERA_INDEX="${AGV_MAIN_CAMERA_INDEX:-0}"
export PYTHONNOUSERSITE=1
export PATH="$(dirname -- "$AGV_PYTHON_EXECUTABLE"):$PATH"
export PYTHONPATH="$AGV_WS/src/agv_vision${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="/usr/local/cuda/lib64:/usr/lib/aarch64-linux-gnu/tegra${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
if [ -d /usr/share/fonts/truetype/dejavu ]; then
    export QT_QPA_FONTDIR=/usr/share/fonts/truetype/dejavu
fi
export ROS_LOCALHOST_ONLY=1
