#!/usr/bin/env bash
set -e
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/agv_env.sh"
export QT_QPA_PLATFORM=offscreen
exec "$AGV_PYTHON_EXECUTABLE" "$AGV_WS/src/agv_vision/deploy/nx/validate_waiting.py"
