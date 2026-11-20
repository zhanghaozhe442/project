#!/usr/bin/env bash
set -e
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/agv_env.sh"
exec "$AGV_PYTHON_EXECUTABLE" -m agv_vision.web_preview "$@"
