#!/usr/bin/env bash
set -eo pipefail
imu_backup_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [ "${1:-}" = ros ]; then
    source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
fi
export PYTHONNOUSERSITE=1
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/agv_imu_eval_mpl}"
exec /usr/bin/python3 "$imu_backup_root/imu_tool.py" "$@"
