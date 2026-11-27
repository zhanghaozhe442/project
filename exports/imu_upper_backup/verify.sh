#!/usr/bin/env bash
set -eo pipefail
imu_eval_test_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
bash "$imu_eval_test_root/build.sh"
if [ -f "/opt/ros/${ROS_DISTRO:-humble}/setup.bash" ]; then
    source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
fi
export ROS_DOMAIN_ID="${IMU_EVAL_TEST_DOMAIN:-189}"
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$(mktemp -d /tmp/agv_imu_eval_tests.XXXXXX)"
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/agv_imu_eval_test_mpl}"
export PYTHONNOUSERSITE=1
exec /usr/bin/python3 -m unittest discover -s "$imu_eval_test_root/tests" -v
