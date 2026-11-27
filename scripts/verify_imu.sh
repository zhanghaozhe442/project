#!/usr/bin/env bash
# 隔离ROS域和伪串口验证，不打开真实硬件。
set -eo pipefail
agv_imu_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
agv_imu_distro="${ROS_DISTRO:-humble}"
source "/opt/ros/$agv_imu_distro/setup.bash"
source "$agv_imu_root/.imu_runtime/install/setup.bash"
export ROS_DOMAIN_ID="${AGV_IMU_TEST_DOMAIN:-187}"
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$(mktemp -d /tmp/agv_imu_verify.XXXXXX)"
export PYTHONNOUSERSITE=1
cd "$agv_imu_root"
/usr/bin/python3 -m unittest discover -s agv_vision/test -p 'test_imu_serial.py'
/usr/bin/python3 -m unittest discover -s agv_vision/test -p 'test_imu_launch.py'
/usr/bin/python3 -m unittest discover -s agv_vision/test -p 'test_manual_launch_runtime.py'
"$agv_imu_root/.imu_runtime/install/rcs_imu/lib/rcs_imu/rcs_imu_conversion_test"
"$agv_imu_root/.imu_runtime/install/rcs_location/lib/rcs_location/rcs_location_algorithm_test"
/usr/bin/python3 -m pytest -q third_party/rcs_imu/test/test_launch.py \
    third_party/rcs_imu/test/test_serial_link.py -o cache_dir="$ROS_LOG_DIR/pytest_cache"
/usr/bin/python3 third_party/rcs_location/test/algorithm/test_ros.py
/usr/bin/python3 test/verify_imu_serial_runtime.py
/usr/bin/python3 test/verify_imu_serial_runtime.py --forward
