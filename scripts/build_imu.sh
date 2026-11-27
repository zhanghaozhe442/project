#!/usr/bin/env bash
# 仅构建本地 IMU 驱动与位置解算，输出到独立目录。
set -eo pipefail
agv_imu_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
agv_imu_distro="${ROS_DISTRO:-humble}"
if [ ! -f "/opt/ros/$agv_imu_distro/setup.bash" ]; then
    echo "找不到 ROS 环境 /opt/ros/$agv_imu_distro/setup.bash" >&2
    exit 1
fi
source "/opt/ros/$agv_imu_distro/setup.bash"
export PYTHONNOUSERSITE=1
exec /usr/bin/colcon --log-base "$agv_imu_root/.imu_runtime/log" build \
    --base-paths "$agv_imu_root/third_party/rcs_imu" "$agv_imu_root/third_party/rcs_location" \
    --build-base "$agv_imu_root/.imu_runtime/build" \
    --install-base "$agv_imu_root/.imu_runtime/install" \
    --parallel-workers 2 \
    --cmake-args -DCMAKE_BUILD_TYPE=Release \
        -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3 \
    --event-handlers console_cohesion+
