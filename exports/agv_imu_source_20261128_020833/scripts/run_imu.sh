#!/usr/bin/env bash
# IMU独立读取入口：默认仅采集与解算，不连接MCU串口、不发送0x66。
set -eo pipefail
agv_imu_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
agv_imu_distro="${ROS_DISTRO:-humble}"
source "/opt/ros/$agv_imu_distro/setup.bash"
if [ ! -f "$agv_imu_root/.imu_runtime/install/setup.bash" ]; then
    echo "请先执行 bash $agv_imu_root/scripts/build_imu.sh" >&2
    exit 1
fi
source "$agv_imu_root/.imu_runtime/install/setup.bash"
export PYTHONNOUSERSITE=1
exec /usr/bin/python3 "/opt/ros/$agv_imu_distro/bin/ros2" launch \
    "$agv_imu_root/launch/imu_serial.launch.py" "$@"
