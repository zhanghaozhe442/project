# RCS IMU 来源

来源仓库：https://github.com/Curry-hgl/RCS_Robot_Upper

固定版本：`a439468b6607bcf5ec8655d4f6513449b5d58f80`。

导入目录：

- `src/rcs_perception/rcs_imu` → `third_party/rcs_imu`
- `src/rcs_perception/rcs_location` → `third_party/rcs_location`

保留源文件、包内许可声明与 LPMS SDK 的 `third_party/lpms/LICENSE.txt`。
只构建 IMU 驱动及解算，不启用上游其他任务节点或串口桥。
AGV 的 0x66 位姿转发独立实现在 `agv_vision/imu_serial.py`，帧封装复用现有串口协议。
