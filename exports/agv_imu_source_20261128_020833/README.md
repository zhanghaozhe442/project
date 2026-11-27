# IMU 独立源码包

包含 LPMS BE 系列 IMU 驱动、x/y/yaw 解算、配置、ROS 启动入口、0x66 串口转发代码和测试。
默认只读取 IMU 并发布 ROS 话题，不启动 STM32 串口桥；转发必须显式开启。
本次仅整理压缩包，没有启动设备，也没有修改或启用 NX 上的程序。

## 目录

| 目录 | 内容 |
| --- | --- |
| `third_party/rcs_imu` | IMU C++ 驱动和 LPMS SDK，保留原许可 |
| `third_party/rcs_location` | 位置和航向解算、消息及归零服务 |
| `agv_vision/imu_serial.py` | 位姿换算、0x66 数据载荷、有效性与断流检查 |
| `agv_vision/imu_launch.py` | IMU 启动参数与串口检查 |
| `agv_vision` 中的公共模块 | 串口桥实际依赖，随包提供；没有相机或视觉任务状态机 |
| `config` | 驱动、解算和公共参数 |
| `launch` | 独立 IMU 启动入口 |
| `scripts` | 构建、读取和验证脚本 |
| `agv_vision/test` 与 `test` | IMU 单元测试和伪串口联调 |
| `docs/imu_serial_0x66.md` | 详细操作与单片机协议 |
| `PACKAGE_INFO.json` 与 `MANIFEST.sha256` | 打包信息和逐文件校验值 |

## 环境

源码在 Ubuntu 22.04 / ROS 2 Humble 环境验证，需要 C++17、CMake 3.16 以上、colcon、libudev-dev，
以及 ROS 相关消息包、PyYAML、pyserial；完整测试还需要 pytest。
不包含编译产物、Python 环境、模型、采集数据或连接凭据。

已检查的 NX 是 aarch64 / Ubuntu 20.04 / ROS 2 Foxy，后续启用前需要适配并验证 Foxy 构建接口；
例如当前解算 CMake 使用的 `rosidl_get_typesupport_target` 在该 NX 的 Foxy 中不存在。
本源码包保持本地实现，不在打包时修改其兼容性。

## 解压后使用

在解压得到的目录中执行构建：

```bash
bash scripts/build_imu.sh
```

仅当准备使用真实设备时，按实际串口运行读取入口：

```bash
bash scripts/run_imu.sh imu_port:=/dev/ttyUSB1 imu_baud_rate:=115200
```

`/dev/ttyUSB1` 是示例路径，需要改成实际 IMU 端口。默认不连接 STM32、不发送0x66。
需要转发时，显式设置两个独立串口：

```bash
bash scripts/run_imu.sh imu_port:=/dev/ttyUSB1 \
  imu_forward_enabled:=true serial_port:=/dev/ttyUSB0
```

0x66 固定10字节：`39 66 x_lo x_hi y_lo y_hi yaw_lo yaw_hi XOR FF`。
x/y 是毫米，yaw 是0.01度，三个字段均为小端有符号int16。默认最大发送频率20Hz。
启动或归零时保持静止至少2秒；纯IMU积分位置会漂移。

构建后，可用伪串口检查整个链路，不打开真实设备：

```bash
bash scripts/verify_imu.sh
```

## 来源与打包处理

上游源码固定版本见 [来源记录](third_party/RCS_IMU_SOURCE.md)，详细协议见 [IMU说明](docs/imu_serial_0x66.md)。
驱动、解算和串口模块均直接复制当前本地源码。打包版验证脚本只移除了完整视觉工程的启动测试行，
避免依赖未收入本包的视觉任务；主仓库文件保持不变。
详细文档中的 `~/agv_vision` 指原项目目录，在本包中替换为实际解压目录即可；随视觉任务运行的部分仅供接入参考。
