# IMU 部署与 0x66 位姿串口协议

更新日期：2026-11-28。部署位置：当前电脑的 `~/agv_vision` 项目，ROS 2 Humble。

本项目接入了 LPMS BE 系列 IMU 驱动和位置解算模块。当前默认只读取传感器数据并发布 ROS 话题，不连接 STM32 串口，也不发送 `0x66`。上游源码版本和许可说明见 [IMU 来源记录](../third_party/RCS_IMU_SOURCE.md)。

## 数据链路与设备连接

```text
LPMS BE IMU
    → IMU 串口
    → rcs_imu 驱动
    → /rcs_imu/data
    → rcs_location_algorithm 解算
    → /rcs_location/algorithm/imu/odom
```

只读取时仅连接 IMU 自身的数据串口，示例为 `/dev/ttyUSB1`、115200 波特率，按实际设备修改。 `/dev/ttyUSB1` 只是示例，不保证本机存在。启动前会检查设备路径、设备类型和读写权限，检查失败时直接退出，不再启动驱动与解算节点反复重连。可用 `ls /dev/serial/by-id/` 或 `ls /dev/ttyUSB* /dev/ttyACM*` 查看实际设备；若 USB 转串口未出现在 `lsusb` 中，先检查 USB 连接。STM32 可以不连接。后续显式开启转发时，IMU 和 STM32 必须使用两个独立串口；启动入口会检查设备路径及符号链接，拒绝共用同一串口。

上游驱动支持 LPMS BE 系列协议；其他型号的 IMU 不能直接套用。串口设备可使用 `/dev/serial/by-id/` 下的稳定路径。

## 构建与运行

首次部署或修改 C++ 驱动与解算源码后执行：

```bash
cd ~/agv_vision
bash scripts/build_imu.sh
```

构建目录、安装目录和日志位于 `.imu_runtime/`，与视觉项目原有安装目录分开。构建需要 ROS 2 Humble 开发环境、colcon、CMake、C++ 编译器和 `libudev-dev`。

### 独立 IMU 数据读取（默认）

运行：

```bash
cd ~/agv_vision
bash scripts/run_imu.sh \
  imu_port:=/dev/ttyUSB1 imu_baud_rate:=115200
```

该入口只启动 IMU 驱动和位置解算。原始数据立即发布到 `/rcs_imu/data`，姿态欧拉角发布到 `/rcs_imu/rpy_deg`；保持静止完成初始化后，发布解算位姿。

在另一个终端读取数据：

```bash
source /opt/ros/humble/setup.bash
source ~/agv_vision/.imu_runtime/install/setup.bash
# 加速度 m/s²、角速度 rad/s、姿态四元数
ros2 topic echo /rcs_imu/data --qos-reliability best_effort
# 或查看欧拉角（x=roll、y=pitch、z=yaw，单位度）
ros2 topic echo /rcs_imu/rpy_deg
# 或查看解算后的 x、y、yaw（默认厘米、度）
ros2 topic echo /rcs_location/algorithm/imu/state
```

### 后续需要串口转发时

退出占用 STM32 串口的其他串口桥，再显式开启转发：

```bash
bash scripts/run_imu.sh imu_port:=/dev/ttyUSB1 \
  imu_forward_enabled:=true serial_port:=/dev/ttyUSB0 baud_rate:=115200
```

只有显式开启后，才启动 AGV 串口桥并向 STM32 发送下文的 `0x66` 位姿帧。

### 随完整视觉任务运行

同一个 IMU 只启动一份驱动。随视觉任务运行时，不要同时运行上述独立入口：

```bash
cd ~/agv_vision
source .imu_runtime/install/setup.bash
ros2 launch launch/vision_manual.launch.py \
  enable_imu:=true imu_port:=/dev/ttyUSB1 \
  serial_port:=/dev/ttyUSB0 main_camera_index:=2
```

完整已测任务入口 `launch/vision_tested.launch.py` 也支持相同的 IMU 参数。两套视觉入口默认 `enable_imu=false`，设为 `true` 只开启 IMU 读取和解算；IMU 转发仍默认关闭。视觉任务本身的串口桥照常工作。需要转发 IMU 时，另加 `imu_forward_enabled:=true`，复用已有串口桥。

## 初始化与坐标含义

启动或软件归零后，保持车辆与 IMU 静止至少 2 秒，并满足默认 100 个有效采样的要求。解算初始化完成且输入有效后，才会发布解算位姿；原始 IMU 数据无需等待此初始化。

位置原点为本次初始化时的车辆位置，初始航向为 +X。IMU 轴向与车体对齐时，x 向前、y 向左，yaw 逆时针为正。安装旋转通过 `config/rcs_imu.yaml` 的 `mount_rpy` 设置，单位为弧度；IMU 相对车体原点的位置通过解算配置的 `imu_position` 设置，单位为米。

这是纯 IMU 积分得到的相对位置，会随时间漂移；不是地图中的绝对坐标。启动原点、安装方向和加速度正负方向需要实车确认。当前保留上游的 `acceleration_sign=-1.0`；标准 ROS 比力输入可设为 `1.0`，应按实际数据方向验证。后续需要更稳定的位置时，可增加轮速或其他定位来源。

软件归零命令如下，执行后重新保持静止，等待初始化完成：

```bash
ros2 service call /rcs_location_algorithm/reset std_srvs/srv/Trigger '{}'
```

## 0x66 串口帧

以下协议仅在显式设置 `imu_forward_enabled:=true` 时使用，当前只读模式不发送。

发送方向为 **上位机 → STM32**，固定 10 字节，复用项目的普通串口帧：

```text
39 66 x_lo x_hi y_lo y_hi yaw_lo yaw_hi XOR FF
```

| 字节下标 | 类型或数值 | 含义 |
| --- | --- | --- |
| 0 | `0x39` | 帧头 |
| 1 | `0x66` | IMU 位姿功能码 |
| 2 至 3 | int16，小端 | x，单位毫米 |
| 4 至 5 | int16，小端 | y，单位毫米 |
| 6 至 7 | int16，小端 | yaw，单位 0.01 度 |
| 8 | uint8 | 字节 1 至 7 的 XOR 校验 |
| 9 | `0xFF` | 帧尾 |

x、y 范围为 −32768 至 32767 毫米；yaw 范围为 −18000 至 18000，即 −180.00° 至 180.00°。超出范围时停止转发该样本并提示，不截断或回绕。

标准 ROS Odometry 中的位置单位为米，姿态为四元数；串口桥负责换算为毫米和 0.01 度，并按最接近整数取值。

例如，x=123 毫米、y=−456 毫米、yaw=90.00°，完整帧为：

```text
39 66 7B 00 38 FE 28 23 D0 FF
```

STM32 需要在普通 10 字节帧解析中增加 `0x66` 分支。校验成功后，将三个有符号数更新为上位机位姿；本帧只提供测量数据，不表示运动或任务启动指令。协议不要求 ACK。

示例解码函数如下，`frame` 应来自现有完整帧接收缓冲：

```c
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

static bool decode_imu_pose(const uint8_t *frame, size_t len,
                            int16_t *x_mm, int16_t *y_mm, int16_t *yaw_cdeg)
{
    if (len != 10 || frame[0] != 0x39 || frame[1] != 0x66 || frame[9] != 0xFF)
        return false;
    uint8_t checksum = 0;
    for (size_t i = 1; i <= 7; ++i)
        checksum ^= frame[i];
    if (checksum != frame[8])
        return false;
    *x_mm = (int16_t)((uint16_t)frame[2] | ((uint16_t)frame[3] << 8));
    *y_mm = (int16_t)((uint16_t)frame[4] | ((uint16_t)frame[5] << 8));
    *yaw_cdeg = (int16_t)((uint16_t)frame[6] | ((uint16_t)frame[7] << 8));
    return *yaw_cdeg >= -18000 && *yaw_cdeg <= 18000;
}
```

上位机代码已接入此帧；单片机固件的接收分支需在单片机工程中实现。

## 发送频率与断流处理

默认最大发送频率为 20 Hz，同一时间戳的样本只发送一次。传感器输出较慢时，按有效新样本发送。

只转发初始化完成、坐标系匹配且数值有效的位姿。解算 ready 状态或位姿超过默认 0.25 秒未更新时，停止发送；不会持续重发过期位置。归零或重新初始化期间也暂停发送。串口断开时不发送，启用自动连接时每 2 秒尝试重连。

`0x66` 属于测量数据，不受屏幕启动或心跳任务门槛限制；它不会放行车辆任务，也不改变此前的 `0x46` 强制启动逻辑。

## 参数与配置文件

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `enable_imu` | 视觉入口 false，独立入口 true | 启用数据读取和解算 |
| `imu_forward_enabled` | false | 显式开启 0x66 转发；独立入口仅在开启时启动 STM32 串口桥 |
| `imu_port` | `/dev/ttyUSB1` | IMU 串口 |
| `imu_baud_rate` | 115200 | IMU 串口波特率 |
| `serial_port` | `/dev/ttyUSB0` | STM32 串口 |
| `baud_rate` | 115200 | STM32 串口波特率 |
| `imu_send_rate_hz` | 20.0 | 转发频率上限，最大 200 Hz |
| `imu_data_timeout_sec` | 0.25 | ready 与位姿有效期限，秒 |
| `imu_config` | `config/rcs_imu.yaml` | 驱动配置文件，留空使用项目默认文件 |
| `imu_algorithm_config` | `config/rcs_location_algorithm.yaml` | 位置解算配置文件，留空使用项目默认文件 |

修改配置后重启相应节点。启动参数 `imu_port` 和 `imu_baud_rate` 会覆盖驱动 YAML 中的串口设置。

## 查看状态与排查

在另一个已加载同一 ROS 环境的终端中，查看解算是否就绪：

```bash
ros2 topic echo /rcs_location_algorithm/ready --qos-durability transient_local
```

查看位置与航向，其中查看接口默认使用厘米和度，线上协议仍使用毫米和 0.01 度：

```bash
source ~/agv_vision/.imu_runtime/install/setup.bash
ros2 topic echo /rcs_location/algorithm/imu/state
```

显式开启转发后，可查看串口转发状态（只读模式没有此话题）：

```bash
ros2 topic echo /serial_bridge/imu_status
```

状态中 `reason=forwarding` 表示正在发送，`sent_count` 为累计成功写入次数，`x_mm`、`y_mm`、`yaw_cdeg` 为该次发送值。若提示等待 IMU ready，检查传感器连接并保持静止；若提示超时，检查数据话题和传感器输出；若提示坐标溢出，需调整协议量程或重新确定位置原点。

## 验证方式

运行自动验证：

```bash
cd ~/agv_vision
bash scripts/verify_imu.sh
```

该脚本使用隔离 ROS 域和伪串口，先验证默认读取模式有 IMU 数据和解算位姿、不会启动 MCU 串口桥或发送帧，再验证显式开启转发后的 0x66 输出、运动变化和断流停发；同时运行协议、解算和启动配置测试。它不打开真实 IMU 或单片机设备。
