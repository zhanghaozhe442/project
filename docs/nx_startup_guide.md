# AGV 启动方式与命令行强制启动说明

更新日期：2026-11-27。

AGV 支持由单片机触发正常启动，以及由 ROS 命令行发起强制启动。正常启动沿用现有配置；当单片机未发出启动信号或没有就绪心跳时，可以通过命令行发送新增的 `0x46` 指令，请求单片机开启本轮任务，同时放行 ROS 状态机。

**单片机固件必须增加 `0x46` 接收处理，才能联动启动。** ROS 端已实现发送与状态机放行；本仓库不包含单片机固件。

## 两种启动方式

| 方式 | 谁发起 | ROS 放行条件 | 是否发送新增串口指令 |
| --- | --- | --- | --- |
| 正常启动 | 单片机发送启动回包或就绪心跳 | 满足当前启用的启动门槛 | 否 |
| 命令行强制启动 | 操作人员发布 `/task/force_start` | 串口连接、任务等待启动、无启动错误，且启动指令发送成功 | 是，NX 向 STM32 发送 `0x46` |

当前默认配置为 `require_screen_start=true`、`require_mcu_heartbeat=false`：收到单片机的 `45 FF FF 45` 启动回包后，ROS 放行本轮；`0x25` 心跳持续用于状态监测，默认不单独触发启动。

如果现场使用心跳启动配置，则继续按原参数运行。`require_screen_start=false`、`require_mcu_heartbeat=true` 时，连续收到 3 帧有效 READY 心跳即可启动；两个参数均为 `true` 时，启动回包和 READY 心跳必须同时满足。新增强制启动入口不改变这些默认值。

## 启动 ROS 节点

在已加载项目 ROS 环境的终端中，从源码根目录启动：

```bash
cd ~/agv_vision
ros2 launch launch/vision_manual.launch.py \
  serial_port:=/dev/ttyACM0 main_camera_index:=2
```

串口路径和相机编号按现场设备调整。NX 与单片机串口默认使用 115200、8N1。

使用另一套完整任务入口时，将 launch 文件换成 `launch/vision_tested.launch.py`；两套任务入口选择其一运行。更新启动相关代码后，需要重新启动串口桥及任务节点。

如果现场需要仅依靠 READY 心跳正常启动，可以显式指定：

```bash
ros2 launch launch/vision_manual.launch.py \
  serial_port:=/dev/ttyACM0 main_camera_index:=2 \
  require_screen_start:=false require_mcu_heartbeat:=true
```

## 正常启动流程

默认配置下，ROS 节点可以先运行，相机和模型准备完成后，任务等待单片机启动信号：

```text
屏幕点击启动
    → 屏幕向 STM32 USART4 发送 A5 01 5A
    → STM32 解析 id=1 并开启本轮任务
    → STM32 USART3 向 NX 发送 45 FF FF 45
    → ROS 状态机放行本轮
```

NX 接收的是最后的四字节回包。原有屏幕帧、启动回包和心跳格式保持不变。

正常心跳启动时，使用 `0x25` 周期状态帧中的 READY 状态进行确认，默认需要 3 帧连续、序号有效的 READY；启用心跳门槛后，正常运行也会检查心跳超时。协议细节见[周期状态与启动协议](nx_screen_start.md)。

## 命令行强制启动操作

在另一个已加载同一 ROS 环境的终端中，执行一次：

```bash
ros2 topic pub --once /task/force_start std_msgs/msg/Bool '{data: true}'
```

也可以使用通用串口桥命令，两条命令任选一条：

```bash
ros2 topic pub --once /serial_bridge/cmd std_msgs/msg/String '{data: "FORCE_START"}'
```

执行前，串口桥和任务节点须正常运行，串口已连接，且串口桥最近 3 秒内接收到的任务状态为 `wait_screen_start` 或 `wait_mcu_heartbeat`。当前这一轮不能已启动或存在启动错误。

命令触发后的顺序为：

1. 串口桥检查串口连接和任务等待状态。
2. NX 向 STM32 发送完整的 `0x46` 强制启动指令。
3. 串口完整写入并刷新成功后，串口桥发布 `source="force"` 的启动事件。
4. ROS 状态机收到事件后放行本轮，跳过本轮屏幕等待和额外心跳门槛。
5. STM32 收到并处理 `0x46` 后，通过固件中的启动入口开启本轮任务。

第 4、5 步的实际先后取决于 ROS 与单片机各自的处理时间；协议没有执行确认 ACK，不能保证两端在同一时刻开始。

强制启动对当前这一轮生效：无需等待 READY 心跳，本轮也不会因缺少心跳而暂停；心跳状态接收和在线展示继续运行，不会伪造 READY。重新启动节点后，仍按启动参数等待下一轮。

## 新增单片机指令协议

发送方向为 **NX → STM32 USART3**，使用普通固定 10 字节指令帧：

```text
39 46 01 00 00 00 00 00 47 FF
```

| 字节下标 | 内容 | 含义 |
| --- | --- | --- |
| 0 | `39` | 帧头 |
| 1 | `46` | 强制启动功能码 |
| 2 | `01` | 请求开启本轮任务 |
| 3 至 7 | `00 00 00 00 00` | 保留字段，必须为 0 |
| 8 | `47` | 字节 1 至 7 的 XOR 校验 |
| 9 | `FF` | 帧尾 |

校验计算为 `0x46 ^ 0x01 ^ 0x00 ^ 0x00 ^ 0x00 ^ 0x00 ^ 0x00 = 0x47`。

`0x46` 是 NX 发给单片机的新指令；`45 FF FF 45` 是单片机发给 NX 的原启动回包。两者方向、长度和用途不同。

## 单片机固件接入

在现有 USART3 完整指令帧分发处增加 `0x46` 分支，校验帧长、帧头、帧尾、XOR 和载荷。校验通过后，将启动事件交给任务线程，调用与屏幕启动共用的本轮启动入口。

下列函数为接入示例，三个 `app_` 函数需要替换为实际固件函数：

```c
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

static bool handle_force_start(const uint8_t *frame, size_t len)
{
    if (len != 10 || frame[0] != 0x39 || frame[1] != 0x46 || frame[9] != 0xFF)
        return false;

    uint8_t checksum = 0;
    for (size_t i = 1; i <= 7; ++i)
        checksum ^= frame[i];
    if (checksum != frame[8] || frame[2] != 0x01)
        return false;
    for (size_t i = 3; i <= 7; ++i)
        if (frame[i] != 0)
            return false;

    if (app_waiting_start() && !app_fault_active())
        app_post_start_event();
    return true;
}
```

任务线程处理启动事件时，应再次判断当前是否等待启动，并保留本机故障保护；重复收到事件不能重置正在运行或已经完成的任务。不要在串口中断里直接执行运动。

ROS 不等待单片机返回 `0x45` 或 ACK。串口发送成功表示 NX 已发出指令，不能证明单片机已执行；固件联调时需要同时检查单片机任务状态。

## 启动状态查看

查看任务当前阶段：

```bash
ros2 topic echo /task/status
```

查看串口桥启动状态：

```bash
ros2 topic echo /serial_bridge/start_status
```

强制启动后，该话题的 JSON 中 `forced` 为 `true`。查看启动来源时可使用：

```bash
ros2 topic echo /serial_bridge/screen_start --qos-durability transient_local
```

强制启动事件的 `source` 为 `force`，屏幕启动为 `screen`，原手动启动为 `manual`。串口桥还会输出：

```text
[强制启动] TX 39 46 01 00 00 00 00 00 47 FF；已放行本轮状态机
```

## 未启动时如何处理

| 现象 | 原因或处理方式 |
| --- | --- |
| 提示需要最新任务等待状态 | 确认任务节点运行，并等待状态更新为 `wait_screen_start` 或 `wait_mcu_heartbeat` |
| 提示串口未连接 | 检查串口设备和连接参数，连接成功后重新输入强制启动命令 |
| 提示强制启动发送失败 | 检查串口连接；发送失败不会放行 ROS 状态机 |
| ROS 已启动，单片机未启动 | 检查固件是否支持 `0x46`，以及 USART3 是否收到完整帧并处理启动事件 |
| 重复命令没有重新开始任务 | 强制启动只放行一次，运行中或完成后不会重跑本轮 |
| 提示已存在错误 | 处理故障并核对当前任务状态，准备新一轮后重新启动串口桥与任务节点 |

串口未连接时，强制启动请求不会排队，恢复连接后需要重新发送。运行中断线或连接会话改变，仍会阻止后续作业命令。

强制启动只解除本轮启动等待。后续导航到位、相机图像以及机械臂完成反馈仍按原流程处理。

## 与已有手动命令的区别

| 命令话题 | 用途 |
| --- | --- |
| `/task/force_start` | 发送新 `0x46` 指令，并放行 ROS 本轮任务，跳过本轮心跳门槛 |
| `/task/manual_start` | 原手动启动入口，只放行 ROS 启动开关，不发送单片机启动帧，也不跳过额外心跳门槛 |
| `/task/manual_arrive` | 只在导航等待阶段确认车辆到位，用于推进后续流程 |

## 离线验证

下列测试验证新增启动帧、发送失败不放行、重复命令不重启，以及两套状态机的强制启动行为，不打开真实串口或相机：

```bash
cd ~/agv_vision
python3 -m unittest discover -s agv_vision/test -p 'test_force_start.py'
```

相关实现位于 [serial_bridge_node.py](../agv_vision/serial_bridge_node.py)、[serial_protocol.py](../agv_vision/serial_protocol.py) 和 [mcu_heartbeat.py](../agv_vision/mcu_heartbeat.py)。
