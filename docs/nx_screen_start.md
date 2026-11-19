# NX提前运行，屏幕“启动”按钮放行完整流程

现行协议，2026-11-19。默认使用屏幕启动事件，0x25周期心跳改为可选，默认关闭。

## 串口链路

```text
屏幕点击“启动”
  → A5 01 5A       3字节，屏幕 → STM32 USART4
  → STM32校验屏幕帧并解析 id=1
  → 45 FF FF 45    4字节，STM32 USART3 → NX
  → NX放行一轮完整任务
```

NX只接收最后的4字节回包：

```python
RESP_SCREEN_START = bytes([0x45, 0xFF, 0xFF, 0x45])
```

这是独立4字节事件，没有额外的0x39帧头、XOR或ACK，不封装为10字节指令。
一次按键转发一次即可，不要求连续三次或周期发送。STM32发送示例：

```c
static const uint8_t resp_screen_start[4] = {0x45, 0xFF, 0xFF, 0x45};
/* 有效屏幕帧id=1时，将这4字节交给现有USART3发送函数/队列。 */
```

USART3应按完整帧排队发送，不能与其他帧逐字节交错。NX支持分包、粘包及字节间读取超时。
`39 FF FF 39`、`40 FF FF 40`、`43 FF FF 43`仍分别表示移动、旋转和机械臂完成，不能代替启动按钮。
屏幕原始 `A5 01 5A` 由STM32解析，NX不会把该3字节消息当成启动。

## NX启动与执行

在项目已有ROS/Python环境下：

```bash
cd ~/agv_vision
ros2 launch launch/vision_manual.launch.py \
  serial_port:=/dev/ttyACM0 main_camera_index:=2
```

按实际设备调整串口路径和相机编号。NX与STM32 USART3沿用串口配置，默认115200、8N1；
USART4由固件按屏幕要求配置。本次没有安装开机自启服务，也未修改/烧录固件或执行实车启动。

1. NX先启动相机、串口桥和任务节点，模型可后台预加载，任务保持 `wait_screen_start`。
2. 串口连接成功并收到一次 `45 FF FF 45` 后，放行一轮完整流程。
3. 放行时清除旧到位、手动确认、机械臂完成标志，等待新图像。
4. 运行中或完成后重复按启动，不会重置阶段或重跑一轮。

默认没有周期心跳要求，启动后不再收到心跳也不会因2秒超时而停住。串口打开、旧0x25
READY心跳、NX终端确认键、`skip_qr_wait`都不能替代按钮。原有后续流程继续执行；
手动导航入口仍需各区域到位确认。本次没有改变码垛环1→2→3顺序或0x23/0x24粗移协议。

模型准备期间的按键事件会保留。桥接话题使用 `TRANSIENT_LOCAL / RELIABLE / depth=1`，
避免任务订阅创建较晚时丢失按键；接收时间需晚于本任务节点开始初始化的时间。
因此重新启动任务节点不会凭上一轮保留的旧消息自动启动，需重新按按钮。

## 参数与话题

两套launch（manual/tested）的源码和安装入口都会把相同参数传给任务节点与串口桥：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `require_screen_start` | `true` | 等待屏幕启动事件 |
| `require_mcu_heartbeat` | `false` | 可选的0x25周期心跳检查 |
| `mcu_heartbeat_timeout_sec` | `2.0` | 仅启用0x25时生效 |
| `mcu_ready_confirm_count` | `3` | 仅启用0x25时生效 |

纯离线调试可显式传 `require_screen_start:=false require_mcu_heartbeat:=false`，
同时关闭两处检查；不会模拟串口连接或机械臂回包。单独运行节点时参数也应保持一致。
若设置 `require_mcu_heartbeat:=true`，必须同时满足按钮和3帧READY心跳，运行中也会检查心跳。

```bash
ros2 topic echo /task/status
ros2 topic echo /serial_bridge/screen_start
ros2 topic echo /serial_bridge/rx
```

`/serial_bridge/screen_start`为 `std_msgs/String` JSON，包含 `event="screen_start"`、
`received_ns`、`received_monotonic_ns`、`bridge_instance`、`link_session`。
这些字段由NX生成，不增加串口字节；桥和任务应运行在同一台NX。
`/serial_bridge/rx`中记录 `screen_start:45 FF FF 45`。
`/serial_bridge/status`只表示串口连接；`/serial_bridge/mcu_ready`是可选心跳状态展示，不能代替按钮。

## 断线恢复与验证

启动前断线会清除尚未使用的按钮事件，重连后需重新按。运行中断线/连接周期变化会锁定
`screen_start_error`并阻止后续作业命令，恢复连接后按键也不会自动续跑。
先确认车辆/机械臂停止、核对物料状态并处理故障，再重启串口桥和任务节点，准备新一轮。
`ring_shift_recover`不能清除启动错误。

该4字节事件没有启动编号或在线超时监测；若MCU复位但UART仍保持连接，仅凭该帧无法识别复位。
已下发动作仍由固件处理，本次没有增加急停指令。需要周期监测时可另行启用0x25。

离线测试不打开相机或真实串口：

```bash
cd ~/agv_vision
ROS_LOG_DIR=/tmp/agv_screen_start_logs python3 -m unittest discover \
  -s agv_vision/test -p 'test_screen_start.py'
```

现场依次确认：NX先开持续等待；按屏幕后一次回包即开始；无周期心跳也能继续；重复按键不重启；
0x43只推进当前取放动作。未测量的粗移位移仍为0，不因启动按钮而自动启用。
