# NX提前运行，屏幕“启动”按钮放行完整流程

现行协议，2026-11-20。0x25用于周期接收下位机状态，始终接收；0x45是本轮启动开关，按一次开启，重复按不暂停。额外的心跳任务门槛默认关闭。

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

## NX端手动启动按钮

手动启动与屏幕0x45共用启动门槛，开启后保持本轮运行，重复点击不暂停、不重跑：

- 浏览器：启动 `bash agv_vision/run_web_preview.sh --port 8080`，打开 `http://NX的IP:8080`，点击“任务状态”中的“手动启动”。
- 本地预览窗口：点击下方 **START TASK**，与导航确认 **CONFIRM ARRIVAL** 分开。
- Qt预设面板：运行 `python3 test/manual_preset_cmds_qt.py`，点击“手动启动本轮任务”。

三处均通过 `/task/manual_start`（`std_msgs/Bool=true`）请求串口桥放行。串口桥确认连接与当前启动门槛后，
发布同一个 `/serial_bridge/screen_start` 事件，元数据 `source="manual"`；触屏来源为 `source="screen"`。
串口协议无需修改，0x25周期状态接收继续运行。额外启用的心跳门槛仍需满足，不会被手动按钮跳过。

三处按钮均无需先有相机画面或插好串口；只需任务与串口桥节点运行、状态新鲜、任务为 `wait_screen_start`。
未插串口时点击，会在串口桥登记一个启动请求，界面显示“启动已登记，等待串口连接”。
请求没有等待超时，串口连接成功后按当前连接周期生成启动事件，只放行一次；连接前不执行导航、取放或视觉坐标指令。
请求保存在当前串口桥进程内，重启串口桥后需重新登记。操作中、完成或错误锁定时不能借按钮重启。
按钮置灰时可看Qt“启动”提示或鼠标悬停说明，区分“等待节点状态”“请求已登记”和“错误锁定”。
这不是离线模拟；作业阶段仍需新图像、到位及0x43反馈，缺少条件时保持等待。
备用操作：`ros2 topic pub --once /task/manual_start std_msgs/msg/Bool '{data: true}'`。
更新代码后重新运行串口桥、任务节点及预览程序。

NX持续接收0x25状态；默认状态超时只更新在线状态，不替代屏幕启动开关或暂停任务。
串口打开、0x25 READY状态、NX终端确认键、`skip_qr_wait`都不能替代按钮。原有后续流程继续执行；
手动导航入口仍需各区域到位确认。本次没有改变码垛环1→2→3顺序或0x23/0x24粗移协议。

模型准备期间的按键事件会保留。桥接话题使用 `TRANSIENT_LOCAL / RELIABLE / depth=1`，
避免任务订阅创建较晚时丢失按键；接收时间需晚于本任务节点开始初始化的时间。
因此重新启动任务节点不会凭上一轮保留的旧消息自动启动，需重新按按钮。

## 参数与话题

两套launch（manual/tested）的源码和安装入口都会把相同参数传给任务节点与串口桥：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `require_screen_start` | `true` | 等待屏幕启动事件 |
| `require_mcu_heartbeat` | `false` | 是否额外把0x25设为任务门槛；不影响周期状态接收 |
| `mcu_heartbeat_timeout_sec` | `2.0` | 状态有效时限；超时标记online=false，额外门槛启用时也用于阻断任务 |
| `mcu_ready_confirm_count` | `3` | 仅额外任务门槛启用时，启动需要的READY确认数 |

纯离线调试可显式传 `require_screen_start:=false require_mcu_heartbeat:=false`，
同时关闭两处检查；不会模拟串口连接或机械臂回包。单独运行节点时参数也应保持一致。
若设置 `require_mcu_heartbeat:=true`，必须同时满足按钮和3帧READY心跳，运行中也会检查心跳。
无需开启该参数即可获取周期状态；NX不发送0x25查询命令，由下位机主动周期上报。

## 0x25周期状态：STM32 → NX

建议每500ms发送一帧，初始化、待命、执行任务和故障期间均继续发送。固定10字节：

```text
39 25 01 state boot_lo boot_hi seq_lo seq_hi XOR FF
```

`state`为INIT=0、READY=1、BUSY=2、FAULT=3；`boot_id`为1…65535，同次启动固定、每次复位改变；
`sequence`为0…65535，逐帧增加，65535后回到0；多字节字段小端。XOR为字节1…7异或。
示例：READY、boot_id=0x1234、sequence=1：`39 25 01 01 34 12 01 00 02 FF`。

NX收到有效新状态帧即更新状态，并由串口桥每500ms刷新状态展示。无帧、超时、断线或连接周期变化时不显示在线；
重复/旧序号不刷新有效期限。INIT和FAULT也属于有效在线状态，不等于READY。该接收过程始终运行，
与0x45开关、相机检测阶段和 `require_mcu_heartbeat` 无关。

```bash
ros2 topic echo /task/status
ros2 topic echo /serial_bridge/screen_start
ros2 topic echo /serial_bridge/mcu_state
ros2 topic echo /serial_bridge/rx
```

`/serial_bridge/screen_start`为 `std_msgs/String` JSON，包含 `event="screen_start"`、
`received_ns`、`received_monotonic_ns`、`bridge_instance`、`link_session`。
这些字段由NX生成，不增加串口字节；桥和任务应运行在同一台NX。
`/serial_bridge/rx`中记录 `screen_start:45 FF FF 45`。
`/serial_bridge/status`只表示串口连接；`/serial_bridge/mcu_heartbeat`保留有效原始0x25字段及接收元数据。

`/serial_bridge/mcu_state`为周期发布的 `std_msgs/String` JSON：

| 字段 | 含义 |
| --- | --- |
| `connected` | UART是否连接 |
| `online` | 当前连接周期内是否有未超时的有效新状态帧 |
| `state` / `state_name` | 最近一次状态数值与INIT/READY/BUSY/FAULT，未收到时为null/UNKNOWN |
| `boot_id` / `sequence` | 最近一次状态帧的启动编号和序号 |
| `age_sec` | 距最后一次有效新状态的秒数，未收到时为null |
| `ready` | online为true且最近状态为READY |

超时时保留最后状态供查看，必须结合 `online` 判断新鲜度；断线后清空状态。
`/serial_bridge/mcu_ready`的Bool与上述 `ready` 一致；没有收到0x25时为false，不能代替0x45启动开关。

## 断线恢复与验证

尚未连接时登记的手动请求会一直保留，首次连接成功才放行。已经放行的启动事件在连接变化时失效，
不能当成新的连接周期继续使用；本轮运行中断线/连接周期变化会锁定
`screen_start_error`并阻止后续作业命令，恢复连接后按键也不会自动续跑。
先确认车辆/机械臂停止、核对物料状态并处理故障，再重启串口桥和任务节点，准备新一轮。
`ring_shift_recover`不能清除启动错误。

0x45本身不携带启动编号或在线状态，周期信息通过0x25获取。默认只更新状态展示；
要让状态超时/复位额外锁定任务，需启用 `require_mcu_heartbeat`。已下发动作仍由固件处理，本次没有增加急停指令。

离线测试不打开相机或真实串口：

```bash
cd ~/agv_vision
ROS_LOG_DIR=/tmp/agv_screen_start_logs python3 -m unittest discover \
  -s agv_vision/test -p 'test_screen_start.py'
```

状态接收专项测试：`python3 -m unittest discover -s agv_vision/test -p 'test_mcu_state.py'`。

启动队列状态话题为 `/serial_bridge/start_status`（String JSON），含 `pending`、`released`、
`started`、`can_request`、`connected`、`error`。Qt、浏览器和本地窗口使用同一套启用规则，
3秒没有新状态时禁用按钮；串口设备未连接本身不会禁止登记请求。

现场依次确认：NX先开时0x25持续更新状态但不启动；按屏幕后一次0x45回包即开始；重复按键不暂停或重启；
状态超时显示offline，恢复上报后更新状态；0x43只推进当前取放动作。未测量的粗移位移仍为0，不因启动按钮而自动启用。
