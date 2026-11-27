# AGV 智能搬运视觉系统

当前说明更新于 **2026-11-20**。项目负责 NX 端相机采集、扫码、物料识别、圆环定位、两轮取放及码垛，并通过串口与 STM32 配合执行任务。

NX已部署到 `~/project_ws`，备份位于 `~/原流程代码`；直接调试入口、验证结果及恢复步骤见[NX迁移说明](docs/nx_migration_20261120.md)。

- **0x25：下位机周期状态上报，NX 持续接收。** 启动前后均更新状态和在线信息，不代替启动按钮。
- **0x45 / 手动启动按钮：本轮启动开关。** 按一次开启，保持到本轮结束；重复按不暂停、不重启。
- **第二轮码垛：固定按地面环 1→2→3。** 依据第一轮实际放置结果，检测当前环底块，取车上同色物料叠放，收到完成反馈后再处理下一环。

## 快速启动

先加载本机 ROS 环境。推荐从源码根目录启动当前手动导航入口：

```bash
cd ~/agv_vision
ros2 launch launch/vision_manual.launch.py \
  serial_port:=/dev/ttyACM0 \
  main_camera_index:=2
```

串口路径、相机编号按实际设备调整；launch 默认串口为 `/dev/ttyUSB0`、主相机编号为 `0`。相机及作业图像默认 **640×480**。

手动 launch 默认选择 conda `project` 环境，检查ROS和串口依赖。ONNX DNN模型需要OpenCV **≥5.0**；
NX使用TensorRT `.engine`时需要TensorRT及OpenCV **≥4.5**。可以明确指定节点解释器和 `tested_model_path:=/路径/best.engine`：

```bash
ros2 launch launch/vision_manual.launch.py \
  python_executable:=/实际环境路径/bin/python3 \
  serial_port:=/dev/ttyACM0 main_camera_index:=2
```

NX 可以提前运行相机和模型，任务先停在 `wait_screen_start`。下位机上电、串口连接后，点击屏幕“启动”：

```text
屏幕 → STM32 USART4：A5 01 5A
STM32 解析 id=1
STM32 USART3 → NX：45 FF FF 45
NX 放行一轮完整任务
```

NX 只解析 STM32 转发的四字节启动回包。相机、模型准备期间的启动事件会保留；重启任务节点后需要重新按按钮，旧启动消息不会自动开启新一轮。

没有屏幕按钮时，也可以在NX端点击**手动启动**，与0x45共用本轮启动逻辑：

- 浏览器预览：另开终端执行下方命令，打开 `http://NX的IP:8080`，点击“任务状态”卡片内的“手动启动”。
- 本地任务预览窗口：点击画面下方 **START TASK**；原来的 **CONFIRM ARRIVAL** 仍只确认导航到位。
- Qt预设面板：运行 `python3 test/manual_preset_cmds_qt.py`，点击“任务启动与推进”组内的“手动启动本轮任务”。

```bash
cd ~/agv_vision
bash agv_vision/run_web_preview.sh --port 8080
```

任务和串口桥节点运行、状态新鲜且任务等待启动时，**未插串口也可以点击**；无需先有相机画面。
请求由串口桥保留，界面显示“启动已登记，等待串口连接”。串口连接成功后只放行一次，连接前不执行导航或取放。
这不是纯离线模拟：正常作业仍需相机、导航到位及0x43取放完成反馈。
作业已开始、完成或错误锁定时不能重新启动。请求保存在当前串口桥进程内，重启串口桥后需重新登记。
更新代码后需重新运行串口桥、任务节点和Qt/浏览器预览程序。

备用话题操作为：

```bash
ros2 topic pub --once /task/manual_start std_msgs/msg/Bool '{data: true}'
```

单片机没有发出启动信号时，新增**命令行强制启动**，在节点运行、串口连接且状态为
`wait_screen_start` / `wait_mcu_heartbeat` 时，另开终端输入：

```bash
ros2 topic pub --once /task/force_start std_msgs/msg/Bool '{data: true}'
```

ROS先发送新串口指令 `39 46 01 00 00 00 00 00 47 FF`（0x46），发送成功后放行本轮状态机，
并跳过本轮心跳门槛；原启动逻辑保留。**STM32须新增0x46处理，才能同时启动单片机。**
串口未连接/发送失败不启动；运行、完成或错误锁定后不会重新启动。
[完整启动操作与固件对接说明](docs/nx_startup_guide.md)。更新后需重启串口桥及任务节点。

当前手动任务节点默认 `send_nav_cmd=true`，进入导航阶段发送 `MOVE_ABS`。导航可通过下位机到位反馈或手动确认推进；默认 `nav_timeout_sec=0.0`，不会因导航等待超时自行推进。手动确认备用命令：

```bash
ros2 topic pub --once /task/manual_arrive std_msgs/msg/Bool '{data: true}'
```

只有导航等待阶段接受手动确认；该操作不能绕过屏幕启动开关。

安装运行时，在已配置相同 Python/ROS 依赖的工作空间构建并加载安装环境，然后执行：

```bash
colcon build --packages-select agv_vision
source install/setup.bash
ros2 launch agv_vision vision_manual.launch.py serial_port:=/dev/ttyACM0
```

另有 `vision_tested.launch.py` 完整任务入口，使用固定任务码，扫码暂时停用。两套任务入口选择其一运行。详细操作见[手动任务说明](docs/task_manager_manual.md)及[屏幕启动与状态协议](docs/nx_screen_start.md)。

## 当前节点与模块

```text
camera_node → /camera/image_raw → task_manager_node_manual
                                        ↓ /serial_bridge/cmd
                                 serial_bridge_node ↔ STM32
                                        ↓ 状态、启动、到位、机械臂与粗移反馈
                                 task_manager_node_manual
```

| 文件/入口 | 用途 |
| --- | --- |
| [camera_node.py](agv_vision/camera_node.py) | 主相机采集；独立扫码相机可选 |
| [vision_manual.launch.py](launch/vision_manual.launch.py) | 一键启动相机、串口桥及手动任务节点，默认主相机直接扫码 |
| [task_manager_node_manual.py](agv_vision/task_manager_node_manual.py) | 两轮完整任务、扫码与导航等待、YOLO预加载及区域模块调度 |
| [task_manager_node_tested.py](agv_vision/task_manager_node_tested.py) | 固定任务码的完整任务入口 |
| [serial_bridge_node.py](agv_vision/serial_bridge_node.py) | 串口转发、启动门槛及反馈发布 |
| [serial_protocol.py](agv_vision/serial_protocol.py) | 公共帧编码与接收解析 |
| [mcu_heartbeat.py](agv_vision/mcu_heartbeat.py) | 0x25状态监测及可选的任务心跳门槛 |
| [screen_start.py](agv_vision/screen_start.py) | 0x45本轮启动开关 |
| [ring_process_task.py](agv_vision/ring_process_task.py) | 手动入口的粗加工：数字环号识别、Hough放置定位、YOLO抓回 |
| [ring_identity_cache.py](agv_vision/ring_identity_cache.py) | 环内数字识别与身份缓存；不生成缺失环坐标 |
| [test_stack_place.py](test/test_stack_place.py) | 第二轮按环1→2→3检测底块、同色码垛 |
| [ring_shift_controller.py](agv_vision/ring_shift_controller.py) | 基于实测标定与0x23/0x24的环间粗移 |

主相机同时用于物料、圆环及默认扫码。`use_qr_camera:=true` 可启用副相机扫码；`enable_qr_scan:=false` 使用固定任务码。单独运行各任务脚本可能打开硬件；完整任务入口统一由 ROS 相机和串口桥提供数据。

## 0x25周期状态与0x45启动开关

两条接收通道分别处理，默认行为如下：

| 接收内容 | 作用 | 对流程的影响 |
| --- | --- | --- |
| 0x25周期状态 | 更新INIT、READY、BUSY、FAULT、启动编号、序号、在线状态 | 不自动启动；默认超时只标离线 |
| `45 FF FF 45` | 开启本轮流程 | 一次放行；重复按不暂停或重启 |
| `43 FF FF 43` | 当前取放完成 | 仅推进已开始的取放步骤 |

建议 STM32 每 **500 ms** 主动上报一次0x25；NX不发送0x25查询指令。状态帧固定10字节：

```text
39 25 01 state boot_lo boot_hi seq_lo seq_hi XOR FF
```

| 字段 | 定义 |
| --- | --- |
| version | 固定1 |
| state | INIT=0，READY=1，BUSY=2，FAULT=3 |
| boot_id | uint16 LE，1…65535；本次启动固定，每次MCU复位改变 |
| sequence | uint16 LE，逐帧增加，65535后回到0 |
| XOR | 字节1…7逐字节异或 |

示例：READY、boot_id=0x1234、sequence=1：`39 25 01 01 34 12 01 00 02 FF`。

状态接收始终开启，与是否按启动、当前作业阶段及 `require_mcu_heartbeat` 无关。重复/旧序号不会刷新在线期限；默认 **2秒** 无有效新状态后标记 `online=false`。串口打开但未收到状态时为UNKNOWN，不会显示READY。

```bash
ros2 topic echo /serial_bridge/mcu_state
ros2 topic echo /serial_bridge/screen_start
ros2 topic echo /task/status
ros2 topic echo /serial_bridge/rx
```

`/serial_bridge/mcu_state` 为周期发布的 `std_msgs/String` JSON，包含 `connected`、`online`、`state`、`state_name`、`boot_id`、`sequence`、`age_sec`、`ready`。超时时状态字段保留最后一次接收值，必须结合 `online` 判断是否有效。`/serial_bridge/mcu_ready` 仅在在线且状态为READY时为true。

| 启动/状态参数 | 默认值 | 含义 |
| --- | --- | --- |
| `require_screen_start` | `true` | 等待屏幕0x45启动开关 |
| `require_mcu_heartbeat` | `false` | 额外把周期状态作为任务门槛；不控制接收是否开启 |
| `mcu_heartbeat_timeout_sec` | `2.0` | 状态有效期限；额外门槛启用时也用于阻断任务 |
| `mcu_ready_confirm_count` | `3` | 仅额外门槛启用时的READY确认次数 |

两套launch都会把相同参数传给串口桥和任务节点。若显式设置 `require_mcu_heartbeat:=true`，则需同时满足屏幕启动和连续3帧有效READY；运行中心跳超时、FAULT、复位等会锁定等待恢复。纯离线调试可显式关闭两项门槛，但不会模拟串口或动作完成。

运行中串口断开或连接周期改变会锁定 `screen_start_error`，后续按启动键不会自动续跑。应处理故障、核对物料状态，再重启串口桥和任务节点。0x45本身不携带状态或急停信息。完整说明见[屏幕启动与下位机状态交接文档](docs/nx_screen_start.md)。

## 两轮任务与码垛顺序

任务码为四组三位数字，用三个 `+` 连接：

```text
412+321+214+312
第一批颜色 + 第一批环位 + 第二批颜色 + 第二批环位
```

同批颜色与环位逐项对应；两批包含相同的三个不同颜色，环位各为1/2/3的排列。手动入口默认备用码为 `412+321+214+312`，launch中的 `task_code` 留空时沿用节点默认值。

| 阶段 | 当前行为 |
| --- | --- |
| 原料区 | 按本批颜色顺序抓取，装入车槽1/2/3 |
| 粗加工放置 | 按本批任务码位置组放对应物料；环内数字确认环号，Hough圆心用于精定位 |
| 手动入口粗加工抓回 | YOLO定位当前目标颜色物料，按任务颜色顺序抓回车槽 |
| 第一轮暂存 | 保存实际放置的颜色与地面环号对应关系 |
| 第二轮码垛 | 固定地面环1→2→3，依次检测该环第一轮底块，选择车上同色槽位叠放 |
| 完成 | 返回起点，结束本轮 |

圆环身份默认使用CNN v5识别外圆内部ROI中的印刷数字，可用 `ring_digit_backend:=ocr` 切换通用OCR。身份缓存只维持已确认身份；当前不可见的环不输出预测坐标，不借用其他环坐标。细节见[粗加工模块说明](agv_vision/docs/ring_process_cached_module.md)。

第二轮码垛使用第一轮实际保存的“颜色→环号”对应关系，无需重新读取被底块遮住的数字。先检测1号环对应颜色，发送当前底块坐标和车上同色槽号；收到0x43后清除旧坐标，再从新图像检测2号环对应颜色，最后处理3号环。检测不到当前底块、同色候选不唯一或坐标无效时不跳环、不发送旧坐标。

例如第一轮1/2/3号环依次是黄2、红1、绿4，第二轮车槽1/2/3依次是绿4、黄2、红1：

| 目标地面环 | 检测底块颜色 | 0x33车上取料槽号 |
| --- | --- | --- |
| 1 | 黄2 | 2 |
| 2 | 红1 | 3 |
| 3 | 绿4 | 1 |

单独预演码垛时，需要提供实际颜色与环位的对应关系：

```bash
python3 test/test_stack_place.py --dry-run \
  --first-round-colors 2 1 4 --first-round-positions 1 2 3 \
  --slot-colors 4 2 1
```

该命令不连接串口，但会使用相机和模型。旧 `--order-colors` 仅兼容并校验颜色，不能改变1→2→3码垛顺序。

## 串口格式与槽号

公共协议沿用115200、8N1。普通控制帧默认10字节，0x31/0x33视觉帧为14字节，多字节字段均为小端。

```text
普通控制帧：39 function payload[6] XOR FF
0x31：39 31 ox:int16 oy:int16 slot:uint16 yaw:float32 XOR FF
0x33：39 33  x:int16  y:int16 slot:uint16 yaw:float32 XOR FF
```

0x31/0x33的XY单位为mm，yaw单位为度。14字节帧的XOR覆盖字节1…11，不包含帧头、校验和帧尾；不发送Z，深度仅在NX本地用于换算和有效性检查。浮点载荷可能包含FF，应按功能码、固定长度与校验解析。

**地面环号与车上槽号分别使用。** 当前完整流程中，0x31第三字段为本次车上取料槽号；0x33第三字段为抓回的存入槽号或码垛的取料槽号。公共接口保留 `ring_id` / `target_index` 参数名，不能因此把地面环号填进车槽字段。作业中使用明确的1/2/3槽号；公共底层接口的0仅表示未配置。

| 功能码/回包 | 方向 | 用途 |
| --- | --- | --- |
| 0x21 | NX→STM32 | 区域导航：zone_id=0起点、1二维码、2原料、3粗加工、4暂存；余下载荷补0 |
| 0x22 | NX→STM32 | 普通相对移动/搜索；不用于环间粗移 |
| 0x23 | NX→STM32 | 环间粗移RING_SHIFT，含场地XY位移、时长、请求号 |
| 0x24 | STM32→NX | 环间粗移状态，10字节 |
| 0x25 | STM32→NX | 周期状态，10字节 |
| 0x31 | NX→STM32 | 环心XY偏移、车槽号、yaw，14字节 |
| 0x33 | NX→STM32 | 物料XY、车槽号、yaw，14字节 |
| `39 FF FF 39` | STM32→NX | 移动完成 |
| `40 FF FF 40` | STM32→NX | 旋转完成 |
| `43 FF FF 43` | STM32→NX | 取放完成 |
| `45 FF FF 45` | STM32→NX | 屏幕启动开关 |

旧0x42选环、0x44机械臂、0x61旋转等接口仍保留在公共协议中；当前粗加工、暂存和码垛坐标流程由下位机根据坐标执行动作，不依赖旧0x44触发。具体编码见[公共协议源码](agv_vision/serial_protocol.py)。

二维码显示使用独立变长帧：

```text
3A 81 N ASCII任务码[N] XOR FF
```

XOR覆盖功能码、长度及任务码字节，长度为N+5；四组三位任务码含三个加号，共15字节。公共接口 `send_qrcode(text)` 会先校验任务码。

## 目标出视野与环间粗移

环间粗移使用独立0x23请求和0x24状态，仅在已有完成工位、目标不可见且配置有效时申请。
以下为当前手动入口的配置；本次迁移保留源码现值，未进行场地位移实测。设为0可禁用对应粗移：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `process_3_to_1_dy_mm` | `-300.0` | 粗加工3→1有符号场地Y位移，需与现场实测一致 |
| `storage_3_to_1_dx_mm` | `-300.0` | 暂存/码垛3→1有符号场地X位移，需与现场实测一致 |
| `shift_equal_spacing_confirmed` | `true` | 当前手动入口配置；须确认现场等距才可用于相邻工位 |
| `shift_ratio` | `0.7` | 粗移比例 |
| `shift_time_ds` | `0` | 3↔1期望时长，0使用固件默认速度 |

粗移期间屏蔽视觉坐标；只有匹配区域和请求号的DONE才重新识别，且丢弃完成前采集的图像。失败、取消、断线或缺少终态不会按“时间到了”当作成功；一次粗移后仍看不到目标时保持等待。

0x23/0x24需要下位机按接口实现并联调。人工恢复必须先确认停车与旧请求取消；`ring_shift_recover`只清理粗移状态，不清除启动错误、不自动重放位移。详细帧格式和状态定义见[环间粗移接口v1](agv_vision/docs/ring_shift_interface_v1.md)。

## 离线验证

使用能加载项目ROS/Python依赖的解释器。以下测试使用模拟串口/检测，不打开真实设备：

```bash
ROS_LOG_DIR=/tmp/agv_tests python3 -m unittest discover \
  -s agv_vision/test -p 'test_mcu_*.py'
ROS_LOG_DIR=/tmp/agv_tests python3 -m unittest discover \
  -s agv_vision/test -p 'test_screen_start.py'
ROS_LOG_DIR=/tmp/agv_tests python3 -m unittest discover \
  -s agv_vision/test -p 'test_ring_shift_v1.py'
ROS_LOG_DIR=/tmp/agv_tests python3 -m unittest discover \
  -s test -p 'test_stack_place_logic.py'
```

这些检查覆盖周期状态、启动开关、重复/过期消息、环间粗移反馈及各车槽/底块排列下的码垛。当前验证为离线回归，仍需下位机固件对接和实车联调。

## 颜色编号

| 编号 | 颜色 |
| --- | --- |
| 1 | 红 |
| 2 | 黄 |
| 3 | 蓝 |
| 4 | 绿 |
| 5 | 黑 |
| 6 | 浅蓝 |

## IMU 数据读取

已接入 LPMS BE IMU 驱动和位置解算，当前默认只读取数据、发布 ROS 话题，不连接 STM32 串口、不发送 0x66。
启动与归零时保持静止至少 2 秒，等待解算初始化；原始 IMU 数据可直接读取。

```bash
cd ~/agv_vision
bash scripts/build_imu.sh
bash scripts/run_imu.sh imu_port:=/dev/ttyUSB1 imu_baud_rate:=115200
```

另开终端查看原始加速度、角速度和姿态：

```bash
source /opt/ros/humble/setup.bash
source ~/agv_vision/.imu_runtime/install/setup.bash
ros2 topic echo /rcs_imu/data --qos-reliability best_effort
```

欧拉角见 `/rcs_imu/rpy_deg`（度），解算 x/y/yaw 见 `/rcs_location/algorithm/imu/state`（厘米、度）。
与视觉任务同用时，在原 launch 命令后增加 `enable_imu:=true imu_port:=/dev/ttyUSB1`，IMU 转发仍保持关闭。
后续需要转发时显式加 `imu_forward_enabled:=true`。配置和验证见 [IMU 部署说明](docs/imu_serial_0x66.md)。
