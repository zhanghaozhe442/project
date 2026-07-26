# AGV 智能搬运视觉系统

2027 工创赛 AGV 搬运机器人视觉系统，基于 ROS2 Humble + Python，运行于 WSL Ubuntu 22.04。

负责摄像头采集、二维码扫码、物料颜色识别、同心圆环检测，通过串口与 STM32 底盘通信，编排完整的搬运比赛流程。

## 系统架构

```
camera_node ── /camera/image_raw ──┬── task_manager_node ── /serial_bridge/cmd ── serial_bridge_node ── STM32
                                   ├── ring_detect_node                           │
                                   └── qr_scan_node                               │
                                                                                  │
ring_detect_node ── /ring_detect/offset ── task_manager_node                      │
serial_bridge    ── /serial_bridge/car_reached ── task_manager_node               │
serial_bridge    ── /serial_bridge/rotate_reached ── task_manager_node            │
serial_bridge    ── /serial_bridge/crane_done ── task_manager_node                │
```

双摄像头：主摄像头（index 0）用于物块识别 + 圆环检测，独立扫码摄像头（index 1）用于二维码扫描。

## 节点说明

| 节点 | 文件 | 功能 |
|------|------|------|
| camera_node | camera_node.py | USB 摄像头采集，发布图像 |
| qr_scan_node | qr_scan_node.py | 二维码扫描，解析任务码 |
| ring_detect_node | ring_detect_node.py | 同心圆环检测，发布 mm 偏移 |
| serial_bridge_node | serial_bridge_node.py | 串口桥接，纯转发（不自动发送） |
| task_manager_node | task_manager_node.py | 状态机，编排整个比赛流程 |
| vision_display_node | vision_display_node.py | 可视化显示（可选） |

## 核心模块

| 模块 | 功能 |
|------|------|
| serial_protocol.py | STM32 串口协议（9 字节定长帧 + 二维码原始ASCII，115200 波特率） |
| material_detector.py | 物料颜色识别（HSV 阈值 + 轮廓检测，6 色） |
| ring_detector.py | 同心圆环检测（HoughCircles + 同心圆过滤 + 颜色识别） |
| qr_detector.py | 二维码扫码（OpenCV 快速 + 透视变换深度管线） |
| coord_converter.py | 像素→mm 转换（针孔模型 + 去畸变） |
| detection_filter.py | 检测值平滑滤波（指数加权移动平均） |
| turntable_monitor.py | 转盘停止检测（帧差法 + 运动像素占比） |
| pid_controller.py | PID 控制器（上位机备用，实际 PID 由 STM32 处理） |

## STM32 串口协议

### 9字节帧格式（上位机 → STM32，固定 9 字节）

```
字节位置:  [0]     [1]        [2]  [3]  [4]  [5]  [6]  [7]    [8]
内容:      帧头    功能码      载荷 (6 字节, 不足补 0x00)       帧尾
固定值:    0x39    见下表      小端序 (Little-Endian)           0xFF
```

### 9字节帧指令列表

| 功能码 | 名称 | 说明 |
|--------|------|------|
| 0x21 | CarMove_Abs | 绝对坐标移动 |
| 0x22 | CarMove_Rel | 相对坐标移动 |
| 0x31 | Circle_Centre | 视觉偏移微调(mm) |
| 0x32 | Pos_Cali | 位置校准 |
| 0x33 | RawData | 三维坐标(mm, 物料检测用) |
| 0x42 | Car_Turntable | 粗加工区暂存区圆环选槽位(1/2/3) |
| 0x51 | Clear_Gyro | 清除陀螺仪误差 |
| 0x61 | Rotate | 车体旋转 |
| 0x71 | LED | LED控制 |

### 9字节帧各指令载荷详解

#### 0x21 CarMove_Abs — 导航到区域

```
[0x39][0x21][ zone_id | 0x00 × 5 ][0xFF]
```
因为原料区暂存区粗加工区二维码的位置不确定
改用导航到一个保守的点然后视觉检测到位再停车
| 字段 | 类型 | 说明 |
|------|------|------|
| zone_id | uint8 | 区域编号 0=起点 1=二维码区 2=原料区 3=粗加工区 4=暂存区 |

STM32 收到后根据区域编号查表映射实际地图坐标，不再传 x/y/time。
注意：推荐下位机第一轮的时候执行抓取时读取当前坐标，为第二次导航提供准确坐标
      0 对应起点坐标的映射
      1 对应qr码区的映射
      2 对应原料区的映射
      3 对应粗加工区的映射
      4 对应暂存区的映射
      注意去重，指令码往往防止丢包，发送多次
#### 0x22 CarMove_Rel — 相对坐标移动

```
[0x39][0x22][ x_lo x_hi | y_lo y_hi | time | 0x00 ][0xFF]
← int16 LE →  ← int16 LE →   uint8
```

| 字段 | 类型 | 说明 |
|------|------|------|
| x | int16 LE | X 方向相对位移 (mm) |
| y | int16 LE | Y 方向相对位移 (mm) |
| time | uint8 | 运动时间 (0.1秒/单位, 最大255=25.5秒) |

#### 0x31 Circle_Centre — 视觉偏移微调

```
[0x39][0x31][ ox_lo ox_hi | oy_lo oy_hi | 0x00 | 0x00 ][0xFF]
← int16 LE →  ← int16 LE →
```

| 字段 | 类型 | 说明 |
|------|------|------|
| offset_x | int16 LE | X 偏移 (mm) |
| offset_y | int16 LE | Y 偏移 (mm) |

上位机每 30Hz 发送一次最新偏移，下位机需实时响应。偏移为 0 时表示已对准。

#### 0x32 位置校准

```
[0x39][0x32][ enable | direction | 0x00 | 0x00 | 0x00 | 0x00 ][0xFF]
```

| 字段 | 值 | 说明 |
|------|-----|------|
| enable | 0x01/0x00 | 启动/停止校准 |
| direction | 0~3 | 校准方向 |

#### 0x41 舵机控制

```
[0x39][0x41][ servo_id | angle_lo angle_hi | 0x00 | 0x00 | 0x00 ][0xFF]
uint8       ← uint16 LE →
```

| 字段 | 类型 | 说明 |
|------|------|------|
| servo_id | uint8 | 舵机编号 (1~4) |
| angle | uint16 LE | 角度 × 10（0.1°精度，如 2550 = 255.0°） |

夹爪典型值：微合 ≈ 255.0°（2550），全合 ≈ 263.0°（2630），松开 ≈ 200.0°（2000）。实际值需调试。

#### 0x42 Car_Turntable — 圆环放置位

```
[0x39][0x42][ position | 0x00 × 5 ][0xFF]
```

| 字段 | 类型 | 说明 |
|------|------|------|
| position | uint8 | 圆环编号 1/2/3 |

#### 0x33 RawData — 三维坐标（物料检测）

```
[0x39][0x33][ x_lo x_hi | y_lo y_hi | z_lo z_hi ][0xFF]
← int16 LE →  ← int16 LE →  ← int16 LE →
```

| 字段 | 类型 | 说明 |
|------|------|------|
| x | int16 LE | X 坐标 (mm) |
| y | int16 LE | Y 坐标 (mm) |
| z | int16 LE | Z 坐标 / 深度 (mm) |

#### 0x51 清除陀螺仪误差

```
[0x39][0x51][ state | 0x00 × 5 ][0xFF]
```

#### 0x61 车体旋转

```
[0x39][0x61][ angle_lo angle_hi | speed | 0x00 | 0x00 | 0x00 ][0xFF]
← int16 LE →      uint8
```

| 字段 | 类型 | 说明 |
|------|------|------|
| angle | int16 LE | 旋转角度 (度) |
| speed | uint8 | 旋转速度 (0~255) |

#### 0x71 LED 控制

```
[0x39][0x71][ on_off | 0x00 × 5 ][0xFF]
```

### 二维码协议（原始 ASCII 格式）

二维码字符串长度超过 9 字节帧的 6 字节载荷限制，因此使用独立通道 **原始 ASCII 发送**。

#### 格式

```
上位机发送: "QR:452+321+254+312\n"
             │    └────────────┘ │
             │         └─ 二维码原始字符串 (15字符)
             └───────────── "QR:" 前缀, STM32 检测到后进入接收模式
                            '\n' 结束符
```

#### STM32 接收逻辑

1. UART 接收中断检测到 `'Q'` → 进入 `QR_WAITING_COLON` 状态
2. 继续收到 `'R'` → 等待 `':'`
3. 收到 `':'` → 进入 `QR_READING` 状态，开始缓存后续 ASCII 字符
4. 收到 `'\n'` → 结束接收，设置 `new_data = 1` 标志
5. 主循环轮询 `new_data`，将 `buf` 中的内容显示到屏幕

#### 示例

```
上位机发送: QR:452+321+254+312\n
STM32 收到的字节: [0x51][0x52][0x3A][0x34][0x35][0x32][0x2B][0x33][0x32][0x31][0x2B][0x32][0x35][0x34][0x2B][0x33][0x31][0x32][0x0A]
                  Q     R     :     4     5     2     +     3     2     1     +     2     5     4     +     3     1     2    \n
```

#### 与 9 字节帧的兼容性

二维码原始数据不包含 `0x39`（帧头），且前缀以 `Q` 开头，不会与字节帧的 `0x39` 帧头冲突。两者共用同一串口，互不干扰。

### 指令码发送规则

同一时刻只发一种指令码，不混发：

- **物块抓取**（转盘）：发 RAWDATA（3D 坐标 mm）
- **圆环微调**（粗加工区/暂存区）：发 CIRCLE_CENTRE（2D 偏移 mm）
- **二维码显示**（扫码成功后）：发 QRCODE（原始 ASCII）
- serial_bridge 纯转发，不自动发送任何指令

### 响应帧（STM32 → 上位机，固定 4 字节）

```
移动到位: [0x39] [0xFF] [0xFF] [0x39]
旋转到位: [0x40] [0xFF] [0xFF] [0x40]
抓取/放置完毕: [0x43] [0xFF] [0xFF] [0x43]
```

收到后上位机会通过 /serial_bridge/car_reached、/serial_bridge/rotate_reached 或 /serial_bridge/crane_done 话题通知任务管理节点。

### 完整帧示例

上位机发送"导航到原料区(区域2)"：

```
发送: 39 21 02 00 00 00 00 00 FF
│  │  └─zone_id=2
│  └─CarMove_Abs (导航到区域)
└─帧头                               └─帧尾

STM32 完成后回传: 39 FF FF 39
```

上位机发送"视觉偏移 (15.3, -8.7) 像素"：

```
实际发送值: offset_x = 15.3 × 10 = 153, offset_y = -8.7 × 10 = -87
153 的 int16 LE: 99 00
-87 的 int16 LE: A9 FF (补码)

发送: 39 31 99 00 A9 FF 00 00 FF
```

上位机发送二维码任务码到 STM32 屏幕显示：

```
发送: QR:452+321+254+312\n
      │ └───────────────┘│
      └─ 原始ASCII, 不走帧封装
STM32 接收: 检测 "QR:" 前缀, 提取内容, 显示到屏幕
```

## 比赛流程（状态机）

导航路线：起点→二维码板→原料区→粗加工区→(原地取回)→暂存区→原料区→粗加工区→(原地取回)→暂存区→起点

```
阶段0   导航到二维码板       IDLE → GOTO_QR
阶段0.5 导航到原料区         GOTO_QR (扫码回调) → GOTO_MATERIAL → B1_WAIT_TT
阶段2   转盘抓第一批(x3)     B1_WAIT_TT → SEARCH → APPROACH → GRAB → NEXT (循环)
阶段3   粗加工区放置(x3)     GOTO_PROC1 → PLACE_APPROACH → PLACE_DO → PLACE_NEXT
阶段4   粗加工区原地取回(x3) PICK_RINGS (车已在粗加工区, 无需导航)
阶段5   暂存区放置(x3)       GOTO_REPO1 → REPO1_APPROACH → REPO1_DO → REPO1_NEXT
阶段6   转盘抓第二批(x3)     GOTO_MATERIAL → B2_WAIT_TT → SEARCH → APPROACH → GRAB → NEXT
阶段7   粗加工区放置(x3)     GOTO_PROC2 → PLACE_APPROACH → PLACE_DO → PLACE_NEXT
阶段7.5 粗加工区原地取回(x3) PICK_RINGS2 (车已在粗加工区, 无需导航)
阶段8   暂存区码垛(x3)       GOTO_REPO2 → REPO2_APPROACH → REPO2_DO → REPO2_NEXT
阶段9   回起点               GOTO_START → ALL_DONE
```

## 圆环微调流程

车到达区域后停着不动，不做环间移动。微调步骤：

1. 发送 CAR_TURNTABLE {ring_pos} 告诉 STM32 操作第几个环位（1/2/3）
2. 开启 ring_detect_node 检测同心圆环
3. 检测到偏移后，每 30Hz 发送 CIRCLE_CENTRE (mm) 给 STM32 PID 微调
4. 视野中可见环数自动选择：1环用单环质心，2环用总体质心(中点)，3环用目标环
5. 两环可见时自动计算两环连线角度作为 yaw，用于 ROTATE 修正
6. 偏航角超 5 度 → 发送 ROTATE 修正角度
7. 关闭 ring_detect_node，进入放置/取回动作
8. 放置/取回动作完成后等待 crane_done 信号确认，再切换到下一个

未检测到时 ring_detect_node 发布 NaN，task_manager 收到 NaN 重置状态不发指令。

## 物块抓取流程

从转盘抓取物料（阶段2/6），车上转盘自动旋转（1→2→3），无需串口指令。

1. 等待转盘停稳（turntable_monitor 帧差法检测运动像素，连续N帧低于阈值）
2. material_detector 在画面中查找目标颜色物块（HSV 阈值分割 + 轮廓检测）
3. coord_converter 将像素坐标转为 mm 坐标（利用物料已知直径 50mm 估算深度）
4. detection_filter 平滑 mm 坐标（指数加权移动平均，防抖）
5. 每 30Hz 发送 RAWDATA (x, y, z) mm 给 STM32
6. 发送 RAWDATA 后直接判定对准（物料已在 WAIT_TT 阶段视觉居中）
7. 发送 SERVO 闭合夹爪 → 等待 crane_done 确认抓取完毕
8. 切换下一个物料，循环直到 3 个抓完

颜色判定：任务码指定每批 3 个颜色编号，只检测目标颜色的物块。

## 二维码解析格式

任务码格式：`"452+321+254+312"`（4组3位数，用 `+` 连接）

| 组 | 含义 |
|----|------|
| batch1_colors(452) | 批次1的3个物料颜色编号 |
| batch1_positions(321) | 批次1的3个放置位置(环号) |
| batch2_colors(254) | 批次2的3个物料颜色编号 |
| batch2_positions(312) | 批次2的3个放置位置(环号) |

## 环境依赖

- Ubuntu 22.04 (WSL2)
- ROS2 Humble
- Python 3.10+
- opencv-python, pyzbar, numpy, pyserial

## 构建与运行

```bash
# 构建
cd ~/ws/src
colcon build --packages-select agv_vision
source ~/ws/install/setup.bash

# 启动全部节点
ros2 launch agv_vision vision.launch.py

# 指定串口
ros2 launch agv_vision vision.launch.py serial_port:=/dev/ttyUSB1

# 不启动可视化
ros2 launch agv_vision vision.launch.py display:=false
```

## 配置

参数文件：config/params.yaml

主要参数：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| approach_threshold | 8.0 | 对准判定距离 (mm) |
| approach_confirm_frames | 5 | 对准确认帧数 |
| fine_tune_timeout_sec | 30.0 | 微调超时 (秒) |
| angle_threshold_deg | 2.0 | 角度修正阈值 (度) |
| grab_delay_sec | 0.5 | 抓取动作延时 (秒) |
| place_delay_sec | 0.8 | 放置后稳定等待 (秒) |
| nav_timeout_sec | 30.0 | 导航超时 (秒) |
| nav_material_area | [0,0,50] | 原料区(转盘)导航坐标 |

## 颜色编号

| 编号 | 颜色 |
|------|------|
| 1 | 红 |
| 2 | 黄 |
| 3 | 蓝 |
| 4 | 绿 |
| 5 | 黑 |
| 6 | 浅蓝 |