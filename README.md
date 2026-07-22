# 智能搬运机器人 - 上位机视觉系统

> 2027 中国大学生工创实践与创新能力大赛 · 智能+工程创新赛道

---

## 给下位机队友：你需要准备什么

### 硬件接口

上位机通过 USB 转串口与 STM32 通信，你需要确保：

- STM32 上有可用的 UART 接口（推荐 USART1），波特率 **115200**，8N1
- 上位机侧设备路径为 `/dev/ttyUSB0`（WSL 下通过 usbip 映射）
- STM32 能解析 **9 字节定长帧**，并按协议回传 **4 字节响应帧**

| 功能码 | 指令 | 说明 | 使用场景 |
|--------|------|------|----------|
| 0x21 | MOVE_ABS | 绝对坐标移动 (x, y, time) | 导航到各区域 |
| 0x22 | MOVE_REL | 相对坐标移动 (x, y, time) | 微调位移 |
| 0x61 | ROTATE | 车体旋转 (angle, speed) | 角度修正 |
| 0x41 | SERVO | 舵机控制 (id, angle) | 夹爪开合 |
| 0x42 | CAR_TURNTABLE | 车上转盘选槽位 (1/2/3) | 选择操作环位 |
| 0x31 | CIRCLE_CENTRE | 圆环圆心偏移 (ox, oy) mm | 圆环微调 |
| 0x33 | RAWDATA | 三维坐标 (x, y, z) mm | 物块抓取 |
| 0x51 | CLEAR_GYRO | 清除陀螺仪误差 | 校准 |
| 0x32 | POS_CALI | 位置校准 (enable, dir) | 校准 |
| 0x71 | LED | LED 开关 | 指示灯 |

### STM32 必须回传的两个响应

这是上位机状态机判断"动作完成"的唯一依据，**必须实现**：

```
移动到位:  0x39  0xFF  0xFF  0x39   (4字节)
旋转到位:  0x40  0xFF  0xFF  0x40   (4字节)
```

- 车体每次完成 `CarMove_Abs` 或 `CarMove_Rel` 后，发送一次**移动到位帧**
- 车体每次完成 `CarRotate` 后，发送一次**旋转到位帧**
- 上位机收到后才会进入下一个状态，如果一直收不到会超时（30秒）后强制继续

### STM32 需要自己实现的 PID

上位机**不做 PID**，只发送原始像素偏移量（通过 `0x31` 指令）。下位机收到偏移后需要：

1. 将偏移量转换为自己的控制量（比如 PWM 差速）
2. 实现 PID 闭环控制，驱动电机微调
3. 对准后停止，等待下一步指令

上位机发送频率约 50Hz（每 20ms 一次 `0x31` 帧），下位机需要能跟上这个频率。

### 导航坐标说明

上位机通过 `MOVE_ABS x y time` 发送导航指令，参数含义：

- `x`, `y`：int16，单位由下位机定义（建议 mm）
- `time`：uint8，运动时间（单位：分秒，即 0.1 秒，范围 0~255，即最长 25.5 秒）

具体坐标值需要在 `config/params.yaml` 中的 `nav_process_area`、`nav_ring_area`、`nav_repository`、`nav_start_point` 配置，调试时由全队一起确定。

---

## 通信协议详细规格

### 帧格式（上位机 → STM32，固定 9 字节）

```
字节位置:  [0]     [1]        [2]  [3]  [4]  [5]  [6]  [7]    [8]
内容:      帧头    功能码      载荷 (6 字节, 不足补 0x00)       帧尾
固定值:    0x39    见下表      小端序 (Little-Endian)           0xFF
```

### 各指令载荷详解

#### 0x21 CarMove_Abs — 绝对坐标移动

```
[0x39][0x21][ x_lo x_hi | y_lo y_hi | time | 0x00 ][0xFF]
              ← int16 LE →  ← int16 LE →   uint8
```

| 字段 | 类型 | 说明 |
|------|------|------|
| x | int16 LE | X 目标坐标 |
| y | int16 LE | Y 目标坐标 |
| time | uint8 | 运动时间 (0.1秒/单位, 最大255=25.5秒) |

#### 0x22 CarMove_Rel — 相对坐标移动

载荷结构与 `0x21` 完全相同，但 x/y 为相对位移量。

#### 0x31 Circle_Centre_Send — 视觉偏移微调

```
[0x39][0x31][ ox_lo ox_hi | oy_lo oy_hi | 0x00 | 0x00 ][0xFF]
              ← int16 LE →  ← int16 LE →
```

| 字段 | 类型 | 说明 |
|------|------|------|
| offset_x | int16 LE | X 偏移 = 像素偏移 × 10（放大 10 倍提高精度） |
| offset_y | int16 LE | Y 偏移 = 像素偏移 × 10 |

上位机每 20ms 发送一次最新偏移，下位机需实时响应。偏移为 0 时表示已对准。

#### 0x32 位置校准

```
[0x39][0x32][ enable | direction | 0x00 | 0x00 | 0x00 | 0x00 ][0xFF]
```

| 字段 | 值 | 说明 |
|------|-----|------|
| enable | 0x01/0x00 | 启动/停止校准 |
| direction | 0~3 | 校准方向 |

#### 0x42 Car_Turntable — 三个圆环转盘选槽位

```
[0x39][0x42][ position | 0x00 × 5 ][0xFF]
```

| 字段 | 类型 | 说明 |
|------|------|------|
| position | uint8 | 槽位编号 1/2/3 |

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

### 响应帧（STM32 → 上位机，固定 4 字节）

```
移动到位: [0x39] [0xFF] [0xFF] [0x39]
旋转到位: [0x40] [0xFF] [0xFF] [0x40]
```

收到后上位机会通过 `/serial_bridge/car_reached` 或 `/serial_bridge/rotate_reached` 话题通知任务管理节点。

### 完整帧示例

上位机发送"绝对移动到 (100, 200)，时间 50（5秒）"：

```
发送: 39 21 64 00 C8 00 32 00 FF
│  │  └─x=100─┘ └─y=200─┘ t=50
│  └─CarMove_Abs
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

### 指令码发送规则

同一时刻只发一种指令码，不混发：

- **物块抓取**（转盘）：发 RAWDATA（3D 坐标 mm）
- **圆环微调**（粗加工区/暂存区）：发 CIRCLE_CENTRE（2D 偏移 mm）
- serial_bridge 纯转发，不自动发送任何指令
---

## ROS2 内部通信架构

### 节点列表

| 节点名 | 功能 | 频率 |
|--------|------|------|
| `camera_node` | USB 摄像头采集，发布图像 | 30Hz |
| `qr_scan_node` | 二维码扫描与解析 | 按需触发 |
| `ring_detect_node` | 同心圆环检测 + 偏移计算 | 30Hz |
| `serial_bridge_node` | ROS2 ↔ STM32 串口桥接 | 50Hz 发送 |
| `task_manager_node` | 比赛流程状态机（34 状态） | 30Hz |
| `vision_display_node` | OpenCV 可视化窗口 | 30Hz |

### 话题通信总览

```
camera_node
  ├─ /camera/image_raw (Image) ──────→ ring_detect_node
  │                                 ──→ task_manager_node
  │                                 ──→ vision_display_node
  └─ /camera/qr_image_raw (Image) ───→ qr_scan_node

qr_scan_node
  ├─ /qr_scan/result (QRResult) ─────→ task_manager_node
  ├─ /qr_scan/status (String) ───────→ vision_display_node
  └─ /qr_scan/processed_image ───────→ vision_display_node

ring_detect_node
  ├─ /ring_detect/offset (Float64MultiArray) → serial_bridge_node
  ├─ /ring_detect/status (String) ──────────→ vision_display_node
  └─ /ring_detect/processed_image ──────────→ vision_display_node

task_manager_node
  ├─ /serial_bridge/cmd (String) ────→ serial_bridge_node → STM32
  ├─ /task/status (String) ──────────→ (调试用)
  └─ /task/target_material (Float64MultiArray) → (调试用)

serial_bridge_node
  ├─ /serial_bridge/car_reached (Bool) ──→ task_manager_node
  ├─ /serial_bridge/rotate_reached (Bool)
  └─ /serial_bridge/status (String) ─────→ vision_display_node
```

### 自定义消息类型

#### QRResult (`agv_interfaces/msg/QRResult`)

```
bool detected              # 是否成功解码
string data                # 原始内容, 如 "452+321+254+312"
int32[3] batch1_colors     # 批次1颜色 [4,5,2]
int32[3] batch1_positions  # 批次1位置 [3,2,1]
int32[3] batch2_colors     # 批次2颜色 [2,5,4]
int32[3] batch2_positions  # 批次2位置 [3,1,2]
bool parse_ok              # 解析成功
```

颜色编号: 1=红, 2=黄, 3=蓝, 4=绿, 5=黑, 6=浅蓝

#### RingDetection (`agv_interfaces/msg/RingDetection`)

```
bool detected
float64 center_x, center_y   # 圆心像素坐标
float64 radius               # 半径
float64 offset_x, offset_y   # 相对准心偏移
float64 distance             # 偏移距离
int32 ring_count             # 同心圆环数量 (越多分越高)
string color                 # 环内颜色
bool stable                  # 检测稳定
```

#### Float64MultiArray 偏移数据 (`/ring_detect/offset`)

```
data[0] = offset_x (像素)
data[1] = offset_y (像素)
data[2] = distance (像素)
```

serial_bridge_node 订阅此话题，自动以 50Hz 频率将最新偏移通过 `0x31` 指令发送给 STM32。

---

## 上位机 ↔ 下位机 通信流程

### 典型交互时序

```
上位机 (ROS2)                           下位机 (STM32)
    │                                       │
    │── MOVE_ABS 500 300 50 (0x21) ───────→│  "移动到(500,300), 5秒"
    │                                       │  电机驱动...
    │                                       │  到达目标
    │←──── 0x39 0xFF 0xFF 0x39 ────────────│  "移动到位"
    │                                       │
    │── CIRCLE_CENTRE 15.3 -8.7 (0x31) ──→│  "偏移(153,-87), PID微调"
    │── CIRCLE_CENTRE 12.1 -6.2 (0x31) ──→│  "新偏移, 继续调"
    │── CIRCLE_CENTRE 8.4 -3.1 (0x31) ──→│  "接近了"
    │── CIRCLE_CENTRE 2.1 -0.5 (0x31) ──→│  "几乎对准"
    │   (上位机判断 distance < 8px,          │
    │    连续5帧确认对准)                    │
    │                                       │
    │── SERVO 1 255.0 (0x41) ────────────→│  "夹爪微合"
    │── SERVO 1 263.0 (0x41) ────────────→│  "夹爪全合"
    │                                       │
    │── MOVE_ABS 0 0 50 (0x21) ──────────→│  "导航到粗加工区"
    │                                       │  移动中...
    │←──── 0x39 0xFF 0xFF 0x39 ────────────│  "移动到位"
    │                                       │
    │── SERVO 1 200.0 (0x41) ────────────→│  "松开夹爪, 放下物料"
```

### 关键交互规则

1. **上位机发指令后不会阻塞等待回复**，状态机以 30Hz 轮询检查到位标志
2. **圆环偏移 50Hz 持续发送**，serial_bridge_node 自动把最新偏移发给 STM32，不需要任务管理器介入
3. **导航超时 30 秒**，如果 30 秒没收到到位信号，状态机会强制继续（防止卡死）
4. **所有舵机角度需调试**，代码中的 255.0°/263.0°/200.0°/180.0° 是参考值，实际角度取决于你的夹爪机构

---

## 项目结构与构建

### 目录结构

```
project/
├── agv_interfaces/          # 自定义消息包 (CMake)
│   └── msg/
│       ├── QRResult.msg
│       └── RingDetection.msg
├── agv_vision/              # 视觉节点包 (Python, ament_python)
│   ├── agv_vision/
│   │   ├── camera_node.py
│   │   ├── qr_scan_node.py
│   │   ├── qr_detector.py         # QR 三级检测管线
│   │   ├── ring_detect_node.py
│   │   ├── ring_detector.py       # HoughCircles 同心圆检测
│   │   ├── serial_bridge_node.py  # ROS2↔串口桥接
│   │   ├── serial_protocol.py     # STM32 通信协议
│   │   ├── material_detector.py   # HSV 颜色检测
│   │   ├── turntable_monitor.py   # 转盘停止检测
│   │   ├── task_manager_node.py   # 比赛状态机 (34状态)
│   │   ├── pid_controller.py      # PID (未启用, 留备参考)
│   │   └── vision_display_node.py # 可视化
│   ├── config/params.yaml         # 所有参数配置
│   └── launch/vision.launch.py
└── README.md
```

### 环境要求

- **系统**: WSL2 Ubuntu 22.04
- **ROS2**: Humble Hawksbill
- **Python 依赖**: opencv-python, numpy, pyzbar, pyserial
- **构建**: `colcon build --packages-select agv_interfaces agv_vision`
- **运行**: `ros2 launch agv_vision vision.launch.py`

### 参数配置 (params.yaml 关键项)

```yaml
task_manager_node:
  nav_process_area: [x, y, time]   # 粗加工区坐标 ← 需要填实际值
  nav_ring_area: [x, y, time]      # 圆环区坐标   ← 需要填实际值
  nav_repository: [x, y, time]     # 暂存区坐标   ← 需要填实际值
  nav_start_point: [x, y, time]    # 起点坐标     ← 需要填实际值

serial_bridge_node:
  serial_port: "/dev/ttyUSB0"      # 根据实际设备号修改
```

---

## 比赛流程概览（状态机 34 个状态）

```
扫码 → 批次1: 转盘抓3个 → 粗加工区放3个 → 取回3个 → 暂存区放3个
     → 回转盘(不取暂存区)
     → 批次2: 转盘抓3个 → 粗加工区放3个 → 取回3个 → 暂存区码垛3个
     → 回起点
```

批次2暂存区码垛时，同色物料必须叠放在批次1同一圆环上方。上位机通过 QR 码解析时建立的 `color_to_ring` 映射自动确定叠放位置。
