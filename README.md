# AGV 智能搬运视觉系统

10.17更新：`test_ring_place.py` 和 `test_ring_place_grab.py` 的 `0x31` 将 `stable` 替换为小端 `float32` 偏航角，总帧长改为13字节；之前新增的 `0x61` 发送已注释。ROS 节点仍使用原10字节协议，详见下文。

10.16更新，因为抓取和放置齿条行程不同，这个版本统一用0x42作为抓取触发，0x44作为放置触发，防止逻辑混乱。
针对物体放在圆环上会把圆环挡住，所以码垛和放置后抓回统一用0x33，检测物体坐标。
负责摄像头采集、二维码扫码、物料颜色识别、同心圆环检测，通过串口与 STM32 底盘通信，编排完整的搬运比赛流程。

## 系统架构

```
camera_node ── /camera/image_raw ──┬── task_manager_node ── /serial_bridge/cmd ── serial_bridge_node ── STM32
                                   ├── ring_detect_node                           │
                                   └── qr_scan_node                               │
                                                                                  │
ring_detect_node ── /ring_detect/offset ── task_manager_node                      │
task_manager     ── /material_detect/slots ── (下位机/状态机: 物块槽位, 缺失填NaN)  │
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
| ring_detect_node | ring_detect_node.py | 同心圆环检测，固定ID槽位跟踪，发布 mm 偏移（缺失环槽填 NaN） |
| serial_bridge_node | serial_bridge_node.py | 串口桥接，纯转发（不自动发送） |
| task_manager_node | task_manager_node.py | 状态机，编排整个比赛流程；发布物块槽位、car_reached 放行微调 |
| vision_display_node | vision_display_node.py | 可视化显示（可选） |

## 槽位固定ID跟踪（物块 / 圆环）

用同一套 `MaterialSlotTracker`（固定 ID 跨帧跟踪）给检测目标维护**物理槽位号 1/2/3**，与位置或出现顺序无关：

- 最近邻匹配（按质心距离）维持轨迹 ID；丢失若干帧后转幽灵记忆，**保留原编号**
- 目标消失后重现 → 恢复原编号（如 1 号消失后回来仍是 1 号）
- **3 个目标同时可见 → 强制从左到右重新分配 1/2/3**（消除漂移）
- 参数：`slot_match_dist` / `slot_lost_frames` / `slot_ghost_frames`

应用场景：

1. **物块槽位**（`material_detector.MaterialSlotTracker` + `detect_slots()`）
   - `MaterialDetector.detect_slots(frame)` → `(tracked, missing_slots)`，每个物块带 `slot_id`
   - `task_manager_node` 以 10Hz 发布 `/material_detect/slots`（`Float64MultiArray` 6 元素）：
     `[slot1_x, slot1_y, slot2_x, slot2_y, slot3_x, slot3_y]`，缺失槽填 `NaN`
   - 例：抓走 1 号 → `[nan, nan, x2, y2, x3, y3]`，剩余物块仍为 2/3 号（不重排）
   - 到达原料区进入转盘阶段时自动重置跟踪器，每批从全新 3 槽状态建立记忆

2. **圆环槽位**（`ring_detect_node`，环=物料放置槽位）
   - 检测到的环中心喂给 `MaterialSlotTracker`，得到物理环号后**按环号填 offset 槽位**，缺失（被物块遮挡）填 NaN
   - 例：1 号环被物块遮挡 → 槽位 `[NAN, 2, 3]`；3 号环遮挡 → `[1, 2, NAN]`
   - 3 环全见时强制左到右 = 1,2,3；检测启动（trigger）时重置跟踪器

## 核心模块

| 模块 | 功能 |
|------|------|
| serial_protocol.py | STM32 串口协议（10字节定长帧含XOR校验 + 二维码变长帧含XOR校验，115200 波特率） |
| test/ring_serial_protocol.py | 两个圆环测试脚本的协议扩展：0x31使用13字节帧，携带float32偏航角；其他指令沿用10字节帧 |
| test/stack_serial_protocol.py | 码垛0x33使用14字节帧：XY + 圆盘目标索引(uint16 LE) + 车体yaw(float32 LE)；码垛只发送0x33 |
| material_detector.py | 物料颜色识别（HSV 阈值 + 轮廓检测，6 色）+ 固定ID槽位跟踪（MaterialSlotTracker/detect_slots） |
| ring_detector.py | 同心圆环检测（HoughCircles + 同心圆过滤 + 颜色识别） |
| qr_detector.py | 二维码扫码（OpenCV 快速 + 透视变换深度管线） |
| coord_converter.py | 像素→mm 转换（针孔模型 + 去畸变） |
| detection_filter.py | 检测值平滑滤波（指数加权移动平均） |
| turntable_monitor.py | 转盘停止检测（帧差法 + 运动像素占比） |
| pid_controller.py | PID 控制器（上位机备用，实际 PID 由 STM32 处理） |

## STM32 串口协议

### 普通指令帧（上位机 → STM32，固定 10 字节，带 XOR 校验）

```
字节位置:  [0]     [1]        [2]-[7]         [8]       [9]
内容:      帧头    功能码      载荷 (6 字节)    XOR校验    帧尾
固定值:    0x39    见下表      小端序          异或和     0xFF
```

XOR 校验 = 功能码 ⊕ 载荷[0] ⊕ 载荷[1] ⊕ ... ⊕ 载荷[5]

例外：两个圆环测试脚本的 `0x31` 使用9字节载荷、13字节整帧；码垛脚本的 `0x33` 使用10字节载荷、14字节整帧。XOR均覆盖功能码和全部载荷；不增加长度字段，下位机须使用对应脚本的协议版本确定帧长。

### 功能码（一次性指令，指挥下位机执行操作）

| 功能码 | 名称 | 说明 |
|--------|------|------|
| 0x21 | CarMove_Abs | 导航到指定区域，下位机查表映射坐标 |
| 0x22 | CarMove_Rel | 相对位移 (mm) |
| 0x42 | Select_Ring | 选择目标环位 1/2/3，确定 0x44 抓取/放置时读取哪个环的坐标 |
| 0x44 | Crane_Execute | 塔吊抓取/放置：action=1 抓取（锁 0x42 选中环的坐标），action=0 放置 |
| 0x61 | Rotate | 车体旋转 (度) |
| 0x32 | Pos_Cali | 位置校准 |
| 0x51 | Clear_Gyro | 清除陀螺仪误差 |
| 0x41 | Servo | 舵机控制（协议已定义，桥接节点当前未启用，预留） |
| 0x71 | LED | LED 控制 |
| 0x81 | QrCode | 二维码任务码（变长帧 0x3A，见二维码帧章节） |

### 数据流（持续发送，30Hz，用于塔吊闭环微调）

| 功能码 | 名称 | 说明 |
|--------|------|------|
| 0x31 | Circle_Centre | 圆环偏移(mm) + 环号：两个圆环测试脚本附加float32偏航角（13字节帧）；ROS仍附加stable（原10字节帧）。含目标环缺失回退2号环 |
| 0x33 | RawData | 码垛为XY(mm) + 圆盘目标索引(uint16) + 车体yaw(float32)，14字节帧；其他脚本/ROS仍为XYZ的10字节帧 |

数据流持续发送，一次性指令在状态机切换时发送。默认帧长10字节；两个圆环测试脚本的 `0x31` 为13字节，码垛脚本的 `0x33` 为14字节，均带XOR校验：
- **功能码**：状态机切换时发一次（实际连发多次防丢包）

### 各指令载荷详解（默认10字节；圆环0x31为13字节，码垛0x33为14字节）

#### 0x21 CarMove_Abs — 导航到区域

```
[0x39][0x21][ zone_id | 0x00 × 5 ][XOR][0xFF]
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
[0x39][0x22][ x_lo x_hi | y_lo y_hi | time | 0x00 ][XOR][0xFF]
← int16 LE →  ← int16 LE →   uint8
```

| 字段 | 类型 | 说明 |
|------|------|------|
| x | int16 LE | X 方向相对位移 (mm) |
| y | int16 LE | Y 方向相对位移 (mm) |
| time | uint8 | 运动时间 (0.1秒/单位, 最大255=25.5秒) |

#### 0x31 Circle_Centre — 圆环偏移、环号与浮点偏航角（测试脚本，13字节）

适用于 `test/test_ring_place.py`、`test/test_ring_place_grab.py` 及其无头入口，发送实现为 [test/ring_serial_protocol.py](test/ring_serial_protocol.py)。

```text
[0x39][0x31][ ox_lo ox_hi | oy_lo oy_hi | ring_id | yaw_0 yaw_1 yaw_2 yaw_3 ][XOR][0xFF]
             int16 LE     int16 LE      uint8        float32 LE
```

| 字节位置（从0开始） | 字段 | 类型 | 说明 |
|------|------|------|------|
| 0 | head | uint8 | 固定0x39 |
| 1 | function | uint8 | 固定0x31 |
| 2–3 | offset_x | int16 LE | 目标环心相对死区中心的X偏移，单位mm |
| 4–5 | offset_y | int16 LE | 目标环心相对死区中心的Y偏移，单位mm |
| 6 | ring_id | uint8 | 当前目标环号1/2/3 |
| 7–10 | yaw_angle | IEEE 754 float32 LE | 经EmaFilterAngle滤波的偏航角，单位度，正=右偏；不取反、不转整数 |
| 11 | XOR | uint8 | 字节1至10逐字节异或，不含帧头、校验和帧尾 |
| 12 | tail | uint8 | 固定0xFF |

- Python载荷编码为 `struct.pack('<hhBf', offset_x, offset_y, ring_id, yaw_angle)`，载荷9字节，整帧13字节。坐标仍为整数mm，角度保留小数。
- yaw复用现有 `agv_vision/detection_filter.py` 的 `EmaFilterAngle(alpha=0.4)`，支持正负180度环绕。首个有效角度直接输出，后续按角度差做EMA平滑；角度仍使用float32发送。
- 不再携带 `stable`；不足两个环、角度缺失或非有限值时发送 `0.0` 并重置yaw滤波历史，恢复检测后从新角度开始。切换目标环或重新开始流程时也重置滤波器。
- 之前新增的 `0x61` 发送已注释，偏航角随 `0x31` 数据流发送。`0x33`、`0x42`、`0x44` 等指令仍为10字节。
- 下位机需同步按13字节接收此版本的 `0x31`，将字节7–10解码为小端float32；浮点字段可能包含0xFF，不能遇到首个0xFF就截帧。
- 原ROS桥接和其他未迁移脚本仍发送下面的10字节版本，同一连接应使用一致的协议版本。

##### 原ROS版本：0x31含stable，10字节

以下格式仅对应 `agv_vision/serial_protocol.py` 和原ROS流程，不适用于上述两个圆环测试脚本。

```
[0x39][0x31][ ox_lo ox_hi | oy_lo oy_hi | ring_id | stable ][XOR][0xFF]
← int16 LE →  ← int16 LE →   uint8     uint8
```

| 字段 | 类型 | 说明 |
|------|------|------|
| offset_x | int16 LE | X 偏移 (mm) |
| offset_y | int16 LE | Y 偏移 (mm) |
| ring_id | uint8 | 目标环号 0/1/2/3（0=底盘对准模式，1/2/3=记录对应环坐标） |
| stable | uint8 | 稳定标志：1=当前可见环组位置稳定 N 帧；0=未稳定（**不要求 3 环**，仍发送） |

发送说明：
- **ring_id=0**：下位机以 `ring_off` 驱动底盘闭环对准，连续 3 次 stable 回 MOVE_DONE（goto 居中阶段）。
- **ring_id=1/2/3**：下位机把偏移存入 `ring_scan_cam[id-1]`，stable 决定 `ring_scan_mask` 对应位。
- 上位机数据流开启时发送环槽数据，**槽位 = 物理环号**（由 ring_detect_node 固定ID跟踪），缺失环（被物块遮挡）槽位填 NaN，例：1 号遮挡 → `[NAN,2,3]`。
- **目标环缺失回退**：目标环槽位为 NaN 时改用 2 号环坐标；2 号环也缺失则跳过本次发送（见 `_get_target_ring_xy`）。
- 同一数据周期内各帧携带同一个 stable 值（环组整体稳定判定，见 ring_detect_node）。

#### 0x32 位置校准

```
[0x39][0x32][ enable | direction | 0x00 | 0x00 | 0x00 | 0x00 ][XOR][0xFF]
```

| 字段 | 值 | 说明 |
|------|-----|------|
| enable | 0x01/0x00 | 启动/停止校准 |
| direction | 0~3 | 校准方向 |



#### 0x42 Select_Ring — 目标环位选择 或者取回对应圆环上的物料

```
[0x39][0x42][ position | 0x00 × 5 ][XOR][0xFF]
```

| 字段 | 类型 | 说明 |
|------|------|------|
| position | uint8 | 圆环编号 1/2/3 |

#### 0x44 Crane_Execute — 塔吊抓取/放置(抓取暂时被0x42取代)

```
[0x39][0x44][ action | slot | 0x00 × 4 ][XOR][0xFF]
```

| 字段 | 类型 | 说明 |
|------|------|------|
| action | uint8 | 0=放置（张开夹爪放下物料）；1=抓取（闭合夹爪提起物料后转物料盘） |
| slot | uint8 | 车上物料盘槽号1/2/3；0保留原调用行为。当前码垛脚本已删除0x44发送，目标槽号通过0x33的target_index传递 |

#### 0x33 RawData — 码垛XY、圆盘目标索引与车体yaw（14字节）

适用于 `test/test_stack_place.py`，发送实现为 [test/stack_serial_protocol.py](test/stack_serial_protocol.py)。码垛脚本只发送0x33，圆盘转位和放置由下位机处理。

```text
[0x39][0x33][ x_lo x_hi | y_lo y_hi | index_lo index_hi | yaw_0 yaw_1 yaw_2 yaw_3 ][XOR][0xFF]
             int16 LE    int16 LE        uint16 LE            float32 LE
```

| 字节位置（从0开始） | 字段 | 类型 | 说明 |
|------|------|------|------|
| 0–1 | head/function | uint8各1字节 | 固定0x39、0x33 |
| 2–3 | x | int16 LE | 物块相对相机光轴的X坐标，mm |
| 4–5 | y | int16 LE | 物块相对相机光轴的Y坐标，mm |
| 6–7 | target_index | uint16 LE | 当前待放颜色对应的车上圆盘目标槽号1/2/3；替代原Z深度字段 |
| 8–11 | yaw_angle | IEEE 754 float32 LE | 全图圆环检测的车体偏航角，经EmaFilterAngle(alpha=0.4)滤波；单位度，正=右偏，不取反、不转整数 |
| 12 | XOR | uint8 | 字节1至11逐字节异或 |
| 13 | tail | uint8 | 固定0xFF |

- Python载荷编码为 `struct.pack('<hhHf', x, y, target_index, yaw_angle)`，10字节载荷、14字节整帧。下位机需将字节6–7解码为uint16目标索引，不能再按Z深度使用。
- `target_index`沿用原0x44的slot含义，是当前待放颜色在 `--slot-colors` 中的槽号，从1开始。例如第一轮放置顺序红→蓝→绿，车上槽位1/2/3为绿、红、蓝，则发送索引2→3→1。最后一次仍发送当前目标槽号。
- Z深度仅用于上位机的有效性检查、坐标换算和死区投影，不再通过0x33发送。XY发送相机坐标，不减去 `--dz-center`。
- yaw计算和滤波沿用圆环脚本；不足两个环、角度缺失或非有限值时发送0并清除滤波历史。切换下一码垛颜色时也重置滤波器。
- YOLO物块ROI用于物块检测；车体yaw通过完整相机帧中的圆环检测计算。
- 码垛已删除0x44发送，不发送0x42或独立0x61；`--place-repeat` 和 `--select-repeat` 参数也已移除。
- ROS2日志 `/stack_place/serial_log`（`std_msgs/String`）包含XY、`target_index`、`yaw_angle`、当前颜色、死区连续帧数、发送失败和接收反馈。ROS环境下自动启用，也可用 `--ros` 强制启用、`--no-ros` 禁用、`--ros-topic` 修改话题；预演日志标注DRY。

码垛流程：检测第一轮对应颜色的下层物块，每帧发送带当前目标槽号的0x33；物块中心连续 `--dz-frames` 帧进入死区后停止坐标流，等待一次0x43完成反馈。收到后切换下一颜色和目标槽号，第三次完成后结束。下位机根据0x33自行处理圆盘转位与放置，不再等待上位机0x44。最后一帧0x33发送期间返回的0x43会保留；断线或等待超时则停止。

```bash
ros2 topic echo /stack_place/serial_log
python3 -m unittest discover -s test -p test_stack_place_logic.py -v
```

示例：XY=(12,-50) mm，圆盘目标索引=2，yaw=-3.625°，完整14字节帧：

```text
39 33 0C 00 CE FF 02 00 00 00 68 C0 A4 FF
```

##### 其他脚本/原ROS版本：0x33仅含XYZ，10字节

下面的10字节格式仍用于其他未迁移脚本和原ROS桥接，不适用于码垛脚本。

```
[0x39][0x33][ x_lo x_hi | y_lo y_hi | z_lo z_hi ][XOR][0xFF]
← int16 LE →  ← int16 LE →  ← int16 LE →
```

| 字段 | 类型 | 说明 |
|------|------|------|
| x | int16 LE | X 坐标 (mm) |
| y | int16 LE | Y 坐标 (mm) |
| z | int16 LE | Z 坐标 / 深度 (mm) |

#### 0x51 清除陀螺仪误差

```
[0x39][0x51][ state | 0x00 × 5 ][XOR][0xFF]
```

#### 0x61 车体旋转

```
[0x39][0x61][ angle_lo angle_hi | speed | 0x00 | 0x00 | 0x00 ][XOR][0xFF]
← int16 LE →      uint8
```

| 字段 | 类型 | 说明 |
|------|------|------|
| angle | int16 LE | 旋转角度 (度) |
| speed | uint8 | 旋转速度 (0~255) |

#### 0x71 LED 控制

```
[0x39][0x71][ on_off | 0x00 × 5 ][XOR][0xFF]
```

### 二维码帧（上位机 → STM32，变长格式，独立包头 + XOR 校验）

二维码字符串长度超过普通指令帧的 6 字节载荷限制，因此使用独立的帧格式：

```
[0x3A] [0x81] [数据长度] [数据区 (N字节)]  [XOR校验] [0xFF]
 帧头    功能码   N(1B)      变长数据        异或和    帧尾
```

- 帧头 `0x3A`：区别于普通指令帧的 `0x39`
- 功能码 `0x81`：二维码专用
- 数据长度：1 字节，表示数据区的字节数（最大 60）
- 数据区：二维码字符串的 ASCII 编码
- XOR 校验 = 功能码 ⊕ 数据长度 ⊕ 数据[0] ⊕ ... ⊕ 数据[N-1]

#### STM32 接收逻辑

1. UART 接收中断检测到 `0x3A` → 进入二维码帧接收模式
2. 读功能码 `0x81` → 确认是二维码帧
3. 读数据长度 N → 继续收 N 字节数据 + 1 字节 XOR + 1 字节帧尾
4. 验证帧尾 `0xFF` 和 XOR 校验
5. 校验通过 → 提取数据区内容显示到屏幕；失败 → 丢弃整帧

#### 圆环测试脚本的放置与抓回流程

- `test_ring_place.py`：按1→2→3放置，每帧发送带浮点偏航角的13字节 `0x31`；目标环心连续 `--dz-frames` 帧进入死区后发送 `0x44(action=0)`，等待 `0x43` 完成反馈。当前每次放置触发连发10次 `0x44`。
- `test_ring_place_grab.py`：放置阶段同样发送13字节 `0x31`，到位后发送一次 `0x44(action=0)`；全部放置完成后，按3→2→1抓回。抓回阶段用YOLO检测目标物体并发送10字节 `0x33`，不发 `0x31`；物体中心连续进入死区后发送 `0x42` 触发抓取，等待 `0x43`。
- 两个脚本均已注释单独的 `0x61` 发送；死区连续帧判定仍在上位机执行，不依赖原 `stable` 字段。
- 离线验证：在项目根目录运行 `python3 -m unittest discover -s test -p test_ring_yaw_protocol.py -v`。

#### 原ROS流程的抓取逻辑（仍使用10字节stable版本）

1. **环槽数据流发送**：数据流开启时，`ring_offset_callback` 发送 `CIRCLE_CENTRE ox oy ring_id stable`（0x31），每帧载荷共 **6 字节**：

   ```
   [0x39][0x31][ ox_lo ox_hi | oy_lo oy_hi | ring_id | stable ][XOR][0xFF]
   ← int16 LE →   ← int16 LE →   uint8     uint8
   ```

   - **槽位 = 物理环号**（固定ID跟踪）：1 号环被遮挡 → 槽位 `[NAN,2,3]`；3 号遮挡 → `[1,2,NAN]`
   - **目标环缺失回退 2 号环**：目标环槽位 NaN 时改发 2 号环坐标；2 号环也缺失则跳过本次发送
   - `ring_id` 为 1/2/3，对应下位机 `ring_scan_cam[0..2]` 三个坐标槽位；`stable` 为环组整体稳定标志（不要求 3 环）
   - 数据流持续发送，**收到 car_reach 后才关闭数据流并发 CRANE_EXECUTE**

2. **选环指令**：执行动作前上位机先发 `SELECT_RING {ring_pos}`（0x42），告知下位机本次要抓取/放置的环号（1/2/3）。环号顺序由任务码 `positions[]` 决定，因此支持任意抓取顺序（不限定按 1→2→3）。

3. **执行抓取**：下位机收到 `CRANE_EXECUTE 1`（0x44）后，根据最近一次 0x42 保存的 `ring_select`，从 `ring_scan_cam`/`ring_tar` 中选取对应环的坐标，执行抓取状态机；动作完成后回传 0x43（crane_done），并更新指令码状态（解锁当前命令并记录完成）。



#### 示例

```
发送 "452+321+254+312" (15字节):
3A 81 0F 34 35 32 2B 33 32 31 2B 32 35 34 2B 33 31 32 [XOR] FF
│  │  │  └───────────── 10 Bytes ────────────┘
│  │  └── 数据长度=15
│  └── 二维码功能码
└── 二维码帧头

XOR = 0x81 ⊕ 0x0F ⊕ 0x34 ⊕ 0x35 ⊕ ... ⊕ 0x32
```

### 原ROS流程的指令码发送规则

同一时刻只发一种指令码，不混发：

- **物块抓取**（转盘）：发 RAWDATA（3D 坐标 mm），数据流持续发送，**收到 car_reach 后才放行抓取**
- **物块取回/码垛**（粗加工区取回、暂存区码垛，颜色检测定位物块）：发 RAWDATA 数据流（3D 坐标 mm，滤波平滑后 30Hz 持续发送），**收到 car_reach 后放行**抓取/放置，供 0x44 锁定 obj_lock
- **圆环微调**（粗加工区/暂存区放置，圆环检测）：发 CIRCLE_CENTRE（2D 偏移 mm + 环号 + 稳定标志），数据流持续发送，**收到 car_reach 后放行**放置
- **二维码显示**（扫码成功后）：发 QRCODE（0x3A 变长帧）
- serial_bridge 纯转发，不自动发送任何指令

> **微调放行条件统一为 car_reach**：所有物块/圆环微调状态在收到下位机移动到位反馈（`/serial_bridge/car_reached`）前一直 `return`，数据流保持发送供下位机闭环微调；收到后关闭数据流、发 CRANE_EXECUTE。原 `rawdata_stream_window` 时间窗和 `_ring_stable` 三环稳定门控已弃用，防死锁由 20s 超时兜底（`FINE_TUNE_DEADLOCK_TIMEOUT`）。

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
发送: 39 21 02 00 00 00 00 00 [XOR] FF
│  │  └─zone_id=2
│  └─CarMove_Abs
└─帧头                      XOR校验 └─帧尾

载荷字节: 02 00 00 00 00 00
XOR = 0x21 ⊕ 0x02 ⊕ 0x00 ⊕ 0x00 ⊕ 0x00 ⊕ 0x00 ⊕ 0x00 = 0x23

实际发送: 39 21 02 00 00 00 00 00 23 FF

STM32 完成后回传: 39 FF FF 39
```

圆环测试脚本发送“死区偏移(15, -9) mm，目标环2，偏航角-3.625°”：

```text
offset_x = 15       -> 0F 00
offset_y = -9       -> F7 FF
ring_id = 2        -> 02
yaw_angle = -3.625 -> 00 00 68 C0 (float32 LE)

载荷: 0F 00 F7 FF 02 00 00 68 C0
XOR = 0x31 ⊕ 0x0F ⊕ 0x00 ⊕ 0xF7 ⊕ 0xFF ⊕ 0x02 ⊕ 0x00 ⊕ 0x00 ⊕ 0x68 ⊕ 0xC0 = 0x9C
完整13字节帧: 39 31 0F 00 F7 FF 02 00 00 68 C0 9C FF
```

原ROS版本发送“视觉偏移(153, -87) mm，目标环2，stable=1”（原10字节帧）：

```
实际发送值: offset_x = 153, offset_y = -87, ring_id = 2, stable = 1
153 的 int16 LE: 99 00
-87 的 int16 LE: A9 FF (补码)

载荷: 99 00 A9 FF 02 01
XOR = 0x31 ⊕ 0x99 ⊕ 0x00 ⊕ 0xA9 ⊕ 0xFF ⊕ 0x02 ⊕ 0x01 = 0x78

发送: 39 31 99 00 A9 FF 02 01 78 FF
```

上位机发送二维码任务码到 STM32 屏幕显示：

```
数据: "452+321+254+312" (15字节)
发送: 3A 81 0F 34 35 32 2B 33 32 31 2B 32 35 34 2B 33 31 32 [XOR] FF
│  │  │  └───────────── 15字节数据 ────────────┘
│  │  └── 数据长度=0x0F
│  └── 功能码 0x81
└── 二维码帧头 0x3A

XOR = 0x81 ⊕ 0x0F ⊕ 0x34 ⊕ 0x35 ⊕ 0x32 ⊕ ... ⊕ 0x32
STM32 收到 0x3A → 进入二维码帧接收 → 解析出 "452+321+254+312" → 屏幕显示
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

## 原ROS圆环微调流程（10字节stable版本）

车到达区域后停着不动，不做环间移动。微调步骤：

1. 发送 SELECT_RING {ring_pos} 告诉 STM32 操作第几个环位（1/2/3）
2. 开启 ring_detect_node 检测同心圆环（并重置固定ID跟踪器）
3. 检测到偏移后，数据流开启：发送 `CIRCLE_CENTRE ox oy ring_id stable`
   - **槽位 = 物理环号**（1/2/3，固定ID跟踪保证），缺失环（被物块遮挡）槽位填 NaN，例：1 号遮挡 → `[NAN,2,3]`
   - stable = 环组整体稳定标志（**不要求 3 环**，1=位置稳定 N 帧，0=未稳定，均发送）
   - **目标环缺失回退 2 号环**：目标环槽位 NaN 时用 2 号环坐标发送；2 号环也缺失则跳过本次发送
4. 视野中可见物理环数自动选择偏移基准：1环用该环质心，2环用目标环（缺失回退 2 号环），3环用目标环
5. 两环可见时自动计算两环连线角度作为 yaw，用于 ROTATE 修正
6. 偏航角超 5 度 → 发送 ROTATE 修正角度
7. **收到 car_reach 后才放行放置**——数据流持续发送供下位机闭环微调，直到 `/serial_bridge/car_reached` 到达，状态机才关闭数据流、发 CRANE_EXECUTE（20s 超时防死锁）
8. 关闭 ring_detect_node，进入放置/取回动作
9. 放置/取回动作完成后等待 crane_done 信号确认，再切换到下一个

未检测到时 ring_detect_node 发布 NaN，task_manager 收到 NaN 重置状态不发指令。

## 物块抓取流程

从转盘抓取物料（阶段2/6），车上转盘自动旋转（1→2→3），无需串口指令。

1. 等待转盘停稳（turntable_monitor 帧差法检测运动像素，连续N帧低于阈值）
2. material_detector 在画面中查找目标颜色物块（HSV 阈值分割 + 轮廓检测）
3. coord_converter 将像素坐标转为 mm 坐标（利用物料已知直径 50mm 估算深度）
4. detection_filter 平滑 mm 坐标（指数加权移动平均，防抖）
5. 每 30Hz 发送 RAWDATA (x, y, z) mm 给 STM32，数据流持续发送
6. **收到 car_reach 后才放行抓取**（物料已在 WAIT_TT 阶段视觉居中）；20s 超时防死锁
7. 发送 CRANE_EXECUTE 闭合夹爪 → 等待 crane_done 确认抓取完毕
8. 切换下一个物料，循环直到 3 个抓完

颜色判定：任务码指定每批 3 个颜色编号，只检测目标颜色的物块。

物块槽位跟踪：`detect_slots()` 给每个物块分配固定槽位号 1/2/3，抓走 1 号后剩余物块仍报 2/3 号（不重排），缺失槽位随 `/material_detect/slots` 发布为 NaN。

## 二维码解析格式

任务码格式：`"452+321+254+312"`（4组3位数，用 `+` 连接）

| 组 | 含义 |
|----|------|
| batch1_colors(452) | 批次1的3个物料颜色编号 |
| batch1_positions(321) | 批次1的3个放置位置(环号) |
| batch2_colors(254) | 批次2的3个物料颜色编号 |
| batch2_positions(312) | 批次2的3个放置位置(环号) |

## 测试工具

| 脚本 | 用途 | 运行 |
|------|------|------|
| test/material_serial.py | 物块实时识别 + 三维坐标串口发送（复用 MaterialDetector/CoordConverter/STM32Protocol，后台线程读帧防卡死） | `python test/material_serial.py --camera 1 --port COM3` |
| test/hsv_tuner.py | HSV 实时调参（8 滑动条，单/双区间，内置 6 色预置，可保存 JSON 并打印配置） | `python test/hsv_tuner.py --camera 1` |
| test/ring_slot_test.py | 三环槽位跟踪测试，复现实机逻辑（RingDetector + MaterialSlotTracker + 目标环回退决策），实时显示 `[1,2,3]`/`[NAN,2,3]`/`[1,2,NAN]` | `python test/ring_slot_test.py --camera 1 --target 2` |
| test/ring_test.py | 圆环固定ID跟踪原理测试 | `python test/ring_test.py` |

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
| fine_tune_timeout_sec | 30.0 | 微调超时 (秒)（已弃用，见 FINE_TUNE_DEADLOCK_TIMEOUT） |
| angle_threshold_deg | 2.0 | 角度修正阈值 (度) |
| grab_delay_sec | 0.5 | 抓取动作延时 (秒) |
| place_delay_sec | 0.8 | 放置后稳定等待 (秒) |
| rawdata_stream_window_sec | 2.0 | RAWDATA 数据流窗口 (秒)（已弃用，放行改由 car_reached 控制） |
| nav_timeout_sec | 30.0 | 导航超时 (秒) |
| nav_material_area | [0,0,50] | 原料区(转盘)导航坐标 |

槽位跟踪与防死锁参数：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| slot_match_dist | 90.0 | 固定ID跟踪匹配距离 (px) |
| slot_lost_frames | 8 | 确认丢失所需连续帧数 |
| slot_ghost_frames | 30 | 幽灵记忆保留帧数 |
| FINE_TUNE_DEADLOCK_TIMEOUT | 20.0 | 微调等待 car_reached 防死锁超时 (秒，代码内常量) |

## 颜色编号

| 编号 | 颜色 |
|------|------|
| 1 | 红 |
| 2 | 黄 |
| 3 | 蓝 |
| 4 | 绿 |
| 5 | 黑 |
| 6 | 浅蓝 |
