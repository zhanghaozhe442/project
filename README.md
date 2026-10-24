# AGV 智能搬运视觉系统

10.19更新：所有串口指令不再发送深度Z。0x33统一为XY、转盘索引、float32 yaw；未配置索引填0，整帧保持14字节。

10.18更新：公共 `serial_protocol.py` 中 `CIRCLE_CENTRE(0x31)`、`RAWDATA(0x33)` 全部统一为14字节；两者末尾均为float32 LE偏航角，0x31环号扩为uint16 LE，不再发送stable。圆环脚本、码垛和ROS桥接共用同一帧编码。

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
| serial_protocol.py | STM32公共串口协议：0x31/0x33为14字节，其他普通指令10字节，二维码使用独立变长帧；均含XOR校验，115200波特率 |
| test/ring_serial_protocol.py | 保留圆环脚本原类名，统一继承公共14字节0x31/0x33编码 |
| test/stack_serial_protocol.py | 码垛/独立抓回共用14字节0x33：XY + 圆盘目标索引(uint16 LE) + 车体yaw(float32 LE) |
| test/test_grab.py | 独立抓回：--colors指定颜色顺序，--target-indices逐项指定转盘索引；只发0x33，收到0x43切换目标，支持ROS日志和串口重连 |
| material_detector.py | 物料颜色识别（HSV 阈值 + 轮廓检测，6 色）+ 固定ID槽位跟踪（MaterialSlotTracker/detect_slots） |
| ring_detector.py | 同心圆环检测（HoughCircles + 同心圆过滤 + 颜色识别） |
| qr_detector.py | 二维码扫码（OpenCV 快速 + 透视变换深度管线） |
| coord_converter.py | 像素→mm 转换（针孔模型 + 去畸变） |
| detection_filter.py | 检测值平滑滤波（指数加权移动平均） |
| turntable_monitor.py | 转盘停止检测（帧差法 + 运动像素占比） |
| pid_controller.py | PID 控制器（上位机备用，实际 PID 由 STM32 处理） |

## STM32 串口协议

### 普通指令帧（默认10字节；0x31/0x33统一14字节，带XOR校验）

```
字节位置:  [0]     [1]        [2]-[7]         [8]       [9]
内容:      帧头    功能码      载荷 (6 字节)    XOR校验    帧尾
固定值:    0x39    见下表      小端序          异或和     0xFF
```

XOR 校验 = 功能码 ⊕ 载荷[0] ⊕ 载荷[1] ⊕ ... ⊕ 载荷[5]

所有入口的 `0x31/0x33` 均使用10字节载荷、14字节整帧，不再发送旧10/13字节视觉帧。字节0为0x39，字节1为功能码，字节2–11为载荷，字节12为XOR，字节13为0xFF；XOR覆盖字节1–11。帧内不增加长度字段，下位机按功能码确定长度。其他普通指令仍为10字节。

### 0x31 / 0x33 指令格式速查（均为14字节，不发送Z）

`0x31`：圆环坐标偏移、环号和偏航角。

```text
[39][31][ox_lo ox_hi][oy_lo oy_hi][ring_lo ring_hi][yaw_0 yaw_1 yaw_2 yaw_3][XOR][FF]
```

`0x33`：物块坐标、转盘索引和偏航角。

```text
[39][33][x_lo x_hi][y_lo y_hi][index_lo index_hi][yaw_0 yaw_1 yaw_2 yaw_3][XOR][FF]
```

| 字节位置（从0开始） | 0x31 | 0x33 | 类型 |
|------|------|------|------|
| 0 | 帧头0x39 | 帧头0x39 | uint8 |
| 1 | 功能码0x31 | 功能码0x33 | uint8 |
| 2–3 | X偏移，mm | X坐标，mm | int16 LE |
| 4–5 | Y偏移，mm | Y坐标，mm | int16 LE |
| 6–7 | 环号ring_id，0表示未指定 | 转盘索引target_index，1/2/3，未配置填0 | uint16 LE |
| 8–11 | yaw，度，默认0.0 | yaw，度，默认0.0 | IEEE 754 float32 LE |
| 12 | XOR校验 | XOR校验 | uint8 |
| 13 | 帧尾0xFF | 帧尾0xFF | uint8 |

所有多字节字段均为小端序，低字节在前；yaw保留小数，正值表示右偏。两帧均为“帧头1 + 功能码1 + 载荷10 + XOR1 + 帧尾1”，不包含长度字段。

**XOR = 字节1 ⊕ 字节2 ⊕ … ⊕ 字节11**，不包含帧头、校验字节本身或帧尾。两条指令都没有Z字段；0x33的字节6–7统一解码为转盘索引，不可再作为深度。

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
| 0x31 | Circle_Centre | XY偏移(int16 LE各2B) + 环号(uint16 LE) + yaw(float32 LE)，所有入口统一14字节 |
| 0x33 | RawData | XY(int16 LE各2B) + 转盘索引(uint16 LE，未配置为0) + yaw(float32 LE)；所有入口14字节，统一不发送Z |

数据流持续发送，一次性指令在状态机切换时发送。0x31/0x33统一14字节，其余普通指令默认10字节，均带XOR校验：
- **功能码**：状态机切换时发一次（实际连发多次防丢包）

### 各指令载荷详解（0x31/0x33统一14字节，其余普通指令10字节）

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

#### 0x31 Circle_Centre — 圆环偏移、环号与偏航角（统一14字节）

```text
[0x39][0x31][ ox_lo ox_hi | oy_lo oy_hi | ring_lo ring_hi | yaw_0 yaw_1 yaw_2 yaw_3 ][XOR][0xFF]
             int16 LE     int16 LE         uint16 LE             float32 LE
```

| 字节位置（从0开始） | 字段 | 类型 | 说明 |
|------|------|------|------|
| 0 | head | uint8 | 固定0x39 |
| 1 | function | uint8 | 固定0x31 |
| 2–3 | offset_x | int16 LE | X偏移，mm |
| 4–5 | offset_y | int16 LE | Y偏移，mm |
| 6–7 | ring_id | uint16 LE | 目标环号0/1/2/3，0为未指定 |
| 8–11 | yaw_angle | IEEE 754 float32 LE | 偏航角，单位度，正=右偏，保留小数 |
| 12 | XOR | uint8 | 字节1至11逐字节异或 |
| 13 | tail | uint8 | 固定0xFF |

- 公共调用：`circle_centre_send(offset_x, offset_y, ring_id=0, yaw_angle=0.0)`，载荷为 `struct.pack('<hhHf', offset_x, offset_y, ring_id, yaw_angle)`。
- 环号从1字节扩为2字节，yaw从字节8开始；旧stable字段已移除，不再传输稳定标志。下位机需同步更新接收长度与字段偏移。
- 圆环测试脚本发送目标环心相对对准基准的偏移，使用现有 `EmaFilterAngle(alpha=0.4)` 平滑yaw；不足两个环或角度无效时yaw填0并清除滤波历史。切换目标环或重启时也重置。
- 环号对应固定物理环槽；目标环缺失时退回2号环坐标，2号环也缺失则跳过该帧。
- ROS命令使用 `CIRCLE_CENTRE ox oy ring_id yaw`，yaw按浮点数解析；稳定状态仍可供上位机状态机使用，但不再占用串口字段。
- 浮点字段可能包含0xFF，下位机按固定14字节长度及XOR判定完整帧。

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

#### 0x33 RawData — XY、转盘目标索引与车体yaw（所有入口14字节）

公共 `serial_protocol.py` 及所有脚本、ROS桥接均使用此格式，不发送深度Z。转盘索引为1/2/3，未配置时为0。码垛脚本 `test/test_stack_place.py` 与独立抓回 `test/test_grab.py` 复用 [test/stack_serial_protocol.py](test/stack_serial_protocol.py)，在专用封装中要求明确指定1/2/3；具体机械动作由下位机处理。

```text
[0x39][0x33][ x_lo x_hi | y_lo y_hi | index_lo index_hi | yaw_0 yaw_1 yaw_2 yaw_3 ][XOR][0xFF]
             int16 LE    int16 LE        uint16 LE            float32 LE
```

| 字节位置（从0开始） | 字段 | 类型 | 说明 |
|------|------|------|------|
| 0 | head | uint8 | 固定0x39 |
| 1 | function | uint8 | 固定0x33 |
| 2–3 | x | int16 LE | 物块相对相机光轴的X坐标，mm |
| 4–5 | y | int16 LE | 物块相对相机光轴的Y坐标，mm |
| 6–7 | target_index | uint16 LE | 转盘目标索引1/2/3，未配置填0；所有入口均替代原Z深度字段 |
| 8–11 | yaw_angle | IEEE 754 float32 LE | 车体偏航角，单位度，正=右偏；未提供时填0.0，使用圆环yaw的脚本发送EmaFilterAngle(alpha=0.4)滤波值，保留小数 |
| 12 | XOR | uint8 | 字节1至11逐字节异或 |
| 13 | tail | uint8 | 固定0xFF |

- Python载荷编码为 `struct.pack('<hhHf', x, y, target_index, yaw_angle)`，10字节载荷、14字节整帧。下位机需将字节6–7解码为uint16目标索引，不能再按Z深度使用。
- `target_index`沿用原0x44的slot含义，是当前待放颜色在 `--slot-colors` 中的槽号，从1开始。例如第一轮放置顺序红→蓝→绿，车上槽位1/2/3为绿、红、蓝，则发送索引2→3→1。最后一次仍发送当前目标槽号。
- Z深度仅用于上位机的有效性检查和坐标换算，不再通过0x33发送。XY发送当前相机坐标。码垛已删除死区判定、投影和显示，以及 `--dz-center`、`--dz-size`、`--dz-frames` 参数；XY直接发送最新值，旧 `--smooth-alpha` 参数也已移除，yaw继续使用现有角度滤波器。
- yaw计算和滤波沿用圆环脚本；不足两个环、角度缺失或非有限值时发送0并清除滤波历史。切换下一码垛颜色时也重置滤波器。
- YOLO物块ROI用于物块检测；车体yaw通过完整相机帧中的圆环检测计算。
- 码垛已删除0x44发送，不发送0x42或独立0x61；`--place-repeat` 和 `--select-repeat` 参数也已移除。
- ROS2日志 `/stack_place/serial_log`（`std_msgs/String`）包含XY、`target_index`、`yaw_angle`、当前颜色、发送失败和接收反馈。ROS环境下自动启用，也可用 `--ros` 强制启用、`--no-ros` 禁用、`--ros-topic` 修改话题；预演日志标注DRY。

码垛流程：检测第一轮对应颜色的下层物块，每帧发送带当前目标槽号的0x33；首次有效0x33发送后立即开始等待一次0x43完成反馈（`43 FF FF 43`），同时继续每帧检测并发送当前目标的最新0x33。无需进入任何死区；收到完成反馈后切换下一颜色和目标槽号，第三次完成后结束。收到反馈时立即在终端打印完整帧。下位机根据0x33自行处理圆盘转位与放置，不再等待上位机0x44。持续发送0x33期间返回的0x43会保留，下一帧先处理完成反馈，不把上一目标坐标发给新目标。首次串口未连接、运行中断线或写入失败时进入WAIT_SERIAL，每2秒重试用户指定的同一端口，相机和界面继续运行；重连后保留当前颜色/目标槽号。断线时清除旧坐标和yaw滤波历史；重连后在原阶段重新检测并恢复最新0x33数据流。若已等待0x43，保持原目标和等待计时，不自动推进槽位，已收到的0x43保留。断线等待时间不计入 --timeout；持续发送不会重置等待计时，连接正常时等待反馈超时仍停止。目标检测缺失、不唯一或坐标无效时跳过该帧，不发送旧坐标；有效检测恢复后继续发送。

ROS2串口日志也会记录 `SERIAL_DISCONNECTED`、`SERIAL_RECONNECT_FAILED` 和 `SERIAL_RECONNECTED` 状态。

```bash
ros2 topic echo /stack_place/serial_log
python3 -m unittest discover -s test -p test_stack_place_logic.py -v
```

示例：XY=(12,-50) mm，圆盘目标索引=2，yaw=-3.625°，完整14字节帧：

```text
39 33 0C 00 CE FF 02 00 00 00 68 C0 A4 FF
```

##### 公共RAWDATA接口：XY + 转盘索引 + yaw，统一不发送Z

所有物料脚本、圆环抓回、转盘脚本和ROS桥接都发送14字节，第三字段统一为转盘索引，不再发送Z。码垛、独立抓回保留已配置的目标索引；转盘脚本已有颜色到转盘位置映射时使用映射值；`test_ring_place_grab.py` 抓取阶段按目标颜色发送车上转盘目标槽位（引导转盘旋转）；`material_serial.py` 等未配置的入口填0。0x31仍发送XY偏移、环号和yaw，其他普通控制指令原本就不携带Z。深度估算仍在上位机用于XY换算、有效性检查和本地显示。

```text
[0x39][0x33][ x:int16 LE | y:int16 LE | target_index:uint16 LE | yaw:float32 LE ][XOR][0xFF]
```

公共调用：`rawdata_send(x_mm, y_mm, target_index=0, yaw_angle=0.0)`；载荷为 `struct.pack('<hhHf', x_mm, y_mm, target_index, yaw_angle)`。索引仅允许0/1/2/3，传入375等旧深度值会拒绝发送；省略索引时为0，省略yaw时为0.0。ROS命令为 `RAWDATA x y [target_index [yaw]]`，例如 `RAWDATA 12 -50` 或 `RAWDATA 12 -50 2 -0.125`。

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

- `test_ring_place.py`：按1→2→3放置，每帧发送带浮点偏航角的14字节 `0x31`；目标环心连续 `--dz-frames` 帧进入死区后发送 `0x44(action=0)`，等待 `0x43` 完成反馈。当前每次放置触发连发10次 `0x44`。
- `test_ring_place_grab.py`（及复用此流程的无头版本）：放置阶段恢复死区判定：目标环心连续 `--dz-frames` 帧进入 `--dz-center`（默认12、-50 mm）矩形后开始等待 `0x43`，参数 `--dz-size` 为死区像素尺寸；在此之前持续发送坐标流。放置按二维码环位顺序发送14字节 `0x31`，收到 `0x43`（`43 FF FF 43`）后切换下一目标。全部放置完成后，按物理环号1→2→3抓回：用圆环检测得到物理环心坐标并发送14字节 `0x33`，不检测颜色；`target_index`仍由二维码颜色映射得到车上转盘目标槽位以引导转盘旋转。首次0x33坐标发送成功后开始等待 `0x43`，收到后切换下一目标。0x44放置和0x42抓取的发送代码及调用均已注释，上位机只发坐标，具体动作由下位机处理。等待期间持续发送坐标流；`--timeout` 从当前目标首次有效坐标发送成功时计时，持续发送不会重置计时。
- 两个脚本均已注释单独的 `0x61` 发送，yaw继续使用现有角度滤波器，不依赖原 `stable` 字段。`test_ring_place.py` 仍保留上位机死区连续帧判定，`test_ring_place_grab.py` 已取消。
- 离线验证：在项目根目录运行 `python3 -m unittest discover -s test -p test_ring_yaw_protocol.py -v`。

#### 独立抓回：直接指定颜色与转盘索引

在 `test` 目录运行：

```bash
python3 test_grab.py --colors 2 1 4 --target-indices 1 3 2 --port /dev/ttyUSB0
```

- `--colors`：按输入顺序抓回，范围1–6（1红、2黄、3蓝、4绿、5黑、6浅蓝），不会自动倒序。
- `--target-indices`（别名 `--indices`）：与颜色逐项对应，范围1/2/3；两组数量必须一致，支持单个或多个目标。索引直接采用输入值，不再通过颜色表推算。
- 上例依次检测黄、红、绿，分别向转盘索引1、3、2抓回。只检测当前颜色，同色多框时沿用抓回逻辑选择面积最大的框；可加 `--roi X Y W H` 限定区域。
- 只发送14字节 `0x33`：`[39][33][X:int16 LE][Y:int16 LE][target_index:uint16 LE][yaw:float32 LE][XOR][FF]`。原Z的两个字节发送转盘索引，Z仅用于本地估深和有效性检查；yaw沿用圆环检测和 `EmaFilterAngle(alpha=0.4)`，角度无效时发0并清除历史。
- 无死区或连续帧数门槛，不发送0x42、0x44、0x61。有效检测时每帧发送当前目标坐标，首次成功发送后等待 `43 FF FF 43`，收到即打印并切换下一目标，最后一个完成后退出；下一目标使用重新检测的坐标。
- 首次连接失败、断线或写失败时，每2秒重连指定的同一串口，相机/界面继续运行；保留当前颜色与索引，清除旧坐标及yaw滤波历史。断线等待不计入 `--timeout`，持续发送不重置计时。检测丢失或坐标无效时跳过该帧。
- `--headless` 禁用窗口；`--dry-run` 不连接串口，可在窗口内按c/空格模拟完成；`--preview-only` 只看相机，不要求颜色/索引参数。
- ROS环境下自动启用日志，也可用 `--ros` 强制启用、`--no-ros` 禁用、`--ros-topic` 修改话题：

```bash
ros2 topic echo /grab/serial_log
python3 -m unittest test_grab_logic -v
```

#### ROS流程的抓取逻辑（0x31/0x33统一14字节）

1. **环槽数据流发送**：数据流开启时，`ring_offset_callback` 发送 `CIRCLE_CENTRE ox oy ring_id yaw`（0x31），每帧载荷共 **10 字节**：

   ```
   [0x39][0x31][ ox_lo ox_hi | oy_lo oy_hi | ring_lo ring_hi | yaw_0 yaw_1 yaw_2 yaw_3 ][XOR][0xFF]
     int16 LE       int16 LE       uint16 LE              float32 LE
   ```

   - **槽位 = 物理环号**（固定ID跟踪）：1 号环被遮挡 → 槽位 `[NAN,2,3]`；3 号遮挡 → `[1,2,NAN]`
   - **目标环缺失回退 2 号环**：目标环槽位 NaN 时改发 2 号环坐标；2 号环也缺失则跳过本次发送
   - `ring_id` 为 1/2/3，对应下位机 `ring_scan_cam[0..2]` 三个坐标槽位；`yaw` 为环组偏航角（float32，单位度）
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

- **物块抓取**（转盘）：发 RAWDATA（XY坐标mm、转盘索引、yaw，不发送Z），数据流持续发送，**收到 car_reach 后才放行抓取**
- **物块取回/码垛**（粗加工区取回、暂存区码垛，颜色检测定位物块）：发 RAWDATA 数据流（XY坐标mm、转盘索引、yaw，不发送Z，30Hz持续发送），**收到 car_reach 后放行**抓取/放置，供 0x44 锁定 obj_lock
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

圆环脚本发送“死区偏移(15,-9) mm，环号2，yaw=-3.625°”，完整14字节帧：

```text
39 31 0F 00 F7 FF 02 00 00 00 68 C0 9C FF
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

## ROS圆环微调流程（14字节XY/环号/yaw版本）

车到达区域后停着不动，不做环间移动。微调步骤：

1. 发送 SELECT_RING {ring_pos} 告诉 STM32 操作第几个环位（1/2/3）
2. 开启 ring_detect_node 检测同心圆环（并重置固定ID跟踪器）
3. 检测到偏移后，数据流开启：发送 `CIRCLE_CENTRE ox oy ring_id yaw`
   - **槽位 = 物理环号**（1/2/3，固定ID跟踪保证），缺失环（被物块遮挡）槽位填 NaN，例：1 号遮挡 → `[NAN,2,3]`
   - yaw = 环组偏航角，单位度，按float32发送，保留小数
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
5. 每30Hz发送RAWDATA的XY(mm)、转盘索引和yaw给STM32，不发送Z，数据流持续发送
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
| test/material_serial.py | 物块实时识别 + XY/转盘索引串口发送（Z仅本地使用）（复用 MaterialDetector/CoordConverter/STM32Protocol，后台线程读帧防卡死） | `python test/material_serial.py --camera 1 --port COM3` |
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
