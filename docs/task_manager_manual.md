# 手动按键推进版任务状态机 (task_manager_node_manual)

## 1. 背景与用途
单片机当前暂不接收和发送导航信息（无自主寻路、无法发送 `car_reached` 到位信号）。
本版本基于 `task_manager_node_tested.py`，将**地点与地点之间的推进改为手动确认（按键/话题）**：
- 车辆由人工推到位或手动遥控到位后，在运行终端按一下按键，即可推进状态机开始该区域的视觉识别和机械臂作业。
- 机械臂抓取、放置、取回、码垛及串口反馈保持不变。

---

## 2. 交互方式

### 手动启动本轮

任务与串口桥节点运行、任务等待 `wait_screen_start` 时，未插串口也可以点击浏览器预览“任务状态”卡片中的“手动启动”，
或本地预览窗口下方的 **START TASK**，也可在Qt预设面板中点击“手动启动本轮任务”。
串口桥保存请求，显示“启动已登记，等待串口连接”；连接成功后才放行，不会在无串口时执行作业。
它与屏幕0x45共用启动门槛；一轮只启动一次，重复点击不暂停，不清除错误锁定。请求在串口桥重启后失效。备用话题：

```bash
ros2 topic pub --once /task/manual_start std_msgs/msg/Bool '{data: true}'
```

下列按键及到位话题用于启动之后的导航确认。

### 方式一：终端直接按键（最便捷，无须切换窗口）
在运行节点的终端中，当小车到达对应区域就位后，直接按下以下任意按键：
- **`回车键 (Enter)`**
- **`空格键 (Space)`**
- **`c`** (continue)
- **`n`** (next)

> **安全保护**：在视觉识别和机械臂作业期间按键会被安全忽略，仅在地点切换的等待导航阶段（`goto_*` 状态）才会响应，防止误触。

### 方式二：ROS 2 话题触发（备用，适合脚本或远程）
在另一个终端执行：
```bash
ros2 topic pub --once /task/manual_arrive std_msgs/msg/Bool "{data: true}"
```
或发送指令字符串：
```bash
ros2 topic pub --once /task/cmd std_msgs/msg/String "{data: 'next'}"
```

### 方式三：下位机信号（兼容）
若单片机恢复了 `/serial_bridge/car_reached` 话题的发送，本节点亦会自动响应。

---

## 3. 运行方式

### 方式 1：源码直接运行（推荐调试）
```bash
cd ~/agv_vision/agv_vision
python3 task_manager_node_manual.py
```
或从项目根目录运行：
```bash
cd ~/agv_vision
python3 agv_vision/task_manager_node_manual.py
```

### 方式 2：使用 ros2 run 运行
（在项目根目录 `colcon build --packages-select agv_vision && source install/setup.bash` 后）
```bash
ros2 run agv_vision task_manager_node_manual
```

### 方式 3：一键 Launch 启动系统
同时拉起相机节点、串口桥和手动任务状态机：
```bash
ros2 launch launch/vision_manual.launch.py serial_port:=/dev/ttyUSB0
```

默认先进入 `wait_screen_start`：相机与模型可以提前准备，收到STM32转发的屏幕启动事件 `45 FF FF 45` 后才放行一轮完整流程。屏幕向STM32发送的 `A5 01 5A` 不由NX解析；0x25周期状态始终接收，默认不作为启动门槛。协议和参数见 [NX屏幕启动交接文档](nx_screen_start.md)。

---

当前相机采集、原料/粗加工/暂存/码垛作业统一默认640×480，各阶段使用对应640宽度标定；码垛默认ROI为`[0, 0, 640, 480]`。

## 4. 完整比赛任务推进流程

| 序号 | 当前状态 | 目标区域 | 操作指引 |
| :--- | :--- | :--- | :--- |
| 1 | `goto_qr` | 二维码区 | 推车对准二维码板，按 `[Enter]` 触发扫码（识别 4 组任务码后下发 STM32 并进入原料区；再按 `[Enter]` 可重扫，或发 `/task/cmd fallback` 用固定任务码） |
| 2 | `goto_material` | 原料区 (第 1 轮) | 将小车移动至原料区转盘，按 `[Enter]` 启动转盘抓取 |
| 3 | `b1_turntable` | 原料区作业中 | 按任务颜色顺序抓取，依次装入车槽1/2/3 |
| 4 | `goto_process_1` | 粗加工区 (第 1 轮) | 将小车移动至粗加工区，按 `[Enter]` 启动放置与抓回 |
| 5 | `b1_process` | 粗加工区作业中 | 按本批指令码位置组依次放置对应物料，随后按任务颜色顺序抓回车上 |
| 6 | `goto_repository_1` | 暂存区 (第 1 轮) | 将小车移动至暂存区，按 `[Enter]` 启动暂存放置 |
| 7 | `b1_repository` | 暂存区作业中 | 自动将 3 个物料放置到底层指定环位 |
| 8 | `goto_material` | 原料区 (第 2 轮) | 将小车移动至原料区转盘，按 `[Enter]` 启动第 2 批抓取 |
| 9 | `b2_turntable` | 原料区作业中 | 自动识别并抓取第 2 批 3 个物料 |
| 10 | `goto_process_2` | 粗加工区 (第 2 轮) | 将小车移动至粗加工区，按 `[Enter]` 启动第 2 轮放置与抓回 |
| 11 | `b2_process` | 粗加工区作业中 | 按本批指令码位置组依次放置对应物料，随后按任务颜色顺序抓回车上 |
| 12 | `goto_repository_2` | 暂存区 (第 2 轮码垛) | 将小车移动至暂存区，按 `[Enter]` 启动第 2 轮码垛 |
| 13 | `b2_stack` | 暂存区作业中 | 按物理环1→2→3检测第一轮底块，选择车上同色物料叠放；收到完成反馈才切下一环 |
| 14 | `goto_start` | 起点 | 将小车推回起点，按 `[Enter]` 结束全部比赛任务 |
| 15 | `all_done` | 全部完成 | 输出 ALL_DONE 完成提示 |

桌面规则文件 `1781664443580.pdf` 第 15、20、22 页要求颜色与环位逐项对应，并按任务码物料顺序放置和抓回。粗加工严格按指令码第2/4组依次放置，分别与第1/3组颜色逐项对应，保留颜色、环位及作业先后顺序。

手动模式默认任务码 `412+321+214+312` 的粗加工映射如下（红1、黄2、绿4）：

| 批次 | 1号环上的物料 | 2号环上的物料 | 3号环上的物料 | 放置顺序 | 抓回环位顺序 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 第一批 | 黄2 | 红1 | 绿4 | 绿4→3号环，红1→2号环，黄2→1号环 | 3→2→1 |
| 第二批 | 红1 | 绿4 | 黄2 | 黄2→3号环，红1→1号环，绿4→2号环 | 3→1→2 |

原料区按任务颜色顺序抓取并依次装入车槽1/2/3，下位机按槽位顺序取料时，粗加工逐项发送任务码中的目标环号；不再按物理环号重新排列车槽或放置顺序。抓回时物料按任务码顺序回到车上槽位1/2/3（由 `--grab-colors` 指定），暂存区继续根据各槽实际颜色选择对应位置。

粗加工默认在各外圆内部ROI识别印刷数字1/2/3确认物理环号，依然用Hough圆心精定位。无需三环同框，也不默认从左到右编号。详见[数字环号识别与离线自检](../agv_vision/docs/numbered_ring_identity.md)。

第二轮码垛固定按**物理环1→2→3**执行。第一轮暂存完成后保存实际“颜色→环号”对应关系；第二轮先用这个对应关系确定1号环底块颜色，YOLO检测该色底块，用其新坐标选择车上同色槽位叠放。收到 `0x43` 后清除旧坐标，再检测2号环对应颜色，最后处理3号环。无需在被底块遮住的环内重新识别数字。

例如第一轮1/2/3号环依次为黄2、红1、绿4，第二轮车槽1/2/3依次为绿4、黄2、红1，则码垛顺序是：

| 目标环 | 检测的底块颜色 | 从车上取料的槽号（0x33第三字段） |
| --- | --- | --- |
| 1 | 黄2 | 2 |
| 2 | 红1 | 3 |
| 3 | 绿4 | 1 |

检测不到当前底块或同色候选不唯一时，不发送该底块坐标、不跳到后面的环。已有环间粗移仍需实测标定及下位机匹配完成反馈；未配置位移时保持等待。地面环号与车槽号分别使用，不能混填。

---

## 5. 主要 ROS 参数

| 参数名 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `nav_timeout_sec` | `0.0` | 导航等待到位超时时间（秒）。**默认 0.0 表示不限时**，无限等待手动推车到位并按键，避免中途意外自动跳转 |
| `send_nav_cmd` | `false` | 单片机不收发导航信息时默认不发送 `MOVE_ABS`，避免无效串口通信；设为 `true` 可开启发送 |
| `require_serial_bridge` | `true` | 是否必须等待串口桥连接；离线纯测视觉还需显式关闭屏幕启动检查 |
| `require_screen_start` | `true` | 等待屏幕启动回包45 FF FF 45；离线调试时在任务与串口桥同时设为false |
| `require_mcu_heartbeat` | `false` | 可选：额外把0x25作为流程门槛；不影响周期状态接收 |
| `mcu_heartbeat_timeout_sec` | `2.0` | 周期状态超时时限；超时标为离线 |
| `mcu_ready_confirm_count` | `3` | 仅启用周期心跳时使用的READY确认帧数 |
| `skip_qr_wait` | `false` | 若设为 `true`，启动时跳过二维码区阶段，直接加载固定任务码并从原料区开始 |
| `enable_qr_scan` | `true` | 是否在二维码区启用真实扫码；设为 `false` 时按键后直接加载 `task_code` |
| `qr_use_main_camera` | `true` | 是否使用主摄像头 (`/camera/image_raw`) 直接本地扫码（同时仍监听 `/qr_scan/result`） |
| `qr_scan_timeout_sec` | `6.0` | 单次扫码超时（秒）；超时后自动重新触发扫码 |
| `qr_min_consecutive` | `2` | 主摄像头连续识别相同二维码帧数阈值 |
| `task_code` | `'412+321+214+312'` | `enable_qr_scan=false`、`skip_qr_wait=true` 或 `/task/cmd fallback` 时使用的备用固定任务码 |

---

## 6. 手动预设指令码发送脚本

`test/manual_preset_cmds.py` 用于在 `task_manager_node_manual` 运行期间手动发送预设指令码。
脚本只发布 ROS 话题，不占用串口，也不会改变状态机；串口桥负责把指令编码成 0x21/0x22/0x31/0x33/0x42/0x44 等帧。

```bash
# 交互菜单：输入键或序号发送，可追加次数，如 "material 10"
python3 test/manual_preset_cmds.py

# 查看全部预设及对应十六进制帧
python3 test/manual_preset_cmds.py --list

# 发送预设后退出（导航类默认连发 10 次）
python3 test/manual_preset_cmds.py --send material
python3 test/manual_preset_cmds.py --send ring2
python3 test/manual_preset_cmds.py --send arrive

# 发送任意 /serial_bridge/cmd 指令
python3 test/manual_preset_cmds.py --cmd "MOVE_REL 100 0 30"

# 启动 Qt 图形化发送面板
python3 test/manual_preset_cmds.py --qt
```

### Qt 图形面板

`test/manual_preset_cmds_qt.py` 提供按钮式发送界面，同样只发布 ROS 话题：

```bash
python3 test/manual_preset_cmds_qt.py
python3 test/manual_preset_cmds.py --qt
```

- 顶部显示串口桥状态、`/task/status`、订阅者数量和最近到位信号
- 按类别排列全部预设按钮，悬停可查看 ROS 指令和十六进制帧
- 支持覆盖重复次数（0 表示使用预设默认值）、发送间隔、等待订阅者时间
- 支持输入任意 `/serial_bridge/cmd` 原始指令
- 下方日志显示每条指令的实际发送内容与编码帧

Qt 面板依赖 PyQt5；若提示找不到模块，可安装：

```bash
sudo apt install python3-pyqt5
```

如果使用 conda `project` 环境，脚本会自动尝试加载系统目录
`/usr/lib/python3/dist-packages` 中的 PyQt5。

交互模式下还支持：

- `a`：向 `/task/manual_arrive` 发布 `Bool(true)`，等价于按键确认到位
- `!指令`：发送任意 `/serial_bridge/cmd` 字符串
- `l`：重新打印预设列表；`q`：退出

预设包含：导航 `MOVE_ABS 0~4`、`MOVE_REL`、`ROTATE`、`SELECT_RING 1~3`、
`CRANE_EXECUTE 0/1`、`RAWDATA`、`CIRCLE_CENTRE`、`POS_CALI`、`CLEAR_GYRO`、
`LED`、`QRCODE`、`CONNECT/DISCONNECT`，以及手动到位和推进下一步。
