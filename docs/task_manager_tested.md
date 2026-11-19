# 完整任务状态机

原版 `agv_vision/task_manager_node.py` 保留不动，另有原样备份
`agv_vision/task_manager_node.original.bak`。接入版为
`agv_vision/task_manager_node_tested.py`。它直接继承 ROS Node，包含完整的
扫码、导航、两批任务切换和返回起点流程，不依赖旧状态机。

四个任务文件与上一版状态机已备份到
`backups/task_manager_20261020_223403/`，备份文件扩展名为 `.py.bak`。
本次比赛顺序修正前的版本另存于 `backups/qr_order_20261024_130459/`。

在你当前的目录和 `project` 环境中，可以直接执行：

```bash
cd ~/agv_vision/agv_vision
python3 task_manager_node_tested.py
```

已修复此方式命中内层旧 `agv_vision` 包、找不到 `yolo_detector` 的问题。
单独执行状态机需要相机、二维码扫描和串口桥节点已经启动；启动后会等待它们的数据。

当前默认还等待屏幕启动回包 `45 FF FF 45`，收到一次后放行完整任务，不要求周期心跳。
屏幕 `A5 01 5A` 由STM32 USART4解析，再由USART3转发给NX；详见[屏幕启动交接文档](nx_screen_start.md)。

在 ROS 工作空间重新构建并 source 安装环境后，启动完整系统：

```bash
ros2 launch agv_vision vision.launch.py task_manager_executable:=task_manager_node_tested
```

构建/启动使用的 Python 需要能加载 `best.onnx`。本机已验证 `project`
环境的 OpenCV 5.0.0 可以加载，系统 Python 的 OpenCV 4.5.4 加载失败。
安装入口的 Python 解释器也需与该运行环境一致。

相机、二维码、串口桥已单独启动时，也可以只启动状态机：

```bash
ros2 run agv_vision task_manager_node_tested
```

从项目根目录直接使用已验证的环境运行，无须依赖安装入口的解释器：

```bash
conda run --no-capture-output -n project python -m agv_vision.task_manager_node_tested
```

此命令需要当前终端已经 source ROS 与 `agv_interfaces` 所在工作空间环境。

两个任务状态机应只启动一个。完整状态机使用 ROS 相机图像与串口桥，
不调用测试脚本的独立相机、串口或窗口循环。

任务文件各自管理初始化、二维码顺序、每帧检测和完成/超时判定，状态机统一调用
`step_frame(frame)`。需要调整各区域的算法或参数时，直接修改对应文件：

- 原料区：`test/merge_turntable_loop_seq.py`，按二维码颜色顺序抓取，
  将第1/2/3个任务颜色放入车上槽1/2/3；0x33索引和 SELECT_RING 指的是车上槽号。
- 粗加工：`test/test_ring_place_grab.py`，按二维码环位放置全部物料，
  然后按物理环号1→2→3逐一抓回；抓回不检测颜色，直接使用物理环心坐标。
- 第一轮暂存：`test/test_ring_place.py`，按第一批任务颜色顺序，
  逐个放到二维码为该颜色指定的环位；车上颜色顺序不匹配时停止并提示。
- 第二轮暂存：`test/test_stack_place.py`，固定按物理环1→2→3码垛。
  根据第一轮实际保存的颜色/环位对应关系，依次用YOLO检测当前环的底层物块，
  把该底块颜色对应的第二批车上槽号作为0x33第三字段；收到0x43后才切下一环。

根据提供的比赛规则，原料区抓取、粗加工放置和暂存放置按任务码顺序执行；
粗加工抓回按物理环号1→2→3执行，不检测颜色。
车上取料槽序号可以是1/2/3，但目标颜色顺序和场地环位必须分别从任务码获取。

例如二维码 `452+321+254+312`：

| 环节 | 颜色顺序 | 场地环位顺序 |
| --- | --- | --- |
| 第一批原料抓取 | 4→5→2 | 装入车上槽1→2→3 |
| 第一批粗加工放置 | 4→5→2 | 3→2→1 |
| 第一批粗加工抓回 | 不检测颜色 | 物理环1→2→3 |
| 第一批暂存放置 | 4→5→2 | 3→2→1 |
| 第二批原料抓取 | 2→5→4 | 装入车上槽1→2→3 |
| 第二批粗加工放置 | 2→5→4 | 3→1→2 |
| 第二批粗加工抓回 | 不检测颜色 | 物理环1→2→3 |
| 第二批暂存码垛 | 第一轮环1/2/3底块颜色：2→5→4 | 固定1→2→3 |

第二批码垛的执行顺序固定为物理环1→2→3；每环应检测的底块颜色取第一批实际放置结果。
第二批颜色顺序仅用于确定车上各槽物料，不能改变码垛环位顺序。当前环检测失败时不跳环；
每次完成后丢弃旧坐标，从下一帧开始检测下一环对应颜色，无须重新识别被底块遮挡的环内数字。
两轮颜色必须相同且每轮三个颜色互不重复；每轮位置必须为 1、2、3 的排列。

单独调试粗加工脚本时，传入任务参数，例如：

```bash
python3 test/test_ring_place_grab.py --colors 4 5 2 --positions 3 2 1
```

单独调试码垛时，`--first-round-colors` 和必填的 `--first-round-positions`
逐项描述第一轮实际颜色/环位对应关系，`--slot-colors` 描述第二轮车上槽位1/2/3颜色。
完整状态机自动传入实际保存的对应关系。旧 `--order-colors` 仅兼容并校验颜色，不能改变1→2→3顺序。

```bash
python3 test/test_stack_place.py --dry-run \
  --first-round-colors 4 5 2 --first-round-positions 3 2 1 \
  --slot-colors 4 2 5
```

该例按环1/2/3检测颜色2/5/4，分别发送车上槽2/3/1。0x33仍为原有14字节帧，
XY来自当前检测到的底块，第三字段仍是车上取料槽号；只改变码垛选目标的顺序。

可选 ROS 参数：

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `tested_scripts_dir` | 自动定位 | 指定四个脚本及其辅助模块所在目录 |
| `tested_model_path` | 项目/安装目录的 `best.onnx` | YOLO 模型路径 |
| `tested_action_timeout_sec` | `0.0` | 动作反馈等待超时，0 为不限时；超时停止任务 |
| `tested_stack_roi` | `[0, 0, 640, 480]` | 第二轮下层物块检测区域，可缩小以排除车上物块 |

输入图像须为 4:3；原料区按脚本默认缩放至 320×240，其他区域为 640×480，
使用各测试脚本对应的相机内参。每张新图只推进一次视觉步骤。
导航与扫码沿用原状态机行为，包括原有导航超时后继续的策略。
串口桥断开时暂停动作，并请求桥重新连接；断线时间不计入动作超时。

观察状态和串口指令日志：

```bash
ros2 topic echo /task/status
ros2 topic echo /task/serial_log
```

离线验证：

```bash
python3 -m pytest -q test/test_task_manager_tested.py
```

粗加工脚本的 Z 参数数量不一致已在该文件直接修复。保留可选 Z 参数供旧调用兼容，
线上 0x33 仍只发送 XY、转盘索引和 yaw。

本次顺序修改的62项离线回归全部通过，覆盖36种颜色/环位排列、不同的两批颜色顺序、
码垛目标色与车上槽位匹配，以及反馈推进流程。尚未进行实机任务测试。
