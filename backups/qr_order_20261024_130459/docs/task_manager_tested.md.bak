# 完整任务状态机

原版 `agv_vision/task_manager_node.py` 保留不动，另有原样备份
`agv_vision/task_manager_node.original.bak`。接入版为
`agv_vision/task_manager_node_tested.py`。它直接继承 ROS Node，包含完整的
扫码、导航、两批任务切换和返回起点流程，不依赖旧状态机。

四个任务文件与上一版状态机已备份到
`backups/task_manager_20261020_223403/`，备份文件扩展名为 `.py.bak`。

在你当前的目录和 `project` 环境中，可以直接执行：

```bash
cd ~/agv_vision/agv_vision
python3 task_manager_node_tested.py
```

已修复此方式命中内层旧 `agv_vision` 包、找不到 `yolo_detector` 的问题。
单独执行状态机需要相机、二维码扫描和串口桥节点已经启动；启动后会等待它们的数据。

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
  使用本批颜色到位置的映射发送转盘索引与 SELECT_RING。
- 粗加工：`test/test_ring_place_grab.py`，按二维码环位放置全部物料，
  再逆序抓回；根据二维码把目标环位映射到物体真实颜色。
- 第一轮暂存：`test/test_ring_place.py`，根据抓回后的车上颜色顺序，
  逐个放到二维码为该颜色指定的环位。
- 第二轮暂存：`test/test_stack_place.py`，按第一轮实际放置颜色依次检测
  下层物体，并把对应第二轮车上槽号作为 0x33 的第三字段。

例如二维码 `452+321+254+312`：第一轮粗加工按环 3、2、1 放颜色
4、5、2，逆序抓回后的车上颜色为 2、5、4。暂存依次放到环 1、2、3。
第二轮车上颜色为 4、5、2，码垛检测颜色仍为 2、5、4，发送槽号 3、2、1。
两轮颜色必须相同且每轮三个颜色互不重复；每轮位置必须为 1、2、3 的排列。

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

已完成 57 项离线回归，并在 `project` 环境验证四个任务的真实检测器初始化与
第一帧处理。直接启动验证使用隔离 ROS 域，没有连接机器人；尚未进行实机任务测试。
