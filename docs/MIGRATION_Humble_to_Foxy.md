# AGV 视觉项目迁移方案（ROS2 Humble / Ubuntu 22.04 → ROS2 Foxy / Ubuntu 20.04 @ Jetson NX）

> 目标设备：Jetson NX（aarch64）+ Ubuntu 20.04.6 + ROS2 Foxy + Python 3.8.10（不升级系统）
> 本文档已在本机实际核实过环境与代码，命令可直接照抄。

---

## 0. 结论（先说重点）

- **代码本身基本兼容，不需要重写业务逻辑**。
- 全部 `.py` 源码已在本机 Python 3.8 下 `py_compile` 通过；没有 `match`、PEP604（`X | Y`）、`removeprefix` 等 3.9+/3.10+ 专属语法。
- ROS2 API 用法、launch 文件、`agv_interfaces` 的 msg 定义与 CMake/package.xml 均为 Foxy 支持的写法。
- **真正要做的只有三件事**：
  1. 修环境（装 `colcon`、`pyzbar`，仿真用 `pygame`）；
  2. 修一个 cv_bridge 的 **import 顺序 Bug**（4 个文件，最小改动）；
  3. 重新 colcon 构建 + 冒烟测试。

---

## 1. 兼容性核查结果（本机实测）

| 检查项 | 结果 | 说明 |
|--------|------|------|
| 源码语法（Python 3.8） | ✅ | `py_compile` 全部通过，无 3.9+/3.10+ 语法 |
| ROS2 Python API（rclpy Foxy） | ✅ | `create_timer / create_subscription / declare_parameter / get_clock()` 等写法兼容 |
| launch 文件（`launch` / `launch_ros`） | ✅ | `vision.launch.py`、`sim.launch.py`、`chassis_test.launch.py` 均兼容 |
| `agv_interfaces`（rosidl / ament_cmake） | ✅ | CMakeLists、package.xml 兼容 Foxy |
| `cv2` | ✅ | 已装 4.2.0（apt `python3-opencv`） |
| `numpy` | ✅ | 已装 **1.17.4**（偏老，见 §4） |
| `cv_bridge` | ⚠️ | 已装 3.0.7，但存在**加载顺序问题**（见 §2.1） |
| `pyserial` | ✅ | 已装 3.4 |
| `pyzbar` | ❌ | **未安装**（扫码节点依赖，见 §2.2） |
| `pygame` | ❌ | 未安装，仅仿真节点需要（见 §2.3） |
| `colcon` | ❌ | **未安装**（见 §3.1） |

---

## 2. 环境坑与源码级修复

### 2.1 cv_bridge 加载失败（最大拦路虎）

**现象**：`from cv_bridge import CvBridge` 直接报

```
SystemError: initialization of cv_bridge_boost raised unreported exception
```

**根因（本机实测定位）**：Jetson 上同时存在两套 OpenCV——
- Ubuntu apt 的 OpenCV **4.2**（`python3-opencv`，ROS Foxy 的 cv_bridge 3.0.7 按 4.2 编译）；
- NVIDIA 预装的 OpenCV **4.5.4**（`/lib/aarch64-linux-gnu/libopencv_*.so` 的无版本软链 `libopencv_core.so -> libopencv_core.so.4.5` 指向 4.5）。

Foxy 的 `cv_bridge` Python 模块是 C++ Boost 扩展（`cv_bridge_boost.so`）。实测结论：

```bash
# 同一进程里必须【先 import cv2，再 import cv_bridge】
python3 -c "import cv2; from cv_bridge import CvBridge; print('OK')"        # ✅ 成功
python3 -c "import numpy; from cv_bridge import CvBridge; print('OK')"     # ❌ SystemError
python3 -c "from cv_bridge import CvBridge; import cv2; print('OK')"       # ❌ SystemError
```

**修复**：把下面 4 个文件中 `import cv2`（没有的补上）放到 `from cv_bridge import CvBridge` **之前**。`task_manager_node.py` 已经是 cv2 在前（line 68 < line 73），**无需改**。

① `agv_vision/agv_vision/camera_node.py`（当前 cv_bridge 在 14 行、cv2 在 15 行，调换即可）：

```diff
 import rclpy
 from rclpy.node import Node
 from sensor_msgs.msg import Image
 from std_msgs.msg import Bool
-from cv_bridge import CvBridge
 import cv2
+from cv_bridge import CvBridge
 import threading
 import time
```

② `agv_vision/agv_vision/qr_scan_node.py`（第 14 行 `from cv_bridge import CvBridge`，该文件本身没 `import cv2`，在它上方补一行）：

```diff
 from std_msgs.msg import Bool, String
+import cv2
 from cv_bridge import CvBridge
```

③ `agv_vision/agv_vision/ring_detect_node.py`（同上，第 14 行 cv_bridge 处补 `import cv2`）：

```diff
 from std_msgs.msg import Bool, String, Float64MultiArray
+import cv2
 from cv_bridge import CvBridge
```

④ `agv_vision/agv_vision/vision_display_node.py`（cv_bridge 在 17 行、cv2 在 18 行，调换即可）：

```diff
 from std_msgs.msg import String, Float64MultiArray, Bool
-from cv_bridge import CvBridge
 import cv2
+from cv_bridge import CvBridge
 import threading
 import time
```

改完可用以下命令单独验证每个节点模块能被导入：

```bash
source /opt/ros/foxy/setup.bash
export PYTHONPATH=$PWD/install/agv_vision/lib/python3.8/site-packages:$PYTHONPATH
python3 -c "import agv_vision.camera_node; print('OK')"
python3 -c "import agv_vision.qr_scan_node; print('OK')"
python3 -c "import agv_vision.ring_detect_node; print('OK')"
python3 -c "import agv_vision.vision_display_node; print('OK')"
```

### 2.2 pyzbar 缺失

`qr_detector.py` 里 `from pyzbar import pyzbar`。`pyzbar` 是纯 Python 包，但用 ctypes 调用系统库 `libzbar0`：

```bash
sudo apt update
sudo apt install -y libzbar0
python3 -m pip install pyzbar
```

> 注意：不要用 apt 的 `python3-zbar` 替代——它提供的是 `zbar` 模块，不是 `pyzbar`，会改代码。

### 2.3 pygame（仅仿真节点）

`sim.launch.py` / `sim_chassis_2d.py` 用 pygame 画俯视图。launch 注释写了「缺 pygame 时自动降级无窗口」，所以**真机跑比赛可不装**；要跑仿真则装：

```bash
sudo apt install -y python3-pygame
```

---

## 3. 迁移执行步骤

### 3.1 安装构建/运行依赖

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-pip
sudo apt install -y libzbar0 python3-pygame     # 仿真才需要 pygame，可去掉
python3 -m pip install pyzbar
```

### 3.2 应用 §2.1 的 import 顺序修复

### 3.3 构建（两个包一条命令即可，colcon 自动按依赖先编 `agv_interfaces`）

```bash
source /opt/ros/foxy/setup.bash
cd ~/project_ws
rm -rf build install log
colcon build --packages-select agv_interfaces agv_vision
source install/setup.bash
```

> 每次改源码后重跑 `colcon build --packages-select agv_vision` 即可。

### 3.4 冒烟测试

```bash
source /opt/ros/foxy/setup.bash
source ~/project_ws/install/setup.bash

ros2 pkg list | grep agv        # 应看到 agv_interfaces、agv_vision
ros2 interface list | grep agv  # 应看到 agv_interfaces/msg/{QRResult,RingDetection,VisionStatus}

# 无硬件时先跑 2D 仿真验证状态机（无需摄像头/串口/显示器）
ros2 launch agv_vision sim.launch.py task_code:=452+321+254+312

# 有摄像头+串口再上真机
ros2 launch agv_vision vision.launch.py display:=false serial_port:=/dev/ttyTHS1
```

---

## 4. Jetson NX 真机注意事项

1. **不要往系统 Python 3.8 里 pip 装 `opencv-python` / `opencv-python-headless`**
   这会把 `cv2.__file__` 换成另一个 OpenCV，与 Foxy cv_bridge（按 apt OpenCV 4.2 编译）产生 ABI 冲突，直接复现 §2.1 的报错。本仓库用到的都是基础 API（HSV 阈值、轮廓、HoughCircles、pyzbar），**apt 的 cv2 4.2 完全够用**。若确需新版 cv2（如深度学习预处理），请放进 conda/venv 独立环境，不要让 ROS 系统 python 用。
   - 顺带说明：本机已存在 conda（`/home/nxold/miniconda3`）、yolov5 虚拟环境（`/home/nxold/yolov5_env`），它们自带新版 cv2，**与 ROS 是两套体系**，别混用。
2. **numpy 1.17.4 偏老**：与 apt `python3-opencv` 4.2 二进制配套。不要单独升级系统 numpy，除非同时处理 `python3-opencv`，否则容易破坏 cv2 导入。
3. **OpenCV 双版本并存**（apt 4.2 + NVIDIA 4.5.4）是 Jetson 常见布局，§2.1 的 import 顺序修复正是为此兜底，务必保留。
4. **串口**：Jetson 板载串口一般是 `/dev/ttyTHS1`，需要
   - `sudo usermod -aG dialout $USER`（重新登录生效）；
   - 确认设备树/UART 使能；launch 里用 `serial_port:=/dev/ttyTHS1`（`vision.launch.py` 文档注释也提到 ttyTHS1；默认值仍是 `/dev/ttyUSB0`）。
5. **摄像头 index**：USB 摄像头枚举与 Humble 机器可能不同，启动前先 `ls /dev/video*`、必要时用 `v4l2-ctl --list-devices` 核对主摄像头/扫码摄像头的 index 0/1，再在 `params.yaml` 调 `main_camera_index` / `qr_camera_index`。
6. **ROS2 参数文件 / launch 传参**：Foxy 与 Humble 语法一致，`vision.launch.py` 中的 `display:=`、`serial_port:=`、`use_qr_camera:=` 用法不变。

---

## 5. 明确不需要做的改动（避免过度迁移）

- ❌ 语法改写：无 `match` / PEP604 / `removeprefix` / walrus 等新语法。
- ❌ ROS2 API 迁移：无仅 Humble 才有的 rclpy 接口（代码未用 QoS Profile 高级参数、`image_transport`、composition 等）。
- ❌ msg / CMake 改动：`agv_interfaces` 完全兼容 Foxy。
- ❌ `setup.py` 里的 `install_requires=['opencv-python', ...]`：colcon ament_python 构建只读取 metadata、**不会真的 pip 安装**，无需处理；但不要单独执行 `pip install .`，那会尝试装 aarch64 的 `opencv-python` 引发麻烦。

---

## 6. 迁移后验证清单（Checklist）

- [ ] `python3 -c "import cv2; from cv_bridge import CvBridge; print('OK')"` 通过
- [ ] `ros2 pkg list | grep agv` 两个包可见
- [ ] `ros2 interface list | grep agv` 三类消息可见
- [ ] `ros2 launch agv_vision sim.launch.py` 状态机闭环跑通（无硬件验证）
- [ ] 真机：`ros2 launch agv_vision vision.launch.py display:=false serial_port:=/dev/ttyTHS1` 各节点无报错启动，`/camera/image_raw` 有图、扫码能出任务码、串口能收到 39 FF FF 39 回帧
