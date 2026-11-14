# NX 迁移记录

目标：nxold@192.168.137.2，工作区 `/home/nxold/project_ws`。业务逻辑以当前电脑为准，保留 OCR 环号识别、640×480 画面、当前坐标换算与串口协议。没有使用 NX 原有的“只保留最下方目标”检测逻辑。

## 启动

在 NX 的桌面终端执行（预览窗口需要桌面）：

```bash
cd ~/project_ws
./run_agv_manual.sh main_camera_index:=0 serial_port:=/dev/ttyUSB0
```

按实际设备调整相机编号和串口，Type-C 原生串口通常可能是 `/dev/ttyACM0`。自动导航版本入口为 `./run_agv_tested.sh`，它与电脑的 tested 版本一致；手动版继续使用电脑的 RingProcessTask。

单独运行粗加工测试：

```bash
cd ~/project_ws
source agv_env.sh
python3 -m agv_vision.ring_process_task --camera 0 --serial-port /dev/ttyUSB0
```

运行环境由 agv_env.sh 指定，直接使用系统 python3 会缺少 OCR/TensorRT 运行依赖。不能将 NX 的 .engine 复制到其他硬件后默认认为兼容。

## 模型与环境

Jetson Xavier NX，Ubuntu 20.04，Jetson Linux R35.1，ROS Foxy，独立 Python 3.8.20 环境，OpenCV 4.11.0，TensorRT 8.4.1.5，ONNX Runtime 1.19.2，RapidOCR 3.10.0。

电脑 ONNX SHA256：`1fd6cce941aea0e5373a83ae5b035bcaa9d7d8d27b8c1ba6faf2fc906324acd4`。

新 NX FP16 引擎 SHA256：`62ba6cc3520beb01c104645302e7205895e332255f7c5d9457480a9a69d68c83`。

引擎位于 `models/best_computer_20261110T155429Z.engine`；根目录 best.engine / best.onnx 为指向本次版本的链接。NX 原来的根目录 ONNX 权重与电脑不同，已保存在备份中，新引擎在 NX 上从电脑原模型重新构建。

摄像头仍输出 640×480，模型内部输入为 320×320，使用电脑原有 letterbox 和映射逻辑；这不是将摄像头改成 320×240。

## 验证与边界

- NX 原生回归 101 项通过。电脑新增异步配置测试 14 项、TensorRT 接入测试 4 项通过。
- 4 张离线照片、含 ROI 的 8 种情况，共 14 个目标；检测类别与数量一致。最大检测框差异 0.130 像素，最大 XY 数值差异 0.124 毫米，最大 XYZ 差异 0.550 毫米。此项比较不同推理后端的一致性，不代表现场测量精度。
- 新引擎首帧约 1.63 秒，随后这些样本的完整检测约 24–26 毫秒；不是实测摄像头帧率。
- OCR 离线三环测试稳定输出 3、2、1，完整任务模块约 4.50 秒确认。单次 OCR 约 2.16 秒。该场景是离线测试图，尚不能据此推断现场准确率。
- NX 的 OCR 耗时超过电脑默认 0.8 秒过期阈值；仅在 NX 环境设置 AGV_RING_RESULT_MAX_AGE_SEC=3.5。电脑默认仍是 0.8 秒，置信度、确认票数和身份缓存规则保留。3.5 秒用于身份识别结果的有效期，坐标取自当前检测帧。
- 摄像头目标 30 FPS，640×480；请求相机缓冲 1 帧（是否支持取决于驱动），ROS 图像队列深度 10，状态机仅保留最新帧。OCR 最多一个执行中任务和一个最新待处理任务。
- 迁移时没有相机和实际串口设备；验证使用内存串口或不存在的设备路径，未向车辆发送实际动作。接入硬件后仍需现场测试相机、标定、串口反馈和整车流程。

## 文件与回退

原工作区备份：`/home/nxold/agv_migration_backups/20261110T155429Z`。`replaced_at_activation` 保存切换时的原文件；旧 src 根目录包元数据保存在 legacy_src_metadata，避免 colcon 将整个 src 误识别成一个包。

详细测试、模型对比、启动日志及文件校验清单位于 `~/project_ws/migration_validation`。

先停止运行中的 AGV 程序，再回退：

```bash
python3 /home/nxold/agv_migration_backups/20261110T155429Z/rollback.py
```

回退脚本保留本次部署文件并恢复旧工作区，不删除版本化模型和独立 Python 环境。回退后另开终端，避免当前 shell 留有新环境变量。

最终补测：发现 /dev/video0 与 /dev/video1；相机 0 在 640×480 下读取 90 帧，实际取帧约 16.45 FPS。这是相机采集速度，不是完整 OCR/任务循环帧率。仍未连接实际串口进行车辆动作验证。
