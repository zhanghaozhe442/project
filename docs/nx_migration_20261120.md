# NX完整迁移与调试入口

日期：2026-11-20。设备：`nxold-desktop`，ARM aarch64，ROS Foxy，Python 3.8。
网线实际SSH地址为 `nxold@192.168.137.2`；最初提供的192.168.223.1没有通过本机有线路由连通。

## 原流程备份

- 完整旧工作区：`/home/nxold/原流程代码`。
- 逐文件/链接校验：`/home/nxold/原流程代码_备份校验.json`，9531个条目核验通过。
- 切换前的源码、构建及安装目录另存于 `/home/nxold/agv_migration_backups/pre_switch_20261120_081448`。

备份先于源码替换执行，保留旧源码、模型、运行环境、安装文件及链接。旧安装目录含绝对路径与符号链接，
要运行原流程应先恢复到原来的 `~/project_ws` 路径，不应直接在备份目录启动。

## 当前目录与环境

| 内容 | NX路径 |
| --- | --- |
| 工作区 | `/home/nxold/project_ws` |
| 当前完整项目 | `/home/nxold/project_ws/src/agv_vision` |
| ROS消息包 | `/home/nxold/project_ws/src/agv_interfaces` |
| 源文件校验清单 | `/home/nxold/project_ws/migration_source_manifest.json` |
| 迁移记录 | `/home/nxold/project_ws/migration_state.json` |
| 验证日志/报告 | `/home/nxold/project_ws/runtime_logs` |

迁移包含当前工作文件、测试、文档、ONNX/CNN模型及数据；排除本机Git对象、缓存、IDE和凭据目录。
ROS消息包已在NX本机重新编译，视觉包已安装。保留现有ARM Python运行环境，未复制电脑的x86环境。

运行环境使用OpenCV4.11、TensorRT8.4.1.5、ONNX Runtime1.19.2、NumPy1.24.4。
YOLO使用NX原有TensorRT引擎；其对应ONNX与当前电脑文件SHA256一致。环号识别使用本次迁移的CNN v5。

迁移适配包括：补齐 `resource/agv_vision` ament包标记；增加 `tested_model_path` 参数及环境模型覆盖；
启动检查按后端区分，ONNX DNN要求OpenCV≥5，TensorRT `.engine`要求TensorRT与OpenCV≥4.5。

## 直接启动调试

NX终端运行：

```bash
cd ~/project_ws
./check_agv_env.sh
./run_agv_manual.sh
```

另开终端启动Qt手动面板：

```bash
cd ~/project_ws
./run_agv_qt.sh
```

需要浏览器画面时，再开终端：

```bash
cd ~/project_ws
./run_web_preview.sh --port 8080
```

浏览器访问 `http://192.168.137.2:8080`。桌面已创建“AGV完整流程”“AGV手动面板”“AGV浏览器预览”入口。
主程序默认等待屏幕0x45或手动启动。手动按钮可先登记，串口连接成功后才放行；0x25独立周期接收状态。
正常导航、取放和机械臂完成仍需真实下位机反馈，不是离线模拟。

默认串口 `/dev/ttyUSB0`、主相机0；可在启动命令末尾覆盖，例如：

```bash
./run_agv_manual.sh serial_port:=/dev/ttyUSB0 main_camera_index:=2
```

本次保留当前源码配置：手动入口粗加工/暂存3→1位移默认均为−300mm，等距确认默认为true。
这些配置没有在本次迁移中进行场地实测；如需先禁用自动粗移，启动时显式覆盖：

```bash
./run_agv_manual.sh process_3_to_1_dy_mm:=0.0 storage_3_to_1_dx_mm:=0.0 shift_equal_spacing_confirmed:=false
```

修改Python源码后重启节点即可使用当前源码入口；修改接口或安装资源后执行 `./build_agv.sh`。
完整任务入口选择一套运行，不要同时启动manual和tested两套状态机。

## 已完成验证

- NX本机ROS消息包和视觉包构建成功。
- GPU零图推理、CNN数字模型加载、圆环检测与二维码初始化通过。
- NX环境205项协议/状态机/按钮/Qt/码垛/预览测试通过，无失败、错误或跳过。
- 实际试启动完整入口，收到640×480主相机及检测预览画面。
- 等待态检查中浏览器手动按钮可用；状态保持 `wait_screen_start`，记录到的指令只有连接请求。

等待态验证使用隔离ROS域和固定不存在的串口，不触发屏幕/手动启动，没有执行车辆运动或取放。
验证用进程结束后退出；用户运行上述入口才开始调试。尚未验证真实行驶、机械臂动作及完整比赛路线。

可重复运行 `./run_wait_probe.sh`：使用真实相机、隔离ROS域、固定无效串口，验证等待态与预览，结束后退出。

## 恢复原流程

先退出当前主程序、Qt与预览，再保留新工作区并恢复原备份：

```bash
mv ~/project_ws ~/project_ws_新流程_保留_$(date +%Y%m%d_%H%M%S)
cp -a ~/原流程代码 ~/project_ws
```

恢复后重新打开终端或source原工作区环境。不要删除“原流程代码”备份及其校验清单。
