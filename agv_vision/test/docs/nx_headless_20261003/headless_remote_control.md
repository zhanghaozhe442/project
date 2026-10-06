# NX 无显示屏运行与远程启停

## Python 环境

NX 检查结果：Conda `base` 的 `/home/nxold/miniconda3/bin/python` 没有 `cv2`；`py38` 的 `/home/nxold/miniconda3/envs/py38/bin/python` 已能导入 OpenCV 4.11、NumPy 1.24.4、pyserial 3.5 和 TensorRT 8.4.1.5。直接使用后一个解释器，无需安装 OpenCV。

`bash: pyenv：未找到命令` 来自 shell 初始化中残留的 pyenv 配置，与当前 `cv2` 导入错误是两个问题。这里不修改 `.bashrc`。本脚本不依赖 pyenv。`py38` 没有 rclpy，因此下面的测试脚本禁用 ROS 日志发布；这些命令用于独立测试脚本，不用于启动 `vision.launch.py`。

## 推荐：电脑浏览器控制

在 Windows PowerShell 执行下面的一行命令。`-t` 为远程命令分配终端，使 Ctrl+C 能让控制服务退出并清理它启动的视觉子进程。

```powershell
ssh -t -L 8081:127.0.0.1:8081 -L 8080:127.0.0.1:8080 nxold@192.168.137.2 "/home/nxold/miniconda3/envs/py38/bin/python -u /home/nxold/project_ws/src/agv_vision/test/vision_control.py"
```

输入 SSH 密码后，保持这个窗口开启。在电脑浏览器打开 **http://127.0.0.1:8081/**。

页面功能：

- **开启摄像头预览**：仅采集、编码和传输原始画面，不初始化检测器、不连接串口、不触发机械动作。
- **开启完整视觉流程**：运行 `test_ring_place_grab.py`，连接串口，执行既有放置 1→2→3、抓取 3→2→1 流程；视频显示检测结果。
- **停止脚本**：停止由当前控制服务启动的子进程，释放摄像头、视频服务和串口。不会停止其他视觉进程。
- 摄像头编号、320/640 分辨率、运行状态、退出码和最近日志均可在页面查看。切换模式或参数前先停止脚本。

控制服务启动后等待网页操作，不自动开启摄像头或串口；关闭浏览器不停止视觉脚本。点击“停止脚本”停止当前流程；在 SSH 窗口按 Ctrl+C 退出整个控制服务。异常网络断开后不要假定流程已经停止，重新 SSH 检查进程状态。

控制端口与其启动的视频端口均只监听 NX 的 `127.0.0.1`，通过上面的 SSH 转发访问。8081 为控制页，8080 为 MJPEG 视频；控制页收到视频连接错误后会自动重连。

如果已经登录 NX，也可以在该终端运行：

```bash
/home/nxold/miniconda3/envs/py38/bin/python -u /home/nxold/project_ws/src/agv_vision/test/vision_control.py
```

再在电脑的第二个终端建立转发：

```powershell
ssh -N -L 8081:127.0.0.1:8081 -L 8080:127.0.0.1:8080 nxold@192.168.137.2
```

两个终端均保持开启。服务已经运行时不要重复启动同端口的控制服务。

## 直接在 SSH 终端运行

只预览摄像头，并通过局域网直接看视频：

```bash
/home/nxold/miniconda3/envs/py38/bin/python -u /home/nxold/project_ws/src/agv_vision/test/test_ring_place_grab.py 0 --preview-only --headless --stream-port 8080 --no-ros
```

电脑浏览器访问 **http://192.168.137.2:8080/**。这条直接启动命令默认将视频端口监听在局域网地址；视频端口只有读取画面的接口。按 Ctrl+C 停止。

完整流程示例（会连接串口并触发机械动作）：

```bash
/home/nxold/miniconda3/envs/py38/bin/python -u /home/nxold/project_ws/src/agv_vision/test/test_ring_place_grab.py 0 --headless --stream-port 8080 --no-ros --dz-center 12 -50 --dz-size 6 4 --dz-frames 3 --select-repeat 10
```

死区、串口、模型、置信度等既有参数继续通过脚本 CLI 配置，查看 `--help`。网页完整流程使用脚本默认调参值。无窗口模式不接受 OpenCV 的 `q/r/c` 按键，使用网页停止或 SSH Ctrl+C。

## 新增参数

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `--headless` | 关闭 | 禁用 OpenCV 窗口；Linux 没有 DISPLAY/WAYLAND_DISPLAY 时也自动禁用 |
| `--preview-only` | 关闭 | 原始画面预览，跳过检测、串口与执行动作 |
| `--stream-port` | 0 | MJPEG 服务端口；0 为禁用 |
| `--stream-host` | 0.0.0.0 | 视频服务监听地址；网页控制启动时指定 127.0.0.1 |
| `--stream-fps` | 10 | JPEG 编码最大发送帧率，不限制视觉处理帧率 |
| `--stream-quality` | 75 | JPEG 质量，1～100 |
| `--duration` | 0 | 限定运行秒数；0 为持续运行 |

视频只保留最新一帧，减少浏览器慢连接带来的排队。无显示屏可以启动：无窗口模式不会调用 `imshow`、`waitKey` 或 `destroyAllWindows`；摄像头仍须可用。

## 本次验证范围

在 NX 的 `py38` 上执行无硬件检查：17 项串口/死区/流程回归，17 项无窗口、JPEG/MJPEG HTTP、网页接口、子进程启停检查。实际子进程启停测试使用不访问硬件的临时替身脚本。

部署检查时 `/dev/video0` 由 `/home/nxold/ultralytics/detect2.py`（PID 2356）占用，未停止它，未打开真实摄像头、串口或启动机械流程。使用前请先在该旧脚本所属的终端结束它；不能同时占用同一个摄像头。完整机械流程仍需现场验收。

Git 存档使用 `codex/ring-place-grab-20261003` 分支。工作仓库有未完成的合并，存档用独立临时索引建立，不改变工作 HEAD、暂存区或合并状态。
