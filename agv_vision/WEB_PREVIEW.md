# 浏览器预览

NX 的全流程入口已集成网页预览：

```bash
~/project_ws/src/agv_vision/run_manual_nx.sh
```

然后在电脑 Chrome 打开 **http://192.168.137.2:8080**。可切换检测画面、主摄像头、扫码摄像头，并查看任务、串口、扫码状态。launch 自动启动预览，已有预览服务时直接复用；可用 `enable_web_preview:=false` 关闭自动启动，或用 `web_preview_port:=8081` 更改端口。独立启动的预览可保持运行，主流程停止时页面明确显示图像断流。

如果全流程已经运行，可按下面的独立启动方式附加预览，无需重启任务。

在 NX 上保留原来的 AGV launch 运行，再开一个 SSH 终端：

```bash
cd ~/project_ws
./run_web_preview.sh
```

电脑或手机连接到能访问 NX 的网络，在浏览器打开 **http://192.168.137.2:8080**。SSH 不需要 X11 转发，NX 也不需要桌面。

没有启动脚本时，可直接运行：

```bash
cd ~/project_ws
source agv_env.sh
python3 -m agv_vision.web_preview --port 8080
```

本机开发时，在 ROS 和 project Python 环境中，从仓库根目录运行同一模块，浏览器打开 http://127.0.0.1:8080。

页面可切换检测画面和原始图像，显示任务、串口状态、图像接收 FPS 和最后更新时间。检测画面超过两秒未更新时自动回退到原始相机。旧画面不会被当成实时画面：页面显示断流及最后更新时间。

支持暂停浏览器视频和保存 JPEG。预览仅订阅图像及状态，不打开相机、不加载检测模型、不向车辆发布指令；暂停或关闭页面不影响任务。预览图像队列深度为 1，每路保存最新帧，默认最高 10 FPS、JPEG 质量 75，多客户端共用 JPEG 缓存。页面显示的接收 FPS 与浏览器刷新上限分别标注。

可选参数：

```bash
./run_web_preview.sh --port 8081 --fps 8 --quality 70
```

默认监听所有网卡，适用于可访问 NX 的局域网。需要 SSH 隧道时，NX 启动 `./run_web_preview.sh --host 127.0.0.1`，电脑运行 `ssh -L 8080:127.0.0.1:8080 nxold@192.168.137.2`，打开 http://127.0.0.1:8080。

如果页面能打开但没有图像，检查 AGV launch 是否运行、相机是否正常，以及预览与任务使用的 ROS_DOMAIN_ID 是否相同。可以通过 `--raw-topic` 和 `--processed-topic` 指定其他 sensor_msgs/Image 话题。

如果 SSH 能连接但浏览器访问超时，将 `192.168.137.2` 设置为代理软件的直连地址。本次从电脑验证时，需要绕过代理才能访问 NX 的 HTTP 服务。

验证已覆盖本机及 NX 各 11 项回归测试、NX 隔离 ROS 域中的图像→JPEG→HTTP 链路，以及真实 Chrome 的视频显示、切换、暂停恢复、断网重连和手机布局。测试未连接实际串口。预览节点只发布 ROS 自带的日志和参数事件，没有车辆控制话题发布者。

API：`/api/status` 返回状态；`/snapshot.jpg?source=raw` 返回当前 JPEG；`/stream.mjpg?source=processed` 提供 MJPEG 视频。服务没有车辆控制接口。
