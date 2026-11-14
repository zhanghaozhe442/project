# 独立粗加工测试与手动任务模块

入口：`agv_vision/test/test_ring_process_cached.py`；作业模块：`ring_process_task.py`；环内ROI识别及缓存：`ring_identity_cache.py`。`task_manager_node_manual`的粗加工阶段已调用同一个`RingProcessTask`。

当前独立测试、相机节点、手动/已测状态机的原料、粗加工、暂存和码垛阶段统一默认640×480。各阶段使用已有的640宽度标定参数，码垛默认ROI为`[0, 0, 640, 480]`。手动launch的源码与安装入口默认环号后端为CNN v5（`models/ring_digit_cnn_v5`，由v4用现场图微调），可用`ring_digit_backend:=ocr`切回通用OCR。

## 独立测试

在源码包目录`/home/zhanghaozhe/agv_vision/agv_vision`运行：

```bash
/home/zhanghaozhe/miniconda3/envs/project/bin/python3 test/test_ring_process_cached.py --camera 2
```

默认显示主画面和三个环内ROI小图，并连接`/dev/ttyACM0`、115200波特率发送真实坐标帧，连接失败会直接报错。也可用`--serial-port`指定其他设备。串口模式使用真实0x43反馈推进；`r`重置流程及缓存，`q`退出。添加`--preview`才使用内存预览，不连接硬件，此时可按`c`或空格模拟完成反馈。启动时会明确打印串口模式或PREVIEW。

直接检查YOLO抓回，不等待数字识别或放置完成：

```bash
/home/zhanghaozhe/miniconda3/envs/project/bin/python3 test/test_ring_process_cached.py \
  --camera 2 --phase grab --task-code '412+321+214+312' --batch 1
```

文件离线预览：

```bash
/home/zhanghaozhe/miniconda3/envs/project/bin/python3 test/test_ring_process_cached.py \
  --preview --image .training/ring_module_scene.png --headless --frames 24 \
  --output .training/ring_module_preview
```

生成PNG与JSON报告。`--video`可读视频；图片和视频输入与相机互斥。预览模式会对尺寸不匹配的图像按比例缩放并补背景；串口模式要求图像尺寸严格匹配标定，拒绝发送尺寸不匹配的坐标。

## 环内ROI与缓存

保持原Hough同心圆检测：每组取最大半径覆盖外圆内部ROI，圆形掩膜排除圈外背景。数字只提供身份，坐标仍取当前帧Hough实测圆心。ROI边框在主画面显示，单独窗口显示原始环内裁剪。

默认使用CNN v5轻量模型，后台最多每0.1秒提交一次采样。v5由v4用现场图微调，门槛降到置信度0.75、分差0.35：`captures/`回放中161帧共450个环内ROI接受446次、拒绝4次，接受标签与画面左中右1/2/3一致；按轨迹同步确认时第4帧即可建立`1、2、3`身份。注意这些现场图与v5训练来源重叠，属于样本内结果，泛化精度仍需独立采集批次验证。需要通用OCR时可用`--ring-digit-backend ocr`；`--ring-digit-model-dir`留空时`cnn`使用v5默认目录，切回OCR时不要指定CNN模型目录。

- 首次建号：最近识别窗口至少3次同号有效证据，且比其他号码的证据多至少2次。
- 改号：至少5次支持其他号码的证据，且新号码没有被其他缓存轨迹占用。
- 已确认身份遇到一次错号、拒识或数字冲突时，保留原身份；只有同号有效证据会刷新已确认身份的3秒有效期。
- 同批出现重复数字时不抢占旧身份，也不建立重复的新身份。
- 同一后台结果只能计票一次；轨迹令牌/重入版本沿用原校验，旧结果不能给新轨迹建号。
- Hough环数需连续3帧变化才更新`stable_count`；`visible_count`始终是本帧实测数。单帧Hough漏检不立即改变稳定环数。
- **稳定环数与坐标输出分开**：即使`stable_count`仍为3，当前缺失的环也不会输出预测坐标；只有本帧实测且身份已确认的圆心能进入放置坐标流。
- 重置时清空身份/环数缓存和后台队列；完成、异常和退出时关闭后台任务。

因此缓存只能消除偶发错误，不能让持续误识别变成可靠读号，也不会把尚未识别的2号环根据左右位置猜出来。

## 抓回使用YOLO

抓回阶段不执行数字识别、Hough定位或环心缓存查询。每个新图像帧调用YOLO，查找当前目标颜色的物料，并用`box_width_to_mm`将物料框转换为XYZ。

目标颜色取任务码建立的`ring_colors[target_ring]`；返回车槽为该颜色在`grab_colors`中的索引加一。最终线上0x33保持14字节：XY、车槽号、yaw（当前沿用默认0）；Z只用于本地正深度检查。

同色目标有多个、框被图像边界截断、坐标非有限或越界时，跳过本帧，不发送旧物料坐标，也不借用任何缓存环心。首次成功发送才等待0x43；完成反馈切换目标后，不复用上一颜色的检测结果。尚未开始YOLO抓回时的旧0x43不会跳过目标。

放置阶段沿用原0x31与死区/完成反馈处理，严格按指令码的位置组依次放置：第一批使用第2组，第二批使用第4组，颜色分别与第1/3组逐项对应。原料按本批颜色顺序装入车槽1/2/3，下位机依次取槽时才能与放置顺序对应。例：`412+321+214+312`第一批绿→3、红→2、黄→1；第二批黄→3、红→1、绿→2。独立测试与状态机使用相同顺序，环号识别结果不改变任务顺序。

## 手动任务启动参数

重启原启动命令即可使用新模块；`vision_manual.launch.py`暴露以下配置：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `ring_digit_backend` | `cnn` | `cnn`使用v5轻量模型，或`ocr`通用OCR |
| `ring_digit_model_dir` | 空 | 使用该后端默认目录 |
| `ring_confirm_readings` | 3 | 首次建号证据数 |
| `ring_change_readings` | 5 | 已确认身份改号证据数，必须大于首次建号数 |
| `ring_cache_sec` | 3.0 | 同号证据缺失后的身份有效期 |
| `ring_digit_interval_sec` | 0.1 | 后台采样间隔 |

例如在仓库根目录启动：

```bash
ros2 launch launch/vision_manual.launch.py \
  serial_port:=/dev/ttyACM0 main_camera_index:=2 \
  ring_digit_backend:=cnn ring_cache_sec:=3.0 \
  ring_confirm_readings:=3 ring_change_readings:=5
```

`setup.py`安装两个ONNX及清单到`share/agv_vision/ring_digit_cnn_v5`，并注册`ring_process_cached_test`入口。源码模式直接使用包内模型，安装模式使用ROS共享目录。

## 验证与实际限制

新增回归覆盖单帧错号保持三个ID、单次拒识、五次证据改号、重复ID、缓存过期、缺失环无输出、结果重放、环数去抖及ROI位置；YOLO回归直接核对真实0x33字节，并验证错误颜色、多个同色框、截断框、无效深度、丢帧不复用和反馈换目标。完整两批36种位置组合通过串口桥封包测试。

本次没有打开实车串口或相机。真实模型加Hough回放`captures/`时，v5在同步轨迹下第4帧确认`1、2、3`，450个环ROI接受446次；但该回放与v5训练来源重叠，只说明现场图已能读通，不当作独立泛化精度。未知环号时流程仍等待有效识别。模型细节见[训练报告](ring_digit_cnn_training.md)；模块化和缓存不改变模型的泛化精度。

另用现有物料照片`test/dataset/img_00055.jpg`运行真实YOLO抓回预览：任务码`612+321+216+312`的当前目标为颜色6，换算XY约`(92,-69.2)mm`，车槽索引1。内存记录的完整0x33为`39 33 5c 00 bb ff 01 00 00 00 00 00 2a ff`；未打开实车串口。全部135项定向回归通过，父目录启动/打包文件写回后另复核12项通过。
