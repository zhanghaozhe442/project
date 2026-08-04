# AGV STM32 开发说明

> 当前状态：主要模块和数据流框架已经搭建，隔离测试已通过；尚未加入Keil工程、周期任务和实机参数，因此当前代码不能直接作为完整比赛程序上车运行。

本文档面向STM32侧开发和调试人员。上位机视觉协议说明见 `../project-main/README.md`。

## 1. 当前架构

```text
视觉串口中断
    |
    v
vision_comm.c       收帧、XOR校验、二维码解析
    |
    v
vision_cmd.c        连续数据解析、一次性命令去重、坐标锁定
    |
    v
vision_exec.c       当前只执行偏航校正、陀螺仪清零、圆环精定位、视觉抓取
    |                           |
    v                           v
action_localization.c      mechanism_control.c
底盘P2P与视觉微调           云台、伸缩、升降、夹爪、物料盘
    |                           |
    +------------+--------------+
                 v
             底盘/机构驱动
```

坐标数据链：

```text
相机坐标
    -> coord_tf.c
    -> 云台坐标 / 夹爪误差 / 底盘偏差 / 场地坐标
```

导航数据链：

```text
Action X/Y + 外部陀螺仪Yaw
    -> action_localization.c
    -> field_navigation.c
    -> BaseMove_P2P()
```

## 2. 新增和修改的文件

| 文件 | 当前职责 | 当前完成度 |
|------|----------|------------|
| `USER/vision_comm.c/.h` | 115200 8N1视觉串口、普通帧、二维码帧、XOR校验、完成响应 | 已完成，未选串口 |
| `USER/vision_cmd.c/.h` | 解析功能码、保存连续数据、一次性命令去重、忙碌判断、抓取坐标锁定 | 已完成 |
| `USER/vision_exec.c` | 执行 `0x51`、`0x61`、`0x31`和 `0x44 action=1` | 部分完成 |
| `USER/action_localization.c/.h` | Action与陀螺仪位姿、带速度上限的P2P、圆环比例精定位 | 已完成，待实机调参 |
| `USER/coord_tf.c/.h` | 相机到云台、夹爪、底盘向量和场地坐标转换 | 已完成，外参未标定 |
| `USER/mechanism_control.c/.h` | 五个机构初始化、视觉抓取、抓取状态机、三环目标保存 | 部分完成，机构参数未标定 |
| `USER/field_navigation.c/.h` | 节点地图、障碍边、BFS路径和非阻塞导航 | 框架完成，地图是示例 |
| `USER/localization_record.c/.h` | 记录底盘、Action和陀螺仪数据，保留旧底盘标定P2P | 调试工具 |
| `RCSLIB/Gyro.c/.h` | 增加 `Gyro_Clear_Z()`，将当前原始Yaw设为软件零点 | 已完成 |

原有任务文件 `UpctrlTask.c`、`ChassisTask.c` 和工程文件 `F407Practice.uvprojx` 目前尚未接入这些模块。

## 3. 计划中的调用方式

### 3.1 初始化

实际串口和CAN归属确认后，再把下列初始化放入统一位置：

```c
M_BaseMove_Init();
Action_Localization_Init();
Mech_Init();
Vision_Comm_Init(/* 待确认的视觉串口映射 */);
Field_Navigation_Init(FIELD_NODE_0);
```

注意事项：

- `Action_Localization_Init()`当前占用 `USART6_MAP`。
- 原工程在 `UpctrlTask_Init()`中使用 `Gyro_Init(USART3_MAP)`。
- 视觉串口不能与Action、陀螺仪和其他设备冲突。
- `Mech_Init()`当前会调用共享CAN1的 `Motor_Init()`，最终只能保留一个CAN1初始化入口。

### 3.2 周期调用

建议在同一个200Hz控制任务中按以下顺序执行：

```c
Action_Localization_Update();
VisCmd_Update();
VisCmd_Run();
```

`Grab_Update()`内部当前会调用 `Mech_Update()`。如果单独调用 `Gimbal_Move_Rel()`、`Ext_Move_Rel()`或 `Lift_Move_Rel()`，外部任务还需要周期调用 `Mech_Update()`。

## 4. 视觉协议支持状态

| 功能码 | 上位机含义 | STM32当前状态 |
|--------|------------|---------------|
| `0x21` | 导航到区域 | 只解析和去重，未执行 |
| `0x22` | 相对移动 | 只解析和去重，未执行 |
| `0x31` | 圆心/物料平面偏差 | 精定位函数已写，协议稳定字段仍需统一 |
| `0x32` | 位置校准 | 只解析和去重，未执行 |
| `0x33` | 物料三维坐标 | 每帧更新，抓取命令到来时锁定 |
| `0x41` | 舵机控制 | 只解析和去重，未执行 |
| `0x42` | 选择圆环位置 | 校验并保存 `ring_select`，未驱动机构；当前会保持忙碌 |
| `0x44 action=1` | 抓取 | 已接 `Grab_Start_Vision()` |
| `0x44 action=0` | 放置 | 未实现 |
| `0x51` | 清除陀螺仪累计误差 | 已实现，立即完成，不发送ACK |
| `0x61` | 相对偏航校正 | 已实现，到位回复旋转完成 |
| `0x71` | LED控制 | 只解析和去重，未执行 |
| `0x81` | 二维码字符串 | 已接收并保存，未显示、未解析任务 |

当前响应：

```text
移动完成：39 FF FF 39
旋转完成：40 FF FF 40
机构完成：43 FF FF 43
```

上位机没有定义陀螺仪清零完成响应，因此 `0x51`仅调用 `VisCmd_Done(0)`解除忙碌。

## 5. 已实现流程

### 5.1 偏航校正

```text
收到0x61
    -> 读取相对角度和速度
    -> 锁定当前Action X/Y
    -> 目标Yaw = 当前Yaw + 相对角度
    -> Action_Localization_P2P()
    -> 进入2度误差范围
    -> 回复rotate_done
```

上位机已发送 `-yaw_angle`，STM32不再额外反转符号。实机仍需确认陀螺仪正方向和底盘旋转正方向一致。

### 5.2 陀螺仪软件清零

```text
收到0x51且state非零
    -> Gyro_Clear_Z()
    -> 当前原始Yaw成为新零点
    -> action_localization_pose.yaw清零
    -> 解除cmd_busy
```

该操作不重启陀螺仪串口，也不向JY901发送硬件复位命令。

### 5.3 视觉抓取

```text
0x33持续更新obj_cam
    -> 0x44 action=1到来
    -> 锁定500ms内的obj_lock
    -> Cam_To_Gim()
    -> 计算云台、伸缩、升降目标
    -> Grab_Start_Vision()
    -> Grab_Update()
    -> 回复crane_done
```

抓取动作开始后不再追逐后续30Hz视觉数据，防止目标在运动过程中跳变。

### 5.4 圆环精定位

```text
0x31 offset_x/offset_y
    -> Cam_Vec_To_Base()
    -> Action_Ring_Align()
    -> 比例速度和合成速度限幅
    -> 连续稳定后回复move_done
```

当前上位机实际发送格式仍是 `[x][y][0][0]`，STM32预留格式是 `[x][y][ring_id][stable]`。两侧协议统一前，该完成判断不能直接投入比赛流程。

### 5.5 三环目标保存

视觉能够同时看清左、中、右三个圆心后，计划调用：

```c
Ring_Save_3(ring_scan_cam[0],
            ring_scan_cam[1],
            ring_scan_cam[2]);
```

该函数只把三个相机偏差换算成 `ring_tar[3]`中的绝对云台、伸缩和升降目标，不会启动任何电机。后续还需实现按任务顺序取料和放置。

## 6. 机构硬件假设

| 设备 | 当前配置 |
|------|----------|
| 云台舵机 | `TIMER2_MAP`通道0，270度 |
| 物料盘舵机 | `TIMER2_MAP`通道2，270度 |
| 夹爪舵机 | `TIMER2_MAP`通道3，180度 |
| 伸缩RM2006 | CAN1，ID 5 |
| 升降RM2006 | CAN1，ID 6 |

相机假设：

- 相机固定在云台上方，与云台共同旋转。
- 相机不随伸缩和升降机构移动。
- 相机绕云台x轴0度、绕y轴90度朝下。
- 只保留绕云台z轴的小安装偏角 `cam_yaw`。

若实物安装与上述任一项不同，必须先修改坐标模型，再调抓取参数。

## 7. 实机必须标定的参数

### 7.1 相机与坐标转换

| 参数 | 文件 | 含义 | 当前值 |
|------|------|------|--------|
| `c2g_t[3]` | `coord_tf.c` | 相机光心在云台系的位置，mm | 0，未标定 |
| `cam_yaw` | `coord_tf.c` | 相机画面绕云台z轴安装偏角，度 | 0，未标定 |
| `grip_org[3]` | `coord_tf.c` | 伸缩/升降零位时夹爪中心，mm | 0，未标定 |
| `ext_k` | `coord_tf.c` | 伸缩电机每度对应位移，mm/deg | 0，未标定 |
| `lift_k` | `coord_tf.c` | 升降电机每度对应位移，mm/deg | 0，未标定 |
| `gim_pos[3]` | `coord_tf.c` | 云台转轴在底盘系的位置，mm | 0，未标定 |
| `gim_zero` | `coord_tf.c` | 云台舵机零度相对车头偏角 | 0，未标定 |
| `gim_dir` | `coord_tf.c` | 云台角度正方向，通常为1或-1 | 1，待确认 |

### 7.2 机构动作

| 参数 | 含义 | 当前值 |
|------|------|--------|
| `dbg_open` | 夹爪张开角 | 0 |
| `dbg_close` | 夹爪闭合角 | 0 |
| `dbg_tray` | 物料盘每次转动角 | 0 |
| `dbg_store_lift` | 向车载物料盘下降量 | 0 |
| `ring_lift` | 圆环放置绝对升降角 | 0 |
| `dbg_err` | RM2006角度到位误差 | 10度 |

还需增加或确认：

- 伸缩最小/最大角度。
- 升降最小/最大角度。
- 安全抬升高度。
- 三个物料盘槽位的绝对角度。
- 第一层放置高度和第二层码垛高度。
- 机构上电零位和回零方式。

### 7.3 底盘与定位

| 参数 | 当前状态 |
|------|----------|
| 四轮电机型号 | `RCS_BaseMove.c`当前按RM3508配置，实物RM2006待统一 |
| 轮子方向 | 未实机确认 |
| CAN ID | 未实机确认 |
| 速度比例 | 未实机确认 |
| 平移PID | 未实机整定 |
| 旋转PID | 未实机整定 |
| Action原点和轴方向 | 未确认 |
| 陀螺仪Yaw正方向 | 未确认 |
| `BaseMove_P2P()`旋转输入单位 | 当前实现与注释不完全一致，待实测 |

### 7.4 圆环精定位

| 参数 | 默认值 | 调试目标 |
|------|--------|----------|
| `ring_kp` | 1.0 | 偏差到速度的比例 |
| `ring_spd` | 200 | 最大合成平移速度 |
| `ring_err` | 10mm | 到位误差范围 |

先确认相机x/y到车体x/y的交换关系和正负号，再调 `ring_kp`，最后收紧 `ring_err`。

## 8. 建议调试顺序

1. 断开机构负载，仅确认所有串口、CAN ID和PWM通道。
2. 确认底盘四轮方向，分别测试正X、正Y和正旋转。
3. 静止发送 `0x51`，确认 `Get_Gyro_Z()`回零且后续变化方向正确。
4. 发送 `0x61 ±10度`，低速确认旋转方向、到位误差和完成响应。
5. 标定Action X/Y方向和毫米尺度，测试固定点P2P。
6. 单独调夹爪、云台、伸缩、升降和物料盘，不运行自动抓取。
7. 标定 `ext_k`、`lift_k`、`grip_org`和相机外参。
8. 使用静止物料测试 `0x33 -> 0x44 action=1`，逐状态观察 `grab_state`。
9. 调通当前格式的 `0x31`圆环精定位和完成响应。
10. 最后接三环保存、按环号放置、第二层码垛和完整比赛状态机。

## 9. Keil Watch建议变量

通信：

```text
vision_comm_rx.valid_frame_count
vision_comm_rx.xor_error_count
vision_comm_rx.format_error_count
vision_comm_rx.function_code
vision_comm_rx.payload
```

命令：

```text
cmd_new
cmd_busy
cmd_code
cmd_data
cmd_err
fail_code
fail_step
fail_cnt
```

视觉数据：

```text
obj_cam
obj_lock
obj_cnt
obj_us
ring_off
ring_scan_cam
ring_scan_mask
ring_select
```

定位和导航：

```text
action_localization_pose
localization_record_debug
field_navigation_debug
field_blocked_edges
```

机构：

```text
grab_state
grab_done
gimbal_servo
tray_servo
claw_servo
ext_motor
lift_motor
ring_tar
ring_tar_ok
```

`grab_state`状态：

| 值 | 状态 |
|----|------|
| 0 | 空闲 |
| 1 | 张开夹爪 |
| 2 | 云台转向物料 |
| 3 | 伸缩到物料 |
| 4 | 下降到物料 |
| 5 | 闭合夹爪 |
| 6 | 抬升 |
| 7 | 收回伸缩 |
| 8 | 云台复位 |
| 9 | 物料盘转动 |
| 10 | 向物料盘下降 |
| 11 | 张开放料 |
| 12 | 再次抬升 |
| 13 | 完成 |

## 10. TODO

### P0：先让工程可编译运行

- [ ] 确认视觉UART及引脚。
- [ ] 将新增 `.c/.h`加入 `F407Practice.uvprojx`。
- [ ] 在统一初始化函数中加入视觉、定位和机构初始化。
- [ ] 在200Hz任务中加入 `Action_Localization_Update()`、`VisCmd_Update()`和 `VisCmd_Run()`。
- [ ] 停用 `UpctrlTask.c`循环中的 `Servo_Test_Init()`，避免重复占用PWM通道。
- [ ] 确定CAN1唯一的 `Motor_Init()`调用位置。
- [ ] 完成一次无警告Keil全量构建。

### P1：底盘和当前视觉校正

- [ ] 统一底盘RM2006电机类型、CAN ID、减速比和PID。
- [ ] 实测 `BaseMove_P2P()`的平移和旋转单位。
- [ ] 实机验证 `0x51`软件清零。
- [ ] 实机验证 `0x61`角度符号、速度和完成响应。
- [ ] 实现 `0x22 MOVE_REL`，供当前视觉粗校正使用。
- [ ] 统一当前上位机与STM32的 `0x31`载荷格式。
- [ ] 修复上位机每周期重置 `_car_reached`导致完成信号丢失的问题。
- [ ] 将上位机写死的5度偏航阈值改为已声明的参数。

### P2：机构和三环流程

- [ ] 完成所有机构零位、比例、方向和软限位标定。
- [ ] 实机验证视觉抓取坐标转换。
- [ ] 让上位机通过串口发送三个圆心及稳定标志。
- [ ] 在适当阶段调用 `Ring_Save_3()`。
- [ ] 实现根据 `ring_select`移动到 `ring_tar[]`。
- [ ] 实现 `0x44 action=0`放置状态机。
- [ ] 实现三个物料依次抓取和放置。
- [ ] 实现第二批码垛高度。

### P3：导航和完整比赛流程

- [ ] 用正式场地数据替换 `field_nodes[]`示例坐标。
- [ ] 确认障碍边编号和赛前配置方法。
- [ ] 建立区域编号0到4与正式导航节点的映射。
- [ ] 接入 `0x21`区域导航和完成响应。
- [ ] 实现 `0x32`、`0x41`、`0x71`剩余命令。
- [ ] 解析二维码任务码或明确由上位机独占任务编排。
- [ ] 串联完整比赛流程并进行断电重启测试。

### P4：失败处理

- [ ] 增加底盘、RM2006和抓取步骤超时检测。
- [ ] 增加目标超行程记录。
- [ ] 增加视觉数据丢失和不稳定计数。
- [ ] 明确失败时停车、保持、回零或重试策略。
- [ ] 若上位机需要失败原因，扩展新的失败响应协议。

## 11. 参数确认后需要修改的位置

| 确认事项 | 修改文件 |
|----------|----------|
| 视觉串口 | `UpctrlTask.c`或最终初始化任务、`Vision_Comm_Init()`调用处 |
| 新增源码加入工程 | `USER/F407Practice.uvprojx` |
| 相机外参 | `USER/coord_tf.c` |
| 机构比例和零位 | `USER/coord_tf.c`、`USER/mechanism_control.c` |
| 舵机通道和角度范围 | `USER/mechanism_control.c`中的 `Mech_Init()` |
| RM2006 CAN ID | `USER/mechanism_control.c`中的 `Mech_Init()` |
| 底盘电机型号和减速比 | `RCSLIB/RCS_BaseMove.c/.h` |
| P2P阈值和默认速度 | `USER/action_localization.h` |
| 导航速度 | `USER/field_navigation.c`中的 `field_move_speed/field_rotate_speed` |
| 正式地图 | `USER/field_navigation.c`中的 `field_nodes/field_edges` |
| 圆环精定位参数 | `USER/vision_exec.c`中的 `ring_kp/ring_spd/ring_err` |
| 三环串口格式 | `USER/vision_cmd.c`和上位机 `serial_protocol.py/serial_bridge_node.py` |
| 上位机校正状态机 | 上位机 `task_manager_node.py` |

每次标定后应把最终数值写回源码，不要只保存在Keil Watch或个人笔记中。

## 12. 已知限制

- MG996R没有位置反馈，软件角度到位不代表舵机物理上没有堵转。
- RM2006目前只有角度误差判断，没有完整掉线和过流处理。
- 圆环数据过期目前只记录，不主动改变底盘行为。
- 失败状态目前仅保存在 `fail_code/fail_step/fail_cnt`。
- `field_navigation`地图和坐标均为示例，不能直接用于正式场地。
- `0x42`和 `0x44 action=0`未完成，现阶段不要在正式流程中发送。
- 新模块尚未加入Keil工程，当前测试为PC端GCC桩测试，不等价于ARM目标构建。

## 13. 当前测试结果

已通过的隔离测试：

- 视觉普通数据和一次性命令解析。
- 重复命令、忙碌冲突和物料坐标过期。
- 偏航目标锁定、旋转完成响应和陀螺仪清零命令。
- P2P速度限幅和圆环比例输出。
- 视觉抓取目标计算和抓取状态机。
- 三环目标保存。
- 坐标转换。

尚未完成：

- Keil ARM完整编译。
- 实际UART/CAN/PWM联调。
- 底盘悬空和落地测试。
- 相机、机构和场地联合标定。
- 完整比赛流程测试。
