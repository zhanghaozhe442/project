# 启动协议已更新为屏幕按钮

当前默认链路：屏幕 `A5 01 5A` → STM32 USART4解析id=1 → STM32 USART3发送 `45 FF FF 45` → NX放行一轮完整任务。

默认 `require_screen_start=true`、`require_mcu_heartbeat=false`。0x25始终周期接收下位机状态，超时标为offline；默认不作为流程门槛，也不替代0x45本轮启动开关。

新增命令行备用启动：`ros2 topic pub --once /task/force_start std_msgs/msg/Bool '{data: true}'`。
串口连接且任务等待启动时，先发送新0x46指令，再放行本轮状态机并跳过本轮心跳门槛；
STM32需实现该新指令才能联动启动。帧格式、限制及固件示例见[命令行强制启动](nx_screen_start.md#命令行强制启动单片机与状态机)。

启动命令、参数、下位机发送示例和恢复说明见 [NX屏幕启动交接文档](nx_screen_start.md)。

0x25周期状态始终接收；其格式为：`39 25 version state boot_lo boot_hi seq_lo seq_hi XOR FF`，共10字节；version=1，state为INIT=0、READY=1、BUSY=2、FAULT=3，boot_id为1…65535，sequence为0…65535，XOR为字节1…7异或。多字节字段小端，建议500ms一帧，同次启动boot_id固定且每次复位改变，序号逐帧增加并环绕。仅显式设置 `require_mcu_heartbeat:=true` 后才检查3帧READY及运行中2秒超时，且默认仍需屏幕按钮。
