# 启动协议已更新为屏幕按钮

当前默认链路：屏幕 `A5 01 5A` → STM32 USART4解析id=1 → STM32 USART3发送 `45 FF FF 45` → NX放行一轮完整任务。

默认 `require_screen_start=true`、`require_mcu_heartbeat=false`。不再要求连续3帧就绪心跳，也不会因为未周期发送0x25而触发超时。

启动命令、参数、下位机发送示例和恢复说明见 [NX屏幕启动交接文档](nx_screen_start.md)。

原0x25解码及检查作为可选功能保留：`39 25 version state boot_lo boot_hi seq_lo seq_hi XOR FF`，共10字节；version=1，state为INIT=0、READY=1、BUSY=2、FAULT=3，boot_id为1…65535，sequence为0…65535，XOR为字节1…7异或。多字节字段小端，建议500ms一帧，同次启动boot_id固定且每次复位改变，序号逐帧增加并环绕。仅显式设置 `require_mcu_heartbeat:=true` 后才检查3帧READY及运行中2秒超时，且默认仍需屏幕按钮。
