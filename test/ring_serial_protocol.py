"""圆环脚本兼容入口: 复用公共STM32Protocol的14字节0x31/0x33。

[0x39][0x31][ox:int16 LE][oy:int16 LE][ring_id:uint16 LE][yaw:float32 LE][XOR][0xFF]
偏航角单位为度, 直接传检测值 (正=右偏); 不再发送 stable 字段。
XOR覆盖功能码与全部10字节载荷。其他普通指令仍为10字节。
"""

from agv_vision.serial_protocol import STM32Protocol


class RingSTM32Protocol(STM32Protocol):
    """保留原类名，帧编码统一由公共协议完成。"""
