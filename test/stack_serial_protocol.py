"""码垛0x33: XY(int16 LE) + 圆盘目标索引(uint16 LE) + yaw(float32 LE), 共14字节。

[0x39][0x33][x:2B][y:2B][target_index:2B][yaw:4B][XOR][0xFF]
target_index为当前待放颜色对应的车上圆盘槽号1/2/3, 原Z字段不再发送深度。
yaw单位为度, 正=右偏。XOR覆盖功能码和全部10字节载荷。
其他指令继承原协议, 不改变圆环脚本/ROS桥接的0x33格式。
"""

import math
import struct

from agv_vision.serial_protocol import STM32Protocol


class StackSTM32Protocol(STM32Protocol):
    def rawdata_send(self, x_mm, y_mm, target_index, yaw_angle=0.0):
        """发送XY(mm)、圆盘目标槽号1/2/3和车体偏航角(度)。"""
        if target_index not in (1, 2, 3):
            raise ValueError('target_index must be 1, 2 or 3')
        if not math.isfinite(yaw_angle):
            raise ValueError('yaw_angle must be finite')
        payload = struct.pack('<hhHf', int(x_mm), int(y_mm), int(target_index), yaw_angle)
        body = bytes([self.CMD_RAWDATA]) + payload
        frame = (bytes([self.FRAME_HEAD]) + body
                 + bytes([self._calc_xor(body), self.FRAME_TAIL]))
        return self._send_raw(frame)
