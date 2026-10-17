"""圆环测试脚本的串口协议: 0x31 使用 float32 偏航角, 共13字节。

[0x39][0x31][ox:int16 LE][oy:int16 LE][ring_id:uint8][yaw:float32 LE][XOR][0xFF]
偏航角单位为度, 直接传检测值 (正=右偏); 不再发送 stable 字段。
XOR 覆盖功能码与全部9字节载荷。其他指令沿用 STM32Protocol 的10字节帧。
"""

import struct

from agv_vision.serial_protocol import STM32Protocol


class RingSTM32Protocol(STM32Protocol):
    """仅为圆环测试扩展0x31, 避免改变其他脚本的协议。"""

    def circle_centre_send(self, offset_x, offset_y, ring_id=0, yaw_angle=0.0):
        """发送圆心偏移(mm)、环号和偏航角(度), 保留角度小数。"""
        payload = struct.pack('<hhBf', int(offset_x), int(offset_y),
                              int(ring_id) & 0xFF, yaw_angle)
        body = bytes([self.CMD_CIRCLE_CENTRE]) + payload
        frame = (bytes([self.FRAME_HEAD]) + body
                 + bytes([self._calc_xor(body), self.FRAME_TAIL]))
        return self._send_raw(frame)
