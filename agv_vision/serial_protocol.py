#!/usr/bin/env python3
"""
STM32 串口通信协议 - AGV底盘控制

帧格式说明:

=== 指令帧 (上位机 → STM32) ===

普通指令帧 (固定10字节):
  [0x39] [功能码] [载荷6字节] [XOR校验] [0xFF]
   帧头    1B       6B         1B      帧尾

视觉数据帧 (0x31/0x33, 固定14字节):
  [0x39] [功能码] [10字节载荷] [XOR校验] [0xFF]
  0x31: offset_x(int16) + offset_y(int16) + ring_id(uint16) + yaw(float32)
  0x33: x(int16) + y(int16) + target_index(uint16, 0=未配置) + yaw(float32)
  全部小端序；XOR覆盖功能码和全部10字节载荷。

二维码帧 (变长, 最大64字节):
  [0x3A] [0x81] [数据长度] [数据区] [XOR校验] [0xFF]
   帧头    固定    N字节     1B       1B      帧尾

XOR校验: 从功能码/帧类型到数据区末尾所有字节的异或和

=== 响应帧 (STM32 → 上位机) ===

移动到位:   [0x39] [0xFF] [0xFF] [0x39]
旋转到位:   [0x40] [0xFF] [0xFF] [0x40]
抓取/放置:  [0x43] [0xFF] [0xFF] [0x43]
"""

import math
import struct
import threading
import time
import serial


class STM32Protocol:
    """STM32底盘串口通信"""

    # 帧标识
    FRAME_HEAD = 0x39          # 普通指令帧头
    QR_FRAME_HEAD = 0x3A       # 二维码帧头
    FRAME_TAIL = 0xFF          # 帧尾

    # 功能码
    # CMD_SERVO = 0x41
    CMD_SELECT_RING = 0x42
    CMD_MOVE_ABS = 0x21
    CMD_MOVE_REL = 0x22
    CMD_CIRCLE_CENTRE = 0x31
    CMD_POS_CALI = 0x32
    CMD_RAWDATA = 0x33
    CMD_CLEAR_GYRO = 0x51
    CMD_ROTATE = 0x61
    CMD_CRANE_EXECUTE = 0x44
    CMD_LED = 0x71
    CMD_QRCODE = 0x81          # 二维码专用功能码

    # 接收响应
    RESP_MOVE_DONE = bytes([0x39, 0xFF, 0xFF, 0x39])
    RESP_ROTATE_DONE = bytes([0x40, 0xFF, 0xFF, 0x40])
    RESP_CRANE_DONE = bytes([0x43, 0xFF, 0xFF, 0x43])

    def __init__(self, port='/dev/ttyUSB0', baud=115200, timeout=0.1):
        """
        :param port: 串口设备路径
        :param baud: 波特率
        :param timeout: 读取超时(秒)
        """
        self.port = port
        self.baud = baud
        self.timeout = timeout

        self._serial = None
        self._connected = False
        self._lock = threading.Lock()

        # 接收线程
        self._rx_thread = None
        self._rx_running = False

        # 状态标志
        self.is_car_reached = False
        self.is_rotate_reached = False
        self.is_crane_done = False

        # 回调
        self.on_car_reached = None
        self.on_rotate_reached = None
        self.on_crane_done = None
        # 每收到一帧下位机数据都回调: f(name, raw_bytes)
        #   name: 'car_reached' / 'rotate_reached' / 'crane_done' / 'unknown'
        self.on_rx_data = None

    def connect(self):
        """连接串口"""
        try:
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baud,
                timeout=self.timeout,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
            )
            self._connected = True
            self._start_rx_thread()
            return True
        except serial.SerialException as e:
            print(f"[串口] 连接失败: {e}")
            self._connected = False
            return False

    def disconnect(self):
        """断开串口"""
        self._rx_running = False
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=1.0)
        if self._serial and self._serial.is_open:
            self._serial.close()
        self._connected = False

    @property
    def is_connected(self):
        return self._connected and self._serial and self._serial.is_open

    @staticmethod
    def _calc_xor(data_bytes):
        """异或校验: 所有字节异或"""
        csum = 0
        for b in data_bytes:
            csum ^= b
        return csum & 0xFF

    def _start_rx_thread(self):
        """启动接收线程"""
        self._rx_running = True
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()

    def _notify_rx(self, name, raw):
        """
        上报收到的下位机数据 (每帧都上报, 供调用方记录/转发)

        :param name: 'car_reached' / 'rotate_reached' / 'crane_done' / 'unknown'
        :param raw: 原始字节, 如 bytearray
        """
        if self.on_rx_data:
            self.on_rx_data(name, bytes(raw))

    def _rx_loop(self):
        """接收循环 - 解析STM32回传数据"""
        buffer = bytearray()
        while self._rx_running and self.is_connected:
            try:
                data = self._serial.read(1)
                if not data:
                    continue
                buffer.extend(data)

                # 保持缓冲区不超过合理大小 (被丢弃的字节按未知数据上报)
                if len(buffer) > 64:
                    self._notify_rx('unknown', buffer[:-16])
                    buffer = buffer[-16:]

                # 检查移动到位响应
                if len(buffer) >= 4:
                    if buffer[-4:] == bytearray(self.RESP_MOVE_DONE):
                        self._notify_rx('car_reached', buffer[-4:])
                        self.is_car_reached = True
                        if self.on_car_reached:
                            self.on_car_reached()
                        buffer.clear()
                        continue

                    if buffer[-4:] == bytearray(self.RESP_ROTATE_DONE):
                        self._notify_rx('rotate_reached', buffer[-4:])
                        self.is_rotate_reached = True
                        if self.on_rotate_reached:
                            self.on_rotate_reached()
                        buffer.clear()
                        continue

                    if buffer[-4:] == bytearray(self.RESP_CRANE_DONE):
                        self._notify_rx('crane_done', buffer[-4:])
                        self.is_crane_done = True
                        if self.on_crane_done:
                            self.on_crane_done()
                        buffer.clear()
                        continue

            except serial.SerialException:
                self._connected = False
                break
            except Exception:
                continue

    def _send_frame(self, func_code, payload_bytes):
        """发送带XOR的指令帧；0x31/0x33为14字节，其余普通指令10字节。"""
        if not self.is_connected:
            return False
        payload_len = 10 if func_code in (self.CMD_CIRCLE_CENTRE, self.CMD_RAWDATA) else 6
        if len(payload_bytes) > payload_len:
            raise ValueError('payload exceeds command frame size')
        payload = bytes(payload_bytes).ljust(payload_len, b'\x00')
        frame = bytearray(payload_len + 4)
        frame[0] = self.FRAME_HEAD
        frame[1] = func_code
        frame[2:2 + payload_len] = payload
        frame[-2] = self._calc_xor(frame[1:-2])
        frame[-1] = self.FRAME_TAIL
        with self._lock:
            try:
                self._serial.write(frame)
                self._serial.flush()
                return True
            except serial.SerialException as e:
                print(f"[串口] 发送失败: {e}")
                self._connected = False
                return False

    def _send_raw(self, data):
        """
        发送原始数据 (不经过帧封装, 仅保留作兼容)

        :param data: bytes 数据
        """
        if not self.is_connected:
            return False
        with self._lock:
            try:
                self._serial.write(data)
                self._serial.flush()
                return True
            except serial.SerialException as e:
                print(f"[串口] 发送原始数据失败: {e}")
                self._connected = False
                return False

    # ========== 高层指令接口 ==========

    def car_move_abs(self, x_mm, y_mm, time_ds=50):
        """
        绝对坐标移动

        :param x_mm: X方向目标(mm), int16
        :param y_mm: Y方向目标(mm), int16
        :param time_ds: 运动时间(分秒, 0-255)
        """
        self.is_car_reached = False
        payload = struct.pack('<hh', int(x_mm), int(y_mm))
        payload += bytes([time_ds & 0xFF, 0x00])
        return self._send_frame(self.CMD_MOVE_ABS, payload)

    def car_move_rel(self, x_mm, y_mm, time_ds=50):
        """
        相对坐标移动

        :param x_mm: X方向位移(mm), int16
        :param y_mm: Y方向位移(mm), int16
        :param time_ds: 运动时间(分秒)
        """
        self.is_car_reached = False
        payload = struct.pack('<hh', int(x_mm), int(y_mm))
        payload += bytes([time_ds & 0xFF, 0x00])
        return self._send_frame(self.CMD_MOVE_REL, payload)

    def circle_centre_send(self, offset_x, offset_y, ring_id=0, yaw_angle=0.0):
        """发送14字节0x31: XY(int16 LE) + 环号(uint16 LE) + yaw(float32 LE)。

        yaw单位为度，保留小数；原stable字段已移除。
        ring_id=0表示未指定，1/2/3为目标环号。
        """
        if not math.isfinite(yaw_angle):
            raise ValueError('yaw_angle must be finite')
        payload = struct.pack('<hhHf', int(offset_x), int(offset_y), int(ring_id), yaw_angle)
        return self._send_frame(self.CMD_CIRCLE_CENTRE, payload)

    def rawdata_send(self, x_mm, y_mm, target_index=0, yaw_angle=0.0):
        """发送14字节0x33: XY(int16 LE) + 转盘索引(uint16 LE) + yaw(float32 LE)。

        target_index为0/1/2/3，0表示未配置；不接受Z深度。
        yaw单位为度，保留小数；XOR覆盖功能码与全部10字节载荷。
        """
        if target_index not in (0, 1, 2, 3):
            raise ValueError('target_index must be 0, 1, 2 or 3; Z depth is not sent')
        if not math.isfinite(yaw_angle):
            raise ValueError('yaw_angle must be finite')
        payload = struct.pack('<hhHf', int(x_mm), int(y_mm), int(target_index), yaw_angle)
        return self._send_frame(self.CMD_RAWDATA, payload)

    def select_ring(self, ring_pos):
        """
        选择目标环位 (告知STM32放置/抓取哪个环)

        :param ring_pos: 环位编号 1/2/3
        """
        payload = bytes([ring_pos & 0xFF])
        payload += bytes(5)
        return self._send_frame(self.CMD_SELECT_RING, payload)

    def start_pos_cali(self, enable=True, direction=0):
        """
        启动/停止位置校准

        :param enable: True启动, False停止
        :param direction: 校准方向 (0-3)
        """
        payload = bytes([
            0x01 if enable else 0x00,
            direction & 0xFF,
            0x00, 0x00, 0x00, 0x00
        ])
        return self._send_frame(self.CMD_POS_CALI, payload)

    def clear_gyro_error(self, state=1):
        """清除陀螺仪误差"""
        payload = bytes([state & 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00])
        return self._send_frame(self.CMD_CLEAR_GYRO, payload)

    def car_rotate(self, angle_deg, speed=50):
        """
        车体旋转

        :param angle_deg: 旋转角度(度), int16
        :param speed: 旋转速度 (0-255)
        """
        self.is_rotate_reached = False
        payload = struct.pack('<h', int(angle_deg))
        payload += bytes([speed & 0xFF, 0x00, 0x00, 0x00])
        return self._send_frame(self.CMD_ROTATE, payload)

    def led_control(self, on=True):
        """LED开关"""
        payload = bytes([0x01 if on else 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
        return self._send_frame(self.CMD_LED, payload)

    def crane_execute(self, action, slot=0):
        """
        发送指令触发STM32执行塔吊抓取/放置动作

        微调完成后调用, STM32收到后执行夹爪+升降动作。
        动作完成后回传 0x43 响应。

        :param action: 0=放置(张开夹爪放下), 1=抓取(闭合夹爪提起)
        :param slot: 车上物料盘槽号1/2/3; 默认0保留原有不指定槽位的调用
        载荷: [action, slot, 0, 0, 0, 0]。
        """
        if slot not in (0, 1, 2, 3):
            raise ValueError('slot must be 0, 1, 2 or 3')
        self.is_crane_done = False
        payload = bytes([action & 0xFF, slot])
        payload += bytes(4)
        return self._send_frame(self.CMD_CRANE_EXECUTE, payload)

    def car_move_to_zone(self, zone_id):
        """
        根据区域索引导航到地图指定位置

        区域编号:
          0 = 起点
          1 = 二维码区
          2 = 原料区(转盘)
          3 = 粗加工区
          4 = 暂存区

        STM32 根据区域编号查表, 自行映射实际地图坐标。
        :param zone_id: 区域编号 0-4
        """
        self.is_car_reached = False
        # 区域编号直接作为载荷发送, STM32 查表映射坐标
        payload = bytes([zone_id & 0xFF])
        payload += bytes(5)
        return self._send_frame(self.CMD_MOVE_ABS, payload)

    def servo_move(self, servo_id, angle):
        """
        舵机控制

        :param servo_id: 舵机编号 (1-4)
        :param angle: 角度 (float, 精度0.1度)
        """
        angle_int = int(angle * 10)
        payload = bytes([servo_id & 0xFF])
        payload += struct.pack('<H', angle_int)
        payload += bytes([0x00, 0x00, 0x00])
        return self._send_frame(self.CMD_SERVO, payload)

    def send_qrcode(self, text):
        """
        发送二维码任务码到STM32屏幕显示

        使用独立的二维码帧格式:
          [0x3A] [0x81] [数据长度] [数据区] [XOR] [0xFF]

        :param text: 二维码原始字符串, 例如 "452+321+254+312"
        """
        if not self.is_connected:
            return False

        data_bytes = text.encode('ascii', errors='ignore')
        data_len = len(data_bytes)

        if data_len > 60:
            print(f"[串口] 二维码数据过长 ({data_len}), 截断到60字节")
            data_bytes = data_bytes[:60]
            data_len = 60

        # 构造二维码帧
        frame = bytearray(5 + data_len)  # 头 + 功能码 + 长度 + 数据 + XOR + 尾
        frame[0] = self.QR_FRAME_HEAD    # 0x3A
        frame[1] = self.CMD_QRCODE       # 0x81
        frame[2] = data_len & 0xFF       # 数据长度
        frame[3:3 + data_len] = data_bytes  # 数据区
        xor_data = frame[1:3 + data_len]  # 功能码 + 长度 + 数据
        frame[3 + data_len] = self._calc_xor(xor_data)  # XOR校验
        frame[4 + data_len] = self.FRAME_TAIL  # 0xFF

        with self._lock:
            try:
                self._serial.write(frame)
                self._serial.flush()
                return True
            except serial.SerialException as e:
                print(f"[串口] 发送二维码数据失败: {e}")
                self._connected = False
                return False

    def wait_for_car(self, timeout=10.0):#无用api
        """阻塞等待移动到位"""
        start = time.time()
        while not self.is_car_reached:
            if time.time() - start > timeout:
                return False
            time.sleep(0.01)
        return True

    def wait_for_rotate(self, timeout=10.0):
        """阻塞等待旋转到位"""
        start = time.time()
        while not self.is_rotate_reached:
            if time.time() - start > timeout:
                return False
            time.sleep(0.01)
        return True

    def wait_for_crane(self, timeout=10.0):
        """阻塞等待抓取/放置完毕"""
        start = time.time()
        while not self.is_crane_done:
            if time.time() - start > timeout:
                return False
            time.sleep(0.01)
        return True