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

二维码任务码帧 (数据15字节，总长20字节):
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
from agv_vision.task_code import parse_task_code
from agv_vision.imu_serial import encode_imu_pose
from agv_vision.mcu_heartbeat import McuStatusMonitor, decode_heartbeat
from agv_vision.ring_shift_protocol import (RingShiftProtocolMixin, encode_ring_shift, decode_ring_shift_status)


class STM32Protocol(RingShiftProtocolMixin):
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
    CMD_RING_SHIFT = 0x23
    RESP_RING_SHIFT_STATUS = 0x24
    RESP_MCU_HEARTBEAT = 0x25
    CMD_CIRCLE_CENTRE = 0x31
    CMD_POS_CALI = 0x32
    CMD_RAWDATA = 0x33
    CMD_CLEAR_GYRO = 0x51
    CMD_ROTATE = 0x61
    CMD_IMU_POSE = 0x66
    CMD_CRANE_EXECUTE = 0x44
    CMD_FORCE_START = 0x46
    CMD_LED = 0x71
    CMD_QRCODE = 0x81          # 二维码专用功能码

    # 接收响应
    RESP_MOVE_DONE = bytes([0x39, 0xFF, 0xFF, 0x39])
    RESP_ROTATE_DONE = bytes([0x40, 0xFF, 0xFF, 0x40])
    RESP_CRANE_DONE = bytes([0x43, 0xFF, 0xFF, 0x43])
    RESP_SCREEN_START = bytes([0x45, 0xFF, 0xFF, 0x45])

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
        self.is_screen_start = False

        # 回调
        self.on_car_reached = None
        self.on_rotate_reached = None
        self.on_crane_done = None
        self.on_screen_start = None
        self.on_ring_shift_status = None
        self.on_mcu_heartbeat = None
        self.last_mcu_heartbeat = None
        self.init_ring_shift()
        self.mcu_status_monitor = McuStatusMonitor()
        # 每收到一帧下位机数据都回调: f(name, raw_bytes)
        #   name: 'car_reached' / 'rotate_reached' / 'crane_done' / 'unknown'
        self.on_rx_data = None

    def connect(self):
        """连接串口"""
        if self.is_connected:
            return True
        self.disconnect()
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
        self.ring_shift_channel.link_changed()
        self.mcu_status_monitor.disconnect()
        self.last_mcu_heartbeat = None
        self.is_screen_start = False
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

    def _parse_rx_buffer(self, buffer):
        responses = ((self.RESP_MOVE_DONE, 'is_car_reached', 'car_reached', 'on_car_reached'),
                     (self.RESP_ROTATE_DONE, 'is_rotate_reached', 'rotate_reached', 'on_rotate_reached'),
                     (self.RESP_CRANE_DONE, 'is_crane_done', 'crane_done', 'on_crane_done'),
                     (self.RESP_SCREEN_START, 'is_screen_start', 'screen_start', 'on_screen_start'))
        while buffer:
            if buffer[0] == 0x39 and len(buffer) < 2:
                return
            if len(buffer) >= 2 and buffer[0] == 0x39 and buffer[1] in (0x24,0x25):
                if len(buffer) < 10:
                    return
                frame = bytes(buffer[:10])
                del buffer[:10]
                if frame[1] == 0x25:
                    try:
                        heartbeat = decode_heartbeat(frame)
                    except ValueError:
                        self._notify_rx('unknown', frame)
                        continue
                    self.last_mcu_heartbeat = heartbeat
                    self.mcu_status_monitor.observe(heartbeat, link_session=self.ring_shift_session)
                    self._notify_rx('mcu_heartbeat', frame)
                    if self.on_mcu_heartbeat:
                        self.on_mcu_heartbeat(heartbeat)
                    continue
                try:
                    status = decode_ring_shift_status(frame)
                except ValueError:
                    self._notify_rx('unknown', frame)
                    continue
                self.ring_shift_channel.push(status, stamp_ns=time.time_ns())
                self._notify_rx('ring_shift_status', frame)
                if self.on_ring_shift_status:
                    self.on_ring_shift_status(status)
                continue
            prefix = bytes(buffer[:4])
            matched = False
            for response, flag, name, callback in responses:
                if response.startswith(prefix):
                    matched = True
                    if len(buffer) < 4:
                        return
                    del buffer[:4]
                    setattr(self, flag, True)
                    self._notify_rx(name, response)
                    handler = getattr(self, callback)
                    if handler:
                        handler()
                    break
            if not matched:
                self._notify_rx('unknown', bytes(buffer[:1]))
                del buffer[:1]

    def _rx_loop(self):
        """固定长度解析0x24/0x25；payload中的0xFF不是帧边界。"""
        buffer = bytearray()
        while self._rx_running and self.is_connected:
            try:
                data = self._serial.read(1)
                if not data:
                    partial_response = any(frame.startswith(bytes(buffer)) for frame in (
                        self.RESP_MOVE_DONE, self.RESP_ROTATE_DONE, self.RESP_CRANE_DONE, self.RESP_SCREEN_START))
                    if buffer and not (partial_response or (buffer[0] == 0x39 and
                                       (len(buffer) == 1 or buffer[1] in (0x24,0x25)))):
                        self._notify_rx('unknown', buffer)
                        buffer.clear()
                    continue
                buffer.extend(data)
                self._parse_rx_buffer(buffer)
            except serial.SerialException:
                self._connected = False
                self.ring_shift_channel.link_changed()
                break
            except Exception:
                continue

    def _send_frame(self, func_code, payload_bytes, *, require_full_write=False):
        """发送带XOR的指令帧；0x31/0x33为14字节，其余普通指令10字节。"""
        if not self.is_connected:
            return False
        if func_code in (self.CMD_CIRCLE_CENTRE, self.CMD_RAWDATA) and self.ring_shift_channel.block_visual:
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
                written = self._serial.write(frame)
                if require_full_write and written != len(frame):
                    self._connected = False
                    return False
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

    def imu_pose_send(self, x_mm, y_mm, yaw_cdeg):
        """0x66：x/y毫米，yaw为0.01度；三个int16，小端序。"""
        return self._send_frame(self.CMD_IMU_POSE, encode_imu_pose(x_mm, y_mm, yaw_cdeg),
                                require_full_write=True)

    def force_start(self):
        """0x46：请求下位机开启本轮任务；固件须实现该新指令。"""
        return self._send_frame(self.CMD_FORCE_START, b'\x01', require_full_write=True)

    @staticmethod
    def _int_field(value, minimum, maximum, name):
        try:
            result = int(value)
        except (TypeError, ValueError, OverflowError) as error:
            raise ValueError(f'{name} must be an integer in {minimum}..{maximum}') from error
        if isinstance(value, bool) or value != result or not minimum <= result <= maximum:
            raise ValueError(f'{name} must be an integer in {minimum}..{maximum}')
        return result

    @staticmethod
    def _mm_field(value, name):
        try:
            if not math.isfinite(value):
                raise ValueError('nonfinite coordinate')
            result = int(value)
        except (TypeError, ValueError, OverflowError) as error:
            raise ValueError(f'{name} must be a finite int16 coordinate') from error
        if not -32768 <= result <= 32767:
            raise ValueError(f'{name} must fit int16')
        return result

    def car_move_abs(self, x_mm, y_mm, time_ds=50):
        """旧坐标版0x21已停用；当前STM32将0x21载荷首字节解释为区域编号。"""
        raise ValueError('0x21 accepts a zone ID only; use car_move_to_zone(0..4)')

    def car_move_rel(self, x_mm, y_mm, time_ds=50):
        """0x22：相对XY(int16 mm) + 时间(uint8，0.1秒)。"""
        x = self._mm_field(x_mm, 'x_mm')
        y = self._mm_field(y_mm, 'y_mm')
        duration = self._int_field(time_ds, 0, 255, 'time_ds')
        self.is_car_reached = False
        return self._send_frame(self.CMD_MOVE_REL, struct.pack('<hhBB', x, y, duration, 0))

    def ring_shift(self, dx_mm, dy_mm, time_ds, request_id):
        frame = encode_ring_shift(dx_mm, dy_mm, time_ds, request_id)
        self.ring_shift_channel.begin(frame)
        return self._send_frame(self.CMD_RING_SHIFT, frame[2:8])

    def circle_centre_send(self, offset_x, offset_y, ring_id=0, yaw_angle=0.0):
        """0x31，14字节：XY int16 + 物理环号 uint16 + yaw float32（度）。"""
        x = self._mm_field(offset_x, 'offset_x')
        y = self._mm_field(offset_y, 'offset_y')
        ring = self._int_field(ring_id, 0, 3, 'ring_id')
        if not math.isfinite(yaw_angle) or abs(yaw_angle) > 3.4028234663852886e38:
            raise ValueError('yaw_angle must be finite and fit float32')
        return self._send_frame(self.CMD_CIRCLE_CENTRE, struct.pack('<hhHf', x, y, ring, yaw_angle))

    def rawdata_send(self, x_mm, y_mm, target_index=0, yaw_angle=0.0):
        """0x33，14字节：XY int16 + 车上槽号 uint16 + yaw float32；不发送Z。"""
        x = self._mm_field(x_mm, 'x_mm')
        y = self._mm_field(y_mm, 'y_mm')
        slot = self._int_field(target_index, 0, 3, 'target_index')
        if not math.isfinite(yaw_angle) or abs(yaw_angle) > 3.4028234663852886e38:
            raise ValueError('yaw_angle must be finite and fit float32')
        return self._send_frame(self.CMD_RAWDATA, struct.pack('<hhHf', x, y, slot, yaw_angle))

    def select_ring(self, ring_pos):
        """0x42：选择物理环号1/2/3。"""
        ring = self._int_field(ring_pos, 1, 3, 'ring_pos')
        return self._send_frame(self.CMD_SELECT_RING, bytes([ring]) + bytes(5))

    def start_pos_cali(self, enable=True, direction=0):
        """0x32：bool启动标志与0..3校准方向。"""
        if not isinstance(enable, bool):
            raise ValueError('enable must be a bool')
        direction = self._int_field(direction, 0, 3, 'direction')
        return self._send_frame(self.CMD_POS_CALI, bytes([int(enable), direction]) + bytes(4))

    def clear_gyro_error(self, state=1):
        """0x51：校准状态字节。"""
        state = self._int_field(state, 0, 255, 'state')
        return self._send_frame(self.CMD_CLEAR_GYRO, bytes([state]) + bytes(5))

    def car_rotate(self, angle_deg, speed=50):
        """0x61：角度int16（度）、速度uint8。"""
        angle = self._mm_field(angle_deg, 'angle_deg')
        speed = self._int_field(speed, 0, 255, 'speed')
        self.is_rotate_reached = False
        return self._send_frame(self.CMD_ROTATE, struct.pack('<hBBBB', angle, speed, 0, 0, 0))

    def led_control(self, on=True):
        """LED开关"""
        payload = bytes([0x01 if on else 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
        return self._send_frame(self.CMD_LED, payload)

    def crane_execute(self, action, slot=0):
        """0x44：action=0放置/1抓取，slot=0保留旧行为或1/2/3车上槽号。"""
        action = self._int_field(action, 0, 1, 'action')
        slot = self._int_field(slot, 0, 3, 'slot')
        self.is_crane_done = False
        return self._send_frame(self.CMD_CRANE_EXECUTE, bytes([action, slot]) + bytes(4))

    def car_move_to_zone(self, zone_id):
        """0x21：[区域编号0..4][五字节0]，由STM32查表导航。"""
        zone = self._int_field(zone_id, 0, 4, 'zone_id')
        self.is_car_reached = False
        return self._send_frame(self.CMD_MOVE_ABS, bytes([zone]) + bytes(5))

    def servo_move(self, servo_id, angle):
        """当前协议未启用独立SERVO指令。"""
        raise NotImplementedError('SERVO opcode is not enabled in the current protocol')

    def send_qrcode(self, text):
        """
        发送二维码任务码到STM32屏幕显示

        使用独立的二维码帧格式:
          [0x3A] [0x81] [数据长度] [数据区] [XOR] [0xFF]

        :param text: 二维码原始字符串, 例如 "452+321+254+312"
        """
        parsed = parse_task_code(text)
        if parsed is None or not parsed['parse_ok']:
            raise ValueError('invalid task code: expected 4 valid three-digit groups')
        if not self.is_connected:
            return False
        data_bytes = parsed['code'].encode('ascii')
        data_len = len(data_bytes)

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