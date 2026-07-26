#!/usr/bin/env python3
"""
STM32 串口通信协议 - AGV底盘控制

帧格式 (固定9字节):
  [0x39] [功能码] [载荷6字节] [0xFF]

支持的功能码:
  0x21 - CarMove_Abs 绝对移动
  0x22 - CarMove_Rel 相对移动
  0x31 - Circle_Centre_Send 发送圆心偏移(mm, 用于微调)
  0x32 - Start/Stop位置校准
  0x33 - RawData 发送三维坐标(x,y,z mm, 物料检测用)
  0x51 - 清除陀螺仪误差
  0x61 - 车体旋转
  0x71 - LED控制
  0x41 - 舵机控制
  0x42 - Car_Turntable 车上小转盘旋转(槽位1/2/3)

接收 (4字节):
  0x39 0xFF 0xFF 0x39 → 移动到位
  0x40 0xFF 0xFF 0x40 → 旋转到位
  0x43 0xFF 0xFF 0x43 → 抓取/放置完毕 (塔吊动作完成)

特殊指令 (原始ASCII格式, 不走帧封装):
  "QR:文本内容\n" → 二维码任务码, 用于STM32屏幕显示
    上位机发送: stm32.send_qrcode("452+321+254+312")
    STM32接收: UART中断检测到 "QR:" 前缀, 提取后续内容到屏幕显示
    注意: 使用原始ASCII发送而非9字节帧, 因为字符串长度超过6字节载荷限制
"""

import struct
import threading
import time
import serial


class STM32Protocol:
    """STM32底盘串口通信"""

    # 帧标识
    FRAME_HEAD = 0x39
    FRAME_TAIL = 0xFF

    # 功能码
    CMD_SERVO = 0x41
    CMD_CAR_TURNTABLE = 0x42
    CMD_MOVE_ABS = 0x21
    CMD_MOVE_REL = 0x22
    CMD_CIRCLE_CENTRE = 0x31
    CMD_POS_CALI = 0x32
    CMD_RAWDATA = 0x33
    CMD_CLEAR_GYRO = 0x51
    CMD_ROTATE = 0x61
    CMD_LED = 0x71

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

    def _start_rx_thread(self):
        """启动接收线程"""
        self._rx_running = True
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()

    def _rx_loop(self):
        """接收循环 - 解析STM32回传数据"""
        buffer = bytearray()
        while self._rx_running and self.is_connected:
            try:
                data = self._serial.read(1)
                if not data:
                    continue
                buffer.extend(data)

                # 保持缓冲区不超过合理大小
                if len(buffer) > 64:
                    buffer = buffer[-16:]

                # 检查移动到位响应
                if len(buffer) >= 4:
                    if buffer[-4:] == bytearray(self.RESP_MOVE_DONE):
                        self.is_car_reached = True
                        if self.on_car_reached:
                            self.on_car_reached()
                        buffer.clear()
                        continue

                    if buffer[-4:] == bytearray(self.RESP_ROTATE_DONE):
                        self.is_rotate_reached = True
                        if self.on_rotate_reached:
                            self.on_rotate_reached()
                        buffer.clear()
                        continue

                    if buffer[-4:] == bytearray(self.RESP_CRANE_DONE):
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
        """
        发送9字节帧

        :param func_code: 功能码 (1字节)
        :param payload_bytes: 载荷 (6字节，不足补0)
        """
        if not self.is_connected:
            return False

        # 构造帧
        frame = bytearray(9)
        frame[0] = self.FRAME_HEAD
        frame[1] = func_code

        # 填充载荷 (最多6字节)
        payload = payload_bytes[:6]
        for i in range(6):
            if i < len(payload):
                frame[2 + i] = payload[i]
            else:
                frame[2 + i] = 0x00

        frame[8] = self.FRAME_TAIL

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
        发送原始数据 (不经过帧封装)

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

    def circle_centre_send(self, offset_x, offset_y):
        """
        发送圆心偏移量 - 用于视觉微调定位 (mm单位)

        :param offset_x: X偏移(mm, int16)
        :param offset_y: Y偏移(mm, int16)
        """
        ox = int(offset_x)
        oy = int(offset_y)
        payload = struct.pack('<hh', ox, oy)
        payload += bytes([0x00, 0x00])
        return self._send_frame(self.CMD_CIRCLE_CENTRE, payload)

    def rawdata_send(self, x_mm, y_mm, z_mm):
        """
        发送三维坐标原始数据 - 物料检测用

        载荷格式: 3×int16 LE (x, y, z), 恰好6字节填满载荷区

        :param x_mm: X坐标(mm), int16, 范围 -32768~32767
        :param y_mm: Y坐标(mm), int16
        :param z_mm: Z坐标(mm), int16 (深度/距离)
        """
        payload = struct.pack('<hhh', int(x_mm), int(y_mm), int(z_mm))
        return self._send_frame(self.CMD_RAWDATA, payload)

    def car_turntable_rotate(self, position):
        """
        旋转车上小转盘到指定槽位

        :param position: 槽位编号 1/2/3
        """
        payload = bytes([position & 0xFF])
        payload += bytes(5)
        return self._send_frame(self.CMD_CAR_TURNTABLE, payload)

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

        以原始ASCII格式发送, 格式: "QR:文本内容\n"
        STM32的UART接收中断检测到 "QR:" 前缀后提取内容显示在屏幕上。

        :param text: 二维码原始字符串, 例如 "452+321+254+312"
        """
        data = f'QR:{text}\n'.encode('ascii', errors='ignore')
        return self._send_raw(data)

    def wait_for_car(self, timeout=10.0):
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

    def reset_crane_done(self):
        """重置塔吊完成标志 (在开始抓取/放置动作前调用)"""
        self.is_crane_done = False

    def wait_for_crane(self, timeout=10.0):
        """阻塞等待抓取/放置完毕"""
        start = time.time()
        while not self.is_crane_done:
            if time.time() - start > timeout:
                return False
            time.sleep(0.01)
        return True