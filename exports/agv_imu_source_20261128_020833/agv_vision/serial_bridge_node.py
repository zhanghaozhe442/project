#!/usr/bin/env python3
"""
串口通信桥接节点 - 连接视觉节点与STM32底盘

订阅视觉检测结果，转换为串口指令发送给STM32:
  - /serial_bridge/cmd → 通用指令接口 (含RAWDATA平面坐标和转盘索引)

同时提供STM32状态反馈到ROS话题。

CIRCLE_CENTRE由task_manager在微调阶段显式发送，本节点不自动发送。
"""

import sys
import json
import uuid
from dataclasses import asdict
import time
from pathlib import Path

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from sensor_msgs.msg import Image

from agv_vision.serial_protocol import STM32Protocol
from agv_vision.imu_serial import ImuSerialMixin
from agv_vision.mcu_heartbeat import McuStartupGate, McuStatusMonitor, HEARTBEAT_DEFAULTS
from agv_vision.screen_start import ScreenStartGate, SCREEN_START_DEFAULTS, screen_start_qos


class SerialBridgeNode(ImuSerialMixin, Node):
    """STM32串口桥接ROS2节点"""

    def __init__(self):
        super().__init__('serial_bridge_node')

        # 参数
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('auto_connect', True)
        for name, default in {**HEARTBEAT_DEFAULTS, **SCREEN_START_DEFAULTS}.items():
            self.declare_parameter(name, default)
        self.startup_gate = McuStartupGate(
            self.get_parameter('require_mcu_heartbeat').value,
            self.get_parameter('mcu_heartbeat_timeout_sec').value,
            self.get_parameter('mcu_ready_confirm_count').value)
        self.mcu_status_monitor = McuStatusMonitor(self.startup_gate.timeout)
        self.screen_start_gate = ScreenStartGate(self.get_parameter('require_screen_start').value)
        self._heartbeat_instance = uuid.uuid4().hex
        self._mcu_was_connected = False
        self._manual_start_pending = False
        self._task_phase = None
        self._task_status_at = float('-inf')

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value
        auto_conn = self.get_parameter('auto_connect').value

        # 串口协议
        self.stm32 = STM32Protocol(port=port, baud=baud)

        # 设置回调
        self.stm32.on_car_reached = self._on_car_reached
        self.stm32.on_rotate_reached = self._on_rotate_reached
        self.stm32.on_crane_done = self._on_crane_done
        self.stm32.on_ring_shift_status = self._on_ring_shift_status
        self.stm32.on_mcu_heartbeat = self._on_mcu_heartbeat
        self.stm32.on_screen_start = self._on_screen_start
        self.stm32.on_rx_data = self._on_rx_data

        # 订阅（放大队列，避免 QRCODE×10 + MOVE_ABS×10 连发时丢包）
        self.sub_cmd = self.create_subscription(
            String, '/serial_bridge/cmd', self.cmd_callback, 100
        )

        # 发布
        self.pub_status = self.create_publisher(String, '/serial_bridge/status', 10)
        self.pub_car_reached = self.create_publisher(Bool, '/serial_bridge/car_reached', 10)
        self.pub_rotate_reached = self.create_publisher(Bool, '/serial_bridge/rotate_reached', 10)
        self.pub_crane_done = self.create_publisher(Bool, '/serial_bridge/crane_done', 10)
        self.pub_rx = self.create_publisher(String, '/serial_bridge/rx', 20)
        self.pub_ring_shift_status = self.create_publisher(String, '/serial_bridge/ring_shift_status', 20)
        self.pub_mcu_heartbeat = self.create_publisher(String, '/serial_bridge/mcu_heartbeat', 10)
        self.pub_mcu_ready = self.create_publisher(Bool, '/serial_bridge/mcu_ready', 10)
        self.pub_mcu_state = self.create_publisher(String, '/serial_bridge/mcu_state', 10)
        self.pub_screen_start = self.create_publisher(
            String, '/serial_bridge/screen_start', screen_start_qos())
        self.sub_manual_start = self.create_subscription(
            Bool, '/task/manual_start', self._manual_start_callback, 10)
        self.sub_force_start = self.create_subscription(
            Bool, '/task/force_start', self._force_start_callback, 10)
        self.sub_task_status = self.create_subscription(
            String, '/task/status', self._task_status_callback, 10)
        self.pub_start_status = self.create_publisher(
            String, '/serial_bridge/start_status', screen_start_qos())

        self._init_imu_forwarding()

        # 状态发布定时器
        self.status_timer = self.create_timer(0.5, self.status_timer_callback)

        # 自动连接
        if auto_conn:
            self._connect()

        self.get_logger().info(
            f'串口桥接节点启动 (端口={port}, 波特率={baud})'
        )

    def _connect(self):
        """连接串口"""
        already = self.stm32.is_connected
        if self.stm32.connect():
            if not already:
                self.get_logger().info(f'串口已连接: {self.stm32.port}')
            status = String()
            status.data = 'connected'
            self.pub_status.publish(status)
        else:
            self.get_logger().error(f'串口连接失败: {self.stm32.port}')

    def cmd_callback(self, msg):
        """
        通用指令接口 - 通过字符串发送各种指令

        格式:
          "MOVE_ABS zone_id" - 导航到区域0..4，载荷其余五字节补0
          "MOVE_REL x y time" - 相对移动
          "ROTATE angle speed" - 旋转
          "LED on/off" - LED
          "CLEAR_GYRO" - 清除陀螺仪
          "POS_CALI enable direction" - 位置校准
          "RAWDATA x y [target_index [yaw]]" - 平面坐标/转盘索引，未配置填0
          "CRANE_EXECUTE action [slot]" - 抓取/放置及可选车上槽号
          "CONNECT" / "DISCONNECT" - 串口连接
          "FORCE_START" - 下发0x46并放行本轮状态机
          "CIRCLE_CENTRE ox oy [ring_id [yaw]]" - 偏移mm、物理环号、偏航角度
        """
        parts = msg.data.strip().split()
        if not parts:
            return

        cmd = parts[0].upper()
        expected = {
            'MOVE_ABS': (2,), 'MOVE_REL': (4,), 'ROTATE': (3,),
            'RING_SHIFT': (5,), 'RING_SHIFT_RESUME': (2,), 'RING_SHIFT_RECOVER': (1,),
            'SELECT_RING': (2,), 'LED': (1, 2), 'CLEAR_GYRO': (1,),
            'POS_CALI': (3,), 'CIRCLE_CENTRE': (3, 4, 5), 'RAWDATA': (3, 4, 5),
            'CRANE_EXECUTE': (2, 3), 'QRCODE': (2,), 'CONNECT': (1,), 'DISCONNECT': (1,),
            'FORCE_START': (1,),
        }
        if cmd not in expected:
            self.get_logger().warn(f'未知指令: {msg.data}')
            return
        if len(parts) not in expected[cmd]:
            self.get_logger().error(f'指令参数数量错误: {msg.data}')
            return

        if cmd == 'FORCE_START':
            self._force_start_callback(Bool(data=True))
            return

        screen_gate = getattr(self, 'screen_start_gate', None)
        if screen_gate is not None and cmd not in ('CONNECT', 'DISCONNECT', 'RING_SHIFT_RECOVER'):
            if (not self.stm32.is_connected or
                    (screen_gate.epoch is not None and screen_gate.epoch !=
                     (self._heartbeat_instance, self.stm32.ring_shift_session))):
                screen_gate.disconnect()
            if not screen_gate.ready():
                self.get_logger().warn('指令等待屏幕启动: ' + cmd + '; ' + screen_gate.reason)
                return
        gate = getattr(self, 'startup_gate', None)
        if gate is not None and cmd not in ('CONNECT', 'DISCONNECT', 'RING_SHIFT_RECOVER'):
            # 连接快速断开/重连也必须等新会话心跳，不能借用上次连接的在线期限。
            if (not self.stm32.is_connected or
                    (gate.epoch is not None and gate.epoch[:2] !=
                     (self._heartbeat_instance, self.stm32.ring_shift_session))):
                gate.disconnect()
            if not gate.try_start() or not gate.can_run():
                self.get_logger().warn('指令等待MCU就绪心跳: ' + cmd + '; ' + gate.reason)
                return

        if screen_gate is not None and cmd not in ('CONNECT', 'DISCONNECT', 'RING_SHIFT_RECOVER'):
            if not screen_gate.try_start():
                return

        try:
            if cmd == 'MOVE_ABS' and len(parts) >= 2:
                zone_id = int(parts[1])
                self.stm32.car_move_to_zone(zone_id)
                self.get_logger().info(f'导航到区域: {zone_id}')

            elif cmd == 'MOVE_REL' and len(parts) >= 4:
                x, y, t = int(parts[1]), int(parts[2]), int(parts[3])
                self.stm32.car_move_rel(x, y, t)
                self.get_logger().info(f'相对移动: ({x}, {y}) 时间={t}')

            elif cmd == 'RING_SHIFT':
                dx, dy = float(parts[1]), float(parts[2])
                self.stm32.ring_shift(dx, dy, int(parts[3]), int(parts[4]))
                self.get_logger().info(f'RING_SHIFT fieldXY=({dx},{dy}) time={parts[3]} request={parts[4]}')

            elif cmd == 'RING_SHIFT_RESUME':
                if not self.stm32.release_ring_shift(int(parts[1])):
                    raise ValueError('RING_SHIFT_RESUME requires matching DONE')

            elif cmd == 'RING_SHIFT_RECOVER':
                self.stm32.ring_shift_channel.recover()
                self.get_logger().warn('operator confirmed ring shift recovery; old commands cleared')

            elif cmd == 'ROTATE' and len(parts) >= 3:
                angle, speed = int(parts[1]), int(parts[2])
                self.stm32.car_rotate(angle, speed)
                self.get_logger().info(f'旋转: {angle}度 速度={speed}')

            # elif cmd == 'SERVO' and len(parts) >= 3:
            #     servo_id, angle = int(parts[1]), float(parts[2])
            #     self.stm32.servo_move(servo_id, angle)
            #     self.get_logger().info(f'舵机{servo_id}: {angle}度')

            elif cmd == 'SELECT_RING' and len(parts) >= 2:
                ring_pos = int(parts[1])
                self.stm32.select_ring(ring_pos)
                self.get_logger().info(f'选择环位: {ring_pos}')

            elif cmd == 'LED':
                if len(parts) > 1 and parts[1].lower() not in ('on', 'off'):
                    raise ValueError('LED expects on/off')
                state = parts[1].lower() == 'on' if len(parts) > 1 else True
                self.stm32.led_control(state)

            elif cmd == 'CLEAR_GYRO':
                self.stm32.clear_gyro_error()
                self.get_logger().info('清除陀螺仪误差')

            elif cmd == 'POS_CALI' and len(parts) >= 3:
                if parts[1].lower() not in ('true', 'false'):
                    raise ValueError('POS_CALI expects true/false')
                enable = parts[1].lower() == 'true'
                direction = int(parts[2])
                self.stm32.start_pos_cali(enable, direction)

            elif cmd == 'CIRCLE_CENTRE' and len(parts) >= 3:
                ox, oy = float(parts[1]), float(parts[2])
                ring_id = int(parts[3]) if len(parts) >= 4 else 0
                yaw = float(parts[4]) if len(parts) >= 5 else 0.0
                self.stm32.circle_centre_send(ox, oy, ring_id, yaw_angle=yaw)
                self.get_logger().info(
                    f'发送圆心偏移(mm): ({ox:.1f}, {oy:.1f}) '
                    f'环={ring_id} yaw={yaw}deg'
                )

            elif cmd == 'RAWDATA' and len(parts) >= 3:
                x, y = int(float(parts[1])), int(float(parts[2]))
                target_index = int(parts[3]) if len(parts) >= 4 else 0
                yaw = float(parts[4]) if len(parts) >= 5 else 0.0
                self.stm32.rawdata_send(x, y, target_index=target_index, yaw_angle=yaw)
                self.get_logger().info(f'发送RAWDATA XY(mm): ({x}, {y}) target_index={target_index} yaw={yaw}deg')

            elif cmd == 'CRANE_EXECUTE' and len(parts) >= 2:
                action = int(parts[1])
                slot = int(parts[2]) if len(parts) == 3 else 0
                self.stm32.crane_execute(action, slot=slot)
                self.get_logger().info(f'触发塔吊动作: {"放置" if action == 0 else "抓取"}')

            elif cmd == 'QRCODE' and len(parts) >= 2:
                qr_text = parts[1]
                self.stm32.send_qrcode(qr_text)
                self.get_logger().info(f'发送二维码任务码: {qr_text}')
                time.sleep(0.015)

            elif cmd == 'CONNECT':
                self._connect()

            elif cmd == 'DISCONNECT':
                self.stm32.disconnect()
                self.get_logger().info('串口已断开')

            else:
                self.get_logger().warn(f'未知指令: {msg.data}')

        except (ValueError, IndexError, OverflowError, RuntimeError) as e:
            self.get_logger().error(f'指令解析错误: {e}, 原始: {msg.data}')

    def status_timer_callback(self):
        """定时发布串口状态"""
        connected = bool(self.stm32.is_connected)
        if getattr(self, '_mcu_was_connected', False) and not connected:
            self.startup_gate.disconnect()
        if not connected:
            self.mcu_status_monitor.disconnect()
        screen_gate = getattr(self, 'screen_start_gate', None)
        if screen_gate is not None and screen_gate.epoch is not None:
            if not connected or screen_gate.epoch != (self._heartbeat_instance, self.stm32.ring_shift_session):
                screen_gate.disconnect()
        self._mcu_was_connected = connected
        if connected and getattr(self, '_manual_start_pending', False):
            gate = self.screen_start_gate
            if gate.error is None and not gate.started and not gate.received:
                self._on_screen_start(source='manual')
            else:
                self._manual_start_pending = False
        self._publish_start_status()
        self._publish_mcu_ready()
        status = String()
        status.data = 'connected' if connected else 'disconnected'
        self.pub_status.publish(status)

    def _on_rx_data(self, name, raw):
        """打印并转发下位机回传的原始串口字节（含未识别帧）。"""
        hex_str = ' '.join(f'{b:02X}' for b in raw)
        if name == 'unknown':
            self.get_logger().warn(f'[串口RX 未识别] len={len(raw)} hex={hex_str}')
        else:
            self.get_logger().info(f'[串口RX] {name}: {hex_str}')
        pub_rx = getattr(self, 'pub_rx', None)
        if pub_rx is not None:
            msg = String()
            msg.data = f'{name}:{hex_str}'
            pub_rx.publish(msg)

    def _publish_mcu_ready(self):
        # 状态展示独立于启动门槛：关闭心跳门槛不代表下位机READY。
        monitor = getattr(self, 'mcu_status_monitor', None)
        if monitor is None:
            self.mcu_status_monitor = monitor = McuStatusMonitor(self.startup_gate.timeout)
        state = monitor.snapshot(connected=bool(self.stm32.is_connected),
                                 link_session=self.stm32.ring_shift_session,
                                 bridge_instance=self._heartbeat_instance)
        msg = Bool()
        msg.data = state['ready']
        self.pub_mcu_ready.publish(msg)
        state_publisher = getattr(self, 'pub_mcu_state', None)
        if state_publisher is not None:
            state_publisher.publish(String(data=json.dumps(state)))
        # 可选心跳门槛仍自行维护超时锁定，不改变状态接收与显示。
        if self.startup_gate.enabled:
            if self.startup_gate.started:
                self.startup_gate.can_run()
            else:
                self.startup_gate.ready()

    def _publish_start_status(self):
        publisher = getattr(self, 'pub_start_status', None)
        if publisher is None:
            return
        gate = self.screen_start_gate
        pending = bool(getattr(self, '_manual_start_pending', False))
        status = dict(connected=bool(self.stm32.is_connected), pending=pending,
                      released=gate.received, started=gate.started, error=gate.error,
                      forced=self.startup_gate.forced,
                      can_request=gate.enabled and not (pending or gate.received or gate.started or gate.error),
                      bridge_instance=self._heartbeat_instance, received_monotonic_ns=time.monotonic_ns())
        publisher.publish(String(data=json.dumps(status)))

    def _task_status_callback(self, msg):
        self._task_phase = msg.data.split(':', 1)[0].strip()
        self._task_status_at = time.monotonic()

    def _force_start_callback(self, msg):
        if not msg.data:
            return
        screen_gate, gate = self.screen_start_gate, self.startup_gate
        if (getattr(self, '_task_phase', None) not in ('wait_screen_start', 'wait_mcu_heartbeat')
                or time.monotonic() - getattr(self, '_task_status_at', float('-inf')) >= 3.):
            self.get_logger().warn('强制启动未放行：需要最新的任务等待启动状态')
            return
        if (screen_gate.started or gate.started or screen_gate.error is not None
                or gate.error is not None or gate.forced):
            self.get_logger().warn('强制启动未放行：本轮已启动或存在错误，请先处理故障')
            return
        if not self.stm32.is_connected:
            self.get_logger().warn('强制启动未发送：串口未连接，连接后请重新输入命令')
            return
        if not self.stm32.force_start():
            self.get_logger().error('0x46强制启动发送失败，未放行状态机；请检查串口')
            return
        gate.force_start(bridge_instance=self._heartbeat_instance,
                         link_session=self.stm32.ring_shift_session)
        gate.try_start()
        self._on_screen_start(source='force')
        screen_gate.try_start()
        self._publish_start_status()
        self.get_logger().warn('[强制启动] TX 39 46 01 00 00 00 00 00 47 FF；已放行本轮状态机')

    def _manual_start_callback(self, msg):
        if not msg.data:
            return
        gate = self.screen_start_gate
        if not gate.enabled or gate.error is not None or gate.started or gate.received:
            self.get_logger().warn('手动启动未放行：任务已启动或存在错误')
            self._publish_start_status()
            return
        if not self.stm32.is_connected:
            self._manual_start_pending = True
            self.get_logger().info('启动已登记，等待串口连接；未执行任务')
            self._publish_start_status()
            return
        self._on_screen_start(source='manual')

    def _on_screen_start(self, source='screen'):
        self._manual_start_pending = False
        payload = dict(event='screen_start', source=source, received_ns=time.time_ns(),
                       received_monotonic_ns=time.monotonic_ns(),
                       link_session=self.stm32.ring_shift_session,
                       bridge_instance=self._heartbeat_instance)
        self.screen_start_gate.observe(bridge_instance=self._heartbeat_instance,
                                       link_session=self.stm32.ring_shift_session)
        self.pub_screen_start.publish(String(data=json.dumps(payload)))
        self._publish_start_status()
        messages = {'manual': '[手动启动] 放行请求已发布',
                    'force': '[强制启动] 放行事件已发布',
                    'screen': '[RX 0x45] 屏幕启动按钮: 45 FF FF 45'}
        self.get_logger().info(messages[source])

    def _on_mcu_heartbeat(self, heartbeat):
        payload = asdict(heartbeat)
        payload.update(received_ns=time.time_ns(), received_monotonic_ns=time.monotonic_ns(),
                       link_session=self.stm32.ring_shift_session,
                       bridge_instance=self._heartbeat_instance)
        monitor = getattr(self, 'mcu_status_monitor', None)
        if monitor is None:
            self.mcu_status_monitor = monitor = McuStatusMonitor(self.startup_gate.timeout)
        monitor.observe(heartbeat, link_session=payload['link_session'],
                        bridge_instance=self._heartbeat_instance,
                        now=payload['received_monotonic_ns'] / 1e9)
        self.startup_gate.observe(heartbeat, link_session=payload['link_session'],
                                  bridge_instance=self._heartbeat_instance)
        msg = String()
        msg.data = json.dumps(payload)
        self.pub_mcu_heartbeat.publish(msg)
        self._publish_mcu_ready()

    def _on_ring_shift_status(self, status):
        payload = asdict(status)
        payload['stamp_ns'] = self.get_clock().now().nanoseconds
        msg = String()
        msg.data = json.dumps(payload)
        self.pub_ring_shift_status.publish(msg)
        self.get_logger().info(f'RING_SHIFT_STATUS {msg.data}')

    def _on_car_reached(self):
        """车体移动到位回调"""
        self.get_logger().info('车体移动到位!')
        msg = Bool()
        msg.data = True
        self.pub_car_reached.publish(msg)

    def _on_rotate_reached(self):
        """车体旋转到位回调"""
        self.get_logger().info('车体旋转到位!')
        msg = Bool()
        msg.data = True
        self.pub_rotate_reached.publish(msg)

    def _on_crane_done(self):
        """塔吊抓取/放置完毕回调"""
        self.get_logger().info('塔吊动作完毕!')
        msg = Bool()
        msg.data = True
        self.pub_crane_done.publish(msg)

    def destroy_node(self):
        self.stm32.disconnect()
        self.get_logger().info('串口已断开')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
