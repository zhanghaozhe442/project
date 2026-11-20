#!/usr/bin/env python3
"""手动发送 task_manager_node_manual 的预设指令码。

本脚本只向串口桥或手动推进话题发布指令，不启动状态机、不占用串口：
  /serial_bridge/cmd       -> String 指令，由 serial_bridge_node 编码成 0x21/0x22/... 帧
  /task/manual_arrive      -> Bool True，等价于手动按键确认到位
  /task/cmd                -> String next，等价于 /task/cmd 推进

用法:
  python3 test/manual_preset_cmds.py
  python3 test/manual_preset_cmds.py --list
  python3 test/manual_preset_cmds.py --send material --times 10
  python3 test/manual_preset_cmds.py --cmd "SELECT_RING 2"
  python3 test/manual_preset_cmds.py --qt
"""

import argparse
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SERIAL_TOPIC = '/serial_bridge/cmd'
ARRIVE_TOPIC = '/task/manual_arrive'
TASK_CMD_TOPIC = '/task/cmd'
MANUAL_START_TOPIC = '/task/manual_start'


@dataclass
class Preset:
    key: str
    label: str
    command: str = ''
    topic: str = SERIAL_TOPIC
    msg_type: str = 'String'
    value: object = None
    repeat: int = 1
    number: int = 0
    frame: str = field(default='', compare=False)

    @property
    def is_serial(self):
        return self.topic == SERIAL_TOPIC

    @property
    def wire(self):
        return self.command if self.command else f'{self.topic} <- {self.value}'

    @property
    def repeat_text(self):
        return f'x{self.repeat}' if self.repeat > 1 else 'x1'


class _CaptureSerial:
    is_open = True

    def __init__(self):
        self.frames = []

    def write(self, data):
        self.frames.append(bytes(data))

    def flush(self):
        pass


class _SilentLogger:
    def info(self, *args, **kwargs):
        pass

    warn = info
    error = info


def encode_frame(command):
    """复用 serial_bridge_node 的解析与 STM32Protocol 编码，返回十六进制帧。"""
    parts = command.strip().split()
    if not parts or parts[0].upper() in ('CONNECT', 'DISCONNECT'):
        return ''
    try:
        from agv_vision.serial_bridge_node import SerialBridgeNode
        from agv_vision.serial_protocol import STM32Protocol
        from std_msgs.msg import String
    except ImportError:
        return ''

    capture = _CaptureSerial()
    protocol = STM32Protocol()
    protocol._serial = capture
    protocol._connected = True
    bridge = SerialBridgeNode.__new__(SerialBridgeNode)
    bridge.stm32 = protocol
    logger = _SilentLogger()
    bridge.get_logger = lambda: logger
    try:
        bridge.cmd_callback(String(data=command))
    except Exception:
        return ''
    if not capture.frames:
        return ''
    return ' '.join(f'{byte:02X}' for byte in capture.frames[-1])


def build_presets():
    presets = [
        Preset('start', '导航到起点 (0x21)', 'MOVE_ABS 0', repeat=10),
        Preset('qr', '导航到二维码区 (0x21)', 'MOVE_ABS 1', repeat=10),
        Preset('material', '导航到原料区 (0x21)', 'MOVE_ABS 2', repeat=10),
        Preset('process', '导航到粗加工区 (0x21)', 'MOVE_ABS 3', repeat=10),
        Preset('repository', '导航到暂存区 (0x21)', 'MOVE_ABS 4', repeat=10),
        Preset('rel', '相对移动 100,0,30 (0x22)', 'MOVE_REL 100 0 30'),
        Preset('rotate', '车体旋转 90度 速度50 (0x61)', 'ROTATE 90 50'),
        Preset('ring1', '选择 1 号环位 (0x42)', 'SELECT_RING 1'),
        Preset('ring2', '选择 2 号环位 (0x42)', 'SELECT_RING 2'),
        Preset('ring3', '选择 3 号环位 (0x42)', 'SELECT_RING 3'),
        Preset('place', '塔吊放置 action=0 (0x44)', 'CRANE_EXECUTE 0'),
        Preset('grab', '塔吊抓取 action=1 (0x44)', 'CRANE_EXECUTE 1'),
        Preset('rawdata', '物块坐标 0,0 索引0 yaw0 (0x33)', 'RAWDATA 0 0 0 0.0'),
        Preset('circle', '圆环偏移 0,0 环0 yaw0 (0x31)', 'CIRCLE_CENTRE 0 0 0 0.0'),
        Preset('pos_cali', '启动位置校准 方向0 (0x32)', 'POS_CALI true 0'),
        Preset('pos_cali_stop', '停止位置校准 (0x32)', 'POS_CALI false 0'),
        Preset('clear_gyro', '清除陀螺仪误差 (0x51)', 'CLEAR_GYRO'),
        Preset('led_on', '打开 LED (0x71)', 'LED on'),
        Preset('led_off', '关闭 LED (0x71)', 'LED off'),
        Preset('qrcode', '发送固定任务码 (0x81)', 'QRCODE 452+321+254+312'),
        Preset('connect', '连接串口桥', 'CONNECT'),
        Preset('disconnect', '断开串口桥', 'DISCONNECT'),
        Preset('arrive', '手动确认当前区域到位', topic=ARRIVE_TOPIC,
               msg_type='Bool', value=True),
        Preset('next', '推进状态机下一步', topic=TASK_CMD_TOPIC,
               msg_type='String', value='next'),
        Preset('manual_start', '手动启动本轮任务', topic=MANUAL_START_TOPIC,
               msg_type='Bool', value=True),
    ]
    for number, preset in enumerate(presets, 1):
        preset.number = number
        if preset.is_serial and preset.command:
            preset.frame = encode_frame(preset.command)
    return presets


def print_presets(presets):
    print(f"{'序号':<4}{'键':<14}{'次数':<6}{'说明':<34}指令 / 十六进制帧")
    print('-' * 110)
    for preset in presets:
        frame = preset.frame or '-'
        print(f'{preset.number:<4}{preset.key:<14}{preset.repeat_text:<6}'
              f'{preset.label:<34}{preset.wire}')
        if preset.is_serial and preset.command:
            print(f"{'':<58}{frame}")


def find_preset(presets, token):
    if token.isdigit():
        number = int(token)
        for preset in presets:
            if preset.number == number:
                return preset
        return None
    token = token.lower()
    for preset in presets:
        if preset.key == token:
            return preset
    return None


class Sender:
    def __init__(self, node, presets, log=print):
        from std_msgs.msg import Bool, String
        self.node = node
        self.presets = presets
        self.log = log
        self.string_pub = node.create_publisher(String, SERIAL_TOPIC, 10)
        self.cmd_pub = node.create_publisher(String, TASK_CMD_TOPIC, 10)
        self.arrive_pub = node.create_publisher(Bool, ARRIVE_TOPIC, 10)
        self.manual_start_pub = node.create_publisher(Bool, MANUAL_START_TOPIC, 10)

    def _publisher(self, topic):
        if topic == MANUAL_START_TOPIC:
            return self.manual_start_pub
        if topic == ARRIVE_TOPIC:
            return self.arrive_pub
        if topic == TASK_CMD_TOPIC:
            return self.cmd_pub
        return self.string_pub

    def _wait_subscriber(self, topic, timeout, spin=True):
        import rclpy
        deadline = time.monotonic() + max(0.0, timeout)
        while time.monotonic() < deadline:
            if spin:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            else:
                time.sleep(0.05)
            if self.node.count_subscribers(topic) > 0:
                return True
        return self.node.count_subscribers(topic) > 0

    def _message(self, preset):
        from std_msgs.msg import Bool, String
        if preset.topic in (ARRIVE_TOPIC, MANUAL_START_TOPIC):
            return Bool(data=bool(preset.value))
        if preset.topic == TASK_CMD_TOPIC:
            return String(data=str(preset.value))
        return String(data=preset.command)

    def send(self, preset, times=None, interval=0.05, wait=2.0, spin=True):
        import rclpy
        count = preset.repeat if times is None else max(1, int(times))
        publisher = self._publisher(preset.topic)
        if not self._wait_subscriber(preset.topic, wait, spin):
            self.log(f'[警告] 话题 {preset.topic} 当前没有订阅者，指令可能丢失。'
                     '请先启动 serial_bridge_node / task_manager_node_manual。')
        message = self._message(preset)
        for index in range(count):
            publisher.publish(message)
            if spin:
                rclpy.spin_once(self.node, timeout_sec=0.0)
            if interval > 0 and index + 1 < count:
                time.sleep(interval)
        frame = preset.frame if preset.is_serial else ''
        self.log(f'[已发送] {preset.label} -> {preset.topic} x{count}')
        self.log(f'          {preset.wire}')
        if frame:
            self.log(f'          {frame}')
        return count

    def send_raw(self, command, times=1, interval=0.05, wait=2.0, spin=True):
        command = command.strip()
        if not command:
            return 0
        preset = Preset('raw', '原始指令', command, repeat=max(1, int(times)))
        preset.frame = encode_frame(command)
        return self.send(preset, times, interval, wait, spin)


def interactive(sender):
    print_presets(sender.presets)
    print('\n输入 键 或 序号 发送；可追加次数，例如 "material 10" 或 "3 10"。')
    print('命令: !原始指令 发送任意 /serial_bridge/cmd；a 手动到位；l 列表；q 退出。')
    while True:
        try:
            line = input('\n> ').strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return
        if not line:
            continue
        lowered = line.lower()
        if lowered in ('q', 'quit', 'exit'):
            return
        if lowered in ('l', 'list'):
            print_presets(sender.presets)
            continue
        if lowered in ('a', 'arrive'):
            sender.send(find_preset(sender.presets, 'arrive'))
            continue
        if line.startswith('!'):
            sender.send_raw(line[1:])
            continue
        parts = line.split()
        preset = find_preset(sender.presets, parts[0])
        if preset is None:
            print(f'[错误] 未知预设 "{parts[0]}"，输入 l 查看全部预设。')
            continue
        times = None
        if len(parts) > 1:
            try:
                times = int(parts[1])
            except ValueError:
                print(f'[错误] 次数必须是整数: {parts[1]}')
                continue
        sender.send(preset, times)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='手动发送 task_manager_node_manual 的预设指令码')
    parser.add_argument('--list', action='store_true', help='列出全部预设及十六进制帧')
    parser.add_argument('--send', metavar='KEY', help='发送指定预设后退出（键或序号）')
    parser.add_argument('--cmd', metavar='CMD', help='发送任意 /serial_bridge/cmd 指令后退出')
    parser.add_argument('--times', type=int, help='覆盖默认发送次数')
    parser.add_argument('--interval', type=float, default=0.05, help='多次发送间隔秒数')
    parser.add_argument('--wait', type=float, default=2.0, help='等待订阅者的秒数')
    parser.add_argument('--qt', action='store_true', help='启动 Qt 图形化发送面板')
    args = parser.parse_args(argv)

    if args.qt:
        from manual_preset_cmds_qt import main as qt_main
        return qt_main([])

    presets = build_presets()
    if args.list:
        print_presets(presets)
        return 0

    import rclpy
    rclpy.init()
    node = rclpy.create_node('manual_preset_cmds')
    try:
        sender = Sender(node, presets)
        if args.send:
            preset = find_preset(presets, args.send)
            if preset is None:
                print(f'[错误] 未知预设 "{args.send}"，使用 --list 查看。')
                return 1
            sender.send(preset, args.times, args.interval, args.wait)
        elif args.cmd:
            sender.send_raw(args.cmd, args.times or 1, args.interval, args.wait)
        else:
            interactive(sender)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
