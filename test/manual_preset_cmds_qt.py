#!/usr/bin/env python3
"""task_manager_node_manual 的 Qt 图形化预设指令码面板。

复用 test/manual_preset_cmds.py 的预设与编码逻辑，提供按钮式发送、重复次数、
原始指令输入、串口/任务状态显示。只发布 ROS 话题，不占用串口。

用法:
  python3 test/manual_preset_cmds_qt.py
"""

import argparse
import json
import sys
import threading
import time
from pathlib import Path

TEST_DIR = Path(__file__).resolve().parent
ROOT = TEST_DIR.parent
for folder in (str(ROOT), str(TEST_DIR)):
    if folder not in sys.path:
        sys.path.insert(0, folder)


def _ensure_qt_paths():
    try:
        import PyQt5  # noqa: F401
    except ImportError:
        for candidate in ('/usr/lib/python3/dist-packages',
                          '/usr/local/lib/python3/dist-packages'):
            if Path(candidate).is_dir() and candidate not in sys.path:
                sys.path.append(candidate)


try:
    _ensure_qt_paths()
    from PyQt5 import QtCore, QtGui, QtWidgets
except ImportError as error:
    raise SystemExit(
        '未找到 PyQt5。请安装: sudo apt install python3-pyqt5 '
        '或 pip install PyQt5') from error

import manual_preset_cmds as core
from agv_vision.screen_start import manual_start_control, screen_start_qos


GROUPS = [
    ('导航与底盘', ['start', 'qr', 'material', 'process', 'repository', 'rel', 'rotate']),
    ('环位与塔吊', ['ring1', 'ring2', 'ring3', 'place', 'grab']),
    ('视觉数据流', ['rawdata', 'circle']),
    ('系统与串口', ['pos_cali', 'pos_cali_stop', 'clear_gyro',
                    'led_on', 'led_off', 'qrcode', 'connect', 'disconnect']),
    ('任务启动与推进（非串口）', ['manual_start', 'arrive', 'next']),
]


class RosBridge:
    def __init__(self, presets):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import Bool, String

        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('manual_preset_cmds_qt')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.sender = core.Sender(self.node, presets)
        self._lock = threading.Lock()
        self._state = {'serial': 'unknown', 'task': 'idle',
                       'car_reached': '-', 'crane_done': '-', 'start_status': None}
        self._received = {}

        self.node.create_subscription(
            String, '/serial_bridge/status', self._on_serial, 10)
        self.node.create_subscription(
            String, '/task/status', self._on_task, 10)
        self.node.create_subscription(
            String, '/serial_bridge/start_status', self._on_start_status, screen_start_qos())
        self.node.create_subscription(
            Bool, '/serial_bridge/car_reached', self._on_car_reached, 10)
        self.node.create_subscription(
            Bool, '/serial_bridge/crane_done', self._on_crane_done, 10)

        self._thread = threading.Thread(target=self._spin, name='ros_spin', daemon=True)
        self._thread.start()

    def _set(self, key, value):
        with self._lock:
            self._state[key] = value
            self._received[key] = time.monotonic()

    def snapshot(self):
        with self._lock:
            status = dict(self._state)
            for key in ('task', 'serial', 'start_status'):
                status[key + '_age_sec'] = time.monotonic() - self._received.get(key, float('-inf'))
            return status

    def subscriber_counts(self):
        try:
            return (self.node.count_subscribers(core.SERIAL_TOPIC),
                    self.node.count_subscribers(core.ARRIVE_TOPIC),
                    self.node.count_subscribers(core.TASK_CMD_TOPIC))
        except Exception:
            return (0, 0, 0)

    def _on_serial(self, msg):
        self._set('serial', msg.data)

    def _on_task(self, msg):
        self._set('task', msg.data)

    def _on_start_status(self, msg):
        try:
            status = json.loads(msg.data)
            if isinstance(status, dict):
                self._set('start_status', status)
        except (ValueError, TypeError):
            pass

    def _on_car_reached(self, msg):
        if msg.data:
            self._set('car_reached', time.strftime('%H:%M:%S'))

    def _on_crane_done(self, msg):
        if msg.data:
            self._set('crane_done', time.strftime('%H:%M:%S'))

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:
            pass

    def send(self, preset, times, interval, wait):
        return self.sender.send(preset, times, interval, wait, spin=False)

    def send_raw(self, command, interval, wait):
        return self.sender.send_raw(command, interval=interval, wait=wait, spin=False)

    def shutdown(self):
        try:
            self.executor.shutdown()
        except Exception:
            pass
        self._thread.join(timeout=1.0)
        try:
            self.node.destroy_node()
        except Exception:
            pass
        try:
            if self.rclpy.ok():
                self.rclpy.shutdown()
        except Exception:
            pass


class PresetPanel(QtWidgets.QMainWindow):
    log_signal = QtCore.pyqtSignal(str)

    def __init__(self, bridge, presets):
        super().__init__()
        self.bridge = bridge
        self.presets = {preset.key: preset for preset in presets}
        self._send_lock = threading.Lock()
        self._closed = False
        self._manual_start_sent_at = float('-inf')

        self.setWindowTitle('AGV 手动预设指令码面板')
        self.resize(1180, 780)

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.addWidget(self._build_status_bar())
        root.addWidget(self._build_buttons())

        settings = QtWidgets.QHBoxLayout()
        settings.addWidget(QtWidgets.QLabel('重复次数'))
        self.repeat_spin = QtWidgets.QSpinBox()
        self.repeat_spin.setRange(0, 100)
        self.repeat_spin.setValue(0)
        self.repeat_spin.setSpecialValueText('预设默认')
        self.repeat_spin.setToolTip('0 表示使用预设默认次数，导航类默认连发 10 次')
        settings.addWidget(self.repeat_spin)

        settings.addWidget(QtWidgets.QLabel('间隔(秒)'))
        self.interval_spin = QtWidgets.QDoubleSpinBox()
        self.interval_spin.setRange(0.0, 2.0)
        self.interval_spin.setSingleStep(0.01)
        self.interval_spin.setValue(0.05)
        settings.addWidget(self.interval_spin)

        settings.addWidget(QtWidgets.QLabel('等待订阅者(秒)'))
        self.wait_spin = QtWidgets.QDoubleSpinBox()
        self.wait_spin.setRange(0.0, 5.0)
        self.wait_spin.setSingleStep(0.1)
        self.wait_spin.setValue(0.5)
        settings.addWidget(self.wait_spin)
        settings.addStretch(1)

        clear_button = QtWidgets.QPushButton('清空日志')
        clear_button.clicked.connect(lambda: self.log_view.clear())
        settings.addWidget(clear_button)
        root.addLayout(settings)

        raw_row = QtWidgets.QHBoxLayout()
        raw_row.addWidget(QtWidgets.QLabel('原始指令'))
        self.raw_edit = QtWidgets.QLineEdit()
        self.raw_edit.setPlaceholderText('例如 MOVE_REL 100 0 30 或 CIRCLE_CENTRE 15 -9 2 0.0')
        self.raw_edit.returnPressed.connect(self._send_raw)
        raw_row.addWidget(self.raw_edit, 1)
        raw_button = QtWidgets.QPushButton('发送到 /serial_bridge/cmd')
        raw_button.clicked.connect(self._send_raw)
        raw_row.addWidget(raw_button)
        root.addLayout(raw_row)

        self.log_view = QtWidgets.QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(2000)
        font = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont)
        self.log_view.setFont(font)
        root.addWidget(self.log_view, 1)

        self.log_signal.connect(self.log_view.appendPlainText)
        self.bridge.sender.log = self.log_signal.emit

        self.status_timer = QtCore.QTimer(self)
        self.status_timer.timeout.connect(self._refresh_status)
        self.status_timer.start(500)
        self._refresh_status()
        self._append_log('面板已启动：先启动 serial_bridge_node 和 task_manager_node_manual，'
                         '再点击预设按钮。')

    def _build_status_bar(self):
        box = QtWidgets.QGroupBox('运行状态')
        layout = QtWidgets.QGridLayout(box)
        self.serial_label = QtWidgets.QLabel('串口桥: unknown')
        self.task_label = QtWidgets.QLabel('任务状态: idle')
        self.subscriber_label = QtWidgets.QLabel('订阅者: -')
        self.signal_label = QtWidgets.QLabel('到位信号: 未收到')
        self.start_hint_label = QtWidgets.QLabel('启动：等待任务与串口桥节点状态')
        for column, label in enumerate((self.serial_label, self.task_label,
                                        self.subscriber_label, self.signal_label)):
            layout.addWidget(label, 0, column)
        layout.addWidget(self.start_hint_label, 1, 0, 1, 4)
        return box

    def _build_buttons(self):
        container = QtWidgets.QWidget()
        layout = QtWidgets.QGridLayout(container)
        layout.setContentsMargins(0, 0, 0, 0)
        for row, (title, keys) in enumerate(GROUPS):
            box = QtWidgets.QGroupBox(title)
            grid = QtWidgets.QGridLayout(box)
            for index, key in enumerate(keys):
                preset = self.presets.get(key)
                if preset is None:
                    continue
                text = f'{preset.key}  {preset.label}'
                button = QtWidgets.QPushButton(text)
                if key == 'manual_start':
                    self.manual_start_button = button
                tooltip = preset.wire
                if preset.frame:
                    tooltip += '\n' + preset.frame
                button.setToolTip(tooltip)
                button.setMinimumHeight(38)
                button.clicked.connect(
                    lambda checked=False, current=preset: self._send_preset(current))
                grid.addWidget(button, index // 3, index % 3)
            layout.addWidget(box, row, 0)
        return container

    def _send_preset(self, preset):
        times = self.repeat_spin.value() or None
        if preset.key == 'manual_start':
            if self._send_lock.locked():
                self._append_log('[提示] 上一条指令仍在发送，请稍候。')
                return
            times = 1
            self._manual_start_sent_at = time.monotonic()
            self.manual_start_button.setEnabled(False)
        self._start_send(lambda: self.bridge.send(
            preset, times, self.interval_spin.value(), self.wait_spin.value()),
            f'>>> {preset.label}')

    def _send_raw(self):
        command = self.raw_edit.text().strip()
        if not command:
            return
        self._start_send(lambda: self.bridge.send_raw(
            command, self.interval_spin.value(), self.wait_spin.value()),
            f'>>> 原始指令: {command}')

    def _start_send(self, action, description):
        if self._send_lock.locked():
            self._append_log('[提示] 上一条指令仍在发送，请稍候。')
            return
        self._send_lock.acquire()
        self._append_log(description)

        def worker():
            try:
                action()
            except Exception as error:
                self.log_signal.emit(f'[错误] {error}')
            finally:
                self._send_lock.release()

        threading.Thread(target=worker, name='preset_send', daemon=True).start()

    def _append_log(self, text):
        if not self._closed:
            self.log_view.appendPlainText(text)

    def _refresh_status(self):
        try:
            state = self.bridge.snapshot()
            serial_cmd, arrive, task_cmd = self.bridge.subscriber_counts()
        except Exception as error:
            self.subscriber_label.setText(f'状态读取失败: {error}')
            return
        connected = state['serial'] == 'connected' and state.get('serial_age_sec', float('inf')) < 3.
        control = manual_start_control(state['task'], state.get('task_age_sec'),
                                       state.get('start_status'), state.get('start_status_age_sec'))
        if control['enabled'] and time.monotonic() - self._manual_start_sent_at < 2.:
            control.update(enabled=False, pending=True, reason='启动请求已发送，等待登记确认')
        self.manual_start_button.setEnabled(control['enabled'])
        self.manual_start_button.setText('启动已登记' if control['pending'] else 'manual_start  手动启动本轮任务')
        self.manual_start_button.setToolTip(control['reason'])
        self.start_hint_label.setText('启动：' + control['reason'])
        color = '#1a7f37' if connected else '#b42318'
        self.serial_label.setText(
            f'串口桥: <span style="color:{color}">{state["serial"]}</span>')
        self.task_label.setText(f'任务状态: {state["task"]}')
        self.subscriber_label.setText(
            f'订阅者: cmd={serial_cmd} arrive={arrive} task_cmd={task_cmd}')
        self.signal_label.setText(
            f'到位信号: car={state["car_reached"]} crane={state["crane_done"]}')

    def closeEvent(self, event):
        self._closed = True
        self.status_timer.stop()
        self.bridge.shutdown()
        super().closeEvent(event)


def main(argv=None):
    parser = argparse.ArgumentParser(description='Qt 手动预设指令码面板')
    parser.add_argument('--wait', type=float, default=0.5, help='等待订阅者秒数')
    parser.add_argument('--interval', type=float, default=0.05, help='多次发送间隔秒数')
    args = parser.parse_args(argv)

    presets = core.build_presets()
    try:
        bridge = RosBridge(presets)
    except Exception as error:
        app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv[:1])
        QtWidgets.QMessageBox.critical(None, 'ROS 初始化失败', str(error))
        return 1

    app = QtWidgets.QApplication(sys.argv[:1])
    panel = PresetPanel(bridge, presets)
    panel.wait_spin.setValue(args.wait)
    panel.interval_spin.setValue(args.interval)
    panel.show()
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())
