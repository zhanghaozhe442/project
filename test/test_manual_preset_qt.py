"""真实Qt控件离线验证：无串口可登记、请求待处理和状态过期禁用。"""

import os
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
try:
    import manual_preset_cmds_qt as qt
except (ImportError, SystemExit):
    qt = None


class FakeBridge:
    def __init__(self):
        self.state = dict(serial='disconnected', task='wait_screen_start: waiting serial',
                          serial_age_sec=0., task_age_sec=0., start_status_age_sec=0.,
                          car_reached='-', crane_done='-', start_status=dict(
                              connected=False, pending=False, released=False, started=False,
                              error=None, can_request=True))
        self.sent = []
        self.sender = SimpleNamespace(log=None)
        self.completed = threading.Event()

    def snapshot(self):
        return dict(self.state)

    def subscriber_counts(self):
        return (1, 1, 1)

    def send(self, preset, times, interval, wait):
        self.sent.append((preset, times))
        self.completed.set()

    def shutdown(self):
        pass


@unittest.skipIf(qt is None, 'PyQt5未安装')
class ManualPresetQtTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = qt.QtWidgets.QApplication.instance() or qt.QtWidgets.QApplication([])

    def setUp(self):
        self.bridge = FakeBridge()
        preset = qt.core.Preset('manual_start', '手动启动本轮任务',
                                topic=qt.core.MANUAL_START_TOPIC, msg_type='Bool', value=True)
        self.panel = qt.PresetPanel(self.bridge, [preset])
        self.addCleanup(self.panel.close)

    def test_button_is_enabled_without_serial_then_shows_pending(self):
        self.assertTrue(self.panel.manual_start_button.isEnabled())
        self.assertIn('串口连接成功后执行', self.panel.start_hint_label.text())
        self.panel.repeat_spin.setValue(99)
        self.panel.manual_start_button.click()
        self.assertTrue(self.bridge.completed.wait(1.))
        self.assertEqual(len(self.bridge.sent), 1)
        self.assertEqual(self.bridge.sent[0][1], 1)
        self.bridge.state['start_status'].update(pending=True, can_request=False)
        self.panel._refresh_status()
        self.assertFalse(self.panel.manual_start_button.isEnabled())
        self.assertEqual(self.panel.manual_start_button.text(), '启动已登记')
        self.assertIn('等待串口连接', self.panel.start_hint_label.text())

    def test_running_error_and_stale_states_do_not_enable_start(self):
        for phase in ('goto_qr', 'b1_process', 'all_done', 'screen_start_error'):
            self.bridge.state['task'] = phase
            self.panel._refresh_status()
            self.assertFalse(self.panel.manual_start_button.isEnabled())
        self.bridge.state.update(task='wait_screen_start', task_age_sec=4.)
        self.panel._refresh_status()
        self.assertFalse(self.panel.manual_start_button.isEnabled())
        self.assertIn('最新任务状态', self.panel.start_hint_label.text())
        self.bridge.state.update(task_age_sec=0., start_status_age_sec=4.)
        self.panel._refresh_status()
        self.assertFalse(self.panel.manual_start_button.isEnabled())
        self.assertIn('串口桥节点状态', self.panel.start_hint_label.text())


if __name__ == '__main__':
    unittest.main()
