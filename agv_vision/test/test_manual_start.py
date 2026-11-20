"""手动启动按钮经串口桥与屏幕事件共用启动门槛的离线验证。"""

import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import cv2

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
from agv_vision.mcu_heartbeat import McuStartupGate, McuStatusMonitor
from agv_vision.screen_start import ScreenStartGate, manual_start_control
from agv_vision.serial_protocol import STM32Protocol
from agv_vision.serial_bridge_node import SerialBridgeNode
import test_task_manager_manual as manual


def bridge():
    protocol = STM32Protocol()
    protocol._connected = True
    protocol._serial = Mock(is_open=True)
    node = SimpleNamespace(stm32=protocol, startup_gate=McuStartupGate(enabled=False),
                           screen_start_gate=ScreenStartGate(), _heartbeat_instance='test',
                           mcu_status_monitor=McuStatusMonitor(), pub_status=Mock(),
                           pub_start_status=Mock(), pub_mcu_state=Mock(), pub_mcu_ready=Mock(),
                           pub_screen_start=Mock(), get_logger=lambda: Mock(), _connect=Mock())
    node._on_screen_start = lambda **kwargs: SerialBridgeNode._on_screen_start(node, **kwargs)
    node._publish_start_status = lambda: SerialBridgeNode._publish_start_status(node)
    node._publish_mcu_ready = lambda: SerialBridgeNode._publish_mcu_ready(node)
    return node


class BridgeManualStartTests(unittest.TestCase):
    def test_true_request_releases_same_event_without_sending_serial_frame(self):
        node = bridge()
        SerialBridgeNode._manual_start_callback(node, SimpleNamespace(data=False))
        node.pub_screen_start.publish.assert_not_called()
        SerialBridgeNode._manual_start_callback(node, SimpleNamespace(data=True))
        payload = json.loads(node.pub_screen_start.publish.call_args.args[0].data)
        self.assertEqual((payload['event'], payload['source']), ('screen_start', 'manual'))
        self.assertTrue(node.screen_start_gate.ready())
        node.stm32._serial.write.assert_not_called()

    def test_started_or_error_cannot_be_rearmed_manually(self):
        for condition in ('started', 'error'):
            node = bridge()
            if condition == 'started':
                node.screen_start_gate.observe(bridge_instance='test', link_session=0)
                node.screen_start_gate.try_start()
            else:
                node.screen_start_gate.error = 'previous fault'
            SerialBridgeNode._manual_start_callback(node, SimpleNamespace(data=True))
            node.pub_screen_start.publish.assert_not_called()
            node.stm32._serial.write.assert_not_called()

    def test_disconnected_request_is_retained_and_released_once_after_connection(self):
        node = bridge()
        node.stm32._connected = False
        for _ in range(3):
            SerialBridgeNode._manual_start_callback(node, SimpleNamespace(data=True))
            SerialBridgeNode.status_timer_callback(node)
        self.assertTrue(node._manual_start_pending)
        self.assertFalse(node.screen_start_gate.received)
        node.pub_screen_start.publish.assert_not_called()
        node.stm32._serial.write.assert_not_called()
        node.stm32.ring_shift_channel.link_changed()
        node.stm32._connected = True
        SerialBridgeNode.status_timer_callback(node)
        self.assertFalse(node._manual_start_pending)
        self.assertTrue(node.screen_start_gate.received)
        node.pub_screen_start.publish.assert_called_once()
        data = json.loads(node.pub_screen_start.publish.call_args.args[0].data)
        self.assertEqual(data['link_session'], node.stm32.ring_shift_session)
        SerialBridgeNode.status_timer_callback(node)
        node.pub_screen_start.publish.assert_called_once()


class ManualStartControlTests(unittest.TestCase):
    def test_qt_browser_and_local_policy_allows_unplugged_registration(self):
        status = dict(connected=False, can_request=True, pending=False, released=False, started=False, error=None)
        self.assertTrue(manual_start_control('wait_screen_start', 0., status, 0.)['enabled'])
        for key in ('pending', 'released', 'started'):
            control = manual_start_control('wait_screen_start', 0., {**status, key: True, 'can_request': False}, 0.)
            self.assertFalse(control['enabled'])
            self.assertTrue(control['pending'])
        self.assertFalse(manual_start_control('wait_screen_start', 4., status, 0.)['enabled'])
        self.assertFalse(manual_start_control('wait_screen_start', 0., status, 4.)['enabled'])
        for phase in ('goto_qr', 'b1_process', 'all_done', 'screen_start_error'):
            self.assertFalse(manual_start_control(phase, 0., status, 0.)['enabled'])


class LocalStartButtonTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        manual.TaskManagerManualTest.setUpClass()

    def setUp(self):
        self.fixture = manual.TaskManagerManualTest()
        self.fixture.setUp()
        self.n = self.fixture.node
        self.n.startup_gate = McuStartupGate(enabled=False)
        self.n.screen_start_gate = ScreenStartGate()
        self.n._screen_start_armed_ns = time.monotonic_ns()
        self.n.state = 'wait_screen_start'
        self.n.pub_manual_start = Mock()
        self.n._start_status_callback(SimpleNamespace(data=json.dumps(dict(
            connected=True, can_request=True, pending=False, released=False, started=False, error=None,
            received_monotonic_ns=time.monotonic_ns()))))

    def tearDown(self):
        self.fixture.tearDown()

    def test_click_goes_through_bridge_and_releases_task_only_once(self):
        n = self.n
        b = bridge()
        b.pub_screen_start.publish.side_effect = n._screen_start_callback
        n.pub_manual_start.publish.side_effect = lambda msg: SerialBridgeNode._manual_start_callback(b, msg)
        n._refresh_preview = Mock()
        n._state_idle = Mock(side_effect=lambda: setattr(n, 'state', 'test_running'))
        self.assertTrue(n.trigger_manual_start())
        self.assertFalse(n.screen_start_gate.started)
        self.assertTrue(n.screen_start_gate.received)
        n.state_machine_tick()
        self.assertFalse(n.trigger_manual_start())
        n.state_machine_tick()
        n._state_idle.assert_called_once()
        n.pub_manual_start.publish.assert_called_once()
        self.assertTrue(n.protocol.rawdata_send(10, -20, 1))
        SerialBridgeNode.cmd_callback(b, n.pub_serial_cmd.publish.call_args.args[0])
        self.assertEqual(bytes(b.stm32._serial.write.call_args.args[0])[1], 0x33)

    def test_rendered_start_button_is_distinct_from_arrival_and_can_register_when_disconnected(self):
        n = self.n
        n.show_debug = False
        n._publish_image = Mock()
        n._refresh_preview()
        x1, y1, x2, y2 = n._preview_start_rect
        self.assertTrue(n._manual_start_available())
        n._on_preview_mouse(cv2.EVENT_LBUTTONDOWN, (x1+x2)//2, (y1+y2)//2, 0, None)
        n.pub_manual_start.publish.assert_called_once()
        self.assertFalse(n._manual_arrive_requested)
        self.assertFalse(n.trigger_manual_start())
        n._bridge_connected = False
        n._manual_start_sent_at = float('-inf')
        self.assertTrue(n._manual_start_available())
        self.assertTrue(n.trigger_manual_start())

    def test_unplugged_click_then_hotplug_starts_navigation_once_without_offline_commands(self):
        n = self.n
        b = bridge()
        n._bridge_connected = b.stm32._connected = False
        n.send_nav_cmd = True
        n._refresh_preview = Mock()
        b.pub_start_status.publish.side_effect = n._start_status_callback
        b.pub_screen_start.publish.side_effect = n._screen_start_callback
        b.pub_status.publish.side_effect = n._bridge_status_callback
        n.pub_manual_start.publish.side_effect = lambda msg: SerialBridgeNode._manual_start_callback(b, msg)
        n.pub_serial_cmd.publish.side_effect = lambda msg: SerialBridgeNode.cmd_callback(b, msg)
        SerialBridgeNode.status_timer_callback(b)
        self.assertTrue(n._manual_start_available())
        self.assertTrue(n.trigger_manual_start())
        for _ in range(3):
            n.state_machine_tick()
            SerialBridgeNode.status_timer_callback(b)
        self.assertEqual(n.state, 'wait_screen_start')
        self.assertFalse(n.screen_start_gate.started)
        b.stm32._serial.write.assert_not_called()
        self.assertTrue(b._manual_start_pending)
        b.stm32._connected = True
        b.stm32.ring_shift_channel.link_changed()
        SerialBridgeNode.status_timer_callback(b)
        n.state_machine_tick()
        self.assertEqual(n.state, manual.manager.STATE_GOTO_QR)
        self.assertEqual(b.stm32._serial.write.call_count, 10)
        b.pub_screen_start.publish.assert_called_once()
        for call in b.stm32._serial.write.call_args_list:
            self.assertEqual(bytes(call.args[0])[1], 0x21)
        n.state_machine_tick()
        SerialBridgeNode.status_timer_callback(b)
        self.assertEqual(b.stm32._serial.write.call_count, 10)
        b.pub_screen_start.publish.assert_called_once()


if __name__ == '__main__':
    unittest.main()
