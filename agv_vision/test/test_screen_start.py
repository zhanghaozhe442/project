"""屏幕45 FF FF 45启动：真实协议解析、ROS桥及两套任务状态机的离线验证。"""

import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
from agv_vision.serial_protocol import STM32Protocol
from agv_vision.serial_bridge_node import SerialBridgeNode
from agv_vision.screen_start import ScreenStartGate, SCREEN_START_DEFAULTS, screen_start_qos
from agv_vision.mcu_heartbeat import McuStartupGate, McuHeartbeat, READY, HEARTBEAT_DEFAULTS, encode_heartbeat
import test_task_manager_manual as manual
import test_task_manager_tested as tested


def protocol():
    p = STM32Protocol()
    p._connected = True
    p._serial = Mock(is_open=True)
    return p


class ScreenWireTests(unittest.TestCase):
    def test_exact_frame_and_fragmentation_across_read_timeouts(self):
        p = protocol()
        self.assertEqual(p.RESP_SCREEN_START, bytes.fromhex('45 FF FF 45'))
        p.on_screen_start = Mock()
        p.on_car_reached = Mock()
        p.on_crane_done = Mock()
        chunks = iter((b'\x45', b'', b'\xff', b'', b'\xff', b'', b'\x45'))
        def read(_):
            try:
                return next(chunks)
            except StopIteration:
                p._rx_running = False
                return b''
        p._serial.read.side_effect = read
        p._rx_running = True
        p._rx_loop()
        p.on_screen_start.assert_called_once_with()
        self.assertTrue(p.is_screen_start)
        p.on_car_reached.assert_not_called()
        p.on_crane_done.assert_not_called()

    def test_mixed_heartbeat_legacy_responses_and_screen_frame_are_independent(self):
        p = protocol()
        p.on_screen_start = Mock()
        p.on_car_reached = Mock()
        p.on_crane_done = Mock()
        p.on_mcu_heartbeat = Mock()
        p._parse_rx_buffer(bytearray(encode_heartbeat(1, 1) + p.RESP_CRANE_DONE +
                                     p.RESP_SCREEN_START + p.RESP_MOVE_DONE))
        p.on_screen_start.assert_called_once()
        p.on_car_reached.assert_called_once()
        p.on_crane_done.assert_called_once()
        p.on_mcu_heartbeat.assert_called_once()

    def test_screen_uart4_frame_and_invalid_uart3_frames_do_not_start(self):
        p = protocol()
        p.on_screen_start = Mock()
        p._parse_rx_buffer(bytearray.fromhex('A5 01 5A 45 FF FE 45 45 FF FF 44'))
        p.on_screen_start.assert_not_called()
        self.assertFalse(p.is_screen_start)
        p._parse_rx_buffer(bytearray(p.RESP_SCREEN_START))
        p.on_screen_start.assert_called_once()

    def test_start_bytes_inside_fixed_length_response_do_not_fire_event(self):
        p = protocol()
        p.on_screen_start = Mock()
        p._parse_rx_buffer(bytearray.fromhex('39 25 45 FF FF 45 00 00 00 FF'))
        p.on_screen_start.assert_not_called()


class ScreenGateTests(unittest.TestCase):
    def test_defaults_require_button_and_do_not_require_periodic_heartbeat(self):
        self.assertTrue(SCREEN_START_DEFAULTS['require_screen_start'])
        self.assertFalse(HEARTBEAT_DEFAULTS['require_mcu_heartbeat'])

    def test_button_has_no_heartbeat_expiry_and_repeated_button_does_not_restart(self):
        gate = ScreenStartGate()
        self.assertFalse(gate.try_start())
        gate.observe(bridge_instance='bridge', link_session=1)
        self.assertTrue(gate.try_start())
        with patch('time.monotonic', return_value=1e10):
            self.assertTrue(gate.can_run())
        self.assertFalse(gate.observe(bridge_instance='bridge', link_session=1))
        self.assertTrue(gate.started)

    def test_disconnect_before_start_requires_new_button(self):
        gate = ScreenStartGate()
        gate.observe(bridge_instance='bridge', link_session=1)
        gate.disconnect()
        self.assertFalse(gate.try_start())
        gate.observe(bridge_instance='bridge', link_session=2)
        self.assertTrue(gate.try_start())

    def test_disconnect_or_session_change_during_task_latches_error(self):
        for event in ('disconnect', 'session'):
            gate = ScreenStartGate()
            gate.observe(bridge_instance='bridge', link_session=1)
            gate.try_start()
            if event == 'disconnect':
                gate.disconnect()
            else:
                gate.observe(bridge_instance='bridge', link_session=2)
            gate.observe(bridge_instance='bridge', link_session=3)
            self.assertFalse(gate.try_start())
            self.assertIsNotNone(gate.error)


class ManualScreenStartupTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        manual.TaskManagerManualTest.setUpClass()

    def setUp(self):
        self.fixture = manual.TaskManagerManualTest()
        self.fixture.setUp()
        self.n = n = self.fixture.node
        n.startup_gate = McuStartupGate(enabled=False)
        n.screen_start_gate = ScreenStartGate()
        n._screen_start_armed_ns = time.monotonic_ns()
        n._refresh_preview = Mock()

    def tearDown(self):
        self.fixture.tearDown()

    def event(self, **changes):
        data = dict(event='screen_start', received_monotonic_ns=time.monotonic_ns(),
                    received_ns=time.time_ns(), bridge_instance='bridge', link_session=1)
        data.update(changes)
        self.n._screen_start_callback(SimpleNamespace(data=json.dumps(data)))

    def test_manual_keys_skip_qr_and_old_heartbeat_do_not_replace_button(self):
        n = self.n
        n.skip_qr_wait = True
        for sequence in (1, 2, 3):
            n.startup_gate.observe(McuHeartbeat(1, READY, 1, sequence))
        n.state_machine_tick()
        n.trigger_manual_arrive('提前按键')
        n.state_machine_tick()
        self.assertEqual(n.state, 'wait_screen_start')
        n.pub_serial_cmd.publish.assert_not_called()

    def test_one_press_starts_once_without_periodic_heartbeats(self):
        n = self.n
        n._state_idle = Mock(side_effect=lambda: setattr(n, 'state', 'test_running'))
        n._car_reached = n._manual_arrive_requested = n.protocol.is_crane_done = True
        self.event()
        n.state_machine_tick()
        self.assertFalse(n._car_reached)
        self.assertFalse(n._manual_arrive_requested)
        self.assertFalse(n.protocol.is_crane_done)
        self.event()
        with patch('agv_vision.mcu_heartbeat.time.monotonic', return_value=time.monotonic() + 100):
            n.state_machine_tick()
        n._state_idle.assert_called_once()
        self.assertTrue(n.protocol.rawdata_send(10, -20, 1))

    def test_button_while_model_prepares_is_latched_but_old_process_event_is_rejected(self):
        n = self.n
        self.event(received_monotonic_ns=n._screen_start_armed_ns - 1)
        self.assertFalse(n.screen_start_gate.received)
        n._screen_start_armed_ns -= 10_000_000_000
        self.event(received_monotonic_ns=time.monotonic_ns() - 5_000_000_000)
        n._state_idle = Mock(side_effect=lambda: setattr(n, 'state', 'test_running'))
        n.state_machine_tick()
        n._state_idle.assert_called_once()

    def test_button_before_initial_connected_topic_is_not_lost(self):
        n = self.n
        n._bridge_connected = False
        self.event()
        n.state_machine_tick()
        self.assertTrue(n.screen_start_gate.received)
        self.assertFalse(n.screen_start_gate.started)
        n._bridge_status_callback(SimpleNamespace(data='connected'))
        n._state_idle = Mock(side_effect=lambda: setattr(n, 'state', 'test_running'))
        n.state_machine_tick()
        n._state_idle.assert_called_once()

    def test_disconnect_after_start_requires_operator_recovery(self):
        n = self.n
        self.event()
        n.state_machine_tick()
        n._bridge_status_callback(SimpleNamespace(data='disconnected'))
        n.state_machine_tick()
        self.assertEqual(n.state, 'screen_start_error')
        n._bridge_status_callback(SimpleNamespace(data='connected'))
        self.event(link_session=2)
        n.state_machine_tick()
        self.assertEqual(n.state, 'screen_start_error')
        self.assertFalse(n.protocol.rawdata_send(10, -20, 1))

    def test_optional_heartbeat_requires_both_conditions(self):
        n = self.n
        n.startup_gate = McuStartupGate()
        self.event()
        n.state_machine_tick()
        self.assertEqual(n.state, 'wait_mcu_heartbeat')
        for sequence in (1, 2, 3):
            n.startup_gate.observe(McuHeartbeat(1, READY, 1, sequence))
        n._state_idle = Mock(side_effect=lambda: setattr(n, 'state', 'test_running'))
        n.state_machine_tick()
        n._state_idle.assert_called_once()


class TestedScreenStartupTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tested.TestedTaskManagerTest.setUpClass()

    def test_tested_pipeline_also_waits_for_button(self):
        fixture = tested.TestedTaskManagerTest()
        fixture.setUp()
        try:
            n = fixture.node
            n.startup_gate = McuStartupGate(enabled=False)
            n.screen_start_gate = ScreenStartGate()
            n._state_idle = Mock(side_effect=lambda: setattr(n, 'state', 'test_running'))
            n.state_machine_tick()
            self.assertEqual(n.state, 'wait_screen_start')
            n.screen_start_gate.observe(bridge_instance='bridge', link_session=1)
            n.state_machine_tick()
            n.state_machine_tick()
            n._state_idle.assert_called_once()
        finally:
            fixture.tearDown()


class ScreenBridgeTests(unittest.TestCase):
    def test_protocol_button_releases_bridge_and_publishes_durable_event(self):
        p = protocol()
        node = SimpleNamespace(stm32=p, startup_gate=McuStartupGate(enabled=False),
                               screen_start_gate=ScreenStartGate(), _heartbeat_instance='bridge',
                               pub_screen_start=Mock(), get_logger=lambda: Mock())
        node._publish_start_status = lambda: SerialBridgeNode._publish_start_status(node)
        SerialBridgeNode.cmd_callback(node, SimpleNamespace(data='MOVE_ABS 1'))
        p._serial.write.assert_not_called()
        p.on_screen_start = lambda: SerialBridgeNode._on_screen_start(node)
        p._parse_rx_buffer(bytearray(p.RESP_SCREEN_START))
        data = json.loads(node.pub_screen_start.publish.call_args.args[0].data)
        self.assertEqual((data['event'], data['link_session']), ('screen_start', p.ring_shift_session))
        SerialBridgeNode.cmd_callback(node, SimpleNamespace(data='MOVE_ABS 1'))
        self.assertEqual(bytes(p._serial.write.call_args.args[0])[1], 0x21)
        p._serial.write.reset_mock()
        p.ring_shift_channel.link_changed()
        SerialBridgeNode.cmd_callback(node, SimpleNamespace(data='MOVE_ABS 2'))
        p._serial.write.assert_not_called()
        from rclpy.qos import DurabilityPolicy
        self.assertEqual(screen_start_qos().durability, DurabilityPolicy.TRANSIENT_LOCAL)


if __name__ == '__main__':
    unittest.main()
