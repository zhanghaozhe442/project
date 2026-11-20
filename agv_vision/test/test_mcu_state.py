"""0x25周期状态接收独立于0x45启动开关；不打开相机或串口。"""

from dataclasses import asdict
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
from agv_vision.mcu_heartbeat import McuHeartbeat, McuStatusMonitor, McuStartupGate, INIT, READY, BUSY, FAULT
from agv_vision.screen_start import ScreenStartGate
from agv_vision.serial_protocol import STM32Protocol
from agv_vision.serial_bridge_node import SerialBridgeNode
import test_task_manager_manual as manual


class StatusMonitorTests(unittest.TestCase):
    def test_connected_without_status_is_unknown_not_ready(self):
        state = McuStatusMonitor().snapshot(connected=True, now=0.)
        self.assertFalse(state['online'])
        self.assertFalse(state['ready'])
        self.assertEqual(state['state_name'], 'UNKNOWN')
        self.assertIsNone(state['age_sec'])

    def test_states_update_and_timeout_is_observation_not_latched_error(self):
        monitor = McuStatusMonitor()
        for sequence, value in enumerate((INIT, READY, BUSY, FAULT), 1):
            monitor.observe(McuHeartbeat(1, value, 1, sequence), now=float(sequence))
            state = monitor.snapshot(now=float(sequence))
            self.assertTrue(state['online'])
            self.assertEqual(state['state'], value)
            self.assertEqual(state['ready'], value == READY)
        stale = monitor.snapshot(now=6.)
        self.assertFalse(stale['online'])
        self.assertEqual(stale['state_name'], 'FAULT')
        monitor.observe(McuHeartbeat(1, READY, 1, 5), now=7.)
        self.assertTrue(monitor.snapshot(now=7.)['ready'])

    def test_duplicate_and_old_status_do_not_extend_online_deadline(self):
        monitor = McuStatusMonitor()
        monitor.observe(McuHeartbeat(1, READY, 1, 10), now=0.)
        self.assertFalse(monitor.observe(McuHeartbeat(1, FAULT, 1, 10), now=1.))
        self.assertFalse(monitor.observe(McuHeartbeat(1, BUSY, 1, 9), now=1.5))
        state = monitor.snapshot(now=2.)
        self.assertFalse(state['online'])
        self.assertEqual(state['state_name'], 'READY')
        self.assertEqual(state['age_sec'], 2.)

    def test_wrap_reboot_and_connection_session(self):
        monitor = McuStatusMonitor()
        for sequence in (65535, 0):
            self.assertTrue(monitor.observe(McuHeartbeat(1, BUSY, 1, sequence),
                                            bridge_instance='bridge', link_session=1, now=0.))
        self.assertFalse(monitor.snapshot(link_session=2, now=0.)['online'])
        self.assertTrue(monitor.observe(McuHeartbeat(1, INIT, 2, 0),
                                        bridge_instance='bridge', link_session=2, now=1.))
        self.assertEqual(monitor.snapshot(now=1.)['state_name'], 'INIT')
        monitor.disconnect()
        self.assertEqual(monitor.snapshot(now=1.)['state_name'], 'UNKNOWN')


class BridgeStatusTests(unittest.TestCase):
    def setUp(self):
        protocol = STM32Protocol()
        protocol._connected = True
        protocol._serial = Mock(is_open=True)
        self.n = SimpleNamespace(stm32=protocol, startup_gate=McuStartupGate(enabled=False),
                                 mcu_status_monitor=McuStatusMonitor(), screen_start_gate=ScreenStartGate(),
                                 _heartbeat_instance='bridge', pub_mcu_heartbeat=Mock(), pub_mcu_ready=Mock(),
                                 pub_mcu_state=Mock(), pub_screen_start=Mock(), pub_status=Mock(),
                                 get_logger=lambda: Mock())
        self.n._publish_mcu_ready = lambda: SerialBridgeNode._publish_mcu_ready(self.n)
        self.n._publish_start_status = lambda: SerialBridgeNode._publish_start_status(self.n)

    def state(self):
        return json.loads(self.n.pub_mcu_state.publish.call_args.args[0].data)

    def test_periodic_state_is_published_while_button_is_closed_without_transmitting(self):
        n = self.n
        n._publish_mcu_ready()
        self.assertFalse(n.pub_mcu_ready.publish.call_args.args[0].data)
        for sequence, value in enumerate((INIT, READY, BUSY, FAULT), 1):
            SerialBridgeNode._on_mcu_heartbeat(n, McuHeartbeat(1, value, 1, sequence))
            self.assertEqual(self.state()['state'], value)
            self.assertEqual(self.state()['ready'], value == READY)
            self.assertTrue(self.state()['online'])
            self.assertFalse(n.screen_start_gate.received)
            SerialBridgeNode.cmd_callback(n, SimpleNamespace(data='MOVE_ABS 1'))
        n.stm32._serial.write.assert_not_called()

    def test_timer_refresh_marks_stale_without_changing_screen_latch(self):
        n = self.n
        SerialBridgeNode._on_mcu_heartbeat(n, McuHeartbeat(1, READY, 1, 1))
        SerialBridgeNode._on_screen_start(n)
        SerialBridgeNode.cmd_callback(n, SimpleNamespace(data='MOVE_ABS 1'))
        self.assertTrue(n.screen_start_gate.started)
        with patch('agv_vision.mcu_heartbeat.time.monotonic', return_value=n.mcu_status_monitor.last_seen + 3.):
            SerialBridgeNode.status_timer_callback(n)
        self.assertFalse(self.state()['online'])
        self.assertFalse(n.pub_mcu_ready.publish.call_args.args[0].data)
        self.assertTrue(n.screen_start_gate.can_run())
        SerialBridgeNode._on_mcu_heartbeat(n, McuHeartbeat(1, BUSY, 1, 2))
        self.assertEqual(self.state()['state_name'], 'BUSY')
        self.assertTrue(self.state()['online'])
        self.assertTrue(n.screen_start_gate.can_run())
        n.stm32._connected = False
        SerialBridgeNode.status_timer_callback(n)
        self.assertEqual(self.state()['state_name'], 'UNKNOWN')
        self.assertFalse(self.state()['online'])


class TaskStatusTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        manual.TaskManagerManualTest.setUpClass()

    def test_callback_updates_status_without_auto_opening_screen_switch(self):
        fixture = manual.TaskManagerManualTest()
        fixture.setUp()
        try:
            n = fixture.node
            n.startup_gate = McuStartupGate(enabled=False)
            n.screen_start_gate = ScreenStartGate()
            n._refresh_preview = Mock()
            for sequence, value in enumerate((INIT, READY, BUSY, FAULT), 1):
                data = asdict(McuHeartbeat(1, value, 1, sequence))
                data.update(received_ns=time.time_ns(), received_monotonic_ns=time.monotonic_ns(),
                            bridge_instance='bridge', link_session=1)
                n._mcu_heartbeat_callback(SimpleNamespace(data=json.dumps(data)))
                self.assertEqual(n.mcu_status_monitor.snapshot()['state'], value)
                n.state_machine_tick()
                self.assertEqual(n.state, 'wait_screen_start')
            n.pub_serial_cmd.publish.assert_not_called()
        finally:
            fixture.tearDown()


if __name__ == '__main__':
    unittest.main()
