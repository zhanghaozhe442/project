"""命令行强制启动：真实发送帧、启动互斥及两套状态机的离线联动。"""

import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import serial

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
from agv_vision.mcu_heartbeat import McuStartupGate, McuHeartbeat, FAULT
from agv_vision.screen_start import ScreenStartGate
from agv_vision.serial_bridge_node import SerialBridgeNode
from test_manual_start import bridge
import test_task_manager_manual as manual
import test_task_manager_tested as tested


FORCE_FRAME = bytes.fromhex('39 46 01 00 00 00 00 00 47 FF')


def force_bridge():
    node = bridge()
    node.startup_gate = McuStartupGate(enabled=True)
    node.stm32._serial.write.side_effect = len
    node._force_start_callback = lambda msg: SerialBridgeNode._force_start_callback(node, msg)
    SerialBridgeNode._task_status_callback(node, SimpleNamespace(data='wait_mcu_heartbeat: waiting READY'))
    return node


class ForceBridgeTests(unittest.TestCase):
    def test_frame_is_sent_before_release_and_duplicate_commands_do_not_restart(self):
        node = force_bridge()
        def on_release(msg):
            node.stm32._serial.write.assert_called_once_with(FORCE_FRAME)
            self.assertEqual(json.loads(msg.data)['source'], 'force')
        node.pub_screen_start.publish.side_effect = on_release
        SerialBridgeNode._force_start_callback(node, SimpleNamespace(data=False))
        node.stm32._serial.write.assert_not_called()
        SerialBridgeNode._force_start_callback(node, SimpleNamespace(data=True))
        self.assertTrue(node.startup_gate.can_run())
        self.assertTrue(node.screen_start_gate.can_run())
        self.assertTrue(json.loads(node.pub_start_status.publish.call_args.args[0].data)['forced'])
        for _ in range(3):
            SerialBridgeNode.cmd_callback(node, SimpleNamespace(data='FORCE_START'))
        node.stm32._serial.write.assert_called_once_with(FORCE_FRAME)
        node.pub_screen_start.publish.assert_called_once()
        # 未伪造READY或在线状态；超时不会终止强制启动的本轮。
        SerialBridgeNode._publish_mcu_ready(node)
        self.assertFalse(json.loads(node.pub_mcu_state.publish.call_args.args[0].data)['online'])
        with patch('agv_vision.mcu_heartbeat.time.monotonic', return_value=time.monotonic() + 100):
            SerialBridgeNode.cmd_callback(node, SimpleNamespace(data='MOVE_ABS 1'))
        self.assertEqual(bytes(node.stm32._serial.write.call_args.args[0])[1], 0x21)

    def test_generic_command_entry_accepts_only_no_arguments(self):
        node = force_bridge()
        SerialBridgeNode.cmd_callback(node, SimpleNamespace(data='FORCE_START extra'))
        node.stm32._serial.write.assert_not_called()
        SerialBridgeNode.cmd_callback(node, SimpleNamespace(data='FORCE_START'))
        node.stm32._serial.write.assert_called_once_with(FORCE_FRAME)

    def test_disconnected_force_is_not_queued(self):
        node = force_bridge()
        node.stm32._connected = False
        SerialBridgeNode._force_start_callback(node, SimpleNamespace(data=True))
        self.assertFalse(getattr(node, '_manual_start_pending', False))
        node.stm32._connected = True
        SerialBridgeNode.status_timer_callback(node)
        node.stm32._serial.write.assert_not_called()
        node.pub_screen_start.publish.assert_not_called()

    def test_failed_or_partial_write_never_releases_either_gate(self):
        for failure in ('exception', 'partial', 'flush'):
            with self.subTest(failure=failure):
                node = force_bridge()
                if failure == 'flush':
                    node.stm32._serial.flush.side_effect = serial.SerialException('flush failure')
                else:
                    node.stm32._serial.write.side_effect = (
                        serial.SerialException('test failure') if failure == 'exception' else lambda frame: 3)
                SerialBridgeNode._force_start_callback(node, SimpleNamespace(data=True))
                node.pub_screen_start.publish.assert_not_called()
                self.assertFalse(node.screen_start_gate.received)
                self.assertFalse(node.startup_gate.forced)

    def test_requires_fresh_waiting_task_and_does_not_clear_faults(self):
        for condition in ('stale', 'unknown', 'running', 'done', 'screen_fault', 'heartbeat_fault', 'started'):
            with self.subTest(condition=condition):
                node = force_bridge()
                if condition == 'stale':
                    node._task_status_at -= 4
                elif condition == 'unknown':
                    node._task_phase = None
                elif condition in ('running', 'done'):
                    node._task_phase = 'goto_qr' if condition == 'running' else 'all_done'
                elif condition == 'screen_fault':
                    node.screen_start_gate.error = 'disconnect'
                elif condition == 'heartbeat_fault':
                    node.startup_gate.error = 'disconnect'
                else:
                    node.screen_start_gate.started = True
                SerialBridgeNode._force_start_callback(node, SimpleNamespace(data=True))
                node.stm32._serial.write.assert_not_called()
                node.pub_screen_start.publish.assert_not_called()

    def test_force_cannot_resume_after_disconnect_or_session_change(self):
        for change, screen_enabled in (('disconnect', True), ('session', True), ('session', False)):
            with self.subTest(change=change, screen=screen_enabled):
                node = force_bridge()
                node.screen_start_gate.enabled = screen_enabled
                SerialBridgeNode._force_start_callback(node, SimpleNamespace(data=True))
                node.stm32._serial.write.reset_mock()
                if change == 'disconnect':
                    node.stm32._connected = False
                else:
                    node.stm32.ring_shift_channel.link_changed()
                SerialBridgeNode.status_timer_callback(node)
                node.stm32._connected = True
                SerialBridgeNode.cmd_callback(node, SimpleNamespace(data='MOVE_ABS 1'))
                SerialBridgeNode._force_start_callback(node, SimpleNamespace(data=True))
                node.stm32._serial.write.assert_not_called()

    def test_previous_heartbeat_epoch_does_not_block_explicit_force(self):
        node = force_bridge()
        node.startup_gate.observe(McuHeartbeat(1, FAULT, 3, 1),
                                  bridge_instance='old-bridge', link_session=100)
        SerialBridgeNode._force_start_callback(node, SimpleNamespace(data=True))
        SerialBridgeNode.cmd_callback(node, SimpleNamespace(data='MOVE_ABS 1'))
        self.assertEqual(bytes(node.stm32._serial.write.call_args.args[0])[1], 0x21)


class ForceTaskTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        manual.TaskManagerManualTest.setUpClass()
        tested.TestedTaskManagerTest.setUpClass()

    def test_both_task_entries_force_start_once_without_heartbeat(self):
        for fixture_class in (manual.TaskManagerManualTest, tested.TestedTaskManagerTest):
            for screen_enabled, heartbeat_enabled in ((True, False), (True, True), (False, True)):
                with self.subTest(task=fixture_class.__name__, screen=screen_enabled, heartbeat=heartbeat_enabled):
                    fixture = fixture_class()
                    fixture.setUp()
                    try:
                        node = fixture.node
                        node.startup_gate = McuStartupGate(enabled=heartbeat_enabled)
                        node.screen_start_gate = ScreenStartGate(enabled=screen_enabled)
                        node._screen_start_armed_ns = time.monotonic_ns()
                        node._refresh_preview = Mock()
                        node.state = node._startup_wait_state()
                        node._state_idle = Mock(side_effect=lambda: setattr(node, 'state', 'test_running'))
                        node.state_machine_tick()
                        self.assertFalse(node.startup_gate.started)
                        bridge_node = force_bridge()
                        bridge_node.pub_screen_start.publish.side_effect = node._screen_start_callback
                        SerialBridgeNode._force_start_callback(bridge_node, SimpleNamespace(data=True))
                        node.state_machine_tick()
                        node.state_machine_tick()
                        node._state_idle.assert_called_once()
                        self.assertTrue(node.startup_gate.forced)
                        self.assertTrue(node.protocol.rawdata_send(10, -20, 1))
                        node._bridge_status_callback(SimpleNamespace(data='disconnected'))
                        node.state_machine_tick()
                        self.assertIn('error', node.state)
                        self.assertFalse(node.protocol.rawdata_send(10, -20, 1))
                    finally:
                        fixture.tearDown()

    def test_stale_force_event_does_not_bypass_task_heartbeat(self):
        fixture = manual.TaskManagerManualTest()
        fixture.setUp()
        try:
            node = fixture.node
            node.startup_gate = McuStartupGate()
            node.screen_start_gate = ScreenStartGate()
            node._screen_start_armed_ns = time.monotonic_ns()
            event = dict(event='screen_start', source='force', bridge_instance='test', link_session=0,
                         received_monotonic_ns=node._screen_start_armed_ns - 1)
            node._screen_start_callback(SimpleNamespace(data=json.dumps(event)))
            self.assertFalse(node.startup_gate.forced)
            self.assertFalse(node.screen_start_gate.received)
        finally:
            fixture.tearDown()


if __name__ == '__main__':
    unittest.main()
