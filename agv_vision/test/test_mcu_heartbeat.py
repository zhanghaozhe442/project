"""启动心跳门槛：协议解析、一次启动、断线/重放及ROS串口桥回归。"""

from dataclasses import asdict
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT),str(ROOT/'test')]
from agv_vision.mcu_heartbeat import (McuHeartbeat,McuStartupGate,encode_heartbeat,decode_heartbeat,
                                     INIT,READY,BUSY,FAULT)
from agv_vision.serial_protocol import STM32Protocol
from agv_vision.serial_bridge_node import SerialBridgeNode
import test_task_manager_manual as fixtures
import test_task_manager_tested as tested_fixtures


class HeartbeatWireTests(unittest.TestCase):
    def protocol(self):
        p=STM32Protocol(); p._connected=True; p._serial=Mock(is_open=True)
        return p

    def test_document_example_and_ff_payload_are_exact(self):
        self.assertEqual(encode_heartbeat(0x1234,1).hex(' '),'39 25 01 01 34 12 01 00 02 ff')
        for seq in (0,1,65535):
            self.assertEqual(decode_heartbeat(encode_heartbeat(65535,seq)),McuHeartbeat(1,READY,65535,seq))

    def test_mixed_old_responses_and_fragmented_heartbeat_do_not_confuse_flags(self):
        p=self.protocol()
        p.on_car_reached=Mock(); p.on_crane_done=Mock(); p.on_mcu_heartbeat=Mock()
        raw=encode_heartbeat(65535,65535)
        buffer=bytearray()
        for chunk in (b'\x12',raw[:1],raw[1:4],raw[4:7],raw[7:]):
            buffer.extend(chunk); p._parse_rx_buffer(buffer)
        p.on_mcu_heartbeat.assert_called_once_with(McuHeartbeat(1,READY,65535,65535))
        p.on_car_reached.assert_not_called(); p.on_crane_done.assert_not_called()
        self.assertFalse(p.is_car_reached); self.assertFalse(p.is_crane_done)
        buffer.extend(p.RESP_CRANE_DONE+p.RESP_MOVE_DONE)
        p._parse_rx_buffer(buffer)
        p.on_crane_done.assert_called_once(); p.on_car_reached.assert_called_once()

    def test_crc_tail_version_state_and_boot_zero_are_rejected(self):
        for index,value in ((8,0x7f),(9,0),(2,2),(3,9),(4,0)):
            p=self.protocol(); p.on_mcu_heartbeat=Mock()
            raw=bytearray(encode_heartbeat(1,1)); raw[index]=value
            if index not in (8,9): raw[8]=p._calc_xor(raw[1:8])
            p._parse_rx_buffer(raw)
            p.on_mcu_heartbeat.assert_not_called()
            self.assertIsNone(p.last_mcu_heartbeat)

    def test_partial_heartbeat_survives_serial_read_timeout(self):
        p=self.protocol(); p.on_mcu_heartbeat=Mock()
        raw=encode_heartbeat(1,1)
        chunks=iter((raw[:4],b'',raw[4:]))
        def read(_):
            try: return next(chunks)
            except StopIteration:
                p._rx_running=False
                return b''
        p._serial.read.side_effect=read; p._rx_running=True; p._rx_loop()
        p.on_mcu_heartbeat.assert_called_once_with(McuHeartbeat(1,READY,1,1))


class StartupGateTests(unittest.TestCase):
    def arm(self,gate,boot=1,start=0.):
        for seq in (1,2,3): gate.observe(McuHeartbeat(1,READY,boot,seq),now=start+(seq-1)*.5)

    def test_no_heartbeat_never_auto_starts_on_timeout(self):
        gate=McuStartupGate()
        for now in (0.,2.,100.,3600.): self.assertFalse(gate.try_start(now))

    def test_three_independent_ready_frames_start_once(self):
        gate=McuStartupGate()
        for seq in (1,2):
            gate.observe(McuHeartbeat(1,READY,1,seq),now=seq*.5)
            self.assertFalse(gate.try_start(seq*.5))
        gate.observe(McuHeartbeat(1,READY,1,3),now=1.5)
        self.assertTrue(gate.try_start(1.5))
        gate.observe(McuHeartbeat(1,READY,1,4),now=2.)
        self.assertTrue(gate.started); self.assertTrue(gate.can_run(2.))

    def test_duplicate_and_old_sequences_do_not_vote_or_refresh(self):
        gate=McuStartupGate()
        for now in (0.,.5,1.): gate.observe(McuHeartbeat(1,READY,1,10),now=now)
        self.assertEqual(gate.ready_count,1); self.assertEqual(gate.last_seen,0.)
        self.assertFalse(gate.try_start(2.1))
        self.assertFalse(gate.observe(McuHeartbeat(1,READY,1,9),now=2.2))

    def test_sequence_wrap_is_fresh(self):
        gate=McuStartupGate()
        for i,seq in enumerate((65534,65535,0)):
            gate.observe(McuHeartbeat(1,READY,1,seq),now=i*.5)
        self.assertTrue(gate.try_start(1.))

    def test_init_busy_and_fault_cannot_start(self):
        for state in (INIT,BUSY,FAULT):
            gate=McuStartupGate()
            for seq in (1,2,3): gate.observe(McuHeartbeat(1,state,1,seq),now=.5*seq)
            self.assertFalse(gate.try_start(1.5))

    def test_boot_change_while_waiting_requires_new_confirmation(self):
        gate=McuStartupGate()
        gate.observe(McuHeartbeat(1,READY,1,1),now=0.)
        gate.observe(McuHeartbeat(1,READY,1,2),now=.5)
        gate.observe(McuHeartbeat(1,READY,2,1),now=1.)
        self.assertEqual(gate.ready_count,1); self.assertFalse(gate.try_start(1.))

    def test_long_gap_resets_prestart_confirmation(self):
        gate=McuStartupGate(); self.arm(gate)
        gate.observe(McuHeartbeat(1,READY,1,4),now=3.5)
        self.assertEqual(gate.ready_count,1); self.assertFalse(gate.try_start(3.5))

    def test_running_busy_is_healthy_but_lost_heartbeat_latches_error(self):
        gate=McuStartupGate(); self.arm(gate); gate.try_start(1.)
        gate.observe(McuHeartbeat(1,BUSY,1,4),now=1.5)
        self.assertTrue(gate.can_run(1.5)); self.assertFalse(gate.can_run(3.6))
        gate.observe(McuHeartbeat(1,READY,1,5),now=3.7)
        self.assertFalse(gate.can_run(3.7))

    def test_restart_fault_and_disconnect_after_start_cannot_auto_resume(self):
        for event in ('boot','fault','disconnect'):
            gate=McuStartupGate(); self.arm(gate); gate.try_start(1.)
            if event=='boot': gate.observe(McuHeartbeat(1,READY,2,1),now=1.5)
            elif event=='fault': gate.observe(McuHeartbeat(1,FAULT,1,4),now=1.5)
            else: gate.disconnect()
            self.arm(gate,boot=3,start=2.)
            self.assertFalse(gate.can_run(3.))


class TaskStartupTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): fixtures.TaskManagerManualTest.setUpClass()

    def setUp(self):
        self.fixture=fixtures.TaskManagerManualTest(); self.fixture.setUp()
        self.n=self.fixture.node; self.n.startup_gate=McuStartupGate()
        self.n._refresh_preview=Mock()

    def tearDown(self): self.fixture.tearDown()

    def ready(self):
        for seq in (1,2,3): self.n.startup_gate.observe(McuHeartbeat(1,READY,1,seq))

    def test_connected_uart_and_manual_keys_do_not_bypass_heartbeat(self):
        n=self.n
        n.skip_qr_wait=True
        for _ in range(4): n.state_machine_tick()
        n.trigger_manual_arrive('测试提前按键')
        n.state_machine_tick()
        self.assertEqual(n.state,'wait_mcu_heartbeat')
        n.pub_serial_cmd.publish.assert_not_called()
        self.assertIsNone(n.flow)

    def test_ready_releases_idle_only_once_and_discards_stale_completion_flags(self):
        n=self.n; n._state_idle=Mock(wraps=n._state_idle)
        n.state_machine_tick(); self.ready()
        n._car_reached=True; n._manual_arrive_requested=True; n.protocol.is_crane_done=True
        n.state_machine_tick()
        self.assertEqual(n.state,fixtures.manager.STATE_GOTO_QR)
        self.assertFalse(n._car_reached); self.assertFalse(n._manual_arrive_requested)
        self.assertFalse(n.protocol.is_crane_done)
        n.startup_gate.observe(McuHeartbeat(1,READY,1,4))
        n.state_machine_tick()
        n._state_idle.assert_called_once()

    def test_protocol_commands_are_blocked_until_gate_starts(self):
        n=self.n
        self.assertFalse(n.protocol.rawdata_send(1,2,1))
        self.ready(); n.state_machine_tick()
        self.assertTrue(n.protocol.rawdata_send(1,2,1))
        with patch('agv_vision.mcu_heartbeat.time.monotonic',return_value=n.startup_gate.last_seen+3.):
            self.assertFalse(n.protocol.rawdata_send(1,2,1))
            n.state_machine_tick()
        self.assertEqual(n.state,'mcu_heartbeat_error')

    def test_stale_ros_heartbeat_and_repeated_event_do_not_arm(self):
        n=self.n
        data=asdict(McuHeartbeat(1,READY,1,1))
        data.update(received_ns=time.time_ns(),received_monotonic_ns=time.monotonic_ns()-3_000_000_000)
        n._mcu_heartbeat_callback(SimpleNamespace(data=json.dumps(data)))
        self.assertEqual(n.startup_gate.ready_count,0)
        data['received_monotonic_ns']=time.monotonic_ns()
        for _ in range(3): n._mcu_heartbeat_callback(SimpleNamespace(data=json.dumps(data)))
        self.assertEqual(n.startup_gate.ready_count,1)

    def test_ros_queue_delay_does_not_extend_heartbeat_deadline(self):
        n=self.n
        receipt=time.monotonic_ns()-1_000_000_000
        data=asdict(McuHeartbeat(1,READY,1,1))
        data.update(received_ns=time.time_ns(),received_monotonic_ns=receipt)
        n._mcu_heartbeat_callback(SimpleNamespace(data=json.dumps(data)))
        self.assertAlmostEqual(n.startup_gate.last_seen,receipt/1e9)


class TestedStartupTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): tested_fixtures.TestedTaskManagerTest.setUpClass()

    def setUp(self):
        self.fixture=tested_fixtures.TestedTaskManagerTest(); self.fixture.setUp()
        self.n=self.fixture.node; self.n.startup_gate=McuStartupGate()

    def tearDown(self): self.fixture.tearDown()

    def test_tested_pipeline_also_waits_and_runs_idle_once(self):
        n=self.n; n._state_idle=Mock()
        n.state_machine_tick()
        self.assertEqual(n.state,'wait_mcu_heartbeat')
        n._state_idle.assert_not_called(); n.pub_serial_cmd.publish.assert_not_called()
        for seq in (1,2,3): n.startup_gate.observe(McuHeartbeat(1,READY,1,seq))
        n._state_idle.side_effect=lambda:setattr(n,'state','test_started')
        n.state_machine_tick(); n.state_machine_tick()
        n._state_idle.assert_called_once()


class BridgeHeartbeatTests(unittest.TestCase):
    def test_bridge_publishes_heartbeat_but_blocks_commands_before_ready(self):
        p=STM32Protocol(); p._connected=True; p._serial=Mock(is_open=True)
        node=SimpleNamespace(stm32=p,startup_gate=McuStartupGate(),_heartbeat_instance='bridge-test',
                             pub_mcu_heartbeat=Mock(),pub_mcu_ready=Mock(),get_logger=lambda:Mock())
        node._publish_mcu_ready=lambda:SerialBridgeNode._publish_mcu_ready(node)
        SerialBridgeNode.cmd_callback(node,SimpleNamespace(data='MOVE_ABS 1'))
        p._serial.write.assert_not_called()
        for seq in (1,2,3): SerialBridgeNode._on_mcu_heartbeat(node,McuHeartbeat(1,READY,1,seq))
        self.assertEqual(node.pub_mcu_heartbeat.publish.call_count,3)
        self.assertTrue(node.pub_mcu_ready.publish.call_args.args[0].data)
        SerialBridgeNode.cmd_callback(node,SimpleNamespace(data='MOVE_ABS 1'))
        self.assertEqual(bytes(p._serial.write.call_args.args[0])[1],0x21)
        self.assertTrue(node.startup_gate.started)
        p._serial.write.reset_mock()
        p.ring_shift_channel.link_changed()
        SerialBridgeNode.cmd_callback(node,SimpleNamespace(data='MOVE_ABS 2'))
        p._serial.write.assert_not_called()
        self.assertIsNotNone(node.startup_gate.error)


if __name__=='__main__': unittest.main()
