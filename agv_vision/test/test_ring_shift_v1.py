"""环间粗移接口v1：内存协议/串口桥/工位动作回归，不连接实车。"""

import contextlib
import io
import json
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
from agv_vision.mcu_heartbeat import McuHeartbeat, McuStatusMonitor, McuStartupGate, encode_heartbeat, READY, BUSY, FAULT
from agv_vision.ring_shift_protocol import (encode_ring_shift, decode_ring_shift_status, RingShiftStatus,
                                           WAIT_TAIL, RUNNING, DONE, REJECTED, FAILED, CANCELLED, STATE_NAMES)
from agv_vision.ring_shift_controller import RingShiftController
from agv_vision.serial_protocol import STM32Protocol
from agv_vision.serial_bridge_node import SerialBridgeNode
from agv_vision.ring_process_task import RingProcessTask, legacy


def protocol():
    result = STM32Protocol()
    result._connected, result._serial = True, Mock(is_open=True)
    return result


def status_frame(request=1, state=DONE, reason=0, zone=3):
    body = bytes([0x24, request, state, reason, zone, 0, 0])
    return b'\x39' + body + bytes([STM32Protocol._calc_xor(body), 0xff])


class WireTests(unittest.TestCase):
    def test_bridge_rejects_invalid_shift_commands_without_writing(self):
        for command in ('RING_SHIFT 0 -300 30','RING_SHIFT 0 -300 30 1 extra',
                        'RING_SHIFT 1 2 30 1','RING_SHIFT 0 601 30 1',
                        'RING_SHIFT 0 nan 30 1','RING_SHIFT 0 -300 256 1','RING_SHIFT 0 -300 30 0'):
            p=protocol(); logger=Mock()
            bridge=SimpleNamespace(stm32=p,get_logger=lambda:logger)
            SerialBridgeNode.cmd_callback(bridge,SimpleNamespace(data=command))
            p._serial.write.assert_not_called()
            logger.error.assert_called_once()

    def test_document_examples_are_exact(self):
        self.assertEqual(encode_ring_shift(0,-300,30,1).hex(' '),'39 23 00 00 d4 fe 1e 01 16 ff')
        self.assertEqual(encode_ring_shift(300,0,30,2).hex(' '),'39 23 2c 01 00 00 1e 02 12 ff')
        self.assertEqual(decode_ring_shift_status(bytes.fromhex('39 24 01 03 00 03 00 00 25 ff')),
                         RingShiftStatus(1,DONE,0,3))

    def test_encoder_rejects_illegal_axis_bounds_and_sequence(self):
        for values in ((0,0,30,1),(1,2,30,1),(0,601,30,1),(0,float('nan'),30,1),
                       (0,30,256,1),(0,30,True,1),(0,30,30,0),(0,30,30,256)):
            with self.subTest(values=values), self.assertRaises(ValueError):
                encode_ring_shift(*values)

    def test_stream_parser_handles_partial_ff_payload_noise_and_old_responses(self):
        p=protocol(); p.ring_shift(0,-300,30,255)
        callbacks=[Mock(),Mock(),Mock()]
        p.on_car_reached,p.on_rotate_reached,p.on_crane_done=callbacks
        received=Mock(); p.on_ring_shift_status=received
        raw=status_frame(255)
        buffer=bytearray()
        for chunk in (b'\x01',raw[:1],raw[1:4],raw[4:7],raw[7:]):
            buffer.extend(chunk); p._parse_rx_buffer(buffer)
        received.assert_called_once_with(RingShiftStatus(255,DONE,0,3))
        for callback in callbacks: callback.assert_not_called()
        self.assertFalse(p.is_car_reached); self.assertFalse(p.is_crane_done)
        for old in (p.RESP_MOVE_DONE,p.RESP_ROTATE_DONE,p.RESP_CRANE_DONE):
            buffer.extend(old); p._parse_rx_buffer(buffer)
        for callback in callbacks: callback.assert_called_once()

    def test_bad_checksum_tail_reserved_or_status_never_emit_success(self):
        for index in (8,9,6,3):
            p=protocol(); p.ring_shift(0,-300,30,1); p.on_ring_shift_status=Mock()
            raw=bytearray(status_frame()); raw[index]^=0x80
            p._parse_rx_buffer(raw)
            p.on_ring_shift_status.assert_not_called()
            self.assertFalse(p.is_car_reached); self.assertFalse(p.is_crane_done)
            self.assertEqual(p.pop_ring_shift_statuses(),[])

    def test_shift_blocks_visual_and_only_matching_done_can_resume(self):
        p=protocol(); p.ring_shift(0,-300,30,1)
        self.assertFalse(p.rawdata_send(1,2,1)); self.assertFalse(p.circle_centre_send(1,2,1))
        p._parse_rx_buffer(bytearray(status_frame(2)))
        self.assertFalse(p.release_ring_shift(1))
        p._parse_rx_buffer(bytearray(status_frame(1,zone=4)))
        self.assertFalse(p.release_ring_shift(1))
        p._parse_rx_buffer(bytearray(status_frame(1)))
        self.assertTrue(p.release_ring_shift(1)); self.assertTrue(p.rawdata_send(1,2,1))

    def test_duplicate_request_keeps_payload_and_cannot_start_another_request(self):
        p=protocol(); p.ring_shift(0,-300,30,1); p.ring_shift(0,-300,30,1)
        frames=[bytes(c.args[0]) for c in p._serial.write.call_args_list]
        self.assertEqual(frames[0],frames[1])
        with self.assertRaises(RuntimeError): p.ring_shift(0,-200,30,1)
        with self.assertRaises(RuntimeError): p.ring_shift(0,-300,30,2)

    def test_request_ids_wrap_without_using_zero(self):
        p=protocol(); p.ring_shift_channel.sequence=254
        self.assertEqual([p.allocate_ring_shift_id(),p.allocate_ring_shift_id()],[255,1])


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.p=protocol()
        self.c=RingShiftController(zone=3,full_displacement_mm=-300,ratio=.7,time_ds=30)
        self.c.record_completion(3)

    def start(self):
        self.assertTrue(self.c.update(1,{},self.p,now=0.))

    def status(self,state,reason=0,zone=3,stamp=0,request=1):
        self.p.ring_shift_channel.push(RingShiftStatus(request,state,reason,zone),stamp)

    def test_unconfigured_or_unaligned_or_already_visible_never_moves(self):
        for c in (RingShiftController(),RingShiftController(full_displacement_mm=-300)):
            self.assertTrue(c.update(1,{2:(0,0),3:(150,0)},self.p,now=0.))
        self.assertFalse(self.c.update(1,{1:(0,0)},self.p,now=0.))
        self.p._serial.write.assert_not_called()

    def test_process_and_storage_use_separate_field_axes_and_reverse_sign(self):
        for zone,full,source,target,expected in ((3,-300,3,1,(0,-210)),(3,-300,1,3,(0,210)),
                                               (4,400,3,1,(280,0)),(4,400,1,3,(-280,0))):
            p=protocol(); c=RingShiftController(zone,full); c.record_completion(source)
            c.update(target,{},p,now=0.)
            wire=bytes(p._serial.write.call_args.args[0])
            self.assertEqual(struct.unpack('<hhBB',wire[2:8])[:2],expected)
            self.assertEqual(wire[1],0x23)

    def test_adjacent_distance_requires_confirmation_and_scales_duration(self):
        self.c.update(2,{},self.p,now=0.); self.p._serial.write.assert_not_called()
        self.c.equal_spacing=True; self.c.update(2,{},self.p,now=0.)
        self.assertEqual(struct.unpack('<hhBB',bytes(self.p._serial.write.call_args.args[0])[2:8]),(0,-105,15,1))

    def test_limit_is_not_bypassed_by_splitting(self):
        self.c.full_displacement_mm=-1000; self.start()
        self.assertEqual(self.c.state,'ERROR'); self.p._serial.write.assert_not_called()

    def test_debounce_requires_consecutive_missing_frames_and_time(self):
        c=RingShiftController(zone=4,full_displacement_mm=-300,ratio=.7,equal_spacing=True,
                              missing_frames=5,missing_sec=1.0)
        c.record_completion(2)
        # 刚切到3号环：未满5帧/1秒，不发0x23，也不阻塞视觉。
        for i in range(4):
            self.assertFalse(c.update(3,{},self.p,now=i*.1))
        self.p._serial.write.assert_not_called()
        # 中途出现一次即清零计数（环号刚确认）。
        self.assertFalse(c.update(3,{3:(0,0)},self.p,now=.5))
        for i in range(5):
            self.assertFalse(c.update(3,{},self.p,now=.6+i*.1))
        self.p._serial.write.assert_not_called()  # 满5帧但只缺0.4秒
        # 连续缺失满5帧且满1秒，才发0x23。
        self.assertTrue(c.update(3,{},self.p,now=1.7))
        self.assertEqual(bytes(self.p._serial.write.call_args.args[0])[1],0x23)

    def test_from_args_enables_default_debounce(self):
        args=SimpleNamespace(storage_3_to_1_dx_mm=-300.,shift_ratio=.7,shift_time_ds=0,
                             shift_equal_spacing_confirmed=True)
        c=RingShiftController.from_args(args,zone=4)
        self.assertEqual((c.missing_frames,c.missing_sec,c.speed_mm_s),(10,1.0,500.0))

    def test_speed_150_converts_distance_to_time_ds(self):
        c=RingShiftController(zone=4,full_displacement_mm=-300,ratio=.7,equal_spacing=True,speed_mm_s=150.0)
        c.record_completion(2)
        c.update(3,{},self.p,now=0.)
        wire=bytes(self.p._serial.write.call_args.args[0])
        # 2->3 半距: -300 * 0.7 * (-0.5) = +105mm @ 150mm/s -> 0.7s -> time_ds=7
        self.assertEqual(struct.unpack('<hhBB',wire[2:8]),(105,0,7,1))

    def test_no_ack_retries_same_request_only_then_latches_error(self):
        self.start()
        for now in (.51,1.02,1.53,50.): self.c.update(1,{},self.p,now=now)
        frames=[bytes(call.args[0]) for call in self.p._serial.write.call_args_list]
        self.assertEqual(len(frames),3); self.assertEqual(len(set(frames)),1)
        self.assertEqual(self.c.state,'ERROR'); self.assertTrue(self.p.ring_shift_channel.block_visual)

    def test_wait_and_running_never_assume_done_from_time_or_legacy_flags(self):
        self.start(); self.status(WAIT_TAIL)
        self.c.update(1,{1:(0,0)},self.p,now=.1); self.assertEqual(self.c.state,'WAIT_TAIL')
        self.status(RUNNING); self.c.update(1,{},self.p,now=.2)
        self.p.is_car_reached=self.p.is_crane_done=True
        self.c.update(1,{1:(0,0)},self.p,now=5.)
        self.assertEqual(self.c.state,'RUNNING'); self.assertFalse(self.c.completed)

    def test_done_drops_old_frame_and_missing_target_does_not_append_moves(self):
        self.start(); self.status(DONE,stamp=100)
        self.assertTrue(self.c.update(1,{1:(0,0)},self.p,now=.5,frame_stamp_ns=99))
        self.assertTrue(self.c.completed)
        self.assertTrue(self.c.update(1,{1:(0,0)},self.p,now=.6,frame_stamp_ns=99))
        for now in (1.,2.,50.):
            self.assertTrue(self.c.update(1,{},self.p,now=now,frame_stamp_ns=101))
        self.assertEqual(self.p._serial.write.call_count,1)
        self.assertFalse(self.c.update(1,{1:(0,0)},self.p,now=51.,frame_stamp_ns=101))
        self.assertFalse(self.p.ring_shift_channel.block_visual)

    def test_failed_cancelled_and_sequence_conflict_keep_visual_blocked(self):
        for state,reason in ((FAILED,6),(CANCELLED,9),(REJECTED,7)):
            self.setUp(); self.start(); self.status(state,reason)
            self.assertTrue(self.c.update(1,{1:(0,0)},self.p,now=.2))
            self.assertTrue(self.c.update(1,{1:(0,0)},self.p,now=10.))
            self.assertTrue(self.p.ring_shift_channel.block_visual)

    def test_rejected_releases_request_without_done_or_automatic_retry(self):
        self.start(); self.status(REJECTED,2)
        self.assertTrue(self.c.update(1,{},self.p,now=.2))
        self.assertEqual(self.c.state,'REJECTED')
        self.assertIsNone(self.c.pending)
        self.assertIsNone(self.c._request_id)
        self.assertIsNone(self.p.ring_shift_channel.pending)
        self.assertFalse(self.p.ring_shift_channel.block_visual)
        self.assertFalse(self.c.completed)
        self.assertEqual(self.c.reference_ring,3)
        for now in (1.,10.,50.):
            self.assertTrue(self.c.update(1,{},self.p,now=now))
        self.assertEqual(self.p._serial.write.call_count,1)
        self.assertFalse(self.c.update(1,{1:(0,0)},self.p,now=51.))
        self.assertTrue(self.p.circle_centre_send(1,2,1))

    def test_late_rejected_can_release_request_after_ack_timeout(self):
        self.start()
        for now in (.51,1.02,1.53): self.c.update(1,{},self.p,now=now)
        self.assertEqual(self.c.state,'ERROR')
        self.status(REJECTED,2)
        self.c.update(1,{},self.p,now=2.)
        self.assertEqual(self.c.state,'REJECTED')
        self.assertIsNone(self.c.pending)
        self.assertFalse(self.p.ring_shift_channel.block_visual)
        self.assertEqual(self.p._serial.write.call_count,3)

    def test_unmatched_rejection_cannot_release_request(self):
        self.start()
        for request,zone in ((2,3),(1,4)):
            self.status(REJECTED,2,request=request,zone=zone)
            self.c.update(1,{},self.p,now=.1)
        self.assertIsNotNone(self.c.pending)
        self.assertTrue(self.p.ring_shift_channel.block_visual)

    def test_shift_done_does_not_clear_independent_action_completion(self):
        self.start()
        self.p.is_crane_done=True
        self.status(DONE)
        self.c.update(1,{},self.p,now=.2)
        self.assertTrue(self.p.is_crane_done)

    def test_link_change_never_replays_request(self):
        self.start(); self.p.ring_shift_channel.link_changed()
        self.c.update(1,{1:(0,0)},self.p,now=.2)
        self.assertEqual(self.c.state,'RECOVERY'); self.assertEqual(self.p._serial.write.call_count,1)

    def test_missing_terminal_queries_same_request_and_never_times_into_success(self):
        self.start(); self.status(RUNNING)
        self.c.update(1,{},self.p,now=.1)
        deadline=self.c.pending['deadline']
        for now in (deadline+.1,deadline+.7,deadline+1.3):
            self.c.update(1,{1:(0,0)},self.p,now=now)
        frames=[bytes(call.args[0]) for call in self.p._serial.write.call_args_list]
        self.assertEqual(len(frames),3); self.assertEqual(len(set(frames)),1)
        self.assertEqual(self.c.state,'ERROR'); self.assertFalse(self.c.completed)

    def test_duplicate_done_does_not_extend_frame_cutoff_or_reopen_motion(self):
        self.start(); self.status(DONE,stamp=100)
        self.c.update(1,{},self.p,now=.1)
        self.assertFalse(self.p.ring_shift_channel.push(RingShiftStatus(1,DONE,0,3),stamp_ns=200))
        self.assertEqual(self.p.ring_shift_channel.done_stamp_ns,100)
        self.assertFalse(self.c.update(1,{1:(0,0)},self.p,now=.2,frame_stamp_ns=101))

    def test_failed_waits_during_fault_then_resumes_and_retries_invisible_target_on_normal_heartbeat(self):
        # 复现实车2->1->3场景：1->3发0x23后WAIT_TAIL->FAILED(reason=5)，心跳进FAULT等待，恢复BUSY/READY后重发粗移。
        c=RingShiftController(zone=3,full_displacement_mm=-300.,ratio=.7,speed_mm_s=300.,
                              missing_frames=2,missing_sec=.5)
        c.record_completion(1)
        self.p.mcu_status_monitor.observe(McuHeartbeat(1,BUSY,0x00e0,10),
                                          link_session=self.p.ring_shift_session,now=0.)
        self.assertFalse(c.update(3,{},self.p,now=0.))
        self.assertTrue(c.update(3,{},self.p,now=.6))
        self.assertEqual(struct.unpack('<hhBB',bytes(self.p._serial.write.call_args.args[0])[2:8]),(0,210,7,1))
        self.p._parse_rx_buffer(bytearray(status_frame(1,WAIT_TAIL,0,3)))
        self.assertTrue(c.update(3,{},self.p,now=.65))
        self.assertEqual(c.state,'WAIT_TAIL')
        self.p._parse_rx_buffer(bytearray(status_frame(1,FAILED,5,3)))
        self.assertTrue(c.update(3,{},self.p,now=.8))
        self.assertEqual(c.state,'FAILED')
        self.assertTrue(self.p.ring_shift_channel.block_visual)
        # 暂停/故障期间持续收到0x25 FAULT，保持FAILED等待，不狂发0x23也不放行0x31。
        for i in range(1,6):
            self.p.mcu_status_monitor.observe(McuHeartbeat(1,FAULT,0x00e0,10+i),
                                              link_session=self.p.ring_shift_session,now=.8+i*.5)
            self.assertTrue(c.update(3,{3:(5.,-30.)},self.p,now=.8+i*.5))
            self.assertEqual(c.state,'FAILED')
            self.assertFalse(self.p.circle_centre_send(5,-30,3))
        self.assertEqual(self.p._serial.write.call_count,1)
        # 下位机解除暂停/故障，连续2帧READY/BUSY确认正常 -> 自动恢复并重发1->3粗移(request=2)。
        self.p.mcu_status_monitor.observe(McuHeartbeat(1,READY,0x00e0,20),
                                          link_session=self.p.ring_shift_session,now=4.0)
        self.assertTrue(c.update(3,{},self.p,now=4.0))
        self.assertEqual(c.state,'FAILED')
        self.p.mcu_status_monitor.observe(McuHeartbeat(1,READY,0x00e0,21),
                                          link_session=self.p.ring_shift_session,now=4.5)
        self.assertFalse(c.update(3,{},self.p,now=4.5))
        self.assertTrue(c.resumed)
        self.assertEqual(c.state,'IDLE')
        self.assertFalse(self.p.ring_shift_channel.block_visual)
        self.assertTrue(c.update(3,{},self.p,now=5.1))
        self.assertEqual(struct.unpack('<hhBB',bytes(self.p._serial.write.call_args.args[0])[2:8]),(0,210,7,2))

    def test_failed_during_visual_adjustment_pauses_then_resumes_on_normal(self):
        # 视觉微调期间收到0x24 FAILED：进入等待屏蔽0x31，收到正常0x25后恢复微调。
        self.p._parse_rx_buffer(bytearray(status_frame(1,FAILED,5,3)))
        self.assertTrue(self.c.update(2,{2:(10.,-33.)},self.p,allow_search=False,now=1.0))
        self.assertEqual(self.c.state,'FAILED')
        self.assertFalse(self.p.circle_centre_send(10,-33,1))
        self.p.mcu_status_monitor.observe(McuHeartbeat(1,FAULT,1,1),
                                          link_session=self.p.ring_shift_session,now=1.5)
        self.assertTrue(self.c.update(2,{2:(10.,-33.)},self.p,allow_search=False,now=1.5))
        for seq,t in ((2,2.0),(3,2.5)):
            self.p.mcu_status_monitor.observe(McuHeartbeat(1,BUSY,1,seq),
                                              link_session=self.p.ring_shift_session,now=t)
            blocked=self.c.update(2,{2:(10.,-33.)},self.p,allow_search=False,now=t)
        self.assertFalse(blocked)
        self.assertEqual(self.c.state,'IDLE')
        self.assertTrue(self.p.circle_centre_send(10,-33,1))

    def test_failed_can_resume_directly_from_matching_running_and_done(self):
        self.start()
        self.p._parse_rx_buffer(bytearray(status_frame(1,FAILED,5,3)))
        self.assertTrue(self.c.update(1,{},self.p,now=.2))
        self.assertEqual(self.c.state,'FAILED')
        self.p._parse_rx_buffer(bytearray(status_frame(1,RUNNING,0,3)))
        self.assertTrue(self.c.update(1,{},self.p,now=1.0))
        self.assertEqual(self.c.state,'RUNNING')
        self.p._parse_rx_buffer(bytearray(status_frame(1,DONE,0,3)))
        self.assertTrue(self.c.update(1,{1:(0,0)},self.p,now=2.0,frame_stamp_ns=1))
        self.assertEqual(self.c.state,'REACQUIRE')
        self.assertFalse(self.c.update(1,{1:(0,0)},self.p,now=2.1,frame_stamp_ns=self.p.ring_shift_channel.done_stamp_ns+1))
        self.assertFalse(self.p.ring_shift_channel.block_visual)


class IntegrationTests(unittest.TestCase):
    def placement_flow(self, kind):
        p=protocol()
        if kind=='storage':
            import test_ring_place as storage
            args=storage.parse_args(['--ring-order','2','3','1','--dz-frames','5'])
            with patch.object(storage,'open_camera',side_effect=AssertionError('不能开相机')):
                flow=storage.RingPlaceTest(args,protocol=p)
        else:
            args=legacy.parse_args(['--colors','4','1','2','--positions','2','3','1',
                                    '--grab-colors','4','1','2','--dz-frames','5'])
            cls=RingProcessTask if kind=='process' else legacy.RingPlaceGrabTest
            with patch.object(legacy,'YoloDetector'),patch.object(legacy,'open_camera',side_effect=AssertionError):
                flow=cls(args,protocol=p)
        flow.view_search=RingShiftController(zone=4 if kind=='storage' else 3,
                                             full_displacement_mm=-300.,equal_spacing=True)
        flow.detector.process_frame=Mock(return_value={})
        flow._detect_slots=Mock(return_value={})
        flow._in_deadzone_px=Mock(return_value=False)
        self.addCleanup(flow.close)
        return flow,p

    def place_frame(self, flow, slots):
        flow._detect_slots.return_value=slots
        with contextlib.redirect_stdout(io.StringIO()):
            return flow.step_frame(None)

    def packets(self, p):
        return [bytes(call.args[0]) for call in p._serial.write.call_args_list]

    def active(self, flow):
        return flow._place_sent if hasattr(flow,'_place_sent') else flow._waiting_done

    def test_first_31_starts_action_without_deadzone_and_loss_never_shifts(self):
        for kind in ('storage','legacy','process'):
            with self.subTest(kind=kind):
                flow,p=self.placement_flow(kind)
                flow.view_search.record_completion(1)
                self.place_frame(flow,{2:(80.,-50.)})
                self.assertTrue(self.active(flow))
                self.assertEqual(flow._dz_count,0)
                started=flow._send_t0
                self.assertIsNotNone(started)
                self.place_frame(flow,{2:(60.,-50.)})
                for _ in range(15): self.place_frame(flow,{})
                self.assertEqual([f[1] for f in self.packets(p)],[0x31,0x31])
                self.assertEqual(flow._send_t0,started)
                p._parse_rx_buffer(bytearray(p.RESP_CRANE_DONE))
                self.place_frame(flow,{})
                self.assertEqual((flow.place_count,flow.target_ring),(1,3))
                self.assertFalse(self.active(flow))
                self.assertIsNone(flow._send_t0)

    def test_failed_first_send_or_stale_done_cannot_start_or_finish_action(self):
        for kind in ('storage','legacy','process'):
            with self.subTest(kind=kind):
                flow,p=self.placement_flow(kind)
                p.circle_centre_send=Mock(return_value=False)
                p._parse_rx_buffer(bytearray(p.RESP_CRANE_DONE))
                self.place_frame(flow,{2:(0.,-50.)})
                self.assertFalse(self.active(flow))
                self.assertIsNone(flow._send_t0)
                self.assertEqual((flow.place_count,flow.target_ring),(0,2))
                self.assertFalse(p.is_crane_done)

    def test_231_order_accepts_done_before_five_deadzone_frames(self):
        for kind in ('storage','legacy','process'):
            with self.subTest(kind=kind):
                flow,p=self.placement_flow(kind)
                for index,ring in enumerate((2,3,1),1):
                    self.assertEqual(flow.target_ring,ring)
                    flow._in_deadzone_px.return_value=True
                    self.place_frame(flow,{ring:(0.,-50.)})
                    self.assertEqual(flow._dz_count,1)
                    wire=self.packets(p)[-1]
                    self.assertEqual(struct.unpack('<hhHf',wire[2:-2])[2],index)
                    p._parse_rx_buffer(bytearray(p.RESP_CRANE_DONE))
                    self.place_frame(flow,{})
                    self.assertEqual(flow.place_count,index)
                self.assertEqual([f[1] for f in self.packets(p)],[0x31]*3)

    def test_action_completion_is_processed_even_when_motion_error_remains(self):
        for kind in ('storage','legacy','process'):
            with self.subTest(kind=kind):
                flow,p=self.placement_flow(kind)
                self.place_frame(flow,{2:(50.,-50.)})
                flow.view_search.state='ERROR'
                p.ring_shift_channel.block_visual=True
                p._parse_rx_buffer(bytearray(p.RESP_CRANE_DONE))
                self.place_frame(flow,{})
                self.assertEqual((flow.place_count,flow.target_ring),(1,3))
                self.assertFalse(p.is_crane_done)
                self.assertEqual(flow.view_search.state,'ERROR')
                self.assertTrue(p.ring_shift_channel.block_visual)
                self.place_frame(flow,{3:(0.,-50.)})
                self.assertEqual([f[1] for f in self.packets(p)],[0x31])

    def test_action_timeout_starts_on_first_send_without_deadzone(self):
        for kind in ('storage','legacy','process'):
            with self.subTest(kind=kind):
                flow,p=self.placement_flow(kind)
                flow.args.timeout=1.
                self.place_frame(flow,{2:(50.,-50.)})
                flow._send_t0-=2.
                with self.assertRaisesRegex(RuntimeError,'超时'):
                    self.place_frame(flow,{})
                self.assertEqual(flow.place_count,0)

    def test_busy_rejected_then_real_done_unblocks_3_and_records_reference(self):
        for kind in ('storage','legacy','process'):
            for simultaneous in (False,True):
                with self.subTest(kind=kind,simultaneous=simultaneous):
                    flow,p=self.placement_flow(kind)
                    self.place_frame(flow,{2:(50.,-50.)})
                    p._parse_rx_buffer(bytearray(p.RESP_CRANE_DONE))
                    self.place_frame(flow,{})
                    self.place_frame(flow,{3:(45.,-50.)})
                    # 注入旧版误发的2→3请求，验证升级后拒绝/完成的恢复路径。
                    flow.view_search.update(3,{},p,now=0.)
                    request=flow.view_search._request_id
                    zone=flow.view_search.zone
                    p._parse_rx_buffer(bytearray(status_frame(request,REJECTED,2,zone)))
                    if not simultaneous:
                        self.place_frame(flow,{})
                        self.assertIsNone(flow.view_search.pending)
                        self.assertFalse(p.ring_shift_channel.block_visual)
                        self.assertEqual(flow.place_count,1)
                        self.place_frame(flow,{3:(-80.,-50.)})
                        self.assertEqual(self.packets(p)[-1][1],0x31)
                    p._parse_rx_buffer(bytearray(p.RESP_CRANE_DONE))
                    self.place_frame(flow,{})
                    self.assertEqual((flow.place_count,flow.target_ring),(2,1))
                    self.assertEqual(flow.view_search.reference_ring,3)
                    self.assertEqual(flow.view_search.state,'IDLE')
                    self.assertIsNone(flow.view_search.pending)
                    self.assertFalse(p.ring_shift_channel.block_visual)
                    self.assertEqual(sum(f[1]==0x23 for f in self.packets(p)),1)

    def test_43_allows_next_shift_wait_tail_then_done_reacquires(self):
        for kind in ('storage','legacy','process'):
            with self.subTest(kind=kind):
                flow,p=self.placement_flow(kind)
                for ring in (2,3):
                    self.place_frame(flow,{ring:(50.,-50.)})
                    p._parse_rx_buffer(bytearray(p.RESP_CRANE_DONE))
                    self.place_frame(flow,{})
                self.assertEqual((flow.place_count,flow.target_ring),(2,1))
                self.place_frame(flow,{})
                self.assertEqual(self.packets(p)[-1][1],0x23)
                request,zone=flow.view_search._request_id,flow.view_search.zone
                before=len(self.packets(p))
                for state in (WAIT_TAIL,RUNNING):
                    p._parse_rx_buffer(bytearray(status_frame(request,state,0,zone)))
                    self.place_frame(flow,{1:(10.,-50.)})
                    self.assertEqual(flow.view_search.state,STATE_NAMES[state])
                    self.assertEqual(len(self.packets(p)),before)
                    self.assertEqual(flow.place_count,2)
                p._parse_rx_buffer(bytearray(status_frame(request,DONE,0,zone)))
                self.place_frame(flow,{1:(10.,-50.)})
                self.assertEqual(flow.view_search.state,'REACQUIRE')
                flow.frame_stamp_ns=p.ring_shift_channel.done_stamp_ns+1
                self.place_frame(flow,{1:(10.,-50.)})
                self.assertEqual(self.packets(p)[-1][1],0x31)
                self.assertEqual(struct.unpack('<hhHf',self.packets(p)[-1][2:-2])[2],3)
                self.assertTrue(self.active(flow))

    def test_task_manager_discards_queued_image_older_than_done(self):
        from agv_vision.task_manager_node_manual import TaskManagerNodeManual
        node=TaskManagerNodeManual.__new__(TaskManagerNodeManual)
        node.flow=SimpleNamespace(args=SimpleNamespace(res=640),phase='PLACE',view_search=None)
        node.protocol=SimpleNamespace(ring_shift_channel=SimpleNamespace(done_stamp_ns=100))
        node._current_frame=np.zeros((480,640,3),np.uint8)
        node._frame_number,node._consumed_frame,node._current_frame_stamp_ns=1,0,99
        node._publish_status=Mock(); node._turntable_progress=Mock(return_value='')
        node._stage_preview=Mock()
        node._stage_preview.step_frame.return_value=False
        node._stage_preview.draw.return_value=node._current_frame
        node.state='b1_process'
        node._step_stage()
        node._stage_preview.step_frame.assert_not_called()
        node._frame_number,node._current_frame_stamp_ns=2,101
        node._step_stage()
        node._stage_preview.step_frame.assert_called_once()
    def test_storage_shift_uses_field_x_and_returns_to_source_slot_alignment(self):
        import test_ring_place as storage
        p=protocol()
        args=storage.parse_args(['--colors','4','1','2','--positions','3','1','2',
                                 '--slot-colors','4','1','2','--storage-3-to-1-dx-mm','400',
                                 '--shift-missing-frames','0','--shift-missing-sec','0',
                                 '--shift-speed-mm-s','0'])
        with patch.object(storage,'open_camera',side_effect=AssertionError):
            flow=storage.RingPlaceTest(args,protocol=p)
        try:
            flow.ring_idx=1; flow.place_count=1; flow.target_ring=1
            flow.view_search.record_completion(3)
            flow.identity.reset=Mock()
            flow.step_align({}, {})
            wire=bytes(p._serial.write.call_args.args[0])
            self.assertEqual(wire[1],0x23)
            self.assertEqual(struct.unpack('<hhBB',wire[2:8]),(280,0,0,1))
            p.ring_shift_channel.push(RingShiftStatus(1,DONE,0,4),stamp_ns=100)
            flow.frame_stamp_ns=101
            flow.step_align({}, {1:(12.,-50.)})
            self.assertEqual(flow.place_count,1)
            flow._in_deadzone_px=Mock(return_value=False)
            flow.step_align({}, {1:(12.,-50.)})
            wire=bytes(p._serial.write.call_args.args[0])
            self.assertEqual(wire[1],0x31)
            self.assertEqual(struct.unpack('<hhHf',wire[2:-2])[2],2)
            self.assertNotIn(0x44,[bytes(c.args[0])[1] for c in p._serial.write.call_args_list])
        finally: flow.close()

    def test_stack_shift_does_not_increment_count_and_resumes_current_source_slot(self):
        import test_stack_place as stack
        p=protocol()
        args=stack.parse_args(['--first-round-colors','4','1','2','--slot-colors','4','1','2',
                               '--first-round-positions','3','1','2',
                               '--storage-3-to-1-dx-mm','400',
                               '--shift-equal-spacing-confirmed',
                               '--shift-missing-frames','0','--shift-missing-sec','0'],integrated=True)
        args.ring_color_map={4:3,1:1,2:2}
        flow=stack.StackPlaceFlow(args,p,emit=lambda message:None)
        self.assertEqual((flow.target_ring,flow.color,flow.slot),(1,1,2))
        flow.step([(dict(color_id=1,cx=100.,cy=100.),(10.,-50.,200.))])
        p.is_crane_done=True
        flow.step([])
        self.assertEqual(flow.place_count,1)
        flow.step([])
        self.assertEqual(bytes(p._serial.write.call_args.args[0])[1],0x23)
        self.assertEqual((flow.target_ring,flow.color,flow.slot),(2,2,3))
        candidate=[(dict(color_id=2,cx=120.,cy=100.),(20.,-50.,200.))]
        flow.step(candidate)
        self.assertEqual(bytes(p._serial.write.call_args.args[0])[1],0x23)
        p.ring_shift_channel.push(RingShiftStatus(1,DONE,0,4),stamp_ns=100)
        flow.frame_stamp_ns=101
        flow.step(candidate)
        flow.step(candidate)
        wire=bytes(p._serial.write.call_args.args[0])
        self.assertEqual(wire[1],0x33)
        self.assertEqual(struct.unpack('<hhHf',wire[2:-2])[2],3)
        self.assertEqual(flow.place_count,1)

    def test_ros_bridge_command_status_and_resume_preserve_wire_contract(self):
        from agv_vision.task_manager_node_manual import BridgeProtocol
        wire=protocol()
        bridge=SimpleNamespace(stm32=wire,get_logger=lambda:Mock(),
                               get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=100)),
                               pub_ring_shift_status=Mock())
        node=SimpleNamespace(_bridge_connected=True,require_serial_bridge=True,pub_serial_cmd=Mock())
        adapter=BridgeProtocol(node)
        node.pub_serial_cmd.publish.side_effect=lambda msg:SerialBridgeNode.cmd_callback(bridge,msg)
        bridge.pub_ring_shift_status.publish.side_effect=adapter.ring_shift_status_callback
        wire.on_ring_shift_status=lambda status:SerialBridgeNode._on_ring_shift_status(bridge,status)
        adapter.ring_shift(0,-300,30,1)
        self.assertEqual(bytes(wire._serial.write.call_args.args[0]),encode_ring_shift(0,-300,30,1))
        wire._parse_rx_buffer(bytearray(status_frame()))
        self.assertEqual(adapter.pop_ring_shift_statuses(),[RingShiftStatus(1,DONE,0,3)])
        self.assertTrue(adapter.release_ring_shift(1))
        self.assertFalse(wire.ring_shift_channel.block_visual)

    def test_ros_rejection_releases_both_channels_and_preserves_43(self):
        from agv_vision.task_manager_node_manual import BridgeProtocol
        wire=protocol()
        bridge=SimpleNamespace(stm32=wire,get_logger=lambda:Mock(),
                               get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=100)),
                               pub_ring_shift_status=Mock())
        node=SimpleNamespace(_bridge_connected=True,require_serial_bridge=True,pub_serial_cmd=Mock())
        adapter=BridgeProtocol(node)
        node.pub_serial_cmd.publish.side_effect=lambda msg:SerialBridgeNode.cmd_callback(bridge,msg)
        bridge.pub_ring_shift_status.publish.side_effect=adapter.ring_shift_status_callback
        wire.on_ring_shift_status=lambda status:SerialBridgeNode._on_ring_shift_status(bridge,status)
        controller=RingShiftController(zone=3,full_displacement_mm=-300.)
        controller.record_completion(3)
        controller.update(1,{},adapter,now=0.)
        adapter.is_crane_done=True
        wire._parse_rx_buffer(bytearray(status_frame(1,REJECTED,2,3)))
        controller.update(1,{},adapter,now=.1)
        for p in (adapter,wire):
            self.assertIsNone(p.ring_shift_channel.pending)
            self.assertFalse(p.ring_shift_channel.block_visual)
        self.assertTrue(adapter.is_crane_done)
        self.assertEqual(controller.state,'REJECTED')
        self.assertFalse(controller.completed)
        self.assertFalse(controller.update(1,{1:(1,2)},adapter,now=.2))
        adapter.circle_centre_send(1,2,1)
        self.assertEqual(bytes(wire._serial.write.call_args.args[0])[1],0x31)
        self.assertEqual(sum(bytes(c.args[0])[1]==0x23 for c in wire._serial.write.call_args_list),1)

    def test_ros_failed_waits_and_recovers_both_channels_when_mcu_returns_normal(self):
        from agv_vision.task_manager_node_manual import BridgeProtocol
        wire=protocol()
        bridge=SimpleNamespace(stm32=wire,startup_gate=McuStartupGate(enabled=False),
                               mcu_status_monitor=McuStatusMonitor(),_heartbeat_instance='bridge',
                               get_logger=lambda:Mock(),
                               get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=100)),
                               pub_ring_shift_status=Mock(),pub_mcu_heartbeat=Mock(),
                               pub_mcu_ready=Mock(),pub_mcu_state=Mock())
        bridge._publish_mcu_ready=lambda:SerialBridgeNode._publish_mcu_ready(bridge)
        node=SimpleNamespace(_bridge_connected=True,require_serial_bridge=True,
                             pub_serial_cmd=Mock(),mcu_status_monitor=McuStatusMonitor(),
                             startup_gate=McuStartupGate(enabled=False))
        adapter=BridgeProtocol(node)
        node.pub_serial_cmd.publish.side_effect=lambda msg:SerialBridgeNode.cmd_callback(bridge,msg)
        bridge.pub_ring_shift_status.publish.side_effect=adapter.ring_shift_status_callback
        def forward_hb(msg):
            data=json.loads(msg.data)
            hb=McuHeartbeat(**{k:data[k] for k in ('version','state','boot_id','sequence')})
            node.mcu_status_monitor.observe(hb,link_session=data['link_session'],
                                            bridge_instance=data['bridge_instance'],
                                            now=data['received_monotonic_ns']/1e9)
        bridge.pub_mcu_heartbeat.publish.side_effect=forward_hb
        wire.on_ring_shift_status=lambda status:SerialBridgeNode._on_ring_shift_status(bridge,status)
        wire.on_mcu_heartbeat=lambda hb:SerialBridgeNode._on_mcu_heartbeat(bridge,hb)
        controller=RingShiftController(zone=3,full_displacement_mm=-300.)
        controller.record_completion(1)
        wire._parse_rx_buffer(bytearray(encode_heartbeat(0x00e0,1,BUSY)))
        self.assertTrue(controller.update(3,{},adapter))
        wire._parse_rx_buffer(bytearray(status_frame(1,WAIT_TAIL,0,3)))
        controller.update(3,{},adapter)
        wire._parse_rx_buffer(bytearray(status_frame(1,FAILED,5,3)))
        self.assertTrue(controller.update(3,{},adapter))
        self.assertEqual(controller.state,'FAILED')
        for p in (adapter,wire):
            self.assertTrue(p.ring_shift_channel.block_visual)
        wire._parse_rx_buffer(bytearray(encode_heartbeat(0x00e0,2,FAULT)))
        self.assertTrue(controller.update(3,{},adapter))
        self.assertEqual(controller.state,'FAILED')
        self.assertFalse(adapter.circle_centre_send(1,2,1))
        for seq in (3,4):
            wire._parse_rx_buffer(bytearray(encode_heartbeat(0x00e0,seq,READY)))
            blocked=controller.update(3,{},adapter)
        # 恢复正常后自动清阻塞并立即重发1->3粗移(request=2)
        self.assertTrue(blocked)
        self.assertEqual(controller.state,'WAIT_ACK')
        self.assertEqual(controller._request_id,2)
        tx_23=[bytes(c.args[0]) for c in wire._serial.write.call_args_list if bytes(c.args[0])[1]==0x23]
        self.assertEqual(len(tx_23),2)
        self.assertEqual(struct.unpack('<hhBB',tx_23[1][2:8]),(0,210,0,2))
        wire._parse_rx_buffer(bytearray(status_frame(2,DONE,0,3)))
        self.assertTrue(controller.update(3,{3:(5,-30)},adapter,frame_stamp_ns=200))
        self.assertFalse(controller.update(3,{3:(5,-30)},adapter,frame_stamp_ns=200))
        self.assertTrue(adapter.circle_centre_send(5,-30,3))
        self.assertEqual(bytes(wire._serial.write.call_args.args[0])[1],0x31)

    def test_active_process_place_sends_source_slot_not_ground_ring(self):
        p=protocol()
        args=legacy.parse_args(['--colors','4','1','2','--positions','3','2','1','--grab-colors','4','1','2'])
        with patch.object(legacy,'YoloDetector'),patch.object(legacy,'open_camera',side_effect=AssertionError):
            flow=RingProcessTask(args,protocol=p)
        try:
            flow._in_deadzone_px=Mock(return_value=False)
            flow.step_place({}, {3:(12.,-50.)})
            wire=bytes(p._serial.write.call_args.args[0])
            self.assertEqual(wire[1],0x31)
            self.assertEqual(struct.unpack('<hhHf',wire[2:-2])[2],1)
            self.assertEqual(flow.target_ring,3)
        finally: flow.close()


if __name__=='__main__': unittest.main()
