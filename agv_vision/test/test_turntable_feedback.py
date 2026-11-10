"""真实串口解析与转盘流程的完成反馈回归；不连接硬件。"""

import contextlib
import io
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
import merge_turntable_loop_seq as turntable
from agv_vision.serial_protocol import STM32Protocol


class TurntableFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.output = io.StringIO()
        redirect = contextlib.redirect_stdout(self.output)
        redirect.__enter__()
        self.addCleanup(redirect.__exit__, None, None, None)
        self.protocol = STM32Protocol()
        self.protocol._connected = True
        self.protocol._serial = Mock(is_open=True)
        args = turntable.parse_args(['--seq', '421+123', '--no-ros'])
        with patch.object(turntable, 'YoloDetector'), patch.object(
                turntable, 'open_camera', side_effect=AssertionError('不能打开相机')):
            self.flow = turntable.MergeTurntableLoop(args, protocol=self.protocol)
        self.flow.tt = Mock(update=Mock(return_value=True))
        self.flow.dz_frames_required = 1
        self.flow.detector.detect_all.side_effect = lambda frame: [dict(
            color_id=self.flow._cur_target_color, cx=100., cy=150., box=(80,130,120,170))]
        self.flow.detector.box_width_to_mm.return_value = (12., -50., 200.)
        self.frame = np.zeros((480, 640, 3), np.uint8)
        gui = patch.object(turntable.cv2, 'destroyAllWindows')
        gui.start()
        self.addCleanup(gui.stop)

    def tearDown(self):
        self.flow.close()

    def arm_current_target(self):
        self.assertEqual(self.flow.phase, turntable.PHASE_WAIT)
        for _ in range(3):
            self.flow.step_frame(self.frame)
        self.assertEqual(self.flow.phase, turntable.PHASE_CRANE)

    def receive(self, when, copies=1):
        chunks = iter(bytes([value]) for value in STM32Protocol.RESP_CRANE_DONE * copies)

        def read(size):
            try:
                return next(chunks)
            except StopIteration:
                self.protocol._rx_running = False
                return b''

        self.protocol._serial.read.side_effect = read
        self.protocol._rx_running = True
        with patch.object(turntable.time, 'time', return_value=when):
            self.protocol._rx_loop()

    def test_two_wire_feedbacks_complete_two_objects_without_skipping_yellow(self):
        self.arm_current_target()
        self.receive(100.)
        self.assertEqual((self.flow.done_count, self.flow._cur_target_color), (1, 2))
        self.assertFalse(self.protocol.is_crane_done)
        self.arm_current_target()
        self.receive(104.)
        self.assertEqual((self.flow.done_count, self.flow._cur_target_color), (2, 1))
        self.assertEqual(self.flow.phase, turntable.PHASE_WAIT)
        self.assertEqual(self.output.getvalue().count('🤏 抓取完成'), 2)

    def test_done_and_stale_flags_cannot_increase_count_beyond_three(self):
        for index in range(3):
            self.arm_current_target()
            self.receive(100. + index * 4)
        for _ in range(5):
            self.protocol.is_crane_done = True
            self.assertTrue(self.flow.step_frame(self.frame))
            self.flow._on_crane_done(None)
        self.receive(120., copies=3)
        self.assertEqual((self.flow.done_count, self.flow.grab_count), (3, 3))
        self.assertEqual(self.output.getvalue().count('🤏 抓取完成'), 3)

    def test_waiting_or_unsent_target_does_not_accept_feedback(self):
        self.receive(100.)
        self.assertEqual(self.flow.done_count, 0)
        self.flow.step_frame(self.frame)  # WAIT -> TUNE，尚未发送当前色坐标。
        self.receive(104.)
        self.assertEqual(self.flow.done_count, 0)
        self.assertEqual(self.flow.phase, turntable.PHASE_TUNE)

    def test_failed_coordinate_write_does_not_arm_completion(self):
        self.flow.phase = turntable.PHASE_TUNE
        with patch.object(self.protocol, 'rawdata_send', return_value=False):
            self.assertFalse(self.flow._send_rawdata(12., -50., 200., target_index=1))
        self.receive(100.)
        self.assertEqual(self.flow.done_count, 0)

    def test_duplicate_burst_and_debounce_cannot_complete_next_color(self):
        self.arm_current_target()
        self.receive(100., copies=4)
        self.assertEqual(self.flow.done_count, 1)
        self.arm_current_target()
        self.receive(101., copies=3)
        self.assertEqual(self.flow.done_count, 1)
        self.receive(104.)
        self.assertEqual(self.flow.done_count, 2)

    def test_flag_only_feedback_uses_the_same_consumption_guard(self):
        self.arm_current_target()
        self.protocol.is_crane_done = True
        with patch.object(turntable.time, 'time', return_value=100.):
            self.flow.step_frame(self.frame)
        self.assertFalse(self.protocol.is_crane_done)
        self.flow.step_frame(self.frame)
        self.assertEqual(self.flow.done_count, 1)

    def test_rx_during_coordinate_stream_is_serialized_and_consumed_once(self):
        self.arm_current_target()
        streaming, received, release = threading.Event(), threading.Event(), threading.Event()
        original_stream = self.flow._stream_target
        original_rx = self.flow._on_rx_data

        def blocked_stream(frame):
            streaming.set()
            if not release.wait(2.):
                raise RuntimeError('test stream timed out')
            return original_stream(frame)

        def notified(name, raw):
            received.set()
            original_rx(name, raw)

        self.flow._stream_target = blocked_stream
        self.protocol.on_rx_data = notified
        vision = threading.Thread(target=self.flow.step_frame, args=(self.frame,), daemon=True)
        receiver = threading.Thread(target=self.receive, args=(100.,), daemon=True)
        try:
            vision.start()
            self.assertTrue(streaming.wait(1.))
            receiver.start()
            self.assertTrue(received.wait(1.))
            self.assertEqual(self.flow.done_count, 0)
        finally:
            release.set()
            vision.join(2.)
            if receiver.ident is not None:
                receiver.join(2.)
        self.assertFalse(vision.is_alive())
        self.assertFalse(receiver.is_alive())
        self.assertEqual((self.flow.done_count, self.flow._cur_target_color), (1, 2))
        self.assertEqual(self.output.getvalue().count('🤏 抓取完成'), 1)

    def test_close_stops_serial_before_releasing_camera_and_is_idempotent(self):
        events = []
        self.protocol.disconnect = Mock(side_effect=lambda: events.append('serial'))
        self.flow.cap = Mock(release=Mock(side_effect=lambda: events.append('camera')))
        with patch.object(turntable.cv2, 'destroyAllWindows', side_effect=lambda: events.append('gui')):
            self.flow.close()
            self.flow.close()
        self.assertEqual(events, ['serial', 'camera', 'gui'])
        self.assertIsNone(self.protocol.on_rx_data)


class TurntableShutdownTests(unittest.TestCase):
    def test_ros_spin_thread_is_joined_before_node_destruction(self):
        publisher = turntable.RosSerialTxPublisher.__new__(turntable.RosSerialTxPublisher)
        events = []
        publisher._executor = Mock(shutdown=Mock(side_effect=lambda: events.append('stop')))
        publisher._spin_thread = Mock(is_alive=Mock(return_value=True),
                                      join=Mock(side_effect=lambda **kwargs: events.append('join')))
        publisher._node = Mock(destroy_node=Mock(side_effect=lambda: events.append('node')))
        publisher._rclpy = Mock(ok=Mock(return_value=True),
                                shutdown=Mock(side_effect=lambda: events.append('context')))
        publisher.shutdown()
        self.assertEqual(events, ['stop', 'join', 'node', 'context'])

    def test_keyboard_interrupt_still_closes_tuner(self):
        args = Mock(no_ros=True, ros=False)
        tuner = Mock(run=Mock(side_effect=KeyboardInterrupt))
        with patch.object(turntable, 'parse_args', return_value=args), \
                patch.object(turntable, 'MergeTurntableLoop', return_value=tuner), \
                contextlib.redirect_stdout(io.StringIO()):
            turntable.main()
        tuner.close.assert_called_once()


if __name__ == '__main__':
    unittest.main()
