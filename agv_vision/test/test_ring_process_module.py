"""粗加工新模块实际封包回归；没有相机、窗口或串口操作。"""
import contextlib
import io
import json
from itertools import permutations
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import Mock,patch

import numpy as np

sys.path[:0]=[str(Path(__file__).resolve().parents[2]),str(Path(__file__).resolve().parents[2]/'test')]
from agv_vision.ring_process_task import RingProcessTask,legacy
from agv_vision import ring_process_task
from agv_vision.serial_protocol import STM32Protocol


class ProcessModuleTests(unittest.TestCase):
    def setUp(self):
        self.protocol=STM32Protocol()
        self.protocol._connected=True; self.protocol._serial=Mock(is_open=True)
        args=legacy.parse_args(['--colors','2','1','4','--positions','1','2','3',
                                '--grab-colors','4','1','2'])
        with patch.object(legacy,'YoloDetector'), patch.object(legacy,'open_camera',side_effect=AssertionError('不能开相机')):
            self.flow=RingProcessTask(args,protocol=self.protocol)
        self.frame=np.zeros((480,640,3),np.uint8)
        self.flow.phase=legacy.PHASE_GRAB; self.flow.place_count=3
        self.flow.target_ring=self.flow.grab_order[0]
        self.flow.material_detector.box_width_to_mm.return_value=(111.,-222.,333.)
        self.flow.material_detector.detect_all.return_value=[self.material()]

    def tearDown(self): self.flow.close()

    def material(self,color=4,box=(70,120,90,158)):
        return dict(color_id=color,cx=80,cy=139,conf=.99,box=box)

    def frames(self): return [bytes(call.args[0]) for call in self.protocol._serial.write.call_args_list]

    def test_grab_uses_yolo_xy_and_original_car_slot_without_hough_or_digits(self):
        self.flow.detector.process_frame=Mock(side_effect=AssertionError('抓回不使用环心'))
        self.flow.identity.process=Mock(side_effect=AssertionError('抓回不依赖数字'))
        self.flow.step_frame(self.frame)
        frame=self.frames()[-1]
        self.assertEqual(frame[1],0x33)
        self.assertEqual(struct.unpack('<hhHf',frame[2:-2]),(111,-222,1,0.))
        self.flow.material_detector.box_width_to_mm.assert_called_once_with((70,120,90,158),self.flow.converter)

    def test_ring_cache_coordinates_are_not_a_grab_fallback(self):
        self.flow.material_detector.detect_all.return_value=[]
        self.flow._grab_frame=self.frame
        self.flow.step_grab({}, {3:(999.,888.)})
        self.assertFalse(self.frames())
        self.assertIsNone(self.flow.last_mm)

    def test_missing_frame_never_replays_previous_yolo_coordinates(self):
        self.flow.step_frame(self.frame)
        self.flow.material_detector.detect_all.return_value=[]
        self.flow.step_frame(self.frame)
        self.assertEqual(len(self.frames()),1)
        self.assertIsNone(self.flow.last_mm)

    def test_duplicate_or_clipped_target_does_not_send(self):
        for materials in ([self.material(),self.material()], [self.material(box=(0,120,90,158))],
                          [self.material(color=2)]):
            self.flow.material_detector.detect_all.return_value=materials
            self.flow.step_frame(self.frame)
        self.assertFalse(self.frames())

    def test_invalid_xyz_does_not_send(self):
        for xyz in (None,(1.,2.,0.),(float('nan'),1.,200.),(40000.,2.,200.)):
            self.flow.material_detector.box_width_to_mm.return_value=xyz
            self.flow.step_frame(self.frame)
        self.assertFalse(self.frames())

    def test_feedback_moves_to_next_color_without_reusing_coordinates(self):
        self.flow.step_frame(self.frame)
        self.protocol.is_crane_done=True
        with contextlib.redirect_stdout(io.StringIO()): self.flow.step_frame(self.frame)
        self.assertEqual((self.flow.grab_count,self.flow.target_ring),(1,2))
        self.assertEqual(len(self.frames()),1)
        self.flow.step_frame(self.frame) # 当前仍只看到绿，不能给下一个红色发旧坐标。
        self.assertEqual(len(self.frames()),1)
        self.flow.material_detector.detect_all.return_value=[self.material(color=1)]
        self.flow.step_frame(self.frame)
        self.assertEqual(struct.unpack('<hhHf',self.frames()[-1][2:-2])[2],2)

    def test_feedback_before_any_target_does_not_skip_grab(self):
        self.flow.material_detector.detect_all.return_value=[]
        self.protocol.is_crane_done=True
        self.flow.step_frame(self.frame)
        self.assertEqual(self.flow.grab_count,0)


import test_task_manager_manual as manual_fixtures


class ManualProcessModuleTests(manual_fixtures.TaskManagerManualTest):
    def test_stages_use_640_image_geometry_and_corresponding_calibration(self):
        n = self.node
        n._slot_colors = list(n.batch1_colors)
        n._first_round_colors = list(n.batch1_colors)
        n.color_to_ring = dict(zip(n.batch1_colors, n.batch1_positions))
        for index, stage in enumerate(('turntable', 'process', 'repository', 'stack')):
            with self.subTest(stage=stage):
                n._start_stage(stage)
                try:
                    width = 640
                    self.assertEqual((n.flow.width, n.flow.height), (width, width * 3 // 4))
                    self.assertEqual(n.flow.args.res, width)
                    self.assertEqual(n.flow.converter.fx, n.modules[index].INTRINSICS[width]['fx'])
                    self.assertEqual(n.flow.converter.cy, n.modules[index].INTRINSICS[width]['cy'])
                finally:
                    if stage == 'process':
                        n.flow.close()

    def test_manual_process_selects_module_and_forwards_ring_settings(self):
        n=self.node
        n.ring_vision_config=dict(ring_digit_backend='ocr',ring_digit_model_dir='',
                                 ring_confirm_readings=4,ring_change_readings=6,
                                 ring_cache_sec=4.,ring_digit_interval_sec=.2)
        n._start_stage('process')
        self.assertIsInstance(n.flow,RingProcessTask)
        self.assertEqual(n.flow.identity.tracker.confirm_readings,4)
        self.assertEqual(n.flow.identity.tracker.change_readings,6)
        self.assertEqual(n.flow.identity.tracker.memory_seconds,4.)
        self.assertEqual(n.flow.identity.worker.interval,.2)
        self.assertIsNone(n.flow.cap)
        n.flow.close()


class ProcessCliOrderTests(unittest.TestCase):
    def test_both_batches_preserve_qr_color_and_position_order(self):
        class StopBeforeCamera(Exception):
            pass

        for batch in (1, 2):
            colors = [4, 1, 2] if batch == 1 else [2, 1, 4]
            for positions in permutations((1, 2, 3)):
                groups = ['412', '321', '214', '312']
                groups[2 * batch - 1] = ''.join(map(str, positions))
                with self.subTest(batch=batch, positions=positions):
                    with patch.object(ring_process_task, 'RingProcessTask',
                                      side_effect=StopBeforeCamera) as create:
                        with self.assertRaises(StopBeforeCamera):
                            ring_process_task.main(['--preview', '--no-ros', '--task-code', '+'.join(groups),
                                                    '--batch', str(batch), '--headless'])
                    args = create.call_args.args[0]
                    self.assertEqual(list(args.colors), colors)
                    self.assertEqual(tuple(args.positions), positions)
                    self.assertEqual(list(args.grab_colors), colors)


class ProcessCliSerialTests(unittest.TestCase):
    def run_cli(self, *options):
        port = Mock(is_open=True)
        camera = Mock()
        camera.isOpened.return_value = True
        camera.get.side_effect = lambda prop: 640 if prop == ring_process_task.cv2.CAP_PROP_FRAME_WIDTH else 480

        def read_frame():
            settings = [call.args for call in camera.set.call_args_list]
            # 模拟只在先协商MJPEG后才接受640x480的USB相机。
            expected = [(ring_process_task.cv2.CAP_PROP_FOURCC,
                         ring_process_task.cv2.VideoWriter_fourcc(*'MJPG')),
                        (ring_process_task.cv2.CAP_PROP_FRAME_WIDTH, 640),
                        (ring_process_task.cv2.CAP_PROP_FRAME_HEIGHT, 480)]
            shape = (480, 640, 3) if settings[:3] == expected else (240, 320, 3)
            return True, np.zeros(shape, np.uint8)

        camera.read.side_effect = read_frame

        def create_flow(args, ros_pub=None, *, protocol):
            flow = RingProcessTask(args, ros_pub, protocol=protocol)
            self.assertIsNotNone(flow.digit_reader._light_reader)
            flow.digit_reader.load = Mock()
            flow.detector.process_frame = Mock(return_value={})
            flow._detect_slots = Mock(return_value={3: (12., -50.)})
            flow.material_detector.detect_all.return_value = [dict(
                color_id=4, cx=80., cy=139., conf=.99, box=(70,120,90,158))]
            flow.material_detector.box_width_to_mm.return_value = (111., -222., 333.)
            flow.draw = Mock(side_effect=lambda frame: frame)
            return flow

        output = io.StringIO()
        with patch('agv_vision.serial_protocol.serial.Serial', return_value=port) as open_port, \
                patch.object(STM32Protocol, '_start_rx_thread'), \
                patch.object(legacy, 'YoloDetector'), \
                patch.object(ring_process_task, 'RingProcessTask', side_effect=create_flow), \
                patch.object(ring_process_task.cv2, 'VideoCapture', return_value=camera), \
                contextlib.redirect_stdout(output):
            ring_process_task.main(['--no-ros', '--headless', '--frames', '1', *options])
        packets = [bytes(call.args[0]) for call in port.write.call_args_list]
        return open_port, port, packets, json.loads(output.getvalue().splitlines()[-1])

    def check_packet(self, packet, code, payload):
        self.assertEqual((len(packet), packet[0], packet[1], packet[-1]), (14, 0x39, code, 0xff))
        self.assertEqual(struct.unpack('<hhHf', packet[2:-2]), payload)
        self.assertEqual(packet[-2], STM32Protocol._calc_xor(packet[1:-2]))

    def test_default_camera_connects_typec_port_and_writes_place_packet(self):
        open_port, port, packets, report = self.run_cli()
        self.assertEqual(open_port.call_args.kwargs['port'], '/dev/ttyACM0')
        self.assertEqual(open_port.call_args.kwargs['baudrate'], 115200)
        self.assertTrue(packets)
        for packet in packets:
            self.check_packet(packet, 0x31, (2, 0, 1, 0.)) # 首件车槽1，地面目标是3号环。
        self.assertFalse(report['preview'])
        port.close.assert_called_once()

    def test_explicit_port_writes_yolo_grab_packet(self):
        open_port, _, packets, report = self.run_cli('--serial-port', '/dev/ttyUSB9', '--phase', 'grab')
        self.assertEqual(open_port.call_args.kwargs['port'], '/dev/ttyUSB9')
        self.assertTrue(packets)
        for packet in packets:
            self.check_packet(packet, 0x33, (111, -222, 1, 0.))
        self.assertFalse(report['preview'])

    def test_preview_does_not_open_or_write_serial_device(self):
        open_port, port, packets, report = self.run_cli('--preview')
        open_port.assert_not_called()
        port.write.assert_not_called()
        self.assertFalse(packets)
        self.assertTrue(report['preview'])
        self.assertGreater(report['tx_count'], 0)

    def test_connection_failure_does_not_fall_back_to_preview(self):
        from serial import SerialException
        with patch('agv_vision.serial_protocol.serial.Serial', side_effect=SerialException('offline')), \
                patch.object(ring_process_task.cv2, 'VideoCapture') as camera, \
                contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, '串口连接失败: /dev/ttyACM0'):
                ring_process_task.main(['--no-ros', '--headless', '--frames', '1'])
        camera.assert_not_called()


if __name__=='__main__': unittest.main()
