"""粗加工新模块实际封包回归；没有相机、窗口或串口操作。"""
import contextlib
import io
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import Mock,patch

import numpy as np

sys.path[:0]=[str(Path(__file__).resolve().parents[2]),str(Path(__file__).resolve().parents[2]/'test')]
from agv_vision.ring_process_task import RingProcessTask,legacy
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


if __name__=='__main__': unittest.main()
