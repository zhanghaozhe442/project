"""Offline bottom-target, protocol and headless checks; no real hardware opened."""
import argparse
import ast
import contextlib
import ctypes
import importlib.util
import io
import math
import os
from pathlib import Path
import struct
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
import headless_tools


def definitions(path, names=None, extra=None):
    namespace = dict(__file__=str(path), __name__='offline', os=os, sys=sys,
                     math=math, time=time, cv2=cv2, np=np, argparse=argparse, ctypes=ctypes,
                     struct=struct, threading=threading, COLOR_NAMES={1:'red',2:'yellow',3:'blue'},
                     serial=SimpleNamespace(SerialException=OSError),
                     clamp_int16=lambda v: max(-32768, min(32767, int(round(v)))),
                     add_video_arguments=headless_tools.add_video_arguments,
                     validate_video_arguments=headless_tools.validate_video_arguments,
                     VideoOutput=headless_tools.VideoOutput, _TRT_AVAILABLE=False, _cudart=None)
    if extra: namespace.update(extra)
    tree = ast.parse(path.read_text(encoding='utf-8'), feature_version=(3, 8))
    body = [n for n in tree.body if isinstance(n, (ast.Assign, ast.FunctionDef, ast.ClassDef))
            and (not isinstance(n, ast.ClassDef) or names is None or n.name in names)]
    # ctypes.CDLL的模块初始化只在正式程序执行，离线只用解析后的定义。
    exec(compile(ast.Module(body=body, type_ignores=[]), str(path), 'exec'), namespace)
    return namespace


trt_g = definitions(ROOT.parent/'agv_vision'/'trt_detector.py')
Detector = trt_g['TrtDetector']
coord_g = definitions(ROOT/'original_agv_vision_coord_converter.py')
Converter = coord_g['CoordConverter']
protocol_g = definitions(ROOT/'original_agv_vision_serial_protocol.py')
Protocol = protocol_g['STM32Protocol']


def detector(boxes=None, ids=None, confs=None, roi=None):
    obj = Detector.__new__(Detector)
    obj.min_area, obj.max_area = 10, 100000
    obj.center_x, obj.center_y = 160, 120
    obj.roi = roi
    obj._infer = lambda frame: (boxes or [], ids or [], confs or [])
    return obj


class BottomTests(unittest.TestCase):
    def setUp(self):
        self.frame = np.zeros((480, 640, 3), dtype=np.uint8)
        self.boxes = [(90, 40, 170, 100), (140, 130, 180, 170), (150, 260, 180, 300)]

    def test_three_objects_emit_only_bottom_even_if_upper_has_higher_score_area(self):
        obj = detector(self.boxes, [0, 1, 2], [.99, .95, .36])
        targets = obj.detect_all(self.frame)
        self.assertEqual(len(targets), 1)
        self.assertEqual((targets[0]['color_id'], targets[0]['cy']), (3, 280))

    def test_empty_detection_emits_no_stale_target(self):
        obj = detector()
        self.assertEqual(obj.detect_all(self.frame), [])
        self.assertIsNone(obj.find_target(self.frame, 1))

    def test_ordered_color_cannot_override_global_bottom(self):
        obj = detector(self.boxes, [0, 1, 2], [.99, .95, .36])
        self.assertIsNone(obj.find_target(self.frame, 1))
        self.assertEqual(obj.find_target(self.frame, 3)['cy'], 280)

    def test_area_filter_applied_before_bottom_selection(self):
        obj = detector(self.boxes + [(1, 460, 2, 461)], [0, 1, 2, 0], [.99, .9, .8, .9])
        self.assertEqual(obj.detect_all(self.frame)[0]['cy'], 280)

    def test_invalid_box_and_class_do_not_replace_target(self):
        obj = detector(self.boxes + [(1, 350, float('nan'), 400), (1, 350, 100, 400)],
                       [0, 1, 2, 0, 99], [.99, .9, .8, .9, .9])
        self.assertEqual(obj.detect_all(self.frame)[0]['color_id'], 3)

    def test_roi_offsets_restored_before_coordinates(self):
        obj = detector([(10, 20, 40, 60), (10, 80, 40, 120)], [0, 1], [.9, .9],
                       roi=(100, 200, 100, 180))
        target = obj.detect_all(self.frame)[0]
        self.assertEqual((target['cx'], target['cy']), (125, 300))
        self.assertEqual(target['box'], (110., 280., 140., 320.))

    def test_float_y_priority_not_rounded_y_confidence(self):
        obj = detector([(10, 100, 40, 140), (10, 100.2, 40, 140.2)], [0, 1], [.99, .4])
        self.assertEqual(obj.detect_all(self.frame)[0]['color_id'], 2)

    def test_equal_y_tie_is_deterministic(self):
        boxes = [(80, 80, 120, 120), (20, 80, 60, 120)]
        a = detector(boxes, [0, 1], [.8, .8]).detect_all(self.frame)[0]
        b = detector(list(reversed(boxes)), [1, 0], [.8, .8]).detect_all(self.frame)[0]
        self.assertEqual(a, b)

    def test_out_of_frame_roi_rejected(self):
        obj = detector(roi=(600, 0, 100, 100))
        with self.assertRaises(ValueError): obj.detect_all(self.frame)

    def test_onnx_and_pt_rejected_before_backend_or_file_access(self):
        for path in ('best.onnx', 'best.pt'):
            with self.assertRaises(ValueError): Detector(model_path=path)

    def test_factory_cannot_fallback_to_another_backend(self):
        with self.assertRaises(RuntimeError): trt_g['create_detector']('/missing/best.engine')

    def test_execution_failure_cannot_emit_previous_gpu_output(self):
        obj = Detector.__new__(Detector)
        obj.trt_input_h = obj.trt_input_w = 320
        obj.bindings = []
        obj.io_info = [{'is_input': True, 'host': np.zeros(3*320*320, np.float32),
                        'dev_ptr': None, 'nbytes': 3*320*320*4}]
        obj.context = SimpleNamespace(execute_v2=lambda bindings: False)
        old = trt_g['_cudart']
        trt_g['_cudart'] = SimpleNamespace(cudaMemcpy=lambda *args: 0)
        try:
            with self.assertRaises(RuntimeError): obj._infer(np.zeros((240,320,3),np.uint8))
        finally:
            trt_g['_cudart'] = old


class FakePort:
    is_open = True
    def __init__(self): self.frames = []
    def write(self, data): self.frames.append(bytes(data)); return len(data)
    def flush(self): pass


class FlowAndVideoTests(unittest.TestCase):
    def test_sequence_tune_sends_one_raw_frame_for_the_global_bottom_object(self):
        g = definitions(ROOT/'merge_turntable_loop_seq.py')
        obj = g['MergeTurntableLoop'].__new__(g['MergeTurntableLoop'])
        obj.seq_mode = False
        obj.tt = SimpleNamespace(update=lambda frame: None)
        obj.detector = detector([(10, 40, 50, 80), (150, 260, 190, 300)], [0, 2], [.99, .7])
        obj.converter = Converter(fx=200, fy=200, cx=160, cy=120, dist_coeffs=[0,0,0,0,0])
        obj.args = SimpleNamespace(smooth_alpha=1, only_target=False)
        obj._xyz_smooth = obj._smooth_color = None
        obj._dz_count, obj.dz_frames_required = 0, 3
        obj.target_xy, obj.deadzone = (0, -50), 1
        obj.target_color = 1
        obj.total_count, obj.done_count = 3, 0
        obj.send_count = 0
        obj.ros_pub = None
        port = FakePort()
        obj.stm32 = Protocol()
        obj.stm32._serial, obj.stm32._connected = port, True
        obj.step_tune(np.zeros((480, 640, 3), np.uint8))
        self.assertEqual(len(port.frames), 1)
        self.assertEqual(port.frames[0][1], 0x33)
        expected = obj.detector.box_width_to_mm((150,260,190,300), obj.converter)
        self.assertEqual(struct.unpack('<hhh', port.frames[0][2:8]), tuple(int(round(x)) for x in expected))

    def test_video_output_no_gui_calls(self):
        args = SimpleNamespace(headless=True, stream_port=0)
        with patch.object(cv2, 'imshow', side_effect=AssertionError('GUI')), \
                patch.object(cv2, 'waitKey', side_effect=AssertionError('GUI')), \
                patch.object(cv2, 'destroyAllWindows', side_effect=AssertionError('GUI')):
            output = headless_tools.VideoOutput(args)
            output.show('test', np.zeros((20, 30, 3), np.uint8))
            output.pause(1)
            output.close()

    def test_headless_wrapper_targets_sequence_module_and_does_not_patch_cv2(self):
        names = []
        exec((ROOT/'merge_turntable_headless.py').read_text(encoding='utf-8'),
             {'__name__':'check', '__file__':str(ROOT/'merge_turntable_headless.py')})
        original = cv2.imshow
        def main():
            names.append(tuple(sys.argv[1:]))
        with patch.object(sys, 'argv', ['headless', '--camera', '2', '--seq', '123+321']), \
                patch('importlib.import_module', return_value=SimpleNamespace(main=main)) as imported, \
                patch.object(headless_tools.signal, 'signal'):
            headless_tools.headless_main('merge_turntable_loop_seq')
        imported.assert_called_once_with('merge_turntable_loop_seq')
        self.assertEqual(names[0][0], '2')
        self.assertIn('--headless', names[0])
        self.assertIn('8080', names[0])
        self.assertIs(cv2.imshow, original)

    def test_preview_constructors_do_not_initialize_models_or_serial(self):
        cases = [('merge_turntable_loop_seq.py','MergeTurntableLoop'),
                 ('merge_turntable.py','MergeTurntable'), ('test_ring_place.py','RingPlaceTest'),
                 ('test_ring_place_grab.py','RingPlaceGrabTest')]
        def forbidden(*args, **kwargs): raise AssertionError('preview initialized model/serial')
        for filename, name in cases:
            with self.subTest(filename=filename):
                cap = SimpleNamespace(release=lambda: None)
                g = definitions(ROOT/filename, extra={
                    'open_camera':lambda index:(cap,0), 'set_camera_resolution':lambda cap,w,h:(w,h),
                    'TrtDetector':forbidden, 'RingDetector':forbidden, 'STM32Protocol':forbidden,
                    'CoordConverter':forbidden})
                args = g['parse_args'](['--preview-only','--headless'])
                obj = g[name](args)
                self.assertIs(obj.cap, cap)
                self.assertIsNone(obj.stm32)

    def test_three_nonwindow_run_loops_cleanup_camera_and_serial_on_interrupt(self):
        cases = [('merge_turntable_loop_seq.py','MergeTurntableLoop'),
                 ('merge_turntable.py','MergeTurntable'), ('test_ring_place.py','RingPlaceTest')]
        for filename, name in cases:
            with self.subTest(filename=filename), contextlib.redirect_stdout(io.StringIO()):
                events = []
                def stop(): raise KeyboardInterrupt()
                g = definitions(ROOT/filename)
                obj = g[name].__new__(g[name])
                obj.args = SimpleNamespace(preview_only=True, headless=True, stream_port=0, duration=0)
                obj.cap = SimpleNamespace(read=stop, release=lambda:events.append('cap'))
                obj.stm32 = SimpleNamespace(disconnect=lambda:events.append('serial'))
                with self.assertRaises(KeyboardInterrupt): obj.run()
                self.assertEqual(events, ['cap','serial'])

    def test_invalid_video_options_fail_before_hardware(self):
        g = definitions(ROOT/'merge_turntable_loop_seq.py')
        for argv in [['--stream-port','-1'], ['--stream-fps','nan'], ['--duration','-1']]:
            with self.subTest(argv=argv), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                g['parse_args'](argv)

    def test_all_changed_sources_have_python38_syntax(self):
        for path in list((ROOT.parent/'agv_vision').glob('*.py')) + list(ROOT.glob('*.py')):
            with self.subTest(path=path.name):
                ast.parse(path.read_text(encoding='utf-8'), feature_version=(3, 8))

    def test_model_code_has_no_onnx_or_pytorch_inference(self):
        for relative in ['agv_vision/yolo_detector.py', 'agv_vision/trt_detector.py',
                         'test/merge_turntable.py', 'test/merge_turntable_loop_seq.py', 'test/material_serial.py']:
            text = (ROOT.parent/relative).read_text(encoding='utf-8')
            for forbidden in ('readNetFromONNX', 'from ultralytics', 'import onnxruntime', '.predict('):
                self.assertNotIn(forbidden, text)


if __name__ == '__main__':
    unittest.main(verbosity=2)
