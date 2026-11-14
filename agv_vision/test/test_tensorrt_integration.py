"""TensorRT changes execution only; all detection/ROI/coordinate logic is shared."""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from agv_vision.yolo_detector import YoloDetector
from agv_vision.coord_converter import CoordConverter


class TensorRTIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.engine = Path(self.directory.name) / 'best.engine'
        self.engine.touch()
        self.onnx = Path(self.directory.name) / 'best.onnx'
        self.onnx.touch()
        raw = np.zeros((1, 10, 3), np.float32)
        raw[0, :4, :] = [[60, 160, 260], [95, 160, 220], [32, 32, 32], [40, 40, 40]]
        for index, cls in enumerate((3, 1, 0)):
            raw[0, 4 + cls, index] = .95 - .02 * index
        self.runner = Mock(input_shape=(1, 3, 320, 320))
        self.runner.infer.return_value = raw
        net = Mock()
        net.forward.return_value = raw.copy()
        with patch('agv_vision.tensorrt_backend.TensorRTRunner', return_value=self.runner), \
                patch('agv_vision.yolo_detector.cv2.dnn.readNetFromONNX', return_value=net):
            self.trt = YoloDetector(self.engine, roi=[0, 96, 640, 384])
            self.cpu = YoloDetector(self.onnx, roi=[0, 96, 640, 384])
        self.frame = np.zeros((480, 640, 3), np.uint8)

    def test_same_raw_predictions_keep_all_targets_and_identical_roi_coordinates(self):
        actual = self.trt.detect_all(self.frame)
        self.assertEqual(actual, self.cpu.detect_all(self.frame))
        self.assertEqual({item['color_id'] for item in actual}, {1, 2, 4})
        self.assertEqual(self.runner.infer.call_args.args[0].shape, (1, 3, 320, 320))

    def test_current_color_can_be_selected_above_another_color(self):
        green = self.trt.find_target(self.frame, 4)
        red = self.trt.find_target(self.frame, 1)
        self.assertIsNotNone(green)
        self.assertLess(green['cy'], red['cy'])
        self.assertEqual(green, self.cpu.find_target(self.frame, 4))

    def test_box_to_mm_uses_the_same_converter(self):
        converter = CoordConverter(fx=746.69, fy=748.16, cx=329.57, cy=249.59)
        box = self.trt.find_target(self.frame, 4)['box']
        self.assertEqual(self.trt.box_width_to_mm(box, converter),
                         self.cpu.box_width_to_mm(box, converter))

    def test_failed_inference_does_not_return_previous_materials(self):
        self.assertTrue(self.trt.detect_all(self.frame))
        self.runner.infer.side_effect = RuntimeError('execution failed')
        with self.assertRaisesRegex(RuntimeError, 'execution failed'):
            self.trt.detect_all(self.frame)


if __name__ == '__main__':
    unittest.main()
