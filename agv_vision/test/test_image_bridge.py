"""使用真实 ROS 图像消息验证 OpenCV 4/5 环境中的完整图像链路。"""

from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import Mock

import numpy as np
from builtin_interfaces.msg import Time
from sensor_msgs.msg import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from agv_vision.image_bridge import ImageBridge
from agv_vision.camera_node import CameraNode
from agv_vision.task_manager_node_manual import TaskManagerNodeManual


class ImageBridgeTests(unittest.TestCase):
    def setUp(self):
        self.bridge = ImageBridge()

    def test_color_round_trip_preserves_pixels_and_ros_metadata(self):
        frame = np.arange(4 * 6 * 3, dtype=np.uint8).reshape(4, 6, 3)
        msg = self.bridge.cv2_to_imgmsg(frame, 'bgr8')
        self.assertEqual((msg.width, msg.height, msg.step, msg.encoding), (6, 4, 18, 'bgr8'))
        np.testing.assert_array_equal(self.bridge.imgmsg_to_cv2(msg, 'bgr8'), frame)

    def test_noncontiguous_camera_view_is_published_without_extra_bytes(self):
        frame = np.arange(8 * 10 * 3, dtype=np.uint8).reshape(8, 10, 3)[::2, ::2]
        msg = self.bridge.cv2_to_imgmsg(frame)
        self.assertEqual(len(msg.data), frame.shape[0] * frame.shape[1] * 3)
        np.testing.assert_array_equal(self.bridge.imgmsg_to_cv2(msg), frame)

    def test_padded_ros_rows_do_not_shift_pixels(self):
        msg = Image(height=2, width=2, encoding='bgr8', step=8,
                    data=bytes([1, 2, 3, 4, 5, 6, 99, 99, 7, 8, 9, 10, 11, 12, 99, 99]))
        frame = self.bridge.imgmsg_to_cv2(msg)
        np.testing.assert_array_equal(frame, np.arange(1, 13, dtype=np.uint8).reshape(2, 2, 3))
        frame[:] = 0
        self.assertEqual(msg.data[0], 1)

    def test_standard_camera_color_formats_convert_to_bgr(self):
        for encoding, pixel, bgr in (
                ('rgb8', [10, 20, 30], [30, 20, 10]),
                ('bgra8', [10, 20, 30, 255], [10, 20, 30]),
                ('rgba8', [10, 20, 30, 255], [30, 20, 10])):
            with self.subTest(encoding=encoding):
                frame = np.array([[pixel]], dtype=np.uint8)
                msg = self.bridge.cv2_to_imgmsg(frame, encoding)
                np.testing.assert_array_equal(self.bridge.imgmsg_to_cv2(msg), [[bgr]])

    def test_mono8_preview_expands_to_three_channels(self):
        mono = np.array([[0, 50], [100, 255]], dtype=np.uint8)
        msg = self.bridge.cv2_to_imgmsg(mono, 'mono8')
        np.testing.assert_array_equal(self.bridge.imgmsg_to_cv2(msg), np.repeat(mono[:, :, None], 3, axis=2))

    def test_truncated_or_inconsistent_ros_images_are_rejected(self):
        for step, data in ((5, bytes(12)), (6, bytes(10))):
            msg = Image(height=2, width=2, encoding='bgr8', step=step, data=data)
            with self.assertRaisesRegex(ValueError, '数据长度无效'):
                self.bridge.imgmsg_to_cv2(msg)

    def test_incorrect_dtype_and_channels_are_rejected(self):
        for frame in (np.zeros((2, 2, 3), np.float32), np.zeros((2, 2), np.uint8),
                      np.zeros((0, 2, 3), np.uint8)):
            with self.assertRaisesRegex(ValueError, 'uint8'):
                self.bridge.cv2_to_imgmsg(frame)

    def test_camera_to_task_to_preview_uses_real_messages_and_preserves_image(self):
        frame = np.full((480, 640, 3), [30, 80, 140], dtype=np.uint8)
        camera = CameraNode.__new__(CameraNode)
        camera.bridge = ImageBridge()
        camera.cap_main = Mock()
        camera.cap_qr = None
        camera.cap_main.read.return_value = (True, frame)
        camera.use_qr_cam = False
        camera.lock = threading.Lock()
        camera._main_frames = 0
        camera.width, camera.height = 640, 480
        camera.pub_main, camera.pub_status = Mock(), Mock()
        camera.get_logger = Mock(return_value=Mock())
        camera.get_clock = Mock(return_value=Mock())
        camera.get_clock().now().to_msg.return_value = Time(sec=123)
        camera.timer_callback()

        task = TaskManagerNodeManual.__new__(TaskManagerNodeManual)
        task.bridge = ImageBridge()
        task._frame_number = 0
        task.get_logger = Mock(return_value=Mock())
        task.pub_processed = Mock()
        task.image_callback(camera.pub_main.publish.call_args.args[0])
        self.assertEqual(task._frame_number, 1)
        np.testing.assert_array_equal(task._current_frame, frame)
        task._publish_image(task._current_frame)
        preview = task.pub_processed.publish.call_args.args[0]
        np.testing.assert_array_equal(self.bridge.imgmsg_to_cv2(preview), frame)
        task.get_logger().warn.assert_not_called()


if __name__ == '__main__':
    unittest.main()
