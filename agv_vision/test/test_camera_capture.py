"""验证采集后端、首帧发布和失败重连，不打开真实摄像头。"""

from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from agv_vision import camera_node as camera


class CameraCaptureTests(unittest.TestCase):
    def setUp(self):
        n = self.node = camera.CameraNode.__new__(camera.CameraNode)
        n.width, n.height, n.fps = 640, 480, 30.
        n.main_idx, n.qr_idx = 2, 3
        n.use_qr_cam = False
        n.auto_camera_select = False
        n._last_main_reconnect = n._last_qr_reconnect = float('-inf')
        n._last_auto_scan = float('-inf')
        n._camera_keys, n._auto_sources = {}, {}
        n.cap_main, n.cap_qr = None, None
        n._main_frames = 0
        n.lock = threading.Lock()
        n.get_logger = Mock(return_value=Mock())
        n.get_clock = Mock(return_value=Mock())
        n.pub_main, n.pub_qr, n.pub_status = Mock(), Mock(), Mock()
        n.bridge = Mock()
        n.bridge.cv2_to_imgmsg.return_value = SimpleNamespace(header=SimpleNamespace())

    def test_linux_capture_and_reconnect_keep_v4l2_mjpeg_configuration(self):
        n = self.node
        first, reopened = Mock(), Mock()
        with patch.object(camera.sys, 'platform', 'linux'), \
              patch.object(camera.cv2, 'VideoCapture', side_effect=[first, reopened]) as capture, \
              patch.object(camera.time, 'sleep'):
            n._init_cameras()
            n._last_main_reconnect = float('-inf')
            n._reconnect_main()
        self.assertEqual(capture.call_args_list[0].args, (2, camera.cv2.CAP_V4L2))
        self.assertEqual(capture.call_args_list[1].args, (2, camera.cv2.CAP_V4L2))
        for cap in (first, reopened):
            settings = [call.args for call in cap.set.call_args_list]
            self.assertEqual(settings[0], (camera.cv2.CAP_PROP_FOURCC,
                                           camera.cv2.VideoWriter_fourcc(*'MJPG')))
            self.assertIn((camera.cv2.CAP_PROP_FRAME_WIDTH, 640), settings)
            self.assertIn((camera.cv2.CAP_PROP_FRAME_HEIGHT, 480), settings)
        first.release.assert_called_once()

    def test_open_device_is_not_mistaken_for_first_published_frame(self):
        n = self.node
        with patch.object(camera.cv2, 'VideoCapture', return_value=Mock()):
            n._init_cameras()
        self.assertEqual(n._main_frames, 0)
        n.pub_main.publish.assert_not_called()
        frame = np.full((480, 640, 3), 100, dtype=np.uint8)
        n.cap_main.read.return_value = (True, frame)
        n.timer_callback()
        self.assertEqual(n._main_frames, 1)
        n.pub_main.publish.assert_called_once()
        self.assertTrue(n.pub_status.publish.call_args.args[0].data)
        self.assertTrue(any('首帧已发布' in call.args[0]
                            for call in n.get_logger().info.call_args_list))

    def test_empty_frames_reconnect_instead_of_publishing_invalid_images(self):
        n = self.node
        n.cap_main = Mock()
        n.cap_main.read.return_value = (True, np.zeros((0, 0, 3), dtype=np.uint8))
        n._reconnect_main = Mock()
        n.timer_callback()
        n.pub_main.publish.assert_not_called()
        n._reconnect_main.assert_called_once()
        self.assertFalse(n.pub_status.publish.call_args.args[0].data)

    def test_auto_selection_finds_same_devices_after_replug(self):
        n = self.node
        n.auto_camera_select = n.use_qr_cam = True
        original = [dict(path='/dev/video2', key='main-usb', name='HD'),
                    dict(path='/dev/video0', key='qr-usb', name='FHD')]
        moved = [dict(path='/dev/video1', key='main-usb', name='HD'),
                 dict(path='/dev/video4', key='qr-usb', name='FHD')]
        with patch.object(camera, 'discover_cameras', side_effect=[original, moved]):
            self.assertEqual(n._camera_source('main'), '/dev/video2')
            self.assertEqual(n._camera_source('qr'), '/dev/video0')
            n._last_auto_scan = float('-inf')
            self.assertEqual(n._camera_source('main'), '/dev/video1')
            self.assertEqual(n._camera_source('qr'), '/dev/video4')

    def test_initial_open_failure_is_retried_by_timer(self):
        n = self.node
        n._reconnect_main = Mock()
        n.timer_callback()
        n._reconnect_main.assert_called_once()
        n.pub_main.publish.assert_not_called()


if __name__ == '__main__':
    unittest.main()
