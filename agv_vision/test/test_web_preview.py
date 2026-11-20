"""浏览器预览HTTP/MJPEG、断流回退和固定手动启动接口验证。"""
import http.client
import json
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from agv_vision.web_preview import PreviewState, create_server


class PreviewStateTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.state = PreviewState(clock=lambda: self.now)
        self.state.push_value('start_status', json.dumps(dict(
            connected=False, can_request=True, pending=False, released=False, started=False, error=None)))
        self.frame = np.full((480, 640, 3), 180, dtype=np.uint8)

    def test_no_image_returns_valid_waiting_jpeg(self):
        jpeg, selected = self.state.snapshot('processed')
        self.assertEqual(selected, 'waiting')
        self.assertEqual(cv2.imdecode(np.frombuffer(jpeg, np.uint8), 1).shape, (480, 640, 3))
        self.assertIsNone(self.state.status()['streams']['raw']['age_sec'])

    def test_processed_falls_back_to_current_raw_when_missing_or_stale(self):
        self.state.push_frame('raw', self.frame)
        self.assertEqual(self.state.snapshot('processed')[1], 'raw')
        self.state.push_frame('processed', self.frame)
        self.assertEqual(self.state.snapshot('processed')[1], 'processed')
        self.now += 2.5
        self.state.push_frame('raw', self.frame)
        self.assertEqual(self.state.snapshot('processed')[1], 'raw')
        self.assertFalse(self.state.status()['streams']['processed']['fresh'])

    def test_stale_image_remains_explicitly_stale_and_receive_fps_expires(self):
        for _ in range(5):
            self.state.push_frame('raw', self.frame)
            self.now += .1
        self.assertAlmostEqual(self.state.status()['streams']['raw']['fps'], 10.)
        self.now += 8.
        status = self.state.status()['streams']['raw']
        self.assertFalse(status['fresh'])
        self.assertEqual(status['fps'], 0.)
        self.assertGreater(status['age_sec'], 8.)

    def test_all_clients_share_rate_limited_jpeg_and_latest_frame_wins(self):
        self.state.push_frame('raw', self.frame)
        with patch('agv_vision.web_preview.cv2.imencode', wraps=cv2.imencode) as encode:
            first = self.state.snapshot('raw')[0]
            self.state.snapshot('raw')
            self.state.push_frame('raw', np.zeros_like(self.frame))
            self.assertEqual(first, self.state.snapshot('raw')[0])
            self.assertEqual(encode.call_count, 1)
            self.now += .2
            latest = self.state.snapshot('raw')[0]
            self.assertEqual(encode.call_count, 2)
            self.assertLess(cv2.imdecode(np.frombuffer(latest, np.uint8), 1).mean(), 1.)

    def test_qr_stream_is_independent_and_never_falls_back_to_main_camera(self):
        self.state.push_frame('raw', self.frame)
        self.assertEqual(self.state.snapshot('qr')[1], 'waiting')
        self.state.push_frame('qr', np.zeros_like(self.frame))
        jpeg, selected = self.state.snapshot('qr')
        self.assertEqual(selected, 'qr')
        self.assertLess(cv2.imdecode(np.frombuffer(jpeg, np.uint8), 1).mean(), 1.)
        self.now += 3.
        self.state.push_frame('raw', self.frame)
        self.assertFalse(self.state.status()['streams']['qr']['fresh'])
        self.assertEqual(self.state.snapshot('qr')[1], 'qr')

    def test_values_and_conversion_errors_are_reported(self):
        self.state.push_value('serial', 'connected')
        self.state.push_error('raw', 'unsupported encoding')
        self.now += 4.
        status = self.state.status()
        self.assertEqual(status['values']['serial']['age_sec'], 4.)
        self.assertEqual(status['streams']['raw']['error'], 'unsupported encoding')
        self.state.push_frame('raw', self.frame)
        self.assertIsNone(self.state.status()['streams']['raw']['error'])
        json.dumps(status, allow_nan=False)

    def test_invalid_limits_are_rejected(self):
        for fps in (0, 31, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                PreviewState(fps=fps)

    def test_manual_start_needs_fresh_task_and_bridge_but_not_serial_device(self):
        callback = self.state.start_callback = Mock()
        self.assertFalse(self.state.request_manual_start()['accepted'])
        self.state.push_value('task', 'wait_screen_start: waiting START')
        self.state.push_value('serial', 'connected')
        self.assertTrue(self.state.request_manual_start()['accepted'])
        self.assertFalse(self.state.request_manual_start()['accepted'])
        callback.assert_called_once_with()
        self.now += 3.1
        self.assertFalse(self.state.request_manual_start()['accepted'])
        for task in ('goto_qr', 'b1_process', 'all_done', 'screen_start_error'):
            self.state.push_value('task', task)
            self.state.push_value('serial', 'connected')
            self.assertFalse(self.state.request_manual_start()['accepted'])
        self.state.push_value('task', 'wait_screen_start')
        self.state.push_value('serial', 'disconnected')
        self.state.push_value('start_status', json.dumps(dict(
            connected=False, can_request=True, pending=False, released=False, started=False, error=None)))
        self.assertTrue(self.state.request_manual_start()['accepted'])
        self.assertEqual(callback.call_count, 2)

    def test_failed_publish_can_retry_and_does_not_claim_start_success(self):
        self.state.push_value('task', 'wait_screen_start')
        self.state.push_value('serial', 'connected')
        self.state.start_callback = Mock(side_effect=RuntimeError('ROS stopped'))
        self.assertFalse(self.state.request_manual_start()['accepted'])
        self.state.start_callback = Mock()
        self.assertTrue(self.state.request_manual_start()['accepted'])


class PreviewHTTPTests(unittest.TestCase):
    def setUp(self):
        self.state.push_value('start_status', json.dumps(dict(
            connected=False, can_request=True, pending=False, released=False, started=False, error=None)))
        self.state.start_requested_at = None

    @classmethod
    def setUpClass(cls):
        cls.state = PreviewState()
        cls.state.push_frame('raw', np.full((480, 640, 3), 120, np.uint8))
        cls.server = create_server(cls.state, '127.0.0.1', 0)
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.state.stop.set()
        cls.server.shutdown()
        cls.server.server_close()
        cls.thread.join(timeout=2.)

    def connection(self):
        connection = http.client.HTTPConnection('127.0.0.1', self.server.server_port, timeout=3.)
        self.addCleanup(connection.close)
        return connection

    def test_page_and_json_are_available_without_ros_or_camera(self):
        connection = self.connection()
        connection.request('GET', '/')
        response = connection.getresponse()
        self.assertEqual(response.status, 200)
        self.assertIn('不发送导航', response.read().decode())
        connection.request('GET', '/api/status')
        response = connection.getresponse()
        self.assertEqual(response.status, 200)
        self.assertIn('no-store', response.getheader('Cache-Control'))
        self.assertEqual(json.loads(response.read())['streams']['raw']['width'], 640)

    def test_snapshot_defaults_to_processed_and_falls_back_to_raw(self):
        connection = self.connection()
        connection.request('GET', '/snapshot.jpg')
        response = connection.getresponse()
        self.assertEqual(response.getheader('Content-Type'), 'image/jpeg')
        self.assertEqual(cv2.imdecode(np.frombuffer(response.read(), np.uint8), 1).shape,
                         (480, 640, 3))

    def test_mjpeg_has_decodable_frame_and_does_not_block_status_requests(self):
        connection = self.connection()
        connection.request('GET', '/stream.mjpg?source=raw')
        response = connection.getresponse()
        self.assertEqual(response.status, 200)
        self.assertIn('multipart/x-mixed-replace', response.getheader('Content-Type'))
        self.assertEqual(response.readline(), b'--agvframe\r\n')
        headers = {}
        while True:
            line = response.readline()
            if line == b'\r\n':
                break
            key, value = line.decode().strip().split(': ', 1)
            headers[key] = value
        data = response.read(int(headers['Content-Length']))
        self.assertEqual(cv2.imdecode(np.frombuffer(data, np.uint8), 1).shape, (480, 640, 3))
        another = self.connection()
        another.request('GET', '/api/status')
        status = another.getresponse()
        self.assertEqual(status.status, 200)
        status.read()

    def test_invalid_source_is_rejected(self):
        connection = self.connection()
        connection.request('GET', '/stream.mjpg?source=unknown')
        response = connection.getresponse()
        self.assertEqual(response.status, 400)
        response.read()

    def test_no_other_control_endpoint_or_get_mutation(self):
        connection = self.connection()
        connection.request('POST', '/task/manual_arrive', body='true')
        response = connection.getresponse()
        self.assertEqual(response.status, 404)
        response.read()
        other = self.connection()
        other.request('GET', '/task/manual_arrive')
        response = other.getresponse()
        self.assertEqual(response.status, 404)
        response.read()
        other.request('GET', '/api/manual_start')
        response = other.getresponse()
        self.assertEqual(response.status, 404)
        response.read()

    def test_manual_start_post_sends_one_fixed_request_without_image_requirement(self):
        self.state.push_value('task', 'wait_screen_start: waiting START')
        self.state.push_value('serial', 'connected')
        self.state.start_requested_at = None
        callback = Mock()
        with patch.object(self.state, 'start_callback', callback):
            for expected in (202, 409):
                connection = self.connection()
                connection.request('POST', '/api/manual_start', body='{}',
                                   headers={'Content-Type': 'application/json'})
                response = connection.getresponse()
                self.assertEqual(response.status, expected)
                result = json.loads(response.read())
                self.assertEqual(result['accepted'], expected == 202)
        callback.assert_called_once_with()

    def test_manual_start_rejects_foreign_origin_and_arbitrary_commands(self):
        self.state.push_value('task', 'wait_screen_start')
        self.state.push_value('serial', 'connected')
        self.state.start_requested_at = None
        callback = Mock()
        with patch.object(self.state, 'start_callback', callback):
            for body, headers, expected in (
                    ('{}', {'Content-Type': 'application/json', 'Origin': 'http://example.invalid'}, 403),
                    ('true', {'Content-Type': 'text/plain'}, 400),
                    ('{"cmd":"MOVE_ABS 2"}', {'Content-Type': 'application/json'}, 400)):
                connection = self.connection()
                connection.request('POST', '/api/manual_start', body=body, headers=headers)
                response = connection.getresponse()
                self.assertEqual(response.status, expected)
                response.read()
        callback.assert_not_called()

    def test_unplugged_request_is_accepted_then_shown_as_registered(self):
        self.state.push_value('task', 'wait_screen_start')
        self.state.push_value('serial', 'disconnected')
        callback = Mock()
        with patch.object(self.state, 'start_callback', callback):
            connection = self.connection()
            connection.request('POST', '/api/manual_start', body='{}',
                               headers={'Content-Type': 'application/json'})
            response = connection.getresponse()
            self.assertEqual(response.status, 202)
            response.read()
            callback.assert_called_once()
            self.state.push_value('start_status', json.dumps(dict(
                connected=False, can_request=False, pending=True, released=False, started=False, error=None)))
            connection.request('GET', '/api/status')
            response = connection.getresponse()
            control = json.loads(response.read())['manual_start']
            self.assertFalse(control['enabled'])
            self.assertTrue(control['pending'])
            self.assertIn('等待串口连接', control['reason'])

    def test_qr_snapshot_does_not_return_main_camera_frame(self):
        self.state.push_frame('qr', np.zeros((240, 320, 3), np.uint8))
        connection = self.connection()
        connection.request('GET', '/snapshot.jpg?source=qr')
        response = connection.getresponse()
        image = cv2.imdecode(np.frombuffer(response.read(), np.uint8), 1)
        self.assertEqual(response.status, 200)
        self.assertEqual(image.shape, (240, 320, 3))
        self.assertLess(image.mean(), 1.)


if __name__ == '__main__':
    unittest.main()
