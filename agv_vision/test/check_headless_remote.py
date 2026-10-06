"""Headless, video HTTP and managed-process checks. No camera/serial/model is opened."""
import argparse
import ast
import http.client
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest import mock

import cv2
import numpy as np

import frame_stream
import vision_control

ROOT = Path(__file__).resolve().parent
tree = ast.parse((ROOT/'test_ring_place_grab.py').read_text(encoding='utf-8'), feature_version=(3, 8))
nodes = [n for n in tree.body if isinstance(n, ast.Assign) and
         all(isinstance(t, ast.Name) and t.id not in {'SCRIPT_DIR', 'PROJECT_DIR', 'WS_DIR'} for t in n.targets)]
nodes += [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))
          and n.name in {'parse_args', 'RingPlaceGrabTest'}]


def forbidden(*args, **kwargs):
    raise AssertionError('Preview/headless mode touched GUI, detection or serial')


class FakeCamera:
    def __init__(self):
        self.reads = 0
        self.released = False
        self.frame = np.zeros((24, 32, 3), np.uint8)

    def read(self):
        self.reads += 1
        return (True, self.frame) if self.reads <= 2 else (False, None)

    def release(self):
        self.released = True


def preview(args=None):
    camera = FakeCamera()
    namespace = {'argparse': argparse, 'math': math, 'os': SimpleNamespace(name='posix', environ={}, path=os.path),
                 'time': time, 'WS_DIR': str(ROOT), 'SCRIPT_DIR': str(ROOT),
                 'cv2': SimpleNamespace(imshow=forbidden, waitKey=forbidden, destroyAllWindows=forbidden),
                 'open_camera': lambda index: (camera, 0),
                 'set_camera_resolution': lambda cap, w, h: (w, h),
                 'list_video_indices': lambda: [0],
                 'RingDetector': forbidden, 'CoordConverter': forbidden,
                 'MaterialSlotTracker': forbidden, 'connect_serial': forbidden}
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(ROOT/'test_ring_place_grab.py'), 'exec'), namespace)
    parsed = namespace['parse_args'](['--preview-only', '--no-ros']+(args or []))
    return namespace['RingPlaceGrabTest'](parsed), camera, namespace


class HeadlessChecks(unittest.TestCase):
    def test_preview_skips_serial_and_models(self):
        obj, camera, _ = preview()
        self.assertIsNone(obj.stm32)
        self.assertIsNone(obj.detector)
        self.assertIsNone(obj.converter)
        self.assertFalse(camera.released)

    def test_no_display_automatically_skips_gui_and_releases_camera(self):
        obj, camera, _ = preview()
        obj.run()
        self.assertEqual(camera.reads, 7)
        self.assertTrue(camera.released)

    def test_headless_skips_gui_even_when_display_is_present(self):
        obj, camera, namespace = preview(['--headless'])
        namespace['os'].environ['DISPLAY'] = ':0'
        obj.run()
        self.assertTrue(camera.released)

    def test_duration_limits_capture_without_gui(self):
        obj, camera, namespace = preview(['--duration', '1'])
        namespace['time'] = SimpleNamespace(monotonic=mock.Mock(side_effect=[0, .5, 2]))
        obj.run()
        self.assertEqual(camera.reads, 1)
        self.assertTrue(camera.released)

    def test_interrupt_releases_camera_and_closes_stream(self):
        obj, camera, _ = preview(['--headless', '--stream-port', '8080'])
        camera.read = mock.Mock(side_effect=KeyboardInterrupt)
        server = SimpleNamespace(port=8080, close=mock.Mock(), publish=mock.Mock())
        with mock.patch.object(frame_stream, 'FrameStream', return_value=server):
            with self.assertRaises(KeyboardInterrupt):
                obj.run()
        self.assertTrue(camera.released)
        server.close.assert_called_once()


class StreamChecks(unittest.TestCase):
    def setUp(self):
        self.stream = frame_stream.FrameStream('127.0.0.1', 0, fps=10)
        self.client = http.client.HTTPConnection('127.0.0.1', self.stream.port, timeout=3)

    def tearDown(self):
        self.client.close()
        self.stream.close()

    def get(self, path):
        self.client.request('GET', path)
        return self.client.getresponse()

    def test_waiting_snapshot_and_health(self):
        response = self.get('/snapshot.jpg')
        self.assertEqual(response.status, 503)
        response.read()
        response = self.get('/health')
        self.assertFalse(json.loads(response.read())['has_frame'])

    def test_latest_jpeg_and_encoding_rate_limit(self):
        first = np.zeros((20, 30, 3), np.uint8)
        latest = np.full_like(first, 180)
        with mock.patch.object(frame_stream.time, 'monotonic', side_effect=[1, 1.01, 1.2]):
            self.assertTrue(self.stream.publish(first))
            self.assertFalse(self.stream.publish(latest))
            self.assertTrue(self.stream.publish(latest))
        response = self.get('/snapshot.jpg')
        decoded = cv2.imdecode(np.frombuffer(response.read(), np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(decoded.shape, latest.shape)
        self.assertAlmostEqual(float(decoded.mean()), 180, delta=2)
        self.assertEqual(self.stream._sequence, 2)

    def test_multipart_frame_is_decodable(self):
        self.stream.publish(np.full((24, 32, 3), 80, np.uint8))
        response = self.get('/stream.mjpg')
        self.assertEqual(response.status, 200)
        self.assertIn('boundary=frame', response.getheader('Content-Type'))
        self.assertEqual(response.readline(), b'--frame\r\n')
        self.assertEqual(response.readline(), b'Content-Type: image/jpeg\r\n')
        size = int(response.readline().split(b':')[1])
        self.assertEqual(response.readline(), b'\r\n')
        jpeg = response.read(size)
        self.assertIsNotNone(cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR))

    def test_close_unblocks_a_waiting_video_client(self):
        response = self.get('/stream.mjpg')
        self.stream.close()
        self.assertEqual(response.read(), b'')
        self.assertFalse(self.stream.publish(np.zeros((2, 2, 3), np.uint8)))


class Recorder:
    def __init__(self):
        self.actions = []

    def status(self):
        return {'running': False, 'pid': None, 'mode': None, 'exit_code': None, 'stream_port': 8080}

    def start(self, *args):
        self.actions.append(('start', args))

    def stop(self):
        self.actions.append(('stop', ()))

    def tail(self):
        return 'test log'


class ControlHTTPChecks(unittest.TestCase):
    def setUp(self):
        self.manager = Recorder()
        self.server = vision_control.make_server('127.0.0.1', 0, self.manager)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.client = http.client.HTTPConnection('127.0.0.1', self.server.server_address[1], timeout=3)
        self.client.request('GET', '/')
        page = self.client.getresponse().read().decode()
        self.token = re.search("const token='([0-9a-f]+)'", page).group(1)

    def tearDown(self):
        self.client.close()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)

    def post(self, path, data, token=None, origin=None):
        headers = {'Content-Type': 'application/json'}
        if token is not None:
            headers['X-AGV-Token'] = token
        if origin is not None:
            headers['Origin'] = origin
        self.client.request('POST', path, json.dumps(data), headers)
        response = self.client.getresponse()
        status = response.status
        response.read()
        return status

    def test_page_and_status_do_not_start_any_process(self):
        self.client.request('GET', '/api/status')
        self.assertFalse(json.loads(self.client.getresponse().read())['running'])
        self.assertFalse(self.manager.actions)

    def test_start_stop_from_valid_page(self):
        self.assertEqual(self.post('/api/start', {'mode': 'preview', 'camera': 1, 'resolution': 320}, self.token), 200)
        self.assertEqual(self.post('/api/stop', {}, self.token), 200)
        self.assertEqual(self.manager.actions, [('start', ('preview', 1, 320)), ('stop', ())])

    def test_missing_token_or_foreign_origin_cannot_control(self):
        self.assertEqual(self.post('/api/start', {'mode': 'vision'}), 403)
        self.assertEqual(self.post('/api/start', {'mode': 'vision'}, self.token, 'http://elsewhere.invalid'), 403)
        self.assertFalse(self.manager.actions)

    def test_invalid_json_shape_cannot_start(self):
        self.assertEqual(self.post('/api/start', [], self.token), 400)
        self.assertFalse(self.manager.actions)


class ProcessChecks(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.manager = vision_control.VisionProcess(log_path=Path(self.temp.name)/'vision.log')

    def tearDown(self):
        if os.name == 'posix':
            self.manager.stop()
        self.temp.cleanup()

    def test_preview_uses_same_interpreter_and_no_serial_mode(self):
        child = SimpleNamespace(pid=123, poll=lambda: None)
        with mock.patch.object(vision_control.subprocess, 'Popen', return_value=child) as launch:
            self.manager.start('preview', 2, 320)
            argv = launch.call_args[0][0]
            self.assertEqual(argv[0], vision_control.sys.executable)
            for flag in ('--headless', '--preview-only', '--no-ros'):
                self.assertIn(flag, argv)
            self.assertEqual(argv[argv.index('--stream-host')+1], '127.0.0.1')
            self.assertTrue(launch.call_args[1]['start_new_session'])
            with self.assertRaises(ValueError):
                self.manager.start('vision')
            launch.assert_called_once()
        self.manager.process = None
        self.manager.stop()

    def test_bad_input_never_launches(self):
        with mock.patch.object(vision_control.subprocess, 'Popen') as launch:
            for mode, camera, res in (('shell', 0, 640), ('vision', True, 640), ('vision', 64, 640), ('vision', 0, 720)):
                with self.assertRaises(ValueError):
                    self.manager.start(mode, camera, res)
            launch.assert_not_called()

    def test_stop_when_already_exited_does_not_signal(self):
        self.manager.process = SimpleNamespace(pid=123, poll=lambda: 0)
        with mock.patch.object(vision_control.os, 'killpg', create=True) as kill:
            self.manager.stop()
            kill.assert_not_called()

    @unittest.skipUnless(os.name == 'posix', 'Actual process-group cleanup is checked on NX/Linux')
    def test_real_managed_child_start_stop_without_hardware(self):
        worker = Path(self.temp.name)/'stub.py'
        worker.write_text("import time\nprint('READY_NO_HARDWARE',flush=True)\nwhile True: time.sleep(.1)\n", encoding='utf-8')
        with mock.patch.object(vision_control, 'SCRIPT', worker):
            self.manager.start('vision')
        self.assertTrue(self.manager.status()['running'])
        limit = time.monotonic()+5
        while 'READY_NO_HARDWARE' not in self.manager.tail() and time.monotonic() < limit:
            time.sleep(.05)
        self.assertIn('READY_NO_HARDWARE', self.manager.tail())
        self.manager.stop()
        self.assertFalse(self.manager.status()['running'])
        self.assertIsNotNone(self.manager.process.returncode)


if __name__ == '__main__':
    unittest.main(verbosity=2)
