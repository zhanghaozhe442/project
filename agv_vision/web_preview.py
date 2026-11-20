"""ROS图像浏览器预览与本轮手动启动，不打开独立相机。"""

import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import threading
import time
from urllib.parse import parse_qs, urlsplit

import cv2
import numpy as np
from agv_vision.screen_start import manual_start_control, screen_start_qos


class PreviewState:
    """每个来源只保存最新帧，多个浏览器共用 JPEG 编码缓存。"""

    def __init__(self, fps=10.0, quality=75, stale_sec=2.0, clock=time.monotonic):
        if not math.isfinite(fps) or not 0.5 <= fps <= 30:
            raise ValueError('fps 必须在 0.5～30 之间')
        if not 40 <= quality <= 95:
            raise ValueError('quality 必须在 40～95 之间')
        self.fps, self.quality, self.stale_sec = fps, quality, stale_sec
        self.clock = clock
        self.lock = threading.Lock()
        self.control_lock = threading.Lock()
        self.encode_lock = threading.Lock()
        self.stop = threading.Event()
        self.frames = {name: dict(frame=None, sequence=0, received=None,
                                 times=deque(maxlen=90), error=None)
                       for name in ('raw', 'processed', 'qr')}
        self.jpeg_cache = {}
        self.values = {}
        self.start_callback = None
        self.start_requested_at = None
        self.started = clock()
        placeholder = np.full((480, 640, 3), (24, 31, 42), dtype=np.uint8)
        for index, line in enumerate(('WAITING FOR ROS IMAGE',
                                      'Start camera_node / AGV launch',
                                      'Manual start is available in the toolbar')):
            cv2.putText(placeholder, line, (35, 205 + index * 35),
                        cv2.FONT_HERSHEY_SIMPLEX, .65, (205, 215, 225), 1,
                        cv2.LINE_AA)
        ok, image = cv2.imencode('.jpg', placeholder)
        if not ok:
            raise RuntimeError('无法编码等待画面')
        self.placeholder = image.tobytes()

    def push_frame(self, source, frame):
        now = self.clock()
        with self.lock:
            stream = self.frames[source]
            stream.update(frame=frame, sequence=stream['sequence'] + 1,
                          received=now, error=None)
            stream['times'].append(now)

    def push_error(self, source, error):
        with self.lock:
            self.frames[source]['error'] = str(error)[:500]

    def push_value(self, name, value):
        with self.lock:
            self.values[name] = (value, self.clock())

    def _selected(self, source, now):
        processed, raw = self.frames['processed'], self.frames['raw']
        if source == 'processed':
            if (processed['received'] is not None
                    and now - processed['received'] <= self.stale_sec):
                return 'processed'
            if raw['frame'] is not None:
                return 'raw'
        return source

    def _manual_start_status(self, now):
        task, task_time = self.values.get('task', ('', float('-inf')))
        raw_status, status_time = self.values.get('start_status', ('null', float('-inf')))
        try:
            start_status = json.loads(raw_status)
        except (ValueError, TypeError):
            start_status = None
        control = manual_start_control(task, now - task_time, start_status, now - status_time)
        if self.start_callback is None:
            control.update(enabled=False, reason='启动服务尚未连接')
        elif control['enabled'] and self.start_requested_at is not None and now - self.start_requested_at < 2.:
            control.update(enabled=False, pending=True, reason='启动请求已发送，等待登记确认')
        return control

    def request_manual_start(self):
        with self.control_lock:
            with self.lock:
                control = self._manual_start_status(self.clock())
                callback = self.start_callback
            if not control['enabled']:
                return dict(accepted=False, message=control['reason'])
            try:
                callback()
            except Exception:
                return dict(accepted=False, message='启动请求发送失败，请检查ROS连接')
            with self.lock:
                self.start_requested_at = self.clock()
            return dict(accepted=True, message='启动请求已发送，等待任务节点确认')

    def snapshot(self, source):
        with self.encode_lock:
            now = self.clock()
            with self.lock:
                selected = self._selected(source, now)
                stream = self.frames[selected]
                frame, sequence = stream['frame'], stream['sequence']
            if frame is None:
                return self.placeholder, 'waiting'
            cached = self.jpeg_cache.get(selected)
            if cached and (cached[0] == sequence or now - cached[1] < 1.0 / self.fps):
                return cached[2], selected
            ok, jpeg = cv2.imencode('.jpg', frame,
                                    [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if not ok:
                raise RuntimeError('图像 JPEG 编码失败')
            data = jpeg.tobytes()
            self.jpeg_cache[selected] = (sequence, now, data)
            return data, selected

    def status(self):
        now = self.clock()
        with self.lock:
            streams = {}
            for name, stream in self.frames.items():
                received = stream['received']
                age = None if received is None else max(0., now - received)
                times = [stamp for stamp in stream['times'] if now - stamp <= 5.]
                fps = ((len(times) - 1) / (times[-1] - times[0])
                       if len(times) >= 2 and times[-1] > times[0] else 0.)
                frame = stream['frame']
                streams[name] = dict(age_sec=age, fresh=age is not None and age <= self.stale_sec,
                                     fps=round(fps, 1), frames=stream['sequence'],
                                     width=None if frame is None else int(frame.shape[1]),
                                     height=None if frame is None else int(frame.shape[0]),
                                     error=stream['error'])
            values = {name: dict(value=value, age_sec=max(0., now - stamp))
                      for name, (value, stamp) in self.values.items()}
            return dict(service='agv_web_preview', streams=streams, values=values, preview_fps=self.fps,
                        manual_start=self._manual_start_status(now),
                        uptime_sec=round(now - self.started, 1),
                        processed_source=self._selected('processed', now))


def create_server(state, host='0.0.0.0', port=8080):
    page = Path(__file__).with_name('web_preview.html').read_bytes()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def _headers(self, content_type, length=None, status=200):
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Cache-Control', 'no-store, max-age=0')
            self.send_header('X-Content-Type-Options', 'nosniff')
            if length is not None:
                self.send_header('Content-Length', str(length))
            self.end_headers()

        def do_GET(self):
            url = urlsplit(self.path)
            source = parse_qs(url.query).get('source', ['processed'])[0]
            try:
                if url.path in ('/', '/index.html'):
                    self._headers('text/html; charset=utf-8', len(page))
                    self.wfile.write(page)
                elif url.path == '/api/status':
                    data = json.dumps(state.status(), ensure_ascii=False,
                                      allow_nan=False).encode('utf-8')
                    self._headers('application/json; charset=utf-8', len(data))
                    self.wfile.write(data)
                elif url.path in ('/stream.mjpg', '/snapshot.jpg'):
                    if source not in state.frames:
                        self.send_error(400, 'source must be raw, processed or qr')
                        return
                    if url.path == '/snapshot.jpg':
                        data, _ = state.snapshot(source)
                        self._headers('image/jpeg', len(data))
                        self.wfile.write(data)
                        return
                    self._headers('multipart/x-mixed-replace; boundary=agvframe')
                    while not state.stop.is_set():
                        started = time.monotonic()
                        data, selected = state.snapshot(source)
                        self.wfile.write(
                            ('--agvframe\r\nContent-Type: image/jpeg\r\n'
                             'Content-Length: %d\r\nX-Preview-Source: %s\r\n\r\n'
                             % (len(data), selected)).encode('ascii'))
                        self.wfile.write(data + b'\r\n')
                        self.wfile.flush()
                        state.stop.wait(max(0., 1. / state.fps - (time.monotonic() - started)))
                else:
                    self.send_error(404)
            except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                pass  # 浏览器切换页面、暂停或断网。

        def do_POST(self):
            if urlsplit(self.path).path != '/api/manual_start':
                self.send_error(404)
                self.close_connection = True
                return
            origin = self.headers.get('Origin')
            if origin and urlsplit(origin).netloc != self.headers.get('Host'):
                self.send_error(403)
                self.close_connection = True
                return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if (self.headers.get('Content-Type', '').split(';')[0].strip() != 'application/json'
                        or not 0 < length <= 128 or json.loads(self.rfile.read(length)) != {}):
                    raise ValueError('expected empty JSON object')
            except (ValueError, TypeError, OSError):
                self.send_error(400)
                self.close_connection = True
                return
            result = state.request_manual_start()
            body = json.dumps(result, ensure_ascii=False).encode('utf-8')
            self._headers('application/json; charset=utf-8', len(body),
                          status=202 if result['accepted'] else 409)
            self.wfile.write(body)

        def setup(self):
            super().setup()
            self.connection.settimeout(5.)

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    server.block_on_close = False
    return server


def create_ros_node(state, raw_topic, processed_topic, qr_topic='/camera/qr_image_raw'):
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String, Bool
    from agv_vision.image_bridge import ImageBridge

    class WebPreviewNode(Node):
        def __init__(self):
            super().__init__('web_preview_node')
            self.pub_manual_start = self.create_publisher(Bool, '/task/manual_start', 10)
            state.start_callback = lambda: self.pub_manual_start.publish(Bool(data=True))
            bridge = ImageBridge()
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            self.subscriptions_kept = []
            for source, topic in [('raw', raw_topic), ('processed', processed_topic),
                                  ('qr', qr_topic)]:
                def receive(msg, name=source):
                    try:
                        state.push_frame(name, bridge.imgmsg_to_cv2(msg, 'bgr8'))
                    except Exception as error:
                        state.push_error(name, error)
                self.subscriptions_kept.append(self.create_subscription(Image, topic, receive, qos))
            for name, topic, message_type in [
                    ('task', '/task/status', String),
                    ('serial', '/serial_bridge/status', String),
                    ('qr', '/qr_scan/status', String),
                    ('camera', '/camera/status', Bool),
                    ('log', '/task/serial_log', String)]:
                def receive_value(msg, key=name):
                    value = msg.data[:2000] if isinstance(msg.data, str) else bool(msg.data)
                    state.push_value(key, value)
                self.subscriptions_kept.append(
                    self.create_subscription(message_type, topic, receive_value, 10))
            self.subscriptions_kept.append(self.create_subscription(
                String, '/serial_bridge/start_status',
                lambda msg: state.push_value('start_status', msg.data), screen_start_qos()))

    return WebPreviewNode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--fps', type=float, default=10.)
    parser.add_argument('--quality', type=int, default=75)
    parser.add_argument('--raw-topic', default='/camera/image_raw')
    parser.add_argument('--processed-topic', default='/material_detect/processed_image')
    parser.add_argument('--qr-topic', default='/camera/qr_image_raw')
    args = parser.parse_args()
    state = PreviewState(fps=args.fps, quality=args.quality)
    server = create_server(state, args.host, args.port)
    import rclpy
    from rclpy.executors import ExternalShutdownException
    node = None
    try:
        rclpy.init(args=[])
        node = create_ros_node(state, args.raw_topic, args.processed_topic, args.qr_topic)
        worker = threading.Thread(target=server.serve_forever, daemon=True, name='web-preview')
        worker.start()
        node.get_logger().info('浏览器预览已启动: http://%s:%s (0.0.0.0 表示监听所有网卡；浏览器填写 NX IP)'
                               % (args.host, server.server_port))
        node.get_logger().info('图像订阅 %s / %s / %s；预览上限 %g FPS；手动启动发布/task/manual_start' %
                               (args.raw_topic, args.processed_topic, args.qr_topic, args.fps))
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        state.stop.set()
        if 'worker' in locals():
            server.shutdown()
            worker.join(timeout=3.)
        server.server_close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
