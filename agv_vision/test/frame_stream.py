"""HTTP MJPEG preview with a single latest-frame buffer; no GUI or serial access."""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2


class FrameStream:
    def __init__(self, host='0.0.0.0', port=8080, fps=10.0, quality=75):
        self._condition = threading.Condition()
        self._jpeg = None
        self._sequence = 0
        self._closed = False
        self._last_encode = None
        self._period = 1.0 / fps
        self._quality = quality
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                path = self.path.split('?', 1)[0]
                if path == '/':
                    page = ('<!doctype html><html lang="zh-CN"><meta charset="utf-8">'
                            '<meta name="viewport" content="width=device-width,initial-scale=1">'
                            '<title>Jetson 摄像头预览</title>'
                            '<body style="margin:0;background:#152133;color:#fff;font-family:sans-serif">'
                            '<h2 style="margin:18px">Jetson 摄像头预览</h2>'
                            '<img src="/stream.mjpg" style="display:block;max-width:100%;margin:auto" '
                            'alt="等待摄像头画面"><p style="margin:18px">'
                            '<a style="color:#9ad3ff" href="/snapshot.jpg">查看当前帧</a></p></body></html>')
                    self._reply(200, 'text/html; charset=utf-8', page.encode('utf-8'))
                elif path == '/health':
                    with owner._condition:
                        status = {'frames': owner._sequence, 'has_frame': owner._jpeg is not None,
                                  'closed': owner._closed}
                    self._reply(200, 'application/json', json.dumps(status).encode('utf-8'))
                elif path == '/snapshot.jpg':
                    with owner._condition:
                        jpeg = owner._jpeg
                    self._reply(200 if jpeg else 503, 'image/jpeg' if jpeg else 'text/plain',
                                jpeg or b'Waiting for camera frame')
                elif path == '/stream.mjpg':
                    self._stream()
                else:
                    self._reply(404, 'text/plain', b'Not found')

            def _reply(self, status, content_type, data):
                self.send_response(status)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(data)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                try:
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def _stream(self):
                self.connection.settimeout(5.0)
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                sequence = -1
                try:
                    while True:
                        with owner._condition:
                            owner._condition.wait_for(
                                lambda: owner._closed or (owner._jpeg is not None and owner._sequence != sequence),
                                timeout=1.0)
                            if owner._closed:
                                return
                            if owner._jpeg is None or owner._sequence == sequence:
                                continue
                            jpeg, sequence = owner._jpeg, owner._sequence
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(jpeg)).encode('ascii') + b'\r\n\r\n' + jpeg + b'\r\n')
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                    return

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        self._thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self._thread.start()

    def publish(self, frame):
        now = time.monotonic()
        if self._closed or (self._last_encode is not None and now-self._last_encode < self._period):
            return False
        ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self._quality])
        if not ok:
            return False
        with self._condition:
            if self._closed:
                return False
            self._jpeg = jpeg.tobytes()
            self._sequence += 1
            self._last_encode = now
            self._condition.notify_all()
        return True

    def close(self):
        with self._condition:
            if self._closed:
                return
            self._closed = True
            self._condition.notify_all()
        self.server.shutdown()
        self.server.server_close()
        self._thread.join(timeout=2.0)
