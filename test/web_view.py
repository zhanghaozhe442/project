#!/usr/bin/env python3
"""无桌面环境下的浏览器实时画面 (MJPEG) + 按键转发。

用法 (脚本内):
    from web_view import WebViewer, display_available
    viewer = WebViewer('Ring Place', port=8080)
    viewer.update(display_frame)       # 每帧调用
    key = viewer.get_key()             # 浏览器按钮 -> 'q'/'s'/... 或 None
    viewer.close()

浏览器打开 http://<机器IP>:<端口>/ 即可看画面并点按钮代替键盘。
页面同时提供 /snapshot.jpg 与 /key?k=q 接口, 便于脚本/curl 调用。
"""

import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

import cv2

_PAGE = """<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>__TITLE__</title>
<style>
  body{margin:0;background:#111;color:#ddd;font-family:system-ui,sans-serif}
  header{padding:8px 12px;font-size:15px;color:#4fc3f7}
  img{display:block;width:100%;max-width:1280px;margin:0 auto;background:#000}
  .bar{max-width:1280px;margin:8px auto;padding:0 12px;display:flex;
       flex-wrap:wrap;gap:8px;align-items:center}
  button{background:#263238;color:#e0e0e0;border:1px solid #455a64;
         border-radius:6px;padding:9px 14px;font-size:14px;cursor:pointer}
  button:active{background:#37474f}
  .hint{color:#78909c;font-size:12px;padding:4px 12px 16px}
</style></head><body>
<header>__TITLE__ &nbsp; <span id="fps" style="color:#78909c;font-size:12px"></span></header>
<img id="video" src="/stream.mjpg" alt="waiting for frame">
<div class="bar">
  <button onclick="press('q')">q 退出</button>
  <button onclick="press('s')">s 截图</button>
  <button onclick="press('r')">r 重置</button>
  <button onclick="press('c')">c 模拟完成</button>
  <button onclick="press(' ')">空格 强制</button>
  <button onclick="press('g')">g 抓取</button>
  <button onclick="press('f')">f 推进</button>
  <button onclick="press('1')">1</button>
  <button onclick="press('2')">2</button>
  <button onclick="press('3')">3</button>
  <button onclick="press('4')">4</button>
  <button onclick="press('5')">5</button>
  <button onclick="press('6')">6</button>
  <a href="/snapshot.jpg" target="_blank"><button>保存当前帧</button></a>
</div>
<div class="hint">画面为实时 MJPEG。按钮等同于在脚本窗口按对应键。</div>
<script>
function press(k){fetch('/key?k='+encodeURIComponent(k)).catch(function(){});}
var v=document.getElementById('video');
v.onerror=function(){setTimeout(function(){v.src='/stream.mjpg?t='+Date.now();},1000);};
setInterval(function(){fetch('/status').then(function(r){return r.json();})
  .then(function(s){document.getElementById('fps').textContent=
    'frames='+s.frames+'  last='+s.age_sec.toFixed(1)+'s';}).catch(function(){});},2000);
</script></body></html>
"""


def display_available():
    """当前进程是否有真正可用的本地图形显示 (窗口)。

    仅检查 $DISPLAY 不够: SSH 下变量可能存在却连不上 X server,
    这里会验证 X socket / TCP 端口, 避免误判导致 Qt 崩溃。
    """
    if not sys.platform.startswith('linux'):
        return True
    for line in cv2.getBuildInformation().splitlines():
        text = line.strip()
        if text.startswith('GUI:') and text.split(':', 1)[1].strip() == 'NONE':
            return False
    display = os.environ.get('DISPLAY', '')
    if display:
        try:
            host, rest = display.rsplit(':', 1)
            number = int(rest.split('.')[0])
        except ValueError:
            return False
        if host in ('', 'unix'):
            return os.path.exists('/tmp/.X11-unix/X%d' % number)
        import socket
        try:
            with socket.create_connection((host, 6000 + number), timeout=0.3):
                return True
        except OSError:
            return False
    wayland = os.environ.get('WAYLAND_DISPLAY', '')
    if wayland:
        path = wayland if os.path.isabs(wayland) else os.path.join(
            os.environ.get('XDG_RUNTIME_DIR', ''), wayland)
        return os.path.exists(path)
    return False


class WebViewer:
    """后台线程提供 MJPEG 页面, 主循环只需 update()/get_key()。"""

    def __init__(self, title='AGV Vision', host='0.0.0.0', port=8080,
                 quality=80, fps=20.0):
        self.title = title
        self.quality = int(quality)
        self.fps = max(1.0, float(fps))
        self.host = host
        self.port = int(port)
        self._cond = threading.Condition()
        self._encode_lock = threading.Lock()
        self._frame = None
        self._seq = 0
        self._jpeg = (None, -1)
        self._key = None
        self._stop = threading.Event()
        self._server = None

        handler = self._make_handler()
        last_error = None
        for candidate in range(self.port, self.port + 20):
            try:
                self._server = ThreadingHTTPServer((host, candidate), handler)
                self.port = candidate
                break
            except OSError as error:
                last_error = error
        if self._server is None:
            raise RuntimeError('浏览器端口不可用: %s' % last_error)
        self._server.daemon_threads = True
        self._server.block_on_close = False
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            name='web-view', daemon=True)
        self._thread.start()
        print('🌐 浏览器画面: http://<本机IP>:%d/  (Ctrl+C 退出)' % self.port)

    # ---------------- 主循环接口 ----------------

    def update(self, frame):
        with self._cond:
            self._frame = frame
            self._seq += 1
            self._cond.notify_all()

    def get_key(self):
        with self._cond:
            key = self._key
            self._key = None
            return key

    def press(self, key):
        if not key:
            return
        with self._cond:
            self._key = key[0]
            self._cond.notify_all()

    def close(self):
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None

    # ---------------- HTTP ----------------

    def _jpeg_for(self, last_seq):
        with self._cond:
            if last_seq is not None:
                self._cond.wait_for(
                    lambda: self._seq != last_seq or self._stop.is_set(),
                    timeout=1.0)
            frame, seq = self._frame, self._seq
        if frame is None:
            return None, seq
        with self._encode_lock:
            data, cached_seq = self._jpeg
            if cached_seq != seq:
                ok, buf = cv2.imencode(
                    '.jpg', frame,
                    [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
                if not ok:
                    return None, seq
                data = buf.tobytes()
                self._jpeg = (data, seq)
        return data, seq

    def _make_handler(self):
        viewer = self
        page = _PAGE.replace('__TITLE__', viewer.title).encode('utf-8')

        class Handler(BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'

            def log_message(self, *args):
                pass

            def _send(self, content_type, body):
                self.send_response(200)
                self.send_header('Content-Type', content_type)
                self.send_header('Cache-Control', 'no-store, max-age=0')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                url = urlsplit(self.path)
                try:
                    if url.path in ('/', '/index.html'):
                        self._send('text/html; charset=utf-8', page)
                    elif url.path == '/status':
                        with viewer._cond:
                            seq = viewer._seq
                        body = ('{"frames": %d, "port": %d}'
                                % (seq, viewer.port)).encode('ascii')
                        self._send('application/json', body)
                    elif url.path == '/snapshot.jpg':
                        data, _ = viewer._jpeg_for(None)
                        if data is None:
                            self.send_error(503, 'no frame yet')
                            return
                        self._send('image/jpeg', data)
                    elif url.path in ('/stream.mjpg', '/stream'):
                        self.send_response(200)
                        self.send_header(
                            'Content-Type',
                            'multipart/x-mixed-replace; boundary=frame')
                        self.send_header('Cache-Control', 'no-store')
                        self.end_headers()
                        last_seq = -1
                        while not viewer._stop.is_set():
                            started = time.monotonic()
                            data, seq = viewer._jpeg_for(last_seq)
                            if data is None:
                                viewer._stop.wait(0.2)
                                continue
                            last_seq = seq
                            self.wfile.write(
                                ('--frame\r\nContent-Type: image/jpeg\r\n'
                                 'Content-Length: %d\r\n\r\n'
                                 % len(data)).encode('ascii'))
                            self.wfile.write(data + b'\r\n')
                            self.wfile.flush()
                            viewer._stop.wait(max(
                                0.0, 1.0 / viewer.fps
                                - (time.monotonic() - started)))
                    elif url.path == '/key':
                        key = parse_qs(url.query).get('k', [''])[0]
                        if key == 'space':
                            key = ' '
                        viewer.press(key)
                        self._send('application/json', b'{"ok": true}')
                    else:
                        self.send_error(404)
                except (BrokenPipeError, ConnectionResetError,
                        TimeoutError, OSError):
                    pass

            def setup(self):
                super().setup()
                self.connection.settimeout(10.0)

        return Handler
