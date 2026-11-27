#!/usr/bin/env python3
"""
独立二维码扫码网页预览服务（MJPEG + 实时状态）

无需启动 ROS2，直接打开摄像头运行扫码算法并通过 HTTP 转发画面，
适合在 Jetson 上通过 SSH 启动，在电脑 Chrome 浏览器实时查看扫码效果。

示例:
  python3 agv_vision/test/qr_web_preview.py --host 0.0.0.0 --port 8090 --camera 0
"""

import argparse
import glob
import json
import os
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

import cv2
import numpy as np

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

try:
    from agv_vision.qr_detector_wechat import QRDetector
except ImportError:
    from agv_vision.qr_detector import QRDetector


HTML_PAGE = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>AGV 扫码实时预览</title>
<style>
  body { font-family: system-ui, -apple-system, sans-serif; background: #111827; color: #f3f4f6; margin: 0; padding: 16px; }
  .wrap { max-width: 980px; margin: 0 auto; display: grid; grid-template-columns: 1fr 320px; gap: 16px; }
  @media (max-width: 820px) { .wrap { grid-template-columns: 1fr; } }
  .card { background: #1f2937; border: 1px solid #374151; border-radius: 10px; padding: 14px; }
  h1 { font-size: 18px; margin: 0 0 12px; display: flex; justify-content: space-between; align-items: center; }
  .stream { width: 100%; border-radius: 8px; background: #000; display: block; min-height: 240px; }
  .badge { font-size: 12px; padding: 3px 8px; border-radius: 999px; background: #374151; }
  .ok { background: #065f46; color: #a7f3d0; }
  .scan { background: #1e3a8a; color: #bfdbfe; }
  .err { background: #7f1d1d; color: #fecaca; }
  .row { display: flex; justify-content: space-between; padding: 6px 0; border-bottom: 1px solid #374151; font-size: 13px; }
  .row:last-child { border-bottom: none; }
  .val { font-family: ui-monospace, monospace; color: #93c5fd; text-align: right; word-break: break-all; }
  .code-box { margin-top: 10px; padding: 10px; border-radius: 8px; background: #111827; font-family: ui-monospace, monospace; font-size: 15px; word-break: break-all; color: #34d399; min-height: 24px; }
  .btns { display: flex; gap: 8px; margin-top: 12px; }
  button { flex: 1; padding: 8px 10px; border: none; border-radius: 8px; cursor: pointer; font-weight: 600; background: #2563eb; color: #fff; }
  button.sec { background: #4b5563; }
  button:hover { opacity: 0.9; }
  .hist { margin-top: 10px; font-size: 12px; color: #d1d5db; max-height: 150px; overflow-y: auto; }
  .hist div { padding: 4px 0; border-bottom: 1px dashed #374151; font-family: ui-monospace, monospace; }
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <h1>
      <span>AGV 二维码扫码实时预览</span>
      <span id="badge" class="badge scan">连接中...</span>
    </h1>
    <img id="stream" class="stream" src="/stream.mjpg" alt="QR Stream">
  </div>
  <div class="card">
    <h1><span>运行状态</span></h1>
    <div class="row"><span>摄像头</span><span id="camera" class="val">-</span></div>
    <div class="row"><span>解码引擎</span><span id="engine" class="val">-</span></div>
    <div class="row"><span>实时帧率</span><span id="fps" class="val">-</span></div>
    <div class="row"><span>单帧耗时</span><span id="latency" class="val">-</span></div>
    <div class="row"><span>任务码校验</span><span id="parse_ok" class="val">-</span></div>
    <div class="code-box" id="qr_data">等待识别...</div>
    <div class="btns">
      <button onclick="resetScan()">重新扫码</button>
      <button class="sec" id="autoBtn" onclick="toggleAuto()">自动连扫: 开</button>
    </div>
    <div class="hist" id="history"></div>
  </div>
</div>
<script>
async function refreshStatus() {
  try {
    const r = await fetch('/api/status', { cache: 'no-store' });
    const s = await r.json();
    document.getElementById('camera').textContent = s.camera;
    document.getElementById('engine').textContent = s.engine;
    document.getElementById('fps').textContent = s.fps.toFixed(1) + ' FPS';
    document.getElementById('latency').textContent = s.latency_ms.toFixed(1) + ' ms';
    document.getElementById('parse_ok').textContent = s.data ? (s.parse_ok ? '有效 4 组任务码' : '非任务码格式') : '-';
    document.getElementById('qr_data').textContent = s.data || '等待识别...';
    document.getElementById('autoBtn').textContent = '自动连扫: ' + (s.auto_reset ? '开' : '关');
    const badge = document.getElementById('badge');
    if (s.error) {
      badge.textContent = s.error;
      badge.className = 'badge err';
    } else if (s.detected) {
      badge.textContent = '识别成功';
      badge.className = 'badge ok';
    } else {
      badge.textContent = '扫码中...';
      badge.className = 'badge scan';
    }
    const hist = document.getElementById('history');
    hist.innerHTML = (s.history || []).map(h => `<div>[${h.time}] ${h.data} (${h.ms}ms)</div>`).join('');
  } catch (e) {
    const badge = document.getElementById('badge');
    badge.textContent = '连接断开';
    badge.className = 'badge err';
  }
}
async function resetScan() {
  await fetch('/api/reset', { method: 'POST' });
  refreshStatus();
}
async function toggleAuto() {
  await fetch('/api/toggle_auto_reset', { method: 'POST' });
  refreshStatus();
}
setInterval(refreshStatus, 400);
refreshStatus();
</script>
</body>
</html>
"""


def _all_video_indices():
    indices = []
    for path in glob.glob('/dev/video*'):
        name = os.path.basename(path)
        if name.startswith('video') and name[5:].isdigit():
            indices.append(int(name[5:]))
    return sorted(indices)


def _try_open_camera(index: int, width: int, height: int, fps: int):
    backend = cv2.CAP_V4L2 if sys.platform.startswith('linux') else cv2.CAP_ANY
    for use_mjpg in (True, False):
        cap = cv2.VideoCapture(index, backend)
        if not cap.isOpened():
            cap.release()
            continue
        if use_mjpg:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_FPS, fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        time.sleep(0.25)
        for _ in range(5):
            ok, frame = cap.read()
            if ok and frame is not None and frame.size > 0:
                fmt = 'MJPG' if use_mjpg else 'RAW'
                return cap, f'/dev/video{index} ({fmt})'
        cap.release()
    return None, None


def open_camera(preferred, width: int, height: int, fps: int):
    candidates = []
    if preferred is not None:
        candidates.append(preferred)
    else:
        env_idx = os.environ.get('AGV_QR_CAMERA_INDEX')
        if env_idx and env_idx.isdigit():
            candidates.append(int(env_idx))
        for idx in _all_video_indices():
            if idx not in candidates:
                candidates.append(idx)
    for idx in candidates:
        cap, desc = _try_open_camera(idx, width, height, fps)
        if cap is not None:
            return cap, desc
    return None, '未找到可用摄像头'


class QRPreviewWorker:
    def __init__(self, camera_idx=None, width=640, height=480, fps=30,
                 jpeg_quality=75, min_consecutive=2, auto_reset=True):
        self.camera_idx = camera_idx
        self.width = width
        self.height = height
        self.fps = fps
        self.jpeg_quality = jpeg_quality
        self.auto_reset = auto_reset

        dev_hint = f'/dev/video{camera_idx}' if camera_idx is not None else None
        self.detector = QRDetector(
            timeout_sec=0.0,
            min_consecutive=min_consecutive,
            confirm_window=6,
            camera_device=dev_hint,
        )
        self.detector.start_scan()
        self.engine_name = getattr(self.detector, 'engine_description', 'QRDetector')

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._stop = threading.Event()
        self._latest_jpeg = None
        self._frame_seq = 0
        self._hold_until = 0.0
        self._status = {
            'camera': '初始化中...',
            'engine': self.engine_name,
            'fps': 0.0,
            'latency_ms': 0.0,
            'scanning': True,
            'detected': False,
            'data': '',
            'parse_ok': False,
            'auto_reset': self.auto_reset,
            'error': '',
            'history': [],
        }
        self._history = deque(maxlen=8)
        self._thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        self._thread.join(timeout=2.0)

    def reset_scan(self):
        with self._lock:
            self.detector.start_scan()
            self._hold_until = 0.0
            self._status['scanning'] = True
            self._status['detected'] = False
            self._status['data'] = ''
            self._status['parse_ok'] = False

    def toggle_auto_reset(self):
        with self._lock:
            self.auto_reset = not self.auto_reset
            self._status['auto_reset'] = self.auto_reset

    def get_status(self):
        with self._lock:
            out = dict(self._status)
            out['history'] = list(self._history)
            return out

    def get_latest_jpeg(self):
        with self._lock:
            return self._latest_jpeg

    def wait_next_jpeg(self, last_seq, timeout=1.0):
        with self._cond:
            self._cond.wait_for(lambda: self._frame_seq != last_seq or self._stop.is_set(), timeout=timeout)
            return self._frame_seq, self._latest_jpeg

    def _publish_frame(self, img):
        ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
        if not ok:
            return
        jpeg = buf.tobytes()
        with self._cond:
            self._latest_jpeg = jpeg
            self._frame_seq += 1
            self._cond.notify_all()

    def _make_placeholder(self, msg: str):
        canvas = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        cv2.putText(canvas, msg, (24, self.height // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 120, 255), 2)
        return canvas

    def _loop(self):
        cap, desc = open_camera(self.camera_idx, self.width, self.height, self.fps)
        with self._lock:
            self._status['camera'] = desc
            if cap is None:
                self._status['error'] = '无法打开摄像头'
        if cap is None:
            self._publish_frame(self._make_placeholder('Camera open failed'))
            return

        fps_ema = 0.0
        last_loop_t = time.perf_counter()
        try:
            while not self._stop.is_set():
                ret, frame = cap.read()
                if not ret or frame is None or frame.size == 0:
                    time.sleep(0.02)
                    continue

                now = time.perf_counter()
                dt_loop = max(now - last_loop_t, 1e-4)
                last_loop_t = now
                inst_fps = 1.0 / dt_loop
                fps_ema = inst_fps if fps_ema == 0.0 else (0.85 * fps_ema + 0.15 * inst_fps)

                with self._lock:
                    if self.auto_reset and self._hold_until > 0.0 and time.time() >= self._hold_until:
                        self.detector.start_scan()
                        self._hold_until = 0.0
                        self._status['scanning'] = True
                        self._status['detected'] = False
                    should_scan = self.detector.is_scanning

                ok = False
                data = None
                latency_ms = 0.0
                if should_scan:
                    t0 = time.perf_counter()
                    ok, data = self.detector.process_frame(frame)
                    latency_ms = (time.perf_counter() - t0) * 1000.0

                with self._lock:
                    self._status['fps'] = fps_ema
                    if should_scan:
                        self._status['latency_ms'] = latency_ms
                    if ok and data:
                        parsed = QRDetector.parse_qr_data(data)
                        parse_ok = bool(parsed and parsed.get('parse_ok'))
                        self._status['scanning'] = False
                        self._status['detected'] = True
                        self._status['data'] = data
                        self._status['parse_ok'] = parse_ok
                        self._history.appendleft({
                            'time': time.strftime('%H:%M:%S'),
                            'data': data,
                            'ms': f'{latency_ms:.1f}',
                        })
                        if self.auto_reset:
                            self._hold_until = time.time() + 1.5
                    disp_detected = self._status['detected']
                    disp_data = self._status['data']
                    disp_latency = self._status['latency_ms']

                vis = frame.copy()
                roi = getattr(self.detector, 'last_roi', None)
                if roi is not None:
                    rx1, ry1, rx2, ry2 = roi
                    cv2.rectangle(vis, (rx1, ry1), (rx2, ry2), (0, 220, 100) if disp_detected else (255, 180, 0), 2)
                color = (0, 220, 100) if disp_detected else (0, 210, 255)
                header = f'FPS:{fps_ema:.1f} | {disp_latency:.1f}ms | ' + (
                    f'OK: {disp_data}' if disp_detected else (f'CAND: {data}' if data else 'SCANNING...')
                )
                cv2.rectangle(vis, (0, 0), (vis.shape[1], 36), (20, 20, 20), -1)
                cv2.putText(vis, header[:72], (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.62, color, 2)
                self._publish_frame(vis)
        finally:
            cap.release()


def make_handler(worker: QRPreviewWorker):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            path = urlparse(self.path).path
            if path in ('/', '/index.html'):
                body = HTML_PAGE.encode('utf-8')
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if path == '/api/status':
                body = json.dumps(worker.get_status(), ensure_ascii=False).encode('utf-8')
                self.send_response(200)
                self.send_header('Content-Type', 'application/json; charset=utf-8')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if path == '/snapshot.jpg':
                jpg = worker.get_latest_jpeg()
                if jpg is None:
                    self.send_error(503, 'No frame yet')
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(jpg)))
                self.end_headers()
                self.wfile.write(jpg)
                return

            if path == '/stream.mjpg':
                self.send_response(200)
                self.send_header('Age', '0')
                self.send_header('Cache-Control', 'no-cache, private')
                self.send_header('Pragma', 'no-cache')
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
                self.end_headers()
                seq = -1
                try:
                    while not worker._stop.is_set():
                        seq, jpg = worker.wait_next_jpeg(seq, timeout=0.5)
                        if jpg is None or worker._stop.is_set():
                            continue
                        self.wfile.write(
                            b'--FRAME\r\nContent-Type: image/jpeg\r\nContent-Length: '
                            + str(len(jpg)).encode('ascii')
                            + b'\r\n\r\n'
                            + jpg
                            + b'\r\n'
                        )
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
                return

            self.send_error(404)

        def do_POST(self):
            path = urlparse(self.path).path
            if path == '/api/reset':
                worker.reset_scan()
                self.send_response(204)
                self.end_headers()
                return
            if path == '/api/toggle_auto_reset':
                worker.toggle_auto_reset()
                self.send_response(204)
                self.end_headers()
                return
            self.send_error(404)

    return Handler


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    parser = argparse.ArgumentParser(description='独立二维码扫码网页预览服务')
    parser.add_argument('--host', default='0.0.0.0', help='监听地址 (默认 0.0.0.0)')
    parser.add_argument('--port', type=int, default=8090, help='监听端口 (默认 8090)')
    parser.add_argument('--camera', type=int, default=None, help='摄像头索引，不指定则自动探测')
    parser.add_argument('--width', type=int, default=640, help='画面宽度')
    parser.add_argument('--height', type=int, default=480, help='画面高度')
    parser.add_argument('--fps', type=int, default=30, help='目标采集帧率')
    parser.add_argument('--quality', type=int, default=75, help='JPEG 压缩质量')
    parser.add_argument('--min-consecutive', type=int, default=2, help='滑动窗口确认次数')
    args = parser.parse_args()

    worker = QRPreviewWorker(
        camera_idx=args.camera,
        width=args.width,
        height=args.height,
        fps=args.fps,
        jpeg_quality=args.quality,
        min_consecutive=args.min_consecutive,
    )
    worker.start()

    server = ReusableThreadingHTTPServer((args.host, args.port), make_handler(worker))
    print(f'QR 网页预览已启动: http://{args.host}:{args.port} (引擎: {worker.engine_name})', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        worker.stop()


if __name__ == '__main__':
    main()
