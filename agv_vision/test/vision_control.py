#!/usr/bin/env python3
"""SSH-forwarded start/stop panel for the local vision test script."""
import argparse
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

SCRIPT = Path(__file__).resolve().with_name('test_ring_place.py')


class VisionProcess:
    def __init__(self, stream_port=8080, log_path=None):
        self.stream_port = stream_port
        self.log_path = Path(log_path or '/tmp/agv_vision_remote.log')
        self._lock = threading.Lock()
        self.process = None
        self.mode = None
        self._log_file = None

    def status(self):
        with self._lock:
            code = self.process.poll() if self.process else None
            running = self.process is not None and code is None
            return {'running': running, 'pid': self.process.pid if running else None,
                    'mode': self.mode, 'exit_code': code, 'stream_port': self.stream_port}

    def start(self, mode, camera=0, resolution=640):
        if mode not in ('preview', 'vision') or resolution not in (320, 640):
            raise ValueError('模式或分辨率无效')
        if not isinstance(camera, int) or isinstance(camera, bool) or not 0 <= camera <= 63:
            raise ValueError('摄像头索引无效')
        with self._lock:
            if self.process is not None and self.process.poll() is None:
                raise ValueError('脚本已经运行，请先停止再切换模式')
            if self._log_file is not None:
                self._log_file.close()
            command = [sys.executable, '-u', str(SCRIPT), str(camera), '--res', str(resolution),
                       '--headless', '--stream-port', str(self.stream_port),
                       '--stream-host', '127.0.0.1', '--no-ros']
            if mode == 'preview':
                command.append('--preview-only')
            self._log_file = self.log_path.open('wb')
            try:
                self.process = subprocess.Popen(command, cwd=str(SCRIPT.parent),
                    stdin=subprocess.DEVNULL, stdout=self._log_file, stderr=subprocess.STDOUT,
                    start_new_session=True)
            except Exception:
                self._log_file.close()
                self._log_file = None
                raise
            self.mode = mode

    def stop(self):
        with self._lock:
            process = self.process
            if process is not None and process.poll() is None:
                for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 3)):
                    try:
                        os.killpg(process.pid, sig)
                    except ProcessLookupError:
                        pass  # The child can finish between poll() and killpg().
                    try:
                        process.wait(timeout=timeout)
                        break
                    except subprocess.TimeoutExpired:
                        if sig == signal.SIGKILL:
                            raise
            if self._log_file is not None:
                self._log_file.close()
                self._log_file = None

    def tail(self):
        try:
            with self.log_path.open('rb') as stream:
                stream.seek(0, 2)
                stream.seek(max(0, stream.tell()-16000))
                return stream.read().decode('utf-8', errors='replace')
        except FileNotFoundError:
            return '尚未启动脚本。'


PAGE = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>AGV 视觉控制</title>
<style>body{font:16px sans-serif;max-width:1000px;margin:24px auto;padding:0 16px;background:#f4f7fb;color:#19304a}button,select,input{font:inherit;padding:10px;margin:4px}button{cursor:pointer;border:0;border-radius:7px;background:#2769ad;color:white}pre{background:#172638;color:#d6e6f8;padding:16px;white-space:pre-wrap;max-height:300px;overflow:auto}img{max-width:100%;background:#dce3ec;min-height:120px}</style>
<h1>AGV 视觉控制</h1><p id="state">正在读取状态…</p>
<label>摄像头 <input id="camera" type="number" min="0" max="63" value="0" style="width:64px"></label>
<label>分辨率 <select id="res"><option>640</option><option>320</option></select></label><br>
<button onclick="start('preview')">开启摄像头预览</button>
<button onclick="start('vision')">开启完整视觉流程</button>
<button onclick="action('/api/stop',{})">停止脚本</button>
<p>摄像头预览只读画面。完整视觉流程会连接串口，按视觉死区触发放置和抓取。</p>
<img id="video" alt="启动后显示摄像头画面"><p id="error" style="color:#b52929"></p>
<h3>运行日志</h3><pre id="log"></pre>
<script>
const token='TOKEN_VALUE';let lastPid=null;let videoPort=null;let retryTimer=null;
function connectVideo(){if(lastPid!==null)document.getElementById('video').src='http://'+location.hostname+':'+videoPort+'/stream.mjpg?t='+Date.now();}
document.getElementById('video').onerror=()=>{clearTimeout(retryTimer);retryTimer=setTimeout(connectVideo,2000);};
async function action(path,data){try{const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json','X-AGV-Token':token},body:JSON.stringify(data)});const v=await r.json();if(!r.ok)throw new Error(v.error);document.getElementById('error').textContent='';await refresh();}catch(e){document.getElementById('error').textContent=e.message;}}
function start(mode){action('/api/start',{mode,camera:Number(document.getElementById('camera').value),resolution:Number(document.getElementById('res').value)});}
async function refresh(){try{const s=await(await fetch('/api/status')).json();document.getElementById('state').textContent=s.running?'运行中 · '+(s.mode==='preview'?'摄像头预览':'完整视觉流程')+' · PID '+s.pid:'已停止'+(s.exit_code!==null?' · 退出码 '+s.exit_code:'');if(s.running&&lastPid!==s.pid){lastPid=s.pid;videoPort=s.stream_port;clearTimeout(retryTimer);connectVideo();}if(!s.running){lastPid=null;clearTimeout(retryTimer);document.getElementById('video').removeAttribute('src');}document.getElementById('log').textContent=await(await fetch('/api/log')).text();}catch(e){document.getElementById('error').textContent='控制服务连接中断';}}
refresh();setInterval(refresh,1500);
</script></html>'''


def make_server(host, port, manager):
    token = secrets.token_hex(24)
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, status, kind, data):
            self.send_response(status)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def json(self, status, data):
            self.reply(status, 'application/json', json.dumps(data, ensure_ascii=False).encode('utf-8'))

        def do_GET(self):
            if self.path == '/':
                self.reply(200, 'text/html; charset=utf-8', PAGE.replace('TOKEN_VALUE', token).encode('utf-8'))
            elif self.path == '/api/status':
                self.json(200, manager.status())
            elif self.path == '/api/log':
                self.reply(200, 'text/plain; charset=utf-8', manager.tail().encode('utf-8'))
            else:
                self.json(404, {'error': '地址不存在'})

        def do_POST(self):
            origin = self.headers.get('Origin')
            expected = 'http://'+self.headers.get('Host', '')
            if self.headers.get('X-AGV-Token') != token or (origin and origin != expected):
                self.json(403, {'error': '请在控制页面操作'})
                return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 2048:
                    raise ValueError('请求长度无效')
                data = json.loads(self.rfile.read(length))
                if self.path == '/api/start':
                    manager.start(data.get('mode'), data.get('camera', 0), data.get('resolution', 640))
                elif self.path == '/api/stop':
                    manager.stop()
                else:
                    self.json(404, {'error': '地址不存在'})
                    return
                self.json(200, manager.status())
            except (ValueError, TypeError, AttributeError) as error:
                self.json(400, {'error': str(error)})
            except (OSError, subprocess.TimeoutExpired) as error:
                self.json(500, {'error': str(error)})
    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    return server


def main():
    parser = argparse.ArgumentParser(description='SSH 转发的视觉脚本启动/停止面板')
    parser.add_argument('--port', type=int, default=8081)
    parser.add_argument('--stream-port', type=int, default=8080)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or not 1 <= args.stream_port <= 65535 or args.port == args.stream_port:
        parser.error('端口必须为1~65535且控制与视频端口不同')
    manager = VisionProcess(args.stream_port)
    server = make_server('127.0.0.1', args.port, manager)
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    if hasattr(signal, 'SIGHUP'):
        signal.signal(signal.SIGHUP, interrupt)
    print(f'视觉控制服务: http://127.0.0.1:{args.port}/; 等待网页操作, 尚未开启摄像头/串口',flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            manager.stop()
        finally:
            server.server_close()


if __name__ == '__main__':
    main()
