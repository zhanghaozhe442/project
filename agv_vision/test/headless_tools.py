"""Video output and SSH lifecycle helpers. Detection/serial remain in each script."""
import math
import signal
import sys
import time
import cv2


def add_video_arguments(parser):
    parser.add_argument('--headless', action='store_true', help='无窗口运行')
    parser.add_argument('--preview-only', action='store_true', help='只预览，不加载模型或连接串口')
    parser.add_argument('--video-file', default=None, help='用视频文件代替相机，便于离线调试')
    parser.add_argument('--stream-port', type=int, default=0, help='MJPEG端口；0禁用')
    parser.add_argument('--stream-host', default='127.0.0.1', help='默认仅本机，通过SSH转发访问')
    parser.add_argument('--stream-fps', type=float, default=10.0)
    parser.add_argument('--stream-quality', type=int, default=75)
    parser.add_argument('--duration', type=float, default=0.0, help='运行秒数；0不限')


def validate_video_arguments(args, parser):
    if not 0 <= args.stream_port <= 65535:
        parser.error('--stream-port 必须为0到65535')
    if not math.isfinite(args.stream_fps) or not 0 < args.stream_fps <= 120:
        parser.error('--stream-fps 必须为(0,120]')
    if not 1 <= args.stream_quality <= 100:
        parser.error('--stream-quality 必须为1到100')
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error('--duration 必须为非负有限数')


class VideoOutput:
    def __init__(self, args):
        import os
        self.args = args
        self.use_gui = not args.headless and (os.name == 'nt' or bool(
            os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')))
        self.stream = None
        if args.stream_port:
            from frame_stream import FrameStream
            self.stream = FrameStream(args.stream_host, args.stream_port,
                                      args.stream_fps, args.stream_quality)
            print('VIDEO_READY http://%s:%d/stream.mjpg' %
                  (args.stream_host, self.stream.port), flush=True)

    def show(self, window, frame):
        if self.stream is not None:
            self.stream.publish(frame)
        if self.use_gui:
            cv2.imshow(window, frame)

    def pause(self, ms):
        if self.use_gui:
            cv2.waitKey(ms)
        else:
            time.sleep(ms / 1000.0)

    def preview(self, cap):
        started = time.monotonic()
        while not self.args.duration or time.monotonic() - started < self.args.duration:
            ok, frame = cap.read()
            if not ok or frame is None:
                raise RuntimeError('camera read failed')
            self.show('Camera preview', frame)
            if self.use_gui and cv2.waitKey(1) & 0xFF == ord('q'):
                break

    def close(self):
        if self.stream is not None:
            self.stream.close()
        if self.use_gui:
            cv2.destroyAllWindows()


def headless_main(module_name):
    """明确调用无窗口路径；不全局替换cv2，SIGTERM/SIGHUP也执行finally。"""
    import importlib
    args = list(sys.argv[1:])
    # 兼容用户原headless说明中的 --camera，同时保留基础脚本的位置参数。
    for i, value in enumerate(args):
        if value == '--camera':
            if i + 1 >= len(args):
                raise SystemExit('--camera requires an index')
            camera = args[i + 1]
            del args[i:i + 2]
            args.insert(0, camera)
            break
        if value.startswith('--camera='):
            camera = value.split('=', 1)[1]
            del args[i]
            args.insert(0, camera)
            break
    def has_option(name):
        return any(value == name or value.startswith(name + '=') for value in args)
    if not has_option('--headless'):
        args.append('--headless')
    if not has_option('--stream-port'):
        args += ['--stream-port', '8080']
    if not has_option('--stream-host'):
        args += ['--stream-host', '127.0.0.1']
    sys.argv[1:] = args
    def stop(signum, frame):
        raise KeyboardInterrupt()
    for name in ('SIGTERM', 'SIGHUP'):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), stop)
    return importlib.import_module(module_name).main()
