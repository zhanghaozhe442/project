"""Select an existing Python runtime that supports the ring detector's ALT method."""
import os
from pathlib import Path
import subprocess
import sys


def ensure_ring_opencv():
    import cv2

    if hasattr(cv2, 'HOUGH_GRADIENT_ALT'):
        print('✅ OpenCV %s · HOUGH_GRADIENT_ALT (%s)' %
              (cv2.__version__, sys.executable), flush=True)
        return

    # Re-execute the original entry point: cv2 may already be imported by
    # headless_tools, so changing sys.path inside this process is insufficient.
    configured = os.environ.get('AGV_RING_PYTHON')
    candidate = Path(configured).expanduser() if configured else (
        Path.home() / 'miniconda3' / 'envs' / 'py38' / 'bin' / 'python')
    probe = (
        'import cv2, numpy, serial; '
        'raise SystemExit(0 if hasattr(cv2, "HOUGH_GRADIENT_ALT") else 1)'
    )
    if not os.environ.get('_AGV_RING_OPENCV_REEXEC') and candidate.is_file():
        try:
            result = subprocess.run(
                [str(candidate), '-c', probe], stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL, timeout=15, check=False)
        except (OSError, subprocess.TimeoutExpired):
            result = None
        if result is not None and result.returncode == 0:
            print('🔁 OpenCV %s 缺少 ALT，切换圆环运行环境: %s' %
                  (cv2.__version__, candidate), flush=True)
            environment = os.environ.copy()
            environment['_AGV_RING_OPENCV_REEXEC'] = '1'
            os.execve(str(candidate), [str(candidate)] + sys.argv, environment)

    raise SystemExit(
        '圆环检测需要支持 HOUGH_GRADIENT_ALT 的 OpenCV。当前版本: %s。'
        '请用已有的 py38 环境启动，或将 AGV_RING_PYTHON 设置为包含 '
        'OpenCV ALT、numpy 和 pyserial 的 Python 路径。' % cv2.__version__)
