#!/usr/bin/env python3
"""test_ring_place_grab 无头模式 (无桌面环境 / cv2 无 GUI 也能跑, 不崩溃)

用法与 test_ring_place_grab.py 完全一致, 区别是不创建任何窗口:
  python test/test_ring_place_grab_headless.py
  python test/test_ring_place_grab_headless.py --camera 0 --res 640 --port /dev/ttyUSB0

所有 cv2 GUI 调用 (imshow/waitKey/namedWindow/destroyAllWindows) 被替换为
空操作, 因此无需 X11/Wayland/显示器; cv2.imwrite 保留, 但无法按键触发截图。
无键盘交互: 用 Ctrl+C 退出; 串口未连接时 c/空格 模拟 crane_done 也不可用。
其余逻辑 (圆环检测/串口/放置→抓取流程) 与原版相同。
"""

import os
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
for _p in (PROJECT_DIR, SCRIPT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import cv2


def _noop(*args, **kwargs):
    return None


def _wait_key(*args, **kwargs):
    return -1


cv2.imshow = _noop
cv2.namedWindow = _noop
cv2.destroyWindow = _noop
cv2.destroyAllWindows = _noop
cv2.moveWindow = _noop
cv2.resizeWindow = _noop
cv2.setWindowTitle = _noop
cv2.waitKey = _wait_key
cv2.waitKeyEx = _wait_key

import test_ring_place_grab  # noqa: E402


if __name__ == '__main__':
    test_ring_place_grab.main()
