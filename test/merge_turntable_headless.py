#!/usr/bin/env python3
"""merge_turntable 无头模式 (无桌面环境 / cv2 无 GUI 也能跑, 不崩溃)

用法与 merge_turntable.py 完全一致, 区别是不创建任何窗口:
  python test/merge_turntable_headless.py --order "3 1 2"
  python test/merge_turntable_headless.py 3 /dev/ttyUSB0

所有 cv2 GUI 调用 (imshow/waitKey/namedWindow/destroyAllWindows) 被替换为
空操作, 因此无需 X11/Wayland/显示器; cv2.imwrite 保留, 但无法按键触发截图。
无键盘交互: 用 Ctrl+C 退出。其余逻辑 (YOLO 检测/串口/状态机) 与原版相同。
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

import merge_turntable  # noqa: E402


if __name__ == '__main__':
    merge_turntable_loop_seq.main()
