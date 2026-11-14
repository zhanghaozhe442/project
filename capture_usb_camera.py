#!/usr/bin/env python3
import glob
import os
import sys
import time

import cv2

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SAVE_DIR = os.path.join(SCRIPT_DIR, 'captures')
WIDTH = 640
HEIGHT = 480
FPS = 30
JPEG_QUALITY = 95
MAX_READ_FAILURES = 30


def usb_camera_indices():
    indices = []
    for name in sorted(glob.glob('/dev/v4l/by-id/usb*-video-index0')):
        try:
            target = os.readlink(name)
            indices.append(int(os.path.basename(target)[len('video'):]))
        except (OSError, ValueError):
            continue
    return indices


def all_video_indices():
    indices = []
    for path in glob.glob('/dev/video*'):
        try:
            indices.append(int(os.path.basename(path)[len('video'):]))
        except ValueError:
            continue
    return sorted(indices)


def configure(cap, use_mjpg=True):
    if use_mjpg:
        cap.set(cv2.CAP_PROP_FOURCC,
                cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, FPS)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    time.sleep(0.3)


def try_open(index, use_mjpg=True):
    cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        return None
    configure(cap, use_mjpg)
    for _ in range(5):
        ok, frame = cap.read()
        if ok and frame is not None and frame.size > 0:
            return cap
    cap.release()
    return None


def open_camera(preferred=None):
    candidates = []
    if preferred is not None:
        candidates.append(preferred)
    for idx in usb_camera_indices() + all_video_indices():
        if idx not in candidates:
            candidates.append(idx)

    for idx in candidates:
        for use_mjpg in (True, False):
            cap = try_open(idx, use_mjpg)
            if cap is not None:
                print(f'使用摄像头: /dev/video{idx}'
                      f'{" (MJPG)" if use_mjpg else ""}')
                return cap, idx
        print(f'  - /dev/video{idx}: 无法打开或取不到帧, 跳过')
    return None, -1


def now_stamp():
    t = time.time()
    return time.strftime('%Y%m%d_%H%M%S', time.localtime(t)) + \
        f'_{int((t % 1) * 1000):03d}'


def main():
    preferred = None
    if len(sys.argv) > 1:
        try:
            preferred = int(sys.argv[1])
        except ValueError:
            print(f'用法: python3 {os.path.basename(__file__)} [摄像头索引]')
            sys.exit(2)

    os.makedirs(SAVE_DIR, exist_ok=True)

    cap, cam_idx = open_camera(preferred)
    if cap is None:
        print('未找到可用的 USB 摄像头')
        print(f'检测到的节点: {all_video_indices()}')
        sys.exit(1)

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f'分辨率: {actual_w}x{actual_h}')
    print(f'保存目录: {SAVE_DIR}')
    print('按键: s=保存图片  q/Esc=退出')

    saved = 0
    failures = 0
    flash_until = 0.0
    last_path = ''

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None or frame.size == 0:
                failures += 1
                if failures >= MAX_READ_FAILURES:
                    print('连续读取失败, 退出')
                    break
                if failures % 10 == 0:
                    print(f'读取失败, 重试中 ({failures}/{MAX_READ_FAILURES})')
                time.sleep(0.05)
                continue
            failures = 0

            display = frame.copy()
            status = f'{frame.shape[1]}x{frame.shape[0]}  saved: {saved}'
            cv2.putText(display, status, (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.putText(display, 's: save   q/ESC: quit', (10, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 1)

            if time.time() < flash_until:
                cv2.putText(display, 'Saved: ' + os.path.basename(last_path),
                            (10, display.shape[0] - 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

            cv2.imshow('USB Camera Capture', display)
            key = cv2.waitKey(1) & 0xFF

            if key in (ord('q'), 27):
                break
            if key in (ord('s'), ord('S')):
                fname = f'usb_{now_stamp()}.jpg'
                fpath = os.path.join(SAVE_DIR, fname)
                params = [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]
                if cv2.imwrite(fpath, frame, params):
                    saved += 1
                    last_path = fpath
                    flash_until = time.time() + 0.8
                    print(f'[{saved}] 已保存: {fpath}')
                else:
                    print(f'保存失败: {fpath}')
    finally:
        cap.release()
        cv2.destroyAllWindows()

    print(f'共保存 {saved} 张图片到 {SAVE_DIR}')


if __name__ == '__main__':
    main()
