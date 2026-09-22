#!/usr/bin/env python3
import os
import sys
import time
import glob

import cv2

SAVE_DIR = os.path.dirname(os.path.abspath(__file__))
WIDTH = 1280
HEIGHT = 720


def find_camera():
    candidates = sorted(glob.glob("/dev/video*"))
    if not candidates:
        return None
    for dev in candidates:
        idx = int(dev.replace("/dev/video", ""))
        cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            continue
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        ok, _ = cap.read()
        if ok:
            print(f"[INFO] 已连接摄像头: {dev}")
            return cap
        cap.release()
    return None


def main():
    os.makedirs(SAVE_DIR, exist_ok=True)

    cap = find_camera()
    if cap is None:
        print("[ERROR] 未找到可用摄像头")
        return 1

    print("[INFO] 按 's' 拍照, 按 'q' 退出")
    count = 0
    last_save = 0.0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("[ERROR] 读取画面失败")
                break

            cv2.imshow("Camera (s: save, q: quit)", frame)
            key = cv2.waitKey(1) & 0xFF

            if key == ord("s"):
                now = time.time()
                if now - last_save < 0.3:
                    continue
                last_save = now
                path = os.path.join(SAVE_DIR, f"img_{count:05d}.jpg")
                while os.path.exists(path):
                    count += 1
                    path = os.path.join(SAVE_DIR, f"img_{count:05d}.jpg")
                cv2.imwrite(path, frame)
                count += 1
                print(f"[SAVE] {path}")
            elif key == ord("q"):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
