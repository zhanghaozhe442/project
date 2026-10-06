#!/usr/bin/env python3
"""
三环检测实时可视化 - 用摄像头视频流验证圆环检测和偏航角计算

用法:
    cd D:/project/agv_vision
    python3 test/test_ring_live.py [camera_index]

默认 camera_index=0, 可通过命令行参数指定。
按 q 退出, 按 s 保存当前帧截图。
"""

import sys
import os
import time

import cv2
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
sys.path.insert(0, PROJECT_DIR)

from agv_vision.ring_detector import RingDetector


def main():
    # 摄像头索引
    cam_idx = 1

    # 检测器配置 (与 params.yaml 一致)
    config = {
        'center_x': 320,
        'center_y': 240,
        'min_radius': 10,
        'max_radius': 180,
        'hough_param1': 100.0,
        'hough_param2': 0.75,
        'min_dist': 25,
        'stability_frames': 8,
        'stability_threshold': 5.0,
        'color_detect': True,
        'black_thresh': 60,  # 黑环灰度阈值, 光照偏亮可调大
        'min_group_circles': 2,  # 同心圆圈数<此值的组当噪声丢弃, 真环常只2圈可调2
    }
    detector = RingDetector(config)

    # 打开摄像头
    cap = cv2.VideoCapture(cam_idx)
    if not cap.isOpened():
        print(f'无法打开摄像头 {cam_idx}')
        sys.exit(1)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f'摄像头已打开: {actual_w}x{actual_h}')

    detector.set_center(actual_w // 2, actual_h // 2)

    # FPS 计算
    fps_counter = 0
    fps_timer = time.time()
    fps_display = 0.0

    # 保存路径
    save_dir = os.path.join(PROJECT_DIR, 'test')

    print('按 q 退出, 按 s 保存截图')

    while True:
        ret, frame = cap.read()
        if not ret:
            print('读取帧失败')
            break

        # 检测
        result = detector.process_frame(frame)

        # ---- 绘制叠加 ----
        detector.draw_overlay(frame, result)

        # 额外绘制: 环的圆心 + 连线 + 角度大数字
        centers_3 = result.get('centers_3', [])
        colors_3 = result.get('colors_3', [])
        centers_2 = result.get('centers_2', [])
        colors_2 = result.get('colors_2', [])

        if len(centers_3) == 3:
            # 圆心标记
            ring_draw_colors = [
                (0, 0, 255), (0, 255, 0), (255, 0, 0)  # R, G, B
            ]
            labels = ['L', 'C', 'R']
            for i, (px, py) in enumerate(centers_3):
                ix, iy = int(px), int(py)
                # 十字标记
                cv2.line(frame, (ix - 12, iy), (ix + 12, iy),
                         ring_draw_colors[i], 2)
                cv2.line(frame, (ix, iy - 12), (ix, iy + 12),
                         ring_draw_colors[i], 2)
                # 标签 + 坐标
                cv2.putText(frame,
                            f'{labels[i]}({ix},{iy})',
                            (ix + 14, iy - 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                            ring_draw_colors[i], 1)

            # 连线 (白线)
            for i in range(len(centers_3) - 1):
                p1 = (int(centers_3[i][0]), int(centers_3[i][1]))
                p2 = (int(centers_3[i + 1][0]), int(centers_3[i + 1][1]))
                cv2.line(frame, p1, p2, (255, 255, 255), 2)

            # 角度大数字 (右下角)
            yaw = result.get('yaw_angle', 0.0)
            angle_color = (0, 255, 0) if abs(yaw) < 2.0 else (0, 0, 255)
            cv2.putText(frame, f'{yaw:+.1f}',
                        (actual_w - 120, actual_h - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.2,
                        angle_color, 3)

        elif len(centers_2) == 2:
            # 两环: L/R 圆心标记
            ring_draw_colors = [(0, 0, 255), (255, 0, 0)]  # R, B
            labels = ['L', 'R']
            for i, (px, py) in enumerate(centers_2):
                ix, iy = int(px), int(py)
                cv2.line(frame, (ix - 12, iy), (ix + 12, iy),
                         ring_draw_colors[i], 2)
                cv2.line(frame, (ix, iy - 12), (ix, iy + 12),
                         ring_draw_colors[i], 2)
                cv2.putText(frame,
                            f'{labels[i]}({ix},{iy})',
                            (ix + 14, iy - 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                            ring_draw_colors[i], 1)

            # 连线 (白线) left → right
            p1 = (int(centers_2[0][0]), int(centers_2[0][1]))
            p2 = (int(centers_2[1][0]), int(centers_2[1][1]))
            cv2.line(frame, p1, p2, (255, 255, 255), 2)

            # 两环中点 (微调对齐目标, 青色菱形)
            mid_x = int((centers_2[0][0] + centers_2[1][0]) / 2)
            mid_y = int((centers_2[0][1] + centers_2[1][1]) / 2)
            cv2.drawMarker(frame, (mid_x, mid_y), (0, 255, 255),
                           cv2.MARKER_DIAMOND, 20, 2)
            cv2.putText(frame, 'MID', (mid_x + 12, mid_y + 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1)

            # 角度大数字 (右下角)
            yaw = result.get('yaw_angle', 0.0)
            angle_color = (0, 255, 0) if abs(yaw) < 2.0 else (0, 0, 255)
            cv2.putText(frame, f'{yaw:+.1f}',
                        (actual_w - 120, actual_h - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.2,
                        angle_color, 3)

        # 右上角显示颜色信息
        if colors_3 and len(colors_3) == 3:
            for i, c in enumerate(colors_3):
                cv2.putText(frame, f'Ring{i+1}:{c}',
                            (actual_w - 130, 30 + i * 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                            (255, 255, 255), 1)
        elif colors_2 and len(colors_2) == 2:
            for i, c in enumerate(colors_2):
                cv2.putText(frame, f'Ring{i+1}:{c}',
                            (actual_w - 130, 30 + i * 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                            (255, 255, 255), 1)

        # FPS
        fps_counter += 1
        elapsed = time.time() - fps_timer
        if elapsed >= 1.0:
            fps_display = fps_counter / elapsed
            fps_counter = 0
            fps_timer = time.time()
        cv2.putText(frame, f'{fps_display:.0f}fps', (10, actual_h - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 150, 150), 1)

        # 状态指示条
        if result['detected']:
            bar_color = (0, 200, 0) if result['stable'] else (0, 200, 200)
            cv2.rectangle(frame, (0, 0), (actual_w, 4), bar_color, -1)

        cv2.imshow('Ring Detection Live', frame)

        # 按键处理
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('s'):
            ts = time.strftime('%Y%m%d_%H%M%S')
            path = os.path.join(save_dir, f'snapshot_{ts}.png')
            cv2.imwrite(path, frame)
            print(f'截图已保存: {path}')

    cap.release()
    cv2.destroyAllWindows()
    print('退出')


if __name__ == '__main__':
    main()
