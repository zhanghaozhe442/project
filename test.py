#!/usr/bin/env python3
"""
圆环检测实时测试 - 320x240小窗口, 显示1/2/3号环坐标和回传数据

用法: python test.py [camera_index]
默认打开主摄像头(index=0), ESC退出

调用实际 ring_detector.py 代码, 验证检测效果。
画面标注: 1=左 2=中 3=右 (按x排序)
终端实时打印10元素offset: [x, y, dist, yaw, r1x, r1y, r2x, r2y, r3x, r3y]
"""

import cv2
import sys
import os
import math

# 导入实际检测器
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from agv_vision.ring_detector import RingDetector


def build_offset_data(result, center_x, center_y):
    """
    模拟 ring_detect_node 的offset消息构造
    返回10元素列表: [x, y, dist, yaw, r1x, r1y, r2x, r2y, r3x, r3y]
    (这里跳过mm转换, 直接用像素偏移演示)
    """
    if not result['detected']:
        return None

    ox = result['offset_x']
    oy = result['offset_y']
    dist = result['distance']
    yaw = result.get('yaw_angle', 0.0)

    data = [ox, oy, dist, yaw]

    centers_3 = result.get('centers_3', [])
    if len(centers_3) == 3:
        for px, py in centers_3:
            data.extend([px - center_x, py - center_y])

    return data


def main():
    cam_idx = int(sys.argv[1]) if len(sys.argv) > 1 else 0

    cap = cv2.VideoCapture(cam_idx)
    if not cap.isOpened():
        print(f'无法打开摄像头 index={cam_idx}')
        return

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    cx, cy = w // 2, h // 2

    # 用实际检测器, 参数适配320x240
    config = {
        'center_x': cx,
        'center_y': cy,
        'min_radius': 10,
        'max_radius': 90,
        'hough_param1': 100,
        'hough_param2': 0.85,
        'min_dist': 20,
        'stability_frames': 8,
        'stability_threshold': 5.0,
        'color_detect': True,
    }
    detector = RingDetector(config)

    print(f'摄像头 {cam_idx} 已打开, 分辨率: {w}x{h}, 准心: ({cx},{cy})')
    print('ESC 退出')
    print('-' * 60)

    window_name = f'Ring Test ({w}x{h})'
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window_name, 320, 240)

    frame_count = 0

    while True:
        ret, frame = cap.read()
        if not ret:
            print('读取失败')
            break

        # 更新准心
        fh, fw = frame.shape[:2]
        detector.set_center(fw // 2, fh // 2)
        cx, cy = fw // 2, fh // 2

        # 检测
        result = detector.process_frame(frame)

        # 画准心
        cv2.line(frame, (cx - 15, cy), (cx + 15, cy), (0, 255, 0), 1)
        cv2.line(frame, (cx, cy - 15), (cx, cy + 15), (0, 255, 0), 1)

        # 画检测结果
        offset_data = None
        if result['detected']:
            # 画所有同心圆轮廓
            for (x, y, r) in result['circles']:
                cv2.circle(frame, (x, y), r, (255, 255, 0), 1)

            centers_3 = result.get('centers_3', [])
            colors_3 = result.get('colors_3', [])

            if len(centers_3) == 3:
                # 三环模式: 标注 1/2/3
                label_colors = [(0, 200, 255), (0, 255, 0), (255, 100, 0)]
                for i, (px, py) in enumerate(centers_3):
                    ix, iy = int(px), int(py)
                    cv2.circle(frame, (ix, iy), 4, label_colors[i], -1)
                    label = f'{i + 1}'
                    color_name = colors_3[i] if i < len(colors_3) else '?'
                    cv2.putText(frame, f'{label}:{color_name}',
                                (ix + 6, iy - 4),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                                label_colors[i], 1)

                # 连线
                for i in range(2):
                    p1 = (int(centers_3[i][0]), int(centers_3[i][1]))
                    p2 = (int(centers_3[i + 1][0]), int(centers_3[i + 1][1]))
                    cv2.line(frame, p1, p2, (255, 255, 255), 1)

            # 画质心 + 偏移线
            rcx, rcy = int(result['center_x']), int(result['center_y'])
            cv2.circle(frame, (rcx, rcy), 3, (0, 255, 255), -1)
            cv2.line(frame, (cx, cy), (rcx, rcy), (0, 255, 255), 1)

            # 构造offset数据
            offset_data = build_offset_data(result, cx, cy)

            # 状态文字
            stable_txt = 'LOCKED' if result['stable'] else 'tracking'
            cv2.putText(frame,
                        f"x{result['ring_count']} {result['color']} "
                        f"d={result['distance']:.0f} {stable_txt}",
                        (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                        (0, 255, 0) if result['stable'] else (255, 255, 255), 1)

            if result.get('yaw_angle', 0) != 0:
                cv2.putText(frame,
                            f"yaw={result['yaw_angle']:.1f}",
                            (5, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                            (200, 200, 0), 1)
        else:
            cv2.putText(frame, 'No ring', (5, 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)

        # 终端打印offset (每15帧一次, 避免刷屏)
        frame_count += 1
        if offset_data and frame_count % 15 == 0:
            parts = [f'{v:.1f}' for v in offset_data]
            tag = '3ring' if len(offset_data) >= 10 else '1ring'
            print(f'[{tag}] offset: [{", ".join(parts)}]')

        cv2.imshow(window_name, frame)
        key = cv2.waitKey(1) & 0xFF
        if key == 27:
            break

    cap.release()
    cv2.destroyAllWindows()
    print('已关闭')


if __name__ == '__main__':
    main()
