#!/usr/bin/env python3
"""
独立测试脚本 - 不依赖ROS2，直接在Windows上测试视觉算法

用法:
  python test_vision.py --mode qr          # 测试二维码扫描
  python test_vision.py --mode ring        # 测试圆环检测
  python test_vision.py --mode ring --camera 1  # 指定摄像头
  python test_vision.py --mode qr --image test.jpg  # 从图片测试

依赖: pip install opencv-python pyzbar numpy pyserial
"""

import argparse
import sys
import os

# 将agv_vision模块加入路径
sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'agv_vision'))

import cv2
import numpy as np

from agv_vision.qr_detector import QRDetector
from agv_vision.ring_detector import RingDetector
from agv_vision.serial_protocol import STM32Protocol

# def test_qr_camera(path):
#     detector = QRDetector(timeout_sec=10.0, min_consecutive=2)
#     frame=cv2.imread(path)
#     if detector.is_scanning:
#         success, data = detector.process_frame(frame)
#         if success:
#             print(f"[成功] 二维码内容: {data}")
#             parsed = QRDetector.parse_qr_data(data)
#             if parsed:
#                 print(f"  解析结果: {parsed}")
#             cv2.putText(display, f"OK: {data}", (10, 80),
#                         cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
#         elif detector.is_timeout:
#             print("[超时] 二维码扫描超时")
#             cv2.putText(display, "TIMEOUT", (10, 80),
#                         cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
#         else:
#             cv2.putText(display, "Scanning...", (10, 80),
#                         cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
#     else:
#         cv2.putText(display, "Press 's' to scan", (10, 80),
#                     cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 1)


def test_qr_camera(camera_index=2):
    """摄像头实时测试二维码扫描"""
    print("=== 二维码扫描测试 (摄像头) ===")
    print("按 's' 开始扫码, 'q' 退出")

    detector = QRDetector(timeout_sec=10.0, min_consecutive=2)
    cap = cv2.VideoCapture(camera_index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    if not cap.isOpened():
        print(f"无法打开摄像头 {camera_index}")
        return
    detector.start_scan()
    print("开始扫码...")
    while True:
        ret, frame = cap.read()
        if not ret:
            continue

        display = frame.copy()

        if detector.is_scanning:
            success, data = detector.process_frame(frame)
            if success:
                print(f"[成功] 二维码内容: {data}")
                parsed = QRDetector.parse_qr_data(data)
                if parsed:
                    print(f"  解析结果: {parsed}")
                cv2.putText(display, f"OK: {data}", (10, 80),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                # 成功后自动重启扫描
                detector.start_scan()
                print("继续扫码...")
            elif detector.is_timeout:
                print("[超时] 二维码扫描超时")
                cv2.putText(display, "TIMEOUT", (10, 80),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                # 超时后自动重启扫描
                detector.start_scan()
                print("重新扫码...")
            else:
                cv2.putText(display, "Scanning...", (10, 80),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        else:
            cv2.putText(display, "Press 's' to scan", (10, 80),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 1)

        cv2.imshow("QR Test", display)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('s'):
            detector.start_scan()
            print("开始扫码...")
    cap.release()
    cv2.destroyAllWindows()

i=0
def test_qr_image(image_path):
    """从图片文件测试二维码扫描"""
    print(f"=== 二维码扫描测试 (图片: {image_path}) ===")

    frame = cv2.imread(image_path)
    if frame is None:
        print(f"无法读取图片: {image_path}")
        return

    detector = QRDetector(timeout_sec=10.0, min_consecutive=1)
    detector.start_scan()

    success, data = detector.process_frame(frame)

    if success:
        print(f"[成功] 二维码内容: {data}")
        parsed = QRDetector.parse_qr_data(data)
        if parsed:
            print(f"  解析结果: {parsed}")
            print(i)
            i=i+1
    else:
        print("[失败] 未能识别二维码")

    cv2.imshow("QR Result", frame)
    cv2.waitKey(0)
    cv2.destroyAllWindows()


def test_ring_camera(camera_index=0):
    """摄像头实时测试圆环检测"""
    print("=== 同心圆环检测测试 ===")
    print("将摄像头对准同心圆环, 按 'q' 退出")

    config = {
        'center_x': 320,
        'center_y': 240,
        'min_radius': 20,    
        'max_radius': 180,
        'hough_param1': 100.0,
        'hough_param2': 0.85,
        'min_dist': 30,
        'stability_frames': 8,
        'stability_threshold': 5.0,
        'color_detect': True,
    }
    detector = RingDetector(config)

    cap = cv2.VideoCapture(camera_index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)

    if not cap.isOpened():
        print(f"无法打开摄像头 {camera_index}")
        return

    while True:
        ret, frame = cap.read()
        if not ret:
            continue

        # 更新准心为实际中心
        h, w = frame.shape[:2]
        detector.set_center(w // 2, h // 2)

        # 检测
        result = detector.process_frame(frame)

        # 绘制
        detector.draw_overlay(frame, result)

        # 打印检测结果
        if result['detected']:
            info = (
                f"Ring x{result['ring_count']} {result['color']} | "
                f"Center=({result['center_x']:.0f},{result['center_y']:.0f}) | "
                f"Offset=({result['offset_x']:.1f},{result['offset_y']:.1f}) | "
                f"D={result['distance']:.1f} | "
                f"{'LOCKED' if result['stable'] else 'tracking'}"
            )
            print(f"\r{info}", end='', flush=True)

        cv2.imshow("Ring Detection Test", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break

    print()
    cap.release()
    cv2.destroyAllWindows()


def test_serial(port='/dev/ttyUSB0'):
    """测试串口通信"""
    print(f"=== 串口通信测试 ({port}) ===")

    stm32 = STM32Protocol(port=port, baud=115200)

    if not stm32.connect():
        print("串口连接失败!")
        print("提示: 在WSL中串口路径通常是 /dev/ttyUSB0 或 /dev/ttyS*")
        print("可以用 'ls /dev/tty*' 查看可用设备")
        return

    print("串口已连接!")
    print("测试指令:")
    print("  1 - LED开")
    print("  2 - LED关")
    print("  3 - 清除陀螺仪")
    print("  4 - 相对移动 (10mm, 0mm)")
    print("  5 - 发送圆心偏移 (5.0, 3.0)")
    print("  q - 退出")

    try:
        while True:
            cmd = input(">>> ").strip()
            if cmd == '1':
                stm32.led_control(True)
                print("LED已开启")
            elif cmd == '2':
                stm32.led_control(False)
                print("LED已关闭")
            elif cmd == '3':
                stm32.clear_gyro_error()
                print("已发送清除陀螺仪指令")
            elif cmd == '4':
                stm32.car_move_rel(10, 0, 50)
                print("已发送相对移动 (10, 0)")
                if stm32.wait_for_car(timeout=5.0):
                    print("移动到位!")
                else:
                    print("移动超时")
            elif cmd == '5':
                stm32.circle_centre_send(5.0, 3.0)
                print("已发送圆心偏移 (5.0, 3.0)")
            elif cmd == 'q':
                break
            else:
                print("未知指令")
    finally:
        stm32.disconnect()
        print("串口已断开")


def main():
    parser = argparse.ArgumentParser(description='AGV视觉系统独立测试')
    parser.add_argument('--mode', choices=['qr', 'ring', 'serial'],
                        default='ring', help='测试模式')
    parser.add_argument('--camera', type=int, default=0,
                        help='摄像头索引 (默认0)')
    parser.add_argument('--image', type=str, default=None,
                        help='图片路径 (仅qr模式)')
    parser.add_argument('--port', type=str, default='/dev/ttyUSB0',
                        help='串口路径 (仅serial模式)')
    args = parser.parse_args()

    if args.mode == 'qr':
        if args.image:
            test_qr_image(args.image)
        else:
            test_qr_camera(args.camera)
    elif args.mode == 'ring':
        test_ring_camera(args.camera)
    elif args.mode == 'serial':
        test_serial(args.port)


if __name__ == '__main__':
    main()
