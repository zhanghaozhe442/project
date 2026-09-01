#!/usr/bin/env python3
"""
物块识别 + 串口发送 - 简洁版
"""

import cv2
import numpy as np
import time
import sys
import os

# 添加项目路径
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
if PROJECT_DIR not in sys.path:
    sys.path.insert(0, PROJECT_DIR)

from agv_vision.material_detector import MaterialDetector, COLOR_NAMES
from agv_vision.coord_converter import CoordConverter
from agv_vision.serial_protocol import STM32Protocol


def main():
    # 初始化
    detector = MaterialDetector()
    converter = CoordConverter()
    
    # 打开摄像头（直接用，不搞线程）
    cap = cv2.VideoCapture(1, cv2.CAP_DSHOW)  # Windows用DSHOW
    if not cap.isOpened():
        print('无法打开摄像头')
        return
    
    # 设置分辨率
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    
    # 获取实际分辨率
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    detector.set_center(w//2, h//2)
    print(f'摄像头: {w}x{h}')
    
    # 串口
    port = 'COM3' if sys.platform.startswith('win') else '/dev/ttyUSB0'
    stm32 = STM32Protocol(port=port, baud=115200)
    if stm32.connect():
        print(f'串口已连接: {port}')
    else:
        print(f'串口连接失败: {port}')
    
    target_color = 3  # 识别颜色编号，0=全部
    print(f'目标颜色: {COLOR_NAMES.get(target_color, "ALL")}')
    print('按 q 退出, 按 s 截图')
    
    # 主循环
    while True:
        ret, frame = cap.read()
        if not ret:
            print('读取失败')
            break
        
        # 识别
        if target_color in COLOR_NAMES:
            materials = detector.detect_single_color(frame, target_color)
            missing = []
        else:
            materials, missing = detector.detect_slots(frame)
        
        # 找最大的
        target = max(materials, key=lambda m: m['area']) if materials else None
        
        # 计算坐标并发送
        if target is not None:
            xyz = converter.material_contour_to_mm(
                target['contour'], detector.center_x, detector.center_y)
            if xyz is not None:
                x, y, z = xyz
                if stm32.is_connected:
                    stm32.rawdata_send(x, y, z)
                    print(f'\r{target["color_name"]}: ({x:6.1f}, {y:6.1f}, {z:6.1f}) mm', end='')
        
        # 绘制
        detector.draw_overlay(frame, materials, target_color_id=target_color,
                              missing_slots=missing)
        cv2.imshow('Material', frame)
        
        # 按键
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('s'):
            cv2.imwrite(f'snapshot_{time.strftime("%H%M%S")}.png', frame)
            print('\n截图已保存')
    
    # 清理
    cap.release()
    cv2.destroyAllWindows()
    stm32.disconnect()
    print('\n退出')


if __name__ == '__main__':
    main()