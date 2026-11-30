#!/usr/bin/env python3
"""
标定图片采集脚本 - 当前配置以 320x240 拍照

用法:
    cd ~/project_ws/src/agv_vision
    python3 test/calibrate_capture.py [camera_index]

功能:
  - Linux 下用 V4L2 + MJPG 自动选取能出图的摄像头 (同 material_serial.py,
    按 USB外接→内置→其余 顺序, 真正读到帧才算成功)
  - 以 320x240 拍照；使用内参时须匹配该分辨率
  - 实时检测 10x7 棋盘格内角点, 检测到自动拍照
  - 自动去重: 角点位置变化不够大时不重复拍
  - 拍满目标数量后自动停止, 也可手动按空格拍 / q退出
  - 图片保存到 biaoding/ 目录 (脚本同目录)

按键:
  空格  手动拍一张
  q     退出采集
  r     重置 (清空已拍图片, 重新开始)
"""

import os
import sys
import time
import math

import cv2
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import material_serial as ms


# ============================================================
#  配置
# ============================================================

CAMERA_INDEX = int(sys.argv[1]) if len(sys.argv) > 1 else None
WIDTH, HEIGHT = 320, 240           # 内参的像素焦距对应此分辨率
PATTERN_SIZE = (10, 7)             # 棋盘格内角点 (列, 行)，不是方格数
TARGET_COUNT = 20                  # 目标采集数量
MIN_DISPLACEMENT = 30.0            # 角点平均位移阈值 (像素), 低于此认为重复
SAVE_DIR = os.path.join(SCRIPT_DIR, 'biaoding')   # 保存目录
AUTO_CAPTURE_DELAY = 1.5           # 自动拍照冷却时间 (秒)


# ============================================================
#  辅助
# ============================================================

def corner_diversity(new_corners, saved_corners_list):
    """
    判断新角点与已有图片的差异是否足够大。
    返回 True 表示差异够大, 值得保留。
    """
    if not saved_corners_list:
        return True

    new_pts = new_corners.reshape(-1, 2)
    for saved in saved_corners_list:
        saved_pts = saved.reshape(-1, 2)
        # 对应角点的平均欧氏距离
        dists = np.sqrt(np.sum((new_pts - saved_pts) ** 2, axis=1))
        mean_disp = np.mean(dists)
        if mean_disp < MIN_DISPLACEMENT:
            return False  # 和某张已有图太像

    return True


def coverage_score(corners, w, h):
    """
    评估角点在画面中的覆盖情况。
    返回一个描述字符串 (center/edge/corner 等)。
    """
    pts = corners.reshape(-1, 2)
    cx, cy = np.mean(pts[:, 0]), np.mean(pts[:, 1])

    tags = []
    if cx < w * 0.35:
        tags.append('left')
    elif cx > w * 0.65:
        tags.append('right')
    else:
        tags.append('center-x')

    if cy < h * 0.35:
        tags.append('top')
    elif cy > h * 0.65:
        tags.append('bottom')
    else:
        tags.append('center-y')

    return '+'.join(tags)


# ============================================================
#  主流程
# ============================================================

def main():
    os.makedirs(SAVE_DIR, exist_ok=True)

    # Linux V4L2 自动选摄像头 (能真正读到帧才算可用), 同 material_serial
    cap, cam_idx = ms.open_camera(CAMERA_INDEX)
    if cap is None:
        print(f'找不到能出图的摄像头, 已检测节点: /dev/video{ms.list_video_indices()}')
        print('用法: python3 calibrate_capture.py [camera_index]')
        sys.exit(1)
    print(f'使用摄像头: /dev/video{cam_idx}')

    ms.set_camera_resolution(cap, WIDTH, HEIGHT)

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f'摄像头: {actual_w}x{actual_h}  (目标 {WIDTH}x{HEIGHT})')

    if actual_w != WIDTH or actual_h != HEIGHT:
        print(f'WARNING: 实际分辨率与目标不一致, 将缩放至 {WIDTH}x{HEIGHT}')

    # 状态
    saved_images = []       # 已保存的原始图像
    saved_corners = []      # 已保存的角点
    last_capture_time = 0
    found_this_frame = False
    frame_corners = None

    print(f'\n目标: 采集 {TARGET_COUNT} 张标定图')
    print(f'保存到: {SAVE_DIR}')
    print(f'操作: 移动棋盘格到不同位置和角度, 检测到会自动拍照')
    print(f'按键: 空格=手动拍  r=重来  q=退出\n')

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        # 缩放到目标分辨率
        if actual_w != WIDTH or actual_h != HEIGHT:
            frame = cv2.resize(frame, (WIDTH, HEIGHT))

        display = frame.copy()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # 检测棋盘格
        found, corners = cv2.findChessboardCorners(gray, PATTERN_SIZE, None)
        found_this_frame = found

        if found:
            # 亚像素精化
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                        30, 0.001)
            # 320x240 下相邻角点距离较小，过大窗口会包含相邻角点。
            corners = cv2.cornerSubPix(gray, corners, (3, 3), (-1, -1),
                                       criteria)
            frame_corners = corners

            # 绘制角点
            cv2.drawChessboardCorners(display, PATTERN_SIZE, corners, found)

            # 覆盖区域标签
            cover = coverage_score(corners, WIDTH, HEIGHT)
            cv2.putText(display, cover, (WIDTH - 180, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

            # 自动拍照: 检测到 + 冷却时间过 + 角度够多样
            now = time.time()
            if (now - last_capture_time > AUTO_CAPTURE_DELAY
                    and len(saved_images) < TARGET_COUNT):
                if corner_diversity(corners, saved_corners):
                    # 保存
                    idx = len(saved_images) + 1
                    fname = f'calib_{idx:03d}.jpg'
                    fpath = os.path.join(SAVE_DIR, fname)
                    cv2.imwrite(fpath, frame)
                    saved_images.append(frame.copy())
                    saved_corners.append(corners.copy())
                    last_capture_time = now

                    cover_str = coverage_score(corners, WIDTH, HEIGHT)
                    print(f'  [{idx}/{TARGET_COUNT}] {fname}  ({cover_str})')

                    # 拍照闪白效果
                    cv2.rectangle(display, (0, 0),
                                  (WIDTH - 1, HEIGHT - 1), (255, 255, 255), 8)

            # 绿色边框表示已检测到
            cv2.rectangle(display, (0, 0), (WIDTH - 1, HEIGHT - 1),
                          (0, 220, 0), 3)

        else:
            frame_corners = None
            # 红色提示
            cv2.putText(display, 'No chessboard detected',
                        (10, HEIGHT - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 200), 1)

        # 状态栏
        bar = np.zeros((45, WIDTH, 3), dtype=np.uint8)
        status = f'Captured: {len(saved_images)}/{TARGET_COUNT}'
        if found_this_frame:
            status += '  [DETECTED]'
        cv2.putText(bar, status, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        display_with_bar = np.vstack([display, bar])

        cv2.imshow('Calibration Capture', display_with_bar)

        # 按键
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('r'):
            saved_images.clear()
            saved_corners.clear()
            print('已重置, 重新开始采集')
        elif key == ord(' '):
            if found_this_frame and frame_corners is not None:
                idx = len(saved_images) + 1
                fname = f'calib_{idx:03d}.jpg'
                fpath = os.path.join(SAVE_DIR, fname)
                cv2.imwrite(fpath, frame)
                saved_images.append(frame.copy())
                saved_corners.append(frame_corners.copy())
                last_capture_time = time.time()
                cover_str = coverage_score(frame_corners, WIDTH, HEIGHT)
                print(f'  [{idx}/{TARGET_COUNT}] {fname}  ({cover_str}) [manual]')

        # 拍满自动退出
        if len(saved_images) >= TARGET_COUNT:
            print(f'\n已采集 {TARGET_COUNT} 张, 完成!')
            break

    cap.release()
    cv2.destroyAllWindows()

    print(f'\n共保存 {len(saved_images)} 张图片到 {SAVE_DIR}')

    # 覆盖度统计
    if saved_corners:
        print('\n覆盖度统计:')
        all_pts = np.vstack([c.reshape(-1, 2) for c in saved_corners])
        print(f'  X 范围: {all_pts[:, 0].min():.0f} ~ {all_pts[:, 0].max():.0f} / {WIDTH}')
        print(f'  Y 范围: {all_pts[:, 1].min():.0f} ~ {all_pts[:, 1].max():.0f} / {HEIGHT}')
        print(f'\n建议: 角点应覆盖画面四个角落和中心区域')
        print(f'如果覆盖不够, 重新运行脚本多拍几张边缘角度的')

    # 自动标定
    if len(saved_images) >= 5:
        print('\n--- 开始自动标定 ---')
        run_calibration(saved_images, saved_corners)


def run_calibration(images, all_corners):
    """用已采集的图片和角点直接标定"""
    objp = np.zeros((PATTERN_SIZE[0] * PATTERN_SIZE[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:PATTERN_SIZE[0], 0:PATTERN_SIZE[1]].T.reshape(-1, 2)

    obj_points = [objp.copy() for _ in images]
    img_points = all_corners
    img_size = (WIDTH, HEIGHT)

    ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, img_size, None, None,
        flags=cv2.CALIB_FIX_K3
    )

    # 重投影误差
    total_error = 0
    total_points = 0
    for i in range(len(obj_points)):
        projected, _ = cv2.projectPoints(
            obj_points[i], rvecs[i], tvecs[i], camera_matrix, dist_coeffs
        )
        projected = projected.reshape(-1, 2)
        detected = img_points[i].reshape(-1, 2)
        diff = projected - detected
        total_error += np.sum(diff ** 2)
        total_points += len(detected)
    rms = math.sqrt(total_error / total_points)

    print(f'\n--- 内参 (分辨率 {WIDTH}x{HEIGHT}) ---')
    print(f'  fx = {camera_matrix[0, 0]:.4f}')
    print(f'  fy = {camera_matrix[1, 1]:.4f}')
    print(f'  cx = {camera_matrix[0, 2]:.4f}')
    print(f'  cy = {camera_matrix[1, 2]:.4f}')
    print(f'\n--- 畸变 ---')
    print(f'  k1 = {dist_coeffs[0, 0]:.6f}')
    print(f'  k2 = {dist_coeffs[0, 1]:.6f}')
    print(f'  p1 = {dist_coeffs[0, 2]:.6f}')
    print(f'  p2 = {dist_coeffs[0, 3]:.6f}')
    print(f'  k3 = {dist_coeffs[0, 4]:.6f}')
    print(f'\n  RMS = {rms:.4f} px')

    # 保存
    result_path = os.path.join(SAVE_DIR, 'calibration_result.txt')
    with open(result_path, 'w') as f:
        f.write(f'Camera Calibration Result\n')
        f.write(f'Resolution: {WIDTH}x{HEIGHT}\n')
        f.write(f'Pattern: {PATTERN_SIZE[0]}x{PATTERN_SIZE[1]}\n')
        f.write(f'Images: {len(images)}\n\n')
        f.write(f'Camera Matrix:\n')
        for row in camera_matrix:
            f.write(f'  {row[0]:12.4f} {row[1]:12.4f} {row[2]:12.4f}\n')
        f.write(f'\nDistortion:\n')
        f.write(f'  k1={dist_coeffs[0,0]:.6f} k2={dist_coeffs[0,1]:.6f} ')
        f.write(f'p1={dist_coeffs[0,2]:.6f} p2={dist_coeffs[0,3]:.6f} ')
        f.write(f'k3={dist_coeffs[0,4]:.6f}\n')
        f.write(f'\nRMS Reprojection Error: {rms:.4f} px\n')

    npz_path = os.path.join(SAVE_DIR, 'calibration_params.npz')
    np.savez(
        npz_path,
        camera_matrix=camera_matrix,
        dist_coeffs=dist_coeffs,
        rvecs=np.array(rvecs),
        tvecs=np.array(tvecs),
        image_size=np.array(img_size),
    )

    print(f'\n结果已保存:')
    print(f'  {result_path}')
    print(f'  {npz_path}')


if __name__ == '__main__':
    main()
