#!/usr/bin/env python3
"""
相机标定脚本 - 9x6 棋盘格

用法:
    python3 calibrate.py

功能:
  1. 读取 D:/biaoding 目录下所有图片
  2. 检测 9x6 棋盘格角点并可视化
  3. 标定相机内参 + 畸变系数
  4. 计算每张图的重投影误差 + 总体误差
  5. 输出结果并保存

按任意键逐张查看角点检测结果, 按 q 跳过后续直接标定。
"""

import os
import sys
import glob
import math

import cv2
import numpy as np


# ============================================================
#  配置
# ============================================================

IMAGE_DIR = 'D:/biaoding'          # 标定图片目录
PATTERN_SIZE = (11, 8)              # 棋盘格内角点数 (列, 行)
SQUARE_SIZE = 15.0                 # 棋盘格格子边长 (mm), 用于输出真实世界单位
IMAGE_EXTS = ('*.jpg', '*.jpeg', '*.png', '*.bmp', '*.tif', '*.tiff')

OUTPUT_DIR = IMAGE_DIR              # 标定结果保存目录


# ============================================================
#  辅助函数
# ============================================================

def find_images(directory):
    """查找目录中所有图片文件, 按文件名排序 (去重)"""
    files = set()
    for ext in IMAGE_EXTS:
        for f in glob.glob(os.path.join(directory, ext)):
            files.add(os.path.normpath(f))
        for f in glob.glob(os.path.join(directory, ext.upper())):
            files.add(os.path.normpath(f))
    return sorted(files)


def make_object_points(pattern_size, square_size=1.0):
    """
    生成棋盘格三维物点坐标 (Z=0 平面)

    :param pattern_size: (cols, rows) 内角点数
    :param square_size: 格子边长 (默认1.0, 单位为"格")
    :return: (N, 3) float32 array
    """
    cols, rows = pattern_size
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_size
    return objp


def compute_reprojection_error_per_image(
    obj_points, img_points, rvecs, tvecs, camera_matrix, dist_coeffs
):
    """
    计算每张标定图的重投影误差

    :return: list of float (每张图的 mean error, 像素)
    """
    errors = []
    for i in range(len(obj_points)):
        # 将物点投影回图像
        projected, _ = cv2.projectPoints(
            obj_points[i], rvecs[i], tvecs[i],
            camera_matrix, dist_coeffs
        )
        projected = projected.reshape(-1, 2)
        detected = img_points[i].reshape(-1, 2)

        # 逐点欧氏距离
        diff = projected - detected
        per_point_err = np.sqrt(np.sum(diff ** 2, axis=1))
        errors.append(float(np.mean(per_point_err)))

    return errors


# ============================================================
#  主流程
# ============================================================

def main():
    print('=' * 60)
    print('  Camera Calibration  (9x6 chessboard)')
    print('=' * 60)

    # --- 1. 查找图片 ---
    images = find_images(IMAGE_DIR)
    if not images:
        print(f'未在 {IMAGE_DIR} 找到图片, 请检查路径')
        sys.exit(1)
    print(f'\n找到 {len(images)} 张标定图片')

    # --- 2. 准备物点 ---
    objp_template = make_object_points(PATTERN_SIZE, SQUARE_SIZE)
    obj_points = []   # 3D 物点
    img_points = []   # 2D 图像角点
    success_names = []
    fail_names = []

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    # --- 3. 逐张检测角点 ---
    print('\n--- 角点检测 ---')
    for idx, fpath in enumerate(images):
        fname = os.path.basename(fpath)
        img = cv2.imread(fpath)
        if img is None:
            print(f'  [{idx+1}/{len(images)}] {fname}  读取失败')
            fail_names.append(fname)
            continue

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape[:2]

        found, corners = cv2.findChessboardCorners(gray, PATTERN_SIZE, None)

        if found:
            # 亚像素精细化
            corners_refined = cv2.cornerSubPix(
                gray, corners, (11, 11), (-1, -1), criteria
            )
            obj_points.append(objp_template.copy())
            img_points.append(corners_refined)
            success_names.append(fname)

            # --- 可视化: 绘制角点 ---
            vis = img.copy()
            cv2.drawChessboardCorners(vis, PATTERN_SIZE, corners_refined, found)

            # 标注角点序号 (每隔几个标一个, 避免太密)
            step = max(1, len(corners_refined) // 12)
            for i in range(0, len(corners_refined), step):
                px, py = corners_refined[i][0]
                cv2.putText(vis, str(i), (int(px) + 4, int(py) - 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.3, (0, 0, 255), 1)

            # 状态栏
            cv2.putText(vis, f'{fname}  corners={len(corners_refined)}',
                        (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

            print(f'  [{idx+1}/{len(images)}] {fname}  OK ({len(corners_refined)} corners)')
        else:
            fail_names.append(fname)
            vis = img.copy()
            cv2.putText(vis, 'NOT FOUND', (10, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)
            print(f'  [{idx+1}/{len(images)}] {fname}  FAILED')

        # 显示
        cv2.imshow('Chessboard Detection', vis)
        key = cv2.waitKey(0) & 0xFF
        if key == ord('q'):
            print('  (按 q 跳过后续, 直接标定)')
            # 处理剩余图片
            for remaining in images[idx+1:]:
                rname = os.path.basename(remaining)
                rimg = cv2.imread(remaining)
                if rimg is None:
                    fail_names.append(rname)
                    continue
                rgray = cv2.cvtColor(rimg, cv2.COLOR_BGR2GRAY)
                rfound, rcorners = cv2.findChessboardCorners(
                    rgray, PATTERN_SIZE, None
                )
                if rfound:
                    rcorners_refined = cv2.cornerSubPix(
                        rgray, rcorners, (11, 11), (-1, -1), criteria
                    )
                    obj_points.append(objp_template.copy())
                    img_points.append(rcorners_refined)
                    success_names.append(rname)
                    print(f'  [+] {rname}  OK')
                else:
                    fail_names.append(rname)
                    print(f'  [+] {rname}  FAILED')
            break

    cv2.destroyAllWindows()

    # --- 4. 汇总 ---
    n_success = len(obj_points)
    n_fail = len(fail_names)
    print(f'\n--- 检测汇总 ---')
    print(f'  成功: {n_success} / {len(images)}')
    if fail_names:
        print(f'  失败: {fail_names}')

    if n_success < 3:
        print('\n成功标定的图片不足 3 张, 无法标定')
        sys.exit(1)

    # --- 5. 标定 ---
    print(f'\n--- 相机标定 (使用 {n_success} 张图) ---')
    img_size = (w, h)

    ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, img_size, None, None,
        flags=cv2.CALIB_FIX_K3  # 固定 K3 (通常够用)
    )

    # --- 6. 重投影误差 ---
    per_image_errors = compute_reprojection_error_per_image(
        obj_points, img_points, rvecs, tvecs, camera_matrix, dist_coeffs
    )

    # 总体重投影误差 (加权)
    total_error = 0.0
    total_points = 0
    for i in range(n_success):
        projected, _ = cv2.projectPoints(
            obj_points[i], rvecs[i], tvecs[i],
            camera_matrix, dist_coeffs
        )
        projected = projected.reshape(-1, 2)
        detected = img_points[i].reshape(-1, 2)
        diff = projected - detected
        total_error += np.sum(diff ** 2)
        total_points += len(detected)
    overall_rms = math.sqrt(total_error / total_points)

    print(f'\n--- 内参 ---')
    print(f'  fx = {camera_matrix[0, 0]:.4f}')
    print(f'  fy = {camera_matrix[1, 1]:.4f}')
    print(f'  cx = {camera_matrix[0, 2]:.4f}')
    print(f'  cy = {camera_matrix[1, 2]:.4f}')
    print(f'\n--- 畸变系数 ---')
    print(f'  k1 = {dist_coeffs[0, 0]:.6f}')
    print(f'  k2 = {dist_coeffs[0, 1]:.6f}')
    print(f'  p1 = {dist_coeffs[0, 2]:.6f}')
    print(f'  p2 = {dist_coeffs[0, 3]:.6f}')
    print(f'  k3 = {dist_coeffs[0, 4]:.6f}')

    print(f'\n--- 重投影误差 ---')
    print(f'  Overall RMS:  {overall_rms:.4f} px')
    print(f'  Per-image:')
    for i, name in enumerate(success_names):
        err = per_image_errors[i]
        marker = ' ***' if err > overall_rms * 2 else ''
        print(f'    {i+1:2d}. {name:<30s}  {err:.4f} px{marker}')

    # --- 7. 可视化: 去畸变对比 ---
    print(f'\n--- 去畸变对比 (最后一张) ---')
    last_img = cv2.imread(images[-1])
    if last_img is not None:
        h2, w2 = last_img.shape[:2]
        new_camera_mtx, roi = cv2.getOptimalNewCameraMatrix(
            camera_matrix, dist_coeffs, (w2, h2), 1, (w2, h2)
        )
        undistorted = cv2.undistort(
            last_img, camera_matrix, dist_coeffs, None, new_camera_mtx
        )

        # 画网格线方便对比
        comparison = np.hstack([last_img, undistorted])
        # 画水平线
        for y in range(0, h2, h2 // 8):
            cv2.line(comparison, (0, y), (w2 * 2, y), (0, 255, 0), 1)
        for x in range(0, w2 * 2, w2 // 8):
            cv2.line(comparison, (x, 0), (x, h2), (0, 255, 0), 1)
        # 分隔线
        cv2.line(comparison, (w2, 0), (w2, h2), (0, 0, 255), 2)
        cv2.putText(comparison, 'Original', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.putText(comparison, 'Undistorted', (w2 + 10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

        cv2.imshow('Distortion Correction (left=original, right=corrected)',
                    comparison)
        print('按任意键关闭对比图...')
        cv2.waitKey(0)
        cv2.destroyAllWindows()

    # --- 8. 保存结果 ---
    result_path = os.path.join(OUTPUT_DIR, 'calibration_result.txt')
    with open(result_path, 'w') as f:
        f.write('Camera Calibration Result\n')
        f.write(f'Pattern: {PATTERN_SIZE[0]}x{PATTERN_SIZE[1]} chessboard\n')
        f.write(f'Square size: {SQUARE_SIZE} mm\n')
        f.write(f'Image size: {img_size[0]}x{img_size[1]}\n')
        f.write(f'Images used: {n_success}/{len(images)}\n\n')

        f.write('Camera Matrix:\n')
        for row in camera_matrix:
            f.write(f'  {row[0]:12.4f} {row[1]:12.4f} {row[2]:12.4f}\n')

        f.write(f'\nDistortion Coefficients:\n')
        f.write(f'  k1={dist_coeffs[0, 0]:.6f}  k2={dist_coeffs[0, 1]:.6f}  ')
        f.write(f'p1={dist_coeffs[0, 2]:.6f}  p2={dist_coeffs[0, 3]:.6f}  ')
        f.write(f'k3={dist_coeffs[0, 4]:.6f}\n')

        f.write(f'\nOverall RMS Reprojection Error: {overall_rms:.4f} px\n\n')

        f.write('Per-image Reprojection Error:\n')
        for i, name in enumerate(success_names):
            f.write(f'  {i+1:2d}. {name:<30s}  {per_image_errors[i]:.4f} px\n')

    # 保存 numpy 格式 (方便后续脚本加载)
    npz_path = os.path.join(OUTPUT_DIR, 'calibration_params.npz')
    np.savez(
        npz_path,
        camera_matrix=camera_matrix,
        dist_coeffs=dist_coeffs,
        rvecs=rvecs,
        tvecs=tvecs,
        image_size=np.array(img_size),
    )

    print(f'\n结果已保存:')
    print(f'  {result_path}')
    print(f'  {npz_path}')
    print('\nDone.')


if __name__ == '__main__':
    main()
